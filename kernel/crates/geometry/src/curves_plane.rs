//! Whether curves lie in one plane ([`Plane::of_curves`]) and whether a part of a curve lies in a given plane
//! ([`Curve::height_against`]): the one decision of the planar faces bounded by curves, of the profile of curves a
//! sweep carries, of the profile of curves an extrusion translates, of the sections of curves a loft reads, of the
//! plane of one curve ([`Curve::plane`]), of the plane a fitted sweep stays in and of the exact image of a curve in the
//! parameters of a plane. A part of a curve lies in a plane where every one of its points does within its tolerance,
//! decided by a bound of its distance from the plane that holds between its samples. Curves that lie in none have a
//! plane they come nearest to ([`Plane::nearest_to_curves`]), with how far they leave it: for whoever wants a plane at
//! curves that are flat but for more than their tolerance, and says so.
//!
//! | Curves | Result |
//! |---|---|
//! | a known plane holds every part | [`CurvesPlane::Known`] with the first such plane, whose normal tells a side |
//! | the samples span a plane, every part lies in it | [`CurvesPlane::In`], the plane through the samples |
//! | the samples lie on one line, or at one point | [`CurvesPlane::Straight`]: every plane through them may hold them |
//! | a part leaves that plane by more than its tolerance | [`CurvesPlane::Off`] with the part |
//! | a part lies at its tolerance from it, within the precision of its bound | [`CurvesPlane::AtTolerance`] with it |

use pm_numerics::{
    Comparison, Mat3, TENTH, Vec3, compare_with_tolerance, larger_exact, largest_exact, largest_tolerance, part_bounds,
    smallest_exact,
};

use crate::curve::Curve;
use crate::eval::CurveEval;
use crate::frame::Frame;
use crate::line::Line;
use crate::nurbs::Reach;
use crate::plane::Plane;

/// Into how many parts of equal parameter length every part of a curve is cut for the plane laid through the curves
/// ([`Plane::of_curves`]): its ends and two points between, which tell an arc, of which a third lies between two of
/// them, from a line. A plane laid through them is a candidate only; whether the curves lie in it is decided by a bound
/// between the samples ([`Curve::height_against`]).
const PLANE_SAMPLES: usize = 3;

/// How often a cell of a part whose bound of the distance from a plane comes from boxes alone (a curve on a surface)
/// is halved at most before the part counts as undecided: 2⁸ cells per part bound the cost where the box of a cell
/// does not shrink towards the curve, e.g. on a curved surface, whose box over a cell is wider than the curve by the
/// width of the cell times its slope against the plane.
const PLANE_HALVINGS: usize = 8;

/// Into how many parts of equal parameter length every span of a curve is cut for the plane curves come nearest to
/// ([`Plane::nearest_to_curves`]). Within a span a curve is smooth, and the greatest height over a plane that eight parts
/// miss is about (1/16)² of the height of an arch over the span: below a hundredth of what they find.
const NEAREST_SAMPLES: usize = 8;

/// A part of a curve whose plane is asked: the range [t0, t1] of `curve`, and how far it may leave a plane it lies in.
///
/// Invariant: t0 < t1, both finite; `tol` > 0, a length. Established by the caller.
#[derive(Clone, Copy, Debug)]
pub struct CurvePart<'a> {
    /// The curve.
    pub curve: &'a Curve,
    /// The start of the range.
    pub t0: f64,
    /// The end of the range.
    pub t1: f64,
    /// How far the part may lie from a plane it lies in, in mm: the tolerance of the edge it is taken from, the linear
    /// resolution for an exact curve.
    pub tol: f64,
}

/// How curves lie, see [`Plane::of_curves`].
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum CurvesPlane {
    /// Every part lies in the known plane at this index, the first that holds them all.
    Known(usize),
    /// Every part lies in this plane, laid through their samples ([`Plane::through_points`]): its normal tells no side
    /// of its own.
    In(Plane),
    /// The samples of the parts lie on one line ([`Line::through_points`]), or within the tolerance of one point
    /// (`line` empty): every plane through that line may hold the parts, and the caller picks one and asks again with
    /// it as a known plane.
    Straight {
        /// The first sample.
        point: Vec3,
        /// The line through the samples; none where they lie at `point`.
        line: Option<Line>,
    },
    /// The part at this index leaves the plane through the samples by more than its tolerance.
    Off(usize),
    /// The part at this index lies at its tolerance from the plane through the samples, within the precision of the
    /// bound of its distance: whether it lies in it is not decided, and no other part leaves it.
    AtTolerance(usize),
}

/// The plane curves come nearest to, with how they lie about it, see [`Plane::nearest_to_curves`].
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct NearestPlane {
    /// The plane, halfway between the two farthest places of the curves on either side of it; its normal tells no side
    /// of its own.
    pub plane: Plane,
    /// How far the curves leave the plane, in mm: the greatest distance of their samples from it, the same on both
    /// sides.
    pub deviation: f64,
    /// How wide the curves lie in the plane across the direction they extend along most, in mm: what holds the plane
    /// against a turn about that direction. The plane is told to about the angle `deviation` / `width`; curves with a
    /// width near their deviation run along a line, or as far off the plane as along it, and tell none.
    pub width: f64,
}

/// How far a part of a curve lies from a plane against a tolerance, see [`Curve::height_against`].
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum PlaneHeight {
    /// Every point of the part lies within the tolerance of the plane, at most this distance from it: an upper bound
    /// of the largest distance, in mm, below the tolerance.
    In(f64),
    /// The largest distance lies at the tolerance, within the precision of its bound: whether the part lies in the
    /// plane is not decided.
    AtTolerance,
    /// A point of the part lies farther than the tolerance from the plane.
    Off,
}

impl Plane {
    /// Whether the curves `parts` lie in one plane: in the first plane of `known` that holds every part, which keeps the
    /// normal it has (e.g. the plane of a sketch the curves are drawn in); otherwise in the plane laid through their
    /// samples ([`PLANE_SAMPLES`] parts of each), every part within its tolerance of it by [`Curve::height_against`]. A
    /// known plane holds the parts where every one surely lies in it; one that a part lies at its tolerance from is
    /// passed over, and the plane through the samples decides. A part that surely leaves the plane through the samples
    /// decides before one that lies at its tolerance from it: the curves then lie in no plane, whatever that one does.
    ///
    /// # Preconditions
    /// At least one part.
    ///
    /// # Cost
    /// That of [`Curve::height_against`] for every part per known plane until one holds them, and once more for the
    /// plane through the samples; the samples, four evaluations per part, in one allocation.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{Curve, CurvePart, CurvesPlane, Line, Plane};
    /// use pm_numerics::{LINEAR_RESOLUTION, Vec3};
    ///
    /// let x = Curve::Line(Line::new(Vec3::ZERO, Vec3::X));
    /// let y = Curve::Line(Line::new(Vec3::X, Vec3::Y));
    /// let part = |curve| CurvePart { curve, t0: 0.0, t1: 1.0, tol: LINEAR_RESOLUTION };
    /// // Two lines at a corner lie in the plane z = 0; one line lies on a line.
    /// let CurvesPlane::In(plane) = Plane::of_curves(&[part(&x), part(&y)], &[]) else { panic!("a plane") };
    /// assert!(plane.frame().z().cross(Vec3::Z).length() < 1e-12);
    /// assert!(matches!(Plane::of_curves(&[part(&x)], &[]), CurvesPlane::Straight { line: Some(_), .. }));
    /// ```
    pub fn of_curves(parts: &[CurvePart<'_>], known: &[Plane]) -> CurvesPlane {
        assert!(!parts.is_empty(), "the plane of curves is that of at least one");
        let holds = |plane: &Plane| {
            parts.iter().all(|part| match part.height_against(plane) {
                PlaneHeight::In(_) => true,
                PlaneHeight::AtTolerance | PlaneHeight::Off => false,
            })
        };
        if let Some(index) = known.iter().position(holds) {
            return CurvesPlane::Known(index);
        }
        let tol = largest_tolerance(parts.iter().map(|part| part.tol));
        let samples: Vec<Vec3> = parts
            .iter()
            .flat_map(|part| part_bounds(part.t0, part.t1, PLANE_SAMPLES).map(|t| part.curve.eval(t)))
            .collect();
        let Some(plane) = Plane::through_points(&samples, tol) else {
            return CurvesPlane::Straight {
                point: samples[0],
                line: Line::through_points(&samples, tol),
            };
        };
        let mut undecided = None;
        for (index, part) in parts.iter().enumerate() {
            match part.height_against(&plane) {
                PlaneHeight::In(_) => {}
                PlaneHeight::Off => return CurvesPlane::Off(index),
                PlaneHeight::AtTolerance => {
                    undecided.get_or_insert(index);
                }
            }
        }
        match undecided {
            Some(index) => CurvesPlane::AtTolerance(index),
            None => CurvesPlane::In(plane),
        }
    }

    /// The plane the curves `parts` come nearest to, with how far they leave it: for curves that lie in no plane
    /// ([`Plane::of_curves`]).
    ///
    /// Its normal is that of the plane with the least sum of squared distances to the curves, each place counted by the
    /// length of curve it stands for, so that the plane depends on the course of the curves and not on their parameters:
    /// the eigenvector to the least eigenvalue of the matrix of the second moments about their centre. Along the normal
    /// the plane lies halfway between the farthest places on both sides.
    ///
    /// # Preconditions
    /// At least one part.
    ///
    /// # Cost
    /// [`NEAREST_SAMPLES`] evaluations per span of the curves, in one allocation, and three passes over them.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{Curve, CurvePart, Line, Plane};
    /// use pm_numerics::{LINEAR_RESOLUTION, Vec3};
    ///
    /// // Two lines along x, 4 apart along y and 0.02 along z: the plane between them, 0.01 from both.
    /// let near = Curve::Line(Line::new(Vec3::ZERO, Vec3::X));
    /// let far = Curve::Line(Line::new(Vec3::new(0.0, 4.0, 0.0), Vec3::X));
    /// let across = Curve::Line(Line::new(Vec3::new(0.0, 2.0, 0.02), Vec3::X));
    /// let part = |curve| CurvePart { curve, t0: 0.0, t1: 10.0, tol: LINEAR_RESOLUTION };
    /// let nearest = Plane::nearest_to_curves(&[part(&near), part(&across), part(&far)]);
    /// assert!((nearest.deviation - 0.01).abs() < 1e-12);
    /// assert!((nearest.width - 4.0).abs() < 1e-12);
    /// assert!(nearest.plane.frame().z().cross(Vec3::Z).length() < 1e-12);
    /// ```
    pub fn nearest_to_curves(parts: &[CurvePart<'_>]) -> NearestPlane {
        assert!(
            !parts.is_empty(),
            "the plane curves come nearest to is that of at least one"
        );
        // The places with the length of curve each stands for: half of the way to its neighbours.
        let mut places: Vec<(Vec3, f64)> = Vec::new();
        for part in parts {
            let mut before: Option<Vec3> = None;
            for span in part.curve.spans(part.t0, part.t1).windows(2) {
                let first = usize::from(before.is_some());
                for t in part_bounds(span[0], span[1], NEAREST_SAMPLES).skip(first) {
                    let at = part.curve.eval(t);
                    let half = before.map_or(0.0, |before| at.dist(before) / 2.0);
                    if before.is_some() {
                        let last = places.last_mut().expect("the place before this one");
                        last.1 += half;
                    }
                    places.push((at, half));
                    before = Some(at);
                }
            }
        }
        let length: f64 = places.iter().map(|place| place.1).sum();
        let centre = places.iter().fold(Vec3::ZERO, |sum, &(at, weight)| sum + at * weight) * (1.0 / length);
        let moments = places.iter().fold(Mat3::ZERO, |sum, &(at, weight)| {
            sum + Mat3::outer_product((at - centre) * weight, at - centre)
        });
        let (_, [normal, across, along]) = moments.symmetric_eigen();
        let extent = |direction: Vec3| {
            let levels = || places.iter().map(|&(at, _)| (at - centre).dot(direction));
            (
                smallest_exact(
                    levels(),
                    f64::INFINITY,
                    "the places of the curves along one direction, of which the lowest is asked",
                ),
                largest_exact(
                    levels(),
                    f64::NEG_INFINITY,
                    "the places of the curves along one direction, of which the highest is asked",
                ),
            )
        };
        let ((below, above), (left, right)) = (extent(normal), extent(across));
        let frame = Frame::new(centre + normal * ((below + above) / 2.0), normal, along);
        NearestPlane {
            plane: Plane::new(frame.expect("the axes of the moments are perpendicular")),
            deviation: (above - below) / 2.0,
            width: right - left,
        }
    }
}

impl CurvePart<'_> {
    /// Whether this whole part lies beyond the plane through `origin` toward `normal`,
    /// with more than its tolerance to spare. An inconclusive enclosure returns false.
    ///
    /// # Preconditions
    /// The part satisfies its range and tolerance invariants. The normal has unit length.
    ///
    /// # Errors
    /// None.
    ///
    /// # Cost
    /// One list of span boundaries. One projected bound per visited interval and one evaluation
    /// per undecided interval, with at most `PLANE_HALVINGS` subdivisions per branch of a span.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{Curve, CurvePart, Line};
    /// use pm_numerics::{LINEAR_RESOLUTION, Vec3};
    ///
    /// let curve = Curve::Line(Line::new(Vec3::X, Vec3::Y));
    /// let part = CurvePart { curve: &curve, t0: 0.0, t1: 1.0, tol: LINEAR_RESOLUTION };
    /// assert!(part.lies_beyond(Vec3::ZERO, Vec3::X));
    /// assert!(!part.lies_beyond(Vec3::X, Vec3::X));
    /// ```
    pub fn lies_beyond(&self, origin: Vec3, normal: Vec3) -> bool {
        assert!(normal.is_unit(), "the normal used to measure clearance has unit length");
        let height = normal.dot(origin);
        let spans = self.curve.spans(self.t0, self.t1);
        spans.windows(2).all(|ends| {
            Self {
                t0: ends[0],
                t1: ends[1],
                ..*self
            }
            .beyond_height(normal, height, PLANE_HALVINGS)
        })
    }

    /// Enclose the height on this interval. A sample can exclude clearance but cannot prove it.
    fn beyond_height(&self, normal: Vec3, height: f64, remaining: usize) -> bool {
        let lower = self.curve.extent_along(self.t0, self.t1, normal).0;
        let clears = |lower| compare_with_tolerance(lower, height, self.tol) == Comparison::Greater;
        if clears(lower) {
            return true;
        }
        let middle = (self.t0 + self.t1) / 2.0;
        if remaining == 0 || !clears(normal.dot(self.curve.eval(middle))) {
            return false;
        }
        Self { t1: middle, ..*self }.beyond_height(normal, height, remaining - 1)
            && Self { t0: middle, ..*self }.beyond_height(normal, height, remaining - 1)
    }

    /// [`Curve::height_against`] of the part with its tolerance.
    fn height_against(&self, plane: &Plane) -> PlaneHeight {
        self.curve.height_against(plane, (self.t0, self.t1), self.tol)
    }
}

impl Curve {
    /// The largest distance of the points of the part [t0, t1] of the curve from `plane`, against `tol`: `In` with an
    /// upper bound of that distance where every point lies within `tol` of the plane, `Off` where one lies farther,
    /// `AtTolerance` where the largest distance lies within the precision of its bound, a tenth of `tol`, of `tol`.
    /// The bound holds between samples:
    ///
    /// | Curve | Bound of the distance |
    /// |---|---|
    /// | line | the larger height of its two ends, exact |
    /// | circle, ellipse | the extent of the arc along the normal, a closed form ([`CurveEval::extent_along`]) |
    /// | NURBS | the largest height of the points of the hulls of its pieces over the range, which hold the curve; where that does not lie short of `tol` by the precision, the extent along the normal within the precision ([`crate::Nurbs::extent_along_tightly`]) plus the precision |
    /// | curve on a surface | the boxes of its cells in the frame of the plane ([`CurveEval::tight_box`]), halved up to [`PLANE_HALVINGS`] times where a box reaches beyond the precision of `tol`; a point beyond it decides at once |
    ///
    /// A curve on a surface whose boxes do not come within the precision of `tol` after the halvings counts as lying
    /// at its tolerance (`AtTolerance`), unless a point of it lies beyond.
    ///
    /// # Preconditions
    /// t0 ≤ t1, both finite; `tol` > 0, a length.
    ///
    /// # Cost
    /// O(1) for a line and a conic; for a NURBS curve the points of the hulls of its pieces, and where they do not
    /// decide that of [`crate::Nurbs::extent_along_tightly`], usually a hull per knot interval; for a curve on a
    /// surface its image in the frame of the plane and a box and an evaluation per cell, at most 2 ·
    /// 2^[`PLANE_HALVINGS`] cells.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{Circle, Curve, Frame, Plane, PlaneHeight};
    /// use pm_numerics::{LINEAR_RESOLUTION, Vec3};
    ///
    /// // A circle of radius 2 in z = 0 lies in that plane and not in the plane z = 1.
    /// let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("a frame");
    /// let circle = Curve::Circle(Circle::new(frame, 2.0));
    /// let at = |z: f64| Plane::new(Frame::new(Vec3::new(0.0, 0.0, z), Vec3::Z, Vec3::X).expect("a frame"));
    /// let turn = (0.0, std::f64::consts::TAU);
    /// assert_eq!(circle.height_against(&at(0.0), turn, LINEAR_RESOLUTION), PlaneHeight::In(0.0));
    /// assert_eq!(circle.height_against(&at(1.0), turn, LINEAR_RESOLUTION), PlaneHeight::Off);
    /// ```
    pub fn height_against(&self, plane: &Plane, (t0, t1): (f64, f64), tol: f64) -> PlaneHeight {
        assert!(
            t0.is_finite() && t1.is_finite(),
            "the distance of a part of a curve from a plane is bounded over a finite range, got [{t0}, {t1}]"
        );
        let precision = tol / TENTH;
        let (normal, level) = (plane.frame().z(), plane.frame().origin().dot(plane.frame().z()));
        let farther = |(lo, hi): (f64, f64)| {
            larger_exact(
                (lo - level).abs(),
                (hi - level).abs(),
                "the distances of the two extremes of a part, the larger of which is its distance",
            )
        };
        // A bound of the distance that holds from outside, against the tolerance.
        let decided = |bound: f64| match compare_with_tolerance(bound, tol, precision) {
            Comparison::Less => PlaneHeight::In(bound),
            Comparison::Within => PlaneHeight::AtTolerance,
            Comparison::Greater => PlaneHeight::Off,
        };
        match self {
            Curve::Line(_) | Curve::Circle(_) | Curve::Ellipse(_) => {
                decided(farther(self.extent_along(t0, t1, normal)))
            }
            Curve::Nurbs(nurbs) => {
                let mut hull = 0.0;
                let reach = nurbs.hull_points(t0, t1, |p| {
                    hull = larger_exact(
                        hull,
                        (p.dot(normal) - level).abs(),
                        "distances of the points of the hulls, the largest of which bounds the curve",
                    );
                });
                if reach == Reach::Bounded
                    && let PlaneHeight::In(bound) = decided(hull)
                {
                    return PlaneHeight::In(bound);
                }
                let reached = farther(
                    nurbs
                        .extent_along_tightly(t0, t1, normal, precision)
                        .expect("a NURBS curve over a finite range is bounded"),
                );
                // The extent falls short of the true one by at most the precision, which bounds it from outside.
                match compare_with_tolerance(reached, tol, precision) {
                    Comparison::Less => PlaneHeight::In(reached + precision),
                    Comparison::Within => PlaneHeight::AtTolerance,
                    Comparison::Greater => PlaneHeight::Off,
                }
            }
            Curve::Surface(_) => {
                let into = plane.frame().to_world().inverse();
                height_by_boxes(&self.transformed(&into), (t0, t1), tol, precision)
            }
        }
    }
}

/// The largest |z| of the part [t0, t1] of `curve`, a curve in the frame of a plane, against `tol` within `precision`,
/// from the boxes of its cells ([`CurveEval::tight_box`]) and its points at their ends and middles: a cell whose box
/// lies within `tol` short of the precision is done and bounds its points; a point beyond `tol` by more than the
/// precision decides `Off`; any other cell is halved, up to [`PLANE_HALVINGS`] times, after which it leaves the part
/// undecided.
fn height_by_boxes(curve: &Curve, (t0, t1): (f64, f64), tol: f64, precision: f64) -> PlaneHeight {
    let height = |t: f64| curve.eval(t).z.abs();
    let mut reached = larger_exact(
        height(t0),
        height(t1),
        "heights of points, the larger of which is reached",
    );
    let mut bound = 0.0;
    let mut undecided = false;
    let mut cells = vec![(t0, t1, 0)];
    while let Some((a, b, depth)) = cells.pop() {
        let bounds = curve.tight_box(a, b);
        let cell = larger_exact(
            bounds.min.z.abs(),
            bounds.max.z.abs(),
            "the heights of the two sides of a box, the larger of which bounds the cell",
        );
        match compare_with_tolerance(cell, tol, precision) {
            Comparison::Less => {
                bound = larger_exact(bound, cell, "bounds of cells, the largest of which bounds the part");
                continue;
            }
            Comparison::Within | Comparison::Greater => {}
        }
        let middle = (a + b) / 2.0;
        reached = larger_exact(
            reached,
            height(middle),
            "heights of points, the largest of which is reached",
        );
        match compare_with_tolerance(reached, tol, precision) {
            Comparison::Greater => return PlaneHeight::Off,
            Comparison::Less | Comparison::Within => {}
        }
        if depth == PLANE_HALVINGS {
            undecided = true;
            continue;
        }
        cells.push((a, middle, depth + 1));
        cells.push((middle, b, depth + 1));
    }
    if undecided {
        return PlaneHeight::AtTolerance;
    }
    // Every cell lies within `tol` short of the precision, and the largest of their bounds holds every point.
    PlaneHeight::In(bound)
}

#[cfg(test)]
#[path = "curves_plane_tests.rs"]
mod tests;
