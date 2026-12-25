//! The speed through the moving plane of a profile whose rows are also scaled and turned to keep a marked point on a
//! second rail ([`RowFit`](crate::RowFit)), enclosed over a cell by jets of ranges.
//!
//! A point q of the profile is carried by the motion of the spine to Y(s, q) and moved by the fit to
//! X = P + S y with P the point of the spine, y = Y − P and S = σ R the similarity that takes the offset m of the carried
//! marked point onto the offset d = W − P of the rail point ([`Jet3::similarity_onto`], about the normal of the plane
//! where the spine, the rail and the marked point lie in one, [`SweepMotion::fit_plane`]). Everything the decision needs
//! follows from the first derivatives, per length s of the spine in the direction of growing v: P′ = T, y′ = ω × y and
//! m′ = ω × m for the motion (ω the rates at which its frame turns, the twist included), d′ = W′ − T for the rail with W′
//! the unit tangent of the rail times the ratio of the lengths of the rail and the path, so that X′ = T + S′ y + S y′ is
//! the first derivative of S y on jets of ranges: the value and the derivative of every factor are enclosed on their own
//! (the box of the spine and of the rail, the axes of the frame over the part of the spine), and the rules of
//! differentiation by interval arithmetic give the derivative of the rest. The plane turns with R, its unit normal is
//! e = S n / σ for the normal n carried with the motion, and the speed through it is e · X′.

use pm_cache::KeyedCache;
use pm_numerics::{Box3, Jet3, Range, UpperBound, Vec3, cross_of_ranges};

use super::{Binormal, CarriedBox, CellMotion, SweepMotion, SweepSurface};
use crate::curve::{Curve, CurvePlane};
use crate::curves_plane::PlaneHeight;
use crate::eval::CurveEval;
use crate::frame::Frame;
use crate::plane::Plane;
use crate::row_fit::FitRun;

/// A motion of a spine together with the scale and the turn of a second rail, as the decision reads it
/// ([`CellMotion`]).
///
/// Invariant: `mark` is the marked point in the frame at the start of the motion; `forward` is 1 where the motion runs
/// along the parameter of the spine, −1 against it; `axis` is a unit vector only where the spine, the rail and the
/// carried marked point all lie in the plane across it through the point of the spine where the motion starts, and the
/// frame turns about it alone ([`SweepMotion::fit_plane`]); `rails` holds for a part [a, b] of the spine, by the bits of
/// a and b, what [`MeasuredChain::over`](crate::MeasuredChain::over) gives of the rail over it. Established by
/// [`Fitted::new`], and by [`Fitted::row`] for `rails`.
///
/// # Cost
/// A reference to each, seven numbers and a map of the parts asked; a cell costs the enclosures of the spine and the
/// frame and some five hundred operations on ranges, and the first cell over a part the enclosure of the rail, which
/// every cell over the same part shares.
pub(super) struct Fitted<'a> {
    motion: &'a SweepMotion,
    run: &'a FitRun<'a>,
    mark: Vec3,
    forward: f64,
    axis: Option<Vec3>,
    /// The rail over each part of the spine asked, none where the search for the rail does not converge.
    rails: KeyedCache<(u64, u64), Option<RailOver>>,
}

/// The box of the rail over a part of the spine and the ranges of the coordinates of its unit tangent there.
type RailOver = (Box3, [Range; 3]);

/// What a cell of a profile and a part of the spine give of the motion with the fit: the enclosures that the speed and the
/// velocity are made of.
///
/// # Cost
/// Some forty ranges, on the stack.
struct Row {
    /// The axes N, B and T of the frame over the part of the spine, per axis the ranges of its coordinates.
    axes: [[Range; 3]; 3],
    /// The range of the angle by which the profile is turned about T by the twist.
    twist: Range,
    /// The columns of S = σ R, the images of the axes of space.
    map: [[Range; 3]; 3],
    /// σ.
    scale: Range,
    /// X′, per length of the spine in the direction of growing v.
    velocity: [Range; 3],
    /// An upper bound of the rate at which the points of the plane turn and scale: that of the frame, of R and of σ.
    rate: f64,
}

/// The vector with the coordinates `x` along N, `y` along B and `z` along T, in space, for the axes `axes` (N, B, T).
fn in_space(axes: &[[Range; 3]; 3], x: Range, y: Range, z: Range) -> [Range; 3] {
    let [n, b, t] = axes;
    std::array::from_fn(|k| x.times(n[k]).plus(y.times(b[k])).plus(z.times(t[k])))
}

impl Row {
    /// The vector with the coordinates x along N, y along B and z along T, in space.
    fn world(&self, x: Range, y: Range, z: Range) -> [Range; 3] {
        in_space(&self.axes, x, y, z)
    }

    /// The vector `v` of space turned by R: S v / σ.
    fn turned(&self, v: [Range; 3]) -> [Range; 3] {
        std::array::from_fn(|k| {
            self.map[0][k]
                .times(v[0])
                .plus(self.map[1][k].times(v[1]))
                .plus(self.map[2][k].times(v[2]))
                .over(self.scale)
        })
    }
}

impl<'a> Fitted<'a> {
    /// The motion `motion` with the fit `run`.
    ///
    /// # Parameters
    /// - `motion`: the motion of the spine.
    /// - `run`: the fit along the part of the path the motion runs along.
    /// - `mark`: the marked point of the fit in the frame at the start of the motion.
    /// - `forward`: 1 if the motion runs along the parameter of the spine, −1 against it.
    /// - `to`: where the motion is run to, a parameter of the spine.
    /// - `tol`: the tolerance of the profile, a length: that to which the spine, the rail and the marked point lie in a
    ///   plane.
    pub(super) fn new(
        motion: &'a SweepMotion,
        run: &'a FitRun<'a>,
        mark: Vec3,
        (to, forward): (f64, f64),
        tol: f64,
    ) -> Fitted<'a> {
        Fitted {
            motion,
            run,
            mark,
            forward,
            axis: motion.fit_plane(run, to, tol),
            rails: KeyedCache::new(),
        }
    }

    /// The enclosures of the motion over the box `cell` of points in the frame at its start and the part [a, b] of the
    /// spine.
    ///
    /// The rail point W is that at the share s / L of the rail, with s the arc length of the path at the row, from
    /// `FitRun::start` along the spine in the direction of travel; over [a, b] it lies in the box of the rail over the
    /// arc lengths of the two ends ([`crate::MeasuredChain::over`]), and moves per length of the spine by the unit
    /// tangent of the rail times the ratio of the lengths of the rail and of the path, along the parameter of the spine
    /// or against it.
    ///
    /// # Returns
    /// None where the motion has no bound over the part: the turn of the frame has none, the search for the rail does not
    /// converge, or the similarity has none ([`Jet3::similarity_onto`]: the offset of the marked point holds 0, or the
    /// two offsets may lie against each other where they do not turn in one fixed plane).
    fn row(&self, cell: &Box3, a: f64, b: f64) -> Option<Row> {
        let motion = self.motion;
        let carried = motion.carried(cell, a, b)?;
        let marked = motion.carried(&Box3::from_point(self.mark), a, b)?;
        let axes = motion.axes_over(a, b).columns;
        let twist = carried.turning.twist;
        let tangent = axes[2];
        let [wn, wb, wt] = carried.turning.rates;
        let omega = in_space(&axes, wn, wb, wt);
        // The offset of a carried point from the point of the spine, and its derivative: y′ = ω × y.
        let offset = |c: &CarriedBox| {
            let y = in_space(&axes, c.turned.0, c.turned.1, c.local[2]);
            Jet3::of_ranges([y, cross_of_ranges(omega, y)])
        };
        let (y, m) = (offset(&carried), offset(&marked));
        // The rail point over the part of the spine, and its derivative: the unit tangent of the rail times the ratio of
        // the lengths, along the parameter of the spine or against it.
        let (run, rail) = (self.run, self.run.fit.rail());
        let ratio = rail.length() / run.path_length;
        let arc = |v: f64| (run.start + self.forward * motion.spine_length(v)) * ratio;
        let (rail_box, rail_direction) = self.rails.get_or_build((a.to_bits(), b.to_bits()), || {
            rail.over(Range::spanning(arc(a), arc(b))).ok()
        })?;
        let ranges =
            |b: &Box3| -> [Range; 3] { std::array::from_fn(|k| Range::new(b.min.component(k), b.max.component(k))) };
        let (point, spine) = (ranges(&rail_box), ranges(&motion.spine.bounding_box(a, b)));
        // The offset of the rail point from the point of the spine, and its derivative W′ − T.
        let d = Jet3::of_ranges([
            std::array::from_fn(|k| point[k].minus(spine[k])),
            std::array::from_fn(|k| rail_direction[k].scaled(self.forward * ratio).minus(tangent[k])),
        ]);
        let similarity = m.similarity_onto(d, self.axis);
        let moved = y.mapped(&similarity);
        let change = moved.ranges(1);
        let velocity: [Range; 3] = std::array::from_fn(|k| tangent[k].plus(change[k]));
        // σ = |d| / |m|, and R = S / σ: the rates at which they change.
        let scale = d.dot(d).root().over(m.dot(m).root());
        let per = scale.reciprocal();
        let turn = UpperBound::matrix_norm_over(std::array::from_fn(|i| similarity[i].times(per).ranges(1)));
        let growth = scale.derivative(1).over(scale.value()).largest_magnitude();
        let rate = UpperBound::length_over(carried.turning.rates).value() + turn.value() + growth;
        let finite = rate.is_finite() && velocity.iter().all(|c| c.lo().is_finite() && c.hi().is_finite());
        finite.then(|| Row {
            axes,
            twist,
            map: std::array::from_fn(|i| similarity[i].ranges(0)),
            scale: scale.value(),
            velocity,
            rate,
        })
    }
}

impl SweepMotion {
    /// The unit normal n of the plane in which the whole motion with the fit `run` lies, if there is one: the plane
    /// through the point of the spine where the motion starts that contains the spine up to `to`, the rail and the
    /// carried marked point, each within `tol`, about whose normal alone the frame turns, and the profile is not
    /// twisted. The offsets m and d of the marked point and of the rail point from the point of the spine, and their
    /// derivatives, then lie in it, and the smallest rotation that takes m to d turns about n
    /// ([`Jet3::similarity_onto`], [`pm_numerics::Transform::from_turn_between`]). The normal is that of the plane of the
    /// spine where it lies in one and the frame turns about it (the frame by the direction across the plane); where the
    /// spine is straight, and the frame does not turn, that of the first piece of the rail that lies in a plane.
    ///
    /// # Parameters
    /// - `run`: the fit along the part of the path the motion runs along; its marked point is where the profile lies at
    ///   the start of the motion.
    /// - `to`: where the motion is run to, a parameter of the spine.
    /// - `tol`: the tolerance of the profile, a length.
    ///
    /// # Returns
    /// The normal, up to its sign; none where the motion is twisted, the spine lies in no plane or the frame does not
    /// turn about its normal, or something of the rail, the marked point or a straight spine lies out of the plane or
    /// at the tolerance from it ([`Curve::height_against`]).
    ///
    /// # Cost
    /// The planes of the spine and of the rail ([`Curve::plane`]) and the bound of the distance from the plane of the
    /// spine and of every piece of the rail ([`Curve::height_against`]), once per decision.
    pub fn fit_plane(&self, run: &FitRun<'_>, to: f64, tol: f64) -> Option<Vec3> {
        if !self.untwisted() {
            return None;
        }
        let rail = run.fit.rail().chain().pieces();
        let normal = match self.spine.plane(tol) {
            CurvePlane::In(plane) if matches!(self.binormal, Binormal::Fixed) => plane.frame().z(),
            CurvePlane::Straight => rail.iter().find_map(|piece| match piece.curve.plane(tol) {
                CurvePlane::In(plane) => Some(plane.frame().z()),
                CurvePlane::Straight | CurvePlane::Spatial => None,
            })?,
            CurvePlane::In(_) | CurvePlane::Spatial => return None,
        };
        let origin = self.spine.eval(self.at);
        let plane = Plane::new(Frame::new(origin, normal, normal.any_perpendicular())?);
        let run_along = Range::spanning(self.at, to);
        // A part at the tolerance from the plane is not known to lie in it: the motion is fitted without the plane.
        let lies_in = |curve: &Curve, range: (f64, f64)| match curve.height_against(&plane, range, tol) {
            PlaneHeight::In(_) => true,
            PlaneHeight::AtTolerance | PlaneHeight::Off => false,
        };
        let all_in = lies_in(&self.spine, (run_along.lo(), run_along.hi()))
            && plane.holds(run.mark, tol)
            && rail.iter().all(|p| lies_in(&p.curve, (p.t0, p.t1)));
        all_in.then_some(normal)
    }
}

impl CellMotion for Fitted<'_> {
    fn speed(&self, cells: &[Box3], normal: Vec3, a: f64, b: f64) -> Option<(Range, f64)> {
        let of = |cell: &Box3| {
            let row = self.row(cell, a, b)?;
            let (x, y) = SweepSurface::turned(Range::point(normal.x), Range::point(normal.y), row.twist);
            let e = row.turned(row.world(x, y, Range::point(normal.z)));
            let speed = e[0]
                .times(row.velocity[0])
                .plus(e[1].times(row.velocity[1]))
                .plus(e[2].times(row.velocity[2]));
            Some((speed, row.rate))
        };
        // The rate is that of the motion, the same for every cell.
        cells.iter().map(of).reduce(|all, cell| {
            let ((all, rate), (speed, _)) = (all?, cell?);
            Some((all.union(speed), rate))
        })?
    }

    fn halvings_to_spans(&self, along: Range) -> usize {
        self.motion.halvings_to_spans(along)
    }

    fn velocity_across(&self, cell: &Box3, tangent: [Range; 3], a: f64, b: f64) -> Option<([Range; 3], [Range; 3])> {
        let row = self.row(cell, a, b)?;
        let (x, y) = SweepSurface::turned(tangent[0], tangent[1], row.twist);
        let t = row.turned(row.world(x, y, tangent[2]));
        Some((row.velocity, cross_of_ranges(row.velocity, t)))
    }
}

#[cfg(test)]
#[path = "rail_tests.rs"]
mod tests;
