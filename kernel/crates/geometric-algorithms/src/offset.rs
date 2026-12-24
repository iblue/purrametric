//! Curves at a distance across a surface: the curve whose points lie a length from a curve on the surface, measured
//! along the geodesics that leave it perpendicularly, and such a geodesic itself as a curve. The new boundary of a
//! face that grows on its surface by a distance, and the path of an end of it.
//!
//! **The curve it is measured from** is the curve in the parameter plane over its range, continued beyond each end by
//! the path of the surface that leaves in its direction with its geodesic curvature there ([`Surface::path`]): a
//! line goes on straight and a circle of a plane as that circle, whatever data the curve has beyond its range. Its
//! parameter runs on beyond an end at the speed of that end. Its tangent and its curvature are those of the curve in
//! space where that is known ([`crate::GeometricAlgorithmsPCurve::offsets_along`]): the curve in the parameter plane may
//! turn within a short stretch where the surface has a line across which its first derivatives jump, and its image is as
//! near to the curve there, but not its direction.
//!
//! **A point at a distance** from a place of that curve is the end of the geodesic that leaves it there to the side
//! of the distance ([`Offsets::point`]). The geodesics of neighbouring places run together where the curve bends
//! towards them; where they meet, at a centre of curvature of the curve, its offset is no curve
//! ([`OffsetError::NotRegular`]).
//!
//! **A curve between two feet** ([`Offsets::curve`]) runs from the point at one distance from one place to the point
//! at another distance from another; between them the distance changes in proportion to the length of the curve
//! passed. With one distance it is the offset. It is, in this order:
//!
//! | Curve | Taken where | E.g. |
//! |---|---|---|
//! | the curve itself, moved in the parameter plane | one distance, and every point is that of the curve plus one shift | a line on a plane, a ruling or a circle of a cylinder, a parallel of a sphere |
//! | the circle about the same centre | one distance, the curve is a circle in the parameter plane and every point lies at one radius about its centre | a circle on a plane |
//! | the line of the parameter plane between its ends | every point lies on it at its parameter | a line on a plane between two distances |
//! | a fit of the points, periodic for a closed curve | otherwise | an ellipse on a plane, a curve across a cone |
//!
//! The first three are exact and only optimizations of the last: a candidate is taken where it lies within the
//! accuracy of a fit ([`FIT_ACCURACY`]) of the exact points at every place it is measured at, in space.

use std::borrow::Cow;
use std::cell::Cell;
use std::cmp::Ordering;
use std::sync::Arc;

use pm_geometry::{
    Circle2, Curve, CurveEval, DomainLimit, FIT_SAMPLES_PER_SPAN, Line2, PCurve, PCurveEval, Surface, SurfaceCurve,
    SurfaceEval,
};
use pm_numerics::{
    Comparison, FIT_ACCURACY, LINEAR_RESOLUTION, SolveError, Vec2, Vec3, classify, compare_exact, compare_parameters,
    larger_tolerance, part_bounds,
};

/// Why a curve has no curve at a distance on a surface.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum OffsetError {
    /// The surface ends before the distance, for this reason.
    SurfaceEnds(DomainLimit),
    /// The points form no regular curve: the curve has no tangent at a place, or the distance reaches a centre of its
    /// curvature within the surface on the side it is offset to, where the points run back on themselves.
    NotRegular,
    /// The fit of the points does not reach its accuracy.
    NotConverged,
}

/// The places per span of a curve at which a candidate for its offset is measured: twice those a fit is measured at,
/// the ends of the span among them, so that a candidate is not taken for an agreement at a few places only.
const PLACES_PER_SPAN: usize = 2 * FIT_SAMPLES_PER_SPAN;

/// Whether a distance between a candidate and an exact point is within the accuracy of a fit. A distance is not
/// negative.
fn accurate(miss: f64) -> bool {
    match classify(miss, FIT_ACCURACY) {
        Comparison::Less | Comparison::Within => true,
        Comparison::Greater => false,
    }
}

/// The fit of the curve through the points `point_at` gives over the range of `breaks`, measured in space on
/// `surface`, with its largest deviation; periodic with the `winding` for a closed curve. The failure of a point where
/// one fails, else that the fit does not reach its accuracy.
fn fitted(
    surface: &Surface,
    breaks: Vec<f64>,
    winding: Option<Vec2>,
    point_at: impl Fn(f64) -> Result<Vec2, OffsetError> + Sync,
) -> Result<(PCurve, f64), OffsetError> {
    let failure = Cell::new(None);
    let batch = |ts: &[f64]| {
        let points = pm_trace::map_slots(pm_trace::Module::GeometricAlgorithms, ts, |&t| point_at(t));
        points
            .into_iter()
            .map(|point| {
                point.map_err(|error| {
                    failure.set(Some(error));
                    SolveError::NotConverged
                })
            })
            .collect()
    };
    surface
        .fit_pcurve_batched(breaks, winding, batch)
        .map_err(|_| failure.get().unwrap_or(OffsetError::NotConverged))
}

/// A place of a curve on a surface, as the points at a distance from it need it.
#[derive(Clone, Copy, Debug)]
struct Base {
    uv: Vec2,
    /// The unit tangent of the curve, in space.
    tangent: Vec3,
    /// The normal of the surface.
    normal: Vec3,
    /// The length of the curve per unit of its parameter.
    speed: f64,
    /// The geodesic curvature of the curve: positive where it turns towards normal × tangent, its left.
    curvature: f64,
}

/// A place a curve at a distance starts or ends at: the parameter on the curve it is measured from, and the distance
/// there.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Foot {
    /// The parameter on the curve, also beyond its range.
    pub t: f64,
    /// The distance in mm, signed by the side: positive to the left of the curve (see [`Offsets::point`]).
    pub distance: f64,
}

/// A point at a distance from a place of a curve on a surface ([`Offsets::point`]).
///
/// Invariant: `across` is a unit vector in the tangent plane at `uv`, and `along` is perpendicular to it there.
/// Established by [`Offsets::point`].
///
/// # Cost
/// 72 bytes, `Copy`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct OffsetPoint {
    /// The parameters of the point on the surface, unrolled from those of the place on a periodic surface.
    pub uv: Vec2,
    /// How the point moves in space per unit of the parameter of the curve, at the same distance.
    pub along: Vec3,
    /// How the point moves in space per unit of the signed distance, at the same place: a unit vector.
    pub across: Vec3,
    /// How far apart the points at this distance from neighbouring places lie, per unit of the length of the curve
    /// between the places: 1 on the curve, 0 at a centre of its curvature, negative beyond it.
    pub spread: f64,
}

/// The points and curves at a distance from a curve on a surface ([`crate::GeometricAlgorithmsPCurve::offsets_on`]).
///
/// Invariant: the curve is regular at both ends of its range, where the surface has a normal; `ends` are those places.
/// Established by [`Offsets::new`].
///
/// # Cost
/// Two references and about 200 bytes.
#[derive(Clone, Copy, Debug)]
pub struct Offsets<'a> {
    pcurve: &'a PCurve,
    surface: &'a Surface,
    /// The curve in space, where it is known apart from the one in the parameter plane.
    curve: Option<&'a Curve>,
    t0: f64,
    t1: f64,
    ends: [Base; 2],
}

/// A cubic change of distance on the continuation from a foot to the old end of the Curve.
/// Constructed by [`Offsets::adjustment`] only over a positive length. Its value vanishes at both ends,
/// its derivative at the old end vanishes, and `rise` is the required slope change at the foot times the length.
struct Adjustment {
    foot: f64,
    join: f64,
    rise: f64,
}

impl Adjustment {
    /// The signed distance to add at a sample, zero outside this continuation.
    fn at(&self, t: f64) -> f64 {
        let share = (t - self.foot) / (self.join - self.foot);
        if compare_parameters(share, 0.0) == Comparison::Greater && compare_parameters(share, 1.0) == Comparison::Less {
            self.rise * share * (1.0 - share) * (1.0 - share)
        } else {
            0.0
        }
    }
}

/// Distances from the first foot at the span boundaries of a variable offset. Construction clips the spans to the
/// part of the measured Curve between the feet and includes the constant-speed continuations on either side.
/// The first entry is always the first foot at length zero. The last entry is the second foot at the total length.
struct OffsetLengths<'a> {
    offsets: &'a Offsets<'a>,
    curve: Cow<'a, Curve>,
    sums: Vec<(f64, f64)>,
}

impl<'a> OffsetLengths<'a> {
    /// Measure each complete span once, lifting the PCurve once if there is no separate Curve.
    fn between(offsets: &'a Offsets<'a>, from: f64, to: f64) -> Result<Self, OffsetError> {
        let curve = match offsets.curve {
            Some(curve) => Cow::Borrowed(curve),
            None => Cow::Owned(Curve::Surface(Arc::new(SurfaceCurve::new(
                offsets.surface.clone(),
                offsets.pcurve.clone(),
            )))),
        };
        let lo = offsets.held(from);
        let hi = offsets.held(to);
        let spans = match compare_parameters(lo, hi) {
            Comparison::Less => curve.spans(lo, hi),
            Comparison::Within | Comparison::Greater => Vec::new(),
        };
        let mut sums = Vec::with_capacity(spans.len() + 2);
        let (mut previous, mut length) = (from, 0.0);
        sums.push((from, length));
        for t in spans.into_iter().chain([to]) {
            if compare_exact(previous, t, "skip a repeated endpoint of the clipped spans") == Ordering::Less {
                length += offsets.length(&curve, previous, t)?;
                sums.push((t, length));
                previous = t;
            }
        }
        match classify(length, LINEAR_RESOLUTION) {
            Comparison::Greater => Ok(Self { offsets, curve, sums }),
            Comparison::Within | Comparison::Less => Err(OffsetError::NotRegular),
        }
    }

    /// The length up to a sample between the feet. One binary search and at most one partial span to measure.
    fn to(&self, t: f64) -> Result<f64, OffsetError> {
        let i = self.sums.partition_point(|&(s, _)| {
            compare_exact(
                s,
                t,
                "locate a sample among the ordered parameters of the measured spans",
            ) != Ordering::Greater
        });
        let (start, length) = self.sums[i - 1];
        Ok(length + self.offsets.length(&self.curve, start, t)?)
    }

    /// The sum up to the second foot, including both continuations.
    fn total(&self) -> f64 {
        self.sums.last().expect("the sums include the two feet").1
    }
}

impl<'a> Offsets<'a> {
    /// See [`crate::GeometricAlgorithmsPCurve::offsets_on`].
    pub(crate) fn new(pcurve: &'a PCurve, surface: &'a Surface, t0: f64, t1: f64) -> Result<Offsets<'a>, OffsetError> {
        Offsets::of(pcurve, surface, None, (t0, t1))
    }

    /// See [`crate::GeometricAlgorithmsPCurve::offsets_along`].
    pub(crate) fn along(
        pcurve: &'a PCurve,
        surface: &'a Surface,
        curve: &'a Curve,
        range: (f64, f64),
    ) -> Result<Offsets<'a>, OffsetError> {
        Offsets::of(pcurve, surface, Some(curve), range)
    }

    fn of(
        pcurve: &'a PCurve,
        surface: &'a Surface,
        curve: Option<&'a Curve>,
        (t0, t1): (f64, f64),
    ) -> Result<Offsets<'a>, OffsetError> {
        assert!(
            compare_exact(t0, t1, "the ends of a range as given, checked as the precondition") == Ordering::Less
                && t0.is_finite()
                && t1.is_finite(),
            "a curve is offset over an ascending finite range, got [{t0}, {t1}]"
        );
        Ok(Offsets {
            pcurve,
            surface,
            curve,
            t0,
            t1,
            ends: [within(pcurve, surface, curve, t0)?, within(pcurve, surface, curve, t1)?],
        })
    }

    /// The place at the parameter `t` of the curve: within its range that of the curve, beyond an end that of the
    /// path that continues it there.
    fn base(&self, t: f64) -> Result<Base, OffsetError> {
        let before =
            compare_exact(t, self.t0, "a parameter against the start of the range of its curve") == Ordering::Less;
        let beyond =
            compare_exact(t, self.t1, "a parameter against the end of the range of its curve") == Ordering::Greater;
        // Before the start the path runs against the curve: its direction and its curvature are those of the curve
        // seen from the other side.
        let (end, back, parameter) = match (before, beyond) {
            (false, false) => return within(self.pcurve, self.surface, self.curve, t),
            (true, _) => (self.ends[0], -1.0, self.t0 - t),
            (_, true) => (self.ends[1], 1.0, t - self.t1),
        };
        let reached = self
            .surface
            .path(
                end.uv,
                end.tangent * back,
                end.curvature * back,
                parameter * end.speed,
                0.0,
            )
            .map_err(OffsetError::SurfaceEnds)?;
        let normal = self
            .surface
            .derivatives(reached.uv.x, reached.uv.y, 1)
            .normal()
            .ok_or(OffsetError::SurfaceEnds(DomainLimit::Pole))?;
        Ok(Base {
            uv: reached.uv,
            tangent: reached.direction * back,
            normal,
            ..end
        })
    }

    /// The point at the distance `distance` from the place of the curve at `t`: the end of the geodesic that leaves
    /// the place perpendicularly to the curve, to its left for a positive distance (towards normal × tangent, the
    /// normal that of the surface) and to its right for a negative one. For a `t` beyond the range of the curve the
    /// place lies on the path that continues it (see the module).
    ///
    /// # Parameters
    /// - `t`: the parameter of the place, also beyond the range.
    /// - `distance`: the distance in mm, signed by the side.
    ///
    /// # Returns
    /// The point with how it moves with the place and with the distance ([`OffsetPoint`]).
    ///
    /// # Preconditions
    /// `t` and `distance` are finite; within the range the curve is regular at `t`.
    ///
    /// # Errors
    /// [`OffsetError::SurfaceEnds`] where the surface ends on the way; [`OffsetError::NotRegular`] where the curve has
    /// no tangent at the place.
    ///
    /// # Cost
    /// One geodesic ([`Surface::path`]); beyond the range a path to the place as well.
    pub fn point(&self, t: f64, distance: f64) -> Result<OffsetPoint, OffsetError> {
        let base = self.base(t)?;
        let left = base.normal.cross(base.tangent);
        let side = match compare_exact(distance, 0.0, "a signed distance as given: its sign names the side") {
            Ordering::Greater => 1.0,
            Ordering::Less => -1.0,
            Ordering::Equal => {
                return Ok(OffsetPoint {
                    uv: base.uv,
                    along: base.tangent * base.speed,
                    across: left,
                    spread: 1.0,
                });
            }
        };
        // To its left the neighbours of a curve that turns left run together, to its right apart.
        let end = self
            .surface
            .path(base.uv, left * side, 0.0, distance.abs(), -base.curvature * side)
            .map_err(OffsetError::SurfaceEnds)?;
        let normal = self
            .surface
            .derivatives(end.uv.x, end.uv.y, 1)
            .normal()
            .ok_or(OffsetError::SurfaceEnds(DomainLimit::Pole))?;
        Ok(OffsetPoint {
            uv: end.uv,
            along: end.direction.cross(normal) * (side * base.speed * end.spread),
            across: end.direction * side,
            spread: end.spread,
        })
    }

    /// The parameter on the original range, held at the nearest end on the continuations.
    fn held(&self, t: f64) -> f64 {
        pm_numerics::clamp_exact(t, self.t0, self.t1, "a parameter held to the range of its curve")
    }

    /// The length of the curve it is measured from between two parameters `a` ≤ `b`, also beyond its range: what of
    /// [a, b] lies before the range at the speed of its start, what lies within it along the curve, and what lies
    /// beyond it at the speed of its end.
    fn length(&self, curve: &Curve, a: f64, b: f64) -> Result<f64, OffsetError> {
        let (lo, hi) = (self.held(a), self.held(b));
        let inside = match compare_parameters(lo, hi) {
            Comparison::Less => curve.length(lo, hi).map_err(|_| OffsetError::NotConverged)?,
            Comparison::Within | Comparison::Greater => 0.0,
        };
        // Up to the start of the range, and from its end on; empty where [a, b] does not reach there.
        let before = pm_numerics::smaller_exact(b, self.t0, "the end of a stretch against the start of the range") - a;
        let beyond = b - pm_numerics::larger_exact(a, self.t1, "the start of a stretch against the end of the range");
        let stretch =
            |width: f64| pm_numerics::larger_exact(width, 0.0, "the width of a stretch, none where it is empty");
        Ok(stretch(before) * self.ends[0].speed + inside + stretch(beyond) * self.ends[1].speed)
    }

    /// The curve between two feet: from the point at the distance of `from` from its place to the point at the
    /// distance of `to` from its place, the distance between them changing in proportion to the length of the curve
    /// passed; with one distance the offset of the curve by it. In the parameter plane of the surface, with the
    /// parameter of the curve it is measured from. A closed curve gets a closed one.
    ///
    /// # Parameters
    /// - `from`: the foot where the curve starts, before `to` on the curve; also beyond its range.
    /// - `to`: the foot where it ends; also beyond the range.
    /// - `closed`: the range of the curve is one period of a closed curve and the feet are its ends, with one
    ///   distance.
    ///
    /// # Returns
    /// The curve over [`from.t`, `to.t`] and its largest deviation from the exact points at the places it was measured
    /// at, in space, at most [`FIT_ACCURACY`]. For a distance of zero over the range of the curve the curve itself.
    ///
    /// # Preconditions
    /// `from.t` < `to.t`, both finite; the curve lies in the domain of the surface over its range and is regular
    /// there; for `closed` as said.
    ///
    /// # Errors
    /// [`OffsetError::SurfaceEnds`] where the surface ends before a point; [`OffsetError::NotRegular`] where the points
    /// form no regular curve: at a place the neighbouring points do not lie apart by more than the linear resolution
    /// per unit of the larger distance (a centre of curvature of the curve); [`OffsetError::NotConverged`] where the
    /// fit does not reach its accuracy.
    ///
    /// # Cost
    /// A geodesic per place, [`PLACES_PER_SPAN`] places per span of the curve; for a fit those of its rounds as well.
    /// For variable distances, O(n) measured lengths and storage for n spans, then a binary search and at most
    /// one partial span per place.
    pub fn curve(&self, from: Foot, to: Foot, closed: bool) -> Result<(PCurve, f64), OffsetError> {
        self.between(from, to, closed, [None; 2])
    }

    /// As [`Self::curve`] for an open Curve meeting a continued side at either end. Each optional pair gives
    /// the unit tangent of the side at the original and the new corner, both pointing back along the side.
    /// On a continuation where the offset would leave the new corner on the wrong side, restore the original
    /// angle with a cubic change of distance. The distance law on the original Curve stays unchanged.
    ///
    /// # Preconditions
    /// As for [`Self::curve`]. The supplied directions are unit tangents, in order of increasing Curve parameter
    /// for the two corners.
    ///
    /// # Errors
    /// As for [`Self::curve`], also [`OffsetError::NotRegular`] if the angle requires running backwards.
    ///
    /// # Cost
    /// That of [`Self::curve`] and at most one extra offset point per supplied side.
    pub fn curve_with_sides(
        &self,
        from: Foot,
        to: Foot,
        sides: [Option<[Vec3; 2]>; 2],
    ) -> Result<(PCurve, f64), OffsetError> {
        assert!(
            sides.iter().flatten().flatten().all(|v| v.is_unit()),
            "side tangents must be unit vectors"
        );
        self.between(from, to, false, sides)
    }

    /// The change of slope at one corner, measured per unit of length of the continuation into the Curve.
    /// A signed turn is resolved over the length on which that change can act.
    fn adjustment(
        &self,
        end: usize,
        feet: [Foot; 2],
        side: Option<[Vec3; 2]>,
        rate: f64,
    ) -> Result<Option<Adjustment>, OffsetError> {
        let Some([old, new]) = side else { return Ok(None) };
        let base = self.ends[end];
        let foot = feet[end];
        let (join, into) = if end == 0 { (self.t0, 1.0) } else { (self.t1, -1.0) };
        if compare_parameters(feet[0].t, join) != Comparison::Less
            || compare_parameters(join, feet[1].t) != Comparison::Less
        {
            return Ok(None);
        }
        let length = (join - foot.t) * into * base.speed;
        let original = base.tangent * into;
        let turn = old.cross(original).dot(base.normal);
        let before = classify(turn * length, LINEAR_RESOLUTION);
        if before == Comparison::Within {
            return Ok(None);
        }
        let at = self.point(foot.t, foot.distance)?;
        let forward = at.along.normalized().ok_or(OffsetError::NotRegular)? * into;
        let normal = forward.cross(at.across) * into;
        let tangent = (forward * at.spread + at.across * (rate * into))
            .normalized()
            .ok_or(OffsetError::NotRegular)?;
        if classify(new.cross(tangent).dot(normal) * length, LINEAR_RESOLUTION) == before {
            return Ok(None);
        }
        // Rotate the side through the old signed angle. The longitudinal component is fixed by the
        // spread of the geodesics. Only the component across them can change with the slope of the distance.
        let goal = new * old.dot(original) + normal.cross(new) * turn;
        let along = goal.dot(forward);
        match classify(along * length, LINEAR_RESOLUTION) {
            Comparison::Greater => {
                let slope = at.spread * goal.dot(at.across) / along;
                Ok(Some(Adjustment {
                    foot: foot.t,
                    join,
                    rise: (slope - rate * into) * length,
                }))
            }
            Comparison::Less | Comparison::Within => Err(OffsetError::NotRegular),
        }
    }

    /// The common fit of an offset between two feet, with optional corner conditions.
    fn between(
        &self,
        from: Foot,
        to: Foot,
        closed: bool,
        sides: [Option<[Vec3; 2]>; 2],
    ) -> Result<(PCurve, f64), OffsetError> {
        assert!(
            compare_exact(
                from.t,
                to.t,
                "the parameters of two feet as given, checked as the precondition"
            ) == Ordering::Less,
            "a curve runs between two feet in the order of its curve, got {from:?} and {to:?}"
        );
        let one = compare_exact(
            from.distance,
            to.distance,
            "two distances as given: exactly equal for an offset by one distance",
        ) == Ordering::Equal;
        let whole = compare_exact(from.t, self.t0, "a foot as given against the start of the range") == Ordering::Equal
            && compare_exact(to.t, self.t1, "a foot as given against the end of the range") == Ordering::Equal;
        assert!(
            !closed || (one && whole),
            "a closed curve is offset whole, by one distance"
        );
        let unshifted = one
            && compare_exact(from.distance, 0.0, "a distance as given: exactly zero offsets nothing")
                == Ordering::Equal;
        if unshifted && whole {
            return Ok((self.pcurve.clone(), 0.0));
        }
        let lengths = (!one).then(|| OffsetLengths::between(self, from.t, to.t)).transpose()?;
        let lever = pm_numerics::larger_exact(
            from.distance.abs(),
            to.distance.abs(),
            "the magnitudes of two distances, the larger of which is the lever",
        );
        let rate = lengths
            .as_ref()
            .map_or(0.0, |l| (to.distance - from.distance) / l.total());
        let changes = [
            self.adjustment(0, [from, to], sides[0], rate)?,
            self.adjustment(1, [from, to], sides[1], rate)?,
        ];
        let point_at = |t: f64| -> Result<Vec2, OffsetError> {
            let mut distance = match &lengths {
                None => from.distance,
                Some(lengths) => from.distance + (to.distance - from.distance) * (lengths.to(t)? / lengths.total()),
            };
            for change in changes.iter().flatten() {
                distance += change.at(t);
            }
            let point = self.point(t, distance)?;
            // Neighbouring points apart by no more than the linear resolution over the lever: the curve stands still
            // there or has turned back.
            // At zero distance the path has unit spread. There is no offset whose neighbours could coalesce.
            if unshifted {
                return Ok(point.uv);
            }
            match classify(point.spread * lever, LINEAR_RESOLUTION) {
                Comparison::Greater => Ok(point.uv),
                Comparison::Within | Comparison::Less => Err(OffsetError::NotRegular),
            }
        };
        // The spans of the curve within its range, and the stretches beyond it as one span each.
        let held = |t| self.held(t);
        let mut breaks = match compare_parameters(held(from.t), held(to.t)) {
            Comparison::Less => self.pcurve.spans(held(from.t), held(to.t)),
            Comparison::Within | Comparison::Greater => vec![from.t, to.t],
        };
        if compare_parameters(from.t, breaks[0]) == Comparison::Less {
            breaks.insert(0, from.t);
        }
        if compare_parameters(breaks[breaks.len() - 1], to.t) == Comparison::Less {
            breaks.push(to.t);
        }
        let mut places = Vec::with_capacity(breaks.len() * PLACES_PER_SPAN);
        for span in breaks.windows(2) {
            places.extend(part_bounds(span[0], span[1], PLACES_PER_SPAN).skip(usize::from(!places.is_empty())));
        }
        let in_space = |uv: Vec2| self.surface.eval(uv.x, uv.y);
        // The largest distance in space of a candidate from the points at the places, if it stays within the accuracy.
        let measured = |candidate: &PCurve| -> Result<Option<f64>, OffsetError> {
            let mut worst = 0.0;
            for &t in &places {
                let miss = in_space(candidate.eval(t)).dist(in_space(point_at(t)?));
                if !accurate(miss) {
                    return Ok(None);
                }
                worst = larger_tolerance(worst, miss);
            }
            Ok(Some(worst))
        };
        let first = point_at(from.t)?;
        // The curve over the range asked for, wherever it has a form of its own there.
        let natural = self.pcurve.domain(from.t, to.t);
        let reaches = natural.range.is_some_and(|range| {
            compare_parameters(range.lo(), from.t) != Comparison::Greater
                && compare_parameters(range.hi(), to.t) != Comparison::Less
        });
        if one && reaches {
            let moved = self.pcurve.shifted(first - self.pcurve.eval(from.t));
            if let Some(deviation) = measured(&moved)? {
                return Ok((moved, deviation));
            }
            if let PCurve::Circle2(circle) = self.pcurve {
                let radius = (first - circle.frame().origin()).length();
                let positive = compare_exact(radius, 0.0, "a distance, not negative: zero is a circle of one point");
                if positive == Ordering::Greater {
                    let about = PCurve::Circle2(Circle2::new(*circle.frame(), radius));
                    if let Some(deviation) = measured(&about)? {
                        return Ok((about, deviation));
                    }
                }
            }
        }
        if !closed {
            // The line of the parameter plane through the first and the last point, run so that it is at each at its
            // parameter; measured only where it also holds the point half way, which a curve that is no line misses.
            let rate = (point_at(to.t)? - first) * (1.0 / (to.t - from.t));
            let line = PCurve::Line2(Line2::new(first - rate * from.t, rate));
            let moves = compare_exact(
                rate.length(),
                0.0,
                "a length, not negative: zero where both points are one",
            ) == Ordering::Greater;
            let middle = (from.t + to.t) / 2.0;
            if moves
                && accurate(in_space(line.eval(middle)).dist(in_space(point_at(middle)?)))
                && let Some(deviation) = measured(&line)?
            {
                return Ok((line, deviation));
            }
        }
        // Exactly whole periods of the surface, none for a curve that winds around none: the ends of the curve tell
        // them only up to rounding, and a curve that moves by a rounding error per period does not repeat.
        let winding = closed.then(|| {
            let moved = self.pcurve.eval(self.t1) - self.pcurve.eval(self.t0);
            self.surface.unrolled(Vec2::ZERO, moved)
        });
        // Where the curve itself crosses a kink of the surface its geodesic curvature jumps, and with it the speed of the
        // points at a distance from it.
        let own = |t: f64| Ok(self.pcurve.eval(held(t)));
        let breaks = self
            .surface
            .breaks_at_kinks(breaks, &own)
            .expect("the places of a curve have no failure");
        fitted(self.surface, breaks, winding, point_at)
    }
}

/// The place of the curve `pcurve` on `surface` at a parameter within its range, with the derivatives of `curve`, the
/// same curve in space at the same parameters, where it is given.
fn within(pcurve: &PCurve, surface: &Surface, curve: Option<&Curve>, t: f64) -> Result<Base, OffsetError> {
    let uv = pcurve.eval(t);
    let d = surface.derivatives(uv.x, uv.y, 2);
    let normal = d.normal().ok_or(OffsetError::SurfaceEnds(DomainLimit::Pole))?;
    let (first, second) = match curve {
        Some(curve) => {
            let c = curve.derivatives(t, 2);
            (c.at(1), c.at(2))
        }
        None => {
            let c = pcurve.derivatives(t, 2);
            let (du, dv) = (c.at(1).x, c.at(1).y);
            let bend = d.at(2, 0) * (du * du) + d.at(1, 1) * (2.0 * du * dv) + d.at(0, 2) * (dv * dv);
            (d.image(c.at(1)), bend + d.image(c.at(2)))
        }
    };
    let tangent = first.normalized().ok_or(OffsetError::NotRegular)?;
    let speed = first.length();
    Ok(Base {
        uv,
        tangent,
        normal,
        speed,
        curvature: second.dot(normal.cross(tangent)) / (speed * speed),
    })
}

/// See [`crate::GeometricAlgorithmsSurface::geodesic_curve`].
pub(crate) fn geodesic_curve(
    surface: &Surface,
    from: Vec2,
    direction: Vec3,
    length: f64,
) -> Result<(PCurve, f64), OffsetError> {
    let end_at = |s: f64| surface.geodesic(from, direction, s).map_err(OffsetError::SurfaceEnds);
    let end = end_at(length)?;
    let in_space = |uv: Vec2| surface.eval(uv.x, uv.y);
    // A line of the parameter plane from the start to the end, run at the speed that reaches the end after the length:
    // exact where the rate of the geodesic is constant.
    let line = PCurve::Line2(Line2::new(from, (end - from) * (1.0 / length)));
    let mut worst = 0.0;
    let mut straight = true;
    for s in part_bounds(0.0, length, PLACES_PER_SPAN) {
        let miss = in_space(line.eval(s)).dist(in_space(end_at(s)?));
        straight &= accurate(miss);
        worst = larger_tolerance(worst, miss);
    }
    if straight {
        return Ok((line, worst));
    }
    fitted(surface, vec![0.0, length], None, end_at)
}

#[cfg(test)]
mod tests {
    use std::f64::consts::{FRAC_PI_2, PI};

    use super::*;
    use pm_geometry::{Cone, Cylinder, Ellipse2, Frame, Frame2, NurbsCurve2, Plane, Sphere};

    fn frame() -> Frame {
        Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel")
    }

    fn axes(origin: Vec2) -> Frame2 {
        Frame2::new(origin, Vec2::new(1.0, 0.0), Vec2::new(0.0, 1.0))
    }

    /// The largest distance in space between the offset `offset` and the ends of the geodesics from `base`, at places
    /// between those the offset was built from.
    fn miss(surface: &Surface, base: &PCurve, offset: &PCurve, (t0, t1): (f64, f64), distance: f64) -> f64 {
        let mut worst: f64 = 0.0;
        for t in part_bounds(t0, t1, 37) {
            let uv = base.eval(t);
            let d = surface.derivatives(uv.x, uv.y, 1);
            let along = d.image(base.derivatives(t, 1).at(1)).normalized().expect("regular");
            let across = d.normal().expect("regular").cross(along) * distance.signum();
            let end = surface
                .geodesic(uv, across, distance.abs())
                .expect("the surface goes on");
            let at = offset.eval(t);
            worst = worst.max(surface.eval(at.x, at.y).dist(surface.eval(end.x, end.y)));
        }
        worst
    }

    /// The curve at `distance` from `pcurve` over [t0, t1], and its deviation.
    fn offset_on(
        pcurve: &PCurve,
        surface: &Surface,
        t0: f64,
        t1: f64,
        distance: f64,
    ) -> Result<(PCurve, f64), OffsetError> {
        let (from, to) = (Foot { t: t0, distance }, Foot { t: t1, distance });
        Offsets::new(pcurve, surface, t0, t1)?.curve(from, to, false)
    }

    #[test]
    fn a_line_on_a_plane_moves_to_its_side() {
        // Along +u: to the left lies +v.
        let plane = Surface::Plane(Plane::new(frame()));
        let line = PCurve::Line2(Line2::new(Vec2::new(1.0, 2.0), Vec2::new(1.0, 0.0)));
        let (left, deviation) = offset_on(&line, &plane, 0.0, 5.0, 3.0).expect("the plane goes on");
        assert_eq!(
            left,
            PCurve::Line2(Line2::new(Vec2::new(1.0, 5.0), Vec2::new(1.0, 0.0)))
        );
        assert!(deviation < 1e-9);
        let (right, _) = offset_on(&line, &plane, 0.0, 5.0, -3.0).expect("the plane goes on");
        assert_eq!(
            right,
            PCurve::Line2(Line2::new(Vec2::new(1.0, -1.0), Vec2::new(1.0, 0.0)))
        );
        // No distance: the curve itself.
        assert_eq!(offset_on(&line, &plane, 0.0, 5.0, 0.0), Ok((line, 0.0)));
    }

    #[test]
    fn a_circle_on_a_plane_grows_or_shrinks_about_its_centre() {
        let plane = Surface::Plane(Plane::new(frame()));
        let circle = PCurve::Circle2(Circle2::new(axes(Vec2::new(1.0, 1.0)), 2.0));
        // Counterclockwise the centre lies to the left.
        let (inner, _) = offset_on(&circle, &plane, 0.0, PI, 0.5).expect("the plane goes on");
        assert_eq!(inner, PCurve::Circle2(Circle2::new(axes(Vec2::new(1.0, 1.0)), 1.5)));
        let (outer, _) = offset_on(&circle, &plane, 0.0, PI, -0.5).expect("the plane goes on");
        assert_eq!(outer, PCurve::Circle2(Circle2::new(axes(Vec2::new(1.0, 1.0)), 2.5)));
        // Beyond the centre the ends run back on themselves as a circle again: a circle of radius 1 run the other
        // way is no circle of this frame at this parameter, and the offset is not the circle about the centre.
        assert!(!matches!(
            offset_on(&circle, &plane, 0.0, PI, 3.0),
            Ok((PCurve::Circle2(_), _))
        ));
    }

    #[test]
    fn a_ruling_of_a_cylinder_moves_around_it_by_the_length_of_the_arc() {
        // Radius 20: 10 mm around are half a radian.
        let cylinder = Surface::Cylinder(Cylinder::new(frame(), 20.0));
        let ruling = PCurve::Line2(Line2::new(Vec2::new(0.0, 0.0), Vec2::new(0.0, 1.0)));
        let d = cylinder.derivatives(0.0, 0.0, 1);
        // The side of +u, by the normal of the surface.
        let towards_u = d.normal().expect("regular").cross(d.at(0, 1)).dot(d.at(1, 0)).signum();
        let (moved, deviation) = offset_on(&ruling, &cylinder, 0.0, 30.0, 10.0 * towards_u).expect("goes on");
        let PCurve::Line2(line) = &moved else {
            panic!("a ruling moves to a ruling, got {moved:?}");
        };
        assert!((line.origin() - Vec2::new(0.5, 0.0)).length() < 1e-12 && line.direction() == Vec2::new(0.0, 1.0));
        assert!(deviation < 1e-8);
    }

    #[test]
    fn a_parallel_of_a_sphere_moves_to_another_parallel() {
        // The equator of the unit sphere, moved 0.3 towards a pole: the parallel at the latitude 0.3.
        let sphere = Surface::Sphere(Sphere::new(frame(), 1.0));
        let equator = PCurve::Line2(Line2::new(Vec2::new(0.0, 0.0), Vec2::new(1.0, 0.0)));
        let (parallel, _) = offset_on(&equator, &sphere, 0.0, 2.0, 0.3).expect("no pole on the way");
        let PCurve::Line2(line) = &parallel else {
            panic!("a parallel is a line of the parameter plane, got {parallel:?}");
        };
        assert!((line.origin().y.abs() - 0.3).abs() < 1e-9 && line.direction() == Vec2::new(1.0, 0.0));
        assert!(miss(&sphere, &equator, &parallel, (0.0, 2.0), 0.3) < 1e-8);
    }

    #[test]
    fn an_ellipse_on_a_plane_has_a_fitted_offset_that_is_no_ellipse() {
        let plane = Surface::Plane(Plane::new(frame()));
        let ellipse = PCurve::Ellipse2(Ellipse2::new(axes(Vec2::ZERO), 5.0, 3.0));
        let (offset, deviation) = offset_on(&ellipse, &plane, 0.0, FRAC_PI_2, -1.0).expect("the plane goes on");
        assert!(matches!(offset, PCurve::Nurbs2(_)));
        assert!(deviation <= FIT_ACCURACY);
        // At the vertices the offset lies the distance beyond them.
        assert!((offset.eval(0.0) - Vec2::new(6.0, 0.0)).length() < 2.0 * FIT_ACCURACY);
        assert!((offset.eval(FRAC_PI_2) - Vec2::new(0.0, 4.0)).length() < 2.0 * FIT_ACCURACY);
        assert!(miss(&plane, &ellipse, &offset, (0.0, FRAC_PI_2), -1.0) < 2.0 * FIT_ACCURACY);
    }

    #[test]
    fn a_ruling_of_a_cone_has_a_fitted_offset_at_its_distance() {
        // Unrolled, the offset of a ruling is the parallel line, which is no ruling.
        let cone = Surface::Cone(Cone::new(frame(), 5.0, 0.4));
        let ruling = PCurve::Line2(Line2::new(Vec2::new(0.2, 0.0), Vec2::new(0.0, 1.0)));
        let (offset, deviation) = offset_on(&ruling, &cone, 1.0, 6.0, 1.5).expect("away from the apex");
        assert!(matches!(offset, PCurve::Nurbs2(_)) && deviation <= FIT_ACCURACY);
        assert!(miss(&cone, &ruling, &offset, (1.0, 6.0), 1.5) < 2.0 * FIT_ACCURACY);
    }

    #[test]
    fn a_fit_wholly_on_one_continuation_covers_only_the_requested_interval() {
        let cone = Surface::Cone(Cone::new(frame(), 5.0, 0.4));
        let ruling = PCurve::Line2(Line2::new(Vec2::new(0.2, 0.0), Vec2::new(0.0, 1.0)));
        let offsets = Offsets::new(&ruling, &cone, 1., 6.).unwrap();
        for (a, b) in [(-2., -1.), (7., 8.)] {
            let from = Foot { t: a, distance: 1.5 };
            let to = Foot { t: b, distance: 1. };
            let (curve, err) = offsets.curve(from, to, false).unwrap();
            let PCurve::Nurbs2(spline) = &curve else {
                panic!("the offset is curved on the cone")
            };
            assert_eq!(spline.knots().range(), (a, b));
            assert!(err <= FIT_ACCURACY);
            for foot in [from, to] {
                let exact = offsets.point(foot.t, foot.distance).unwrap().uv;
                assert!((curve.eval(foot.t) - exact).length() < FIT_ACCURACY);
            }
        }
    }

    #[test]
    fn a_curve_goes_on_beyond_its_ends_with_its_curvature() {
        let plane = Surface::Plane(Plane::new(frame()));
        // A line goes on straight, at its speed.
        let line = PCurve::Line2(Line2::new(Vec2::ZERO, Vec2::new(2.0, 0.0)));
        let offsets = Offsets::new(&line, &plane, 0.0, 5.0).expect("regular");
        assert!((offsets.point(6.0, 3.0).expect("the plane goes on").uv - Vec2::new(12.0, 3.0)).length() < 1e-12);
        assert!((offsets.point(-1.0, -1.0).expect("the plane goes on").uv - Vec2::new(-2.0, -1.0)).length() < 1e-12);
        // A circle goes on as that circle; to the right of one run counterclockwise lies its outside.
        let circle = PCurve::Circle2(Circle2::new(axes(Vec2::ZERO), 2.0));
        let offsets = Offsets::new(&circle, &plane, 0.0, 1.0).expect("regular");
        let on = offsets.point(1.5, 0.0).expect("the plane goes on").uv;
        assert!((on - circle.eval(1.5)).length() < 1e-8, "{on:?}");
        let outside = offsets.point(-0.5, -0.5).expect("the plane goes on").uv;
        assert!((outside - circle.eval(-0.5) * 1.25).length() < 1e-8, "{outside:?}");
        // An ellipse goes on as the circle that fits it at its end, not as the ellipse: at the end of the short axis
        // of the semi-axes 5 and 3 that circle has the radius 5² / 3, and the parameter runs on at the speed 5 there.
        let ellipse = PCurve::Ellipse2(Ellipse2::new(axes(Vec2::ZERO), 5.0, 3.0));
        let offsets = Offsets::new(&ellipse, &plane, 0.0, FRAC_PI_2).expect("regular");
        let radius = 25.0 / 3.0;
        let turned = 0.2 * 5.0 / radius;
        let expected = Vec2::new(
            -radius * pm_numerics::sin(turned),
            3.0 - radius + radius * pm_numerics::cos(turned),
        );
        let beyond = offsets.point(FRAC_PI_2 + 0.2, 0.0).expect("the plane goes on").uv;
        assert!((beyond - expected).length() < 1e-8, "{beyond:?} for {expected:?}");
        assert!(
            (beyond - ellipse.eval(FRAC_PI_2 + 0.2)).length() > 1e-3,
            "off the ellipse"
        );
    }

    #[test]
    fn an_unshifted_interval_can_lie_on_either_continuation_of_the_base() {
        let plane = Surface::Plane(Plane::new(frame()));
        let ellipse = PCurve::Ellipse2(Ellipse2::new(axes(Vec2::ZERO), 5.0, 3.0));
        let offsets = Offsets::new(&ellipse, &plane, 0.0, FRAC_PI_2).expect("regular");
        let foot = |t| Foot { t, distance: 0.0 };
        for (start, end) in [(-0.2, 0.0), (0.0, FRAC_PI_2), (FRAC_PI_2, FRAC_PI_2 + 0.2)] {
            let (path, _) = offsets.curve(foot(start), foot(end), false).expect("regular arc");
            for t in part_bounds(start, end, PLACES_PER_SPAN) {
                let on = offsets.point(t, 0.0).expect("the plane goes on");
                assert!((path.eval(t) - on.uv).length() <= FIT_ACCURACY);
            }
        }
    }

    #[test]
    fn measured_spans_agree_with_the_whole_path_inside_and_beyond_the_curve() {
        let plane = Surface::Plane(Plane::new(frame()));
        let (spline, _) = NurbsCurve2::fit(
            vec![0., 1., 2., 3.],
            |t| Ok(Vec2::new(t, t * t)),
            |_, p, q| (p - q).length(),
        )
        .unwrap();
        let base = PCurve::Nurbs2(Arc::new(spline));
        let lifted = Curve::Surface(Arc::new(SurfaceCurve::new(plane.clone(), base.clone())));
        for offsets in [
            Offsets::new(&base, &plane, 0., 3.).unwrap(),
            Offsets::along(&base, &plane, &lifted, (0., 3.)).unwrap(),
        ] {
            for (a, b) in [(-1., 4.), (0., 3.), (0.5, 2.5), (-2., -1.), (4., 5.)] {
                let lengths = OffsetLengths::between(&offsets, a, b).unwrap();
                for t in part_bounds(a, b, 20) {
                    let direct = offsets.length(&lifted, a, t).unwrap();
                    assert!((lengths.to(t).unwrap() - direct).abs() < FIT_ACCURACY);
                }
                assert!((lengths.total() - offsets.length(&lifted, a, b).unwrap()).abs() < FIT_ACCURACY);
            }
        }
    }

    #[test]
    fn continuation_angles_are_restored_only_where_the_side_would_cross_the_offset() {
        let plane = Surface::Plane(Plane::new(frame()));
        let line = PCurve::Line2(Line2::new(Vec2::ZERO, Vec2::new(1., 0.)));
        let offsets = Offsets::new(&line, &plane, 0., 4.).unwrap();
        let from = Foot { t: -1., distance: -1. };
        let to = Foot { t: 5., distance: -1. };
        let directions = |x: Vec3| {
            [
                (x - Vec3::Y).normalized().unwrap(),
                (x * 3. + Vec3::Y).normalized().unwrap(),
            ]
        };
        let sides = [Some(directions(Vec3::X)), Some(directions(-Vec3::X))];
        let (adjusted, err) = offsets.curve_with_sides(from, to, sides).unwrap();
        assert!(err <= FIT_ACCURACY);
        // The new side has slope 1/3 and the original corner angle is 45 degrees. The tangent of
        // their sum is 2. At the opposite end the derivative in the Curve parameter changes sign.
        for (t, slope) in [(-1., 2.), (5., -2.)] {
            let d = adjusted.derivative(t);
            assert!((d.y / d.x - slope).abs() < LINEAR_RESOLUTION);
        }
        for t in [-1., 0., 1., 2., 3., 4., 5.] {
            assert!(adjusted.eval(t).coincides(Vec2::new(t, -1.), FIT_ACCURACY));
        }
        let unchanged = sides.map(|s| s.map(|[old, _]| [old, old]));
        assert_eq!(
            offsets.curve_with_sides(from, to, unchanged),
            offsets.curve(from, to, false)
        );
        let backwards = [Some([directions(Vec3::X)[0], Vec3::Y]), None];
        assert_eq!(
            offsets.curve_with_sides(from, to, backwards),
            Err(OffsetError::NotRegular)
        );
    }

    #[test]
    fn between_two_feet_the_distance_changes_evenly() {
        // A line along +u from 0 to 10: from 3 to its left at u = 2 to 5 at u = 12, beyond its end.
        let plane = Surface::Plane(Plane::new(frame()));
        let line = PCurve::Line2(Line2::new(Vec2::ZERO, Vec2::new(1.0, 0.0)));
        let offsets = Offsets::new(&line, &plane, 0.0, 10.0).expect("regular");
        let (from, to) = (Foot { t: 2.0, distance: 3.0 }, Foot { t: 12.0, distance: 5.0 });
        let (rising, deviation) = offsets.curve(from, to, false).expect("the plane goes on");
        assert!(
            matches!(rising, PCurve::Line2(_)),
            "a line between two distances is a line"
        );
        assert!(deviation <= FIT_ACCURACY);
        for t in [2.0, 4.5, 7.0, 10.0, 11.0, 12.0] {
            let expected = Vec2::new(t, 3.0 + 2.0 * (t - 2.0) / 10.0);
            assert!((rising.eval(t) - expected).length() < 2.0 * FIT_ACCURACY, "at {t}");
        }
        // With one distance between two feet beyond the ends: the line moved, exactly.
        let (from, to) = (
            Foot {
                t: -1.0,
                distance: -2.0,
            },
            Foot {
                t: 11.0,
                distance: -2.0,
            },
        );
        let (moved, deviation) = offsets.curve(from, to, false).expect("the plane goes on");
        assert_eq!(
            moved,
            PCurve::Line2(Line2::new(Vec2::new(0.0, -2.0), Vec2::new(1.0, 0.0)))
        );
        assert!(deviation < 1e-12);
    }

    #[test]
    fn a_curve_between_two_feet_ends_at_the_points_of_its_feet() {
        // A quarter of an ellipse, whose speed changes along it, between a foot before its start and one beyond its
        // end, at two distances: the curve ends at the points at those distances from those places.
        let plane = Surface::Plane(Plane::new(frame()));
        let ellipse = PCurve::Ellipse2(Ellipse2::new(axes(Vec2::ZERO), 5.0, 3.0));
        let offsets = Offsets::new(&ellipse, &plane, 0.0, FRAC_PI_2).expect("regular");
        let (from, to) = (
            Foot {
                t: -0.1,
                distance: -1.0,
            },
            Foot {
                t: FRAC_PI_2 + 0.2,
                distance: -2.5,
            },
        );
        let (curve, deviation) = offsets.curve(from, to, false).expect("the plane goes on");
        assert!(deviation <= FIT_ACCURACY);
        for foot in [from, to] {
            let exact = offsets.point(foot.t, foot.distance).expect("the plane goes on").uv;
            assert!(
                (curve.eval(foot.t) - exact).length() < 2.0 * FIT_ACCURACY,
                "at {}",
                foot.t
            );
        }
        // At a place within the range the distance has changed by the share of the length passed.
        let lifted = Curve::Surface(Arc::new(SurfaceCurve::new(plane.clone(), ellipse.clone())));
        let length = |a: f64, b: f64| offsets.length(&lifted, a, b).expect("converges");
        let share = length(from.t, 0.9) / length(from.t, to.t);
        let exact = offsets.point(0.9, -1.0 - 1.5 * share).expect("the plane goes on").uv;
        assert!((curve.eval(0.9) - exact).length() < 2.0 * FIT_ACCURACY);
        // The stretches before and beyond the range count at the speeds of its ends, 3 and 5.
        assert!((length(-0.1, -0.04) - 0.06 * 3.0).abs() < 1e-12);
        assert!((length(FRAC_PI_2 + 0.1, FRAC_PI_2 + 0.2) - 0.1 * 5.0).abs() < 1e-12);
        assert!(
            (length(-0.1, 0.0) + length(0.0, FRAC_PI_2) + length(FRAC_PI_2, FRAC_PI_2 + 0.2)
                - length(-0.1, FRAC_PI_2 + 0.2))
            .abs()
                < 1e-9
        );
    }

    /// A closed curve around a cylinder of radius 5 that rises and falls twice by 0.8, with its range.
    fn wave() -> (Surface, PCurve, (f64, f64)) {
        let cylinder = Surface::Cylinder(Cylinder::new(frame(), 5.0));
        let breaks: Vec<f64> = part_bounds(0.0, 2.0 * PI, 8).collect();
        let (curve, _) = NurbsCurve2::fit_closed(
            breaks,
            Vec2::new(2.0 * PI, 0.0),
            |t| Ok(Vec2::new(t, 2.0 + 0.8 * pm_numerics::sin(2.0 * t))),
            |_, fitted, exact| (fitted - exact).length(),
        )
        .expect("a smooth curve");
        (cylinder, PCurve::Nurbs2(Arc::new(curve)), (0.0, 2.0 * PI))
    }

    #[test]
    fn the_offsets_along_a_curve_in_space_are_those_of_its_curve_in_the_parameter_plane() {
        // A circle of radius 2 on a plane, given also in space: the same points at a distance, within and beyond.
        let plane = Surface::Plane(Plane::new(frame()));
        let circle = PCurve::Circle2(Circle2::new(axes(Vec2::ZERO), 2.0));
        let in_space = Curve::Circle(pm_geometry::Circle::new(frame(), 2.0));
        let plain = Offsets::new(&circle, &plane, 0.0, 1.0).expect("regular");
        let along = Offsets::along(&circle, &plane, &in_space, (0.0, 1.0)).expect("regular");
        for t in [-0.5, 0.0, 0.4, 1.0, 1.7] {
            for distance in [-0.5, 0.3] {
                let (a, b) = (
                    plain.point(t, distance).expect("on"),
                    along.point(t, distance).expect("on"),
                );
                assert!((a.uv - b.uv).length() < 1e-12, "at {t}, {distance}: {a:?} {b:?}");
            }
        }
    }

    #[test]
    fn the_offset_of_a_closed_curve_of_a_plane_repeats() {
        let plane = Surface::Plane(Plane::new(frame()));
        // Turned axes, so that the ends of the ellipse are one point only up to rounding.
        let axes = Frame2::new(
            Vec2::new(1.0, 2.0),
            Vec2::new(pm_numerics::cos(0.7), pm_numerics::sin(0.7)),
            Vec2::new(-pm_numerics::sin(0.7), pm_numerics::cos(0.7)),
        );
        let ellipse = PCurve::Ellipse2(Ellipse2::new(axes, 4.0, 2.0));
        let (t0, t1) = (0.3, 0.3 + 2.0 * PI);
        let offsets = Offsets::new(&ellipse, &plane, t0, t1).expect("regular");
        for distance in [0.5, -0.5] {
            let (from, to) = (Foot { t: t0, distance }, Foot { t: t1, distance });
            let (ring, _) = offsets.curve(from, to, true).expect("below the radius of curvature");
            let period = ring.period().expect("a closed curve");
            assert!(pm_numerics::same_parameter(period, 2.0 * PI));
            assert!((ring.eval(t1 + 0.4) - ring.eval(t0 + 0.4)).length() < 1e-12);
        }
    }

    #[test]
    fn a_closed_curve_has_a_closed_offset() {
        let (cylinder, wave, (t0, t1)) = wave();
        let offsets = Offsets::new(&wave, &cylinder, t0, t1).expect("regular");
        for distance in [1.5, -1.5] {
            let (from, to) = (Foot { t: t0, distance }, Foot { t: t1, distance });
            let (ring, deviation) = offsets.curve(from, to, true).expect("the cylinder goes on");
            assert!(matches!(ring, PCurve::Nurbs2(_)), "no shift of the curve: it is fitted");
            assert!(deviation <= FIT_ACCURACY);
            assert!(miss(&cylinder, &wave, &ring, (t0, t1), distance) < 2.0 * FIT_ACCURACY);
            // It closes after once around the cylinder, with its direction, and runs on as the same curve.
            let around = Vec2::new(2.0 * PI, 0.0);
            assert!((ring.eval(t1) - ring.eval(t0) - around).length() < 1e-12);
            assert!((ring.derivatives(t1, 1).at(1) - ring.derivatives(t0, 1).at(1)).length() < 1e-12);
            assert!((ring.eval(t1 + 0.3) - ring.eval(t0 + 0.3) - around).length() < 1e-12);
        }
        // The circle around the cylinder is the special case: moved along the axis, as the fit of its points gives.
        let circle = PCurve::Line2(Line2::new(Vec2::new(0.0, 2.0), Vec2::new(1.0, 0.0)));
        let offsets = Offsets::new(&circle, &cylinder, t0, t1).expect("regular");
        let (from, to) = (Foot { t: t0, distance: 1.5 }, Foot { t: t1, distance: 1.5 });
        let (moved, _) = offsets.curve(from, to, true).expect("the cylinder goes on");
        assert_eq!(
            moved,
            PCurve::Line2(Line2::new(Vec2::new(0.0, 3.5), Vec2::new(1.0, 0.0)))
        );
        let breaks: Vec<f64> = part_bounds(t0, t1, 4).collect();
        let (general, _) = fitted(&cylinder, breaks, Some(Vec2::new(2.0 * PI, 0.0)), |t| {
            offsets.point(t, 1.5).map(|point| point.uv)
        })
        .expect("a smooth curve");
        for t in part_bounds(t0, t1, 9) {
            assert!(
                (general.eval(t) - moved.eval(t)).length() < 2.0 * FIT_ACCURACY,
                "at {t}"
            );
        }
    }

    #[test]
    fn an_offset_is_fitted_however_near_a_quarter_of_its_curve_the_range_or_the_feet_end() {
        // The points at a distance come from geodesics, accurate to their own tolerance: over a span between a quarter of
        // the ellipse and an end beside it that is not longer than that they do not advance by more than they may miss.
        // The span of the offset is the span of the curve times the spread, small inward of a bent curve.
        // Beside values from about 7e-8 to 1.4e-7 rad are left out: there the piece of the offset of the first case (a
        // spread of 61) is 1.0e-6 to 2.0e-6 mm long, longer than the accuracy, so the fit keeps it as a span, and the
        // spline is irregular in that span while the spans beside it are still coarse, round after round.
        let torus = Surface::Torus(pm_geometry::Torus::new(frame(), 20.0, 8.0));
        let sphere = Surface::Sphere(Sphere::new(frame(), 10.0));
        let ellipse = |size: f64| PCurve::Ellipse2(Ellipse2::new(axes(Vec2::new(0.3, 0.2)), size, 0.6 * size));
        let besides = [
            0.0, 1e-11, 1e-9, 1e-8, 5e-8, 2e-7, 4.4e-7, 5e-7, 5.9e-7, 1e-6, 3e-6, 1e-5, 1e-4,
        ];
        let mut cases = vec![
            (&torus, ellipse(0.05), -2.5),
            (&torus, ellipse(0.5), 0.3),
            (&sphere, ellipse(0.5), 1.5),
        ];
        // Inward of the ellipse on the torus, where the points at the quarter spread by 0.1, 0.03 and 0.003: the
        // distance by the secant from 0.1 and 0.2.
        let bent = ellipse(0.5);
        let inward = Offsets::new(&bent, &torus, 0.0, PI).expect("regular");
        let spread = |d: f64| inward.point(PI, d).expect("on the torus").spread;
        for target in [0.1, 0.03, 0.003] {
            let (mut a, mut b) = (0.1, 0.2);
            for _ in 0..8 {
                let (fa, fb) = (spread(a) - target, spread(b) - target);
                if fb.abs() < 1e-6 * target {
                    break;
                }
                (a, b) = (b, b - fb * (b - a) / (fb - fa));
            }
            assert!((spread(b) - target).abs() < 1e-3 * target, "{} for {target}", spread(b));
            cases.push((&torus, ellipse(0.5), b));
        }
        for (surface, curve, distance) in cases {
            for beside in besides {
                // The range ends beyond a quarter, starts before one, or the feet lie beyond both ends of the range.
                for (lo, hi, from, to) in [
                    (0.0, PI + beside, 0.0, PI + beside),
                    (-beside, PI, -beside, PI),
                    (0.0, PI, -beside, PI + beside),
                ] {
                    let offsets = Offsets::new(&curve, surface, lo, hi).expect("regular");
                    let (_, deviation) = offsets
                        .curve(Foot { t: from, distance }, Foot { t: to, distance }, false)
                        .unwrap_or_else(|e| panic!("{e:?} for {curve} at {distance} over [{from}, {to}]"));
                    assert!(deviation <= FIT_ACCURACY, "{deviation}");
                }
            }
        }
    }

    #[test]
    fn an_offset_past_a_centre_of_curvature_is_no_curve() {
        // A circle of radius 2 run counterclockwise: its inside lies to its left.
        let plane = Surface::Plane(Plane::new(frame()));
        let circle = PCurve::Circle2(Circle2::new(axes(Vec2::ZERO), 2.0));
        let offsets = Offsets::new(&circle, &plane, 0.0, 1.0).expect("regular");
        let spread = |distance: f64| offsets.point(0.5, distance).expect("the plane goes on").spread;
        assert!((spread(1.0) - 0.5).abs() < 1e-9 && (spread(-1.0) - 1.5).abs() < 1e-9);
        assert!(
            (spread(3.0) + 0.5).abs() < 1e-9,
            "beyond the centre the neighbours have crossed"
        );
        for distance in [2.0, 3.0] {
            let (from, to) = (Foot { t: 0.0, distance }, Foot { t: 1.0, distance });
            assert_eq!(
                offsets.curve(from, to, false),
                Err(OffsetError::NotRegular),
                "by {distance}"
            );
        }
    }

    #[test]
    fn a_point_at_a_distance_tells_how_it_moves() {
        // Across a cone, from a curve that is no parameter line: the rates against differences of the point.
        let cone = Surface::Cone(Cone::new(frame(), 2.0, 0.4));
        let curve = PCurve::Line2(Line2::new(Vec2::new(0.1, 1.0), Vec2::new(0.3, 1.0)));
        let offsets = Offsets::new(&curve, &cone, 0.0, 2.0).expect("regular");
        let at = |t: f64, distance: f64| {
            let point = offsets.point(t, distance).expect("away from the apex");
            (cone.eval(point.uv.x, point.uv.y), point)
        };
        let h = 1e-5;
        for (t, distance) in [(0.7, 0.9), (1.4, -1.1), (2.3, 0.6), (-0.2, -0.5)] {
            let (_, point) = at(t, distance);
            let along = (at(t + h, distance).0 - at(t - h, distance).0) * (0.5 / h);
            let across = (at(t, distance + h).0 - at(t, distance - h).0) * (0.5 / h);
            assert!(
                point.along.dist(along) < 1e-6,
                "along at {t}, {distance}: {:?} for {along:?}",
                point.along
            );
            assert!(point.across.dist(across) < 1e-6, "across at {t}, {distance}");
            assert!((point.across.length() - 1.0).abs() < 1e-12 && point.along.dot(point.across).abs() < 1e-9);
        }
    }

    #[test]
    fn an_offset_fails_where_the_surface_ends() {
        // A parallel of the unit sphere near a pole, moved beyond it.
        let sphere = Surface::Sphere(Sphere::new(frame(), 1.0));
        let parallel = PCurve::Line2(Line2::new(Vec2::new(0.0, 1.2), Vec2::new(1.0, 0.0)));
        for distance in [1.0, -1.0] {
            let result = offset_on(&parallel, &sphere, 0.0, 1.0, distance);
            let other = offset_on(&parallel, &sphere, 0.0, 1.0, -distance);
            assert!(result.is_err() || other.is_err(), "one side reaches the pole");
        }
    }

    #[test]
    fn a_geodesic_is_a_line_of_the_parameter_plane_or_a_fit() {
        let cylinder = Surface::Cylinder(Cylinder::new(frame(), 2.0));
        let from = Vec2::new(0.0, 1.0);
        let d = cylinder.derivatives(from.x, from.y, 1);
        let around = d.at(1, 0).normalized().expect("regular");
        let (path, deviation) = geodesic_curve(&cylinder, from, around, 3.0).expect("goes on");
        assert_eq!(path, PCurve::Line2(Line2::new(from, Vec2::new(0.5, 0.0))));
        assert!(deviation < 1e-8);

        // Across the rulings of a cone the path bends in the parameter plane.
        let cone = Surface::Cone(Cone::new(frame(), 5.0, 0.4));
        let d = cone.derivatives(0.0, 1.0, 1);
        let across = d.at(1, 0).normalized().expect("regular");
        let (path, deviation) = geodesic_curve(&cone, Vec2::new(0.0, 1.0), across, 4.0).expect("goes on");
        assert!(matches!(path, PCurve::Nurbs2(_)) && deviation <= FIT_ACCURACY);
        let end = cone.geodesic(Vec2::new(0.0, 1.0), across, 4.0).expect("goes on");
        let at = path.eval(4.0);
        assert!(cone.eval(at.x, at.y).dist(cone.eval(end.x, end.y)) < 2.0 * FIT_ACCURACY);
        // The parameter is the length: half way along the path lies the end of half the length.
        let half = cone.geodesic(Vec2::new(0.0, 1.0), across, 2.0).expect("goes on");
        let at = path.eval(2.0);
        assert!(cone.eval(at.x, at.y).dist(cone.eval(half.x, half.y)) < 2.0 * FIT_ACCURACY);
    }
}
