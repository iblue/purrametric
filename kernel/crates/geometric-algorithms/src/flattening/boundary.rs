//! The images in the plane of the curves of the patches: of the lanes, whose images that belong to no join are the
//! boundary of a flattening, and of any other curve in the parameter plane of a patch; exact where a kind of curve in
//! the plane represents them, fitted within [`pm_numerics::FIT_ACCURACY`] elsewhere.

use std::cmp::Ordering;

use pm_geometry::{Line2, Nurbs, PCurve, PCurveEval};
use pm_numerics::{Motion2, Vec2, compare_exact, same_parameter};

use super::{CUT_TOLERANCE, FlatPatch, Flattening, FlatteningError, PartInReach, PatchMap, Turns};

/// The image in the plane of a curve of a patch over a range of its parameter t: its point at t is
/// `curve`(scale · t + shift).
///
/// Invariant: scale ≠ 0; a line has a direction of length 1; the point at every t of the range lies within
/// [`pm_numerics::FIT_ACCURACY`] of Φ of the curve of the patch at t, moved to the turn of the image, exactly (up to
/// rounding) where `exact`. Established by [`Flattening::image_of`].
///
/// # Cost
/// The curve (72 bytes, a shared NURBS curve where fitted) and 24 bytes.
#[derive(Clone, Debug, PartialEq)]
pub struct FlatImage {
    /// The curve in the plane.
    pub curve: PCurve,
    /// The factor of the parameter of the curve over that of the curve of the patch.
    pub scale: f64,
    /// The offset of the parameter of the curve.
    pub shift: f64,
    /// True if the curve is the exact image; false if it is a fit.
    pub exact: bool,
}

impl FlatImage {
    /// The point at the parameter `t` of the curve of the patch.
    pub fn point(&self, t: f64) -> Vec2 {
        self.curve.eval(self.scale * t + self.shift)
    }

    /// The image of the curve `pcurve` of the patch of `map` (patch `f`) over `range` under Φ, on the turn the
    /// parameters of the curve put it: the exact image where the development has one
    /// ([`pm_geometry::Development::image`]) and the mirror and the placement keep its kind
    /// ([`PCurve::affine_image`]), otherwise the cubic B-spline fitted to Φ along the curve. Where the curve `closes`
    /// on the surface (a lane whose edge has no vertex) and its image ends where it starts (within [`CUT_TOLERANCE`],
    /// as two cuts of a curve are one: a ring around a pole of the surface, which the flat goes around by a whole
    /// turn), the image is a closed curve, fitted periodic over the range: its pieces may run past the end of the range
    /// around through its start, as those of a closed curve of a sketch do.
    ///
    /// # Errors
    /// [`FlatteningError::NotComputed`] naming the patch where the fit fails.
    fn of(
        map: &PatchMap,
        f: usize,
        pcurve: &PCurve,
        range: (f64, f64),
        closes: bool,
    ) -> Result<FlatImage, FlatteningError> {
        let exact = map.development.image(pcurve).and_then(|(developed, s1, h1)| {
            let (columns, offset) = map.affine();
            let (placed, s2, h2) = developed.affine_image(columns, offset)?;
            Some((placed, s2 * s1, s2 * h1 + h2))
        });
        Ok(
            match exact.map(|(curve, scale, shift)| unit_line(curve, scale, shift)) {
                Some((curve, scale, shift)) => FlatImage {
                    curve,
                    scale,
                    shift,
                    exact: true,
                },
                None => FlatImage {
                    curve: {
                        let image = |t: f64| map.point(pcurve.eval(t));
                        let closed = closes && image(range.0).coincides(image(range.1), CUT_TOLERANCE);
                        fitted(image, pcurve.spans(range.0, range.1), closed).ok_or(FlatteningError::NotComputed(f))?
                    },
                    scale: 1.0,
                    shift: 0.0,
                    exact: false,
                },
            },
        )
    }

    /// The image moved by the rigid motion `m`, e.g. its copy on another turn, over the range `range` of the curve of
    /// the patch: of the same kind where the motion keeps it, otherwise fitted within [`pm_numerics::FIT_ACCURACY`]
    /// over the range; none where the fit fails.
    ///
    /// # Cost
    /// O(1) where the motion keeps the kind of the curve, a fit otherwise.
    pub fn moved(&self, m: &Motion2, range: (f64, f64)) -> Option<FlatImage> {
        let curve_range = (self.scale * range.0 + self.shift, self.scale * range.1 + self.shift);
        let (curve, s, h, exact) = moved(&self.curve, m, curve_range)?;
        Some(FlatImage {
            curve,
            scale: s * self.scale,
            shift: s * self.shift + h,
            exact: exact && self.exact,
        })
    }

    /// The image over `range` of the curve of the patch, laid where its point at the parameter `from` lies within the
    /// reach of `turns`, in its parts within the reach ([`Turns::parts_in_reach`]): each part with its range of the
    /// curve of the patch, and the image itself where the part lies within the reach as laid, moved by the turns that
    /// bring it within the reach where it lies beyond the cut. In the order along the curve of the patch; the whole
    /// image without a cut.
    ///
    /// # Returns
    /// The parts, each with the turn k by whose Rᵏ it is moved; none where the cut cannot be found or a part moved by a
    /// rotation cannot be fitted.
    ///
    /// # Preconditions
    /// range.0 < range.1; `from` lies in the range, and the image there within the reach.
    ///
    /// # Cost
    /// That of [`Turns::parts_in_reach`], and per part moved its move ([`FlatImage::moved`]).
    pub fn in_reach(&self, turns: &Turns, range: (f64, f64), from: f64) -> Option<Vec<(PartInReach, FlatImage)>> {
        let at = |t: f64| self.scale * t + self.shift;
        let (s0, s1) = (at(range.0), at(range.1));
        let forward = compare_exact(self.scale, 0.0, "a factor of a parameter, never zero") == Ordering::Greater;
        let curve_range = if forward { (s0, s1) } else { (s1, s0) };
        let mut parts = turns.parts_in_reach(&self.curve, curve_range, at(from)).ok()?;
        if !forward {
            parts.reverse();
        }
        parts
            .into_iter()
            .map(|((a, b), k)| {
                let (ta, tb) = ((a - self.shift) / self.scale, (b - self.shift) / self.scale);
                let part = if forward { (ta, tb) } else { (tb, ta) };
                let image = match k {
                    0 => self.clone(),
                    _ => self.moved(&turns.power(k), part)?,
                };
                Some(((part, k), image))
            })
            .collect()
    }
}

impl Flattening {
    /// The image in the plane of the curve `pcurve` in the parameter plane of patch `f` over `range`, on the main turn
    /// at its parameter `at`, as the lanes are laid at their middles ([`Flattening::lanes`]): the copy whose point at
    /// `at` lies on the main turn ([`Flattening::turn_at`]), wherever the parameters of the curve put it; exact where
    /// the development and the placement keep the kind of the curve, otherwise fitted within
    /// [`pm_numerics::FIT_ACCURACY`]. The image of a curve that `closes` is a closed curve where it ends in the plane
    /// where it starts, as the image of a lane whose edge has no vertex: it repeats with the range.
    ///
    /// # Parameters
    /// - `f`: the patch.
    /// - `pcurve`: the curve in the parameter plane of the patch.
    /// - `range`: its range.
    /// - `at`: the parameter at which the image lies on the main turn.
    /// - `closes`: true if the curve closes smoothly on the surface over the range, as an Edge without Vertices does.
    ///
    /// # Errors
    /// [`FlatteningError::NotComputed`] naming the patch where the fit fails.
    ///
    /// # Preconditions
    /// `f` names a patch; range.0 < range.1, `at` lies in the range, and the curve lies in the domain of the
    /// development over it.
    ///
    /// # Cost
    /// O(1) for an exact image; a fit over the spans of the curve otherwise, and another for a fitted image moved to
    /// the main turn by a rotation.
    pub fn image_of(
        &self,
        f: usize,
        pcurve: &PCurve,
        range: (f64, f64),
        at: f64,
        closes: bool,
    ) -> Result<FlatImage, FlatteningError> {
        let map = &self.maps[f];
        let image = FlatImage::of(map, f, pcurve, range, closes)?;
        match self.turn_at(f, pcurve.eval(at)) {
            0 => Ok(image),
            turn => image
                .moved(&self.turns.power(-turn), range)
                .ok_or(FlatteningError::NotComputed(f)),
        }
    }

    /// The images of every lane, in the order of the patches, loops and lanes, each on the main turn at its middle, as
    /// a piece of a curve lies there ([`Flattening::image_of`]): the copy whose middle lies on the main turn, wherever
    /// the parameters of the lane put it.
    ///
    /// # Errors
    /// As for [`FlatCurve::of_lane`] and [`FlatCurve::turned`].
    pub(super) fn laid_lanes(&self) -> Result<Vec<FlatCurve>, FlatteningError> {
        let mut curves = Vec::new();
        for (f, patch) in self.patches.iter().enumerate() {
            for (l, lanes) in patch.loops.iter().enumerate() {
                for (i, lane) in lanes.iter().enumerate() {
                    let image = FlatCurve::of_lane(&self.patches, &self.maps, (f, l, i))?;
                    let middle = (lane.range.0 + lane.range.1) / 2.0;
                    curves.push(match self.turn_at(f, lane.pcurve.eval(middle)) {
                        0 => image,
                        turn => image.turned(&self.turns, -turn)?,
                    });
                }
            }
        }
        Ok(curves)
    }
}

/// The image in the plane of a lane, or of a curve of a patch: its point at the parameter t of the lane is
/// `curve`(scale · t + shift).
///
/// Invariant: scale > 0; a line has a direction of length 1, as the intersections in the plane need; the point at
/// every t of the range lies within [`pm_numerics::FIT_ACCURACY`] of Φ of the lane's curve at t, exactly (up to
/// rounding) where `exact`. Established by [`FlatCurve::of_lane`] and [`FlatCurve::turned`].
///
/// # Cost
/// The curve (72 bytes, a shared NURBS curve where fitted) and 48 bytes.
#[derive(Clone, Debug, PartialEq)]
pub struct FlatCurve {
    /// The lane: (patch, loop, lane).
    pub lane: (usize, usize, usize),
    /// The range of the parameter of the lane, t0 < t1.
    pub range: (f64, f64),
    /// True if the lane runs from t1 to t0: the image runs that way with its patch on its left.
    pub backwards: bool,
    /// The curve in the plane.
    pub curve: PCurve,
    /// The factor of the parameter of the curve over that of the lane.
    pub scale: f64,
    /// The offset of the parameter of the curve.
    pub shift: f64,
    /// True if the curve is the exact image; false if it is a fit.
    pub exact: bool,
    /// The power k of R that takes the image of the lane under Φ_f, at the parameters of the lane as given, onto this
    /// curve: 0 as the patch is laid out.
    pub turn: i32,
}

impl FlatCurve {
    /// The image of lane `lane` = (patch, loop, lane) of `patches` under the maps `maps`, as the patch is laid out, on
    /// the turn the parameters of the lane put it ([`FlatImage::of`]).
    ///
    /// # Errors
    /// [`FlatteningError::NotComputed`] naming the patch where the fit fails.
    pub(super) fn of_lane(
        patches: &[FlatPatch],
        maps: &[PatchMap],
        lane: (usize, usize, usize),
    ) -> Result<FlatCurve, FlatteningError> {
        let (f, l, i) = lane;
        let source = &patches[f].loops[l][i];
        let image = FlatImage::of(&maps[f], f, &source.pcurve, source.range, source.ring)?;
        Ok(FlatCurve {
            lane,
            range: source.range,
            backwards: source.backwards,
            curve: image.curve,
            scale: image.scale,
            shift: image.shift,
            exact: image.exact,
            turn: 0,
        })
    }

    /// The point at the parameter `t` of the lane.
    pub fn point(&self, t: f64) -> Vec2 {
        self.curve.eval(self.scale * t + self.shift)
    }

    /// The range of the parameter of the curve that the range of the lane covers.
    pub fn curve_range(&self) -> (f64, f64) {
        (
            self.scale * self.range.0 + self.shift,
            self.scale * self.range.1 + self.shift,
        )
    }

    /// The point where the image starts and where it ends, in the direction of travel.
    pub fn ends(&self) -> (Vec2, Vec2) {
        let (a, b) = (self.point(self.range.0), self.point(self.range.1));
        if self.backwards { (b, a) } else { (a, b) }
    }

    /// The copy of the image `k` turns on under `turns`, moved by Rᵏ ([`moved`]).
    ///
    /// # Errors
    /// [`FlatteningError::NotComputed`] naming the patch where the fit fails.
    pub fn turned(&self, turns: &Turns, k: i32) -> Result<FlatCurve, FlatteningError> {
        let image = FlatImage {
            curve: self.curve.clone(),
            scale: self.scale,
            shift: self.shift,
            exact: self.exact,
        }
        .moved(&turns.power(k), self.range)
        .ok_or(FlatteningError::NotComputed(self.lane.0))?;
        Ok(FlatCurve {
            curve: image.curve,
            scale: image.scale,
            shift: image.shift,
            exact: image.exact,
            turn: self.turn + k,
            ..self.clone()
        })
    }
}

/// The curve `curve` over `range` moved by the rigid motion `m`, its parameter t′ = scale · t + shift: of the same kind
/// where it keeps its kind under the motion ([`PCurve::affine_image`]), a line with a direction of length 1;
/// otherwise the cubic B-spline fitted to the moved points within [`pm_numerics::FIT_ACCURACY`] over the range.
///
/// # Returns
/// The moved curve, (scale, shift) and whether it is exact; none where the fit fails.
pub(super) fn moved(curve: &PCurve, m: &Motion2, range: (f64, f64)) -> Option<(PCurve, f64, f64, bool)> {
    let columns = [m.apply_vector(Vec2::X), m.apply_vector(Vec2::Y)];
    if let Some((image, s, h)) = curve.affine_image(columns, m.apply(Vec2::ZERO)) {
        let (image, s, h) = unit_line(image, s, h);
        return Some((image, s, h, true));
    }
    // A closed curve, repeating with the range, moves into a closed one.
    let closed = curve
        .period()
        .is_some_and(|period| same_parameter(period, range.1 - range.0));
    let fit = fitted(|t| m.apply(curve.eval(t)), curve.spans(range.0, range.1), closed)?;
    Some((fit, 1.0, 0.0, false))
}

/// The curve with its parameter t′ = scale · t + shift, a line with a direction of length 1 and the parameter that
/// follows: the parameter of a line of direction d of any length times |d|.
fn unit_line(curve: PCurve, scale: f64, shift: f64) -> (PCurve, f64, f64) {
    match curve {
        PCurve::Line2(line) => {
            let length = line.direction().length();
            let unit = Line2::new(line.origin(), line.direction() * (1.0 / length));
            (PCurve::Line2(unit), scale * length, shift * length)
        }
        other => (other, scale, shift),
    }
}

/// The images `lanes` of the lanes, each laid at its middle ([`Flattening::laid_lanes`]), in their parts within the
/// reach of `turns` ([`FlatImage::in_reach`]): where a lane of a flat that turns about a point runs on beyond the cut,
/// it is cut there and the part beyond is laid back by the turns that bring it within the reach, where it lies on its
/// Faces. In the order of the lanes, the parts of each in the order along it.
///
/// # Errors
/// [`FlatteningError::NotComputed`] naming the patch of a lane whose cut cannot be found or whose part beyond cannot be
/// fitted.
pub(super) fn curves_in_reach(lanes: &[FlatCurve], turns: Turns) -> Result<Vec<FlatCurve>, FlatteningError> {
    let mut reached = Vec::with_capacity(lanes.len());
    for lane in lanes {
        let image = FlatImage {
            curve: lane.curve.clone(),
            scale: lane.scale,
            shift: lane.shift,
            exact: lane.exact,
        };
        let middle = (lane.range.0 + lane.range.1) / 2.0;
        let parts = image
            .in_reach(&turns, lane.range, middle)
            .ok_or(FlatteningError::NotComputed(lane.lane.0))?;
        reached.extend(parts.into_iter().map(|((range, k), part)| FlatCurve {
            range,
            curve: part.curve,
            scale: part.scale,
            shift: part.shift,
            exact: part.exact,
            turn: lane.turn + k,
            ..lane.clone()
        }));
    }
    Ok(reached)
}

/// The cubic B-spline fitted to `exact` over the range of `breaks` within [`pm_numerics::FIT_ACCURACY`], measured in
/// the plane, periodic over the range where `closed` ([`Nurbs::fit_closed`]); none where the fit fails.
///
/// # Preconditions
/// As for [`Nurbs::fit`]; where `closed`, `exact` ends where it starts within the accuracy of the fit.
fn fitted(exact: impl Fn(f64) -> Vec2, breaks: Vec<f64>, closed: bool) -> Option<PCurve> {
    let deviation = |_, p: Vec2, q: Vec2| (p - q).length();
    let fit = if closed {
        Nurbs::fit_closed(breaks, Vec2::ZERO, |t| Ok(exact(t)), deviation)
    } else {
        Nurbs::fit(breaks, |t| Ok(exact(t)), deviation)
    };
    fit.ok().map(|(curve, _)| PCurve::Nurbs2(std::sync::Arc::new(curve)))
}
