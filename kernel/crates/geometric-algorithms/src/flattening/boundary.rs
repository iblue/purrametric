//! The curves of the boundary of a flattening in the plane: the images of the lanes that belong to no join, exact where
//! a kind of curve in the plane represents them, fitted within [`pm_numerics::FIT_ACCURACY`] elsewhere.

use pm_geometry::{Line2, Nurbs, PCurve, PCurveEval};
use pm_numerics::{Motion2, Vec2};

use super::{FlatPatch, FlatteningError, PatchMap, Turns};

/// The image in the plane of a lane, or of a curve of a patch: its point at the parameter t of the lane is
/// `curve`(scale · t + shift).
///
/// Invariant: scale > 0; a line has a direction of length 1, as the intersections in the plane need; the point at
/// every t of the range lies within [`pm_numerics::FIT_ACCURACY`] of Φ of the lane's curve at t, exactly (up to rounding) where
/// `exact`. Established by [`FlatCurve::of_lane`] and [`FlatCurve::moved`].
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
}

impl FlatCurve {
    /// The image of lane `lane` = (patch, loop, lane) of `patches` under the maps `maps`: the exact image where the
    /// development has one ([`pm_geometry::Development::image`]) and the mirror and the placement keep its kind
    /// ([`PCurve::affine_image`]), otherwise the cubic B-spline fitted to Φ along the lane.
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
        let map = &maps[f];
        let exact = map.development.image(&source.pcurve).and_then(|(developed, s1, h1)| {
            let (columns, offset) = map.affine();
            let (placed, s2, h2) = developed.affine_image(columns, offset)?;
            Some((placed, s2 * s1, s2 * h1 + h2))
        });
        let flat = match exact.map(|(curve, scale, shift)| unit_line(curve, scale, shift)) {
            Some((curve, scale, shift)) => FlatCurve {
                lane,
                range: source.range,
                backwards: source.backwards,
                curve,
                scale,
                shift,
                exact: true,
            },
            None => FlatCurve {
                lane,
                range: source.range,
                backwards: source.backwards,
                curve: fitted(
                    |t| map.point(source.pcurve.eval(t)),
                    source.pcurve.spans(source.range.0, source.range.1),
                )
                .ok_or(FlatteningError::NotComputed(f))?,
                scale: 1.0,
                shift: 0.0,
                exact: false,
            },
        };
        Ok(flat)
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

    /// The image moved by the rigid motion `m`, e.g. its copy on another turn ([`moved`]).
    ///
    /// # Errors
    /// [`FlatteningError::NotComputed`] naming the patch where the fit fails.
    pub fn moved(&self, m: &Motion2) -> Result<FlatCurve, FlatteningError> {
        let (curve, s, h, exact) =
            moved(&self.curve, m, self.curve_range()).ok_or(FlatteningError::NotComputed(self.lane.0))?;
        Ok(FlatCurve {
            curve,
            scale: s * self.scale,
            shift: s * self.shift + h,
            exact: exact && self.exact,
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
    let fit = fitted(|t| m.apply(curve.eval(t)), curve.spans(range.0, range.1))?;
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

/// The cubic B-spline fitted to `exact` over the range of `breaks` within [`pm_numerics::FIT_ACCURACY`], measured in the plane;
/// none where the fit fails.
fn fitted(exact: impl Fn(f64) -> Vec2, breaks: Vec<f64>) -> Option<PCurve> {
    Nurbs::fit(breaks, |t| Ok(exact(t)), |_, p, q| (p - q).length())
        .ok()
        .map(|(curve, _)| PCurve::Nurbs2(std::sync::Arc::new(curve)))
}

/// The images of every lane of `patches`, in the order of the patches, loops and lanes, each on the main turn where it
/// starts: the image of a lane of a patch that winds is the copy under `turns` whose start, in the direction of travel,
/// lies in the window of the patch, wherever the parameters of the lane put it.
///
/// # Errors
/// As for [`FlatCurve::of_lane`] and [`FlatCurve::moved`].
pub(super) fn flat_curves(
    patches: &[FlatPatch],
    maps: &[PatchMap],
    turns: Turns,
) -> Result<Vec<FlatCurve>, FlatteningError> {
    let mut curves = Vec::new();
    for (f, patch) in patches.iter().enumerate() {
        for (l, lanes) in patch.loops.iter().enumerate() {
            for (i, lane) in lanes.iter().enumerate() {
                let image = FlatCurve::of_lane(patches, maps, (f, l, i))?;
                let start = if lane.backwards { lane.range.1 } else { lane.range.0 };
                let (_, turn) = maps[f].reduced(lane.pcurve.eval(start));
                curves.push(match turn {
                    0 => image,
                    _ => image.moved(&turns.power(-turn))?,
                });
            }
        }
    }
    Ok(curves)
}
