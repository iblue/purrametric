//! A curve on a surface: the curve that a curve in the parameter plane of a surface describes, surface(pcurve(t)). It
//! lies exactly on its surface. STEP calls it a `pcurve`.
//!
//! Where a curve on a surface folds to an analytic curve (a line in the parameter plane of a plane is a line), the
//! geometric algorithms fold it when they create it; what remains are curves without such an image, e.g. a side of an
//! intersection curve carried onto a plane to be intersected there.

mod contact;
pub(crate) use contact::Form;
pub use contact::{ContactBounds, UnverifiedContact, UnverifiedInterval};
use std::cmp::Ordering;
use std::f64::consts::{FRAC_PI_2, TAU};
use std::fmt;
use std::sync::Arc;

use pm_cache::{Cache, KeyedCache};
use pm_numerics::{
    Box2, Box3, Comparison, MODEL_EXTENT, Placement, Range, SolveError, Transform, UpperBound, Vec2, Vec3, binomial,
    clamp_exact, compare_exact, compare_parameters, compare_with_tolerance, equal_exact, hypotenuse_integral,
    is_finite_range, is_sliver, larger_exact, largest_exact, parameter_resolution_at, part_at, part_bound,
    same_parameter, sin_cos, smaller_exact, total_order_key,
};

use crate::analytic_box::{box3, plus3, ranges3, times3};
use crate::approximation::composed_surface_bounds;
use crate::bernstein::cone_of;
use crate::cone::Cone;
use crate::curve::{Carrier, Curve};
use crate::cylinder::Cylinder;
use crate::derivatives::{CurveDerivatives, FIFTH_DERIVATIVES, MAX_DERIVATIVE_ORDER, along_line};
use crate::domain::{CurveDomain, ParameterAxis, SurfaceSide};
use crate::eval::{CurveEval, NoRegion, PCurveEval, SurfaceEval, derivative_box_from};
use crate::frame::Frame;
use crate::line2::Line2;
use crate::normal_cone::NormalCone;
use crate::pcurve::PCurve;
use crate::periodic::periods_between;
use crate::singularity::Singularity;
use crate::surface::Surface;

/// The curve surface(pcurve(t)).
///
/// Its spans are the spans of the curve in the parameter plane, each divided into as many equal parts as its box there
/// meets spans of the surface ([`SurfaceCurve::parts`]): the natural spans of the curve, the same whatever range asks
/// for them, which a range only cuts at its ends. The division and the boxes of the parts of a span are kept once they
/// are asked for, so that the many intersections and projections on a long curve (a contact curve of a round) build
/// them once. So are the bounds of its derivatives per range asked for ([`CurveEval::derivative_bounds_to_fourth`]),
/// which take those of the surface over the curve: a surface built on this curve asks them again for every piece of
/// itself that shares the range. And so are its boxes per range ([`CurveEval::bounding_box`]), which take a box of the
/// surface over each cut end: the box of an edge on this curve is asked for every curve and point tested against it.
///
/// The box of a span the range cuts at an end is the union of the kept boxes of the [`CUT_BOX_PIECES`] equal pieces of
/// its part that the cut piece meets ([`SurfaceCurve::cut_box`]); the box of a range is the union of the kept boxes of
/// its whole parts and the exact boxes of the cut pieces at its ends ([`CurveEval::bounding_box`]).
///
/// Invariant: the curve in the parameter plane lies in the domain of the surface over one interval of its parameter,
/// the domain of the curve ([`CurveEval::domain`]), and wherever it is evaluated (unrolled on a periodic surface).
/// Established by the creator, who passes it to [`SurfaceCurve::new`]. `spans` holds per span of the curve in the
/// parameter plane, keyed by its bounds, its division, the boxes of its parts and those of the pieces of a part as the
/// definition gives them. Established by [`SurfaceCurve::natural`]. `bounds` holds per range, keyed by its ends as
/// given, what [`SurfaceCurve::composed_bounds_to_fourth`] gives over it. Established by
/// [`CurveEval::derivative_bounds_to_fourth`]. `boxes` holds per range, keyed alike, what [`SurfaceCurve::box_over`]
/// gives over it. Established by [`CurveEval::bounding_box`]. `span_lists` and `span_box_lists` hold per range, keyed alike, its spans and their boxes
/// as [`SurfaceCurve::pieces`] and [`SurfaceCurve::boxes_of`] give them. Established by [`CurveEval::spans`] and
/// [`CurveEval::span_boxes`]. `unbounded` holds, once asked, what
/// [`SurfaceCurve::domain_over`] gives over the whole parameter line. Established by [`CurveEval::domain`].
///
/// # Cost
/// The surface and the curve in the parameter plane, both cheap to clone. Per span asked for an entry of about 100
/// bytes and a box (48 bytes) per part once the boxes are asked for; per part a range has cut [`CUT_BOX_PIECES`]
/// boxes more. Per range whose derivative bounds or box are asked for an entry of about 80 bytes each, kept as long as
/// the curve.
#[derive(Clone, Debug)]
pub struct SurfaceCurve {
    surface: Surface,
    pcurve: PCurve,
    /// The period after which the curve closes on the surface by its construction, where the curve in the parameter
    /// plane does not say so itself ([`SurfaceCurve::closing`]).
    closes: Option<f64>,
    spans: KeyedCache<(i64, i64), Arc<SpanParts>>,
    /// The bounds of the derivatives per range asked for.
    bounds: KeyedCache<(i64, i64), Option<[UpperBound; 4]>>,
    /// The boxes per range asked for.
    boxes: KeyedCache<(i64, i64), Box3>,
    /// The spans per range asked for ([`CurveEval::spans`]).
    span_lists: KeyedCache<(i64, i64), Arc<[f64]>>,
    /// The boxes of the spans per range asked for ([`CurveEval::span_boxes`]).
    span_box_lists: KeyedCache<(i64, i64), Arc<[Box3]>>,
    /// The range beyond which the curve is not evaluated ([`CurveEval::held_range`]), found on first use; empty where
    /// none is proven.
    held: Cache<Option<Range>>,
    /// The domain over the whole parameter line, found on first use.
    unbounded: Cache<CurveDomain>,
}

/// The division of a span of the curve in the parameter plane into parts ([`SurfaceCurve::parts`]) and the boxes of
/// the curve over these parts.
///
/// Invariant: `boxes`, once built, holds `parts` boxes; box k holds the curve over part k of the span
/// ([`part_bound`]). `pieces` holds per part k asked for [`CUT_BOX_PIECES`] boxes, box j that of the curve over piece j
/// of the equal division of part k. Established by [`SurfaceCurve::natural`], [`SurfaceCurve::part_boxes`] and
/// [`SurfaceCurve::piece_boxes`].
#[derive(Debug)]
struct SpanParts {
    parts: usize,
    boxes: Cache<Vec<Box3>>,
    pieces: KeyedCache<usize, Arc<[Box3]>>,
}

/// How the boxes of the spans of a curve on a surface take the parts a range cuts at its ends
/// ([`SurfaceCurve::boxes_of`]).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum CutEnds {
    /// The union of the kept boxes of the pieces of the part that the cut piece meets ([`SurfaceCurve::cut_box`]).
    Pieces,
    /// The kept box of the whole part cut by the box of the surface over the cut piece ([`Box3::common`]).
    Exact,
}

/// Into how many equal pieces a part of a span of a curve on a surface is divided for the box of a range that cuts it
/// ([`SurfaceCurve::cut_box`]): the box of a cut part reaches at most an eighth of the part beyond the cut piece at
/// either end. As fine as the start values of the general ways divide a span (eight per span), which see the curve at
/// that resolution anyway; the pieces are built once per part a range cuts, a box of the surface each.
pub const CUT_BOX_PIECES: usize = 8;

/// How many times as large as the box of three points of a range, its ends and its middle, the box of a curve on a
/// surface over the range may be before a closer one is looked for ([`SurfaceCurve::close_box`]): twice, by the
/// diagonals. Three points of a curve that turns by up to half a circle have a box about 0.7 times as large as the curve
/// or larger, so that a box twice as large as theirs is loose, and one of a curve that turns less is not taken for loose
/// where it is not.
const LOOSE_PART_BOX: f64 = 2.0;

/// How often a range is halved at most for a closer box of the curve over it ([`SurfaceCurve::close_box`]): four times,
/// into sixteen pieces. What the bounds of the derivatives add shrinks to a quarter with every halving, so that four
/// make a box a hundred times too large into one that is not loose; halves that are not loose are not halved further.
const PART_BOX_HALVINGS: usize = 4;

/// How much longer than the cut piece the pieces of a part that it meets may be before the box of the cut piece is
/// taken from the surface instead ([`SurfaceCurve::cut_box`]): twice, so that the box of the pieces holds at most as
/// much again of the curve as the cut piece. A short range on a long part (the window of a probe of a contact, a
/// hundred-thousandth of a quarter of a circle on a plane) took the box of a whole piece, an eighth of the quarter, and
/// the booleans of crossing cylinders evaluated their curves more often; the box of the surface over so short a piece
/// is a pass over few patches.
pub const CUT_BOX_REACH: f64 = 2.0;

/// A span of the curve over a range ([`CurveEval::spans`]): its bounds and, in `kept`, the part it lies in of a span
/// [s0, s1] of the curve in the parameter plane: the division of that span, s0, s1 and the index of the part. Empty
/// where it lies on a span without bounds, which is divided as the range cuts it.
struct Piece {
    lo: f64,
    hi: f64,
    kept: Option<(Arc<SpanParts>, f64, f64, usize)>,
}

/// Two curves are the same if surface and curve in the parameter plane are; what is kept follows from them.
impl PartialEq for SurfaceCurve {
    fn eq(&self, o: &SurfaceCurve) -> bool {
        self.surface == o.surface && self.pcurve == o.pcurve
    }
}

/// How many spans between `knots` a curve crosses whose box they were asked over: `knots` ascend, from one bound of
/// the box to the other, and the box is grown beyond the curve by up to `grown`. A knot counts where it lies deeper
/// inside the box than that growth by more than `grown`; a knot at an end of the curve lies about `grown` inside the
/// box, and the curve does not reach the span beyond it.
///
/// # Returns
/// One more than the knots that count; 1 for fewer than three knots.
///
/// # Cost
/// O(knots).
fn crossed(knots: &[f64], grown: f64) -> usize {
    let (Some(&lo), Some(&hi)) = (knots.first(), knots.last()) else {
        return 1;
    };
    let deep = |depth: f64| match compare_with_tolerance(depth, grown, grown) {
        Comparison::Greater => true,
        Comparison::Within | Comparison::Less => false,
    };
    let inner = knots.get(1..knots.len() - 1).unwrap_or(&[]);
    1 + inner.iter().filter(|&&knot| deep(knot - lo) && deep(hi - knot)).count()
}

/// How a helix winds about its axis ([`SurfaceCurve::winding`]).
///
/// Invariant: `axis` is a unit vector; `rate` and `rise` are finite and not 0; 0 ≤ `half_angle` < π/2. Established by
/// [`SurfaceCurve::winding`].
///
/// # Cost
/// 72 bytes, `Copy`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Winding {
    /// A point of the axis.
    pub origin: Vec3,
    /// The direction of the axis.
    pub axis: Vec3,
    /// The angle the curve turns about the axis per unit of its parameter, positive counterclockwise about `axis`.
    pub rate: f64,
    /// The height the curve rises along `axis` per unit of its parameter.
    pub rise: f64,
    /// The half angle of the cone the curve runs on, which widens along `axis`; 0 on a cylinder.
    pub half_angle: f64,
}

impl SurfaceCurve {
    /// The curve `pcurve` describes on `surface`.
    ///
    /// # Preconditions
    /// `pcurve` lies in the domain of `surface` over the range in which the curve is used.
    pub fn new(surface: Surface, pcurve: PCurve) -> SurfaceCurve {
        SurfaceCurve {
            surface,
            pcurve,
            closes: None,
            spans: KeyedCache::new(),
            bounds: KeyedCache::new(),
            boxes: KeyedCache::new(),
            span_lists: KeyedCache::new(),
            span_box_lists: KeyedCache::new(),
            held: Cache::new(),
            unbounded: Cache::new(),
        }
    }

    /// The curve of [`SurfaceCurve::new`], which closes on the surface with the period `period`: for an oblique line
    /// in the parameter plane that winds around a surface in a whole number of turns, which a line cannot say, as no
    /// winding comes out exact from a slope of a turn over a length. A parameter line of a periodic direction says it
    /// itself ([`crate::Line2::closes_after`]).
    ///
    /// # Preconditions
    /// The curve repeats on the surface with the period `period`, which is positive.
    ///
    /// # Cost
    /// That of [`SurfaceCurve::new`].
    pub fn closing(surface: Surface, pcurve: PCurve, period: f64) -> SurfaceCurve {
        assert!(
            compare_exact(period, 0.0, "a period as given, whose sign is a precondition") == Ordering::Greater,
            "a period is positive, got {period}"
        );
        SurfaceCurve {
            closes: Some(period),
            ..SurfaceCurve::new(surface, pcurve)
        }
    }

    /// The helix about the z axis of `frame`: it starts on the x axis at the distance `radius` from the origin and rises
    /// by `height` along z over `turns` turns, about z counterclockwise for a right-handed helix and clockwise for a
    /// left-handed one (`left_handed`); the parameter runs over [0, 1]. Without a taper (`taper` 0) it is the line
    /// (σ·2π·turns, height)·t in the parameter plane of the cylinder of `frame` with `radius`, σ = ±1 by the hand. With
    /// a taper it lies on the cone through the circle at its start with the half angle |taper|, which widens as the helix
    /// rises for a positive taper and narrows for a negative one: the line (σ·2π·turns, height / cos α)·t on the cone of
    /// `frame`, or, narrowing, (−σ·2π·turns, −height / cos α)·t on the cone of `frame` turned over about its x axis, as
    /// a [`Cone`] widens towards its z; v is the length along the generator. The radius at the height h is
    /// radius + h·tan(taper), the rise per turn height / turns. Exact; its derivatives of every order are those of the
    /// surface along the line ([`crate::Curve::fifth_derivative`]).
    ///
    /// # Preconditions
    /// `radius`, `height` and `turns` are finite and positive; |`taper`| < π/2; radius + height·tan(taper) > 0, so that a
    /// narrowing helix ends before the apex.
    ///
    /// # Cost
    /// O(1).
    pub fn helix(frame: &Frame, radius: f64, height: f64, turns: f64, left_handed: bool, taper: f64) -> SurfaceCurve {
        let positive = |x: f64| {
            x.is_finite() && compare_exact(x, 0.0, "a size as given, whose sign is a precondition") == Ordering::Greater
        };
        assert!(
            positive(radius) && positive(height) && positive(turns),
            "a helix has a positive radius, height and number of turns, got {radius}, {height}, {turns}"
        );
        assert!(
            compare_exact(
                taper.abs(),
                FRAC_PI_2,
                "a half angle as given, whose range is a precondition"
            ) == Ordering::Less,
            "the taper of a helix lies within a quarter turn, got {taper}"
        );
        let (sine, cosine) = sin_cos(taper);
        assert!(
            positive(radius + height * sine / cosine),
            "a narrowing helix ends before the apex of its cone, got the radius {radius}, the height {height} and the taper {taper}"
        );
        let hand = if left_handed { -1.0 } else { 1.0 };
        let sweep = TAU * turns * hand;
        let line = |du: f64, dv: f64| PCurve::Line2(Line2::new(Vec2::ZERO, Vec2::new(du, dv)));
        match compare_exact(taper, 0.0, "a half angle as given: 0 is no taper, either sign a cone") {
            Ordering::Equal => SurfaceCurve::new(Surface::Cylinder(Cylinder::new(*frame, radius)), line(sweep, height)),
            Ordering::Greater => SurfaceCurve::new(
                Surface::Cone(Cone::new(*frame, radius, taper)),
                line(sweep, height / cosine),
            ),
            Ordering::Less => {
                let turned =
                    Frame::new(frame.origin(), -frame.z(), frame.x()).expect("the x axis lies across the z axis");
                SurfaceCurve::new(
                    Surface::Cone(Cone::new(turned, radius, -taper)),
                    line(-sweep, -height / cosine),
                )
            }
        }
    }

    /// The surface.
    pub fn surface(&self) -> &Surface {
        &self.surface
    }

    /// The curve in the parameter plane of the surface.
    pub fn pcurve(&self) -> &PCurve {
        &self.pcurve
    }

    /// The parameters in [t0, t1] (closed) at which a derivative of the curve may jump, ascending, each with the order
    /// of the lowest such derivative. The search is restricted to the domain of the PCurve even when the requested
    /// interval extends past a bounded end. It includes the joints of the PCurve ([`PCurve::joints`]) and those where it
    /// meets a joint line of its surface ([`SurfaceEval::singularities`]). A boundary of its spans
    /// ([`CurveEval::spans`]) at which the curve in the parameter plane lies on such a line, within the parameter
    /// resolution, is a joint of the order of the line; a span whose box in the parameter plane
    /// ([`PCurveEval::reached_box`]) holds such a line inside it has both its ends as joints, as near as the spans
    /// locate where the curve crosses it. Between two consecutive joints of an order the derivatives below it are
    /// continuous but where such a span lies between them; a seam and a pole are no joints.
    ///
    /// # Preconditions
    /// t0 ≤ t1, both finite.
    ///
    /// # Cost
    /// The joints of the curve in the parameter plane and the singular lines of the surface over its box; where the
    /// surface has joint lines there, the spans of the curve and per span its box and two searches of the lines.
    pub fn joints(&self, t0: f64, t1: f64) -> Vec<(f64, usize)> {
        let Some(range) = self.pcurve.domain(t0, t1).range else {
            return Vec::new();
        };
        let (t0, t1) = range.ends();
        let mut out = self.pcurve.joints(t0, t1);
        let mut lines = self.surface.singularities(self.pcurve.reached_box(t0, t1));
        lines.retain(|line| line.joint_order().is_some());
        if !lines.is_empty() {
            // The lines in their canonical order, by the direction they run along, then by value.
            let (along_u, along_v) = lines.split_at(lines.partition_point(|l| l.axis == ParameterAxis::U));
            let near = |of: &[Singularity], x: f64| {
                let first = of.partition_point(|l| compare_parameters(l.at, x) == Comparison::Less);
                of[first..]
                    .iter()
                    .take_while(|l| compare_parameters(l.at, x) == Comparison::Within)
                    .filter_map(|l| l.joint_order())
                    .min()
            };
            let inside = |of: &[Singularity], held: Box2| {
                let k = of.first().map_or(0, Singularity::across);
                let first =
                    of.partition_point(|l| compare_parameters(l.at, held.min.component(k)) != Comparison::Greater);
                of[first..]
                    .iter()
                    .take_while(|l| l.is_inside(held))
                    .filter_map(|l| l.joint_order())
                    .min()
            };
            let spans = self.spans(t0, t1);
            for (i, w) in spans.windows(2).enumerate() {
                let at = self.pcurve.eval(w[1]);
                if i + 2 < spans.len()
                    && let Some(order) = near(along_u, at.y).into_iter().chain(near(along_v, at.x)).min()
                {
                    out.push((w[1], order));
                }
                let held = self.pcurve.reached_box(w[0], w[1]);
                if let Some(order) = inside(along_u, held).into_iter().chain(inside(along_v, held)).min() {
                    out.extend([(w[0], order), (w[1], order)]);
                }
            }
            out.sort_by(|a, b| {
                compare_exact(a.0, b.0, "joints of one curve, sorted exactly").then_with(|| a.1.cmp(&b.1))
            });
            out.dedup_by(|later, earlier| {
                compare_exact(later.0, earlier.0, "joints of one curve, the same place exactly") == Ordering::Equal
            });
        }
        out
    }

    /// Bound the separation at corresponding parameters when both Curves satisfy
    /// C‴ + ω² C′ = 0 for the same ω. Empty without that identity.
    ///
    /// The difference D satisfies the same equation. At displacement s from the middle,
    /// D = D₀ + sin(ωs)/ω D′₀ + (1 − cos(ωs))/ω² D″₀. The factors are bounded by
    /// |s| and s²/2, including their limits at ω = 0. The reduction establishes the
    /// frequency alone. Both jets come from the original expressions.
    ///
    /// # Parameters
    /// - `curve` is the spatial Curve with which to compare this image.
    /// - `t0` and `t1` delimit their common parameter interval.
    ///
    /// # Returns
    /// A separation bound for matched frequencies, or `None` if the reduction is unavailable.
    ///
    /// # Preconditions
    /// The range is finite, ordered and lies within both domains.
    ///
    /// # Cost
    /// One analytic reduction and two evaluations through second order. No subdivision.
    ///
    /// # Examples
    /// ```
    /// # use pm_geometry::{Frame, Plane, Surface};
    /// # use pm_numerics::Vec3;
    /// # let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("perpendicular axes");
    /// let plane = Surface::Plane(Plane::new(frame));
    /// # use pm_geometry::{Line2, PCurve, SurfaceCurve};
    /// # use pm_numerics::Vec2;
    /// let path = PCurve::Line2(Line2::new(Vec2::Y, Vec2::X));
    /// let image = SurfaceCurve::new(plane, path);
    /// use pm_geometry::{Curve, Line};
    /// use pm_numerics::LINEAR_RESOLUTION;
    ///
    /// let line = Curve::Line(Line::new(Vec3::Y, Vec3::X));
    /// let bound = image.analytic_separation(&line, 0.0, 4.0).expect("both lines");
    /// // The image of (t, 1) on the xy plane is the line (t, 1, 0).
    /// assert!(bound.upper.expect("finite interval").value() < LINEAR_RESOLUTION);
    /// ```
    pub fn analytic_separation(&self, curve: &Curve, t0: f64, t1: f64) -> Option<crate::CurveSeparation> {
        assert!(is_finite_range(t0, t1), "the interval must be finite and ordered");
        if !curve.is_analytic() || !self.pcurve.is_analytic() {
            return None;
        }
        // A swept profile is rigid at a fixed v. Along v the motion itself must establish
        // the equation, since a point near the axis can reduce to a path on the axis.
        let exact = match &self.surface {
            Surface::Sweep(s) => {
                equal_exact(&self.straight()?.y, &0.0, "an exactly fixed sweep parameter")
                    || s.motion().has_conic_paths()
            }
            surface => surface.has_conic_parameter_lines(),
        };
        if !exact {
            return None;
        }
        let (image, scale, _) = self.pcurve.analytic_on(&self.surface)?;
        let frequency = |c: &Curve, step: f64| if matches!(c, Curve::Line(_)) { 0.0 } else { step.abs() };
        if !equal_exact(
            &frequency(curve, 1.0),
            &frequency(&image, scale),
            "stored steps in the two analytic definitions must give the same differential equation",
        ) {
            return None;
        }
        let range = Range::new(t0, t1);
        let m = range.middle();
        let h = range.reach_from(m);
        let a = curve.derivatives(m, 2);
        let b = self.derivatives(m, 2);
        let difference = |order| UpperBound::distance(a.at(order), b.at(order));
        Some(crate::CurveSeparation {
            range,
            points: [a.at(0), b.at(0)],
            upper: Some(difference(0) + h * (difference(1) + h * difference(2).scaled(0.5))),
        })
    }

    /// The direction (Δu, Δv) of the curve in the parameter plane where it is a line ([`PCurve::Line2`]): then the curve
    /// is the surface along a straight line, and its derivatives of every order are those of the surface along it.
    fn straight(&self) -> Option<Vec2> {
        match &self.pcurve {
            PCurve::Line2(line) => Some(line.direction()),
            PCurve::Circle2(_) | PCurve::Ellipse2(_) | PCurve::Sinusoid2(_) | PCurve::Nurbs2(_) => None,
        }
    }

    /// How the curve winds about an axis where it is a helix: a straight line in the parameter plane of a cylinder or a
    /// cone that runs neither along u (a circle) nor along v (a generator). The axis is the z axis of the frame of the
    /// surface through its origin, the rate the angle u turns per unit of the parameter, positive counterclockwise about
    /// that axis, the rise the height along it per unit of the parameter: Δv on a cylinder, Δv · cos α on a cone, whose
    /// v runs along the generator, and the half angle α of the cone (0 on a cylinder), which widens along the axis.
    /// None for every other curve.
    ///
    /// # Cost
    /// O(1).
    pub fn winding(&self) -> Option<Winding> {
        let direction = self.straight()?;
        let (frame, rise, half_angle) = match &self.surface {
            Surface::Cylinder(c) => (c.frame(), direction.y, 0.0),
            Surface::Cone(c) => {
                let (_, cosine) = sin_cos(c.half_angle());
                (c.frame(), direction.y * cosine, c.half_angle())
            }
            _ => return None,
        };
        let along_parameter_line = |x: f64| {
            compare_exact(
                x,
                0.0,
                "a direction in the parameter plane as stored: exactly 0 runs along a parameter line",
            ) == Ordering::Equal
        };
        if along_parameter_line(direction.x) || along_parameter_line(direction.y) {
            return None;
        }
        Some(Winding {
            origin: frame.origin(),
            axis: frame.z(),
            rate: direction.x,
            rise,
            half_angle,
        })
    }

    /// The range of the parameter outside which the distance from `point` to the curve only grows away from the range,
    /// where the curve is a helix on a cylinder ([`SurfaceCurve::winding`]): every foot of the point on the curve lies
    /// in it. The height h of the curve along the axis rises by `rise` per unit of the parameter while the curve turns
    /// by `rate` at the radius ρ of the cylinder, so the derivative of half the squared distance is rise · (h − z) less
    /// a term bounded by ρ · |rate| · r, with z the height of the point along the axis and r its distance from the axis.
    /// It vanishes only where |h − z| ≤ ρ · r · |rate / rise|; beyond, its sign is that of the parameter against the one
    /// at the height of the point. The range is rounded outward to whole turns from the start of the curve in the
    /// parameter plane, so that nearby points share it. Empty for every other curve, a helix on a cone included, whose
    /// radius changes along the axis.
    ///
    /// # Returns
    /// (lo, hi), lo < hi, both whole turns from the start of the curve in the parameter plane; none where the curve is
    /// no helix on a cylinder.
    ///
    /// # Cost
    /// O(1).
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{Frame, SurfaceCurve};
    /// use pm_numerics::Vec3;
    ///
    /// // A helix of radius 3 about z that rises 8 per turn, one turn over its parameter [0, 1]: a point beside it at the
    /// // height 20 has its feet on the turns about the parameter 2.5, where the helix reaches that height.
    /// let axis = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("a frame");
    /// let helix = SurfaceCurve::helix(&axis, 3.0, 8.0, 1.0, false, 0.0);
    /// assert_eq!(helix.feet_range(Vec3::new(3.5, 0.0, 20.0)), Some((1.0, 4.0)));
    /// ```
    pub fn feet_range(&self, point: Vec3) -> Option<(f64, f64)> {
        let Surface::Cylinder(cylinder) = &self.surface else {
            return None;
        };
        let PCurve::Line2(line) = &self.pcurve else {
            return None;
        };
        let winding = self.winding()?;
        let offset = point - winding.origin;
        let height = offset.dot(winding.axis);
        let distance = offset.perpendicular_to(winding.axis).length();
        // The parameter at which the curve has the height of the point (v is the height on a cylinder), and how far the
        // derivative may vanish to either side of it.
        let level = (height - line.origin().y) / winding.rise;
        let reach = cylinder.radius() * distance * (winding.rate / (winding.rise * winding.rise)).abs();
        let turn = TAU / winding.rate.abs();
        let first = ((level - reach) / turn).floor();
        let last = ((level + reach) / turn).floor() + 1.0;
        Some((first * turn, last * turn))
    }

    /// The speed |C′| where it is the same at every parameter: along a straight line in the parameter plane of a plane
    /// (u and v lengths along its axes), |(Δu, Δv)|, or of a cylinder (u the angle at the radius ρ, v the length along
    /// the axis: a helix, a circle or a generator), √((ρ · Δu)² + Δv²). None for every other curve, whose speed varies
    /// or is not known to be constant.
    ///
    /// # Cost
    /// O(1).
    pub fn constant_speed(&self) -> Option<f64> {
        let direction = self.straight()?;
        match &self.surface {
            Surface::Plane(_) => Some(direction.length()),
            Surface::Cylinder(c) => Some(Vec2::new(c.radius() * direction.x, direction.y).length()),
            _ => None,
        }
    }

    /// The signed length over [t0, t1] where it has a closed form: along a straight line in the parameter plane of a
    /// plane or a cylinder the constant speed times the range ([`SurfaceCurve::constant_speed`]); of a cone the integral
    /// of the speed √((Δu·ρ(v))² + Δv²), whose radius ρ is linear along the line ([`hypotenuse_integral`]): |S_u| = ρ,
    /// |S_v| = 1 and S_u · S_v = 0. Empty for every other curve, which [`CurveEval::length`] integrates.
    ///
    /// # Preconditions
    /// `t0` and `t1` are finite.
    ///
    /// # Cost
    /// O(1): on a cone two square roots and an inverse hyperbolic sine.
    pub fn closed_length(&self, t0: f64, t1: f64) -> Option<f64> {
        let direction = self.straight()?;
        match &self.surface {
            Surface::Plane(_) | Surface::Cylinder(_) => Some(self.constant_speed()? * (t1 - t0)),
            Surface::Cone(cone) => {
                let start = self.pcurve.eval(0.0);
                let (sine, _) = sin_cos(cone.half_angle());
                let (du, dv) = (direction.x, direction.y);
                Some(hypotenuse_integral(
                    du * cone.radius_at(start.y),
                    du * dv * sine,
                    dv,
                    t0,
                    t1,
                ))
            }
            _ => None,
        }
    }

    /// Whether the curve has its fourth derivative in closed form ([`crate::Curve::has_fourth_derivative`]): where its
    /// surface has its partial derivatives of that order, as every curve in the parameter plane has its own
    /// ([`PCurve::fourth_derivative`]). A property of the definition, the same at every parameter.
    pub(crate) fn has_fourth_derivative(&self) -> bool {
        self.surface.has_fourth_derivatives()
    }

    /// Whether the curve has its fourth and fifth derivatives in closed form ([`crate::Curve::has_higher_derivatives`]):
    /// along a straight line in the parameter plane of a surface that has its partial derivatives of these orders in
    /// closed form (a cylinder, a cone: a helix). A property of the definition, the same at every parameter.
    pub(crate) fn has_higher_derivatives(&self) -> bool {
        self.straight().is_some() && self.surface.has_fourth_derivatives() && self.surface.has_fifth_derivatives()
    }

    /// The fourth derivative ([`crate::Curve::fourth_derivative`]) by the chain rule
    /// ([`SurfaceDerivatives::fourth_along_curve`]); along a straight line in the parameter plane, which has no
    /// derivative above the first, from the partial derivatives of the fourth order alone ([`along_line`]). Empty for a
    /// surface without them in closed form ([`SurfaceCurve::has_fourth_derivative`]).
    ///
    /// # Preconditions
    /// `t` is finite and the point of the curve in the parameter plane lies in the domain of the surface.
    ///
    /// # Cost
    /// One evaluation of the partial derivatives of the fourth order, and off a straight line of those up to the third
    /// and of the derivatives of the curve in the parameter plane; no allocation.
    pub(crate) fn fourth_derivative(&self, t: f64) -> Option<Vec3> {
        if let Some(direction) = self.straight() {
            let uv = self.pcurve.eval(t);
            return Some(along_line(&self.surface.fourth_derivatives(uv.x, uv.y)?, direction));
        }
        let c = self.pcurve.derivatives(t, MAX_DERIVATIVE_ORDER);
        let uv = c.at(0);
        let fourth = self.surface.fourth_derivatives(uv.x, uv.y)?;
        let lower = self.surface.derivatives(uv.x, uv.y, MAX_DERIVATIVE_ORDER);
        Some(lower.fourth_along_curve(&fourth, &c, self.pcurve.fourth_derivative(t)))
    }

    /// The fifth derivative ([`crate::Curve::fifth_derivative`]) along a straight line in the parameter plane:
    /// C⁽⁵⁾ = Σⱼ C(5, j)·Δuʲ·Δv⁵⁻ʲ·∂uʲ ∂v⁵⁻ʲ S at the point of the line, the curve in the parameter plane being linear
    /// in t. Empty for another curve in the parameter plane and for a surface without partial derivatives of that order
    /// in closed form.
    ///
    /// # Preconditions
    /// `t` is finite and the point of the line lies in the domain of the surface.
    ///
    /// # Cost
    /// One evaluation of the line and of the partial derivatives of the order, no allocation.
    pub(crate) fn fifth_derivative(&self, t: f64) -> Option<Vec3> {
        let direction = self.straight()?;
        let uv = self.pcurve.eval(t);
        Some(along_line(&self.surface.fifth_derivatives(uv.x, uv.y)?, direction))
    }

    /// A bound of |C⁽⁵⁾| over [t0, t1] along a straight line in the parameter plane ([`SurfaceCurve::fifth_derivative`]):
    /// Σⱼ C(5, j)·|Δu|ʲ·|Δv|⁵⁻ʲ·Bⱼ, Bⱼ the bound of |∂uʲ ∂v⁵⁻ʲ S| over the region of the range
    /// ([`SurfaceCurve::bounds_region`], [`SurfaceEval::fifth_derivative_bounds`]), rounded up. Empty where
    /// [`SurfaceCurve::fifth_derivative`] is, and where the range has no region.
    ///
    /// # Preconditions
    /// t0 ≤ t1, both finite, in the domain.
    ///
    /// # Cost
    /// The box of the range in the parameter plane and the bounds of the surface over it.
    pub(crate) fn fifth_derivative_bound(&self, t0: f64, t1: f64) -> Option<f64> {
        let direction = self.straight()?;
        let region = self.bounds_region(t0, t1).ok()?;
        let bounds = self.surface.fifth_derivative_bounds(region)?;
        let (du, dv) = (UpperBound::new(direction.x.abs()), UpperBound::new(direction.y.abs()));
        let order = FIFTH_DERIVATIVES - 1;
        let bound = (0..FIFTH_DERIVATIVES).fold(UpperBound::ZERO, |sum, j| {
            sum + bounds[j] * du.power(j) * dv.power(order - j) * UpperBound::new(binomial(order, j))
        });
        Some(bound.value())
    }

    /// The bound of the speed and a box of every C′(t) over [t0, t1] from one application of the chain rule.
    /// By the mean value theorem C′(t) lies within B₂ · |t − m| of C′(m) at the
    /// middle m, B₂ the bound of |C″| over the range ([`CurveEval::derivative_bounds_to_fourth`]), so in the cube about
    /// C′(m) of half the width B₂ · (t1 − t0) / 2. It shrinks with the range, linearly about a derivative that does not
    /// vanish, which a box from a cone of directions and a bound of the speed never does. Over a range of a single
    /// parameter it is C′ there, whatever the bounds. Empty where the range is not finite or the curve has no bound of
    /// C″ over it.
    ///
    /// # Cost
    /// One evaluation of the first derivative and the bounds of the derivatives of the curve over the range.
    fn mean_value_derivative_box(&self, t0: f64, t1: f64) -> Option<(f64, Box3)> {
        if !is_finite_range(t0, t1) {
            return None;
        }
        if compare_exact(t0, t1, "the ends of a range: the same number for a single parameter") == Ordering::Equal {
            let there = self.derivatives(t0, 1).at(1);
            return Some((UpperBound::length(there).value(), Box3::from_point(there)));
        }
        let [first, second, _, _] = self.derivative_bounds_to_fourth(t0, t1)?;
        let reach = (second * UpperBound::new((t1 - t0) / 2.0)).value();
        if !reach.is_finite() {
            return None;
        }
        let middle = self.derivatives((t0 + t1) / 2.0, 1).at(1);
        Some((first.value(), Box3::from_point(middle).expanded(reach)))
    }

    /// The bounds of the derivatives up to the fourth over a range within the parameter resolution, which has no region
    /// of the surface of its own ([`NoRegion::Point`]): a single parameter, or one with the rounding of its
    /// computation. The larger ones of those over the span that holds t0 and the span that holds t1
    /// ([`CurveEval::span_at`]), one span unless a joint lies between them. Every range that holds [t0, t1] bounds the
    /// curve over it; the third derivative may jump at a joint, so the bound of the fourth over two spans is ∞. A span
    /// is held within the length 1 + |t| about the range, the scale of the parameter resolution, so that one without
    /// end has bounds too. Empty where the curve has none over a span, e.g. beyond the end of the data of its surface,
    /// or where a further span lies between the two.
    ///
    /// # Preconditions
    /// t0 ≤ t1, both finite and equal within the parameter resolution.
    ///
    /// # Cost
    /// Two spans and the bounds of the derivatives over them ([`SurfaceCurve::bounds_over_region`]).
    fn bounds_about_a_sliver(&self, t0: f64, t1: f64) -> Option<[UpperBound; 4]> {
        let near = Range::new(t0 - (1.0 + t0.abs()), t1 + (1.0 + t1.abs()));
        let over = |(lo, hi): (f64, f64)| {
            let (lo, hi) = Range::new(lo, hi).meet_exact(near)?.ends();
            self.bounds_over_region(lo, hi)
        };
        let (before, after) = (self.span_at(t0), self.span_at(t1));
        if compare_exact(before.1, t1, "the end of the span of t0 against t1, both of one curve") != Ordering::Less {
            return over(before);
        }
        if compare_exact(after.0, before.1, "ends of the spans of one curve") == Ordering::Greater {
            return None;
        }
        let ([a1, a2, a3, _], [b1, b2, b3, _]) = (over(before)?, over(after)?);
        Some([a1.larger(b1), a2.larger(b2), a3.larger(b3), UpperBound::INFINITY])
    }

    /// Those of [`SurfaceCurve::composed_bounds_to_fourth`], computed once per range and kept.
    ///
    /// # Cost
    /// For a range asked before a lookup, O(log n) in the n ranges kept; otherwise that of the computation.
    fn bounds_over_region(&self, t0: f64, t1: f64) -> Option<[UpperBound; 4]> {
        let key = (total_order_key(t0), total_order_key(t1));
        self.bounds.get_or_build(key, || self.composed_bounds_to_fourth(t0, t1))
    }

    /// The region of the parameter plane over which the surface bounds the curve over [t0, t1]: the box the curve
    /// reaches in the parameter plane ([`PCurveEval::reached_box`], without the growth for rounding, so that a curve
    /// whose ends lie on knots of the surface is asked about over the spans between them) within the Surface domain,
    /// widened where it has no width in a direction ([`SurfaceEval::region_about_line`]). The
    /// one choice of that region, for the bounds of the higher derivatives of the curve
    /// ([`CurveEval::derivative_bounds_to_fourth`]) and for whether the searches take it by Taylor pieces
    /// ([`Curve::has_taylor_pieces`]), so that both ask the surface over the same region.
    ///
    /// # Preconditions
    /// t0 ≤ t1, both finite.
    ///
    /// # Errors
    /// As for [`SurfaceEval::region_about_line`]: [`NoRegion::Point`] for a piece within the parameter resolution in
    /// the plane, [`NoRegion::BeyondDomain`] for a line outside the domain or without room in it.
    ///
    /// # Cost
    /// The box of the PCurve and its Surface domain. A line also takes the singular lines of the
    /// surface over the widened box.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{Frame, Line2, PCurve, Plane, Surface, SurfaceCurve};
    /// use pm_numerics::{Box2, Vec2, Vec3};
    ///
    /// // The line v = 1 from u = 0 to 2 on a plane: widened by its length to the side of rising v.
    /// let plane = Surface::Plane(Plane::new(Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel")));
    /// let c = SurfaceCurve::new(plane, PCurve::Line2(Line2::new(Vec2::new(0.0, 1.0), Vec2::new(1.0, 0.0))));
    /// assert_eq!(c.bounds_region(0.0, 2.0), Ok(Box2::new(Vec2::new(0.0, 1.0), Vec2::new(2.0, 3.0))));
    /// ```
    pub fn bounds_region(&self, t0: f64, t1: f64) -> Result<Box2, NoRegion> {
        // The hull can extend beyond the Surface even when every point is in its domain.
        // Only spans of the domain carry the Curve and admit derivative evaluations.
        let region = self.surface.domain(self.pcurve.reached_box(t0, t1)).range;
        if region.is_empty() {
            return Err(NoRegion::BeyondDomain);
        }
        self.surface.region_about_line(region)
    }

    /// How many spans of the surface the curve in the parameter plane crosses over [s0, s1], the larger number of u
    /// and v: into so many equal parts a span of the curve is divided. They are the spans of the surface that the box
    /// of the curve there meets, but for those it meets only by what a box is grown beyond its curve ([`crossed`]): a
    /// span of the curve that lies on one span of the surface, its ends on the knots, is one part. A plane has a
    /// single span, so its curves need no box (the curves of the parameter planes carried onto a plane to be
    /// intersected there).
    fn parts(&self, s0: f64, s1: f64) -> usize {
        if let Surface::Plane(_) = self.surface {
            return 1;
        }
        let held = self.pcurve.bounding_box(s0, s1);
        let (us, vs) = self.surface.spans(held);
        // What a box in the parameter plane is grown by for the rounding of its computation: the parameter resolution
        // at its largest coordinate.
        let grown = parameter_resolution_at(largest_exact(
            [held.min.y.abs(), held.max.x.abs(), held.max.y.abs()],
            held.min.x.abs(),
            "coordinates of one box, the largest of which scales it; a tie changes nothing",
        ));
        crossed(&us, grown).max(crossed(&vs, grown))
    }

    /// The division of the span [s0, s1] of the curve in the parameter plane, kept.
    ///
    /// # Preconditions
    /// [s0, s1] is a span of the curve in the parameter plane ([`PCurveEval::span_at`]), finite.
    ///
    /// # Cost
    /// A lookup; on the first ask for the span [`SurfaceCurve::parts`].
    fn natural(&self, s0: f64, s1: f64) -> Arc<SpanParts> {
        self.spans.get_or_build((total_order_key(s0), total_order_key(s1)), || {
            Arc::new(SpanParts {
                parts: self.parts(s0, s1),
                boxes: Cache::new(),
                pieces: KeyedCache::new(),
            })
        })
    }

    /// The boxes of the parts of the span [s0, s1] of the curve in the parameter plane, divided as `kept` says, kept.
    ///
    /// # Cost
    /// One atomic load; on the first ask a box per part ([`SurfaceCurve::part_box`]).
    fn part_boxes<'k>(&self, kept: &'k SpanParts, s0: f64, s1: f64) -> &'k [Box3] {
        let n = kept.parts;
        kept.boxes.get_or_build(|| {
            (0..n)
                .map(|k| self.part_box(part_bound(s0, s1, n, k), part_bound(s0, s1, n, k + 1)))
                .collect()
        })
    }

    /// The boxes of the [`CUT_BOX_PIECES`] equal pieces of part k of the span [s0, s1] of the curve in the parameter
    /// plane, divided as `kept` says, kept.
    ///
    /// # Cost
    /// A lookup; on the first ask for the part a box per piece ([`SurfaceCurve::part_box`]).
    fn piece_boxes(&self, kept: &SpanParts, s0: f64, s1: f64, k: usize) -> Arc<[Box3]> {
        kept.pieces.get_or_build(k, || {
            let (p0, p1) = (part_bound(s0, s1, kept.parts, k), part_bound(s0, s1, kept.parts, k + 1));
            (0..CUT_BOX_PIECES)
                .map(|j| {
                    self.part_box(
                        part_bound(p0, p1, CUT_BOX_PIECES, j),
                        part_bound(p0, p1, CUT_BOX_PIECES, j + 1),
                    )
                })
                .collect()
        })
    }

    /// The box of the curve over [lo, hi], cut from part k of the span [s0, s1] of the curve in the parameter plane:
    /// the union of the kept boxes of the pieces of the part ([`SurfaceCurve::piece_boxes`]) that [lo, hi] meets; the
    /// box of the whole part where it meets all of them; where the pieces met reach more than [`CUT_BOX_REACH`] times
    /// as far as [lo, hi], the kept box of the part cut by the box of the surface over [lo, hi] ([`Box3::common`]).
    /// Bounds of [lo, hi] beyond the part (a sliver of the next part joined to it, see [`SurfaceCurve::pieces`]) count
    /// as its ends.
    ///
    /// # Cost
    /// A lookup of the part and of its pieces, a union per piece met; on the first ask the boxes of the pieces; for a
    /// short cut piece a box of the surface.
    fn cut_box(&self, kept: &SpanParts, (s0, s1, k): (f64, f64, usize), lo: f64, hi: f64) -> Box3 {
        let (p0, p1) = (part_bound(s0, s1, kept.parts, k), part_bound(s0, s1, kept.parts, k + 1));
        let bound = |j: usize| part_bound(p0, p1, CUT_BOX_PIECES, j);
        let first = (0..CUT_BOX_PIECES)
            .rev()
            .find(|&j| {
                compare_exact(
                    bound(j),
                    lo,
                    "a bound of a piece against an end of the range: at a tie either piece beside it encloses the end",
                ) != Ordering::Greater
            })
            .unwrap_or(0);
        let last = (0..CUT_BOX_PIECES)
            .find(|&j| {
                compare_exact(
                    bound(j + 1),
                    hi,
                    "a bound of a piece against an end of the range: at a tie either piece beside it encloses the end",
                ) != Ordering::Less
            })
            .unwrap_or(CUT_BOX_PIECES - 1);
        let reaches_far = compare_exact(
            bound(last + 1) - bound(first),
            CUT_BOX_REACH * (hi - lo),
            "a reach against its bound, a choice between two boxes that both enclose the curve: at the bound either",
        ) == Ordering::Greater;
        if reaches_far {
            return self.part_boxes(kept, s0, s1)[k].common(&self.part_box(lo, hi));
        }
        if first == 0 && last == CUT_BOX_PIECES - 1 {
            return self.part_boxes(kept, s0, s1)[k];
        }
        self.piece_boxes(kept, s0, s1, k)[first..=last]
            .iter()
            .fold(Box3::empty(), |b, x| b.union(x))
    }

    /// The domain on the surface, including a period known from the construction of the curve.
    fn domain_over(&self, t0: f64, t1: f64) -> CurveDomain {
        self.pcurve.domain_on(&self.surface, self.closes, t0, t1)
    }
}

impl Carrier<'_> {
    /// Where the curve in the parameter plane is defined and lies on the surface, as for a [`SurfaceCurve`].
    ///
    /// # Parameters
    /// - `t0` and `t1` are the bounds of the requested interval, possibly infinite.
    ///
    /// # Returns
    /// The interval held by both and the reason at each limiting end. The range is empty for a request outside it.
    ///
    /// # Preconditions
    /// t0 ≤ t1, neither is NaN. The curve lies in the surface domain over at most one interval of the request.
    ///
    /// # Cost
    /// One bounding box and one surface domain query. Where a surface limit cuts the curve, a search over span
    /// boundaries and a bisection per cut end to the parameter resolution.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{Carrier, Frame, Line2, PCurve, Plane, Surface};
    /// use pm_numerics::{Range, Vec2, Vec3};
    /// let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("perpendicular axes");
    /// let floor = Surface::Plane(Plane::new(frame));
    /// let line = PCurve::Line2(Line2::new(Vec2::ZERO, Vec2::X));
    /// let carrier = Carrier { surface: &floor, pcurve: line };
    /// assert_eq!(carrier.domain(0.0, 1.0).range, Some(Range::new(0.0, 1.0)));
    /// ```
    pub fn domain(&self, t0: f64, t1: f64) -> CurveDomain {
        self.pcurve.domain_on(self.surface, None, t0, t1)
    }
}

impl PCurve {
    /// The period the curve closes with on the surface where it does not follow from the curve in the parameter plane
    /// alone: the one its creator gave ([`SurfaceCurve::closing`]), or that of a parameter line of a periodic direction
    /// of the surface ([`crate::Line2::closes_after`]). Empty otherwise.
    ///
    /// # Cost
    /// O(1).
    fn closes_on(&self, surface: &Surface, closes: Option<f64>) -> Option<f64> {
        closes.or_else(|| match self {
            PCurve::Line2(line) => line.closes_after(surface.periods()),
            _ => None,
        })
    }

    /// The period on the surface, including a repeat whose shift winds by whole surface periods.
    fn period_on(&self, surface: &Surface, closes: Option<f64>) -> Option<f64> {
        if let Some(period) = self.closes_on(surface, closes).or(self.period()) {
            return Some(period);
        }
        let repeat = self.repeat()?;
        let winding = self.repeat_shift()?;
        let (pu, pv) = surface.periods();
        let whole = |w: f64, period: Option<f64>| {
            let none =
                compare_exact(w, 0.0, "a winding as stored: a closure only up to rounding is none") == Ordering::Equal;
            none || period.is_some_and(|p| {
                let count = periods_between(0.0, w, p);
                compare_exact(count, 0.0, "a count of periods, a whole number") != Ordering::Equal
                    && compare_exact(
                        w,
                        count * p,
                        "a winding as stored: a closure only up to rounding is none",
                    ) == Ordering::Equal
            })
        };
        (whole(winding.x, pu) && whole(winding.y, pv)).then_some(repeat)
    }

    /// The range of a curve in the parameter plane that is unbounded, and no line, that shows all of it: a period of a
    /// closed curve, the repeat of one that repeats, the range of the knots of a NURBS.
    ///
    /// # Preconditions
    /// The curve in the parameter plane is no line.
    fn core(&self) -> Range {
        match (self.period(), self) {
            (Some(period), _) => Range::new(0.0, period),
            (None, PCurve::Nurbs2(n)) => {
                let (a, b) = n.knots().range();
                Range::new(a, b)
            }
            (None, _) => match self.repeat() {
                Some(step) => Range::new(0.0, step),
                None => unreachable!("an unbounded curve in a parameter plane repeats or is a line or a NURBS"),
            },
        }
    }

    /// The part of [t0, t1] in which the curve is defined ([`CurveEval::domain`]): where the curve in the parameter
    /// plane is defined and lies in the domain of the surface. The curve is defined over one interval over which its
    /// surface is (the curve on a blend surface ends with the chunks of its fit, the curve on a sphere at its pole); an
    /// end of that interval inside
    /// the request is where the curve in the parameter plane leaves the domain of the surface, found by bisection to
    /// the parameter resolution, and its reason is the limit of the surface at the side it leaves across. A request
    /// wholly beyond that interval has an empty range, with that limit at both ends. The surface is asked only over
    /// the box of the curve in the parameter plane over the request, never over an unbounded region: of an unbounded
    /// request a closed curve shows all of itself over one period ([`CurveEval::period`]), and every other curve is
    /// asked within [`MODEL_EXTENT`] to both sides of the origin of its parameter, which holds the whole curve the model
    /// can reach ([`crate::Curve::defined_range`]); an end beyond it is none.
    ///
    /// # Preconditions
    /// The curve in the parameter plane lies in the domain of the surface over one interval of the request (see
    /// [`SurfaceCurve`]).
    ///
    /// # Cost
    /// The box of the curve in the parameter plane and the domain of the surface over it; where the surface ends
    /// inside it, a bisection per end down to the parameter resolution, an evaluation of the curve in the parameter
    /// plane per step.
    fn domain_on(&self, surface: &Surface, closes: Option<f64>, t0: f64, t1: f64) -> CurveDomain {
        let d = self.domain(t0, t1);
        let Some(range) = d.range else {
            return d;
        };
        let (from, to) = range.ends();
        // A curve that closes on its surface lies in the same places every period: the surface is asked over one.
        let (from, to) = match self.period_on(surface, closes) {
            Some(period) if !is_finite_range(from, to) => (0.0, period),
            _ => (from, to),
        };
        // Beyond the model no end of the curve counts: the surface is asked within it.
        let within = |t: f64| {
            clamp_exact(
                t,
                -MODEL_EXTENT,
                MODEL_EXTENT,
                "an end of a request held to the model; a tie changes nothing",
            )
        };
        let asked = is_finite_range(from, to);
        let (from, to) = if asked { (from, to) } else { (within(from), within(to)) };
        let on = surface.domain(self.bounding_box(from, to));
        if on.limits.iter().all(Option::is_none) {
            return d;
        }
        // The side of the domain of the surface that the curve in the parameter plane lies beyond at t, if any.
        let beyond = |t: f64| {
            let p = self.eval(t);
            let r = on.range;
            SurfaceSide::ALL.into_iter().find(|&side| {
                // Exact: the bisection below finds the end to the parameter resolution from the inside, so that the
                // domain never reaches beyond the side; a tolerance here would move its end out by the resolution
                // (beyond the apex of a cone, onto the other nappe).
                let beyond = |a: f64, b: f64| {
                    compare_exact(
                        a,
                        b,
                        "a point against a side of the domain, the end the bisection approaches",
                    ) == Ordering::Less
                };
                on.limit(side).is_some()
                    && match side {
                        SurfaceSide::UMin => beyond(p.x, r.min.x),
                        SurfaceSide::UMax => beyond(r.max.x, p.x),
                        SurfaceSide::VMin => beyond(p.y, r.min.y),
                        SurfaceSide::VMax => beyond(r.max.y, p.y),
                    }
            })
        };
        let middle = (from + to) / 2.0;
        // Of an unbounded request the place is where the curve is: on the part of a line over the domain, at the bounds
        // of the spans of any other curve.
        let core = match self {
            _ if asked => None,
            PCurve::Line2(line) => on.range.clip_line(line.origin(), line.direction()),
            _ => Some(self.core()),
        }
        .and_then(|core| core.meet_exact(Range::new(from, to)));
        let anchor = std::iter::once(middle)
            .chain(core.map(Range::middle))
            .chain(core.map_or_else(|| self.spans(from, to), |core| self.spans(core.lo(), core.hi())))
            .find(|&t| beyond(t).is_none());
        let Some(anchor) = anchor else {
            let side =
                beyond(middle).expect("a place where the curve is not defined lies beyond a side of the surface");
            return CurveDomain {
                range: None,
                start: on.limit(side),
                end: on.limit(side),
            };
        };
        // The end of the interval between the place `outside` beyond the side and `inside`, with its reason.
        let edge = |mut outside: f64, mut inside: f64| {
            while !same_parameter(outside, inside) {
                let between = (outside + inside) / 2.0;
                if beyond(between).is_some() {
                    outside = between;
                } else {
                    inside = between;
                }
            }
            let side = beyond(outside).expect("the bisection keeps a place beyond a side of the surface");
            (inside, on.limit(side))
        };
        let (t0, start) = if beyond(from).is_some() {
            edge(from, anchor)
        } else {
            (range.lo(), d.start)
        };
        let (t1, end) = if beyond(to).is_some() {
            edge(to, anchor)
        } else {
            (range.hi(), d.end)
        };
        CurveDomain {
            range: Some(Range::new(t0, t1)),
            start,
            end,
        }
    }
}

impl SurfaceCurve {
    /// The box of the curve over [t0, t1] ([`CurveEval::bounding_box`]): the union of the boxes of the spans, each
    /// that of the surface over a part of the curve in the parameter plane: the kept boxes of the whole parts (see
    /// [`SurfaceCurve`]), at the ends the kept box of the part cut by the box of the surface over the cut piece; over a
    /// range that is not finite or has no width the box of the surface over the box of the curve in the parameter
    /// plane. Conservative.
    ///
    /// # Cost
    /// The pieces ([`SurfaceCurve::pieces`]), a lookup and a union per span and the boxes of the surface over the
    /// cut pieces at the ends.
    fn box_over(&self, t0: f64, t1: f64) -> Box3 {
        if !is_finite_range(t0, t1)
            || compare_exact(
                t0,
                t1,
                "the ends of a range as given: only one of no width has no pieces",
            ) == Ordering::Equal
        {
            return self.part_box(t0, t1);
        }
        self.boxes_of(&self.pieces(t0, t1), CutEnds::Exact)
            .iter()
            .fold(Box3::empty(), |b, x| b.union(x))
    }

    /// The box of the curve over the part [t0, t1] of a span: that of the surface over the box of the curve in the
    /// parameter plane, closer where that is loose ([`SurfaceCurve::close_box`]).
    fn part_box(&self, t0: f64, t1: f64) -> Box3 {
        self.close_box(t0, t1, PART_BOX_HALVINGS)
    }

    /// The box of the surface over the box of the curve in the parameter plane over [t0, t1]. Where it is loose, more
    /// than [`LOOSE_PART_BOX`] times as large as the box of the two ends and the middle m of the range, only what the
    /// curve reaches of it: C(t) lies in C(m) + (t − m) · D, D the box of the derivatives over the range
    /// ([`SurfaceCurve::mean_value_derivative_box`]); and where that is loose too, the boxes of the two halves alike,
    /// down to `halvings` times.
    ///
    /// The box of an offset is loose where the normals of its surface turn far over the range: it adds the range of the
    /// distance along the normals to the box of the base, though on the inner side of a bend the one takes back what
    /// the other goes. The same holds for the bounds of its derivatives, but what they add shrinks with the square of
    /// the range.
    ///
    /// # Cost
    /// A box of the surface over a region and three evaluations; where it is loose the bounds of the derivatives over
    /// the range, and per halving all that for both halves.
    fn close_box(&self, t0: f64, t1: f64, halvings: usize) -> Box3 {
        let over_region = self.surface.bounding_box(self.pcurve.bounding_box(t0, t1));
        if !is_finite_range(t0, t1) {
            return over_region;
        }
        let m = 0.5 * (t0 + t1);
        let middle = self.eval(m);
        let of_points = Box3::from_points([self.eval(t0), middle, self.eval(t1)]);
        let is_loose = |b: &Box3| {
            compare_exact(
                b.diagonal(),
                LOOSE_PART_BOX * of_points.diagonal(),
                "the size of a box against a bound, a choice between boxes that all enclose the curve: at it either",
            ) == Ordering::Greater
        };
        if !is_loose(&over_region) {
            return over_region;
        }
        let near = match self.mean_value_derivative_box(t0, t1) {
            Some((_, derivatives)) => {
                let way = times3(Range::new(t0 - m, t1 - m), ranges3(&derivatives));
                over_region.common(&box3(plus3(ranges3(&Box3::from_point(middle)), way)))
            }
            None => over_region,
        };
        if halvings == 0 || !is_loose(&near) {
            return near;
        }
        let halves = self
            .close_box(t0, m, halvings - 1)
            .union(&self.close_box(m, t1, halvings - 1));
        near.common(&halves)
    }

    /// The boxes of `pieces` ([`SurfaceCurve::pieces`]): those of the whole parts kept, at the first and the last the
    /// box of the cut part as `ends` says; on a span without bounds the box of the piece itself.
    ///
    /// # Cost
    /// A lookup per piece and those of the cut parts as `ends` says; on the first ask for a span of the curve in the
    /// parameter plane the boxes of its parts.
    fn boxes_of(&self, pieces: &[Piece], ends: CutEnds) -> Vec<Box3> {
        let last = pieces.len().saturating_sub(1);
        pieces
            .iter()
            .enumerate()
            .map(|(i, p)| match &p.kept {
                Some((kept, s0, s1, k)) if i == 0 || i == last => match ends {
                    CutEnds::Pieces => self.cut_box(kept, (*s0, *s1, *k), p.lo, p.hi),
                    CutEnds::Exact => self.part_boxes(kept, *s0, *s1)[*k].common(&self.part_box(p.lo, p.hi)),
                },
                Some((kept, s0, s1, k)) => self.part_boxes(kept, *s0, *s1)[*k],
                None => self.part_box(p.lo, p.hi),
            })
            .collect()
    }

    /// The spans of the curve over [t0, t1] ([`CurveEval::spans`]), each with the part of a span of the curve in the
    /// parameter plane it lies in: the parts of the spans of the curve in the parameter plane, cut by the range at its
    /// ends; a span of it without bounds (a ray, a line) divided as the range cuts it. A part that leaves a sliver to
    /// an end of the range ([`is_sliver`]) is joined with its neighbour, unless the range is that short itself.
    ///
    /// # Preconditions
    /// t0 ≤ t1; the spans of the curve in the parameter plane over the range lie in the spans it gives at their
    /// middles ([`PCurveEval::span_at`]).
    ///
    /// # Cost
    /// The spans of the curve in the parameter plane, a span and a lookup per span of it; one allocation.
    fn pieces(&self, t0: f64, t1: f64) -> Vec<Piece> {
        let mut out: Vec<Piece> = Vec::new();
        for w in self.pcurve.spans(t0, t1).windows(2) {
            let (w0, w1) = (w[0], w[1]);
            let (s0, s1) = self.pcurve.span_at(w0 + (w1 - w0) / 2.0);
            let (a, b, kept) = if s0.is_finite() && s1.is_finite() {
                (s0, s1, Some(self.natural(s0, s1)))
            } else {
                (w0, w1, None)
            };
            let n = kept.as_ref().map_or_else(|| self.parts(a, b), |k| k.parts);
            let mut lo = w0;
            for k in 0..n {
                let end = part_bound(a, b, n, k + 1);
                // A part that ends within the parameter resolution of the start of the piece would leave a sliver;
                // the next part takes it. One that ends within it of the end of the span reaches that end: the end
                // of the span is the end.
                let before = match compare_parameters(end, lo) {
                    Comparison::Less | Comparison::Within => true,
                    Comparison::Greater => false,
                };
                if before && k + 1 < n {
                    continue;
                }
                let reaches = match compare_parameters(end, w1) {
                    Comparison::Within | Comparison::Greater => true,
                    Comparison::Less => false,
                };
                let hi = if reaches || k + 1 == n { w1 } else { end };
                out.push(Piece {
                    lo,
                    hi,
                    kept: kept.as_ref().map(|kept| (Arc::clone(kept), a, b, k)),
                });
                lo = hi;
                if compare_exact(
                    hi,
                    w1,
                    "the end of a piece, the end of the span itself where it reaches it",
                ) == Ordering::Equal
                {
                    break;
                }
            }
        }
        while out.len() > 1 && is_sliver(t0, out[0].hi) {
            out.remove(0);
            out[0].lo = t0;
        }
        while out.len() > 1 && is_sliver(out[out.len() - 1].lo, t1) {
            out.pop();
            let last = out.len() - 1;
            out[last].hi = t1;
        }
        out
    }

    /// The range of t in which the curve in the parameter plane lies in `bounds`, the part of the surface that is
    /// evaluated, within the range in which the curve in the parameter plane is: for a line its exact clip; for every
    /// other curve the widest range about a place of the curve in `bounds` over which its box lies in `bounds`, its
    /// ends found by bisection to the parameter resolution from within. Never wider than where the curve lies in
    /// `bounds`; narrower by up to the resolution at an end, by the overestimate of the box where the curve runs close
    /// along a side, and beyond the core where the curve in the parameter plane is unbounded: a period of a closed
    /// curve (held as a whole where its box over one period lies in `bounds`), the range of the knots of a NURBS.
    /// Empty where nothing is proven: a line that misses `bounds`, and any other curve where neither the middle of its
    /// range nor a bound of a span of it lies in `bounds` (one that meets `bounds` only between them), for which no
    /// place to prove a range from is known.
    ///
    /// # Cost
    /// For a line O(1); otherwise a box of the curve in the parameter plane per step of two bisections, about a
    /// hundred, once per curve.
    fn held_in(&self, bounds: Box2) -> Option<Range> {
        let held = self.pcurve.held_range();
        if let PCurve::Line2(line) = &self.pcurve {
            return bounds
                .clip_line(line.origin(), line.direction())
                .and_then(|on| held.meet_exact(on));
        }
        let inside = |t0: f64, t1: f64| bounds.contains_box(&self.pcurve.bounding_box(t0, t1));
        let (mut lo, mut hi) = held.ends();
        if !lo.is_finite() || !hi.is_finite() {
            let core = self.pcurve.core();
            if self.pcurve.period().is_some() && inside(core.lo(), core.hi()) {
                // A closed curve that lies in `bounds` over one period lies there everywhere.
                return Some(held);
            }
            let core = held.meet_exact(core).unwrap_or(core);
            (lo, hi) = core.ends();
        }
        if inside(lo, hi) {
            return Some(Range::new(lo, hi));
        }
        let middle = (lo + hi) / 2.0;
        let anchor = std::iter::once(middle)
            .chain(self.pcurve.spans(lo, hi))
            .find(|&t| bounds.contains(self.pcurve.eval(t)))?;
        // The widest end from the anchor towards `far` over which the box lies in `bounds`: the box over a longer range
        // holds that over a shorter one, so the bisection keeps a range proven within from the inside.
        let edge = |far: f64| {
            let proven = |t: f64| {
                inside(
                    smaller_exact(anchor, t, "ends of a range"),
                    larger_exact(anchor, t, "ends of a range"),
                )
            };
            if proven(far) {
                return far;
            }
            let (mut near, mut out) = (anchor, far);
            while !same_parameter(near, out) {
                let between = (near + out) / 2.0;
                if proven(between) {
                    near = between;
                } else {
                    out = between;
                }
            }
            near
        };
        Some(Range::new(edge(lo), edge(hi)))
    }

    /// Enclose the signed fourth derivative by composing the partials
    /// on the image box with the derivatives in the parameter plane.
    /// Empty where either operand has no signed enclosure.
    ///
    /// # Preconditions
    /// The finite interval [t0, t1] is ordered and in the domain.
    ///
    /// # Cost
    /// One PCurve box and derivative enclosure and one enclosure
    /// of all partials through order four over that box.
    pub(crate) fn signed_fourth(&self, t0: f64, t1: f64) -> Option<[Range; 3]> {
        let region = self.bounds_region(t0, t1).ok()?;
        let rates = self.pcurve.derivative_enclosures(t0, t1)?;
        Some(self.surface.derivative_enclosures(region)?.fourth_along(&rates))
    }

    /// The bounds of the derivatives up to the fourth over [t0, t1], computed anew. By the chain rule in two variables
    /// ([`composed_surface_bounds`]) from the bounds of the curve in the parameter plane per coordinate
    /// ([`PCurveEval::derivative_bounds_to_fourth`]) and those of the surface over the box of that curve: of the first
    /// derivatives ([`SurfaceEval::derivative_bounds`]), of the second ones span by span of the surface
    /// ([`SurfaceCurve::second_partial_bounds`]), of the third and the fourth ones
    /// ([`SurfaceEval::higher_derivative_bounds`]). Where the second derivatives of the surface jump in the box, its
    /// bounds of the third ones are ∞, and so are those of C‴ and C⁗, while C″ keeps the bound of its values on either
    /// side. A line in the parameter plane asks for the derivatives of the surface along its direction only. Empty
    /// where the curve in the parameter plane or the surface has no bounds over the box. A curve on a plane, a
    /// cylinder, a cone or a sphere has these bounds too; that the searches take it by no Taylor pieces is the property
    /// of the curve ([`crate::Curve::has_taylor_pieces`]), which those who build pieces from the bounds ask.
    ///
    /// A box without width in one direction (a line along u or v) is widened in it to the width it has in the other, to
    /// one side only, into the domain and not across a joint ([`Surface::region_about_line`]): the bounds of the higher
    /// derivatives of a surface are asked over a region with a width in both directions, and the bounds over the wider
    /// region hold over the line.
    ///
    /// # Cost
    /// The bounds of the curve in the parameter plane and those of the surface over its box; for a surface on other
    /// geometry (an offset of a NURBS surface) those of everything under it.
    fn composed_bounds_to_fourth(&self, t0: f64, t1: f64) -> Option<[UpperBound; 4]> {
        let inner = self.pcurve.derivative_bounds_to_fourth(t0, t1)?;
        let region = match self.bounds_region(t0, t1) {
            Ok(region) => region,
            // A piece on which the curve stands still in the plane has no region whose bounds would not carry the
            // rounding divided by its width, one without room in the domain none at all: no bounds either way, as
            // for a curve whose piece the surface gives none over.
            Err(NoRegion::Point | NoRegion::BeyondDomain) => return None,
        };
        Some(composed_surface_bounds(
            self.surface.partial_bounds_to_fourth(region)?,
            inner,
        ))
    }
}

impl CurveEval for SurfaceCurve {
    fn eval(&self, t: f64) -> Vec3 {
        let uv = self.pcurve.eval(t);
        self.surface.eval(uv.x, uv.y)
    }

    /// The chain rule up to the order 3 ([`SurfaceDerivatives::along_curve`]).
    fn derivatives(&self, t: f64, order: usize) -> CurveDerivatives {
        let c = self.pcurve.derivatives(t, order);
        let uv = c.at(0);
        self.surface.derivatives(uv.x, uv.y, order).along_curve(&c)
    }

    /// The period the curve closes with by its construction ([`SurfaceCurve::closing`]) or by its definition: a
    /// parameter line of a periodic direction of the surface (a line in the parameter plane with exactly no component
    /// across it, [`crate::Line2::closes_after`]), such as the cross section of a blend along v, a circle; or the period of the
    /// curve in the parameter plane if it is closed there; otherwise the repeat of a curve wound by whole periods of the
    /// surface ([`PCurveEval::repeat_shift`]), which closes on it: the contact curve of a blend around a closed edge,
    /// wound once along u on the blend surface. Exact: a winding that is a whole multiple of a period only up to
    /// rounding is no closure.
    fn period(&self) -> Option<f64> {
        self.pcurve.period_on(&self.surface, self.closes)
    }

    /// The period the curve closes with by its construction or as a parameter line of a periodic direction
    /// ([`CurveEval::period`]); otherwise that of the curve in the parameter plane: a wound one repeats on a periodic
    /// surface.
    fn repeat(&self) -> Option<f64> {
        self.pcurve
            .closes_on(&self.surface, self.closes)
            .or(self.pcurve.repeat())
    }

    /// The cone of the box of the derivatives by the mean value theorem ([`SurfaceCurve::mean_value_derivative_box`]),
    /// where that box exists and holds no zero derivative; otherwise no statement: C′ mixes the directions of the
    /// surface with those of the curve in its parameter plane, and over a long range the bound of C″ no longer keeps
    /// them apart from the opposite ones.
    fn tangent_cone(&self, t0: f64, t1: f64) -> NormalCone {
        match self.mean_value_derivative_box(t0, t1) {
            Some((_, derivatives)) if !derivatives.contains(Vec3::ZERO) => cone_of(derivatives.corners().into_iter()),
            _ => NormalCone::all(),
        }
    }

    /// No statement: C′ = S_u · u′ + S_v · v′ mixes the derivatives of the surface over the range with those of the
    /// curve in its parameter plane, and the curve stores no hull of their sums.
    fn hull_tangent_cone(&self, _t0: f64, _t1: f64) -> NormalCone {
        NormalCone::all()
    }

    /// The box of the default ([`derivative_box_from`] of no direction and the bound of the speed), narrowed per
    /// coordinate to that by the mean value theorem ([`SurfaceCurve::mean_value_derivative_box`]) where it exists:
    /// both hold every C′ over the range, so their meet does; where rounding leaves them apart, the mean value box.
    fn derivative_box(&self, t0: f64, t1: f64) -> Box3 {
        let fallback = || self.derivative_bound(t0, t1);
        let Some((speed, narrow)) = self.mean_value_derivative_box(t0, t1) else {
            return derivative_box_from(NormalCone::all(), fallback());
        };
        let wide = derivative_box_from(NormalCone::all(), speed.is_finite().then_some(speed).or_else(fallback));
        let meet = |k: usize| {
            let (a, b) = (
                Range::new(wide.min.component(k), wide.max.component(k)),
                Range::new(narrow.min.component(k), narrow.max.component(k)),
            );
            a.meet_exact(b).unwrap_or(b)
        };
        let [x, y, z] = [meet(0), meet(1), meet(2)];
        Box3::new(Vec3::new(x.lo(), y.lo(), z.lo()), Vec3::new(x.hi(), y.hi(), z.hi()))
    }

    /// The chain rule: C′ = S_u · u′ + S_v · v′, so |C′| ≤ L_u · U + L_v · V with the bounds L_u, L_v of the surface
    /// over the box of the curve in the parameter plane and U, V those of |u′|, |v′| of that curve. A direction in
    /// which the curve does not move (U or V zero, a line along an axis) contributes nothing, also where the surface
    /// has no finite bound across it (its box has no width there). Empty where the surface or the curve in the
    /// parameter plane has no bound.
    fn derivative_bound(&self, t0: f64, t1: f64) -> Option<f64> {
        let surface = self.surface.derivative_bounds(self.pcurve.bounding_box(t0, t1))?;
        let pcurve = self.pcurve.derivative_bound(t0, t1)?;
        let bound = |a: f64, b: f64| UpperBound::new(a) * UpperBound::new(b);
        Some((bound(surface.x, pcurve.x) + bound(surface.y, pcurve.y)).value())
    }

    /// By the chain rule over the region of the range ([`SurfaceCurve::composed_bounds_to_fourth`]), kept per range;
    /// over a range within the parameter resolution those of the spans about it
    /// ([`SurfaceCurve::bounds_about_a_sliver`]). Empty where the curve in the parameter plane or the surface has no
    /// bounds.
    ///
    /// # Cost
    /// For a range asked before a lookup, O(log n) in the n ranges kept; otherwise that of the computation. A range
    /// within the parameter resolution takes the spans that hold its ends and their bounds.
    fn derivative_bounds_to_fourth(&self, t0: f64, t1: f64) -> Option<[UpperBound; 4]> {
        if is_sliver(t0, t1) {
            return self.bounds_about_a_sliver(t0, t1);
        }
        self.bounds_over_region(t0, t1)
    }

    /// [`SurfaceCurve::domain_over`]. The domain over the whole parameter line, which a course asks at every evaluation
    /// to tell its data from its continuation, is computed once and kept.
    ///
    /// # Cost
    /// A read for the whole parameter line asked before; otherwise that of [`SurfaceCurve::domain_over`].
    fn domain(&self, t0: f64, t1: f64) -> CurveDomain {
        if equal_exact(
            &(t0, t1),
            &(f64::NEG_INFINITY, f64::INFINITY),
            "a request as given: the whole parameter line",
        ) {
            return *self.unbounded.get_or_build(|| self.domain_over(t0, t1));
        }
        self.domain_over(t0, t1)
    }

    /// [`SurfaceCurve::box_over`] the range, computed once per range and kept. Conservative.
    ///
    /// # Cost
    /// For a range asked before a lookup, O(log n) in the n ranges kept; otherwise that of the computation.
    fn bounding_box(&self, t0: f64, t1: f64) -> Box3 {
        let key = (total_order_key(t0), total_order_key(t1));
        self.boxes.get_or_build(key, || self.box_over(t0, t1))
    }

    /// The spans of the curve in the parameter plane, each divided into as many equal parts as its box there meets
    /// spans of the surface (the larger number of u and v), so that a curve that crosses many spans of a surface does
    /// not lie in one span: the natural spans (see [`SurfaceCurve`]), cut by the range at its ends. A span cut by the
    /// range is divided as the whole span is, as [`CurveEval::span_at`] divides it.
    ///
    /// # Cost
    /// For a range asked before a lookup and a copy of its spans; otherwise [`SurfaceCurve::pieces`].
    fn spans(&self, t0: f64, t1: f64) -> Vec<f64> {
        let key = (total_order_key(t0), total_order_key(t1));
        self.span_lists
            .get_or_build(key, || {
                let pieces = self.pieces(t0, t1);
                let mut spans = Vec::with_capacity(pieces.len() + 1);
                spans.push(t0);
                spans.extend(pieces.iter().map(|p| p.hi));
                spans.into()
            })
            .to_vec()
    }

    /// The part of the span of the curve in the parameter plane that holds t, as [`CurveEval::spans`] divides it; a
    /// span without bounds is not divided.
    fn span_at(&self, t: f64) -> (f64, f64) {
        let (s0, s1) = self.pcurve.span_at(t);
        if !s0.is_finite() || !s1.is_finite() {
            return (s0, s1);
        }
        part_at(s0, s1, self.natural(s0, s1).parts, t)
    }

    /// The spans with the boxes of the parts of the natural spans, kept (see [`SurfaceCurve`]); the box of a span cut
    /// by the range the union of the kept boxes of the pieces of its part that it meets ([`SurfaceCurve::cut_box`]); on
    /// a span without bounds the box of the span itself.
    ///
    /// # Cost
    /// The pieces ([`SurfaceCurve::pieces`]) and a lookup per span, two more for the cut parts at the ends; on the
    /// first ask for a span of the curve in the parameter plane the boxes of its parts, and on the first cut of a part
    /// those of its pieces.
    fn span_boxes(&self, t0: f64, t1: f64) -> (Vec<f64>, Vec<Box3>) {
        let key = (total_order_key(t0), total_order_key(t1));
        let boxes = self.span_box_lists.get_or_build(key, || {
            let pieces = self.pieces(t0, t1);
            self.boxes_of(&pieces, CutEnds::Pieces).into()
        });
        (self.spans(t0, t1), boxes.to_vec())
    }

    /// In closed form where the curve has one ([`SurfaceCurve::closed_length`]); otherwise by quadrature.
    fn length(&self, t0: f64, t1: f64) -> Result<f64, SolveError> {
        match self.closed_length(t0, t1) {
            Some(length) => Ok(length),
            None => self.quadrature_length(t0, t1),
        }
    }

    /// The spans, cut where a NURBS curve in the parameter plane turns round ([`Nurbs::cut_where_it_turns`]), its
    /// directions taken into space by the derivatives of the surface at the middle of each part: C′ = S_u · u′ +
    /// S_v · v′ is short only where (u′, v′) is, on a regular surface.
    fn speed_spans(&self, t0: f64, t1: f64) -> Vec<f64> {
        let spans = self.spans(t0, t1);
        let PCurve::Nurbs2(c) = &self.pcurve else {
            return spans;
        };
        c.cut_where_it_turns(spans, |a, b| {
            let at = c.eval(a + (b - a) / 2.0);
            let d = self.surface.derivatives(at.x, at.y, 1);
            let (su, sv) = (d.at(1, 0), d.at(0, 1));
            move |p: Vec2| su * p.x + sv * p.y
        })
    }

    /// That of its curve in the parameter plane, which keeps it under a similarity.
    fn parameter_is_length(&self) -> bool {
        false
    }

    /// The image of the surface, and the curve in the parameter plane mapped by its factors ([`PCurve::mapped`]); the
    /// parameter stays, and so does the period it closes with. Empty where that curve has no image.
    fn similar(&self, t: &Transform) -> Option<Curve> {
        let pcurve = self.pcurve.mapped(1.0, self.surface.parameter_factors(t))?;
        Some(Curve::Surface(Arc::new(SurfaceCurve {
            closes: self.closes,
            ..SurfaceCurve::new(self.surface.similar(t)?, pcurve)
        })))
    }

    /// That of the curve in the parameter plane, cut where it leaves the part of the surface that is evaluated
    /// ([`crate::Surface::held_at_ends`]): a line in the parameter plane exactly, every other curve where its boxes
    /// prove it within that part ([`SurfaceCurve::held_in`]), empty where they prove nothing. Kept with the curve.
    fn held_range(&self) -> Option<Range> {
        *self.held.get_or_build(|| {
            let bounds = self.surface.held_at_ends(Box2::unbounded());
            let unbounded = [bounds.min.x, bounds.min.y, bounds.max.x, bounds.max.y]
                .iter()
                .all(|c| !c.is_finite());
            if unbounded {
                // A surface evaluated everywhere: the curve is held where the curve in the parameter plane is.
                return Some(self.pcurve.held_range());
            }
            self.held_in(bounds)
        })
    }

    /// The curve in the parameter plane is evaluated at `t` and its place lies in the part of the surface that is
    /// evaluated ([`crate::Surface::evaluated_at`]), each coordinate up to the parameter resolution: exact at the
    /// point, where the held range is proven over boxes.
    fn evaluated_at(&self, t: f64) -> bool {
        self.pcurve.held_range().holds(t) == Placement::Within && self.surface.evaluated_at(self.pcurve.eval(t))
    }
}

impl fmt::Display for SurfaceCurve {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "{} on {}", self.pcurve, self.surface)
    }
}

#[cfg(test)]
mod tests {
    use std::f64::consts::{PI, TAU};

    use pm_numerics::Vec2;

    use super::*;
    use crate::approximation::{half_widths, second_derivative_bounds};
    use crate::test_support::{
        check_curve_bounds, check_curve_bounds_to_fourth, check_curve_derivative_bound, check_curve_derivative_box,
        check_curve_derivatives, check_curve_transform, motion,
    };
    use crate::{
        Circle2, Cone, Cylinder, Frame, Frame2, KnotVector, Line2, LoftBlend, LoftSection, LoftSurface, NurbsCurve,
        NurbsCurve2, Plane, SectionMap, Sphere, Torus,
    };

    #[test]
    fn analytic_separation_requires_the_same_frequency_in_the_actual_parameter() {
        let f = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("a frame");
        let cylinder = Surface::Cylinder(Cylinder::new(f, 2.0));
        let rim = |rate| SurfaceCurve::new(cylinder.clone(), PCurve::Line2(Line2::new(Vec2::ZERO, Vec2::X * rate)));
        let around = crate::Curve::Circle(crate::Circle::new(f, 2.0));
        let reverse = around.reversed();
        let line = crate::Curve::Line(crate::Line::new(Vec3::ZERO, Vec3::X));
        let along = SurfaceCurve::new(
            Surface::Plane(Plane::new(f)),
            PCurve::Line2(Line2::new(Vec2::Y, Vec2::X * 2.0)),
        );
        for (c, on) in [
            (&around, rim(1.0)),
            (&reverse, rim(-1.0)),
            (&around, rim(-1.0)),
            (&line, along),
        ] {
            let bound = on
                .analytic_separation(c, -PI, PI)
                .expect("same frequency")
                .upper
                .expect("finite");
            for t in pm_numerics::part_bounds(-PI, PI, 64) {
                assert!(c.eval(t).dist(on.eval(t)) <= bound.value() + 1e-14);
            }
            if c == &reverse {
                assert!(bound.value() < 1e-14);
                assert!(
                    c.separations(&on, pm_numerics::Range::new(-PI, PI), 0.0, 1)
                        .next()
                        .expect("one range")
                        .upper
                        .expect("general bound")
                        .value()
                        >= bound.value()
                );
            }
        }
        assert!(rim(1.0 + f64::EPSILON).analytic_separation(&around, 0.0, TAU).is_none());
        assert!(rim(1.0).analytic_separation(&line, 0.0, 1.0).is_none());
        assert!(helix().analytic_separation(&around, 0.0, 1.0).is_none());
    }

    #[test]
    fn analytic_separation_on_a_sweep_requires_the_motion_of_the_actual_point() {
        use crate::{Circle, Line, SweepSurface, Twist};
        let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("a frame");
        let circle = Curve::Circle(Circle::new(frame, 2.0));
        let profile = Curve::Line(Line::new(Vec3::X * 2.0, Vec3::Z));
        let carried = |rate, u| {
            let surface = SweepSurface::new(profile.clone(), circle.clone(), Vec3::Z, 0.0, Twist::Rate(rate));
            SurfaceCurve::new(
                Surface::Sweep(Arc::new(surface)),
                PCurve::Line2(Line2::new(Vec2::X * u, Vec2::Y)),
            )
        };
        let offset = pm_numerics::LINEAR_RESOLUTION / 2.0;
        let path = carried(0.0, offset);
        let bound = path
            .analytic_separation(&circle, 0.0, TAU)
            .expect("a single rotation")
            .upper
            .expect("finite");
        assert!((bound.value() - offset).abs() < 1e-12);
        for part in circle.separations(&path, Range::new(0.0, TAU), 1e-5, crate::FIT_MAX_SPANS) {
            assert!(part.upper.expect("the rotation has bounded derivatives").value() >= offset);
        }
        assert!(carried(1.0, offset).analytic_separation(&circle, 0.0, TAU).is_none());
    }

    #[test]
    fn a_full_turn_without_a_velocity_enclosure_has_a_position_enclosure() {
        use crate::{Circle, Line, SweepSurface, Twist};
        let frame = Frame::new(Vec3::ZERO, Vec3::new(1.0, 2.0, 2.0), Vec3::X).expect("a frame");
        let circle = Curve::Circle(Circle::new(frame, 2.0));
        let profile = Curve::Line(Line::new(frame.x() * 2.0, frame.z()));
        // The tangent of the circle at 1 passes the direction within a thousandth of a radian. The circle lies across
        // the axes, so that the box of its derivative over every part of the turn about that place that is bounded on
        // its own holds the line of the direction.
        let tangent = circle.derivative(1.0).normalized().expect("a tangent");
        let beside = (tangent + frame.z() * 1e-3).normalized().expect("a direction");
        let sweep = SweepSurface::new(profile, circle.clone(), beside, 0.0, Twist::Rate(0.0));
        let lane = SurfaceCurve::new(
            Surface::Sweep(Arc::new(sweep)),
            PCurve::Line2(Line2::new(Vec2::X, Vec2::Y)),
        );
        assert!(lane.derivative_bound(0.0, TAU).is_none());
        let range = Range::new(0.0, TAU);
        let separation = circle.separations(&lane, range, 0.0, 1).next().expect("one turn");
        let diameter = separation.upper.expect("the orbit is bounded");
        for t in pm_numerics::part_bounds(0.0, TAU, 64) {
            assert!(circle.eval(t).dist(lane.eval(t)) <= diameter.value());
        }
        let short = Range::new(0.0, 0.01);
        assert!(lane.derivative_bound(short.lo(), short.hi()).is_some());
        let upper = circle
            .separations(&lane, short, 0.0, 1)
            .next()
            .expect("one arc")
            .upper
            .expect("finite");
        assert!(upper.value() < diameter.value());
    }

    fn helix() -> SurfaceCurve {
        let frame = Frame::new(Vec3::new(1.0, 2.0, 3.0), Vec3::Z, Vec3::X).expect("not parallel");
        let line = PCurve::Line2(Line2::new(Vec2::new(0.0, 0.0), Vec2::new(0.6, 0.8)));
        SurfaceCurve::new(Surface::Cylinder(Cylinder::new(frame, 2.0)), line)
    }

    #[test]
    fn tangent_lengths_scale_the_surface_partials_in_both_parameters() {
        let curve = helix();
        let span = Range::new(0.0, 0.5);
        let lengths = curve.tangent_lengths(span, [0.5, 3.0].map(UpperBound::new)).unwrap();
        for (bound, exact) in lengths.into_iter().zip([1.0, 3.0]) {
            assert!(bound.value() >= exact);
            assert!(bound.value() - exact < pm_numerics::CORRECTOR_TARGET);
        }
        let zero = curve.tangent_lengths(span, [UpperBound::ZERO; 2]).unwrap();
        assert!(zero.iter().all(|length| length.value() == 0.0));
    }

    /// Bounds asked again over a range are those computed anew, also on a clone and beside other ranges kept.
    #[test]
    fn derivative_bounds_are_kept_per_range() {
        let curve = helix();
        for (t0, t1) in [(0.0, 1.0), (0.0, 0.5), (0.0, 1.0)] {
            let anew = helix().composed_bounds_to_fourth(t0, t1);
            assert!(anew.is_some());
            assert_eq!(curve.derivative_bounds_to_fourth(t0, t1), anew);
            assert_eq!(curve.clone().derivative_bounds_to_fourth(t0, t1), anew);
        }
    }

    /// The axis of the helices of the tests, oblique, through (1, 2, 3).
    fn helix_frame() -> Frame {
        Frame::new(Vec3::new(1.0, 2.0, 3.0), Vec3::new(0.2, -0.3, 1.0), Vec3::X).expect("not parallel")
    }

    /// The radius, height and turns of the helices of the tests.
    const HELIX: (f64, f64, f64) = (2.0, 10.0, 2.5);

    /// Helices of the tests by whether left-handed and their taper: right- and left-handed on a cylinder, widening and
    /// narrowing on a cone.
    fn helices() -> [(bool, f64, Curve); 4] {
        let (radius, height, turns) = HELIX;
        [(false, 0.0), (true, 0.0), (false, 0.2), (true, -0.1)].map(|(left, taper)| {
            let helix = SurfaceCurve::helix(&helix_frame(), radius, height, turns, left, taper);
            (left, taper, Curve::Surface(Arc::new(helix)))
        })
    }

    #[test]
    fn a_helix_rises_by_its_height_over_its_turns_with_its_hand_and_its_taper() {
        let f = helix_frame();
        let (radius, height, turns) = HELIX;
        for (left, taper, c) in helices() {
            for k in 0..=20 {
                let t = k as f64 / 20.0;
                let d = c.eval(t) - f.origin();
                let rise = d.dot(f.z());
                let (sine, cosine) = sin_cos(TAU * turns * t * if left { -1.0 } else { 1.0 });
                let (taper_sine, taper_cosine) = sin_cos(taper);
                let expected = (f.x() * cosine + f.y() * sine) * (radius + rise * taper_sine / taper_cosine);
                assert!((rise - height * t).abs() < 1e-12, "the rise at {t}: {rise}");
                assert!(
                    (d - f.z() * rise).dist(expected) < 1e-12,
                    "left {left}, taper {taper}: off the radius at {t} by {}",
                    (d - f.z() * rise).dist(expected)
                );
            }
        }
    }

    #[test]
    fn a_helix_winds_about_the_axis_of_its_surface_and_a_parameter_line_does_not() {
        let (_, height, turns) = HELIX;
        for (left, taper, c) in helices() {
            let Curve::Surface(helix) = &c else {
                panic!("a helix is a curve on a surface");
            };
            let w = helix.winding().expect("a helix winds");
            // A narrowing helix lies on the cone turned over: its axis runs the other way, and so does its turn.
            let flipped = taper < 0.0;
            let expected_axis = if flipped { -helix_frame().z() } else { helix_frame().z() };
            let hand = if left == flipped { 1.0 } else { -1.0 };
            assert!(w.axis.dist(expected_axis) < 1e-15, "left {left}, taper {taper}");
            assert!(
                (w.rate - hand * TAU * turns).abs() < 1e-12,
                "left {left}, taper {taper}: {}",
                w.rate
            );
            // It rises by the height over [0, 1], along the axis of the frame as given, from its origin.
            let rise = if flipped { -w.rise } else { w.rise };
            assert!((rise - height).abs() < 1e-12, "left {left}, taper {taper}: {}", w.rise);
            assert!(
                (w.half_angle - taper.abs()).abs() < 1e-15,
                "the cone widens along its own axis"
            );
            assert!(w.origin.dist(helix_frame().origin()) < 1e-15);
        }
        let cylinder = Surface::Cylinder(Cylinder::new(helix_frame(), 2.0));
        for direction in [Vec2::new(1.0, 0.0), Vec2::new(0.0, 1.0)] {
            let line = PCurve::Line2(Line2::new(Vec2::ZERO, direction));
            assert_eq!(
                SurfaceCurve::new(cylinder.clone(), line).winding(),
                None,
                "{direction:?}"
            );
        }
        let plane = Surface::Plane(Plane::new(helix_frame()));
        let oblique = PCurve::Line2(Line2::new(Vec2::ZERO, Vec2::new(0.6, 0.8)));
        assert_eq!(SurfaceCurve::new(plane, oblique).winding(), None);
    }

    #[test]
    fn the_feet_of_a_point_on_a_helix_lie_in_its_feet_range_beyond_which_the_distance_grows() {
        let (radius, _, turns) = HELIX;
        let f = helix_frame();
        // Near the axis, beside the helix, on it, far from it and on the axis, at heights along it and beyond its ends.
        let points = [
            (0.5, 0.2, 3.0),
            (1.3, -1.9, 4.0),
            (radius, 0.0, 0.0),
            (-6.0, 7.0, 12.0),
            (0.0, 0.0, -7.0),
            (2.5, 1.0, 31.0),
        ]
        .map(|(x, y, z)| f.origin() + f.x() * x + f.y() * y + f.z() * z);
        let turn = 1.0 / turns;
        for (left, taper, c) in helices() {
            let Curve::Surface(helix) = &c else {
                panic!("a helix is a curve on a surface");
            };
            for p in points {
                let Some((lo, hi)) = helix.feet_range(p) else {
                    assert!(taper != 0.0, "a helix on a cylinder has a range of feet, left {left}");
                    continue;
                };
                assert!(taper == 0.0, "a helix on a cone has none, left {left}, taper {taper}");
                for end in [lo, hi] {
                    assert!((end / turn - (end / turn).round()).abs() < 1e-9, "whole turns: {end}");
                }
                assert!(lo < hi);
                // The distance sampled densely over a range wider by three turns to either side: every local minimum
                // lies in the range, and beyond it the distance grows away from it.
                let (a, b) = (lo - 3.0 * turn, hi + 3.0 * turn);
                let samples = 6000;
                let at = |k: usize| a + (b - a) * k as f64 / samples as f64;
                let d = |k: usize| c.eval(at(k)).dist(p);
                for k in 1..samples {
                    let (before, here, after) = (d(k - 1), d(k), d(k + 1));
                    if here < before && here < after {
                        assert!(
                            lo <= at(k) && at(k) <= hi,
                            "left {left}: a foot at {} beside [{lo}, {hi}]",
                            at(k)
                        );
                    }
                    if at(k) > hi {
                        assert!(after >= here - 1e-12, "left {left}: falling at {} beyond {hi}", at(k));
                    }
                    if at(k) < lo {
                        assert!(before >= here - 1e-12, "left {left}: falling at {} before {lo}", at(k));
                    }
                }
            }
        }
        // A circle, a generator and a line on a plane wind about no axis.
        let cylinder = Surface::Cylinder(Cylinder::new(f, radius));
        for direction in [Vec2::new(1.0, 0.0), Vec2::new(0.0, 1.0)] {
            let line = PCurve::Line2(Line2::new(Vec2::ZERO, direction));
            assert_eq!(SurfaceCurve::new(cylinder.clone(), line).feet_range(points[0]), None);
        }
        let oblique = PCurve::Line2(Line2::new(Vec2::ZERO, Vec2::new(0.6, 0.8)));
        assert_eq!(
            SurfaceCurve::new(Surface::Plane(Plane::new(f)), oblique).feet_range(points[0]),
            None
        );
    }

    #[test]
    fn a_straight_line_on_a_plane_or_a_cylinder_has_a_constant_speed_and_its_length_in_closed_form() {
        let frame = helix_frame();
        let line = PCurve::Line2(Line2::new(Vec2::new(0.3, -0.2), Vec2::new(1.7, 0.6)));
        let on_cylinder = SurfaceCurve::new(Surface::Cylinder(Cylinder::new(frame, 2.0)), line.clone());
        let on_plane = SurfaceCurve::new(Surface::Plane(Plane::new(frame)), line.clone());
        let on_cone = SurfaceCurve::new(Surface::Cone(Cone::new(frame, 2.0, 0.3)), line);
        assert_eq!(on_cylinder.constant_speed(), Some(Vec2::new(2.0 * 1.7, 0.6).length()));
        assert_eq!(on_plane.constant_speed(), Some(Vec2::new(1.7, 0.6).length()));
        assert_eq!(
            on_cone.constant_speed(),
            None,
            "the radius of a cone, and with it the speed, changes"
        );
        for c in [&on_cylinder, &on_plane] {
            for t in [0.0, 0.4, 1.3] {
                let speed = c.derivatives(t, 1).at(1).length();
                assert!((speed - c.constant_speed().expect("constant")).abs() < 1e-12);
            }
            // The closed form against the quadrature it replaces.
            let (closed, quadrature) = (
                c.length(0.2, 1.4).expect("closed"),
                c.quadrature_length(0.2, 1.4).expect("converges"),
            );
            assert!(
                (closed - quadrature).abs() < 1e-9 * closed,
                "{closed} against {quadrature}"
            );
        }
    }

    #[test]
    fn a_spline_on_a_cylinder_that_turns_round_on_a_short_way_has_the_length_of_the_unrolled_one() {
        // Out along a cylinder of the radius 20 and back, 10⁻⁴ wide, the turn beside the middle of the span; unrolled
        // into a plane a curve keeps its length.
        let radius = 20.0;
        let cylinder = Surface::Cylinder(Cylinder::new(helix_frame(), radius));
        for back in [0.1, 1.0, 2.2, 30.0] {
            let unrolled = [(0.0, 0.0), (60.0, 80.0), (0.6 * back - 1e-4, 0.8 * back)];
            let points = unrolled.map(|(x, y)| Vec2::new(x / radius, y)).to_vec();
            let on = NurbsCurve2::bezier(points).expect("a regular curve");
            let c = SurfaceCurve::new(cylinder.clone(), PCurve::Nurbs2(Arc::new(on)));
            let flat =
                NurbsCurve::bezier(unrolled.map(|(x, y)| Vec3::new(x, y, 0.0)).to_vec()).expect("a regular curve");
            let length = c.length(0.0, 1.0).expect("converges");
            let expected = flat.length(0.0, 1.0).expect("converges");
            assert!(
                (length - expected).abs() < 1e-8,
                "{back} back: {length}, not {expected}"
            );
        }
    }

    #[test]
    fn a_straight_line_on_a_cone_has_its_length_in_closed_form() {
        // A helix, a generator, a circle, and a line that passes the apex (the radius 2 + v · sin 0.3 vanishes at
        // v = −6.77, which the line reaches at t = −10.95): the closed form against the quadrature it replaces, both
        // ways along the range.
        let cone = Surface::Cone(Cone::new(helix_frame(), 2.0, 0.3));
        let lines = [
            (Vec2::new(0.3, -0.2), Vec2::new(1.7, 0.6), (0.2, 4.4)),
            (Vec2::new(0.3, -0.2), Vec2::new(0.0, 0.6), (0.2, 4.4)),
            (Vec2::new(0.3, -0.2), Vec2::new(1.7, 0.0), (0.2, 4.4)),
            (Vec2::new(0.3, -0.2), Vec2::new(1.7, 0.6), (-12.0, -10.0)),
        ];
        for (origin, direction, (t0, t1)) in lines {
            let c = SurfaceCurve::new(cone.clone(), PCurve::Line2(Line2::new(origin, direction)));
            let closed = c.closed_length(t0, t1).expect("a line on a cone");
            let quadrature = c.quadrature_length(t0, t1).expect("converges");
            assert!(
                (closed - quadrature).abs() < 1e-9 * closed,
                "{direction:?} over [{t0}, {t1}]: {closed} against {quadrature}"
            );
            assert_eq!(c.closed_length(t1, t0), Some(-closed), "signed");
            assert_eq!(c.length(t0, t1), Ok(closed));
        }
        let curved = SurfaceCurve::new(
            cone,
            PCurve::Circle2(Circle2::new(Frame2::new(Vec2::ZERO, Vec2::X, Vec2::Y), 1.0)),
        );
        assert_eq!(
            curved.closed_length(0.0, 1.0),
            None,
            "a curve that is no line in the parameter plane"
        );
    }

    #[test]
    fn the_fourth_and_fifth_derivatives_of_a_helix_are_those_of_its_surface_along_its_line() {
        let step = 1e-5;
        for (left, taper, c) in helices() {
            assert!(c.has_higher_derivatives());
            for t in [0.1, 0.5, 0.9] {
                check_curve_derivatives(&c, t);
                let third = |t: f64| c.derivatives(t, 3).at(3);
                let fourth = |t: f64| c.fourth_derivative(t).expect("a closed form");
                let fifth = c.fifth_derivative(t).expect("a closed form");
                let quotient4 = (third(t + step) - third(t - step)) * (0.5 / step);
                let quotient5 = (fourth(t + step) - fourth(t - step)) * (0.5 / step);
                for (found, quotient) in [(fourth(t), quotient4), (fifth, quotient5)] {
                    assert!(
                        found.dist(quotient) < 1e-6 * (1.0 + quotient.length()),
                        "left {left}, taper {taper} at {t}: {found:?} against {quotient:?}"
                    );
                }
            }
        }
        // Along a curve in the parameter plane that is no line, a curve on a cylinder has the fourth and no fifth.
        let frame = helix_frame();
        let bent = Curve::Surface(Arc::new(SurfaceCurve::new(
            Surface::Cylinder(Cylinder::new(frame, 2.0)),
            PCurve::Circle2(Circle2::new(Frame2::new(Vec2::new(1.0, 0.0), Vec2::X, Vec2::Y), 0.5)),
        )));
        assert!(bent.has_fourth_derivative() && !bent.has_higher_derivatives());
        assert!(bent.fourth_derivative(0.3).is_some());
        assert_eq!(bent.fifth_derivative(0.3), None);
        assert_eq!(bent.fifth_derivative_bound(0.1, 0.4), None);
        // On an offset, which has no partial derivatives of the fourth order, neither.
        let on_offset = Curve::Surface(Arc::new(SurfaceCurve::new(
            crate::test_support::offset_cylinder(),
            PCurve::Circle2(Circle2::new(Frame2::new(Vec2::new(1.0, 0.0), Vec2::X, Vec2::Y), 0.5)),
        )));
        assert!(!on_offset.has_fourth_derivative() && !on_offset.has_higher_derivatives());
        assert_eq!(on_offset.fourth_derivative(0.3), None);
        assert_eq!(on_offset.fifth_derivative(0.3), None);
    }

    /// A curve of every type in the parameter plane, over t in [0, 1] within (0, 1)².
    fn plane_curves() -> Vec<PCurve> {
        let centre = Vec2::new(0.5, 0.45);
        let knots = |knots: Vec<f64>| Arc::new(crate::KnotVector::new(3, knots, false).expect("valid knots"));
        let points = vec![
            Vec2::new(0.1, 0.2),
            Vec2::new(0.3, 0.9),
            Vec2::new(0.5, 0.1),
            Vec2::new(0.8, 0.7),
            Vec2::new(0.9, 0.3),
        ];
        let nurbs = |weights: Vec<f64>| {
            let knots = knots(vec![0.0, 0.0, 0.0, 0.0, 0.4, 1.0, 1.0, 1.0, 1.0]);
            PCurve::Nurbs2(Arc::new(
                crate::NurbsCurve2::new(knots, points.clone(), weights).expect("regular"),
            ))
        };
        vec![
            PCurve::Line2(Line2::new(Vec2::new(0.1, 0.2), Vec2::new(0.7, 0.4))),
            PCurve::Circle2(Circle2::new(Frame2::new(centre, Vec2::X, Vec2::Y), 0.3)),
            PCurve::Ellipse2(crate::Ellipse2::new(Frame2::new(centre, Vec2::Y, -Vec2::X), 0.4, 0.15)),
            PCurve::Sinusoid2(crate::Sinusoid2::new(Vec2::new(0.1, 0.5), 0.8, 0.2, -0.1)),
            nurbs(Vec::new()),
            nurbs(vec![1.0, 2.0, 0.7, 1.5, 1.0]),
        ]
    }

    /// Checks that `next` is the derivative of `lower` at t, by its difference quotient.
    fn check_next(lower: impl Fn(f64) -> Vec3, next: Vec3, t: f64, what: &str) {
        let step = 1e-5;
        let quotient = (lower(t + step) - lower(t - step)) * (0.5 / step);
        assert!(
            next.dist(quotient) < 1e-6 * (1.0 + quotient.length()),
            "{what} at {t}: {next:?} against {quotient:?}"
        );
    }

    #[test]
    fn the_fourth_derivative_in_the_parameter_plane_is_the_derivative_of_the_third() {
        for c in plane_curves() {
            let in_space = |d: Vec2| Vec3::new(d.x, d.y, 0.0);
            for t in [0.1, 0.35, 0.8] {
                let third = |t: f64| in_space(c.derivatives(t, 3).at(3));
                check_next(third, in_space(c.fourth_derivative(t)), t, &c.to_string());
            }
        }
        // Beyond its range a spline runs on as a cubic and a line.
        let spline = &plane_curves()[4];
        assert_eq!(spline.fourth_derivative(-0.01), Vec2::ZERO);
        assert_eq!(spline.fourth_derivative(5.0), Vec2::ZERO);
    }

    #[test]
    fn the_fourth_derivative_of_a_curve_on_a_surface_is_the_derivative_of_the_third() {
        let frame = helix_frame();
        let wave = |u: f64, v: f64| {
            Ok(Vec3::new(
                u,
                v,
                0.2 * pm_numerics::sin(3.0 * u) * pm_numerics::cos(2.0 * v),
            ))
        };
        let (waved, _) =
            crate::NurbsSurface::fit(vec![0.0, 1.0], vec![0.0, 1.0], [false; 2], wave).expect("a smooth surface");
        for surface in [
            Surface::Cylinder(Cylinder::new(frame, 2.0)),
            Surface::Cone(Cone::new(frame, 2.0, 0.4)),
            Surface::Plane(crate::Plane::new(frame)),
            Surface::Sphere(crate::Sphere::new(frame, 2.0)),
            Surface::Torus(crate::Torus::new(frame, 3.0, 1.0)),
            Surface::Nurbs(Arc::new(waved)),
        ] {
            for pcurve in plane_curves() {
                let what = format!("{pcurve} on {surface}");
                let curve = Curve::Surface(Arc::new(SurfaceCurve::new(surface.clone(), pcurve)));
                assert!(curve.has_fourth_derivative(), "{what}");
                for t in [0.1, 0.3333, 0.8] {
                    let fourth = curve.fourth_derivative(t).expect("a closed form");
                    check_next(|t| curve.derivatives(t, 3).at(3), fourth, t, &what);
                }
            }
        }
    }

    #[test]
    fn the_chain_rule_of_the_fourth_order_gives_a_straight_line_what_its_surface_has_along_it() {
        let cone = Surface::Cone(Cone::new(helix_frame(), 2.0, 0.4));
        let line = PCurve::Line2(Line2::new(Vec2::new(0.1, 0.2), Vec2::new(0.7, 0.4)));
        let c = line.derivatives(0.3, MAX_DERIVATIVE_ORDER);
        let uv = c.at(0);
        let fourth = cone.fourth_derivatives(uv.x, uv.y).expect("a closed form");
        let lower = cone.derivatives(uv.x, uv.y, MAX_DERIVATIVE_ORDER);
        let general = lower.fourth_along_curve(&fourth, &c, line.fourth_derivative(0.3));
        let along = Curve::Surface(Arc::new(SurfaceCurve::new(cone, line))).fourth_derivative(0.3);
        assert!(along.expect("a closed form").dist(general) < 1e-14);
    }

    #[test]
    fn the_fifth_derivative_bound_of_a_helix_holds_and_its_enclosures_hold_its_derivatives() {
        let step = 1e-5;
        for (left, taper, c) in helices() {
            for (t0, t1) in [(0.0, 1.0), (0.2, 0.3), (0.61, 0.62)] {
                let bound = c.fifth_derivative_bound(t0, t1).expect("a bound");
                let enclosures = c.derivative_enclosures(t0, t1).expect("finite enclosures");
                for k in 0..=20 {
                    let t = t0 + step + (t1 - t0 - 2.0 * step) * k as f64 / 20.0;
                    let fourth = |t: f64| c.fourth_derivative(t).expect("a closed form");
                    let difference = ((fourth(t + step) - fourth(t - step)) * (0.5 / step)).length();
                    assert!(
                        difference <= bound * (1.0 + 1e-6) + 1e-6,
                        "left {left}, taper {taper}: |C⁽⁵⁾| ≈ {difference} exceeds {bound} at {t}"
                    );
                    let d = c.derivatives(t, 3);
                    let values = [
                        d.at(1),
                        d.at(2),
                        d.at(3),
                        fourth(t),
                        c.fifth_derivative(t).expect("a closed form"),
                    ];
                    for (order, (value, enclosure)) in values.iter().zip(enclosures).enumerate() {
                        for (i, range) in enclosure.iter().enumerate() {
                            let x = value.component(i);
                            let slack = 1e-9 * (1.0 + value.length());
                            assert!(
                                range.lo() - slack <= x && x <= range.hi() + slack,
                                "left {left}, taper {taper}: the derivative {} at {t}, coordinate {i}: {x} outside \
                                 {range:?}",
                                order + 1
                            );
                        }
                    }
                }
            }
        }
    }

    /// Four curves in the parameter plane about (1, 0): a cubic spline, a circle, a line along u and one along v; each
    /// runs over [0.1, 0.9] within v ∈ [−0.6, 0.7], inside the domain of a sphere and of a cone of radius 2.
    fn pcurves() -> [PCurve; 4] {
        let knots = std::sync::Arc::new(
            KnotVector::new(3, vec![0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0], false).expect("knots"),
        );
        let points = vec![
            Vec2::new(0.1, -0.5),
            Vec2::new(0.8, 0.2),
            Vec2::new(1.5, -0.3),
            Vec2::new(2.2, 0.4),
        ];
        [
            PCurve::Nurbs2(std::sync::Arc::new(
                NurbsCurve2::new(knots, points, Vec::new()).expect("a cubic"),
            )),
            PCurve::Circle2(Circle2::new(Frame2::new(Vec2::new(1.0, 0.2), Vec2::X, Vec2::Y), 0.5)),
            PCurve::Line2(Line2::new(Vec2::new(0.3, 0.4), Vec2::new(1.0, 0.0))),
            PCurve::Line2(Line2::new(Vec2::new(0.3, -0.6), Vec2::new(0.0, 1.0))),
        ]
    }

    /// The places of the control points of a cubic with the clamped knots `knots` at which it is its own parameter:
    /// the mean of every three knots in a row, the first and the last left out.
    fn own_parameter(knots: &[f64]) -> Vec<f64> {
        knots[1..knots.len() - 1]
            .windows(3)
            .map(|w| (w[0] + w[1] + w[2]) / 3.0)
            .collect()
    }

    /// A flat surface over [0, 3] × [0, 1], cubic along u with knots at u = 1 and 2: the point (u, v, 0).
    fn three_spans() -> Surface {
        let knots = vec![0.0, 0.0, 0.0, 0.0, 1.0, 2.0, 3.0, 3.0, 3.0, 3.0];
        let points = own_parameter(&knots)
            .into_iter()
            .flat_map(|u| [Vec3::new(u, 0.0, 0.0), Vec3::new(u, 1.0, 0.0)])
            .collect();
        let along = std::sync::Arc::new(KnotVector::new(3, knots, false).expect("knots"));
        let across = std::sync::Arc::new(KnotVector::new(1, vec![0.0, 0.0, 1.0, 1.0], false).expect("knots"));
        Surface::Nurbs(std::sync::Arc::new(
            crate::NurbsSurface::new(along, across, points, Vec::new()).expect("a surface"),
        ))
    }

    /// The line v = 0.5 from u = 0 to 3 with the parameter u, as a cubic with the clamped knots `knots`.
    fn along_u(knots: Vec<f64>) -> PCurve {
        let points = own_parameter(&knots).into_iter().map(|u| Vec2::new(u, 0.5)).collect();
        let knots = std::sync::Arc::new(KnotVector::new(3, knots, false).expect("knots"));
        PCurve::Nurbs2(std::sync::Arc::new(
            NurbsCurve2::new(knots, points, Vec::new()).expect("a line"),
        ))
    }

    #[test]
    fn a_joint_search_across_bounded_ends_uses_only_the_defined_part_of_the_pcurve() {
        let PCurve::Nurbs2(line) = along_u(vec![0.0, 0.0, 0.0, 0.0, 3.0, 3.0, 3.0, 3.0]) else {
            unreachable!("the line is a cubic");
        };
        let limited = (*line).clone().bounded([crate::DomainLimit::EndOfData; 2]);
        let curve = SurfaceCurve::new(three_spans(), PCurve::Nurbs2(Arc::new(limited)));
        let joints = curve.joints(0.0, 3.0);
        assert!(joints.iter().any(|&(at, _)| at == 1.0));
        assert_eq!(curve.joints(-1.0, 4.0), joints);
        assert!(curve.joints(4.0, 5.0).is_empty());
    }

    #[test]
    fn a_span_of_a_curve_is_divided_by_the_knots_of_the_surface_it_crosses() {
        // One span over the three spans of the surface: three parts.
        let one = SurfaceCurve::new(three_spans(), along_u(vec![0.0, 0.0, 0.0, 0.0, 3.0, 3.0, 3.0, 3.0]));
        assert_eq!(one.spans(0.0, 3.0), vec![0.0, 1.0, 2.0, 3.0]);
        // The same line with its own knots on those of the surface: each of its spans lies on one span of the
        // surface, ends at its knots and is one part, although its box, grown for rounding, reaches past them.
        let own = SurfaceCurve::new(
            three_spans(),
            along_u(vec![0.0, 0.0, 0.0, 0.0, 1.0, 2.0, 3.0, 3.0, 3.0, 3.0]),
        );
        assert_eq!(own.spans(0.0, 3.0), vec![0.0, 1.0, 2.0, 3.0]);
        // Knots of its own between those of the surface: a span that crosses one knot of the surface is two parts.
        let between = SurfaceCurve::new(
            three_spans(),
            along_u(vec![0.0, 0.0, 0.0, 0.0, 1.5, 3.0, 3.0, 3.0, 3.0]),
        );
        assert_eq!(between.spans(0.0, 3.0), vec![0.0, 0.75, 1.5, 2.25, 3.0]);
    }

    #[test]
    fn a_knot_counts_where_it_lies_deeper_in_the_box_than_the_box_is_grown() {
        let grown = 1e-12;
        // The bounds alone, or none: one span.
        assert_eq!(crossed(&[0.0, 1.0], grown), 1);
        assert_eq!(crossed(&[], grown), 1);
        // A knot at an end of the curve lies as far inside the box as the box is grown: no span beyond it.
        assert_eq!(crossed(&[-grown, 0.0, 1.0, 1.0 + grown], grown), 1);
        // Knots inside: a span more per knot.
        assert_eq!(crossed(&[-grown, 0.0, 0.25, 0.5, 1.0, 1.0 + grown], grown), 3);
        // A knot the curve passes by more than the resolution counts; one it reaches within it does not.
        assert_eq!(crossed(&[0.0, 4.0 * grown, 1.0], grown), 2);
        assert_eq!(crossed(&[0.0, 1.5 * grown, 1.0], grown), 1);
    }

    #[test]
    fn the_region_of_a_curve_ending_on_knots_of_the_surface_is_the_span_between_them() {
        // The line along u with its knots on those of the surface: its middle span [1, 2] is asked about over the span
        // [1, 2] of the surface, not over the slivers of the spans beside it that its grown box reaches.
        let own = SurfaceCurve::new(
            three_spans(),
            along_u(vec![0.0, 0.0, 0.0, 0.0, 1.0, 2.0, 3.0, 3.0, 3.0, 3.0]),
        );
        let held = own.pcurve().bounding_box(1.0, 2.0);
        assert!(
            held.min.x < 1.0 && held.max.x > 2.0,
            "the box is grown past the knots: {held:?}"
        );
        // Its hull ends on the knots within the rounding of the Bézier points: the same parameters.
        let region = own.bounds_region(1.0, 2.0).expect("a region");
        assert!(
            same_parameter(region.min.x, 1.0) && same_parameter(region.max.x, 2.0),
            "{region:?}"
        );
        // On one span of the surface its third derivatives do not jump: the fourth derivative of the curve is bounded,
        // and the bounds hold as the general check of the bounds over the range tests.
        let bounds = own.derivative_bounds_to_fourth(1.0, 2.0).expect("bounds");
        assert!(bounds[3].is_finite(), "{bounds:?}");
        check_curve_bounds_to_fourth(&own, 1.0, 2.0);
        // A span that crosses a knot of the surface reaches over both spans: no bound of the fourth derivative.
        let across = SurfaceCurve::new(
            three_spans(),
            along_u(vec![0.0, 0.0, 0.0, 0.0, 1.5, 3.0, 3.0, 3.0, 3.0]),
        );
        let region = across.bounds_region(0.0, 1.5).expect("a region");
        assert!(
            same_parameter(region.min.x, 0.0) && same_parameter(region.max.x, 1.5),
            "{region:?}"
        );
        assert!(!across.derivative_bounds_to_fourth(0.0, 1.5).expect("bounds")[3].is_finite());
        check_curve_bounds_to_fourth(&across, 0.0, 1.5);
    }

    #[test]
    fn the_bounds_of_the_higher_derivatives_hold_by_the_chain_rule_on_every_analytic_surface() {
        let frame = Frame::new(Vec3::new(1.0, 2.0, 3.0), Vec3::Z, Vec3::X).expect("not parallel");
        let surfaces = [
            Surface::Plane(Plane::new(frame)),
            Surface::Cylinder(Cylinder::new(frame, 2.0)),
            Surface::Cone(Cone::new(frame, 2.0, 0.4)),
            Surface::Sphere(Sphere::new(frame, 2.0)),
            Surface::Torus(Torus::new(frame, 3.0, 1.0)),
        ];
        for surface in &surfaces {
            for pcurve in pcurves() {
                let c = SurfaceCurve::new(surface.clone(), pcurve);
                for (t0, t1) in [(0.1, 0.9), (0.4, 0.45)] {
                    check_curve_bounds_to_fourth(&c, t0, t1);
                }
                // A single parameter, whose box in the plane is a point, has no region about it ([`NoRegion::Point`]):
                // the bounds over the span about it hold there.
                assert_eq!(c.bounds_region(0.4, 0.4), Err(NoRegion::Point), "{c}");
                check_bounds_at(&c, 0.4);
            }
        }
    }

    /// The bounds of the curve `c` over the single parameter `t` hold there, up to the fourth derivative.
    fn check_bounds_at(c: &SurfaceCurve, t: f64) {
        let bounds = c
            .derivative_bounds_to_fourth(t, t)
            .unwrap_or_else(|| panic!("no bounds of {c} at {t}"));
        let at = c.derivatives(t, 3);
        let fourth = c
            .fourth_derivative(t)
            .unwrap_or_else(|| panic!("no fourth derivative of {c} at {t}"));
        for (k, d) in [at.at(1), at.at(2), at.at(3), fourth].into_iter().enumerate() {
            let bound = bounds[k].value();
            assert!(
                bound.is_finite() && d.length() <= bound * (1.0 + 1e-12) + 1e-12,
                "{c} at {t}: derivative {} of length {}, bound {bound}",
                k + 1,
                d.length()
            );
        }
    }

    #[test]
    fn over_a_single_parameter_the_bounds_are_those_of_its_span_and_across_a_joint_the_fourth_is_unbounded() {
        // A cubic on a cone with a simple knot at 1, where its third derivative jumps: two spans.
        let knots = KnotVector::new(3, vec![0.0, 0.0, 0.0, 0.0, 1.0, 2.0, 2.0, 2.0, 2.0], false).expect("knots");
        let points = vec![
            Vec2::new(0.1, 0.0),
            Vec2::new(0.3, 0.4),
            Vec2::new(0.6, 0.5),
            Vec2::new(0.9, 0.1),
            Vec2::new(1.1, 0.6),
        ];
        let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
        let c = SurfaceCurve::new(
            Surface::Cone(Cone::new(frame, 2.0, 0.1)),
            PCurve::Nurbs2(Arc::new(
                NurbsCurve2::new(Arc::new(knots), points, Vec::new()).expect("a cubic"),
            )),
        );
        // Within the first span, and at the knot, which the span that begins there holds.
        for t in [0.5, 1.0] {
            let (lo, hi) = c.span_at(t);
            assert_eq!(
                c.derivative_bounds_to_fourth(t, t),
                c.derivative_bounds_to_fourth(lo, hi),
                "at {t}, over the span from {lo} to {hi}"
            );
            check_bounds_at(&c, t);
        }
        // A range that takes in the knot by a rounding to either side: the bounds of both spans, and none of the fourth
        // derivative across the jump of the third.
        let (before, after) = (1.0 - f64::EPSILON, 1.0 + f64::EPSILON);
        let across = c.derivative_bounds_to_fourth(before, after).expect("bounds");
        let [left, right] = [before, after].map(|t| c.derivative_bounds_to_fourth(t, t).expect("bounds"));
        for k in 0..3 {
            assert_eq!(across[k], left[k].larger(right[k]), "derivative {}", k + 1);
        }
        assert!(!across[3].is_finite(), "{across:?}");
    }

    #[test]
    fn the_bounds_of_a_curve_hold_at_the_pole_of_a_sphere_and_the_apex_of_a_cone_and_are_none_beyond_the_domain() {
        use std::f64::consts::FRAC_PI_2;
        let frame = Frame::new(Vec3::new(1.0, 2.0, 3.0), Vec3::Z, Vec3::X).expect("not parallel");
        let line = |origin: Vec2, direction: Vec2| PCurve::Line2(Line2::new(origin, direction));
        // On the sphere a meridian up to the pole and a circle of latitude just below it.
        let sphere = Surface::Sphere(Sphere::new(frame, 2.0));
        let meridian = SurfaceCurve::new(
            sphere.clone(),
            line(Vec2::new(0.3, FRAC_PI_2 - 1.0), Vec2::new(0.0, 1.0)),
        );
        check_curve_bounds_to_fourth(&meridian, 0.5, 1.0);
        let below = SurfaceCurve::new(sphere, line(Vec2::new(0.0, FRAC_PI_2 - 0.01), Vec2::new(1.0, 0.0)));
        check_curve_bounds_to_fourth(&below, 0.2, 1.4);
        // On the cone a generator up to the apex and a circle just above it.
        let cone = Cone::new(frame, 2.0, 0.4);
        let apex = cone.apex_v();
        let cone = Surface::Cone(cone);
        let generator = SurfaceCurve::new(cone.clone(), line(Vec2::new(0.3, apex + 1.0), Vec2::new(0.0, -1.0)));
        check_curve_bounds_to_fourth(&generator, 0.0, 1.0);
        let above = SurfaceCurve::new(cone.clone(), line(Vec2::new(0.0, apex + 0.01), Vec2::new(1.0, 0.0)));
        check_curve_bounds_to_fourth(&above, 0.2, 1.4);
        // A circle beyond the apex lies outside the domain: no region about it ([`NoRegion::BeyondDomain`]), no
        // bounds.
        let beyond = SurfaceCurve::new(cone, line(Vec2::new(0.0, apex - 1.0), Vec2::new(1.0, 0.0)));
        assert_eq!(beyond.bounds_region(0.2, 1.4), Err(NoRegion::BeyondDomain));
        assert_eq!(beyond.derivative_bounds_to_fourth(0.2, 1.4), None);
        assert!(!Curve::Surface(Arc::new(beyond)).has_taylor_pieces(0.2, 1.4));
        // A piece within the parameter resolution in the plane: a point ([`NoRegion::Point`]).
        assert_eq!(above.bounds_region(0.4, 0.4), Err(NoRegion::Point));
    }

    #[test]
    fn only_a_curve_on_a_surface_with_taylor_patches_takes_taylor_pieces() {
        let frame = Frame::new(Vec3::new(1.0, 2.0, 3.0), Vec3::Z, Vec3::X).expect("not parallel");
        let without = [
            Surface::Plane(Plane::new(frame)),
            Surface::Cylinder(Cylinder::new(frame, 2.0)),
            Surface::Cone(Cone::new(frame, 2.0, 0.4)),
            Surface::Sphere(Sphere::new(frame, 2.0)),
        ];
        for surface in without {
            for pcurve in pcurves() {
                let c = Curve::Surface(Arc::new(SurfaceCurve::new(surface.clone(), pcurve)));
                // The bounds are there, the pieces are not: the property decides, not the bounds.
                assert!(!c.has_taylor_pieces(0.1, 0.9), "{c}");
                assert!(c.derivative_bounds_to_fourth(0.1, 0.9).is_some(), "{c}");
                assert!(c.approximate(0.1, 0.9).is_none(), "{c}");
            }
        }
        assert!(!Curve::Surface(Arc::new(helix())).has_taylor_pieces(0.0, 1.0));
        let torus = Surface::Torus(Torus::new(frame, 3.0, 1.0));
        for pcurve in pcurves() {
            let on = SurfaceCurve::new(torus.clone(), pcurve);
            let c = Curve::Surface(Arc::new(on.clone()));
            assert!(c.has_taylor_pieces(0.1, 0.9), "{c}");
            for (t0, t1) in [(0.1, 0.9), (0.4, 0.45)] {
                // The Taylor piece of the curve holds it within its deviation.
                let piece = c.approximate(t0, t1).expect("a piece");
                for i in 0..=16 {
                    let t = t0 + (t1 - t0) * f64::from(i) / 16.0;
                    let gap = piece.segment.value(t).dist(on.eval(t));
                    assert!(
                        gap <= piece.deviation + 1e-12,
                        "{on} at {t}: {gap} beyond {}",
                        piece.deviation
                    );
                }
            }
        }
    }

    #[test]
    fn a_line_on_a_cylinder_is_a_helix() {
        let h = helix();
        let p = h.eval(5.0);
        let local = Vec3::new(p.x - 1.0, p.y - 2.0, p.z - 3.0);
        assert!((local.x * local.x + local.y * local.y - 4.0).abs() < 1e-12);
        assert!((local.z - 4.0).abs() < 1e-12, "v = 0.8 · 5");
        for t in [0.0, 1.3, 7.0] {
            check_curve_derivatives(&h, t);
        }
        check_curve_bounds(&h, 0.0, 9.0);
        check_curve_transform(&h, &motion(), 2.5);
    }

    /// A cubic NURBS in the parameter plane of a cylinder of radius 2 that winds once and a half around it in u over
    /// the knot intervals [0, 1], [1, 2], [2, 3]: a span of the curve meets several quarters of the cylinder.
    fn winding() -> SurfaceCurve {
        let frame = Frame::new(Vec3::new(1.0, 2.0, 3.0), Vec3::Z, Vec3::X).expect("not parallel");
        let knots = crate::KnotVector::new(3, vec![0.0, 0.0, 0.0, 0.0, 1.0, 2.0, 3.0, 3.0, 3.0, 3.0], false)
            .expect("valid knots");
        let points = [(0.0, 0.0), (1.5, 0.4), (3.2, -0.3), (5.0, 1.0), (7.1, 0.2), (9.4, 0.8)]
            .map(|(u, v)| Vec2::new(u, v))
            .to_vec();
        let pcurve = crate::NurbsCurve2::new(Arc::new(knots), points, Vec::new()).expect("a regular curve");
        SurfaceCurve::new(
            Surface::Cylinder(Cylinder::new(frame, 2.0)),
            PCurve::Nurbs2(Arc::new(pcurve)),
        )
    }

    /// Ranges that cut the spans of [`winding`] in their middles, at their bounds, a rounding beside a bound and in
    /// the extension beyond the knots.
    fn ranges() -> Vec<(f64, f64)> {
        let rounding = 1e-13;
        vec![
            (0.0, 3.0),
            (0.3, 2.6),
            (1.0, 2.0),
            (1.0 - rounding, 2.0 + rounding),
            (0.45, 0.55),
            (0.5, 0.5001),
            (-0.5, 3.4),
        ]
    }

    #[test]
    fn the_spans_are_the_natural_spans_cut_by_the_range() {
        // Every span of a range is the span at its middle, cut by the range (the general case of the division of the
        // whole span); a bound a rounding beside a natural bound leaves no sliver.
        let c = winding();
        assert!(
            c.spans(0.0, 3.0).len() > 4,
            "the spans of the curve in the parameter plane are divided"
        );
        for (t0, t1) in ranges() {
            let spans = c.spans(t0, t1);
            assert_eq!((spans[0], spans[spans.len() - 1]), (t0, t1));
            for w in spans.windows(2) {
                assert!(
                    !is_sliver(w[0], w[1]) || is_sliver(t0, t1),
                    "a sliver {w:?} over [{t0}, {t1}]"
                );
                let (s0, s1) = c.span_at(w[0] + (w[1] - w[0]) / 2.0);
                let cut = (s0.max(t0), s1.min(t1));
                let joined = is_sliver(w[0], cut.0) && is_sliver(w[1], cut.1);
                assert!(cut == (w[0], w[1]) || joined, "{w:?} against {cut:?} over [{t0}, {t1}]");
            }
        }
        // A range inside a span of the curve in the parameter plane has the parts of the whole span, not its own.
        let inner = c.spans(0.45, 0.55);
        let (s0, s1) = c.pcurve().span_at(0.5);
        let whole: Vec<f64> = c.spans(s0, s1).into_iter().filter(|&b| 0.45 < b && b < 0.55).collect();
        assert_eq!(inner[1..inner.len() - 1], whole[..]);
    }

    /// The box of the surface over the pieces of the division of the span [s0, s1] of [`winding`] that `[lo, hi]`
    /// meets, computed piece by piece: the general case of the box of a cut part, the box of the whole span where it
    /// meets every piece; where the pieces met reach more than [`CUT_BOX_REACH`] times as far, the box of the whole
    /// span cut by that of the cut piece.
    fn pieces_met(c: &SurfaceCurve, (s0, s1): (f64, f64), lo: f64, hi: f64) -> Box3 {
        let bound = |j: usize| part_bound(s0, s1, CUT_BOX_PIECES, j);
        let met: Vec<usize> = (0..CUT_BOX_PIECES)
            .filter(|&j| bound(j + 1) > lo && bound(j) < hi)
            .collect();
        let (first, last) = (met[0], met[met.len() - 1]);
        if bound(last + 1) - bound(first) > CUT_BOX_REACH * (hi - lo) {
            return c.part_box(s0, s1).common(&c.part_box(lo, hi));
        }
        if met.len() == CUT_BOX_PIECES {
            return c.part_box(s0, s1);
        }
        met.iter()
            .map(|&j| c.part_box(bound(j), bound(j + 1)))
            .fold(Box3::empty(), |b, x| b.union(&x))
    }

    #[test]
    fn the_kept_boxes_of_the_spans_are_those_of_each_span_or_of_the_pieces_of_the_cut_span_at_the_ends() {
        // The boxes kept per span against the box of the surface over each span by itself, the general case: the same
        // inside the range; at its ends the union of the boxes of the pieces of the whole span that the cut span meets,
        // which holds the curve over it and is no larger than the box of the whole span. The spans are those of
        // `spans`; asked again, from a clone and from another range, the same.
        let c = winding();
        for (t0, t1) in ranges() {
            let (spans, kept) = c.span_boxes(t0, t1);
            assert_eq!(spans, c.spans(t0, t1));
            assert_eq!(kept.len() + 1, spans.len());
            let last = kept.len() - 1;
            for (i, (w, b)) in spans.windows(2).zip(&kept).enumerate() {
                let own = c.part_box(w[0], w[1]);
                let whole = c.span_at(w[0] + (w[1] - w[0]) / 2.0);
                if i == 0 || i == last {
                    assert_eq!(*b, pieces_met(&c, whole, w[0], w[1]), "{w:?} over [{t0}, {t1}]");
                    assert_eq!(b.union(&c.part_box(whole.0, whole.1)), c.part_box(whole.0, whole.1));
                } else {
                    assert_eq!(*b, own, "{w:?} over [{t0}, {t1}]");
                }
                for k in 0..=8 {
                    let t = w[0] + (w[1] - w[0]) * f64::from(k) / 8.0;
                    assert!(b.expanded(1e-12).contains(c.eval(t)), "{t} beyond the box of {w:?}");
                }
            }
            assert_eq!(c.span_boxes(t0, t1), (spans.clone(), kept.clone()));
            assert_eq!(c.clone().span_boxes(t0, t1), (spans, kept));
        }
    }

    #[test]
    fn the_box_of_a_curve_on_the_inner_offset_of_a_bend_is_not_that_of_the_way_to_its_base() {
        // A wall over a circle of radius 2, offset inwards by 1.9: its curve is a circle of radius 0.1. Over a quarter
        // the base goes 2 one way and the offset up to 1.9 back, which added up are a box of about 4 by 4.
        let ground = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
        let wall = Surface::Extrusion(Arc::new(crate::ExtrusionSurface::new(
            Curve::Circle(crate::Circle::new(ground, 2.0)),
            Vec3::Z,
        )));
        let quarter = Box2::new(Vec2::ZERO, Vec2::new(FRAC_PI_2, 0.0));
        for (distance, radius) in [(-1.9, 0.1), (-1.0, 1.0), (1.0, 3.0)] {
            let offset = Surface::Offset(Arc::new(
                crate::OffsetSurface::on(wall.clone(), distance).expect("the wall carries the offset"),
            ));
            let over_region = offset.bounding_box(quarter);
            let c = SurfaceCurve::new(offset, PCurve::Line2(Line2::new(Vec2::ZERO, Vec2::X)));
            for (t0, t1) in [(0.0, FRAC_PI_2), (0.0, PI), (0.3, 5.0), (0.0, TAU)] {
                let samples = (0..=360).map(|i| c.eval(t0 + (t1 - t0) * f64::from(i) / 360.0));
                let hull = Box3::from_points(samples);
                let found = c.bounding_box(t0, t1);
                assert!(
                    found.expanded(1e-12).contains_box(&hull),
                    "{distance} over [{t0}, {t1}]"
                );
                let share = found.diagonal() / hull.diagonal();
                assert!(
                    share < LOOSE_PART_BOX,
                    "{distance} over [{t0}, {t1}]: {share} times {radius}"
                );
            }
            if radius < 1.0 {
                assert!(
                    over_region.diagonal() > 10.0 * LOOSE_PART_BOX * radius,
                    "the case is a loose one"
                );
            }
        }
    }

    #[test]
    fn the_box_of_a_range_is_the_union_of_the_boxes_of_its_spans() {
        // The general case, the union of the kept boxes inside and the boxes of the whole spans cut by those of the cut
        // ones at the ends, against the special cases of a range without width and of a range without end, which take
        // the box of the surface over the box of the curve in the parameter plane. Over a range of whole parts the
        // union is no larger than that box over the range, which it replaces.
        let c = winding();
        for (t0, t1) in ranges() {
            let (spans, kept) = c.span_boxes(t0, t1);
            let last = kept.len() - 1;
            let union = spans
                .windows(2)
                .zip(&kept)
                .enumerate()
                .fold(Box3::empty(), |b, (i, (w, x))| {
                    let (s0, s1) = c.span_at(w[0] + (w[1] - w[0]) / 2.0);
                    let end = c.part_box(s0, s1).common(&c.part_box(w[0], w[1]));
                    b.union(if i == 0 || i == last { &end } else { x })
                });
            assert_eq!(c.bounding_box(t0, t1), union, "[{t0}, {t1}]");
            check_curve_bounds(&c, t0, t1);
        }
        for (t0, t1) in [(0.0, 3.0), (1.0, 2.0)] {
            let over_region = c.part_box(t0, t1);
            assert_eq!(over_region.union(&c.bounding_box(t0, t1)), over_region, "[{t0}, {t1}]");
        }
        assert_eq!(c.bounding_box(1.5, 1.5), c.part_box(1.5, 1.5));
        // Kept per range: the first ask computes it, further asks and a fresh curve give the same.
        for (t0, t1) in ranges() {
            let fresh = SurfaceCurve::new(c.surface().clone(), c.pcurve().clone());
            let computed = fresh.box_over(t0, t1);
            assert_eq!(
                (fresh.bounding_box(t0, t1), fresh.bounding_box(t0, t1)),
                (computed, computed)
            );
            assert_eq!(c.bounding_box(t0, t1), computed, "[{t0}, {t1}]");
        }
        let h = helix();
        assert_eq!(h.bounding_box(0.0, f64::INFINITY), h.part_box(0.0, f64::INFINITY));
    }

    #[test]
    fn a_closed_curve_is_defined_everywhere_where_its_surface_holds_a_period_of_it() {
        // An oblique plane section of a cylinder, once around: its curve in the parameter plane runs on without an end,
        // and the whole curve is asked of the cylinder over one period of it. The cylinder ends nowhere, so the curve
        // is defined everywhere, as over any finite request.
        let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
        let cylinder = Surface::Cylinder(Cylinder::new(frame, 2.0));
        let wave = PCurve::Sinusoid2(crate::Sinusoid2::new(Vec2::new(0.3, 1.0), 1.0, 0.5, -0.2));
        let closed = SurfaceCurve::new(cylinder, wave);
        assert_eq!(closed.period(), Some(TAU));
        let whole = closed.domain(f64::NEG_INFINITY, f64::INFINITY);
        let range = whole.range.expect("the whole curve");
        assert_eq!((range.lo(), range.hi()), (f64::NEG_INFINITY, f64::INFINITY));
        assert_eq!((whole.start, whole.end), (None, None));
        let part = closed.domain(-1.0, 9.0);
        let range = part.range.expect("the part asked for");
        assert_eq!((range.lo(), range.hi()), (-1.0, 9.0));
        assert_eq!((part.start, part.end), (None, None));
    }

    #[test]
    fn an_unbounded_request_shows_the_whole_curve_as_a_wide_finite_one_does() {
        // A ruling of a cone of the half angle 45° ends at its apex, a line across a cylinder nowhere, a NURBS whose
        // knots lie far from the middle of the model ends at the apex as well; each against the general case, a finite
        // request that holds the whole of it.
        let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
        let cone = Surface::Cone(crate::Cone::new(frame, 2.0, std::f64::consts::FRAC_PI_4));
        let cylinder = Surface::Cylinder(Cylinder::new(frame, 2.0));
        let ruling = |from: f64| PCurve::Line2(Line2::new(Vec2::new(0.4, from), Vec2::new(0.0, 1.0)));
        let curves = [
            SurfaceCurve::new(cone.clone(), ruling(0.0)),
            SurfaceCurve::new(cone, ruling(-700.0)),
            SurfaceCurve::new(cylinder, PCurve::Line2(Line2::new(Vec2::ZERO, Vec2::new(0.6, 0.8)))),
        ];
        for curve in curves {
            let whole = curve.domain(f64::NEG_INFINITY, f64::INFINITY);
            let wide = curve.domain(-1e4, 1e4);
            let (range, held) = (whole.range.expect("defined"), wide.range.expect("defined"));
            assert_eq!((whole.start, whole.end), (wide.start, wide.end));
            for (open, end, limit) in [(range.lo(), held.lo(), whole.start), (range.hi(), held.hi(), whole.end)] {
                match limit {
                    Some(_) => assert!(same_parameter(open, end), "{open} against {end}"),
                    None => assert!(!open.is_finite(), "{open}"),
                }
            }
        }
    }

    #[test]
    fn a_curve_wound_by_whole_periods_of_its_surface_is_closed_on_it() {
        // An oblique plane section of a cylinder, u = rate·t: once around (rate 1) and twice (rate 2) it closes on the
        // cylinder after 2π; half around (rate 0.5) it winds by π, no period of the cylinder, and does not close.
        let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
        let cylinder = Surface::Cylinder(Cylinder::new(frame, 2.0));
        let on = |surface: &Surface, rate: f64| {
            let wave = PCurve::Sinusoid2(crate::Sinusoid2::new(Vec2::new(0.3, 1.0), rate, 0.5, -0.2));
            SurfaceCurve::new(surface.clone(), wave)
        };
        for rate in [1.0, 2.0, -1.0] {
            let c = on(&cylinder, rate);
            assert_eq!(c.period(), Some(TAU), "wound {rate} times");
            assert_eq!(c.repeat(), Some(TAU));
            for t in [0.0, 1.3, 4.0] {
                assert!(c.eval(t + TAU).dist(c.eval(t)) < 1e-12, "closed at {t}");
            }
        }
        let half = on(&cylinder, 0.5);
        assert_eq!(half.period(), None);
        assert_eq!(half.repeat(), Some(TAU));
        let plane = Surface::Plane(Plane::new(frame));
        assert_eq!(
            on(&plane, 1.0).period(),
            None,
            "a plane has no period to close a winding"
        );
        let ring = SurfaceCurve::new(
            cylinder.clone(),
            PCurve::Circle2(Circle2::new(Frame2::new(Vec2::new(1.0, 1.0), Vec2::X, Vec2::Y), 0.5)),
        );
        assert_eq!(ring.period(), Some(TAU), "closed in the parameter plane");
        assert_eq!(helix().period(), None, "a line does not repeat");
    }

    #[test]
    fn a_circle_on_a_sphere_has_its_derivatives_by_the_chain_rule() {
        let frame = Frame::new(Vec3::ZERO, Vec3::Y, Vec3::Z).expect("not parallel");
        let around = Frame2::new(Vec2::new(0.4, 0.2), Vec2::new(1.0, 0.0), Vec2::new(0.0, 1.0));
        let c = SurfaceCurve::new(
            Surface::Sphere(Sphere::new(frame, 3.0)),
            PCurve::Circle2(Circle2::new(around, 0.5)),
        );
        for t in [0.1, 2.0, 4.5] {
            check_curve_derivatives(&c, t);
        }
        assert_eq!(c.period(), Some(TAU));
        check_curve_bounds(&c, 0.0, TAU);
    }

    #[test]
    fn the_spans_of_the_curve_are_divided_by_those_of_the_surface() {
        // The line of a helix is one span; over a whole turn it meets the four spans of the cylinder in u.
        let h = helix();
        let turn = TAU / 0.6;
        let spans = h.spans(0.0, turn);
        assert_eq!(spans.len(), 1 + 4, "{spans:?}");
        assert_eq!((spans[0], spans[4]), (0.0, turn));
        let (s0, s1) = h.span_at(1.0);
        assert_eq!(
            (s0, s1),
            (f64::NEG_INFINITY, f64::INFINITY),
            "a span without bounds is not divided"
        );
    }

    #[test]
    fn on_a_plane_the_spans_are_those_of_the_curve_in_the_parameter_plane() {
        // A plane has one span over every region: the shortcut gives the spans the division by the surface gives.
        let plane = Plane::new(Frame::new(Vec3::new(1.0, 0.0, 2.0), Vec3::Y, Vec3::Z).expect("not parallel"));
        let around = Frame2::new(Vec2::new(30.0, -4.0), Vec2::new(1.0, 0.0), Vec2::new(0.0, 1.0));
        let pcurve = PCurve::Circle2(Circle2::new(around, 50.0));
        let c = SurfaceCurve::new(Surface::Plane(plane), pcurve.clone());
        for (t0, t1) in [(0.0, TAU), (-1.0, 2.5)] {
            assert_eq!(c.spans(t0, t1), pcurve.spans(t0, t1));
            let (us, vs) = plane.spans(pcurve.bounding_box(t0, t1));
            assert_eq!((us.len(), vs.len()), (2, 2));
        }
        assert_eq!(c.span_at(1.0), pcurve.span_at(1.0));
    }

    #[test]
    fn the_derivative_bound_is_the_chain_rule_over_the_bounds_of_surface_and_curve() {
        // On the cylinder of radius 2, u′ = 0.6 and v′ = 0.8: the bound 2 · 0.6 + 1 · 0.8 against the speed
        // √(1.2² + 0.8²). S_u and S_v are perpendicular there, so the sum of their terms is at most √2 times the speed.
        let h = helix();
        let bound = check_curve_derivative_bound(&h, -1.0, 4.0, std::f64::consts::SQRT_2);
        assert!((bound - 2.0).abs() < 1e-15, "{bound}");
    }

    #[test]
    fn one_chain_rule_bounds_the_speed_and_the_spread_of_the_derivative() {
        let curve = helix();
        let (speed, local) = curve
            .mean_value_derivative_box(-1.0, 4.0)
            .expect("a bounded acceleration");
        let direct = curve.derivative_bound(-1.0, 4.0).expect("a bounded speed");
        assert!((direct - speed).abs() < 1e-12);
        let clipped = curve.derivative_box(-1.0, 4.0);
        assert!(local.min.x < clipped.min.x && local.max.x > clipped.max.x);
        assert_eq!(clipped, derivative_box_from(NormalCone::all(), Some(speed)));
    }

    #[test]
    fn the_derivative_box_by_the_mean_value_theorem_holds_the_derivatives_and_shrinks_with_the_range() {
        // On the helix of speed √(1.2² + 0.8²) the derivative turns about the axis: over a short range its box lies
        // about the derivative at the middle, away from the origin, and so does the tangent cone; over a long one the
        // box of the speed alone, which holds the origin, bounds it, and the cone says nothing.
        let h = helix();
        for (t0, t1) in [(-1.0, 4.0), (0.2, 0.9), (2.0, 2.1), (2.0, 2.0)] {
            check_curve_derivative_box(&h, t0, t1);
            let cone = h.tangent_cone(t0, t1);
            for t in [t0, (t0 + t1) / 2.0, t1] {
                let d = h.derivative(t).normalized().expect("regular");
                assert!(cone.contains(d), "the direction at {t} in the cone over [{t0}, {t1}]");
            }
        }
        assert!(h.derivative_box(-1.0, 4.0).contains(Vec3::ZERO));
        assert!(h.tangent_cone(-1.0, 4.0).half_angle() >= std::f64::consts::PI);
        for (t0, t1) in [(0.2, 0.9), (2.0, 2.1)] {
            assert!(!h.derivative_box(t0, t1).contains(Vec3::ZERO), "over [{t0}, {t1}]");
            assert!(h.tangent_cone(t0, t1).half_angle() < std::f64::consts::FRAC_PI_2);
        }
        let (long, short) = (h.derivative_box(2.0, 2.4), h.derivative_box(2.0, 2.1));
        assert!(short.diagonal() < long.diagonal(), "the box shrinks with the range");
        let w = winding();
        for (t0, t1) in ranges() {
            check_curve_derivative_box(&w, t0, t1);
        }
    }

    /// The offset by 0.1 of a bicubic surface over [0, 1]² with a knot at v = 0.5 and a bump: a surface whose second
    /// derivatives may jump across v = 0.5, where its base is C2.
    fn offset_of_a_bump() -> Surface {
        let ku =
            Arc::new(crate::KnotVector::new(3, vec![0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0], false).expect("knots"));
        let kv = Arc::new(
            crate::KnotVector::new(3, vec![0.0, 0.0, 0.0, 0.0, 0.5, 1.0, 1.0, 1.0, 1.0], false).expect("knots"),
        );
        let points = (0..4)
            .flat_map(|i| {
                (0..5).map(move |j| {
                    let height = [0.0, 0.3, -0.2, 0.4, 0.0][j] * if (1..=2).contains(&i) { 1.0 } else { 0.2 };
                    Vec3::new(f64::from(i) / 3.0, f64::from(j as u8) / 4.0, height)
                })
            })
            .collect();
        let patch = crate::NurbsSurface::new(ku, kv, points, Vec::new()).expect("a regular patch");
        let offset = crate::OffsetSurface::on(Surface::Nurbs(Arc::new(patch)), 0.1).expect("an offset");
        Surface::Offset(Arc::new(offset))
    }

    #[test]
    fn a_curve_across_a_knot_line_of_the_base_of_an_offset_keeps_the_bound_of_its_second_derivative() {
        // Along the knot line v = 0.5, crossing it by 10⁻⁶ to each side, as the curve of an edge on a knot line or on
        // the end of the knots does within the accuracy of its fit: the second derivatives of the offset may jump there,
        // so C‴ has no bound, but C″ is bounded on either side and C′ stays in its box by the mean value theorem.
        let surface = offset_of_a_bump();
        let across = SurfaceCurve::new(
            surface.clone(),
            PCurve::Line2(Line2::new(Vec2::new(0.2, 0.5 - 1e-6), Vec2::new(0.5, 2e-6))),
        );
        let bounds = across.derivative_bounds_to_fourth(0.0, 1.0).expect("bounds");
        assert!(bounds[1].is_finite() && !bounds[2].is_finite(), "{bounds:?}");
        check_curve_bounds_to_fourth(&across, 0.0, 1.0);
        // A Taylor remainder cannot span the knot. The speed still bounds separation
        // from a Line, including on the interval across the jump.
        let line = crate::Curve::Line(crate::Line::new(across.eval(0.0), Vec3::X));
        assert!(crate::approximation::taylor_segment(&across, 0.0, 1.0).is_none());
        let parts = line.separations(&across, Range::new(0.0, 1.0), 0.1, crate::FIT_MAX_SPANS);
        assert_eq!(
            parts.len(),
            1,
            "a speed bound alone leaves the knot for local refinement"
        );
        let bound = line
            .separations(&across, pm_numerics::Range::new(0.0, 1.0), 0.0, 1)
            .next()
            .expect("one interval")
            .upper
            .expect("bounded speed across the knot");
        assert!(bound.is_finite());
        for t in pm_numerics::part_bounds(0.0, 1.0, 64) {
            assert!(line.eval(t).dist(across.eval(t)) <= bound.value());
        }
        for (t0, t1) in [(0.0, 1.0), (0.4, 0.45)] {
            check_curve_derivative_box(&across, t0, t1);
        }
        assert!(!across.derivative_box(0.4, 0.45).contains(Vec3::ZERO));
        // The general case within one span: span by span is the bound over the region itself.
        let inside = Box2::new(Vec2::new(0.2, 0.3), Vec2::new(0.7, 0.4));
        let middle = inside.center();
        let (a, b) = half_widths(inside, middle);
        let third = surface.higher_derivative_bounds(inside).expect("bounds").third;
        let whole = second_derivative_bounds(&surface.derivatives(middle.x, middle.y, 2), third, a, b);
        let by_span = across
            .surface()
            .second_partial_bounds(inside, None)
            .expect("bounds")
            .map(UpperBound::value);
        assert_eq!(by_span, whole);
        // The bounds of the region handed over for a region of one span are those the surface gives for that span.
        let of_region = surface.higher_derivative_bounds(inside).expect("bounds");
        let handed = across
            .surface()
            .second_partial_bounds(inside, Some(&of_region))
            .expect("bounds")
            .map(UpperBound::value);
        assert_eq!(handed, by_span);
    }

    #[test]
    fn a_line_along_u_needs_no_bound_of_the_surface_across_it() {
        // On this bilinear patch the line has constant v. Its speed depends only on S_u = (2, 0, 1).
        // Even on the unbounded continuation where the transverse bound is infinite, the speed stays bounded.
        let k = std::sync::Arc::new(crate::KnotVector::new(1, vec![0.0, 0.0, 1.0, 1.0], false).expect("valid knots"));
        let points = vec![
            Vec3::new(0.0, 0.0, 0.0),
            Vec3::new(0.0, 1.0, 0.0),
            Vec3::new(2.0, 0.0, 1.0),
            Vec3::new(2.0, 1.0, 1.0),
        ];
        let patch = crate::NurbsSurface::new(k.clone(), k, points, Vec::new()).expect("a regular patch");
        let line = PCurve::Line2(Line2::new(Vec2::new(0.0, 0.5), Vec2::new(1.0, 0.0)));
        let surface = Surface::Nurbs(Arc::new(patch));
        assert_eq!(
            surface.derivative_bounds(line.bounding_box(0.2, 0.8)).map(|b| b.y),
            Some(1.0)
        );
        assert_eq!(
            surface
                .derivative_bounds(line.bounding_box(0.2, f64::INFINITY))
                .map(|b| b.y),
            Some(f64::INFINITY)
        );
        let on = SurfaceCurve::new(surface, line);
        let ray = on.derivative_bound(0.2, f64::INFINITY).expect("a bound along the ray");
        assert!(ray.is_finite() && ray >= pm_numerics::sqrt(5.0));
        let bound = check_curve_derivative_bound(&on, 0.2, 0.8, 1.0 + 1e-12);
        assert!((bound - pm_numerics::sqrt(5.0)).abs() < 1e-14, "{bound}");
    }

    /// A line down a cone of radius 1 and half angle 30° from v = 3, v = 3 − t: the cone ends at its apex at v = −2,
    /// the line in the parameter plane, defined everywhere, at t = 5.
    fn down_a_cone(direction: f64) -> SurfaceCurve {
        let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
        let cone = Surface::Cone(crate::Cone::new(frame, 1.0, std::f64::consts::FRAC_PI_6));
        SurfaceCurve::new(
            cone,
            PCurve::Line2(Line2::new(Vec2::new(0.5, 3.0), Vec2::new(0.0, -direction))),
        )
    }

    #[test]
    fn a_parameter_line_of_a_periodic_direction_closes_on_its_surface() {
        // Along u at the speed 2 on a cylinder of radius 2 the line is the circle at v = 1, around once over π; along
        // the axis, and oblique (a helix), it does not close.
        let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
        let cylinder = Surface::Cylinder(Cylinder::new(frame, 2.0));
        let on = |direction: Vec2| {
            SurfaceCurve::new(
                cylinder.clone(),
                PCurve::Line2(Line2::new(Vec2::new(0.3, 1.0), direction)),
            )
        };
        let around = on(Vec2::new(2.0, 0.0));
        assert_eq!(around.period(), Some(PI));
        assert_eq!(around.repeat(), Some(PI));
        for t in [-1.0, 0.0, 1.3, 4.0] {
            assert!(around.eval(t + PI).dist(around.eval(t)) < 1e-12, "closed at {t}");
            let p = around.eval(t);
            assert!(
                (p.z - 1.0).abs() < 1e-12 && (Vec2::new(p.x, p.y).length() - 2.0).abs() < 1e-12,
                "on the circle at {t}"
            );
        }
        let range = around.domain(f64::NEG_INFINITY, f64::INFINITY);
        assert_eq!(range.range, Some(Range::new(f64::NEG_INFINITY, f64::INFINITY)));
        assert_eq!(on(Vec2::new(0.0, 1.0)).period(), None, "along the axis");
        assert_eq!(on(Vec2::new(0.0, 1.0)).repeat(), None, "along the axis");
        assert_eq!(on(Vec2::new(2.0, 1e-300)).period(), None, "oblique, if by little");
        assert_eq!(helix().period(), None, "a helix");
        // On a torus, closed in both directions, the line along v closes after the period of v over its speed.
        let torus = Surface::Torus(Torus::new(frame, 5.0, 1.0));
        let meridian = SurfaceCurve::new(
            torus,
            PCurve::Line2(Line2::new(Vec2::new(0.3, 1.0), Vec2::new(0.0, -0.5))),
        );
        assert_eq!(meridian.period(), Some(2.0 * TAU));
        assert!(meridian.eval(0.7 + 2.0 * TAU).dist(meridian.eval(0.7)) < 1e-12);
    }

    #[test]
    fn a_closing_curve_answers_with_its_period_where_the_curve_in_the_parameter_plane_has_none() {
        let line = PCurve::Line2(Line2::new(Vec2::new(0.0, 0.0), Vec2::new(0.0, 1.0)));
        let surface = down_a_cone(1.0).surface().clone();
        let open = SurfaceCurve::new(surface.clone(), line.clone());
        assert_eq!(open.period(), None);
        assert_eq!(open.repeat(), None);
        let closing = SurfaceCurve::closing(surface, line, 2.5);
        assert_eq!(closing.period(), Some(2.5));
        assert_eq!(closing.repeat(), Some(2.5));
        assert_eq!(closing.eval(0.25), open.eval(0.25));
    }

    #[test]
    #[should_panic(expected = "a period is positive")]
    fn a_closing_curve_needs_a_positive_period() {
        let line = PCurve::Line2(Line2::new(Vec2::new(0.0, 0.0), Vec2::new(0.0, 1.0)));
        SurfaceCurve::closing(down_a_cone(1.0).surface().clone(), line, 0.0);
    }

    #[test]
    fn a_curve_on_a_surface_ends_where_its_surface_ends() {
        let down = down_a_cone(1.0);
        let d = down.domain(0.0, 10.0);
        let (t0, t1) = d.range.expect("the curve starts in the request").ends();
        assert_eq!((t0, d.start), (0.0, None));
        assert!(same_parameter(t1, 5.0), "the apex at t = 5, got {t1}");
        assert!(t1 <= 5.0, "the end lies where the surface is, got {t1}");
        assert_eq!(d.end, Some(crate::DomainLimit::Pole));
        // The other way round, the start ends at the apex.
        let up = down_a_cone(-1.0);
        let d = up.domain(-10.0, 0.0);
        let (t0, t1) = d.range.expect("the curve ends in the request").ends();
        assert!(same_parameter(t0, -5.0) && t0 >= -5.0, "{t0}");
        assert_eq!((d.start, t1, d.end), (Some(crate::DomainLimit::Pole), 0.0, None));
        // Wholly beyond the apex: nothing of the request, with the limit of the surface at both ends.
        let d = down.domain(6.0, 10.0);
        assert_eq!(d.range, None);
        assert_eq!(
            (d.start, d.end),
            (Some(crate::DomainLimit::Pole), Some(crate::DomainLimit::Pole))
        );
    }

    #[test]
    fn a_curve_on_a_surface_without_an_end_has_the_domain_of_its_curve_in_the_parameter_plane() {
        // The special case of the general one: within the cone's domain and on a cylinder, which never ends.
        let down = down_a_cone(1.0);
        assert_eq!(down.domain(0.0, 4.0), down.pcurve().domain(0.0, 4.0));
        let h = helix();
        assert_eq!(h.domain(-50.0, 70.0), h.pcurve().domain(-50.0, 70.0));
    }

    /// A cubic on a plane that brakes hard at both ends and folds beyond them, over the knots [0, 1].
    fn folding_at_both_ends() -> SurfaceCurve {
        let knots = KnotVector::new(3, vec![0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0], false).expect("one span");
        let points = vec![
            Vec2::new(0.0, 0.0),
            Vec2::new(0.1, 0.0),
            Vec2::new(2.0, 0.0),
            Vec2::new(2.1, 0.0),
        ];
        let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
        SurfaceCurve::new(
            Surface::Plane(Plane::new(frame)),
            PCurve::Nurbs2(Arc::new(
                NurbsCurve2::new(Arc::new(knots), points, Vec::new()).expect("regular in its range"),
            )),
        )
    }

    #[test]
    fn the_domain_over_the_whole_parameter_line_is_kept_and_is_the_computed_one() {
        // A curve to a pole, one that never ends, one that folds beyond its data and one on a blend.
        let curves = [
            down_a_cone(1.0),
            helix(),
            folding_at_both_ends(),
            curve_along_the_end_of_the_round(),
        ];
        for curve in curves {
            assert!(curve.unbounded.get().is_none(), "nothing is kept before it is asked");
            let computed = curve.domain_over(f64::NEG_INFINITY, f64::INFINITY);
            for _ in 0..2 {
                assert_eq!(curve.domain(f64::NEG_INFINITY, f64::INFINITY), computed);
            }
            assert_eq!(curve.unbounded.get(), Some(&computed));
        }
    }

    #[test]
    fn a_request_beyond_the_curve_in_the_parameter_plane_holds_nothing() {
        let curve = folding_at_both_ends();
        let d = curve.domain(5.0, 6.0);
        assert_eq!(d, curve.pcurve().domain(5.0, 6.0));
        assert_eq!((d.range, d.end), (None, Some(crate::DomainLimit::Folds)));
    }

    #[test]
    fn the_held_range_of_each_type_of_curve_is_where_it_is_evaluated() {
        // The closed forms in space and in the parameter plane are evaluated everywhere.
        let unbounded = Range::new(f64::NEG_INFINITY, f64::INFINITY);
        let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
        let in_space = [
            Curve::Line(crate::Line::new(Vec3::ZERO, Vec3::X)),
            Curve::Circle(crate::Circle::new(frame, 2.0)),
            Curve::Ellipse(crate::Ellipse::new(frame, 3.0, 2.0)),
            Curve::Surface(Arc::new(helix())),
        ];
        for c in &in_space {
            assert_eq!(c.held_range(), Some(unbounded), "{c}");
            assert!(c.evaluated_at(-1e9) && c.evaluated_at(1e9), "{c}");
        }
        let in_plane = [
            PCurve::Line2(Line2::new(Vec2::ZERO, Vec2::X)),
            PCurve::Circle2(Circle2::new(Frame2::new(Vec2::ZERO, Vec2::X, Vec2::Y), 1.0)),
            PCurve::Ellipse2(crate::Ellipse2::new(
                Frame2::new(Vec2::ZERO, Vec2::X, Vec2::Y),
                2.0,
                1.0,
            )),
        ];
        for c in &in_plane {
            assert_eq!(c.held_range(), unbounded, "{c:?}");
        }
        // A curve on a surface is held where its curve in the parameter plane is: the data of a line along u over
        // [0, 5], bounded at both ends.
        let points: [Vec2; 6] = std::array::from_fn(|k| Vec2::new(k as f64, 0.5));
        let data = NurbsCurve2::from_c2_quintics(&[0.0, 5.0], &[points], None)
            .expect("regular")
            .bounded([crate::DomainLimit::EndOfData; 2]);
        let on = SurfaceCurve::new(Surface::Plane(Plane::new(frame)), PCurve::Nurbs2(Arc::new(data)));
        assert_eq!(
            Curve::Surface(Arc::new(on.clone())).held_range(),
            Some(Range::new(0.0, 5.0))
        );
        // Within it every point evaluates, its ends included; the data in space answer at a point as their range does.
        let _ = (on.eval(0.0), on.eval(5.0));
        let in_space = Curve::Nurbs(Arc::new(
            crate::NurbsCurve::from_c2_quintics(
                &[0.0, 5.0],
                &[std::array::from_fn(|k| Vec3::new(k as f64, 0.5, 0.0))],
                None,
            )
            .expect("regular")
            .bounded([crate::DomainLimit::EndOfData; 2]),
        ));
        assert!(in_space.evaluated_at(0.0) && in_space.evaluated_at(5.0));
        assert!(!in_space.evaluated_at(5.0 + BEYOND_THE_DATA) && !in_space.evaluated_at(-BEYOND_THE_DATA));
    }
    /// The round of radius 2 of the edge along x at the top of the front y = 0 and the top z = 10 of a box, with data
    /// over u = x in [0, 10] alone, where they end: beyond them it is not evaluated.
    fn round_with_data_over_ten() -> Surface {
        Surface::Blend(Arc::new(crate::test_support::blend_fixtures::box_round()))
    }

    #[test]
    fn bounds_use_only_the_domain_even_when_the_control_hull_crosses_its_end() {
        let surface = round_with_data_over_ten();
        for (u, s) in [(0.0, 1.0), (10.0, -1.0)] {
            // u + s(t − 1/2)² has a control point beyond the end at u.
            let pcurve = PCurve::Nurbs2(Arc::new(
                NurbsCurve2::bezier(vec![
                    Vec2::new(u + s * 0.25, -0.5),
                    Vec2::new(u - s * 0.25, 0.0),
                    Vec2::new(u + s * 0.25, 0.5),
                ])
                .expect("v is strictly increasing"),
            ));
            let hull = pcurve.reached_box(0.0, 1.0);
            let clipped = surface.domain(hull).range;
            assert_ne!(hull, clipped);
            let on = SurfaceCurve::new(surface.clone(), pcurve);
            assert_eq!(on.bounds_region(0.0, 1.0), Ok(clipped));
            for (a, b) in [(0.0, 1.0), (0.0, 0.5), (0.5, 1.0)] {
                check_curve_bounds_to_fourth(&on, a, b);
                check_curve_derivative_box(&on, a, b);
            }
        }
    }

    /// The line of constant v in the middle of the round of [`round_with_data_over_ten`], as the round gives it.
    fn line_along_the_round() -> Curve {
        round_with_data_over_ten()
            .parameter_line(crate::ParameterAxis::U, 0.0)
            .expect("a line along u")
    }

    /// How many places of [`line_along_the_round`] within its held range the test evaluates, its ends included.
    const PLACES_ALONG_THE_ROUND: usize = 16;

    /// How far beyond the held range of [`line_along_the_round`] it is evaluated: far beyond the parameter resolution.
    const BEYOND_THE_DATA: f64 = 1e-6;

    #[test]
    fn a_carrier_has_the_domain_of_the_curve_it_traces_on_the_surface() {
        let line = PCurve::Line2(Line2::new(Vec2::ZERO, Vec2::X));
        let surface = round_with_data_over_ten();
        let curve = SurfaceCurve::new(surface.clone(), line.clone());
        let carrier = Carrier {
            surface: &surface,
            pcurve: line,
        };
        for (lo, hi) in [(1.0, 2.0), (f64::NEG_INFINITY, f64::INFINITY), (-2.0, -1.0)] {
            assert_eq!(carrier.domain(lo, hi), curve.domain(lo, hi));
        }
        let held = carrier.domain(f64::NEG_INFINITY, f64::INFINITY);
        assert!(same_parameter(held.range.unwrap().lo(), 0.0));
        assert!(same_parameter(held.range.unwrap().hi(), 10.0));
        assert!(carrier.domain(-2.0, -1.0).range.is_none());
    }

    #[test]
    fn a_line_of_a_surface_is_held_where_the_surface_is() {
        // A line in the parameter plane is evaluated everywhere, the round only over its data: the line along u on it
        // is held at the ends of the data, and every place within evaluates. An extrusion of it holds there as well.
        let Surface::Blend(round) = round_with_data_over_ten() else {
            unreachable!("a blend surface")
        };
        let (lo, hi) = round.data_range();
        let line = line_along_the_round();
        let held = line.held_range().expect("held on the round");
        assert!(
            same_parameter(held.lo(), lo) && same_parameter(held.hi(), hi),
            "{held:?} against {:?}",
            (lo, hi)
        );
        for k in 0..=PLACES_ALONG_THE_ROUND {
            let _ = line.derivatives(part_bound(held.lo(), held.hi(), PLACES_ALONG_THE_ROUND, k), 2);
        }
        let extrusion = Surface::Extrusion(Arc::new(crate::ExtrusionSurface::new(line, Vec3::Y)));
        let box_held = extrusion.held_at_ends(Box2::unbounded());
        assert!(
            same_parameter(box_held.min.x, lo) && same_parameter(box_held.max.x, hi),
            "{box_held:?}"
        );
    }

    /// A curve on the round of [`round_with_data_over_ten`] up to the end of its data at u = 10, in the parameter plane
    /// one quintic piece over t in [0, 10] whose u reaches 10 at its second control point and stays there: it runs
    /// along the end of the data, so the boxes of its pieces reach that end long before the curve does.
    fn curve_along_the_end_of_the_round() -> SurfaceCurve {
        const U: [f64; 6] = [0.0, 10.0, 10.0, 10.0, 10.0, 10.0];
        let points: [Vec2; 6] = std::array::from_fn(|k| Vec2::new(U[k], 0.3 + 0.1 * k as f64));
        let data = NurbsCurve2::from_c2_quintics(&[0.0, 10.0], &[points], None)
            .expect("regular")
            .bounded([crate::DomainLimit::EndOfData; 2]);
        SurfaceCurve::new(round_with_data_over_ten(), PCurve::Nurbs2(Arc::new(data)))
    }

    #[test]
    fn a_curve_on_a_surface_is_evaluated_up_to_an_end_its_held_range_stops_short_of() {
        // The general case against its special one: the held range, proven over boxes, stops short of the end t = 10
        // by more than the parameter resolution, but at the point the curve is evaluated there, and it evaluates.
        // Beyond the end of the data it is not.
        let on = curve_along_the_end_of_the_round();
        let held = on.held_range().expect("held on the round");
        assert_eq!(held.holds(10.0), Placement::Beyond, "{held:?}");
        assert!(on.evaluated_at(held.middle()));
        assert!(on.evaluated_at(10.0));
        let _ = on.eval(10.0);
        assert!(!on.evaluated_at(10.0 + BEYOND_THE_DATA));
        // A line of the surface: the held range is exact, and the point answers as it does.
        let line = line_along_the_round();
        let held = line.held_range().expect("held on the round");
        for t in [held.lo(), held.middle(), held.hi()] {
            assert!(line.evaluated_at(t), "at {t}");
        }
        assert!(!line.evaluated_at(held.hi() + BEYOND_THE_DATA));
    }

    #[test]
    fn a_surface_along_a_curve_is_evaluated_over_the_range_of_the_curve_it_is_made_of() {
        // The held range of the curve stops short of its end t = 10 at the end of the data of the round. A chain and a
        // loft that run along it up to there are evaluated up to there, and no farther.
        let on = curve_along_the_end_of_the_round();
        let short = on.held_range().expect("held on the round").hi();
        let curve = Curve::Surface(Arc::new(on));
        assert_eq!(curve.held_about(0.0, 5.0).hi(), short, "it reaches as far as is proven");
        assert_eq!(curve.held_about(0.0, 10.0), Range::new(0.0, 10.0));
        for reversed in [false, true] {
            let piece = crate::ChainPiece::new(curve.clone(), 0.0, 10.0, reversed);
            let chain = crate::CurveChain::new(vec![piece], false);
            let held = chain.held_range();
            for s in [chain.range().0, chain.range().1] {
                assert_eq!(held.holds(s), Placement::Within, "{held:?} at {s}");
            }
        }
        let line = Curve::Line(crate::Line::new(Vec3::new(0.0, 0.0, 9.0), Vec3::X));
        let sections = vec![
            LoftSection::new(
                curve,
                SectionMap::Affine {
                    t_start: 10.0,
                    t_end: 0.0,
                },
            ),
            LoftSection::new(
                line,
                SectionMap::Affine {
                    t_start: 0.0,
                    t_end: 9.0,
                },
            ),
        ];
        let loft = Surface::Loft(Arc::new(LoftSurface::new(sections, LoftBlend::new(&[0.0, 1.0]))));
        assert!(loft.evaluated_at(Vec2::new(0.0, 0.5)) && loft.evaluated_at(Vec2::new(1.0, 0.5)));
        assert!(!loft.evaluated_at(Vec2::new(-0.1, 0.5)));
    }

    /// The largest distance of the derivative box over a parameter with its rounding from the derivative there. The
    /// curves of the test bend by a few units per parameter, so over a few roundings the box grows by about that many.
    const BOX_AT_A_PARAMETER: f64 = 1e-12;

    #[test]
    fn the_box_of_the_derivatives_at_a_parameter_with_its_rounding_is_the_derivative_there() {
        // A range of one parameter, or of one widened by its rounding, has no region of the surface to bound C″ over,
        // yet C′ is one vector there: inside a span, at the knot t = 2 of a curve of two pieces, where the range lies
        // in both, and at the start of the data.
        let line = Line2::new(Vec2::new(1.0, 0.4), Vec2::new(0.6, 0.1));
        let points = |t: f64| std::array::from_fn(|k| line.eval(t + 2.0 * k as f64 / 5.0));
        let joined =
            NurbsCurve2::from_c2_quintics(&[0.0, 2.0, 4.0], &[points(0.0), points(2.0)], None).expect("regular");
        for curve in [
            helix(),
            curve_along_the_end_of_the_round(),
            SurfaceCurve::new(round_with_data_over_ten(), PCurve::Nurbs2(Arc::new(joined))),
        ] {
            for t in [0.5_f64, 2.0, 3.0] {
                let there = curve.derivative(t);
                assert_eq!(curve.derivative_box(t, t), Box3::from_point(there), "{curve} at {t}");
                for (t0, t1) in [(t.next_down(), t.next_up()), (t, t.next_up()), (t.next_down(), t)] {
                    let over = curve.derivative_box(t0, t1);
                    assert!(over.contains(there), "{curve} at {t}");
                    let far = over.corners().into_iter().map(|p| p.dist(there)).fold(0.0, f64::max);
                    assert!(far <= BOX_AT_A_PARAMETER, "{curve} at {t}: {far:e}");
                }
            }
        }
    }

    #[test]
    fn a_curve_on_a_surface_that_meets_its_held_part_only_between_the_places_it_is_asked_at_is_held_nowhere() {
        // On the round of [`round_with_data_over_ten`] a quintic in the parameter plane that starts, passes its middle
        // and ends at u = 12, beyond the data, and dips to u = 7.9 at t = 2 between them: no place to prove a range
        // from, so its held range is empty, the conservative answer, and no abort. At the point it answers exactly.
        // A line of the parameter plane beyond the data is held nowhere either.
        const U: [f64; 6] = [12.0, 2.0, 12.0, 12.0, 12.0, 12.0];
        let points: [Vec2; 6] = std::array::from_fn(|k| Vec2::new(U[k], 0.1 * k as f64));
        let data = NurbsCurve2::from_c2_quintics(&[0.0, 10.0], &[points], None)
            .expect("regular")
            .bounded([crate::DomainLimit::EndOfData; 2]);
        let dipping = SurfaceCurve::new(round_with_data_over_ten(), PCurve::Nurbs2(Arc::new(data)));
        assert_eq!(dipping.held_range(), None);
        assert!(dipping.evaluated_at(2.0));
        assert!(!dipping.evaluated_at(5.0));
        let beyond = SurfaceCurve::new(
            round_with_data_over_ten(),
            PCurve::Line2(Line2::new(Vec2::new(12.0, 0.0), Vec2::Y)),
        );
        assert_eq!(beyond.held_range(), None);
        // A surface on such a curve is held nowhere.
        let extrusion = Surface::Extrusion(Arc::new(crate::ExtrusionSurface::new(
            Curve::Surface(Arc::new(beyond)),
            Vec3::Z,
        )));
        assert!(extrusion.held_at_ends(Box2::unbounded()).is_empty());
    }

    #[test]
    fn the_domain_of_a_curve_on_a_blend_about_an_end_of_its_data_within_the_resolution_is_that_end() {
        // A request of twice the parameter resolution about the ends of the data of the curve in the parameter plane:
        // its part within the knots is a sliver, the rest lies beyond the bounded end. The box of that part is the end
        // of the curve (it had no piece, and the empty box grown by the resolution had a side NaN), and the domain of
        // the curve holds the end.
        let on = curve_along_the_end_of_the_round();
        for end in [0.0, 10.0] {
            let reach = pm_numerics::parameter_resolution_at(end);
            let b = on.pcurve.bounding_box(end - reach, end + reach);
            assert!(!b.is_empty() && b.contains(on.pcurve.eval(end)), "about {end}: {b:?}");
            let d = on.domain(end - reach, end + reach);
            let range = d.range.expect("the end is held");
            assert_eq!(range.holds(end), Placement::Within, "about {end}: {d:?}");
        }
    }

    #[test]
    #[should_panic(expected = "a blend surface is evaluated within its data")]
    fn a_line_of_a_surface_beyond_its_held_range_is_a_violated_precondition() {
        let line = line_along_the_round();
        let held = line.held_range().expect("held on the round");
        let _ = line.eval(held.hi() + BEYOND_THE_DATA);
    }
}
