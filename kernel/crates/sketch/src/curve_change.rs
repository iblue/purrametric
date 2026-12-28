//! How the curve of an entity changes with its points: what the equations of the points that follow a curve are led by,
//! those of the instances of a pattern along it and those of an offset.
//!
//! A place of the curve is followed at the same parameter, on an arc at the same share of its opening. By every point of
//! the entity the change of the place and that of the derivative by the parameter are a matrix each ([`PointChange`]).

use std::cmp::Ordering;

use pm_geometry::{Curve, CurveEval, Ellipse, InterpolationChange, KnotVector, NodeRule, PointChange};
use pm_numerics::{Mat3, Vec3, compare_exact, sin_cos};

use crate::curve::{PlacedCurve, spline_nodes};
use crate::entity::{ArcEntity, ConicEntity, EntityGeometry, HANDLE_REACH};
use crate::pattern::{Axis, Lead};
use crate::quantity::apex_weight;

/// How the curve of an entity changes with its points, in their order ([`EntityGeometry::points`]).
pub(crate) enum CurveChange {
    /// A line of this length, by the length along it.
    Line { length: f64 },
    /// An arc, by its angle from its start.
    Arc(Box<ArcChange>),
    /// A spline through points.
    Through(Box<InterpolationChange>),
    /// A spline by so many control points, linear in them.
    Controls { knots: KnotVector, count: usize },
    /// An ellipse, by the angle of its parametrization.
    Ellipse(Box<EllipseChange>),
    /// An arc of an ellipse, by the same angle.
    EllipticalArc(Box<EllipticalArcChange>),
    /// A conic, by the parameter of its rational quadratic.
    Conic(Box<ConicChange>),
    /// A curve of the model, which follows from no point.
    Fixed,
}

impl CurveChange {
    /// The changes of the curve `placed` of `geometry`; none for an entity without a curve that follows from its points
    /// alone, and for an arc whose points give no plane.
    ///
    /// # Cost
    /// O(1); for a spline through n points O(n) and an allocation of that size, for one by control points its knots.
    pub(crate) fn of(geometry: &EntityGeometry<Vec3>, placed: &PlacedCurve) -> Option<CurveChange> {
        match geometry {
            EntityGeometry::Line(line) => Some(CurveChange::Line {
                length: line.start.dist(line.end),
            }),
            EntityGeometry::Arc(arc) => Some(CurveChange::Arc(Box::new(ArcChange::of(arc, placed.t1)?))),
            EntityGeometry::InterpolatingSpline(spline) => {
                let rule = match spline.nodes {
                    None => NodeRule::Centripetal,
                    Some(_) => NodeRule::Along,
                };
                let nodes = spline_nodes(spline).ok()?;
                let ends = spline.derivatives();
                let change = InterpolationChange::new(&nodes, &spline.points, ends, rule, HANDLE_REACH);
                Some(CurveChange::Through(Box::new(change)))
            }
            EntityGeometry::ControlPointSpline(spline) => Some(CurveChange::Controls {
                knots: spline.knot_vector().ok()?,
                count: spline.points.len(),
            }),
            EntityGeometry::Ellipse(e) => {
                let change = EllipseChange::of(&placed.curve, [e.center, e.major, e.minor]);
                Some(CurveChange::Ellipse(Box::new(change)))
            }
            EntityGeometry::EllipticalArc(arc) => {
                let change = EllipticalArcChange {
                    ellipse: EllipseChange::of(&placed.curve, [arc.center, arc.major, arc.minor]),
                    ends: [placed.t0, placed.t1],
                };
                Some(CurveChange::EllipticalArc(Box::new(change)))
            }
            EntityGeometry::Conic(conic) => Some(CurveChange::Conic(Box::new(ConicChange::of(conic)))),
            EntityGeometry::FixedCurve(_) => Some(CurveChange::Fixed),
            EntityGeometry::Point(_)
            | EntityGeometry::Circle(_)
            | EntityGeometry::Text(_)
            | EntityGeometry::FixedPlane(_) => None,
        }
    }

    /// How many points the curve follows from.
    pub(crate) fn count(&self) -> usize {
        match self {
            CurveChange::Line { .. } => 2,
            CurveChange::Arc(_) => ARC_POINTS,
            CurveChange::Through(change) => change.count(),
            CurveChange::Controls { count, .. } => *count,
            CurveChange::Ellipse(_) => ELLIPSE_POINTS,
            CurveChange::EllipticalArc(_) => ELLIPTICAL_ARC_POINTS,
            CurveChange::Conic(_) => CONIC_POINTS,
            CurveChange::Fixed => 0,
        }
    }

    /// The parameters that divide the range from `lo` to `hi` of `placed` into spans over which the curve is smooth and
    /// which the places of a quadrature do not miss a turn of ([`CurveEval::speed_spans`]).
    pub(crate) fn spans(&self, placed: &PlacedCurve, lo: f64, hi: f64) -> Vec<f64> {
        match self {
            CurveChange::Line { .. }
            | CurveChange::Arc(_)
            | CurveChange::Ellipse(_)
            | CurveChange::EllipticalArc(_)
            | CurveChange::Fixed => vec![lo, hi],
            CurveChange::Through(_) | CurveChange::Controls { .. } | CurveChange::Conic(_) => match &placed.curve {
                Curve::Nurbs(curve) => curve.speed_spans(lo, hi),
                _ => unreachable!("the curve of a spline and of a conic is a NURBS"),
            },
        }
    }

    /// The changes of the curve at its parameter `t` with each of its points.
    ///
    /// # Preconditions
    /// `t` lies in the range of the curve, also for a closed one.
    pub(crate) fn at(&self, t: f64) -> Vec<PointChange> {
        let alike = |place: f64, rate: f64| PointChange {
            place: Mat3::IDENTITY * place,
            rate: Mat3::IDENTITY * rate,
        };
        match self {
            CurveChange::Line { length } => {
                let share = t / length;
                vec![alike(1.0 - share, -1.0 / length), alike(share, 1.0 / length)]
            }
            CurveChange::Arc(arc) => arc.at(t).to_vec(),
            CurveChange::Through(change) => change.at(t),
            CurveChange::Controls { knots, count } => {
                let basis = knots.basis(t, 1);
                let mut changes = vec![alike(0.0, 0.0); *count];
                for r in 0..=knots.degree() {
                    let index = (basis.first() + r as isize).rem_euclid(*count as isize) as usize;
                    let more = alike(basis.at(0, r), basis.at(1, r));
                    changes[index].place = changes[index].place + more.place;
                    changes[index].rate = changes[index].rate + more.rate;
                }
                changes
            }
            CurveChange::Ellipse(ellipse) => ellipse.at(t).to_vec(),
            CurveChange::EllipticalArc(arc) => arc.at(t).to_vec(),
            CurveChange::Conic(conic) => conic.at(t).to_vec(),
            CurveChange::Fixed => Vec::new(),
        }
    }
}

/// The points of an arc: its centre, its start, its middle and its end, in the order of [`EntityGeometry::points`].
const ARC_POINTS: usize = 4;

/// How an arc changes with its points: by its angle θ from the start, C = c + cos θ q + sin θ (n × q), with q the way
/// from the centre c to the start and n the unit normal of the plane through start, middle and end. A place is followed
/// at the same share of the opening.
pub(crate) struct ArcChange {
    /// q and n × q.
    x: Vec3,
    y: Vec3,
    opening: f64,
    /// The change of c, of q, of n × q (matrices) and of the opening with each point.
    center: [Mat3; ARC_POINTS],
    by_x: [Mat3; ARC_POINTS],
    by_y: [Mat3; ARC_POINTS],
    by_opening: [Vec3; ARC_POINTS],
}

impl ArcChange {
    /// That of `arc`, which opens by `opening`; none for one whose points give no plane.
    fn of(arc: &ArcEntity<Vec3>, opening: f64) -> Option<ArcChange> {
        const NONE: Mat3 = Mat3::ZERO;
        let (to_mid, to_end) = (arc.mid - arc.start, arc.end - arc.start);
        let across = to_mid.cross(to_end);
        let normal = across.normalized()?;
        let in_plane = Mat3::IDENTITY - Mat3::outer_product(normal, normal);
        // The normal by the middle and by the end; with all three alike it stays.
        let tilt = in_plane * (1.0 / across.length());
        let (by_mid, by_end) = (
            tilt * Mat3::cross_product(to_end) * -1.0,
            tilt * Mat3::cross_product(to_mid),
        );
        let by_normal = [NONE, NONE - by_mid - by_end, by_mid, by_end];
        let x = arc.start - arc.center;
        // The way to the start stays in the plane: it goes with the points of its ends, and with the tilt of the plane.
        let ends = [NONE - in_plane, in_plane, NONE, NONE];
        let by_x: [Mat3; ARC_POINTS] = std::array::from_fn(|k| {
            let lean = by_normal[k].transposed() * x;
            ends[k] - Mat3::outer_product(normal, lean)
        });
        let by_y =
            std::array::from_fn(|k| Mat3::cross_product(normal) * by_x[k] - Mat3::cross_product(x) * by_normal[k]);
        let axis = Axis::through(arc.center, normal);
        let lead = Lead::of(&axis, arc.start, arc.end);
        let direct = [-(lead.by_start + lead.by_end), lead.by_start, Vec3::ZERO, lead.by_end];
        let by_opening = std::array::from_fn(|k| direct[k] + by_normal[k].transposed() * lead.by_direction);
        Some(ArcChange {
            x,
            y: normal.cross(x),
            opening,
            center: [Mat3::IDENTITY, NONE, NONE, NONE],
            by_x,
            by_y,
            by_opening,
        })
    }

    /// The changes at the angle `t`.
    pub(crate) fn at(&self, t: f64) -> [PointChange; ARC_POINTS] {
        let (sin, cos) = sin_cos(t);
        let onwards = self.y * cos - self.x * sin;
        let inwards = -(self.x * cos + self.y * sin);
        let share = t / self.opening;
        std::array::from_fn(|k| PointChange {
            place: self.center[k]
                + self.by_x[k] * cos
                + self.by_y[k] * sin
                + Mat3::outer_product(onwards, self.by_opening[k] * share),
            rate: self.by_y[k] * cos - self.by_x[k] * sin
                + Mat3::outer_product(inwards * share + onwards * (1.0 / self.opening), self.by_opening[k]),
        })
    }
}

/// The change of a place that goes with a point by `place` and of the rate there by `rate`, both the same in every
/// direction.
fn alike(place: f64, rate: f64) -> PointChange {
    PointChange {
        place: Mat3::IDENTITY * place,
        rate: Mat3::IDENTITY * rate,
    }
}

/// The points of an ellipse: its centre and the ends of its semi-axes, in the order of [`EntityGeometry::points`].
const ELLIPSE_POINTS: usize = 3;

/// How an ellipse changes with its points: C = c + X a x + Y b y with X and Y the cosine and the sine of its angle, x the
/// direction of the longer semi-axis from the centre c to its point, y the one across it, a the length of that semi-axis
/// and b that of the other one, whose direction does not count. A place is followed at the same angle.
pub(crate) struct EllipseChange {
    ellipse: Ellipse,
    /// The points at the ends of the longer and of the shorter semi-axis, by their positions in the order of the points.
    axes: [usize; 2],
    /// The direction from the centre to the end of the shorter semi-axis.
    shorter: Vec3,
}

impl EllipseChange {
    /// That of the ellipse `curve` with its centre and the ends of its semi-axes at `points`.
    ///
    /// # Preconditions
    /// The curve is the ellipse of these points.
    fn of(curve: &Curve, points: [Vec3; ELLIPSE_POINTS]) -> EllipseChange {
        let Curve::Ellipse(ellipse) = curve else {
            unreachable!("the curve of an ellipse and of an arc of one is an ellipse");
        };
        let [center, major, minor] = points;
        let ways = [major - center, minor - center];
        // The longer one runs along the x axis of the ellipse.
        let x = ellipse.frame().x();
        let along = ways.map(|way| way.cross(x).length());
        let axes = match compare_exact(
            along[0],
            along[1],
            "the semi-axis that is the x axis of the ellipse against the one across it",
        ) {
            Ordering::Less | Ordering::Equal => [0, 1],
            Ordering::Greater => [1, 0],
        };
        EllipseChange {
            ellipse: *ellipse,
            axes: axes.map(|k| k + 1),
            shorter: ways[axes[1]] * (1.0 / ellipse.minor()),
        }
    }

    /// The changes of a X x + b Y y with the centre and the ends of the two semi-axes, in the order of the points.
    fn by_axes(&self, x_share: f64, y_share: f64) -> [Mat3; ELLIPSE_POINTS] {
        let (frame, a, b) = (self.ellipse.frame(), self.ellipse.major(), self.ellipse.minor());
        let (x, y) = (frame.x(), frame.y());
        // The direction of the longer one turns by the part of a move across it, and y with it.
        let turned = Mat3::outer_product(x, y) * (-y_share * b / a);
        let mut by = [Mat3::IDENTITY; ELLIPSE_POINTS];
        by[self.axes[0]] = Mat3::IDENTITY * x_share + turned;
        by[self.axes[1]] = Mat3::outer_product(y, self.shorter) * y_share;
        by[0] = Mat3::IDENTITY * 0.0 - by[1] - by[2];
        by
    }

    /// The changes at the angle `t`.
    fn at(&self, t: f64) -> [PointChange; ELLIPSE_POINTS] {
        let (sin, cos) = sin_cos(t);
        let (places, rates) = (self.by_axes(cos, sin), self.by_axes(-sin, cos));
        std::array::from_fn(|k| PointChange {
            // The centre takes the place along.
            place: if k == 0 { places[k] + Mat3::IDENTITY } else { places[k] },
            rate: rates[k],
        })
    }
}

/// The points of an arc of an ellipse: those of the ellipse, its start, its middle and its end, in the order of
/// [`EntityGeometry::points`].
const ELLIPTICAL_ARC_POINTS: usize = 6;

/// How an arc of an ellipse changes with its points: as its ellipse does, but that a place is followed at the same share
/// of the way from the angle of the start to that of the end, each of which goes with its point.
pub(crate) struct EllipticalArcChange {
    ellipse: EllipseChange,
    /// The angles of the ends.
    ends: [f64; 2],
}

impl EllipticalArcChange {
    /// The changes at the angle `t`.
    fn at(&self, t: f64) -> [PointChange; ELLIPTICAL_ARC_POINTS] {
        let ellipse = &self.ellipse.ellipse;
        let (frame, a, b) = (ellipse.frame(), ellipse.major(), ellipse.minor());
        // The angle of an end goes with the way of its point less that of the ellipse at a fixed angle.
        let by_end = |t: f64| {
            let (sin, cos) = sin_cos(t);
            let gradient = frame.y() * (cos / b) - frame.x() * (sin / a);
            let by_ellipse = self.ellipse.at(t).map(|by| by.place.transposed() * gradient * -1.0);
            (by_ellipse, gradient)
        };
        let share = (t - self.ends[0]) / (self.ends[1] - self.ends[0]);
        let ((axes_0, start), (axes_1, end)) = (by_end(self.ends[0]), by_end(self.ends[1]));
        let (rate, bend) = (ellipse.derivative(t), frame.origin() - ellipse.eval(t));
        let with_angle = |place: Mat3, along: Mat3, by: Vec3| PointChange {
            place: place + Mat3::outer_product(rate, by),
            rate: along + Mat3::outer_product(bend, by),
        };
        let nothing = Mat3::IDENTITY * 0.0;
        let at_angle = self.ellipse.at(t);
        let axis = |k: usize| {
            let by = axes_0[k] * (1.0 - share) + axes_1[k] * share;
            with_angle(at_angle[k].place, at_angle[k].rate, by)
        };
        [
            axis(0),
            axis(1),
            axis(2),
            with_angle(nothing, nothing, start * (1.0 - share)),
            alike(0.0, 0.0),
            with_angle(nothing, nothing, end * share),
        ]
    }
}

/// The points of a conic: its start, its end, its apex and its shoulder, in the order of [`EntityGeometry::points`].
const CONIC_POINTS: usize = 4;

/// How a conic changes with its points: C = (B₀ s + w B₁ a + B₂ e) / (B₀ + w B₁ + B₂) with the start s, the apex a, the
/// end e, the Bernstein polynomials B of the degree 2 and the weight w, which follows from all four points
/// ([`apex_weight`]).
pub(crate) struct ConicChange {
    /// The start, the end and the apex, in the order of the points.
    corners: [Vec3; 3],
    weight: f64,
    /// The derivative of the weight by each point.
    by_weight: [Vec3; CONIC_POINTS],
}

impl ConicChange {
    /// That of `conic`.
    fn of(conic: &ConicEntity<Vec3>) -> ConicChange {
        let middle = (conic.start + conic.end) * 0.5;
        let (weight, by_shoulder, by_median) = apex_weight(conic.shoulder - middle, conic.apex - middle);
        let by_middle = (by_shoulder + by_median) * -0.5;
        ConicChange {
            corners: [conic.start, conic.end, conic.apex],
            weight,
            by_weight: [by_middle, by_middle, by_median, by_shoulder],
        }
    }

    /// The changes at the parameter `t`.
    fn at(&self, t: f64) -> [PointChange; CONIC_POINTS] {
        let r = 1.0 - t;
        // The Bernstein polynomials of the start, the end and the apex with their derivatives.
        let (b, db) = ([r * r, t * t, 2.0 * t * r], [-2.0 * r, 2.0 * t, 2.0 * (r - t)]);
        let w = self.weight;
        let weights = [1.0, 1.0, w];
        let sum = b[0] + b[1] + w * b[2];
        let rise = db[0] + db[1] + w * db[2];
        let shares: [f64; 3] = std::array::from_fn(|k| weights[k] * b[k] / sum);
        let rates: [f64; 3] = std::array::from_fn(|k| (weights[k] * db[k] - shares[k] * rise) / sum);
        let combined = |by: [f64; 3]| (0..3).fold(Vec3::ZERO, |all, k| all + self.corners[k] * by[k]);
        let (place, rate) = (combined(shares), combined(rates));
        let apex = self.corners[2];
        let place_by_w = (apex - place) * (b[2] / sum);
        let rate_by_w = ((apex - place) * db[2] - place_by_w * rise - rate * b[2]) * (1.0 / sum);
        std::array::from_fn(|k| {
            let by_corner = shares.get(k).zip(rates.get(k));
            let direct = by_corner.map_or(alike(0.0, 0.0), |(&share, &rate)| alike(share, rate));
            PointChange {
                place: direct.place + Mat3::outer_product(place_by_w, self.by_weight[k]),
                rate: direct.rate + Mat3::outer_product(rate_by_w, self.by_weight[k]),
            }
        })
    }
}

#[cfg(test)]
mod tests {
    use pm_numerics::cos;

    use super::*;
    use crate::curve::placed_curve;
    use crate::entity::{EllipseEntity, EllipticalArcEntity};

    /// The step by which the points are moved for a difference, in mm: its square, by which a central difference is
    /// off, and the rounding over it are both about 1e-8.
    const STEP: f64 = 1e-4;

    /// How far a derivative may lie from the difference.
    const DIFFERENCE: f64 = 1e-6;

    /// Compares the changes of the curve of `geometry` where its points, by their index, move along `moves` with the
    /// difference of the curves through the points moved there and back.
    fn compare(geometry: &EntityGeometry<Vec3>, moves: &[(usize, Vec3)]) {
        let placed = placed_curve(geometry).expect("a curve").expect("a curve");
        let change = CurveChange::of(geometry, &placed).expect("a curve that changes");
        assert_eq!(change.count(), geometry.points().len());
        for share in [0.0, 0.3, 0.8, 1.0] {
            let at = |sign: f64| {
                let mut k = 0;
                let moved = geometry.map(|&p| {
                    let by = moves
                        .iter()
                        .filter(|(of, _)| *of == k)
                        .fold(Vec3::ZERO, |all, (_, by)| all + *by);
                    k += 1;
                    p + by * (sign * STEP)
                });
                let moved = placed_curve(&moved).expect("a curve").expect("a curve");
                let t = moved.t0 + share * (moved.t1 - moved.t0);
                (moved.curve.eval(t), moved.curve.derivative(t))
            };
            let (after, before) = (at(1.0), at(-1.0));
            let changes = change.at(placed.t0 + share * (placed.t1 - placed.t0));
            let (mut place, mut rate) = (Vec3::ZERO, Vec3::ZERO);
            for &(k, by) in moves {
                place = place + changes[k].place * by;
                rate = rate + changes[k].rate * by;
            }
            let by_place = (after.0 - before.0) * (0.5 / STEP);
            let by_rate = (after.1 - before.1) * (0.5 / STEP);
            assert!(
                place.dist(by_place) < DIFFERENCE,
                "at {share}: {place:?} for {by_place:?}"
            );
            assert!(rate.dist(by_rate) < DIFFERENCE, "at {share}: {rate:?} for {by_rate:?}");
        }
    }

    #[test]
    fn a_conic_changes_with_each_of_its_points_as_its_curve_does() {
        let (start, end, apex) = (Vec3::ZERO, Vec3::new(10.0, 1.0, 0.0), Vec3::new(4.0, 7.0, 0.0));
        let middle = (start + end) * 0.5;
        let conic = EntityGeometry::Conic(ConicEntity {
            start,
            end,
            apex,
            shoulder: middle + (apex - middle) * 0.6,
        });
        for k in 0..CONIC_POINTS {
            compare(&conic, &[(k, Vec3::X)]);
            compare(&conic, &[(k, Vec3::Y)]);
        }
    }

    #[test]
    fn an_ellipse_changes_with_each_of_its_points_as_its_curve_does() {
        let center = Vec3::new(1.0, 2.0, 0.0);
        let (long, short) = (Vec3::new(6.0, 1.0, 0.0), Vec3::new(-0.5, 3.0, 0.0));
        // Either semi-axis the longer one.
        for (u, v) in [(long, short), (short, long)] {
            let ellipse = EntityGeometry::Ellipse(EllipseEntity {
                center,
                major: center + u,
                minor: center + v,
            });
            for k in 0..ELLIPSE_POINTS {
                compare(&ellipse, &[(k, Vec3::X)]);
                compare(&ellipse, &[(k, Vec3::Y)]);
            }
        }
    }

    #[test]
    fn an_arc_of_an_ellipse_changes_with_each_of_its_points_as_its_curve_does() {
        let center = Vec3::new(1.0, 2.0, 0.0);
        let axes = [Vec3::new(6.0, 0.0, 0.0), Vec3::new(0.0, 3.0, 0.0)];
        // Either semi-axis the longer one, and the arc in either sense.
        for (u, v) in [(axes[0], axes[1]), (axes[1], axes[0])] {
            let on = |angle: f64| center + u * cos(angle) + v * sin_cos(angle).0;
            for angles in [[0.4, 1.3, 2.1], [2.1, 1.3, 0.4]] {
                let arc = EntityGeometry::EllipticalArc(EllipticalArcEntity {
                    center,
                    major: center + u,
                    minor: center + v,
                    start: on(angles[0]),
                    mid: on(angles[1]),
                    end: on(angles[2]),
                });
                for k in 0..ELLIPTICAL_ARC_POINTS {
                    compare(&arc, &[(k, Vec3::X)]);
                    compare(&arc, &[(k, Vec3::Y)]);
                }
            }
        }
    }
}
