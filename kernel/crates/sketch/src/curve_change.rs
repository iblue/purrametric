//! How the curve of an entity changes with the points that give it: the derivatives of a place on it and of its rate by
//! every coordinate of every point. A pattern along a curve and an offset of a curve lead a solve by them.
//!
//! A place is followed at the same share of the range of the curve, whose parameters may change with its points: of a
//! line at the same share of its length, of an arc of its opening. The rate is that by the parameter as it was.

use std::cmp::Ordering;
use std::sync::Arc;

use pm_geometry::{Curve, CurveEval, InterpolationChange, KnotVector, NodeRule, PointChange, moved_nodes};
use pm_numerics::{Mat3, Vec3, compare_exact, equal_exact, sin_cos};

use crate::curve::{PlacedCurve, spline_nodes};
use crate::entity::{ArcEntity, ConicEntity, EntityGeometry, HANDLE_REACH};
use crate::pattern::{Axis, Lead};
use crate::quantity::apex_weight;

/// The curve of an entity by the points it follows from, wherever these come to lie; `K` names a point.
#[derive(Clone, Debug, PartialEq)]
pub(crate) struct LaidCurve<K> {
    /// The entity.
    pub geometry: Arc<EntityGeometry<K>>,
    /// The places of the fit points, of a closed spline with the first repeated, that the nodes of a spline through
    /// points belong to which has its own: they go with the points ([`pm_geometry::moved_nodes`]). None for every other
    /// curve.
    pub laid: Option<Arc<Vec<Vec3>>>,
}

impl<K: Copy> LaidCurve<K> {
    /// The points the curve follows from.
    pub fn points(&self) -> Vec<K> {
        self.geometry.points()
    }

    /// The same curve with every point named by `f`.
    pub fn map<Q>(&self, f: impl Fn(K) -> Q) -> LaidCurve<Q> {
        LaidCurve {
            geometry: Arc::new(self.geometry.map(|&k| f(k))),
            laid: self.laid.clone(),
        }
    }

    /// The curve with its points where they lie `at`, the nodes of its own gone along.
    pub fn lying(&self, at: impl Fn(K) -> Vec3) -> EntityGeometry<Vec3> {
        let mut curve = self.geometry.map(|&k| at(k));
        if let (EntityGeometry::InterpolatingSpline(spline), Some(laid)) = (&mut curve, &self.laid) {
            let there: Vec<Vec3> = spline.chain().copied().collect();
            let stays = equal_exact(
                &there,
                &**laid,
                "places against those the nodes belong to: where none moved, the nodes stay to the last digit",
            );
            if let (false, Some(nodes)) = (stays, &spline.nodes) {
                spline.nodes = Some(moved_nodes(nodes, laid, &there));
            }
        }
        curve
    }
}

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
    /// A conic, by the parameter of its rational quadratic.
    Conic(Box<ConicEntity<Vec3>>),
    /// An ellipse or an arc of one, by the angle of its parameter.
    Ellipse(Box<EllipseChange>),
    /// A curve of the model, which follows from no point.
    Fixed,
}

impl CurveChange {
    /// The changes of the curve `placed` of `geometry`; none for an entity whose curve follows from more than its
    /// points, a circle, and for one without a curve of its own.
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
            EntityGeometry::FixedCurve(_) => Some(CurveChange::Fixed),
            EntityGeometry::Conic(conic) => Some(CurveChange::Conic(Box::new(*conic))),
            EntityGeometry::Ellipse(ellipse) => {
                let [center, major, minor] = [ellipse.center, ellipse.major, ellipse.minor];
                Some(CurveChange::Ellipse(Box::new(EllipseChange::of(
                    placed,
                    [center, major, minor],
                )?)))
            }
            EntityGeometry::EllipticalArc(arc) => {
                let whole = EllipseChange::of(placed, [arc.center, arc.major, arc.minor])?;
                Some(CurveChange::Ellipse(Box::new(whole.between_its_ends(placed))))
            }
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
            CurveChange::Conic(_) => CONIC_POINTS,
            CurveChange::Ellipse(ellipse) => ellipse.count(),
            CurveChange::Fixed => 0,
        }
    }

    /// The parameters that divide the range from `lo` to `hi` of `placed` into spans over which the curve is smooth and
    /// which the places of a quadrature do not miss a turn of ([`CurveEval::speed_spans`]).
    pub(crate) fn spans(&self, placed: &PlacedCurve, lo: f64, hi: f64) -> Vec<f64> {
        match self {
            CurveChange::Line { .. }
            | CurveChange::Arc(_)
            | CurveChange::Conic(_)
            | CurveChange::Ellipse(_)
            | CurveChange::Fixed => vec![lo, hi],
            CurveChange::Through(_) | CurveChange::Controls { .. } => match &placed.curve {
                Curve::Nurbs(curve) => curve.speed_spans(lo, hi),
                _ => unreachable!("the curve of a spline is a NURBS"),
            },
        }
    }

    /// The changes of the curve at its parameter `t` with each of its points.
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
            CurveChange::Conic(conic) => conic_changes(conic, t).to_vec(),
            CurveChange::Ellipse(ellipse) => ellipse.at(t),
            CurveChange::Fixed => Vec::new(),
        }
    }
}

/// The points of an arc: its centre, its start, its middle and its end, in the order of [`EntityGeometry::points`].
pub(crate) const ARC_POINTS: usize = 4;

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
        const NONE: Mat3 = Mat3 { values: [0.0; 9] };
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

/// The points of a conic: its start, its end, its apex and its shoulder, in the order of [`EntityGeometry::points`].
const CONIC_POINTS: usize = 4;

/// How a conic changes with its points at the parameter `t` of its rational quadratic
/// C = (b₀ S + b₁ w A + b₂ E) / W with b = ((1 − t)², 2t (1 − t), t²) and W = b₀ + b₁ w + b₂: by S, E and A with their
/// shares in it, and by the weight w of the apex, which follows from the shoulder ([`apex_weight`]), by b₁ (A − C) / W.
fn conic_changes(conic: &ConicEntity<Vec3>, t: f64) -> [PointChange; CONIC_POINTS] {
    let middle = conic.middle();
    let (w, by_shoulder, by_median) = apex_weight(conic.shoulder - middle, conic.apex - middle);
    let u = 1.0 - t;
    let (basis, rates) = ([u * u, 2.0 * t * u, t * t], [-2.0 * u, 2.0 * (u - t), 2.0 * t]);
    let one_over = 1.0 / (basis[0] + basis[1] * w + basis[2]);
    let whole_rate = rates[0] + rates[1] * w + rates[2];
    let weights = [1.0, w, 1.0];
    let shares: [f64; 3] = std::array::from_fn(|i| basis[i] * weights[i] * one_over);
    let share_rates: [f64; 3] = std::array::from_fn(|i| (rates[i] * weights[i] - shares[i] * whole_rate) * one_over);
    let points = [conic.start, conic.apex, conic.end];
    let sum = |by: &[f64; 3]| points.iter().zip(by).fold(Vec3::ZERO, |sum, (&p, &k)| sum + p * k);
    let to_apex = conic.apex - sum(&shares);
    let by_weight = to_apex * (basis[1] * one_over);
    let by_weight_rate =
        (to_apex * (rates[1] - basis[1] * whole_rate * one_over) - sum(&share_rates) * basis[1]) * one_over;
    // The ends take half of the middle of the chord each, from which the shoulder and the apex are seen.
    let of_ends = (by_shoulder + by_median) * -0.5;
    let change = |k: Option<usize>, weight: Vec3| {
        let (share, rate) = k.map_or((0.0, 0.0), |k| (shares[k], share_rates[k]));
        PointChange {
            place: Mat3::IDENTITY * share + Mat3::outer_product(by_weight, weight),
            rate: Mat3::IDENTITY * rate + Mat3::outer_product(by_weight_rate, weight),
        }
    };
    [
        change(Some(0), of_ends),
        change(Some(2), of_ends),
        change(Some(1), by_median),
        change(None, by_shoulder),
    ]
}

/// The points that give an ellipse: its centre and the ends of its semi-axes, in the order of
/// [`EntityGeometry::points`].
const ELLIPSE_POINTS: usize = 3;

/// How an ellipse changes with its points: C = c + cos θ p + sin θ q, with p the longer semi-axis and q the shorter
/// one, across p in the plane of the sketch and as long as the way to its point. Of an arc of it a place is followed at
/// the same share of the opening.
pub(crate) struct EllipseChange {
    /// p and q.
    x: Vec3,
    y: Vec3,
    /// The change of p and of q with the centre and the ends of the semi-axes; that of c is the identity by the centre.
    by_x: [Mat3; ELLIPSE_POINTS],
    by_y: [Mat3; ELLIPSE_POINTS],
    /// Of an arc the angles of its ends and the changes of these with each of its points; none for the whole ellipse.
    ends: Option<EllipseEnds>,
}

/// The points of an arc of an ellipse, those of the ellipse and its start, its middle and its end.
const ELLIPTICAL_ARC_POINTS: usize = ELLIPSE_POINTS + 3;

/// The ends of an arc of an ellipse by its parameter, with their changes with every point.
struct EllipseEnds {
    range: (f64, f64),
    by_start: [Vec3; ELLIPTICAL_ARC_POINTS],
    by_end: [Vec3; ELLIPTICAL_ARC_POINTS],
}

impl EllipseChange {
    /// That of the ellipse `placed` with the `places` of its points; none where these give no axis.
    fn of(placed: &PlacedCurve, places: [Vec3; ELLIPSE_POINTS]) -> Option<EllipseChange> {
        const NONE: Mat3 = Mat3 { values: [0.0; 9] };
        let Curve::Ellipse(ellipse) = &placed.curve else {
            unreachable!("the curve of an ellipse is one")
        };
        let [center, major, minor] = places;
        let frame = ellipse.frame();
        let (along, across) = (frame.x(), frame.y());
        let (longer, shorter, to_shorter) = match compare_exact(
            (major - center).dot(along).abs(),
            (minor - center).dot(along).abs(),
            "which of two points that lie across from each other the frame was laid through: the one along it",
        ) {
            Ordering::Greater | Ordering::Equal => (1, 2, minor - center),
            Ordering::Less => (2, 1, major - center),
        };
        let outwards = to_shorter.normalized()?;
        let turned = Mat3::cross_product(frame.z())
            * (Mat3::IDENTITY - Mat3::outer_product(along, along))
            * (ellipse.minor() / ellipse.major());
        let grown = Mat3::outer_product(across, outwards);
        let mut by_x = [NONE; ELLIPSE_POINTS];
        let mut by_y = [NONE; ELLIPSE_POINTS];
        (by_x[0], by_x[longer]) = (NONE - Mat3::IDENTITY, Mat3::IDENTITY);
        (by_y[0], by_y[longer], by_y[shorter]) = (NONE - turned - grown, turned, grown);
        Some(EllipseChange {
            x: along * ellipse.major(),
            y: across * ellipse.minor(),
            by_x,
            by_y,
            ends: None,
        })
    }

    /// That of the arc `placed` of the ellipse, whose ends stay on their points.
    fn between_its_ends(mut self, placed: &PlacedCurve) -> EllipseChange {
        let end = |t: f64, own: usize| {
            // The angle of a place by its shares of the semi-axes, which is how the ends of the arc are measured.
            let (sin, cos) = sin_cos(t);
            let along = self.y * (cos / self.y.dot(self.y)) - self.x * (sin / self.x.dot(self.x));
            let mut by: [Vec3; ELLIPTICAL_ARC_POINTS] = [Vec3::ZERO; ELLIPTICAL_ARC_POINTS];
            for (by, change) in by.iter_mut().zip(self.at_angle(t)) {
                *by = -(change.place.transposed() * along);
            }
            by[own] = along;
            by
        };
        self.ends = Some(EllipseEnds {
            range: (placed.t0, placed.t1),
            by_start: end(placed.t0, ELLIPSE_POINTS),
            by_end: end(placed.t1, ELLIPTICAL_ARC_POINTS - 1),
        });
        self
    }

    /// The derivative of the ellipse by its parameter at the angle `t`.
    fn rate(&self, t: f64) -> Vec3 {
        let (sin, cos) = sin_cos(t);
        self.y * cos - self.x * sin
    }

    /// How many points the curve follows from.
    fn count(&self) -> usize {
        match self.ends {
            None => ELLIPSE_POINTS,
            Some(_) => ELLIPTICAL_ARC_POINTS,
        }
    }

    /// The changes at the fixed angle `t`, by the points of the whole ellipse.
    fn at_angle(&self, t: f64) -> [PointChange; ELLIPSE_POINTS] {
        let (sin, cos) = sin_cos(t);
        std::array::from_fn(|k| {
            let center = Mat3::IDENTITY * if k == 0 { 1.0 } else { 0.0 };
            PointChange {
                place: center + self.by_x[k] * cos + self.by_y[k] * sin,
                rate: self.by_y[k] * cos - self.by_x[k] * sin,
            }
        })
    }

    /// The changes at the parameter `t`, of an arc at the same share of its opening.
    fn at(&self, t: f64) -> Vec<PointChange> {
        let whole = self.at_angle(t);
        let Some(ends) = &self.ends else {
            return whole.to_vec();
        };
        let (sin, cos) = sin_cos(t);
        let (onwards, inwards) = (self.rate(t), -(self.x * cos + self.y * sin));
        let one_over = 1.0 / (ends.range.1 - ends.range.0);
        let share = (t - ends.range.0) * one_over;
        let changes = ends.by_start.iter().zip(&ends.by_end).enumerate();
        changes
            .map(|(k, (&by_start, &by_end))| {
                let shifted = by_start * (1.0 - share) + by_end * share;
                let wider = (by_end - by_start) * one_over;
                let mut change = whole.get(k).copied().unwrap_or(PointChange {
                    place: Mat3::IDENTITY * 0.0,
                    rate: Mat3::IDENTITY * 0.0,
                });
                change.place = change.place + Mat3::outer_product(onwards, shifted);
                change.rate = change.rate + Mat3::outer_product(inwards, shifted) + Mat3::outer_product(onwards, wider);
                change
            })
            .collect()
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::curve::placed_curve;
    use crate::entity::{EllipseEntity, EllipticalArcEntity};

    /// The step of the difference quotients, and how closely the changes match them: the quotient is off by the square
    /// of the step and by the rounding over it.
    const STEP: f64 = 1e-6;
    const NEAR: f64 = 1e-7;

    /// Checks the changes of `geometry` with its points `at` against central differences, at the shares of its range.
    fn assert_changes_are_differences(case: &str, geometry: &EntityGeometry<usize>, at: &[Vec3]) {
        let placed = |at: &[Vec3]| {
            let placed = placed_curve(&geometry.map(|&k| at[k])).ok().flatten();
            placed.expect("a curve")
        };
        let was = placed(at);
        let change = CurveChange::of(&geometry.map(|&k| at[k]), &was).expect("it follows from its points");
        assert_eq!(change.count(), at.len(), "{case}");
        for share in [0.0, 0.21, 0.5, 0.83, 1.0] {
            let there = |at: &[Vec3]| {
                let now = placed(at);
                let t = now.t0 + (now.t1 - now.t0) * share;
                // The rate by the parameter as it was, of which the range now has as much.
                let rate = now.curve.derivative(t) * ((now.t1 - now.t0) / (was.t1 - was.t0));
                (now.curve.eval(t), rate)
            };
            let changes = change.at(was.t0 + (was.t1 - was.t0) * share);
            assert_eq!(changes.len(), at.len(), "{case}");
            for (k, change) in changes.iter().enumerate() {
                for (axis, e) in [Vec3::X, Vec3::Y].into_iter().enumerate() {
                    let moved = |h: f64| {
                        let mut at = at.to_vec();
                        at[k] = at[k] + e * h;
                        there(&at)
                    };
                    let (plus, minus) = (moved(STEP), moved(-STEP));
                    let place = (plus.0 - minus.0) * (0.5 / STEP);
                    let rate = (plus.1 - minus.1) * (0.5 / STEP);
                    let (by_place, by_rate) = (change.place.column(axis), change.rate.column(axis));
                    assert!(
                        by_place.coincides(place, NEAR) && by_rate.coincides(rate, NEAR),
                        "{case} at {share} by point {k} along {axis}: {by_place:?} {by_rate:?}, not {place:?} {rate:?}"
                    );
                }
            }
        }
    }

    #[test]
    fn a_conic_changes_with_its_points() {
        // The middle of the chord is (10, 5); the shoulder lies 0.3 and 0.7 of the way from it to the apex.
        for fullness in [0.3, 0.7] {
            let apex = Vec3::new(4.0, 21.0, 0.0);
            let middle = Vec3::new(10.0, 5.0, 0.0);
            let at = [
                Vec3::ZERO,
                Vec3::new(20.0, 10.0, 0.0),
                apex,
                middle + (apex - middle) * fullness,
            ];
            let conic = ConicEntity {
                start: 0,
                end: 1,
                apex: 2,
                shoulder: 3,
            };
            assert_changes_are_differences("conic", &EntityGeometry::Conic(conic), &at);
        }
    }

    #[test]
    fn an_ellipse_and_an_arc_of_one_change_with_their_points() {
        let center = Vec3::new(3.0, -2.0, 0.0);
        let (long, short) = (Vec3::new(8.0, 6.0, 0.0), Vec3::new(-3.0, 4.0, 0.0));
        let on = |angle: f64| {
            let (sin, cos) = sin_cos(angle);
            center + long * cos + short * sin
        };
        for (case, major, minor) in [("long first", long, short), ("short first", short, long)] {
            let whole = EllipseEntity {
                center: 0,
                major: 1,
                minor: 2,
            };
            let axes = [center, center + major, center + minor];
            assert_changes_are_differences(case, &EntityGeometry::Ellipse(whole), &axes);
            for ends in [[0.3, 1.1, 2.4], [2.4, 1.1, 0.3], [0.3, 3.0, 5.5]] {
                let arc = EllipticalArcEntity {
                    center: 0,
                    major: 1,
                    minor: 2,
                    start: 3,
                    mid: 4,
                    end: 5,
                };
                let at = [axes.to_vec(), ends.map(on).to_vec()].concat();
                assert_changes_are_differences(case, &EntityGeometry::EllipticalArc(arc), &at);
            }
        }
    }
}
