//! A line or a conic against an analytic surface with a signed distance, in every position: the signed distance d of
//! the surface along the curve between the points where it may turn, which a polynomial in the parameter of the curve
//! gives in closed form.
//!
//! In the frame of the surface the coordinates x, y, z of a conic are trigonometric polynomials of degree 1 in its
//! parameter, those of a line polynomials of degree 1. Each surface has a function of the coordinates that grows with
//! d, whose derivative vanishes where d along the curve turns, and a polynomial (trigonometric for a conic) whose
//! roots hold those points and every point where d is not smooth, the **critical polynomial**; with q = x² + y² the
//! squared distance from the axis and ′ the derivative along the curve:
//!
//! | Surface | d grows with | critical polynomials | degree for a circle (a line) |
//! |---|---|---|---|
//! | plane | z | z′ | 1 (0) |
//! | cylinder | q | q′ | 2 (1) |
//! | sphere | q + z² | (q + z²)′ | 1 (1) |
//! | half cone | ρ · cos α − z · sin α | q′² − 4 · tan²α · z′² · q, and q′ | 4 (2), 2 (1) |
//! | torus, R > r | q + z² − 2R · ρ | (q + z²)′² · q − R² · q′², and q′ | 4 (4), 2 (1) |
//!
//! For the cone and the torus ρ = √q is not a polynomial: the condition ρ · (…)′ = c · q′ is squared, which adds the
//! points where d of the mirrored surface turns (harmless: more points), and q′ adds the points nearest to the axis,
//! where ρ is not smooth (on the axis itself the squared condition vanishes to second order, without a change of
//! sign, while q′ changes its sign there). Only the roots where a critical polynomial changes its sign count: at a
//! root of even multiplicity d does not turn. Between two neighbouring such roots d is **monotone**, so each piece
//! holds at most one zero of d, found by the safeguarded root search from its ends, and the extremes of d are at the
//! roots. The decision is that of the closed forms of two
//! curves, by depth: an extremum of d within the tolerance (the curve passes the surface less deeply than the
//! tolerance, or does not reach it by less) is a touch where it comes closest, and the crossings beside it are part of
//! it; deeper the curve pierces the surface at the zeros. Points between which the curve stays within the tolerance
//! (the values at the roots between them, the largest there by the monotony) are one touch in the middle of their
//! chain, as the general way joins them. The curve lies on the surface over its range if d stays within the tolerance
//! at its ends and at every root in it; the section then has its curve in the parameter plane fitted.
//!
//! A conic is taken over its whole period (the roots of the critical polynomials over [0, 2π) are the cyclic stops), a
//! line over its range widened by the tolerance at each end, so that a zero at an end of the range lies inside a piece;
//! the points are then those in the range with their feet in the parameter range of the face, as for every closed
//! form. The signed distance of a half cone measures from the generator in the half plane of the point, also behind
//! the apex, where the nearest point of the half cone is the apex: its zeros are the points of the half cone (ρ =
//! R + z · tan α ≥ 0), and a touch there is kept only where the projection onto the surface finds it within the
//! tolerance. The spindle torus has no signed distance: the general way decides.

use std::cmp::Ordering;
use std::f64::consts::TAU;
use std::ops::{Add, Mul, Sub};

use pm_geometry::{Curve, CurveEval, Frame, Implicit, covers_period, representative_in};
use pm_numerics::{
    Comparison, Polynomial, Roots, TrigPolynomial, Vec3, classify, compare_exact, largest_exact, same_parameter,
    sin_cos,
};

use super::{Closed, Job};
use crate::{Contact, CurveSurfaceIntersection, CurveSurfacePoint, IntersectionError, PROJECTION_TARGET};

/// A coordinate of the curve in the frame of the surface as a function of its parameter, in which the critical
/// polynomials are written once for a conic (a trigonometric polynomial) and a line (a polynomial over the range
/// searched).
trait Coordinate: Clone + Add<Output = Self> + Sub<Output = Self> + Mul<Output = Self> {
    /// The function times the scalar `factor`.
    fn scaled(&self, factor: f64) -> Self;

    /// The derivative along the parameter of the curve.
    fn derivative(&self) -> Self;

    /// True if it vanishes everywhere: no roots of its own.
    fn is_zero(&self) -> bool;

    /// Its roots where it changes its sign: over [0, 2π) for a trigonometric polynomial, over its interval for a
    /// polynomial. A root of even multiplicity of a critical polynomial is no turn of the signed distance, and the
    /// points nearest to the axis, where both critical polynomials of the cone and the torus touch zero, are the sign
    /// changes of q′.
    fn sign_changes(&self) -> Vec<f64>;
}

impl Coordinate for TrigPolynomial {
    fn scaled(&self, factor: f64) -> TrigPolynomial {
        TrigPolynomial::scaled(self, factor)
    }

    fn derivative(&self) -> TrigPolynomial {
        TrigPolynomial::derivative(self)
    }

    fn is_zero(&self) -> bool {
        TrigPolynomial::is_zero(self)
    }

    fn sign_changes(&self) -> Vec<f64> {
        TrigPolynomial::sign_changes(self)
    }
}

impl Coordinate for Polynomial {
    fn scaled(&self, factor: f64) -> Polynomial {
        Polynomial::scaled(self, factor)
    }

    fn derivative(&self) -> Polynomial {
        Polynomial::derivative(self)
    }

    fn is_zero(&self) -> bool {
        Polynomial::is_zero(self)
    }

    fn sign_changes(&self) -> Vec<f64> {
        Polynomial::sign_changes(self)
    }
}

/// The frame of the surface, in which the critical polynomials are written.
fn frame_of<'s>(implicit: Implicit<'s>) -> &'s Frame {
    match implicit {
        Implicit::Plane(s) => s.frame(),
        Implicit::Cylinder(s) => s.frame(),
        Implicit::Cone(s) => s.frame(),
        Implicit::Sphere(s) => s.frame(),
        Implicit::Torus(s) => s.frame(),
    }
}

/// The critical polynomials of `implicit` along the curve with the coordinates `[x, y, z]` in its frame, see the
/// module: their roots hold every point where the signed distance along the curve turns or is not smooth.
fn critical<C: Coordinate>(implicit: Implicit<'_>, [x, y, z]: [C; 3]) -> Vec<C> {
    let q = x.clone() * x + y.clone() * y;
    match implicit {
        Implicit::Plane(_) => vec![z.derivative()],
        Implicit::Cylinder(_) => vec![q.derivative()],
        Implicit::Sphere(_) => vec![(q + z.clone() * z).derivative()],
        Implicit::Cone(c) => {
            let (sin, cos) = sin_cos(c.half_angle());
            let tan = sin / cos;
            let (dq, dz) = (q.derivative(), z.derivative());
            let turn = dq.clone() * dq.clone() - (dz.clone() * dz * q).scaled(4.0 * tan * tan);
            vec![turn, dq]
        }
        Implicit::Torus(t) => {
            let r = t.major();
            let (dq, ds) = (q.derivative(), (q.clone() + z.clone() * z).derivative());
            let turn = ds.clone() * ds * q - (dq.clone() * dq.clone()).scaled(r * r);
            vec![turn, dq]
        }
    }
}

/// The roots of the critical polynomials, ascending, those within the parameter resolution of each other once.
fn stops<C: Coordinate>(polynomials: Vec<C>) -> Vec<f64> {
    let mut roots: Vec<f64> = polynomials
        .iter()
        .filter(|p| !p.is_zero())
        .flat_map(|p| p.sign_changes())
        .collect();
    roots.sort_by(|a, b| {
        compare_exact(
            *a,
            *b,
            "roots of polynomials, sorted exactly: a tolerance would not be transitive",
        )
    });
    roots.dedup_by(|b, a| same_parameter(*a, *b));
    roots
}

/// The signed distance along the curve, sampled at the stops between which it is monotone: the stops, the value and its
/// rate along the curve there and whether the sequence is cyclic (a conic over its period, the last piece from the last
/// stop round to the first).
///
/// Invariant: at least one stop; ascending; the values and rates belong to the stops; cyclic stops lie in one period.
/// Established by [`Job::pieces`].
struct Pieces {
    stops: Vec<f64>,
    values: Vec<f64>,
    rates: Vec<f64>,
    cyclic: bool,
}

impl Pieces {
    /// The number of pieces: one per stop on a cycle, one between each two neighbours on a line.
    fn len(&self) -> usize {
        if self.cyclic {
            self.stops.len()
        } else {
            self.stops.len() - 1
        }
    }

    /// The ends of piece `i` (from stop i to the next), each with the value and the rate there; across the end of the
    /// period the second end is one period on, with the value of the first stop: evaluated a period on, a value that is
    /// zero but for the rounding can have the other sign.
    fn piece(&self, i: usize) -> [(f64, (f64, f64)); 2] {
        let j = (i + 1) % self.stops.len();
        let end = if j == 0 { self.stops[0] + TAU } else { self.stops[j] };
        [
            (self.stops[i], (self.values[i], self.rates[i])),
            (end, (self.values[j], self.rates[j])),
        ]
    }

    /// The direction of piece `i`: the order of the values at its ends, Equal where it is flat.
    fn direction(&self, i: usize) -> Ordering {
        let j = (i + 1) % self.stops.len();
        compare_exact(
            self.values[j],
            self.values[i],
            "values of the signed distance at the ends of a piece on which it is monotone: their order is the \
             direction of the piece",
        )
    }

    /// True if stop `i` is an extremum of the signed distance: the nearest pieces before and after it that are not
    /// flat run in opposite directions. Every stop of a flat run between them is one (two stops a rounding apart, the
    /// same root of two critical polynomials, give equal values or a flat piece); the points found there are one by
    /// their place. The ends of a line are none.
    fn is_extremum(&self, i: usize) -> bool {
        let n = self.stops.len();
        if !self.cyclic && (i == 0 || i + 1 == n) || n < 2 {
            return false;
        }
        let pieces = self.len();
        let before = (1..=pieces)
            .map(|k| (i + n - k) % n)
            .take_while(|&j| self.cyclic || j < i)
            .map(|j| self.direction(j))
            .find(|d| *d != Ordering::Equal);
        let after = (0..pieces)
            .map(|k| (i + k) % n)
            .take_while(|&j| self.cyclic || j + 1 < n)
            .map(|j| self.direction(j))
            .find(|d| *d != Ordering::Equal);
        matches!((before, after), (Some(b), Some(a)) if a != b)
    }

    /// True if the value at stop `i` lies within the tolerance.
    fn within(&self, i: usize, tol: f64) -> bool {
        classify(self.values[i], tol) == Comparison::Within
    }
}

impl Job<'_> {
    /// The closed form of a line or a conic against an analytic surface with a signed distance, see the module; empty
    /// for every other pair (a spindle torus, a curve of another type), which the general way decides, and where the job
    /// leaves the general position to its caller ([`closed_form`](super::closed_form)).
    ///
    /// # Errors
    /// [`IntersectionError::NotConverged`] if a root search fails; those of [`Job::fitted`] for a section.
    ///
    /// # Cost
    /// The sign changes of up to two critical polynomials (for a circle of degree up to 4, a polynomial of degree 8 in
    /// the half angle on each of two charts, [`TrigPolynomial::sign_changes`]), one signed distance per stop (at most 12
    /// on a circle), a root search per piece in which the sign changes, and a projection per point found; for a section
    /// the fit. No sampling.
    pub(super) fn monotone(&self) -> Closed {
        if !self.general_position {
            return None;
        }
        let implicit = self.surface.implicit()?;
        let pieces = self.pieces(implicit)?;
        self.monotone_over(implicit, &pieces)
    }

    /// The pieces of the signed distance of `implicit` along the curve, see the module; empty for a curve that is no
    /// line or conic.
    fn pieces(&self, implicit: Implicit<'_>) -> Option<Pieces> {
        let frame = frame_of(implicit);
        let (stops, cyclic) = match self.curve {
            Curve::Line(line) => {
                // Widened by the tolerance (the parameter of a line is its length), so that a zero at an end lies
                // inside a piece.
                let (lo, hi) = (self.t0 - self.tol, self.t1 + self.tol);
                let o = frame.local(line.origin());
                let d = frame.local_vector(line.direction());
                let along = |k: usize| Polynomial::new(&[o.component(k), d.component(k)], lo, hi);
                let inner = stops(critical(implicit, [along(0), along(1), along(2)]));
                let mut all = vec![lo];
                all.extend(inner.into_iter().filter(|&t| {
                    compare_exact(
                        t,
                        lo,
                        "a root of a polynomial over [lo, hi], whose ends are stops already",
                    ) == Ordering::Greater
                        && compare_exact(
                            t,
                            hi,
                            "a root of a polynomial over [lo, hi], whose ends are stops already",
                        ) == Ordering::Less
                }));
                all.push(hi);
                (all, false)
            }
            Curve::Circle(_) | Curve::Ellipse(_) => {
                let (centre, a, b) = conic_axes(self.curve);
                let (c, a, b) = (frame.local(centre), frame.local_vector(a), frame.local_vector(b));
                let along = |k: usize| TrigPolynomial::sinusoid(c.component(k), a.component(k), b.component(k));
                let mut found = stops(critical(implicit, [along(0), along(1), along(2)]));
                // Without a root the signed distance is constant: one stop and one piece round the whole period.
                if found.is_empty() {
                    found.push(0.0);
                }
                (found, true)
            }
            Curve::Nurbs(_) | Curve::Surface(_) => return None,
        };
        let (values, rates) = stops.iter().map(|&t| self.signed(implicit, t)).unzip();
        Some(Pieces {
            stops,
            values,
            rates,
            cyclic,
        })
    }

    /// The signed distance of `implicit` at the point at t and its rate along the curve, ∇d · C′.
    fn signed(&self, implicit: Implicit<'_>, t: f64) -> (f64, f64) {
        let d = self.curve.derivatives(t, 1);
        let (value, gradient) = implicit.signed_distance(d.at(0));
        (value, gradient.dot(d.at(1)))
    }

    /// The points and the section from the pieces, see the module.
    fn monotone_over(&self, implicit: Implicit<'_>, pieces: &Pieces) -> Closed {
        let ends = [self.t0, self.t1].map(|t| (t, self.signed(implicit, t).0));
        if let Some(largest) = self.within_over_range(pieces, ends) {
            return Some(
                self.fitted(self.t0, self.t1, largest)
                    .map(|section| self.finish(Vec::new(), vec![section])),
            );
        }
        let n = pieces.stops.len();
        let shallow: Vec<bool> = (0..n)
            .map(|i| pieces.is_extremum(i) && pieces.within(i, self.tol))
            .collect();
        // Every candidate with its parameter: touches at the shallow extremes, crossings at the zeros of the pieces
        // beside no shallow extremum, and stops exactly on the surface where d does not turn. An end of the range
        // within the tolerance is decided with every closed form ([`Job::with_ends`]).
        let mut found: Vec<(f64, Contact)> = Vec::new();
        for (i, (&t, &value)) in pieces.stops.iter().zip(&pieces.values).enumerate() {
            if shallow[i] {
                found.push((t, Contact::Tangential));
            } else if Roots::sign(value) == Ordering::Equal && !pieces.is_extremum(i) {
                found.push((t, Contact::Transversal));
            }
        }
        for i in 0..pieces.len() {
            let [a, b] = pieces.piece(i);
            if shallow[i] || shallow[(i + 1) % n] || !Roots::brackets(a.1.0, b.1.0) {
                continue;
            }
            match Roots::find_in_from(|t| self.signed(implicit, t), a, b, PROJECTION_TARGET) {
                Ok(t) => found.push((t, Contact::Transversal)),
                Err(_) => return Some(Err(IntersectionError::NotConverged(self.curve.eval(a.0)))),
            }
        }
        let points = self.joined(pieces, found);
        Some(Ok(self.finish(points, Vec::new())))
    }

    /// The result `x` of a closed form with the ends of the range decided by the rule of the band
    /// ([`pm_numerics::Band`]): an end where the curve ends within the tolerance of the surface bounds a part of the
    /// band. That part is a crossing at the zero of the signed distance d where d changes its sign over it, a touch or
    /// a lying part where it holds an extremum of d, a lying part where it covers the whole range, and otherwise (d
    /// monotone over it and of one sign) a crossing at the end. The closed forms give the zeros, the extremes and the
    /// lying parts in the range; this adds the crossing at an end of the last kind where `x` holds nothing in its part,
    /// so that the zero of d beyond the end, by less than the part reaches or by a rounding, is that end. A value of d
    /// at the end within the accuracy of the band ([`PROJECTION_TARGET`]) is a zero there, whichever its sign: the
    /// crossing is the end. An end within the tolerance of a point of `x` or of an end of one of its sections keeps
    /// what `x` holds there, as points within the tolerance of each other are one ([`Job::finish`]). For a line or a
    /// conic over a range that covers no period against a surface with a signed distance, the pairs whose general way
    /// is the band; every other pair keeps `x`, as its general way, the probes, does.
    ///
    /// # Cost
    /// One signed distance per end; where an end lies within the tolerance and `x` holds nothing within the tolerance
    /// of it, the pieces of the curve ([`Job::pieces`]) and a signed distance at the other end, and a projection per
    /// point added.
    pub(super) fn with_ends(&self, x: CurveSurfaceIntersection) -> CurveSurfaceIntersection {
        let Some(implicit) = self.surface.implicit() else {
            return x;
        };
        if self.curve.period().is_some_and(|p| covers_period(self.t0, self.t1, p)) {
            return x;
        }
        let mut pieces: Option<Option<Pieces>> = None;
        let mut added: Vec<CurveSurfacePoint> = Vec::new();
        for from_start in [true, false] {
            let end = if from_start { self.t0 } else { self.t1 };
            let value = self.signed(implicit, end).0;
            match classify(value, self.tol) {
                Comparison::Within => {}
                Comparison::Less | Comparison::Greater => continue,
            }
            let at = self.curve.eval(end);
            let held = x
                .points
                .iter()
                .map(|p| p.position)
                .chain(
                    x.sections
                        .iter()
                        .flat_map(|s| [self.curve.eval(s.t0), self.curve.eval(s.t1)]),
                )
                .any(|q| q.coincides(at, self.tol));
            if held {
                continue;
            }
            let Some(pieces) = pieces.get_or_insert_with(|| self.pieces(implicit)) else {
                return x;
            };
            if self.crossing_at_end(implicit, pieces, (from_start, value), &x)
                && let Some(point) = self.located(end, Contact::Transversal)
            {
                added.push(point);
            }
        }
        if added.is_empty() {
            return x;
        }
        let mut points = x.points;
        points.extend(added);
        self.finish(points, x.sections)
    }

    /// Whether the part of the band that the end of the range bounds (the start where `from_start`), where d has the
    /// value `value` within the tolerance, is a crossing at that end that `x` does not hold, see [`Job::with_ends`].
    /// The part runs from the end over the stops in the range within the tolerance up to the first stop beyond it, or
    /// up to the other end of the range; d is monotone between two stops, so it is monotone over the part where no
    /// stop in it is an extremum, and leaves the band towards the side of that first stop (or of the other end). It
    /// holds a point or an end of a section of `x` where d stays within the tolerance at every stop from there to the
    /// end.
    fn crossing_at_end(
        &self,
        implicit: Implicit<'_>,
        pieces: &Pieces,
        (from_start, value): (bool, f64),
        x: &CurveSurfaceIntersection,
    ) -> bool {
        let period = self.curve.period();
        let mut inside: Vec<(f64, usize)> = pieces
            .stops
            .iter()
            .enumerate()
            .filter_map(|(i, &s)| representative_in(s, self.t0, self.t1, period).map(|t| (t, i)))
            .collect();
        inside.sort_by(|a, b| {
            compare_exact(
                a.0,
                b.0,
                "representatives of stops in one range, sorted exactly: a tolerance would not be transitive",
            )
        });
        let (end, other) = if from_start {
            (self.t0, self.t1)
        } else {
            inside.reverse();
            (self.t1, self.t0)
        };
        let mut beyond = None;
        for &(_, i) in &inside {
            match classify(pieces.values[i], self.tol) {
                Comparison::Within if pieces.is_extremum(i) => return false,
                Comparison::Within => {}
                side @ (Comparison::Less | Comparison::Greater) => {
                    beyond = Some(side);
                    break;
                }
            }
        }
        let side = match beyond {
            Some(side) => side,
            None => match classify(self.signed(implicit, other).0, self.tol) {
                // The whole range lies in the band: a lying part, which the closed forms give.
                Comparison::Within => return false,
                side @ (Comparison::Less | Comparison::Greater) => side,
            },
        };
        // d at the end towards the side where it leaves the band: below it by more than the accuracy, d changes its
        // sign over the part, and the zero in the range is the crossing of the closed form.
        let toward = match side {
            Comparison::Greater => value,
            Comparison::Less | Comparison::Within => -value,
        };
        match classify(toward, PROJECTION_TARGET) {
            Comparison::Less => return false,
            Comparison::Within | Comparison::Greater => {}
        }
        let stays_within = |t: f64| {
            let (lo, hi) = if from_start { (end, t) } else { (t, end) };
            inside.iter().all(|&(s, i)| {
                let between = compare_exact(s, lo, "a representative of a stop against a place of the range")
                    != Ordering::Less
                    && compare_exact(s, hi, "a representative of a stop against a place of the range")
                        != Ordering::Greater;
                !between || pieces.within(i, self.tol)
            })
        };
        !x.points
            .iter()
            .map(|p| p.t)
            .chain(x.sections.iter().flat_map(|s| [s.t0, s.t1]))
            .any(stays_within)
    }

    /// The largest absolute signed distance over the range if it stays within the tolerance there: at the ends of
    /// the range (`ends`, each with its value) and at every stop in it, where the monotone pieces have their extremes.
    /// Empty if it leaves it.
    fn within_over_range(&self, pieces: &Pieces, ends: [(f64, f64); 2]) -> Option<f64> {
        let period = self.curve.period();
        let inside = pieces
            .stops
            .iter()
            .zip(&pieces.values)
            .filter(|(t, _)| representative_in(**t, self.t0, self.t1, period).is_some())
            .map(|(_, v)| *v);
        let values: Vec<f64> = inside.chain(ends.map(|(_, v)| v)).collect();
        values
            .iter()
            .all(|&v| classify(v, self.tol) == Comparison::Within)
            .then(|| {
                largest_exact(
                    values.iter().map(|v| v.abs()),
                    0.0,
                    "distances at the ends and the stops of the range, the largest of which bounds the curve there",
                )
            })
    }

    /// The candidates `found` as points of the range with their feet in the parameter range of the face: candidates
    /// within the tolerance of each other one (a touch if one is), then those between which the curve stays within
    /// the tolerance (every stop between them within it) joined into one touch in the middle of their chain, as
    /// [`Job::join_shallow`] joins them with samples.
    fn joined(&self, pieces: &Pieces, mut found: Vec<(f64, Contact)>) -> Vec<CurveSurfacePoint> {
        // On a cycle the order starts at a stop beyond the tolerance (one exists, otherwise the whole curve lies
        // within it), so that no chain runs across the start.
        let start = if pieces.cyclic {
            (0..pieces.stops.len())
                .find(|&i| !pieces.within(i, self.tol))
                .map_or(0.0, |i| pieces.stops[i])
        } else {
            f64::NEG_INFINITY
        };
        let unrolled = |t: f64| {
            let before = compare_exact(
                t,
                start,
                "a parameter against the start of the order, both in one period",
            ) == Ordering::Less;
            if pieces.cyclic && before { t + TAU } else { t }
        };
        for f in &mut found {
            f.0 = unrolled(f.0);
        }
        found.sort_by(|x, y| {
            compare_exact(
                x.0,
                y.0,
                "parameters of candidates, sorted exactly: a tolerance would not be transitive",
            )
        });
        let stays_within = |a: f64, b: f64| {
            pieces.stops.iter().enumerate().all(|(i, &s)| {
                let s = unrolled(s);
                let between = compare_exact(s, a, "a stop against the ends of a gap, all of one unrolled period")
                    == Ordering::Greater
                    && compare_exact(s, b, "a stop against the ends of a gap, all of one unrolled period")
                        == Ordering::Less;
                !between || pieces.within(i, self.tol)
            })
        };
        let mut distinct: Vec<(f64, Contact)> = Vec::with_capacity(found.len());
        for (t, contact) in found {
            match distinct.last_mut() {
                Some(last) if self.curve.eval(last.0).coincides(self.curve.eval(t), self.tol) => {
                    if contact == Contact::Tangential {
                        last.1 = contact;
                    }
                }
                _ => distinct.push((t, contact)),
            }
        }
        let mut chains: Vec<(f64, f64, Contact)> = Vec::new();
        for (t, contact) in distinct {
            match chains.last_mut() {
                Some(last) if stays_within(last.1, t) => {
                    last.1 = t;
                    last.2 = Contact::Tangential;
                }
                _ => chains.push((t, t, contact)),
            }
        }
        chains
            .into_iter()
            .filter_map(|(a, b, contact)| self.located((a + b) / 2.0, contact))
            .collect()
    }
}

/// The centre of a conic and the vectors of cos t and sin t in its parametrization: c + a · cos t + b · sin t.
///
/// # Preconditions
/// `curve` is a circle or an ellipse.
fn conic_axes(curve: &Curve) -> (Vec3, Vec3, Vec3) {
    match curve {
        Curve::Circle(c) => {
            let f = c.frame();
            (f.origin(), f.x() * c.radius(), f.y() * c.radius())
        }
        Curve::Ellipse(e) => {
            let f = e.frame();
            (f.origin(), f.x() * e.major(), f.y() * e.minor())
        }
        Curve::Line(_) | Curve::Nurbs(_) | Curve::Surface(_) => {
            unreachable!("only a conic has axes")
        }
    }
}
