//! The search for start points of a pair in which one side enters by its signed distance d, the implicit way (see the
//! deviations of the module above): only the other side P is subdivided, and the start points are the zeros of
//! f = d ∘ S_P along the rims of the leaves of P, isolated by a Lipschitz constant.

use pm_geometry::{Curve, CurveEval, GuidePoint, Implicit, NormalCone, Side, Surface, SurfaceEval};
use pm_numerics::{
    Box2, Box3, Enclosure, Isolated, Lipschitz, MIN_FEATURE_FACTOR, Roots, SolveError, Vec2, parameter_resolution_at,
};

use super::{Ball, Candidate, Rim, SUBDIVISION_MAX_PAIRS, Search, Strip, halves, rims_on, swapped};
use crate::surface_surface::Raw;
use crate::{IntersectionError, PROJECTION_TARGET, surface_distance};

/// A Lipschitz constant in space of the signed distance of an implicit side: a distance from a set changes by at most
/// as much as the point moves (the triangle inequality), and the closed form of the cone, which is a distance only
/// near its half, has a unit gradient wherever it is smooth. Mathematics; depends on nothing else.
const DISTANCE_LIPSCHITZ: f64 = 1.0;

impl Search<'_> {
    /// The start points of the implicit way with the side `implicit`, the candidates for singular points from its
    /// suspicious leaves, and the touches along rims to `touches`, see the module. A list of pieces of the other side
    /// P starts with its parameter range; per piece, in the order of the list:
    ///
    /// - it falls away where its box, grown by the tolerance, misses the space of the region, or where the box lies
    ///   farther than the tolerance from the implicit surface over its range: D(centre) > h + tol, with D the distance
    ///   from that part of the surface (its projection in closed form) and h half the diagonal of the box
    ///   ([`Lipschitz::excludes`] with [`DISTANCE_LIPSCHITZ`]), since every point within the tolerance of the box lies
    ///   within h + tol of its centre; or where d stays beyond the tolerance by its first order along the gradients
    ///   over the box ([`Search::beyond_tolerance`]). These replace the overlap of the boxes of the general way and
    ///   its parting along tangents and normals ([`Search::parted`]).
    /// - It falls away where its box lies in one of `strips` or in one of the balls of `balls`: every point at which P
    ///   meets the implicit surface over the piece lies in the box, and in a strip the surfaces meet only on its known
    ///   curve, in a ball only along the half branches of its crossing, which the crossing traces itself (see [`Strip`],
    ///   [`Ball`]). The box of P alone decides, because the implicit side has no piece.
    /// - It is a leaf where its normal cone is separated from the cone of the gradients of d over its box
    ///   ([`Implicit::gradient_cone`]). ∇f = (∇d · S_u, ∇d · S_v) vanishes exactly where the normal of P is parallel to
    ///   the gradient of d at its point, so f has no critical point over a leaf: no closed branch, which would enclose
    ///   an extremum of f, and no singular point, where ∇f = 0 on f = 0; every branch over the leaf crosses its rim.
    ///   This is the guarantee of Sederberg and Meyers with the gradients of d over the box as the normal cone of the
    ///   other side.
    /// - It is a suspicious leaf where its box is below the minimum size: its candidate as in the general way
    ///   ([`Search::suspicious`]), from the centre of its box and the foot of that on the implicit side.
    /// - Otherwise it is halved ([`halves`]), both halves at the end of the list; at most [`SUBDIVISION_MAX_PAIRS`]
    ///   pieces.
    ///
    /// Then the rims of the leaves are searched per line ([`Search::isolated_starts`]), and the bounds of the range of
    /// the implicit side where leaves reach them ([`Search::range_starts`]).
    ///
    /// # Errors
    /// [`IntersectionError::NotConverged`] beyond [`SUBDIVISION_MAX_PAIRS`] pieces, and where a root along a rim is
    /// not found; those of the general intersection of a line ([`Search::line_starts`]).
    ///
    /// # Cost
    /// Per piece a box and a projection onto the implicit side in closed form, for those near it a signed distance,
    /// two cones and an extent; about log₂(size / piece)
    /// levels in one parameter plane where the general way takes 2 · log₂ in two. Then per line of rims the isolation
    /// of its intervals, and at most four general intersections for the bounds of the implicit range.
    pub(super) fn implicit_start_points(
        &self,
        implicit: Side,
        strips: &[Strip],
        balls: &[(GuidePoint, Ball)],
        touches: &mut Vec<Raw>,
    ) -> Result<(Vec<GuidePoint>, Vec<Candidate>), IntersectionError> {
        let side = implicit.other();
        let surface = self.pair.surface(side);
        let distance = self
            .pair
            .surface(implicit)
            .implicit()
            .expect("the implicit side of a search has a signed distance");
        let min_size = MIN_FEATURE_FACTOR * self.tol;
        let mut pieces = vec![self.uv(side)];
        let mut rims: Vec<Rim> = Vec::new();
        // The leaves and the suspicious leaves with their boxes: where P comes near the implicit surface.
        let mut near: Vec<(Box2, Box3)> = Vec::new();
        let mut candidates = Vec::new();
        let mut next = 0;
        while next < pieces.len() {
            let piece = pieces[next];
            next += 1;
            pm_trace::Trace::count(pm_trace::Counter::SubdivisionPairs, 1);
            let space = surface.bounding_box(piece);
            let half = space.diagonal() / 2.0;
            let centre = space.center();
            let from_range = surface_distance::project(self.pair.surface(implicit), centre, self.uv(implicit)).1;
            if !space.expanded(self.tol).intersects(&self.region.space)
                || Lipschitz::excludes(from_range, DISTANCE_LIPSCHITZ, half + self.tol)
            {
                continue;
            }
            let at_centre = distance.signed_distance(centre).0;
            let gradients = distance.gradient_cone(&space);
            if self.beyond_tolerance(surface, piece, &space, at_centre, &gradients) {
                continue;
            }
            if strips.iter().any(|s| s.holds(&space)) || balls.iter().any(|(_, ball)| ball.holds(&space)) {
                continue;
            }
            if surface.normal_cone(piece).is_separated(&gradients) {
                rims.extend(rims_on(side, piece, self.uv(implicit)));
                near.push((piece, space));
                continue;
            }
            if space.diagonal() < min_size {
                let foot = surface_distance::project(self.pair.surface(implicit), centre, self.uv(implicit)).0;
                let start = GuidePoint {
                    position: centre,
                    uv_a: piece.center(),
                    uv_b: foot,
                };
                candidates.extend(self.suspicious(if side == Side::A { start } else { swapped(start) }));
                near.push((piece, space));
                continue;
            }
            if pieces.len() + 2 > SUBDIVISION_MAX_PAIRS {
                return Err(IntersectionError::NotConverged(space.center()));
            }
            let (x, y) = halves(surface, piece);
            pieces.push(x);
            pieces.push(y);
        }
        rims.sort_by(|x, y| x.line.key().cmp(&y.line.key()).then(x.t0.total_cmp(&y.t0)));
        let mut starts = Vec::new();
        for group in rims.chunk_by(|x, y| x.line.key() == y.line.key()) {
            self.isolated_starts(distance, group, &mut starts, touches)?;
        }
        self.range_starts(implicit, &near, &mut starts, touches)?;
        Ok((starts, candidates))
    }

    /// True if the signed distance d stays beyond the tolerance over the piece `piece` of P (with its box `space`, d
    /// at the centre of the box `at_centre`, and the cone `gradients` of the gradients of d over the box, axis g and
    /// half angle γ): d(p) − d(c) = ∫ ∇d · (p − c) along the segment from the centre c to p, which lies in the box,
    /// and ∇d differs from g by at most the chord 2 · sin(γ / 2) ≤ γ there, so d(p) lies within γ · h (h half the
    /// diagonal of the box) of d(c) + g · (p − c), whose range over the piece is its extent along g
    /// ([`SurfaceEval::extent_along`]). False where the cone makes no statement.
    ///
    /// Decision: besides the distance at the centre less half the diagonal, not instead of it. Two surfaces side by
    /// side, with parallel normals a little farther apart than the tolerance (a swept circle along the crescent it
    /// touches), part by the distance at the centre only for pieces smaller than their gap, which along the whole
    /// curve where they come near costs more pieces than [`SUBDIVISION_MAX_PAIRS`]; along the gradient a flat piece
    /// is thin long before, as the general way parts its pairs along their normals. Rejected: that test of the
    /// general way on the boxes of both sides, where the implicit side has no piece.
    ///
    /// # Cost
    /// The extent of the piece along one direction, as much as its box.
    fn beyond_tolerance(
        &self,
        surface: &Surface,
        piece: Box2,
        space: &Box3,
        at_centre: f64,
        gradients: &NormalCone,
    ) -> bool {
        if gradients.is_all() {
            return false;
        }
        let g = gradients.axis();
        let (lo, hi) = surface.extent_along(piece, g);
        let base = g.dot(space.center());
        let slack = gradients.half_angle() * space.diagonal() / 2.0;
        at_centre + (hi - base) + slack < -self.tol || at_centre + (lo - base) - slack > self.tol
    }

    /// The start points on the rims `rims` of leaves of P, which lie on one parameter line C of P, ascending: the
    /// intervals of the rims merged (a rim that two leaves share, or that continues along the line, is searched
    /// once), and over each interval the zeros of f(t) = d(C(t)) isolated by [`Lipschitz::isolate`], with the bound of
    /// the speed of C over the interval as the Lipschitz constant (d is 1-Lipschitz in space). A root is a start point
    /// ([`Search::push_start`]); a place where f may touch zero gives those of [`touch_crossings`].
    ///
    /// The leaves of the isolation are at most the minimum size long in space: their width in t is the minimum size
    /// over the bound of the speed. Decision: from that bound, not from the lengths of a unit step of the surface
    /// ([`SurfaceEval::parameter_scales`], sampled, not a bound) or from its spans (no relation to space); two zeros
    /// closer than that within one leaf are a cut below the minimum size, which [`touch_crossings`] still finds where
    /// f changes its sign twice.
    ///
    /// The general way of the line ([`Search::line_starts`]) instead: for the whole line where it may lie on the
    /// implicit surface (f within the tolerance at both ends of the range of P along it and at its middle), because
    /// only a section, which the general way decides over the whole line, yields a touch along the rim; and for an
    /// interval over which the speed of C has no finite bound, or over which the leaves would fall below the
    /// parameter resolution.
    ///
    /// # Preconditions
    /// `rims` is not empty, lies on one line of P, and is sorted by its start.
    ///
    /// # Errors
    /// [`IntersectionError::NotConverged`] where the refinement of a root fails; those of [`Search::line_starts`].
    ///
    /// # Cost
    /// Per interval the evaluations of the isolation, about log₂(length / minimum size) per zero; a projection onto
    /// the implicit side per start point.
    fn isolated_starts(
        &self,
        distance: Implicit<'_>,
        rims: &[Rim],
        starts: &mut Vec<GuidePoint>,
        touches: &mut Vec<Raw>,
    ) -> Result<(), IntersectionError> {
        let line = rims[0].line;
        let Some(curve) = self.pair.surface(line.side).parameter_line(line.axis, line.at) else {
            return Ok(());
        };
        let own = self.uv(line.side);
        let axis = line.axis.index();
        let (t0, t1) = (own.min.component(axis), own.max.component(axis));
        let f = |t: f64| {
            let d = curve.derivatives(t, 1);
            let (value, gradient) = distance.signed_distance(d.at(0));
            (value, gradient.dot(d.at(1)))
        };
        if [t0, (t0 + t1) / 2.0, t1].iter().all(|&t| f(t).0.abs() <= self.tol) {
            return self.line_starts(line, rims, self.uv(line.side.other()), starts, touches);
        }
        let bend = |t: f64| {
            let d = curve.derivatives(t, 2);
            distance.signed_distance(d.at(0)).1.dot(d.at(2))
        };
        let min_size = MIN_FEATURE_FACTOR * self.tol;
        let mut general: Vec<Rim> = Vec::new();
        for (lo, hi) in merged(rims) {
            let bound = curve.derivative_bound(lo, hi).filter(|b| b.is_finite());
            let width = bound.map(|b| min_size / b);
            let (Some(constant), Some(width)) = (bound, width) else {
                general.push(Rim {
                    t0: lo,
                    t1: hi,
                    ..rims[0]
                });
                continue;
            };
            if lo >= hi || width <= parameter_resolution_at(lo.abs().max(hi.abs())) {
                general.push(Rim {
                    t0: lo,
                    t1: hi,
                    ..rims[0]
                });
                continue;
            }
            let failed = |_| IntersectionError::NotConverged(curve.eval(lo));
            let mut points = Vec::new();
            for place in Lipschitz::isolate(f, lo, hi, constant, width, PROJECTION_TARGET).map_err(failed)? {
                match place {
                    Isolated::Root { t, .. } => points.push(t),
                    Isolated::Touch(e) => points.extend(touch_crossings(f, bend, &e).map_err(failed)?),
                }
            }
            for t in joined(&points, f, bend, self.tol).map_err(failed)? {
                self.push_start(&curve, rims[0], t, starts);
            }
        }
        if !general.is_empty() {
            self.line_starts(line, &general, self.uv(line.side.other()), starts, touches)?;
        }
        Ok(())
    }

    /// The point at t of the rim line `curve` of `rim` as a start point: its parameters on P from the line, those on
    /// the implicit side from its foot there over the range of the region, if that foot lies within the tolerance (and
    /// the target of the refinement) of the point. That is the test that the point lies in the range of the implicit
    /// side, as [`Search::line_starts`] keeps only the points whose foot lies in the range of the other surface; the
    /// test against the piece of the other side in the leaf, which the general way also makes, falls away, because the
    /// implicit side has no piece.
    ///
    /// # Cost
    /// An evaluation of the line and a projection onto the implicit side, in closed form.
    fn push_start(&self, curve: &Curve, rim: Rim, t: f64, starts: &mut Vec<GuidePoint>) {
        let line = rim.line;
        let position = curve.eval(t);
        let implicit = self.pair.surface(line.side.other());
        let (foot, apart) = surface_distance::project(implicit, position, self.uv(line.side.other()));
        if apart > self.tol + PROJECTION_TARGET {
            return;
        }
        let own = Vec2::ZERO
            .with_component(line.axis.index(), t)
            .with_component(line.axis.other().index(), line.at);
        let start = GuidePoint {
            position,
            uv_a: own,
            uv_b: foot,
        };
        starts.push(if line.side == Side::A { start } else { swapped(start) });
    }

    /// The start points where branches cross the bounds of the range of the implicit side: its parameter lines there
    /// ([`Search::range_rims`]), each intersected the general way ([`Search::line_starts`]) with P over the smallest
    /// range that holds the pieces of the leaves `near` (pieces with their boxes) whose boxes it comes within the
    /// tolerance of; none where it comes near no leaf. Every point where a branch crosses the bound lies in a leaf.
    ///
    /// Decision: the bounds of the implicit range, though the implicit side has no pieces. Over a leaf of P the zeros
    /// of f are the intersection with the whole implicit surface; a branch that enters its range and leaves it again
    /// within one leaf crosses the rims of the leaf only outside that range, where its points fall away
    /// ([`Search::push_start`]): a plane face small against a sheet of P that it cuts. The general way finds such a
    /// branch on the rims of the pieces of the implicit side at its bounds. Rejected: relying on the points of the
    /// hints, which a caller may not give; keeping start points outside the range, from which nothing is traced
    /// (see [`Search::within_ranges`]).
    ///
    /// # Errors
    /// Those of [`Search::line_starts`].
    ///
    /// # Cost
    /// At most four general intersections of a line of the implicit side with P, each over the leaves near it only, so
    /// that it probes only near them.
    fn range_starts(
        &self,
        implicit: Side,
        near: &[(Box2, Box3)],
        starts: &mut Vec<GuidePoint>,
        touches: &mut Vec<Raw>,
    ) -> Result<(), IntersectionError> {
        let range = self.uv(implicit);
        let surface = self.pair.surface(implicit);
        for line in self.range_rims(implicit) {
            let axis = line.axis.index();
            let (t0, t1) = (range.min.component(axis), range.max.component(axis));
            let Some(curve) = surface.parameter_line(line.axis, line.at) else {
                continue;
            };
            let reach = curve.bounding_box(t0, t1).expanded(self.tol);
            let against = near
                .iter()
                .filter(|(_, b)| b.intersects(&reach))
                .fold(Box2::empty(), |all, (piece, _)| all.union(piece));
            if !against.is_empty() {
                let rim = Rim {
                    line,
                    t0,
                    t1,
                    other: against,
                };
                self.line_starts(line, &[rim], against, starts, touches)?;
            }
        }
        Ok(())
    }
}

/// The intervals of `rims`, sorted by their start, with those that overlap or meet merged.
fn merged(rims: &[Rim]) -> Vec<(f64, f64)> {
    let mut out: Vec<(f64, f64)> = Vec::new();
    for r in rims {
        match out.last_mut() {
            Some(last) if r.t0 <= last.1 => last.1 = last.1.max(r.t1),
            _ => out.push((r.t0, r.t1)),
        }
    }
    out
}

/// The points `points` (ascending parameters) with those between which f stays within `tol` joined into one in the
/// middle of their chain, as the general way of a curve against a surface joins a cut shallower than the tolerance
/// into one touch: the curve passes the surface there within the tolerance, and the start point belongs to the
/// touch, not to two piercings. Between two neighbours f is checked at its extremum (the root of the slope, refined
/// with `bend`, where the slope changes sign between them; otherwise at their middle).
///
/// # Errors
/// [`SolveError::NotConverged`] if a refinement fails (see [`Roots::find_in`]).
///
/// # Cost
/// Two evaluations of f per pair of neighbours, and the refinement of the extremum between them.
fn joined(
    points: &[f64],
    f: impl Fn(f64) -> (f64, f64),
    bend: impl Fn(f64) -> f64,
    tol: f64,
) -> Result<Vec<f64>, SolveError> {
    let within = |a: f64, b: f64| -> Result<bool, SolveError> {
        if a >= b {
            return Ok(true);
        }
        let (sa, sb) = (f(a).1, f(b).1);
        let m = if sa != 0.0 && sb != 0.0 && (sa < 0.0) != (sb < 0.0) {
            Roots::find_in(|t| (f(t).1, bend(t)), a, b, 0.0)?
        } else {
            (a + b) / 2.0
        };
        Ok(f(m).0.abs() <= tol)
    };
    let mut out = Vec::with_capacity(points.len());
    let mut chain: Option<(f64, f64)> = None;
    for &t in points {
        chain = match chain {
            Some((first, last)) if within(last, t)? => Some((first, t)),
            Some((first, last)) => {
                out.push((first + last) / 2.0);
                Some((t, t))
            }
            None => Some((t, t)),
        };
    }
    out.extend(chain.map(|(first, last)| (first + last) / 2.0));
    Ok(out)
}

/// The crossings at a place where f may vanish without a change of sign (an [`Isolated::Touch`] over the enclosure
/// `e`; `f` returns value and slope, `bend` the slope of the slope or an approximation of it): where the slope changes
/// sign over e and the extremum m of f there (refined as a root of the slope) lies beyond zero (of the other sign than
/// f at the start of e), the two roots beside it, which the isolation joined into one place because they lie within
/// half a leaf; and an end of e where f vanishes within [`PROJECTION_TARGET`] (a root on the end, which the
/// isolation counts as a touch where f is 0 there and of one sign beside it). Otherwise none.
///
/// Decision: no start point where f only comes near zero, unlike the general way of a curve against a surface, which
/// reports a touch within the tolerance as a point. A branch that touches a rim of a leaf without crossing it lies on
/// one side of it there, in a leaf over which every branch crosses the rim (see [`Search::implicit_start_points`]):
/// it is found where it crosses. A start at the touch only adds a seed where the surfaces meet at a small angle, from
/// which a branch is traced that grazes the rim of a range (a cone touching a torus at the rim of both faces gave a
/// branch 3·10⁻⁵ long). Rejected: the touch points of the general way, for the same results on the same rims.
///
/// # Preconditions
/// e.t0 < e.t1; f is finite on e.
///
/// # Errors
/// [`SolveError::NotConverged`] if a refinement fails (see [`Roots::find_in`]).
///
/// # Cost
/// Two evaluations of f at the ends, and the refinements of the extremum and of up to two roots.
fn touch_crossings(
    f: impl Fn(f64) -> (f64, f64),
    bend: impl Fn(f64) -> f64,
    e: &Enclosure,
) -> Result<Vec<f64>, SolveError> {
    let ((v0, s0), (v1, s1)) = (f(e.t0), f(e.t1));
    if s0 != 0.0 && s1 != 0.0 && (s0 < 0.0) != (s1 < 0.0) {
        let m = Roots::find_in(|t| (f(t).1, bend(t)), e.t0, e.t1, 0.0)?;
        let vm = f(m).0;
        if vm != 0.0 && (vm < 0.0) != (v0 < 0.0) {
            let mut roots = Vec::with_capacity(2);
            for (lo, hi) in [(e.t0, m), (m, e.t1)] {
                if lo < hi {
                    roots.push(Roots::find_in(&f, lo, hi, PROJECTION_TARGET)?);
                }
            }
            return Ok(roots);
        }
    }
    let (t, v) = if v0.abs() <= v1.abs() { (e.t0, v0) } else { (e.t1, v1) };
    Ok(if v.abs() <= PROJECTION_TARGET {
        vec![t]
    } else {
        Vec::new()
    })
}

#[cfg(test)]
mod tests {
    use pm_geometry::ParameterAxis;

    use super::*;
    use crate::surface_traced::RimLine;

    /// The parabola (t − at)² + lift with its slope, and its bend, the constant 2.
    fn parabola(at: f64, lift: f64) -> (impl Fn(f64) -> (f64, f64), impl Fn(f64) -> f64) {
        (move |t: f64| ((t - at) * (t - at) + lift, 2.0 * (t - at)), |_: f64| 2.0)
    }

    /// The enclosure [t0, t1] of `f` with its values at the ends.
    fn enclosure(f: &impl Fn(f64) -> (f64, f64), t0: f64, t1: f64) -> Enclosure {
        Enclosure {
            t0,
            t1,
            f0: f(t0).0,
            f1: f(t1).0,
        }
    }

    #[test]
    fn the_intervals_of_rims_on_one_line_are_merged_where_they_meet() {
        let line = RimLine {
            side: Side::A,
            axis: ParameterAxis::U,
            at: 0.5,
        };
        let rim = |t0: f64, t1: f64| Rim {
            line,
            t0,
            t1,
            other: Box2::new(Vec2::ZERO, Vec2::new(1.0, 1.0)),
        };
        let rims = [rim(0.0, 0.25), rim(0.25, 0.5), rim(0.3, 0.4), rim(0.75, 1.0)];
        assert_eq!(merged(&rims), vec![(0.0, 0.5), (0.75, 1.0)]);
    }

    #[test]
    fn a_place_that_dips_beyond_zero_gives_both_crossings_and_one_that_only_comes_near_none() {
        let (f, bend) = parabola(0.5, -1e-4);
        let crossings = touch_crossings(&f, &bend, &enclosure(&f, 0.4, 0.6)).expect("converges");
        assert_eq!(crossings.len(), 2, "{crossings:?}");
        // Refined until |f| is below the target, 10⁻⁸, where the slope is 0.02: within 5·10⁻⁷ of the roots.
        for (t, root) in crossings.iter().zip([0.49, 0.51]) {
            assert!((t - root).abs() < 5e-7, "{t} against {root}");
        }
        // Above zero by less than any tolerance: the curve only comes near, no crossing.
        let (f, bend) = parabola(0.5, 1e-9);
        assert!(
            touch_crossings(&f, &bend, &enclosure(&f, 0.4, 0.6))
                .expect("converges")
                .is_empty()
        );
        // Monotone over the enclosure: a root on its end, or none where the zero lies beyond.
        let (f, bend) = parabola(0.4, 0.0);
        assert_eq!(
            touch_crossings(&f, &bend, &enclosure(&f, 0.4, 0.6)).expect("converges"),
            vec![0.4]
        );
        let (f, bend) = parabola(0.3, 0.0);
        assert!(
            touch_crossings(&f, &bend, &enclosure(&f, 0.4, 0.6))
                .expect("converges")
                .is_empty()
        );
    }

    #[test]
    fn crossings_between_which_f_stays_within_the_tolerance_are_one_point_in_their_middle() {
        let tol = 1e-5;
        // 10⁻⁶ deep between its roots 0.499 and 0.501: within the tolerance, joined in the middle.
        let (shallow, bend) = parabola(0.5, -1e-6);
        let points = joined(&[0.499, 0.501], &shallow, &bend, tol).expect("converges");
        assert_eq!(points.len(), 1);
        assert!((points[0] - 0.5).abs() < 1e-12, "{points:?}");
        // 10⁻² deep between 0.4 and 0.6: two crossings.
        let (deep, bend) = parabola(0.5, -1e-2);
        assert_eq!(
            joined(&[0.4, 0.6], &deep, &bend, tol).expect("converges"),
            vec![0.4, 0.6]
        );
        assert!(joined(&[], &deep, &bend, tol).expect("nothing to join").is_empty());
    }
}
