//! The intersection of two surfaces without a closed form: every branch in the search region, traced as an
//! intersection curve. Tracing a branch from a point belongs to the definition of the intersection curve and lies in
//! the geometry; here lies what decides with the tolerance: where branches begin, where they end, and what a singular
//! point is.
//!
//! 1. **Bounding the search region.** The parameter ranges are cut to the domains of their surfaces; a side where
//!    that happens carries the reason of the surface, and a branch that ends there ends in a point `Boundary` with it.
//! 2. **Choosing the form.** A surface with a signed distance enters by it ([`Surface::implicit`]); if both have one,
//!    the one with the earlier variant of [`Surface`], on equal variants a.
//! 3. **Start points**, with a guarantee after Sederberg and Meyers (1988): if the normals of two pieces share no
//!    direction, not even reversed, the pair has neither closed branches nor singular points, and every branch in it
//!    crosses a rim of one of the pieces. A list of pairs of pieces starts with both parameter ranges; a pair whose
//!    boxes (each widened by the tolerance) miss each other or the space of the region falls away; one whose normal
//!    cones are separated is a leaf; one whose pieces are both smaller than the minimum size is a suspicious leaf;
//!    every other one is halved at the piece with the larger box, in its longer direction (by the length in space of
//!    its sides through its middle), both halves at the end of the list. The rims of the pieces of a leaf, parameter
//!    lines, are intersected with the other surface over its piece: their points are start points. Every point of the
//!    hints `through` is a start point too. Start points within the tolerance of a known branch fall away, those within
//!    the tolerance of an earlier one merge into it, and the rest are sorted by (u_a, v_a, u_b, v_b), so that the order
//!    does not depend on the subdivision.
//! 4. **Tracing** from every start point that lies on no branch yet: the corrector pulls it onto both surfaces (the
//!    seed); the guide of the intersection curve is read in both directions until it leaves a parameter range (the
//!    point of exit by the corrector with the equation of the bound) or the branch ends. A branch that comes back to
//!    its seed is built again as closed. Every start point within the tolerance of the branch then lies on it.
//! 5. **Singular points** come from suspicious leaves (the critical point of the distance of both surfaces, if they
//!    come within the tolerance there), from start points where the surfaces do not cut across, and from branches
//!    that end in one. With Q = σ · II_b − II_a in an orthonormal basis of the common tangent plane (σ the sign of n_a ·
//!    n_b), its eigenvalues λ₁, λ₂ (|λ₁| ≤ |λ₂|) and w_i = √(2 · tol / |λ_i|), how far the surfaces stay within the
//!    tolerance along each eigenvector, and D half the diagonal of the space of the region: farther apart than the
//!    tolerance there, `NotConverged`; w₁ and w₂ at least D, `Coincident`; only w₁, `Tangential`; Q definite, an
//!    isolated point `Touching`, without a closed branch that lies in the ball of radius w₂ around it (a cut shallower
//!    than the tolerance), and `NotConverged` if a branch ends there; Q indefinite, two branches cross.
//! 6. **Assembling** into branches with both curves in the parameter planes as sides of the intersection curve, always
//!    `Transversal`, in the order of their seeds.
//!
//! Deviations, where the documentation leaves the choice open:
//! - A branch is cut at the parameter ranges of the region, not at its space, which only bounds the search: as the
//!   closed forms do with their circles. The caller trims the branches with the loops of its faces anyway.
//! - A section of a rim that lies on the other surface contributes its middle as a start point, and tracing follows
//!   it like any branch, instead of becoming a branch of its own with the parameter line as its curve: a transversal
//!   one is traced alike, and a tangential one ends in singular points and fails as `Tangential`.
//! - Two branches that cross fail as `Unsupported` at the crossing: resolving them needs the zones of touch at the
//!   ends of the branches, which the intersection curve does not have yet.

use std::sync::Arc;

use pm_geometry::{
    Condition, Curve, CurveEval, Direction, DomainLimit, GuideNode, GuidePoint, IntersectionCurve, PCurve, PCurveEval,
    Side, Surface, SurfaceEval, SurfacePair,
};
use pm_numerics::{ANGULAR_RESOLUTION, Box2, LINEAR_RESOLUTION, MIN_FEATURE_FACTOR, Vec2, Vec3, sqrt};

use crate::curve_distance::project;
use crate::surface_distance;
use crate::surface_surface::{Geometry, Raw};
use crate::{Contact, GeometricAlgorithmsCurve, Hints, IntersectionError, IntersectionPoint, PointKind, SearchRegion};

/// The most pairs of pieces the search for start points lays out for a pair of surfaces. Guards against endless
/// subdivision where the normal cones overlap down to the minimum size, e.g. along a touch nobody knows. Sized by
/// singular points: around an isolated one the pieces are halved until both are below the minimum size, per piece and
/// direction log₂(D / minimum size) times, at D at the edge of the model space (10⁶ mm) and the smallest minimum size
/// (10⁻⁴ mm) about 33, for two pieces in two directions about 133 levels. Per level about 8 pairs hold the point (it
/// can lie on the rims of the halves), about 1,000 pairs per singular point; the limit allows 16 singular points in a
/// pair of faces, more than a realistic pair has.
pub const SUBDIVISION_MAX_PAIRS: usize = 16_384;

/// A pair of pieces of the parameter ranges of a and b.
#[derive(Clone, Copy, Debug)]
struct Pieces {
    a: Box2,
    b: Box2,
}

/// How a traced branch ends in one direction.
#[derive(Clone, Copy, Debug)]
enum Stop {
    /// It leaves a parameter range of the region, or the range of a surface ends, at t: a point `Boundary` with the
    /// reason of the surface where its range ends.
    Boundary(f64, Option<DomainLimit>),
    /// It comes back to its seed: the branch is closed.
    Loop,
    /// It runs into a singular point after its last node, at t and the point.
    Singular(f64, Vec3),
}

/// A candidate for a singular point: where, and whether a branch ends there.
#[derive(Clone, Copy, Debug)]
struct Candidate {
    point: GuidePoint,
    branch_ends: bool,
}

/// The intersection of two surfaces without a closed form, see the module: the branches and the points `Touching`,
/// before the hints are applied.
///
/// # Preconditions
/// The parameter ranges of `region`, cut to the domains of the surfaces, are finite (in a periodic direction a range
/// may be unbounded, it then counts as one period without bounds); `tol` > 0.
///
/// # Errors
/// [`IntersectionError::NotConverged`] if more than [`SUBDIVISION_MAX_PAIRS`] pairs are needed, the corrector fails at
/// a point of exit, or a singular point is no point of both surfaces; [`IntersectionError::Coincident`] and
/// [`IntersectionError::Tangential`] by the classification of singular points; [`IntersectionError::Unsupported`]
/// where two branches cross.
///
/// # Cost
/// The subdivision: two boxes and two cones per pair, about 2 · log₂(size / piece) levels until the cones separate;
/// eight intersections of a parameter line per leaf; per branch the guide and the fit as far as it reaches within
/// the region; per start point a projection onto every branch.
pub(crate) fn traced(
    a: &Surface,
    b: &Surface,
    region: &SearchRegion,
    hints: &Hints,
    tol: f64,
) -> Result<Geometry, IntersectionError> {
    let Some(search) = Search::new(a, b, region, tol) else {
        return Ok(Geometry::default());
    };
    let (mut starts, mut candidates) = search.start_points()?;
    starts.extend(hints.through.iter().map(|&p| search.through(p)));
    let starts = search.cleaned(starts, hints);
    let mut branches: Vec<Raw> = Vec::new();
    let mut done: Vec<bool> = vec![false; starts.len()];
    for i in 0..starts.len() {
        if done[i] {
            continue;
        }
        let Some(seed) = search.seed(&starts[i]) else {
            candidates.push(Candidate {
                point: starts[i],
                branch_ends: false,
            });
            continue;
        };
        let (raw, singular) = search.branch(seed)?;
        candidates.extend(singular.into_iter().map(|p| Candidate {
            point: search.critical_near(p),
            branch_ends: true,
        }));
        for (j, start) in starts.iter().enumerate().skip(i + 1) {
            if !done[j] && project(&raw.curve, start.position, raw.t0, raw.t1).1 <= tol {
                done[j] = true;
            }
        }
        branches.push(raw);
    }
    let points = search.singular_points(candidates, &mut branches)?;
    Ok(Geometry {
        branches,
        regions: Vec::new(),
        points,
    })
}

/// The search of one call: the pair with its form, the region cut to the domains with the reasons at its sides, and
/// the tolerance.
struct Search<'s> {
    pair: SurfacePair,
    a: &'s Surface,
    b: &'s Surface,
    region: SearchRegion,
    /// Per surface and side of its range (in the order of [`pm_geometry::SurfaceSide`]): the reason where the range of
    /// the surface ends there.
    limits: [[Option<DomainLimit>; 4]; 2],
    /// Per surface and direction: whether the range bounds a branch (not in a periodic direction over at least a
    /// period).
    bounded: [[bool; 2]; 2],
    tol: f64,
}

impl<'s> Search<'s> {
    /// The search over `region` cut to the domains; empty if a range is empty there.
    fn new(a: &'s Surface, b: &'s Surface, region: &SearchRegion, tol: f64) -> Option<Search<'s>> {
        assert!(tol > 0.0, "a tolerance is positive, got {tol}");
        let mut cut = *region;
        let mut limits = [[None; 4]; 2];
        let mut bounded = [[true; 2]; 2];
        for (i, s) in [a, b].into_iter().enumerate() {
            let uv = if i == 0 { region.uv_a } else { region.uv_b };
            let (pu, pv) = s.periods();
            let mut window = uv;
            for (axis, period) in [pu, pv].into_iter().enumerate() {
                let (lo, hi) = (uv.min.component(axis), uv.max.component(axis));
                if let Some(p) = period
                    && (!lo.is_finite() || !hi.is_finite() || hi - lo >= p)
                {
                    bounded[i][axis] = false;
                    let start = if lo.is_finite() { lo } else { 0.0 };
                    window.min = window.min.with_component(axis, start);
                    window.max = window.max.with_component(axis, start + p);
                }
            }
            let domain = s.domain(window);
            if domain.range.is_empty() {
                return None;
            }
            assert!(
                domain.range.is_finite(),
                "the parameter range of a traced intersection is finite, got {:?} on {s}",
                domain.range
            );
            limits[i] = domain.limits;
            if i == 0 {
                cut.uv_a = domain.range;
            } else {
                cut.uv_b = domain.range;
            }
        }
        Some(Search {
            pair: SurfacePair::new(a.clone(), b.clone(), implicit_side(a, b)),
            a,
            b,
            region: cut,
            limits,
            bounded,
            tol,
        })
    }

    /// The parameter range of the surface of `side`.
    fn uv(&self, side: Side) -> Box2 {
        match side {
            Side::A => self.region.uv_a,
            Side::B => self.region.uv_b,
        }
    }

    /// The start points from the subdivision, and the candidates for singular points from its suspicious leaves.
    fn start_points(&self) -> Result<(Vec<GuidePoint>, Vec<Candidate>), IntersectionError> {
        let min_size = MIN_FEATURE_FACTOR * self.tol;
        let mut pairs = vec![Pieces {
            a: self.region.uv_a,
            b: self.region.uv_b,
        }];
        let mut starts = Vec::new();
        let mut candidates = Vec::new();
        let mut next = 0;
        while next < pairs.len() {
            let p = pairs[next];
            next += 1;
            let (box_a, box_b) = (self.a.bounding_box(p.a), self.b.bounding_box(p.b));
            let (wide_a, wide_b) = (box_a.expanded(self.tol), box_b.expanded(self.tol));
            if !wide_a.intersects(&wide_b)
                || !wide_a.intersects(&self.region.space)
                || !wide_b.intersects(&self.region.space)
            {
                continue;
            }
            if self.a.normal_cone(p.a).is_separated(&self.b.normal_cone(p.b)) {
                self.rims(&p, &mut starts)?;
                continue;
            }
            if box_a.diagonal() < min_size && box_b.diagonal() < min_size {
                let start = GuidePoint {
                    position: (box_a.center() + box_b.center()) * 0.5,
                    uv_a: center(p.a),
                    uv_b: center(p.b),
                };
                if let Ok(c) = self.pair.critical_point(start)
                    && self.gap(&c) <= self.tol
                {
                    candidates.push(Candidate {
                        point: c,
                        branch_ends: false,
                    });
                }
                continue;
            }
            if pairs.len() + 2 > SUBDIVISION_MAX_PAIRS {
                return Err(IntersectionError::NotConverged(box_a.center()));
            }
            let (first, second) = if box_a.diagonal() >= box_b.diagonal() {
                let (x, y) = halves(self.a, p.a);
                (Pieces { a: x, ..p }, Pieces { a: y, ..p })
            } else {
                let (x, y) = halves(self.b, p.b);
                (Pieces { b: x, ..p }, Pieces { b: y, ..p })
            };
            pairs.push(first);
            pairs.push(second);
        }
        Ok((starts, candidates))
    }

    /// The start points on the rims of the pieces of a leaf: each of the four parameter lines of each piece against
    /// the other surface over its piece; its points, and the middle of each of its sections.
    fn rims(&self, p: &Pieces, starts: &mut Vec<GuidePoint>) -> Result<(), IntersectionError> {
        for side in [Side::A, Side::B] {
            let (own, other_piece) = match side {
                Side::A => (p.a, p.b),
                Side::B => (p.b, p.a),
            };
            let (surface, other) = (self.pair.surface(side), self.pair.surface(side.other()));
            for axis in 0..2 {
                // The lines along `axis` at both ends of the other direction.
                let across = 1 - axis;
                let (t0, t1) = (own.min.component(axis), own.max.component(axis));
                for at in [own.min.component(across), own.max.component(across)] {
                    let Some(line) = surface.parameter_line(axis, at) else {
                        continue;
                    };
                    let x = line.intersect_surface(other, t0, t1, other_piece, self.tol)?;
                    let uv_at = |t: f64| Vec2::new(0.0, 0.0).with_component(axis, t).with_component(across, at);
                    for point in &x.points {
                        let start = GuidePoint {
                            position: point.position,
                            uv_a: uv_at(point.t),
                            uv_b: point.uv,
                        };
                        starts.push(if side == Side::A { start } else { swapped(start) });
                    }
                    for s in &x.sections {
                        let t = (s.t0 + s.t1) / 2.0;
                        let start = GuidePoint {
                            position: line.eval(t),
                            uv_a: uv_at(t),
                            uv_b: s.pcurve.eval(t),
                        };
                        starts.push(if side == Side::A { start } else { swapped(start) });
                    }
                }
            }
        }
        Ok(())
    }

    /// A point of the hints `through` as a start point, with its projections onto both surfaces.
    fn through(&self, p: Vec3) -> GuidePoint {
        GuidePoint {
            position: p,
            uv_a: surface_distance::project(self.a, p, self.region.uv_a).0,
            uv_b: surface_distance::project(self.b, p, self.region.uv_b).0,
        }
    }

    /// The start points without those on a known branch, the later of two within the tolerance, sorted by (u_a, v_a,
    /// u_b, v_b).
    fn cleaned(&self, starts: Vec<GuidePoint>, hints: &Hints) -> Vec<GuidePoint> {
        let mut kept: Vec<GuidePoint> = Vec::new();
        for s in starts {
            let known = hints
                .known
                .iter()
                .any(|k| project(&k.curve, s.position, k.t0, k.t1).1 <= self.tol + k.deviation);
            if !known && kept.iter().all(|k| k.position.dist(s.position) > self.tol) {
                kept.push(s);
            }
        }
        let key = |p: &GuidePoint| [p.uv_a.x, p.uv_a.y, p.uv_b.x, p.uv_b.y];
        kept.sort_by(|x, y| {
            key(x)
                .iter()
                .zip(key(y).iter())
                .map(|(p, q)| p.total_cmp(q))
                .find(|o| o.is_ne())
                .unwrap_or(std::cmp::Ordering::Equal)
        });
        kept
    }

    /// The seed of a start point: the start pulled onto both surfaces along n_a × n_b; empty where the surfaces do
    /// not cut across within the angular resolution or the corrector fails.
    fn seed(&self, start: &GuidePoint) -> Option<GuidePoint> {
        let tangent = self.tangent(start)?;
        let seed = self
            .pair
            .correct(start.position, tangent, start.uv_a, start.uv_b)
            .ok()?;
        self.tangent(&seed)?;
        Some(seed)
    }

    /// The unit tangent n_a × n_b of the intersection at a point; empty where the normals are parallel within the
    /// angular resolution.
    fn tangent(&self, p: &GuidePoint) -> Option<Vec3> {
        let n = self
            .a
            .normal(p.uv_a.x, p.uv_a.y)
            .cross(self.b.normal(p.uv_b.x, p.uv_b.y));
        if n.length() <= ANGULAR_RESOLUTION {
            return None;
        }
        n.normalized()
    }

    /// The distance of the points of both surfaces at the parameters of `p`.
    fn gap(&self, p: &GuidePoint) -> f64 {
        self.a.eval(p.uv_a.x, p.uv_a.y).dist(self.b.eval(p.uv_b.x, p.uv_b.y))
    }

    /// The critical point of the distance near the last node of a branch, or that node if Newton does not find it.
    fn critical_near(&self, at: Vec3) -> GuidePoint {
        let start = GuidePoint {
            position: at,
            uv_a: surface_distance::project(self.a, at, self.region.uv_a).0,
            uv_b: surface_distance::project(self.b, at, self.region.uv_b).0,
        };
        self.pair.critical_point(start).unwrap_or(start)
    }

    /// The branch through `seed` within the region: its piece between the points where it leaves the region or ends,
    /// or the whole closed branch; with the points where it runs into a singular point.
    fn branch(&self, seed: GuidePoint) -> Result<(Raw, Vec<Vec3>), IntersectionError> {
        let open = Arc::new(IntersectionCurve::new(self.pair.clone(), seed, false));
        let ahead = self.walk(&open, Direction::Ahead)?;
        if let Stop::Loop = ahead {
            let closed = Arc::new(IntersectionCurve::new(self.pair.clone(), seed, true));
            let period = closed.period().expect("a closed branch has a period");
            return Ok((raw(&closed, 0.0, period, true, [None, None]), Vec::new()));
        }
        let behind = self.walk(&open, Direction::Behind)?;
        let mut singular = Vec::new();
        let mut end = |stop: Stop| match stop {
            Stop::Boundary(t, limit) => (t, limit),
            Stop::Singular(t, p) => {
                singular.push(p);
                (t, None)
            }
            Stop::Loop => unreachable!("a branch that comes back ahead is closed before it is walked behind"),
        };
        let (t1, end_limit) = end(ahead);
        let (t0, start_limit) = end(behind);
        Ok((raw(&open, t0, t1, false, [start_limit, end_limit]), singular))
    }

    /// Reads the guide of `curve` in `direction` until it leaves the parameter ranges of the region or ends.
    fn walk(&self, curve: &Arc<IntersectionCurve>, direction: Direction) -> Result<Stop, IntersectionError> {
        let whole = Curve::Intersection(Arc::clone(curve));
        for k in 0.. {
            let chunk = curve
                .guide_chunk(direction, k)
                .expect("a chunk follows every chunk that does not end the branch");
            for w in chunk.nodes().windows(2) {
                if let Some(stop) = self.exit(&whole, &w[0], &w[1])? {
                    return Ok(stop);
                }
            }
            let last = chunk.nodes()[chunk.nodes().len() - 1];
            match chunk.limit() {
                None => {}
                Some(DomainLimit::Loop) => return Ok(Stop::Loop),
                Some(DomainLimit::Singular) => return Ok(Stop::Singular(last.t, last.position)),
                Some(limit) => return Ok(Stop::Boundary(last.t, Some(limit))),
            }
        }
        unreachable!("the loop over the chunks returns")
    }

    /// Where the branch leaves the parameter ranges between two nodes of its guide, if it does: the first bound the
    /// straight way between them crosses, the point there by the corrector with the bound as condition, and its
    /// parameter on the curve by projection.
    ///
    /// # Errors
    /// [`IntersectionError::NotConverged`] if the corrector finds no point on the bound.
    fn exit(&self, curve: &Curve, from: &GuideNode, to: &GuideNode) -> Result<Option<Stop>, IntersectionError> {
        let mut first: Option<(f64, Side, usize, f64, usize)> = None;
        for (i, side) in [Side::A, Side::B].into_iter().enumerate() {
            let uv = self.uv(side);
            let (x0, x1) = (from.point().uv(side), to.point().uv(side));
            for axis in 0..2 {
                if !self.bounded[i][axis] {
                    continue;
                }
                let (c0, c1) = (x0.component(axis), x1.component(axis));
                for (bound, index) in [
                    (uv.min.component(axis), 2 * axis),
                    (uv.max.component(axis), 2 * axis + 1),
                ] {
                    let outside = if index % 2 == 0 { c1 < bound } else { c1 > bound };
                    if outside {
                        let f = ((bound - c0) / (c1 - c0)).clamp(0.0, 1.0);
                        if first.is_none_or(|x| f < x.0) {
                            first = Some((f, side, axis, bound, index));
                        }
                    }
                }
            }
        }
        let Some((f, side, axis, value, index)) = first else {
            return Ok(None);
        };
        let start = GuidePoint {
            position: from.position + (to.position - from.position) * f,
            uv_a: from.uv_a + (to.uv_a - from.uv_a) * f,
            uv_b: from.uv_b + (to.uv_b - from.uv_b) * f,
        };
        let q = self
            .pair
            .correct_with(start, Condition::Parameter { side, axis, value })
            .map_err(|_| IntersectionError::NotConverged(start.position))?;
        let (lo, hi) = if from.t <= to.t { (from.t, to.t) } else { (to.t, from.t) };
        let (t, _) = project(curve, q.position, lo, hi);
        let i = if side == Side::A { 0 } else { 1 };
        Ok(Some(Stop::Boundary(t, self.limits[i][index])))
    }

    /// The singular points of the candidates, see the module: points `Touching`, or the failure.
    fn singular_points(
        &self,
        candidates: Vec<Candidate>,
        branches: &mut Vec<Raw>,
    ) -> Result<Vec<IntersectionPoint>, IntersectionError> {
        let mut merged: Vec<Candidate> = Vec::new();
        for c in candidates {
            match merged
                .iter_mut()
                .find(|m| m.point.position.dist(c.point.position) <= self.tol)
            {
                Some(m) => m.branch_ends |= c.branch_ends,
                None => merged.push(c),
            }
        }
        let half = self.region.space.diagonal() / 2.0;
        let mut points = Vec::new();
        for c in merged {
            let p = c.point;
            if self.gap(&p) > self.tol {
                return Err(IntersectionError::NotConverged(p.position));
            }
            let (l1, l2) = self.separation(&p);
            let reach = |l: f64| {
                if l == 0.0 {
                    f64::INFINITY
                } else {
                    sqrt(2.0 * self.tol / l.abs())
                }
            };
            let (w1, w2) = (reach(l1), reach(l2));
            if w1 >= half && w2 >= half {
                return Err(IntersectionError::Coincident(p.position));
            }
            if w1 >= half {
                return Err(IntersectionError::Tangential(p.position));
            }
            if l1 * l2 < 0.0 {
                return Err(IntersectionError::Unsupported(p.position));
            }
            if c.branch_ends {
                return Err(IntersectionError::NotConverged(p.position));
            }
            branches.retain(|r| {
                !r.closed
                    || !r
                        .curve
                        .bounding_box(r.t0, r.t1)
                        .corners()
                        .iter()
                        .all(|x| x.dist(p.position) <= w2)
            });
            points.push(IntersectionPoint {
                position: p.position,
                uv_a: p.uv_a,
                uv_b: p.uv_b,
                kind: PointKind::Touching,
                hint: None,
            });
        }
        Ok(points)
    }

    /// The eigenvalues (λ₁, λ₂), |λ₁| ≤ |λ₂|, of Q = σ · II_b − II_a at `p` in an orthonormal basis of the tangent
    /// plane of a, see the module.
    fn separation(&self, p: &GuidePoint) -> (f64, f64) {
        let da = self.a.derivatives(p.uv_a.x, p.uv_a.y, 2);
        let db = self.b.derivatives(p.uv_b.x, p.uv_b.y, 2);
        let (Some(na), Some(nb), Some(fa), Some(fb)) =
            (da.normal(), db.normal(), da.fundamental_forms(), db.fundamental_forms())
        else {
            return (0.0, 0.0);
        };
        let sigma = if na.dot(nb) >= 0.0 { 1.0 } else { -1.0 };
        let e1 = any_perpendicular(na);
        let e2 = na.cross(e1);
        let q = |x: Vec3, y: Vec3| {
            let (Some(xa), Some(ya), Some(xb), Some(yb)) = (
                da.parameters_of(x),
                da.parameters_of(y),
                db.parameters_of(x),
                db.parameters_of(y),
            ) else {
                return 0.0;
            };
            sigma * fb.second(xb, yb) - fa.second(xa, ya)
        };
        let (q11, q12, q22) = (q(e1, e1), q(e1, e2), q(e2, e2));
        let mean = (q11 + q22) / 2.0;
        let radius = sqrt(((q11 - q22) / 2.0) * ((q11 - q22) / 2.0) + q12 * q12);
        let (x, y) = (mean - radius, mean + radius);
        if x.abs() <= y.abs() { (x, y) } else { (y, x) }
    }
}

/// A unit vector perpendicular to the unit vector `n`.
fn any_perpendicular(n: Vec3) -> Vec3 {
    let helper = if n.x.abs() <= n.y.abs() && n.x.abs() <= n.z.abs() {
        Vec3::X
    } else if n.y.abs() <= n.z.abs() {
        Vec3::Y
    } else {
        Vec3::Z
    };
    n.cross(helper)
        .normalized()
        .expect("a unit vector is not parallel to its smallest axis")
}

/// The side that enters by its signed distance: the surface with one, of both the one with the earlier variant, on
/// equal variants a.
fn implicit_side(a: &Surface, b: &Surface) -> Option<Side> {
    match (a.implicit().is_some(), b.implicit().is_some()) {
        (true, true) if b.variant_index() < a.variant_index() => Some(Side::B),
        (true, _) => Some(Side::A),
        (false, true) => Some(Side::B),
        (false, false) => None,
    }
}

/// The middle of a box.
fn center(b: Box2) -> Vec2 {
    (b.min + b.max) * 0.5
}

/// A point with its parameters on a and b swapped.
fn swapped(p: GuidePoint) -> GuidePoint {
    GuidePoint {
        position: p.position,
        uv_a: p.uv_b,
        uv_b: p.uv_a,
    }
}

/// The halves of a piece of `surface`, split in its longer direction: the one whose sides through its middle are
/// longer in space (|S_u| · Δu against |S_v| · Δv).
fn halves(surface: &Surface, piece: Box2) -> (Box2, Box2) {
    let m = center(piece);
    let d = surface.derivatives(m.x, m.y, 1);
    let size = piece.max - piece.min;
    let axis = if d.at(1, 0).length() * size.x >= d.at(0, 1).length() * size.y {
        0
    } else {
        1
    };
    let cut = m.component(axis);
    (
        Box2::new(piece.min, piece.max.with_component(axis, cut)),
        Box2::new(piece.min.with_component(axis, cut), piece.max),
    )
}

/// The branch of the curve over [t0, t1] with both sides as its curves in the parameter planes; its deviation that of
/// the fit, at least the linear resolution like that of a closed form.
fn raw(curve: &Arc<IntersectionCurve>, t0: f64, t1: f64, closed: bool, limits: [Option<DomainLimit>; 2]) -> Raw {
    Raw {
        curve: Curve::Intersection(Arc::clone(curve)),
        pcurve_a: PCurve::Intersection(curve.pcurve(Side::A)),
        pcurve_b: PCurve::Intersection(curve.pcurve(Side::B)),
        t0,
        t1,
        closed,
        contact: Contact::Transversal,
        limits,
        deviation: curve.deviation(t0, t1).max(LINEAR_RESOLUTION),
    }
}
