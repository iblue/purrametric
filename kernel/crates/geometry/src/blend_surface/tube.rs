//! The tube of a blend surface of constant radius: the distance of a point from the curve M of the centres of its
//! circles less the radius ([`BlendSurface::tube_distance`]), and a cone of its gradients over a box
//! ([`BlendSurface::tube_gradient_cone`]), by which a blend surface enters a search as a signed distance of space, as a
//! torus does by the distance from the middle circle of its tube.
//!
//! For a constant radius r the balls of the cross sections have their centres on M (the offset of the circle from the
//! ball vanishes with the rate of the radius) and the radius r, and the surface is swept by their boundaries: the
//! distance from M less r is the signed distance from their union, 1-Lipschitz as every distance from a set less a
//! constant, zero on the surface where it lies on the boundary of that union. Where the tube overlaps itself (a fold of
//! the band, two parts of M nearer than 2r) a part of the surface lies inside the union; the proof that it does not
//! within a space is [`BlendSurface::on_its_tube`]. On the fit, whose circles lie within [`pm_numerics::FIT_ACCURACY`]
//! of the exact ones, the distance is zero on the surface within that accuracy.

use std::cmp::Ordering;

use pm_numerics::{
    ANGULAR_RESOLUTION, Box2, Box3, BoxTree, Comparison, LINEAR_RESOLUTION, LowerBound, Range, UpperBound, Vec2, Vec3,
    asin, classify, compare_exact, compare_with_tolerance, equal_exact, larger_exact, largest_exact, sin_cos,
    smaller_exact, smallest_exact,
};

use super::nearest::SpanIndex;
use super::{BlendSurface, SectionCircle, SectionFit, SectionPoint};
use crate::bernstein::{SEGMENT_CAPACITY, Segment};
use crate::blend::BlendSection;
use crate::eval::SurfaceEval;
use crate::normal_cone::NormalCone;
use crate::periodic::covers_period;
use pm_numerics::CORRECTOR_TARGET;

/// How often the centres of a span are halved at most for the cone of the gradients of the tube distance
/// ([`BlendSurface::tube_gradient_cone`]): 24 times, down to parts 2⁻²⁴ of a span long, below a micrometre for spans of
/// up to ten metres. A part is halved while it may hold the nearest centre of a point of the box asked and is wider
/// than that box; the parts that may hold one are those whose normal planes reach the box, a few per level, so the
/// depth is about log₂(span / box), and the bound stops the halving only for boxes below 2⁻²⁴ of a span, where the
/// cone of the parts is as wide as the box against the radius anyway. Depends on the length of the spans against the
/// smallest boxes asked.
pub const TUBE_CONE_HALVINGS: usize = 24;

/// How often the cells of the surface and the parts of the curve of its centres are halved at most in the proof that
/// the surface lies on its tube ([`BlendSurface::on_its_tube`]): four times, down to cells a sixteenth of a span by a
/// sixteenth of a quarter turn. The ball about a cell holds points nearer to the centres than the cell does, by about
/// its radius; the parts of the centres that come within r of it span about 2 · √(2 · r · size / (1 − r · κ)) along
/// the curve, over which the curve must not turn too far. At a sixteenth of a quarter turn (size about r / 10) that
/// span stays below about 1.1 · r / √(1 − r · κ), enough for r · κ · cos θ up to about 0.7 on the arc; a tube that
/// needs finer cells is that close to folding that the proof is declined. Depends on the curvature of the centres
/// against the radius that the proof should accept.
pub const TUBE_PROOF_HALVINGS: u32 = 4;

/// A part of the fit for the proof that a surface lies on its tube ([`BlendSurface::on_its_tube`]), in the space of the
/// definition: its chunk `fit` and its range [a, b] in the parameter of the chunk, [lo, hi] in that of the surface;
/// the box of its centres M, the Bézier points of M′ (`rates`) and of M″ (`bends`), each the first `count` of its
/// array; bounds over the part and every v of the speed |S_u| (`speed`), of |∂(S − M)/∂u| (`turn`) and of |S − M|
/// and |S_v| (`radius`).
///
/// Invariant: a < b and lo < hi; the parts of one level ascend in u and share their ends; M over the part lies in
/// `centres`, M′ in the convex hull of `rates[..count]`, M″ in that of `bends[..count - 1]` (all of `bends` zero for a
/// part of degree below two); the bounds hold over the part. Established by [`centres_parts`] from the Bézier points
/// of the fit and of its hodographs.
///
/// # Cost
/// Two arrays of 22 vectors, the box and seven numbers, about 1.2 KB.
#[derive(Clone, Copy, Debug)]
struct CentresPart<'f> {
    fit: &'f SectionFit,
    a: f64,
    b: f64,
    lo: f64,
    hi: f64,
    centres: Box3,
    rates: [Vec3; SEGMENT_CAPACITY],
    bends: [Vec3; SEGMENT_CAPACITY],
    count: usize,
    speed: f64,
    turn: f64,
    radius: f64,
}

/// What a cell of the proof that a surface lies on its tube asks of the tube ([`BlendSurface::on_its_tube`]): its
/// radius r, the period over which the parts go once around a closed blend, and the space, in that of the definition,
/// beyond which the surface needs no proof.
#[derive(Clone, Copy, Debug)]
struct ProofOf {
    r: f64,
    period: Option<f64>,
    space: Box3,
}

/// How many pairs of parts a level of the test whether two curves of centres come within a gap may hold at most
/// ([`BlendSurface::centres_within`]): where two curves meet at a few points, a few pairs per meeting stay near each
/// other on every level; 1024 pairs are a stretch of hundreds of parts that run alongside each other within about the
/// gap, which counts as within it. Depends on how many places of meeting a test should resolve.
pub const CENTRES_GAP_PAIRS: usize = 1024;

/// A part of the fit of a blend surface with the box of the Bézier points of its centres in the world, for the test
/// whether two curves of centres come within a gap ([`BlendSurface::centres_within`]).
type CentresPiece = (Segment<SectionPoint>, Box3);

/// The box a cone of gradients is asked over, in the space of the definition: its centre c, half its diagonal h, the
/// reach d + 2h about c within which every nearest centre of a point of the box lies, the range of u over which the
/// centres count in the parameter of the chunk, and σ.
struct Toward {
    c: Vec3,
    h: f64,
    reach: f64,
    ends: (f64, f64),
    sigma: f64,
}

impl BlendSurface {
    /// The radius of the balls of the cross sections where it is the same everywhere ([`crate::Law::is_constant`]):
    /// the radius of the tube about the curve of the centres of the circles ([`BlendSurface::tube_distance`]). Empty
    /// for a radius that varies, whose balls have their centres off the centres of the circles.
    pub fn tube_radius(&self) -> Option<f64> {
        let BlendSection::Circular(law) = self.definition.section.as_ref() else {
            return None;
        };
        law.is_constant().then(|| law.at(0.0))
    }

    /// True if this blend and `other` roll the same ball between the same supports: both have a constant radius, the
    /// same one, the same placement and the same two supports on the same sides, in either order.
    ///
    /// The ball of a constant radius r touches both supports, its centre at the distance r from each on the side of
    /// each that its support names: on the intersection of the two offset surfaces, whatever the edge along which the
    /// blend is built, which only fixes the plane of each cross section. So the curves of centres of both blends lie on
    /// that intersection, and where they lie on one branch of it, both surfaces are pieces of one tube about it, the
    /// envelope of the same balls: e.g. the blends of two edges of one chain whose supports are the same, a round that
    /// changes from a face to the next across a smooth edge, and the round of the edge beyond. A circle is symmetric,
    /// so the order of the supports does not matter.
    ///
    /// Decision: the definitions compared bit for bit, as the equality of surfaces compares them: the blends of one
    /// chain share the surfaces of their supports and the cross section. Whether both curves of centres lie on one
    /// branch is not asked here: two rounds between the same surfaces at different places (the feet of a cylinder at
    /// both sides of a tube it passes through) roll the same ball on different branches. That follows from the topology
    /// (two faces joined across a smooth edge share the centres along it), which only the caller knows. Rejected: the
    /// centres compared within a tolerance, a measurement where the definitions decide.
    ///
    /// # Parameters
    /// - `other`: the blend surface to compare with.
    ///
    /// # Returns
    /// Whether both surfaces are tubes of one radius about curves of centres on the same intersection of offsets.
    ///
    /// # Cost
    /// O(1) for analytic supports, O(data) for fitted ones of the same kind.
    ///
    /// # Examples
    /// ```
    /// use std::sync::Arc;
    ///
    /// use pm_geometry::{BlendSection, BlendStart, BlendSupport, BlendSurface, Curve, Frame, Law, Line, NormalSide};
    /// use pm_geometry::{Plane, Surface};
    /// use pm_numerics::{Vec2, Vec3};
    ///
    /// let plane = |origin, normal| Surface::Plane(Plane::new(Frame::new(origin, normal, Vec3::X).expect("a frame")));
    /// let (front, top) = (plane(Vec3::ZERO, -Vec3::Y), plane(Vec3::new(0.0, 0.0, 10.0), Vec3::Z));
    /// let corner = Vec3::new(0.0, 0.0, 10.0);
    /// let round = |left: &Surface, right: &Surface, r: f64, direction: Vec3| {
    ///     let seed = |s: &Surface| s.uv_of(corner, Vec2::ZERO).expect("a plane has the parameters of every point");
    ///     BlendSurface::new(
    ///         BlendSupport::Surface(left.clone(), NormalSide::Negative),
    ///         BlendSupport::Surface(right.clone(), NormalSide::Negative),
    ///         Arc::new(BlendSection::Circular(Law::Constant(r))),
    ///         Curve::Line(Line::new(corner, direction)),
    ///         0.0,
    ///         5.0,
    ///         BlendStart::Edge([seed(left), seed(right)]),
    ///     )
    ///     .expect("a ball fits between two perpendicular planes")
    /// };
    /// // Along the edge one way and the other way, the supports swapped: two surfaces, one tube.
    /// let along = round(&front, &top, 2.0, Vec3::X);
    /// let against = round(&top, &front, 2.0, -Vec3::X);
    /// assert!(along != against && along.rolls_same_ball(&against));
    /// // Another radius is another ball.
    /// assert!(!along.rolls_same_ball(&round(&front, &top, 3.0, Vec3::X)));
    /// ```
    pub fn rolls_same_ball(&self, other: &BlendSurface) -> bool {
        let (Some(r), Some(s)) = (self.tube_radius(), other.tube_radius()) else {
            return false;
        };
        compare_exact(r, s, "two radii as defined: the same ball has the same radius") == Ordering::Equal
            && equal_exact(
                &self.placement,
                &other.placement,
                "a placement compared as a part of a definition",
            )
            && ((self.definition.left == other.definition.left && self.definition.right == other.definition.right)
                || (self.definition.left == other.definition.right && self.definition.right == other.definition.left))
    }

    /// σ·(|p − M(u*)| − r) and its gradient σ·(p − M(u*)) / |p − M(u*)|, a unit vector: the distance of `p` from the
    /// curve M of the centres of the circles over the range `us` of u, less the radius r
    /// ([`BlendSurface::tube_radius`]), with u* the place of the nearest centre ([`BlendSurface::spine_foot`], to the
    /// target of the corrector). σ = ±1 makes it positive on the side the normal of the surface points to
    /// ([`BlendSurface::tube_side`]). On M itself, where the direction is not defined, the gradient is σ times the
    /// direction of the radius vector x at u*.
    ///
    /// It is the signed distance from the union of the balls over `us` (see the module): it changes by at most as much
    /// as `p` moves, vanishes on the surface over `us` within the accuracy of the fit, and grows away from it on both
    /// sides; where the tube overlaps itself (a fold of the surface, or two parts of M nearer than 2r) it vanishes only
    /// on the boundary of the union. The foot on M is sought by the same search over the spans as the nearest point of
    /// the surface ([`BlendSurface::nearest`]): every bound of a span holds the centres as well as the circles. For a
    /// point outside the tube both feet lie at the same u, since the nearest point of the boundary of the union lies on
    /// the circle of the ball nearest to the point, in the plane through its centre across M.
    ///
    /// Decision: the foot on M, not the foot on the surface with the sign of the normal there. The distance from M less
    /// r is a function of space alone, 1-Lipschitz everywhere; the foot on the surface jumps where the nearest circle
    /// changes (on M and on the medial surfaces of the band), and the sign taken there would jump with it.
    ///
    /// # Preconditions
    /// The radius is constant ([`BlendSurface::tube_radius`] is not empty); `us` is finite.
    ///
    /// # Cost
    /// That of [`BlendSurface::spine_foot`]; σ on first use ([`BlendSurface::tube_side`]).
    pub fn tube_distance(&self, p: Vec3, us: Range) -> (f64, Vec3) {
        let q = self.placement.inverse().apply_point(p);
        let (_, circle) = self.spine_centre(q, us, CORRECTOR_TARGET);
        self.distance_from(q, &circle)
    }

    /// The place (u, v) of the point of the tube over `us` nearest to `p`, where it lies on a circle of the surface: u
    /// the foot on the centres ([`BlendSurface::spine_foot`]) strictly inside `us`, v the nearest place of the circle
    /// there ([`super::SectionCircle::nearest_place`]); empty where the foot lies at an end of `us`, where the nearest
    /// point of the union of the balls may lie on the ball at that end instead, or on the centres themselves. Where the
    /// place lies within the range of the surface, the distance of `p` from the surface over that range is |d| of
    /// [`BlendSurface::tube_distance`], the length of the radius through `p` beyond or short of the circle.
    ///
    /// # Preconditions
    /// The radius is constant ([`BlendSurface::tube_radius`] is not empty); `us` is finite.
    ///
    /// # Cost
    /// That of [`BlendSurface::spine_foot`] and an arc tangent.
    pub fn tube_place(&self, p: Vec3, us: Range) -> Option<Vec2> {
        assert!(
            self.tube_radius().is_some(),
            "the tube distance needs a constant radius"
        );
        let q = self.placement.inverse().apply_point(p);
        let (u, circle) = self.spine_centre(q, us, CORRECTOR_TARGET);
        place_on(q, (u, &circle), us)
    }

    /// [`BlendSurface::tube_distance`] and [`BlendSurface::tube_place`] of `p` from one foot on the centres, the same
    /// values as both: for a caller that asks the place where the distance does not decide.
    ///
    /// # Preconditions
    /// As for [`BlendSurface::tube_distance`].
    ///
    /// # Cost
    /// That of [`BlendSurface::tube_distance`] and an arc tangent.
    pub fn tube_distance_and_place(&self, p: Vec3, us: Range) -> ((f64, Vec3), Option<Vec2>) {
        let q = self.placement.inverse().apply_point(p);
        let (u, circle) = self.spine_centre(q, us, CORRECTOR_TARGET);
        (self.distance_from(q, &circle), place_on(q, (u, &circle), us))
    }

    /// σ·(|q − M| − r) and σ times its gradient in the world, for `q` in the space of the definition and `circle` that
    /// of its foot on the centres with its centre M; on M itself the direction of the radius vector x, see
    /// [`BlendSurface::tube_distance`].
    fn distance_from(&self, q: Vec3, circle: &SectionCircle) -> (f64, Vec3) {
        let r = self.tube_radius().unwrap_or_else(|| {
            panic!(
                "the tube distance needs a constant radius, the blend has {:?}",
                self.definition.section
            )
        });
        let offset = q - circle.centre;
        let distance = offset.length();
        let direction = if compare_exact(
            distance,
            0.0,
            "a length as computed: only 0 has no direction, any other is the direction from the centre",
        ) == Ordering::Greater
        {
            offset * (1.0 / distance)
        } else {
            circle
                .x
                .normalized()
                .expect("a circle of a constant radius has a radius vector of that length")
        };
        let sigma = self.tube_side();
        (sigma * (distance - r), self.placement.apply_vector(direction) * sigma)
    }

    /// A cone that surely contains the gradient of [`BlendSurface::tube_distance`] over `us` at every point of
    /// `bounds`: the directions from the centres M that may hold the foot on M of a point of the box to the points of
    /// the box, times σ. With c the centre of the box (in the space of the definition), h half its diagonal and d the
    /// distance of c from M, every point p of the box lies within d + h of M (the distance is 1-Lipschitz), so its
    /// nearest centre lies within d + 2h of c: only the spans whose box of centres comes that near c may hold it. A
    /// foot M(u*) inside the range of u is a critical point of |p − M(u)|², where g(u, p) = (p − M(u)) · M′(u)
    /// vanishes; over a part of the centres with its middle m, half width w, a bound V of |M′| and K of |M″| there (the
    /// Bézier points of the fit and of its hodograph), g differs from g(m, c) by at most h · V + w · (V² + D · K), with
    /// D = |c − M(m)| + V · w a bound of |c − M(u)| (the change of p along M′, and the derivative −|M′|² + (c − M) · M″
    /// of g(·, c)); a part where |g(m, c)| exceeds that holds no foot, unless it holds an end of the range, where the
    /// foot of a point beyond it lies. The directions from a box of centres (half diagonal a about its centre m) to the
    /// box lie within asin((a + h) / |c − m|) of c − m; the union of these cones ([`NormalCone::merged`]), each grown
    /// by the angular resolution for its rounding. A part that may hold a foot is halved while it is wider than the box
    /// or reaches it, at most [`TUBE_CONE_HALVINGS`] times, the centres of each half bounded by the Bézier points of
    /// the fit over it; no statement where a part still reaches the box: a point of the box may lie on M, as one does
    /// where the box holds the foot of its centre on M.
    ///
    /// Decision: the parts that hold no foot by the change of g fall away, not only those beyond the reach. Near the
    /// surface the reach holds the centres along a stretch of M about √(8 · r · a) long for parts of half diagonal a,
    /// since the distance from c grows only with the square of the step along M: at r = 16 and parts of a tenth of a
    /// millimetre the directions from that stretch spread over a tenth of a radian, wider than the angle at which two
    /// rounds at a corner of crossed revolved arc segments cross, and the cells along their cut never became leaves.
    /// The change of g keeps the parts within about h / (1 − r · κ) of the foot along M, so that the cone shrinks with
    /// the box. Rejected: the reach alone with finer parts, whose stretch shrinks only with the square root of their
    /// size while their number grows.
    ///
    /// # Preconditions
    /// The radius is constant ([`BlendSurface::tube_radius`] is not empty); `bounds` is finite and not empty; `us` is
    /// finite.
    ///
    /// # Cost
    /// A foot on M ([`BlendSurface::spine_foot`]), a query of the tree of the spans per chunk over `us` (an allocation
    /// each); per part its point and derivative at the middle by de Casteljau and the bounds of its Bézier points, per
    /// level a few parts and two cuts of each that may hold a foot, about log₂(span / h) levels; an arc sine and a
    /// merge of cones per part kept.
    pub fn tube_gradient_cone(&self, bounds: &Box3, us: Range) -> NormalCone {
        assert!(
            bounds.is_finite() && !bounds.is_empty(),
            "a cone of gradients is asked over a finite box, got {bounds:?}"
        );
        assert!(
            self.tube_radius().is_some(),
            "the tube distance needs a constant radius"
        );
        let local = bounds.transformed(&self.placement.inverse());
        let (c, h) = (local.center(), local.diagonal() / 2.0);
        let (_, circle) = self.spine_centre(c, us, CORRECTOR_TARGET);
        let foot = circle.centre;
        // A box that holds a centre holds a point without a gradient: no statement, as the parts would end.
        if local.contains(foot) {
            return NormalCone::all();
        }
        let reach = c.dist(foot) + 2.0 * h;
        let (u0, u1) = us.ends();
        let sigma = self.tube_side();
        let mut cone: Option<NormalCone> = None;
        for (fit, shift) in self.chunks_over(u0, u1) {
            let index = fit.spans.get_or_build(|| SpanIndex::new(fit, self.is_chord()));
            let toward = Toward {
                c,
                h,
                reach,
                ends: (u0 - shift, u1 - shift),
                sigma,
            };
            for k in index.tree.query(&local.expanded(reach)) {
                let span = &index.spans[k];
                // Ranges of the same parameter: a span that only touches the range adds a place the span beside it has.
                let meets = compare_exact(
                    span.lo + shift,
                    u1,
                    "a span against the range of u, of the same parameter",
                ) == Ordering::Less
                    && compare_exact(
                        span.hi + shift,
                        u0,
                        "a span against the range of u, of the same parameter",
                    ) == Ordering::Greater;
                if !meets || beyond_reach(&span.centres, &toward) {
                    continue;
                }
                let part = Segment::polynomial(span.lo, span.hi, &index.centre_points[k]);
                match self.centres_cone(&part, span.centres, &toward, TUBE_CONE_HALVINGS) {
                    Some(next) if next.is_all() => return next,
                    Some(next) => cone = Some(cone.map_or(next, |c| c.merged(&next))),
                    None => {}
                }
            }
        }
        cone.unwrap_or_else(NormalCone::all)
    }

    /// The cone of the directions from the centres M of the part `part` of the curve of the centres of the fit (over
    /// [t0, t1] in the parameter of the chunk, its points in `centres`) that may hold a foot of a point of the box of
    /// `toward`, to that box, times σ (see [`BlendSurface::tube_gradient_cone`]): empty where the part lies outside the
    /// range, beyond the reach, or holds no foot by the change of g; the cone from the box of the centres where it lies
    /// apart from the box of `toward` and is no wider; otherwise the union of the cones of both halves, while
    /// `halvings` remain; where none remain, the cone of the part where it lies apart, every direction where it does
    /// not.
    ///
    /// Decision: the parts are those of the Bézier points of the centres ([`SpanIndex`]), not of the whole fit: the
    /// cone asks only of M, and every cut and bound of the thirteen coordinates of a cross section moved four times
    /// the numbers for the same three. The centres of a cut of the fit are the cut of its centres, the same convex
    /// combinations, so the cones keep their bits.
    ///
    /// # Cost
    /// The point and derivative of the centres and an arc sine per part, and per halving two cuts of the part
    /// ([`Segment::subdivided`]), no allocation.
    fn centres_cone(
        &self,
        part: &Segment<Vec3>,
        centres: Box3,
        toward: &Toward,
        halvings: usize,
    ) -> Option<NormalCone> {
        let (lo, hi) = (part.t0, part.t1);
        let (e0, e1) = toward.ends;
        let order = |a: f64, b: f64| compare_exact(a, b, "a part against the range of u, of the same parameter");
        if order(hi, e0) == Ordering::Less || order(lo, e1) == Ordering::Greater || beyond_reach(&centres, toward) {
            return None;
        }
        let holds = |e: f64| order(lo, e) != Ordering::Greater && order(e, hi) != Ordering::Greater;
        if !holds(e0) && !holds(e1) && holds_no_foot(part, toward) {
            return None;
        }
        let axis = toward.c - centres.center();
        let half = centres.diagonal() / 2.0;
        let (length, spread) = (axis.length(), half + toward.h);
        // Apart by more than the linear resolution: the directions between both boxes have a cone; within it a point of
        // the box may lie on M.
        let apart = match compare_with_tolerance(length, spread, LINEAR_RESOLUTION) {
            Comparison::Greater => true,
            Comparison::Less | Comparison::Within => false,
        };
        let cone = || {
            let direction = self.placement.apply_vector(axis * (1.0 / length)) * toward.sigma;
            NormalCone::rounded(direction, asin(spread / length))
        };
        let fine = compare_exact(
            half,
            toward.h,
            "the size of a part of the centres against that of the box: halving further only narrows the cone",
        ) != Ordering::Greater;
        if apart && fine {
            return Some(cone());
        }
        let m = (lo + hi) / 2.0;
        // A part so narrow that its middle rounds to an end has no halves.
        let inside = order(lo, m) == Ordering::Less && order(m, hi) == Ordering::Less;
        if halvings == 0 || !inside {
            return Some(if apart { cone() } else { NormalCone::all() });
        }
        let mut cone: Option<NormalCone> = None;
        for (a, b) in [(lo, m), (m, hi)] {
            let piece = part.subdivided(a, b);
            let half = piece
                .hull()
                .fold(Box3::empty(), |bounds, p| bounds.union(&Box3::from_point(p)));
            match self.centres_cone(&piece, half, toward, halvings - 1) {
                Some(next) if next.is_all() => return Some(next),
                Some(next) => cone = Some(cone.map_or(next, |c| c.merged(&next))),
                None => {}
            }
        }
        cone
    }

    /// True if every point of the surface over `range` within `space` lies on the boundary of the union of the balls
    /// over the range of u of `range`, so that [`BlendSurface::tube_distance`] over that range vanishes there (within
    /// the accuracy of the fit); false where that is not proven with at most `halvings` quarterings of the cells. Where
    /// the tube overlaps itself, a part of the surface lies inside the union, the tube distance is negative there, and
    /// a search by its zeros misses what cuts the surface there.
    ///
    /// A point s = M(u) + r · e of the circle at u (e a unit vector across M′(u)) lies inside the ball about the centre
    /// M(u′) only if |s − M(u′)| < r. The proof covers the surface over `range` with cells (the spans of the fit by the
    /// quarters of the turn, [`SurfaceEval::spans`]) and the centres with parts (the spans of the fit), and per cell
    /// with the ball about the point at its middle that holds the surface over it (radius L · h_u + R · h_v, with L a
    /// bound of |S_u| and R of |S_v| over the part, h_u and h_v the half widths of the cell):
    ///
    /// - A cell whose ball misses `space` needs no proof.
    /// - A part whose box of centres lies farther than r (and the linear resolution) from the ball holds no centre
    ///   within r of a point of the cell.
    /// - The other parts, and the cell itself, lie in an interval I of u. With a unit direction a (M′ at the middle of
    ///   the cell), m₁ the least a · M′ over I (the Bézier points of M′) and K a bound of e · M″ over I and the radius
    ///   vectors e of the cell (the Bézier points of M″ against the cone of those vectors,
    ///   [`NormalCone::largest_dot`]): for u, u′ in I and t = u′ − u, Δ = M(u′) − M(u) has a · Δ ≥ |t| · m₁, so |Δ| ≥
    ///   |t| · m₁, and e · Δ ≤ t² · K / 2, since e · M′(u) = 0 and the rest of Δ is the integral of (u′ − τ) · M″(τ).
    ///   So |s − M(u′)|² = r² − 2r · e · Δ + |Δ|² ≥ r² + t² · (m₁² − r · K) ≥ r² where r · K < m₁², which holds for
    ///   every K ≤ 0.
    ///
    /// Over a period of a closed blend the curve of the centres closes: the proof runs over one period, and the parts
    /// count in their copy nearest to the cell. A cell for which the proof fails is quartered (halved in u and v) with
    /// the parts of the centres halved alike, at most `halvings` times ([`TUBE_PROOF_HALVINGS`] for the whole proof,
    /// fewer for a caller that asks first whether the tube is proven cheaply); it declines once a level leaves
    /// half of the quarters open, where the failure is no matter of the size of the balls. The condition r · K < m₁²
    /// over an interval that holds the parts within the radius is the condition of a band without a fold
    /// (r · κ · cos θ < 1 on the arc, θ between e and the normal of the curve) with the turn of the curve over I to
    /// spare; the side of the curve away from its centre of curvature has K ≤ 0 and passes however tightly the curve
    /// bends. Where the surface comes within r of a far part of the curve (the tube overlaps itself), that part stays
    /// near the cells there however small they are, and I over both parts turns M′ against a, where m₁ fails.
    ///
    /// On the fit, e · M′(u) vanishes and |s − M(u)| equals r only within the accuracy of the fit; |s − M(u′)| then
    /// falls below |s − M(u)| by at most the square of that defect over m₁² − r · K, far below the accuracy, which the
    /// margin of the angular resolution in the comparison of r · K against m₁² keeps away from zero.
    ///
    /// Decision: a proof over balls and bounds of the fit, not the tube distance sampled on the surface. The tube
    /// distance is zero on the surface where the proof holds and below zero where it does not, and a sample shows only
    /// what it hits: two parts of the curve that come near each other over a millimetre overlap there only. Rejected:
    /// the band of a fold alone ([`BlendSurface::band_folds_with`]), which sees the local fold but not two far parts of
    /// the curve, and only at the knots.
    ///
    /// Decision: only the surface within `space`, the space a search covers; a search region of a blend may span its
    /// whole domain, chunks beyond the edge that wind around the curve again and overlap the core, of which a search
    /// within the space of the faces sees nothing. Rejected: the whole range, which declined such pairs for an overlap
    /// far from the faces.
    ///
    /// # Preconditions
    /// The radius is constant ([`BlendSurface::tube_radius`] is not empty); `range` is finite and not empty and lies in
    /// the domain; `space` is not empty.
    ///
    /// # Cost
    /// Per level the parts of the centres over the range (an allocation, a cut of a piece and its hodographs each, and
    /// a tree of their boxes), and per open cell within `space` an evaluation of the fit with its first derivative, a
    /// query of the tree and a pass over the parts, which holds the parts within the radius of the cell: their number
    /// doubles with every level. At most `halvings` levels after the first, each with four times the cells left open,
    /// fewer than half of them.
    pub fn on_its_tube(&self, range: Box2, space: &Box3, halvings: u32) -> bool {
        let r = self.tube_radius().unwrap_or_else(|| {
            panic!(
                "the proof of the tube needs a constant radius, the blend has {:?}",
                self.definition.section
            )
        });
        assert!(
            range.is_finite() && !range.is_empty() && !space.is_empty(),
            "the proof of the tube is asked over a finite range and a space, got {range:?} and {space:?}"
        );
        // Over a period of a closed blend the curve of the centres closes, and the proof runs over one period with the
        // parts taken around it; the rest of the range repeats it.
        let period = self.periods().0.filter(|&p| covers_period(range.min.x, range.max.x, p));
        let range = match period {
            Some(p) => Box2::new(range.min, Vec2::new(range.min.x + p, range.max.y)),
            None => range,
        };
        let of = ProofOf {
            r,
            period,
            space: space.transformed(&self.placement.inverse()),
        };
        let spans = self.centre_spans(range.min.x, range.max.x);
        let vs = self.spans(range).1;
        // A cell: the index of its part of the centres at its level and its range of v.
        let mut open: Vec<(usize, f64, f64)> = Vec::new();
        for i in 0..spans.len() {
            open.extend(vs.windows(2).map(|w| (i, w[0], w[1])));
        }
        for level in 0..=halvings {
            let parts = centres_parts(&spans, level);
            let tree = BoxTree::new(parts.iter().map(|part| part.centres).collect());
            let hulls = RunHulls::new(&parts);
            let asked = open.len();
            open.retain(|&cell| !self.cell_on_tube(cell, (&parts, &tree, &hulls), &of));
            if open.is_empty() {
                return true;
            }
            // Cells of a level quartered from those left open: where half of them stay open, the size of their balls is
            // not what fails, and the proof declines.
            if level > 0 && 2 * open.len() >= asked {
                return false;
            }
            open = open
                .iter()
                .flat_map(|&(i, v0, v1)| {
                    let m = (v0 + v1) / 2.0;
                    [(2 * i, v0, m), (2 * i, m, v1), (2 * i + 1, v0, m), (2 * i + 1, m, v1)]
                })
                .collect();
        }
        false
    }

    /// The spans of the fit over [u0, u1], cut to it: per span its chunk, the shift from the parameter of the chunk to
    /// that of the surface, and its ends in the parameter of the chunk; the parts of the centres of the first level of
    /// [`BlendSurface::on_its_tube`].
    ///
    /// # Cost
    /// The chunks over the range and their spans, an allocation.
    fn centre_spans(&self, u0: f64, u1: f64) -> Vec<(&SectionFit, f64, f64, f64)> {
        let mut out = Vec::new();
        for (fit, shift) in self.chunks_over(u0, u1) {
            let (lo, hi) = fit.spline.range();
            let a = larger_exact(
                lo,
                u0 - shift,
                "the range of a chunk cut to the range asked, of the same parameter",
            );
            let b = smaller_exact(
                hi,
                u1 - shift,
                "the range of a chunk cut to the range asked, of the same parameter",
            );
            if compare_exact(
                a,
                b,
                "the range of a chunk cut to the range asked, of the same parameter",
            ) != Ordering::Less
            {
                continue;
            }
            out.extend(fit.spline.spans(a, b).windows(2).map(|w| (fit, shift, w[0], w[1])));
        }
        // The spans of the chunks share their ends; ascending in u, so that the parts within a range of u are a run.
        out.sort_by(|x, y| {
            compare_exact(
                x.2 + x.1,
                y.2 + y.1,
                "starts of the spans of one fit, ends of spans that do not overlap",
            )
        });
        out
    }

    /// True if no point of the surface over the cell `cell` (the index of its part of the centres in `parts` and its
    /// range of v) within the space of `of` lies within r of a centre over the range of `parts`, see
    /// [`BlendSurface::on_its_tube`]; `tree` holds the boxes of the centres of `parts`, `hulls` those of their
    /// hodographs over runs.
    ///
    /// m₁ and K are first bounded from the boxes of the Bézier points of M′ and M″ over the whole run
    /// ([`RunHulls::over`]): m₁ from below by a · c − h, K from above by its bound at c plus [`DOT_BOUND_LIPSCHITZ`] ·
    /// h (c the centre of a box, h half its diagonal), less and plus a bound of their rounding. Both conditions only
    /// grow harder as m₁ falls and K grows, so where they hold for these bounds they hold for the least and the
    /// largest over the parts, and the cell is proven; only where they do not are the parts taken one by one.
    ///
    /// Decision: the bounds of the run before the pass over its parts. The parts within the radius of a cell are a run
    /// of about 2r over the length of a part, and the pass over them dominated the proof where the parts are short: a
    /// round r = 4 whose fit has 685 spans took 163 million instructions for the first level of its proof, 126 million
    /// with the bounds of the run; the rest is the query of the near parts that bounds the interval. The boxes of a run
    /// are found in O(1) from a table of the boxes of runs of 2ᵏ parts, and decide the same as the pass where they
    /// decide. Rejected: the least and the largest found exactly from a tree of the boxes, which visited more
    /// nodes than the pass saved on the rounds of crossed revolved arc segments.
    ///
    /// # Cost
    /// An evaluation of the fit with its first derivative, a query of the tree (an allocation), a pass over the near
    /// parts for the interval, two unions of boxes per copy; where the bounds of the run do not decide, a pass over the
    /// parts, three times around a period.
    fn cell_on_tube(
        &self,
        (i, v0, v1): (usize, f64, f64),
        (parts, tree, hulls): (&[CentresPart], &BoxTree, &RunHulls),
        of: &ProofOf,
    ) -> bool {
        let own = &parts[i];
        let (hu, hv) = ((own.b - own.a) / 2.0, (v1 - v0) / 2.0);
        let at = own.fit.spline.derivatives_at(own.a + hu, 1);
        let (point, slope) = (at[0], at[1]);
        let (s, c) = sin_cos(v0 + hv);
        let offset = point.x * c + point.y * s;
        let middle = point.centre + offset;
        let reach = own.speed * hu + own.radius * hv;
        // A distance of a point from a box against the reach of the cell: beyond it the cell lies outside the space.
        if compare_exact(
            of.space.distance_to(middle),
            reach,
            "a bound of a distance against the bound of the reach of the cell, both conservative",
        ) == Ordering::Greater
        {
            return true;
        }
        let order = |a: f64, b: f64| compare_exact(a, b, "ranges of u of one subdivision, of the same parameter");
        let shifts: &[f64] = match of.period {
            Some(p) => &[-p, 0.0, p],
            None => &[0.0],
        };
        let centre_u = own.lo + (own.hi - own.lo) / 2.0;
        let (mut lo, mut hi) = (own.lo, own.hi);
        let near_region = Box3::from_point(middle).expanded(reach + of.r + LINEAR_RESOLUTION);
        for part in tree.query(&near_region).into_iter().map(|k| &parts[k]) {
            // A distance against the radius with the linear resolution: within it a centre may lie within r of the
            // cell, and the part counts as near.
            let near = match compare_with_tolerance(part.centres.distance_to(middle) - reach, of.r, LINEAR_RESOLUTION) {
                Comparison::Greater => false,
                Comparison::Less | Comparison::Within => true,
            };
            if !near {
                continue;
            }
            // The copy of the part nearest to the cell along the parameter; a tie the first.
            let off = |shift: f64| ((part.lo + part.hi) / 2.0 + shift - centre_u).abs();
            let shift = shifts
                .iter()
                .copied()
                .reduce(|best, next| {
                    match compare_exact(
                        off(next),
                        off(best),
                        "offsets of copies of one part, the nearest of which",
                    ) {
                        Ordering::Less => next,
                        Ordering::Equal | Ordering::Greater => best,
                    }
                })
                .expect("a part has a copy");
            lo = smaller_exact(
                lo,
                part.lo + shift,
                "ends of parts of one subdivision, the outermost of which bounds them",
            );
            hi = larger_exact(
                hi,
                part.hi + shift,
                "ends of parts of one subdivision, the outermost of which bounds them",
            );
        }
        let rate = slope.centre;
        let speed = rate.length();
        let (Some(a), Some(e)) = (rate.normalized(), offset.normalized()) else {
            return false;
        };
        // The radius vectors of the cell about that at its middle: they change by at most the bounds of the changes of
        // S − M over the half widths, over its length; a chord of 2 or more makes no statement.
        let up = UpperBound::new;
        let chord = (up(own.turn) * up(hu) + up(own.radius) * up(hv))
            .over(LowerBound::length_over(Range::coordinates_of(offset)));
        let across = match compare_exact(
            chord.value(),
            2.0,
            "a bound of a chord against the diameter of the unit sphere",
        ) {
            Ordering::Less => NormalCone::new(e, (UpperBound::arcsine(chord.scaled(0.5)) * up(2.0)).value()),
            Ordering::Equal | Ordering::Greater => NormalCone::all(),
        };
        // The least speed along a against the speed at the middle with the angular resolution: within it M′ may turn
        // across a over the interval, and the bound fails.
        let forward = |least: f64| match classify(least, ANGULAR_RESOLUTION * speed) {
            Comparison::Greater => true,
            Comparison::Less | Comparison::Within => false,
        };
        // The parts ascend in u: those that reach into [lo, hi] are a run, per copy.
        let indices = |shift: f64| {
            let first = parts.partition_point(|part| order(part.hi + shift, lo) != Ordering::Greater);
            let count = parts[first..]
                .iter()
                .take_while(|part| order(part.lo + shift, hi) == Ordering::Less)
                .count();
            (first, first + count)
        };
        let run = |shift: f64| {
            let (first, end) = indices(shift);
            &parts[first..end]
        };
        // r · K against m₁², both squares of a speed, with the angular resolution relative to m₁²: within it the
        // margin of the proof is lost to the accuracy of the fit.
        let holds_with = |least: f64, bend: f64| match compare_with_tolerance(
            of.r * bend,
            least * least,
            ANGULAR_RESOLUTION * least * least,
        ) {
            Comparison::Less => true,
            Comparison::Within | Comparison::Greater => false,
        };
        let bound = across.dot_bound();
        // The bounds of the runs of all copies from their boxes, rounded towards failing.
        let (mut low, mut high) = (f64::INFINITY, f64::NEG_INFINITY);
        for &shift in shifts {
            let (first, end) = indices(shift);
            if first == end {
                continue;
            }
            let (rates, bends) = hulls.over(first, end);
            // a · q ≥ a · c − |a| h over the box of the rates about its centre c, h the farthest a corner lies from
            // it; on ranges and bounds rounded outward.
            let (middle, half) = about_centre(&rates);
            let along = Range::coordinates_of(a);
            let at = Range::coordinates_of(middle);
            let dot = along[0]
                .times(at[0])
                .plus(along[1].times(at[1]))
                .plus(along[2].times(at[2]));
            low = smaller_exact(
                LowerBound::new(dot.lo()).minus(UpperBound::length(a) * half).value(),
                low,
                "bounds of the runs of the copies, the least of which bounds them; a tie changes nothing",
            );
            // The bound of the cone at the centre of the box of the bends, rounded up, and its Lipschitz constant
            // times the reach of the box.
            let (middle, half) = about_centre(&bends);
            let spread = (UpperBound::new(DOT_BOUND_LIPSCHITZ) * half).value();
            high = larger_exact(
                Range::point(bound(middle)).plus(Range::point(spread)).hi(),
                high,
                "bounds of the runs of the copies, the largest of which bounds them; a tie changes nothing",
            );
        }
        if forward(low) && holds_with(low, high) {
            return true;
        }
        // The parts of a run from both ends inwards: M′ turns farthest from a at the ends of the interval, where the
        // bound fails first, and a cell that fails is left after a few parts, not after all.
        let outside_in = |n: usize| (0..n).map(move |k| if k % 2 == 0 { n - 1 - k / 2 } else { k / 2 });
        let mut least = f64::INFINITY;
        for &shift in shifts {
            let run = run(shift);
            for part in outside_in(run.len()).map(|k| &run[k]) {
                least = smallest_exact(
                    part.rates[..part.count].iter().map(|q| a.dot(*q)),
                    least,
                    "bounds of one interval, the least of which bounds it; a tie changes nothing",
                );
                if !forward(least) {
                    return false;
                }
            }
        }
        // K grows with every part, so a bound that fails fails for all of them: the parts from both ends inwards again,
        // where M″ turns most against the cell.
        let holds = |bend: f64| holds_with(least, bend);
        let mut bend = f64::NEG_INFINITY;
        for &shift in shifts {
            let run = run(shift);
            for part in outside_in(run.len()).map(|k| &run[k]) {
                bend = largest_exact(
                    part.bends[..part.count].iter().map(|&q| bound(q)),
                    bend,
                    "bounds of the vectors, the largest of which bounds them; a tie changes nothing",
                );
                if !holds(bend) {
                    return false;
                }
            }
        }
        holds(bend)
    }

    /// True if the curve M of the centres of the circles of this blend over the range `us` and that of `other` over
    /// `other_us` may come within `gap` of each other, in the world; false where they surely stay farther apart.
    ///
    /// The parts of both curves start as the spans of their fits over the ranges ([`BlendSurface::centre_spans`]), each
    /// pair with the boxes of the Bézier points of its centres, kept only where its boxes lie no farther apart than
    /// `gap`; level by level the curves are within the gap where the points at the middles of a pair are, and every
    /// other pair is halved at the part with the larger box, its halves kept alike. A pair whose parts are both no
    /// larger than `resolution` counts as within the gap, as does a level of more than [`CENTRES_GAP_PAIRS`] pairs: the
    /// curves run alongside each other within about the gap there.
    ///
    /// # Preconditions
    /// Both ranges are finite and not empty; `gap` ≥ 0; `resolution` > 0.
    ///
    /// # Cost
    /// The spans of both fits over their ranges (an allocation each), then per level and pair two boxes of Bézier
    /// points and two evaluations by de Casteljau; per level a few pairs about each place where the curves meet, about
    /// log₂(span / resolution) levels.
    pub fn centres_within(&self, us: Range, other: &BlendSurface, other_us: Range, gap: f64, resolution: f64) -> bool {
        assert!(
            compare_exact(resolution, 0.0, "a resolution as given, checked as the precondition") == Ordering::Greater,
            "the resolution of the test of two curves of centres is positive, got {resolution}"
        );
        let parts = |blend: &BlendSurface, range: Range| -> Vec<CentresPiece> {
            let (u0, u1) = range.ends();
            blend
                .centre_spans(u0, u1)
                .into_iter()
                .map(|(fit, _, a, b)| {
                    let part = fit.spline.segment_over(a, b);
                    let space = Box3::from_points(part.hull().map(|q| blend.placement.apply_point(q.centre)));
                    (part, space)
                })
                .collect()
        };
        // A bound of the distance of the curves over a pair against the gap: beyond it they stay apart there.
        let near = |sa: &Box3, sb: &Box3| {
            compare_exact(
                sa.distance_to_box(sb),
                gap,
                "a bound of a distance against the gap as given",
            ) != Ordering::Greater
        };
        let (ours, theirs) = (parts(self, us), parts(other, other_us));
        let mut pairs: Vec<(CentresPiece, CentresPiece)> = Vec::new();
        for a in &ours {
            for b in theirs.iter().filter(|b| near(&a.1, &b.1)) {
                pairs.push((*a, *b));
            }
        }
        let middle = |blend: &BlendSurface, part: &Segment<SectionPoint>| {
            blend
                .placement
                .apply_point(part.value_and_derivative((part.t0 + part.t1) / 2.0).0.centre)
        };
        let small = |space: &Box3| {
            compare_exact(
                space.diagonal(),
                resolution,
                "the size of a part against the resolution of the test, both as computed",
            ) != Ordering::Greater
        };
        while !pairs.is_empty() {
            if pairs.len() > CENTRES_GAP_PAIRS {
                return true;
            }
            let mut next = Vec::new();
            for ((a, sa), (b, sb)) in pairs {
                // A distance of two points of the curves against the gap: within it the curves come that near.
                if compare_exact(
                    middle(self, &a).dist(middle(other, &b)),
                    gap,
                    "a distance of two points of the curves against the gap as given",
                ) != Ordering::Greater
                    || (small(&sa) && small(&sb))
                {
                    return true;
                }
                let halve = |blend: &BlendSurface, part: &Segment<SectionPoint>| {
                    let m = (part.t0 + part.t1) / 2.0;
                    [part.subdivided(part.t0, m), part.subdivided(m, part.t1)].map(|half| {
                        let space = Box3::from_points(half.hull().map(|q| blend.placement.apply_point(q.centre)));
                        (half, space)
                    })
                };
                let ours_larger = compare_exact(
                    sa.diagonal(),
                    sb.diagonal(),
                    "sizes of the parts of a pair, the larger of which is halved; a tie halves ours",
                ) != Ordering::Less;
                if ours_larger {
                    next.extend(
                        halve(self, &a)
                            .into_iter()
                            .filter(|h| near(&h.1, &sb))
                            .map(|h| (h, (b, sb))),
                    );
                } else {
                    next.extend(
                        halve(other, &b)
                            .into_iter()
                            .filter(|h| near(&sa, &h.1))
                            .map(|h| ((a, sa), h)),
                    );
                }
            }
            pairs = next;
        }
        false
    }

    /// σ of [`BlendSurface::tube_distance`]: +1 where the normal of the surface points away from the centres of the
    /// circles, −1 where it points towards them; the same everywhere, because the surface keeps its orientation along
    /// the band. Read at the shoulder of the cross section at the middle of [t0, t1], where a cross section exists and
    /// the normal is radial (a ball touches the surface there), decided against the linear resolution over the radius.
    /// Kept with the placement, which a mirror turns ([`super::PlacedValues`]).
    ///
    /// # Cost
    /// On first use an evaluation of the fit with its first derivatives and of the normal; then a load.
    pub fn tube_side(&self) -> f64 {
        *self.placed.side.get_or_build(|| {
            let u = (self.definition.t0 + self.definition.t1) / 2.0;
            let normal = self.normal(u, 0.0);
            let radial = self.circle(u).x;
            let radius = radial.length();
            let side = match normal.side_within(radial * (1.0 / radius), radius, LINEAR_RESOLUTION) {
                Comparison::Greater => Some(1.0),
                Comparison::Less => Some(-1.0),
                Comparison::Within => None,
            };
            side.expect("the normal of a blend surface is radial at the shoulder of the middle of its range")
        })
    }
}

/// The place of [`BlendSurface::tube_place`] for `q` in the space of the definition with its foot u on the centres over
/// `us` and the circle there: (u, the nearest place of the circle) where u lies strictly inside `us` and q off the
/// centre.
fn place_on(q: Vec3, (u, circle): (f64, &SectionCircle), us: Range) -> Option<Vec2> {
    let (u0, u1) = us.ends();
    let inside = compare_exact(u0, u, "a foot within its range, of the same parameter") == Ordering::Less
        && compare_exact(u, u1, "a foot within its range, of the same parameter") == Ordering::Less;
    // On the centres the direction to the point, and with it the place on the circle, is not defined.
    let off = compare_exact(
        q.dist(circle.centre),
        0.0,
        "a length as computed: only 0 has no direction",
    ) == Ordering::Greater;
    (inside && off).then(|| Vec2::new(u, circle.nearest_place(q)))
}

/// True if the box of centres `centres` lies beyond the reach of `toward`, which holds every nearest centre of a point
/// of its box (see [`BlendSurface::tube_gradient_cone`]).
fn beyond_reach(centres: &Box3, toward: &Toward) -> bool {
    // A bound of a distance against the reach that holds every nearest centre: only a farther box holds none.
    compare_exact(
        centres.distance_to(toward.c),
        toward.reach,
        "a bound of a distance against the reach that holds every nearest centre",
    ) == Ordering::Greater
}

/// True if no point of the box of `toward` has its foot on M inside the part `part` of the centres: g(u, p) =
/// (p − M(u)) · M′(u) keeps its sign there, |g(m, c)| beyond the bound of its change over the part and the box (see
/// [`BlendSurface::tube_gradient_cone`]).
///
/// # Cost
/// The point and the derivative of the part at its middle and the bounds of its Bézier points and of those of its
/// hodograph, no allocation.
fn holds_no_foot(part: &Segment<Vec3>, toward: &Toward) -> bool {
    let w = (part.t1 - part.t0) / 2.0;
    let (centre, rate) = part.value_and_derivative(part.t0 + w);
    let speed = part.derivative_bound(Vec3::length);
    let bend = part.hodograph().derivative_bound(Vec3::length);
    let off = toward.c - centre;
    let far = off.length() + speed * w;
    let change = toward.h * speed + w * (speed * speed + far * bend);
    compare_exact(
        off.dot(rate).abs(),
        change,
        "the slope of the distance at the middle against the bound of its change: beyond it no foot lies in the part",
    ) == Ordering::Greater
}

/// A Lipschitz constant of the bound of [`NormalCone::dot_bound`] in its vector q, max(q∥, q∥ · cos γ) + |q⊥| · sin γ:
/// at most 1 for the part along the axis and 1 for the part across it. Depends on nothing else.
const DOT_BOUND_LIPSCHITZ: f64 = 2.0;

/// The centre c of `b` as computed and an upper bound of the distance of every point of the box from it: per
/// coordinate the farther end ([`Range::reach_from`]), their length rounded up.
fn about_centre(b: &Box3) -> (Vec3, UpperBound) {
    let c = b.center();
    let reach: [Range; 3] = std::array::from_fn(|k| {
        Range::point(
            Range::new(b.min.component(k), b.max.component(k))
                .reach_from(c.component(k))
                .value(),
        )
    });
    (c, UpperBound::length_over(reach))
}

/// The boxes of the Bézier points of M′ (`rates`) and of M″ (`bends`, as many as of M′) of the parts of a level of
/// [`BlendSurface::on_its_tube`] over runs of 2ᵏ parts: entry i of level k holds the parts i to i + 2ᵏ − 1, so that
/// the boxes of every run of parts are the union of two entries of one level ([`RunHulls::over`]).
///
/// Invariant: entry i of level k holds the points of the parts i to i + 2ᵏ − 1; level k has n − 2ᵏ + 1 entries.
/// Established by [`RunHulls::new`].
///
/// # Cost
/// Two boxes per part and level, about n · log₂ n entries of 96 bytes.
struct RunHulls {
    levels: Vec<Vec<(Box3, Box3)>>,
}

impl RunHulls {
    /// The table over the parts `parts`.
    ///
    /// # Cost
    /// A box of the points of each part and a union per entry; an allocation per level.
    fn new(parts: &[CentresPart]) -> RunHulls {
        let first: Vec<(Box3, Box3)> = parts
            .iter()
            .map(|part| {
                (
                    Box3::from_points(part.rates[..part.count].iter().copied()),
                    Box3::from_points(part.bends[..part.count].iter().copied()),
                )
            })
            .collect();
        let mut levels = vec![first];
        let mut width = 1;
        while 2 * width <= parts.len() {
            let below = levels.last().expect("the first level is there");
            let next = (0..=parts.len() - 2 * width)
                .map(|i| {
                    let (x, y) = (below[i], below[i + width]);
                    (x.0.union(&y.0), x.1.union(&y.1))
                })
                .collect();
            levels.push(next);
            width *= 2;
        }
        RunHulls { levels }
    }

    /// The boxes of M′ and of M″ over the parts [first, end).
    ///
    /// # Preconditions
    /// first < end ≤ n.
    ///
    /// # Cost
    /// Two unions of boxes.
    fn over(&self, first: usize, end: usize) -> (Box3, Box3) {
        assert!(
            first < end && end <= self.levels[0].len(),
            "a run of parts is not empty and lies in the level, got [{first}, {end})"
        );
        let level = (end - first).ilog2() as usize;
        let (x, y) = (self.levels[level][first], self.levels[level][end - (1 << level)]);
        (x.0.union(&y.0), x.1.union(&y.1))
    }
}

/// The parts of the curve of the centres over the spans `spans` ([`BlendSurface::centre_spans`]) at the level `level`
/// of [`BlendSurface::on_its_tube`]: each span halved `level` times at its middle (the halves of part i at index 2i and
/// 2i + 1 of the next level), with the box of its centres, the Bézier points of M′ and M″, and the bounds of the
/// speeds from the Bézier points of the fit over it ([`CentresPart`]), in the space of the definition.
///
/// # Cost
/// Per part a cut of a piece of the fit, its hodograph and that of the hodograph; an allocation.
fn centres_parts<'f>(spans: &[(&'f SectionFit, f64, f64, f64)], level: u32) -> Vec<CentresPart<'f>> {
    let mut ranges = spans.to_vec();
    for _ in 0..level {
        ranges = ranges
            .iter()
            .flat_map(|&(fit, shift, a, b)| {
                let m = (a + b) / 2.0;
                [(fit, shift, a, m), (fit, shift, m, b)]
            })
            .collect();
    }
    ranges
        .into_iter()
        .map(|(fit, shift, a, b)| {
            let part = fit.spline.segment_over(a, b);
            let hodograph = part.hodograph();
            let mut rates = [Vec3::ZERO; SEGMENT_CAPACITY];
            let mut bends = [Vec3::ZERO; SEGMENT_CAPACITY];
            let mut count = 0;
            for (slot, q) in rates.iter_mut().zip(hodograph.hull()) {
                *slot = q.centre;
                count += 1;
            }
            for (slot, q) in bends.iter_mut().zip(hodograph.hodograph().hull()) {
                *slot = q.centre;
            }
            CentresPart {
                fit,
                a,
                b,
                lo: a + shift,
                hi: b + shift,
                centres: Box3::from_points(part.hull().map(|q| q.centre)),
                rates,
                bends,
                count,
                speed: part.derivative_bound(|d: SectionPoint| d.centre.length() + d.largest_radius()),
                turn: part.derivative_bound(|d: SectionPoint| d.largest_radius()),
                radius: largest_exact(
                    part.hull().map(|q| q.largest_radius()),
                    0.0,
                    "radii of the Bézier points of one part, the largest of which bounds them; a tie changes nothing",
                ),
            }
        })
        .collect()
}

#[cfg(test)]
mod tests {
    use std::f64::consts::{PI, TAU};

    use pm_numerics::{Box2, Vec2};

    use super::super::tests::{box_round, closed_rim, folding, growing, rim_round};
    use super::*;
    use crate::surface::Surface;
    use crate::test_support::{motion, reflection};
    use pm_numerics::Transform;

    /// How close the tube distance comes to zero on the surface and to the distance from the surface near it: the
    /// accuracy of the fit, twice for the error between the places of measurement.
    const FIT_MATCH: f64 = 2.0 * pm_numerics::FIT_ACCURACY;

    /// The target of a projection, for the reference distances from the surface.
    const ACCURACY: f64 = CORRECTOR_TARGET;

    /// The blends of constant radius with the range of u their tube is asked over and places u inside it: straight,
    /// along a curved edge, around a closed edge, and towards the fold of `folding` at u = 4, extended to [0, 3.5].
    /// `surfaces` gives them in this order; one list of ranges and places for the surfaces the build makes
    /// ([`tubes`]) and the fixtures ([`fixture_tubes`]).
    fn tubes_of(surfaces: [BlendSurface; 4]) -> Vec<(BlendSurface, Range, Vec<f64>)> {
        let asked = [
            (Range::new(0.0, 10.0), vec![0.5, 3.3, 9.5]),
            (Range::new(0.0, 2.0), vec![0.3, 1.1, 1.8]),
            (Range::new(-1.0, 7.0), vec![0.0, 1.5, 3.0, 6.0]),
            (Range::new(0.0, 3.5), vec![0.5, 2.5, 3.2]),
        ];
        surfaces
            .into_iter()
            .zip(asked)
            .map(|(s, (us, places))| (s, us, places))
            .collect()
    }

    /// The blends of [`tubes_of`] as the build makes them.
    fn tubes() -> Vec<(BlendSurface, Range, Vec<f64>)> {
        tubes_of([box_round(), rim_round(), closed_rim(), folding().extended(0.0, 3.5)])
    }

    /// The blends of [`tubes_of`] as fixtures, for the tests of the parts of the evaluation that need them as data.
    fn fixture_tubes() -> Vec<(BlendSurface, Range, Vec<f64>)> {
        use super::super::fixtures;
        tubes_of([
            fixtures::box_round(),
            fixtures::rim_round(),
            fixtures::closed_rim(),
            fixtures::folding(),
        ])
    }

    /// The round of radius `r` of the rim of radius 5 of a cylinder about z with its top plane at height 3, over the
    /// whole turn: its centres run on the circle of radius 5 − r at height 3 − r, and for r beyond 2.5 the inner side
    /// of its circles reaches past the axis, into the balls on the far side of the rim.
    fn wide_rim(r: f64) -> BlendSurface {
        use super::super::BlendStart;
        use super::super::tests::{circular, seeds};
        use crate::blend::{BlendSupport, Law, NormalSide};
        use crate::circle::Circle;
        use crate::curve::Curve;
        use crate::cylinder::Cylinder;
        use crate::frame::Frame;
        use crate::plane::Plane;
        let frame = |origin: Vec3| Frame::new(origin, Vec3::Z, Vec3::X).expect("a frame");
        let top = Surface::Plane(Plane::new(frame(Vec3::new(0.0, 0.0, 3.0))));
        let mantle = Surface::Cylinder(Cylinder::new(frame(Vec3::ZERO), 5.0));
        let rim = Curve::Circle(Circle::new(frame(Vec3::new(0.0, 0.0, 3.0)), 5.0));
        BlendSurface::new(
            BlendSupport::Surface(mantle.clone(), NormalSide::Negative),
            BlendSupport::Surface(top.clone(), NormalSide::Negative),
            circular(Law::Constant(r)),
            rim.clone(),
            0.0,
            2.0 * PI,
            BlendStart::Edge(seeds(&mantle, &top, &rim, 0.0)),
        )
        .expect("a cross section everywhere")
    }

    /// A space that holds every surface of the tests.
    fn everywhere() -> Box3 {
        Box3::new(Vec3::new(-100.0, -100.0, -100.0), Vec3::new(100.0, 100.0, 100.0))
    }

    /// The arc of the circles of `s` between its contact points at the middle of `us`, a range of v.
    fn arc(s: &BlendSurface, us: Range) -> (f64, f64) {
        let section = s.section_at((us.lo() + us.hi()) / 2.0).expect("a cross section");
        let (a, b) = (section.contacts[0].v, section.contacts[1].v);
        (a.min(b), a.max(b))
    }

    /// The largest depth of the surface over `range` inside the balls of its tube over its range of u: the least tube
    /// distance, times σ, at a grid of points, which is 0 on the boundary of the union and negative inside it.
    fn deepest(s: &BlendSurface, range: Box2) -> f64 {
        let us = Range::new(range.min.x, range.max.x);
        let steps = 48;
        let mut least = f64::INFINITY;
        for i in 0..=steps {
            for j in 0..=steps {
                let u = range.min.x + (range.max.x - range.min.x) * f64::from(i) / f64::from(steps);
                let v = range.min.y + (range.max.y - range.min.y) * f64::from(j) / f64::from(steps);
                least = least.min(s.tube_distance(s.eval(u, v), us).0 * s.tube_side());
            }
        }
        least
    }

    #[test]
    fn a_surface_whose_tube_does_not_overlap_itself_lies_on_it_and_its_tube_distance_vanishes_there() {
        // The general case against the special one: where the proof holds, the tube distance vanishes on a grid over
        // the surface.
        for (s, us, _) in tubes() {
            let (v0, v1) = arc(&s, us);
            for (lo, hi) in [(v0, v1), (-PI, PI)] {
                let range = Box2::new(Vec2::new(us.lo(), lo), Vec2::new(us.hi(), hi));
                assert!(
                    s.on_its_tube(range, &everywhere(), TUBE_PROOF_HALVINGS),
                    "{us:?} over [{lo}, {hi}]"
                );
                assert!(deepest(&s, range) > -FIT_MATCH, "{us:?} over [{lo}, {hi}]");
            }
        }
        // A round wider than half the rim: its centres curve more tightly than its radius, but its arc lies on the side
        // away from their centre of curvature, where no ball reaches.
        let wide = wide_rim(3.0);
        let us = Range::new(0.0, 2.0 * PI);
        let (v0, v1) = arc(&wide, us);
        let range = Box2::new(Vec2::new(0.0, v0), Vec2::new(2.0 * PI, v1));
        assert!(wide.on_its_tube(range, &everywhere(), TUBE_PROOF_HALVINGS));
        assert!(deepest(&wide, range) > -FIT_MATCH);
    }

    #[test]
    fn a_surface_inside_the_balls_of_its_own_tube_is_not_proven() {
        // The whole circles of the wide round: their inner side passes the axis, inside the balls of the far side.
        let wide = wide_rim(3.0);
        let range = Box2::new(Vec2::new(0.0, -PI), Vec2::new(2.0 * PI, PI));
        assert!(deepest(&wide, range) < -0.5, "the tube overlaps itself");
        assert!(!wide.on_its_tube(range, &everywhere(), TUBE_PROOF_HALVINGS));
        // Within a space beside the rim, which the inner sides of the circles do not reach, it is proven: the overlap
        // lies beyond it.
        let beside = Box3::new(Vec3::new(4.0, -10.0, -10.0), Vec3::new(10.0, 10.0, 10.0));
        assert!(wide.on_its_tube(range, &beside, TUBE_PROOF_HALVINGS));
        // A part of the turn far from the overlap is proven again.
        let (v0, v1) = arc(&wide, Range::new(0.0, 1.0));
        assert!(wide.on_its_tube(
            Box2::new(Vec2::new(0.0, v0), Vec2::new(1.0, v1)),
            &everywhere(),
            TUBE_PROOF_HALVINGS,
        ));
    }

    #[test]
    fn the_boxes_of_a_run_of_parts_hold_the_points_of_its_parts_and_no_more() {
        // The special case against the general one: the boxes from the table against those of the points of the run.
        for (s, us, _) in fixture_tubes() {
            let spans = s.centre_spans(us.lo(), us.hi());
            for level in 0..=2 {
                let parts = centres_parts(&spans, level);
                let hulls = RunHulls::new(&parts);
                let n = parts.len();
                let runs = [(0, n), (0, 1), (n / 3, n / 3 + 3), (1, n), (n - 1, n)];
                for (first, end) in runs.into_iter().filter(|&(first, end)| first < end && end <= n) {
                    let points = |bends: bool| {
                        Box3::from_points(parts[first..end].iter().flat_map(|p| {
                            let all = if bends { &p.bends } else { &p.rates };
                            all[..p.count].iter().copied()
                        }))
                    };
                    let (rates, bends) = hulls.over(first, end);
                    assert_eq!(rates, points(false), "{us:?} level {level} [{first}, {end})");
                    assert_eq!(bends, points(true), "{us:?} level {level} [{first}, {end})");
                }
            }
        }
    }

    #[test]
    fn a_tube_proven_with_fewer_halvings_is_proven_with_more() {
        for (s, us, _) in tubes() {
            let (v0, v1) = arc(&s, us);
            for (lo, hi) in [(v0, v1), (-PI, PI)] {
                let range = Box2::new(Vec2::new(us.lo(), lo), Vec2::new(us.hi(), hi));
                let proven: Vec<bool> = (0..=TUBE_PROOF_HALVINGS)
                    .map(|h| s.on_its_tube(range, &everywhere(), h))
                    .collect();
                for w in proven.windows(2) {
                    assert!(!w[0] || w[1], "{us:?} over [{lo}, {hi}]: {proven:?}");
                }
            }
        }
        // The whole turn of the band towards its fold needs finer cells than those of the spans.
        let (s, us) = (folding().extended(0.0, 3.5), Range::new(0.0, 3.5));
        let range = Box2::new(Vec2::new(us.lo(), -PI), Vec2::new(us.hi(), PI));
        assert!(!s.on_its_tube(range, &everywhere(), 0));
        assert!(s.on_its_tube(range, &everywhere(), TUBE_PROOF_HALVINGS));
        // A tube that overlaps itself is proven with no number of halvings.
        let wide = wide_rim(3.0);
        let range = Box2::new(Vec2::new(0.0, -PI), Vec2::new(2.0 * PI, PI));
        assert!((0..=TUBE_PROOF_HALVINGS).all(|h| !wide.on_its_tube(range, &everywhere(), h)));
    }

    #[test]
    fn a_varying_radius_has_no_tube() {
        assert_eq!(growing().tube_radius(), None);
        assert_eq!(rim_round().tube_radius(), Some(1.0));
    }

    #[test]
    fn the_tube_distance_vanishes_on_the_surface_and_is_its_signed_distance_near_it() {
        // On the surface zero, the gradient the normal there; off it along the normal by less than the radius, the
        // distance from the surface over the whole turn with the sign of the side of the normal.
        for (s, us, places) in tubes() {
            let r = s.tube_radius().expect("a constant radius");
            for &u in &places {
                for v in [-2.8, -1.0, 0.0, 0.6, 2.0, 3.0] {
                    let on = s.eval(u, v);
                    let n = s.normal(u, v);
                    let (d, gradient) = s.tube_distance(on, us);
                    assert!(d.abs() < FIT_MATCH, "{d} at ({u}, {v})");
                    assert!(
                        gradient.dot(n) > 1.0 - 1e-6,
                        "the gradient {gradient:?} is the normal {n:?}"
                    );
                    for offset in [0.3 * r, -0.4 * r, 0.05 * r] {
                        let p = on + n * offset;
                        let (d, _) = s.tube_distance(p, us);
                        let region = Box2::new(Vec2::new(us.lo(), -PI), Vec2::new(us.hi(), PI));
                        let (_, distance) = s.nearest(p, region, ACCURACY);
                        assert!((d - offset).abs() < FIT_MATCH, "{d} at {offset} off ({u}, {v})");
                        assert!((d.abs() - distance).abs() < FIT_MATCH, "{d} against {distance}");
                    }
                }
            }
        }
    }

    #[test]
    fn the_tube_distance_is_one_lipschitz_with_a_unit_gradient_of_its_slope() {
        for (s, us, places) in tubes() {
            let mut points = Vec::new();
            for &u in &places {
                let centre = s.circle(u).centre;
                for (i, step) in [
                    Vec3::new(0.7, -0.2, 0.4),
                    Vec3::new(-0.3, 1.1, 0.5),
                    Vec3::new(2.0, 0.5, -3.0),
                ]
                .into_iter()
                .enumerate()
                {
                    points.push(centre + step * (i as f64 + 0.5));
                }
            }
            for &p in &points {
                let (d, gradient) = s.tube_distance(p, us);
                assert!((gradient.length() - 1.0).abs() < 1e-12, "a unit gradient at {p:?}");
                let h = 1e-6;
                let (ahead, _) = s.tube_distance(p + gradient * h, us);
                assert!(
                    ((ahead - d) / h - 1.0).abs() < 1e-3,
                    "the slope along the gradient at {p:?}"
                );
                for &q in &points {
                    let (e, _) = s.tube_distance(q, us);
                    assert!((d - e).abs() <= p.dist(q) + 1e-9, "Lipschitz between {p:?} and {q:?}");
                }
            }
        }
    }

    #[test]
    fn the_foot_on_the_centres_is_that_of_a_dense_walk() {
        for (s, us, places) in tubes() {
            for &u in &places {
                for p in [
                    s.eval(u, 0.4) + Vec3::new(0.5, 2.0, -1.0),
                    s.circle(u).centre,
                    Vec3::new(9.0, -4.0, 2.0),
                ] {
                    let (foot, distance) = s.spine_foot(p, us, ACCURACY);
                    assert!(us.lo() <= foot && foot <= us.hi(), "{foot} in {us:?}");
                    let walk = 20_000;
                    let least = (0..=walk)
                        .map(|k| p.dist(s.circle(us.lo() + (us.hi() - us.lo()) * k as f64 / walk as f64).centre))
                        .fold(f64::INFINITY, f64::min);
                    assert!(distance <= least + 1e-9, "{p:?}: {distance} against {least}");
                }
            }
        }
    }

    #[test]
    fn the_cone_of_gradients_holds_the_gradients_over_its_box() {
        // Boxes about points off the surface on both sides, near and far, and one about a centre, which has no
        // statement: every gradient of a grid over the box lies in the cone.
        for (s, us, places) in tubes() {
            let r = s.tube_radius().expect("a constant radius");
            for &u in &places {
                let on = s.eval(u, 0.5);
                let n = s.normal(u, 0.5);
                for (offset, size) in [(0.5 * r, 0.1 * r), (-0.5 * r, 0.2 * r), (3.0 * r, r), (0.0, 0.05 * r)] {
                    let centre = on + n * offset;
                    let bounds = Box3::new(
                        centre - Vec3::new(size, size, size),
                        centre + Vec3::new(size, size, size),
                    );
                    let cone = s.tube_gradient_cone(&bounds, us);
                    assert!(
                        offset == 0.0 || !cone.is_all(),
                        "a box off the centres has a statement at {u}, {offset}"
                    );
                    let steps = 4;
                    for i in 0..=steps {
                        for j in 0..=steps {
                            for k in 0..=steps {
                                let t = Vec3::new(i as f64, j as f64, k as f64) * (1.0 / steps as f64);
                                let span = bounds.max - bounds.min;
                                let p = bounds.min + Vec3::new(span.x * t.x, span.y * t.y, span.z * t.z);
                                let (_, gradient) = s.tube_distance(p, us);
                                assert!(cone.contains(gradient), "{gradient:?} at {p:?} in {cone:?}");
                            }
                        }
                    }
                }
                let at_centre = Box3::new(s.circle(u).centre - Vec3::X * 0.01, s.circle(u).centre + Vec3::X * 0.01);
                assert!(
                    s.tube_gradient_cone(&at_centre, us).is_all(),
                    "a box on the centres has no statement"
                );
            }
        }
    }

    #[test]
    fn the_place_on_the_tube_is_that_of_the_nearest_point_of_the_surface() {
        // The special case against the general one: off the surface along its normal the place is the place of the
        // point, and |d| the distance from the surface found by its projection; beyond the ends of the range there is
        // none.
        for (s, us, places) in tubes() {
            let r = s.tube_radius().expect("a constant radius");
            for &u in &places {
                for v in [-1.0, 0.0, 0.6, 2.0] {
                    for offset in [0.3 * r, -0.4 * r, 2.0 * r] {
                        let p = s.eval(u, v) + s.normal(u, v) * offset;
                        let place = s.tube_place(p, us).expect("a foot inside the range");
                        // The normal of the fit is off the radius of the exact ball by up to the accuracy of the fit
                        // over the radius, and the offset moves the point by that angle times its lever, which the
                        // place carries along the centres (of speed at least 1 here) and around the circle.
                        let tolerance = (1.0 + offset.abs() / r) * FIT_MATCH;
                        // The closed tube goes around once per turn of u.
                        let shift = (place.x - u).rem_euclid(TAU);
                        assert!(shift.min(TAU - shift) < tolerance, "u {} against {u}", place.x);
                        let turn = (place.y - v).rem_euclid(TAU);
                        assert!(turn.min(TAU - turn) < tolerance, "v {} against {v}", place.y);
                        let region = Box2::new(Vec2::new(us.lo(), v - 0.5), Vec2::new(us.hi(), v + 0.5));
                        let (_, distance) = s.nearest(p, region, ACCURACY);
                        assert!((s.tube_distance(p, us).0.abs() - distance).abs() < FIT_MATCH);
                        // Both from one foot are the same values.
                        assert_eq!(s.tube_distance_and_place(p, us), (s.tube_distance(p, us), Some(place)));
                    }
                }
            }
            // Beyond the end along the centres, where the ball at the end is nearest; a closed tube over more than a
            // turn has no end there.
            if !s.is_closed() {
                let (_, end) = us.ends();
                let beyond = s.circle(end).centre * 2.0 - s.circle(end - 0.01).centre;
                assert_eq!(s.tube_place(beyond, us), None, "beyond the end of the range");
                assert_eq!(
                    s.tube_distance_and_place(beyond, us),
                    (s.tube_distance(beyond, us), None)
                );
            }
        }
    }

    #[test]
    fn two_curves_of_centres_come_within_a_gap_where_their_samples_do() {
        // The rim round and a copy of it moved along its axis by 0.5 and across it, so that the curves of centres,
        // circles of radius 4, cross where the copy dips through the plane of the first: the general case of a dense
        // walk over both curves gives the least distance, against which the test is checked.
        let a = rim_round();
        let us = Range::new(0.0, 2.0);
        let least = |b: &BlendSurface| {
            let walk = 400;
            let at =
                |s: &BlendSurface, k: usize| s.circle(us.lo() + (us.hi() - us.lo()) * k as f64 / walk as f64).centre;
            (0..=walk)
                .flat_map(|i| (0..=walk).map(move |j| (i, j)))
                .map(|(i, j)| at(&a, i).dist(at(b, j)))
                .fold(f64::INFINITY, f64::min)
        };
        let moved = |t: Transform| match a.transformed(&t) {
            Surface::Blend(b) => (*b).clone(),
            _ => unreachable!("a transformed blend stays a blend"),
        };
        let lifted = moved(Transform::from_translation(Vec3::new(0.0, 0.0, 0.5)));
        let tilted = moved(Transform::from_rotation(
            Vec3::new(1.0, 1.0, 0.0).normalized().expect("not zero"),
            0.3,
        ));
        for b in [lifted, tilted] {
            let d = least(&b);
            // Within the spacing of the walk, a few hundredths, of its least distance.
            let spacing = 0.05;
            assert!(
                a.centres_within(us, &b, us, d + spacing, 1e-5),
                "within {d} + {spacing}"
            );
            if d > spacing {
                assert!(
                    !a.centres_within(us, &b, us, d - spacing, 1e-5),
                    "beyond {d} − {spacing}"
                );
            }
        }
        // A curve meets itself.
        assert!(a.centres_within(us, &a, us, 0.0, 1e-5));
    }

    /// The round of radius `r` of the edge of `box_round` built the other way: along the edge from x = 10 towards
    /// x = 0, the supports swapped (the same surfaces, bit for bit), over `range`.
    fn box_round_against(r: f64, range: (f64, f64)) -> BlendSurface {
        use super::super::BlendStart;
        use super::super::tests::{circular, seeds};
        use crate::blend::{BlendSupport, Law, NormalSide};
        use crate::curve::Curve;
        use crate::line::Line;
        use crate::test_support::plane;
        let top = plane(Vec3::new(0.0, 0.0, 10.0), Vec3::Z);
        let front = plane(Vec3::ZERO, -Vec3::Y);
        let edge = Curve::Line(Line::new(Vec3::new(10.0, 0.0, 10.0), -Vec3::X));
        BlendSurface::new(
            BlendSupport::Surface(top.clone(), NormalSide::Negative),
            BlendSupport::Surface(front.clone(), NormalSide::Negative),
            circular(Law::Constant(r)),
            edge.clone(),
            range.0,
            range.1,
            BlendStart::Edge(seeds(&top, &front, &edge, range.0)),
        )
        .expect("a cross section everywhere")
    }

    #[test]
    fn blends_of_one_ball_between_the_same_supports_lie_on_one_tube() {
        let along = box_round();
        let against = box_round_against(2.0, (1.0, 7.0));
        assert!(along != against, "two definitions");
        assert!(along.rolls_same_ball(&against) && against.rolls_same_ball(&along));
        assert!(along.rolls_same_ball(&along), "a blend rolls its own ball");
        // The special case against the general one: every point of the one lies on the tube of the other, over the
        // range of the edge they share (x from 3 to 9).
        let us = Range::new(1.0, 7.0);
        for u in [3.5, 5.0, 8.5] {
            for v in [-2.0, -0.7, 0.0, 0.7, 2.5] {
                let (d, _) = against.tube_distance(along.eval(u, v), us);
                assert!(d.abs() < FIT_MATCH, "{d} at ({u}, {v})");
            }
        }
    }

    #[test]
    fn another_radius_other_supports_a_varying_radius_or_another_placement_roll_another_ball() {
        let along = box_round();
        assert!(!along.rolls_same_ball(&box_round_against(3.0, (0.0, 10.0))));
        assert!(!along.rolls_same_ball(&rim_round()));
        assert!(!growing().rolls_same_ball(&growing()), "a varying radius has no tube");
        let Surface::Blend(moved) = along.transformed(&motion()) else {
            unreachable!("a transformed blend stays a blend")
        };
        assert!(!along.rolls_same_ball(&moved));
    }

    #[test]
    fn a_placed_tube_is_the_tube_placed() {
        let s = rim_round();
        let us = Range::new(0.0, 2.0);
        for t in [motion(), reflection()] {
            let placed = s.transformed(&t);
            let Surface::Blend(b) = &placed else {
                unreachable!("a transformed blend stays a blend")
            };
            for p in [s.eval(1.1, 0.3) + Vec3::new(0.2, 0.1, 0.3), s.eval(0.4, -1.0) * 1.05] {
                let (d, gradient) = s.tube_distance(p, us);
                let (e, moved) = b.tube_distance(t.apply_point(p), us);
                assert!((d.abs() - e.abs()).abs() < 1e-9, "{d} against {e}");
                assert!(
                    (moved * e.signum()).dist(t.apply_vector(gradient) * d.signum()) < 1e-6,
                    "the gradient placed at {p:?}"
                );
            }
        }
    }
}
