//! The results and errors of intersections and distances.

use std::cmp::Ordering;

use pm_geometry::{Curve, DomainLimit, PCurve, representative_from};
use pm_numerics::{
    Box2, Box3, Range, Vec2, Vec3, compare_exact, floored_tolerance, larger_exact, same_parameter, smaller_exact,
};

/// How two objects meet at a point or along a branch.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum Contact {
    /// The objects cross.
    Transversal,
    /// The objects only touch.
    Tangential,
}

/// Why an intersection failed. A failure, not a bug: the caller reports the pair.
///
/// Only the variants the existing intersections produce are present. Contact of two traced surfaces is no failure:
/// the search uses `Coincident` and `Tangential` only to end itself at a classification, and makes them its result
/// (a region where the surfaces lie on each other, an undecided region); a caller sees them from the questions it
/// asks of the results, as a face that lies on another over a stretch.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum IntersectionError {
    /// The solver finds no point near `near`.
    NotConverged(Vec3),
    /// The objects lie on each other near `near` without a known boundary that bounds the region.
    Coincident(Vec3),
    /// Only between surfaces: they touch near `near` along a curve that neither a closed form nor a known branch
    /// gives. Within the search of two surfaces only, which ends at it and makes it an undecided region.
    Tangential(Vec3),
    /// The intersection near `near` needs what the kernel does not have yet: a curve in the parameter plane fitted
    /// to a curve on a procedural surface (an extrusion), or branches of an intersection of surfaces that cross. A failure the caller reports
    /// like any other, so that a model with such a pair fails visibly instead of silently.
    Unsupported(Vec3),
}

impl IntersectionError {
    /// Where the intersection failed.
    pub fn near(&self) -> Vec3 {
        match *self {
            IntersectionError::NotConverged(p)
            | IntersectionError::Coincident(p)
            | IntersectionError::Tangential(p)
            | IntersectionError::Unsupported(p) => p,
        }
    }
}

/// The result of a check of the largest distance.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum DistanceCheck {
    /// The largest distance found is at most the tolerance.
    Within(f64),
    /// At least the point `at` lies farther than the tolerance, at `distance`; the search stops at the first.
    Exceeds(Vec3, f64),
}

/// How the points of a surface that a caller counts lie on another surface
/// ([`crate::GeometricAlgorithmsSurface::lying_at`]), e.g. the points two faces have in common.
///
/// # Cost
/// 40 bytes, `Copy`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Lying {
    /// A counted point lies farther than the tolerance.
    Apart,
    /// No counted point lies farther than the tolerance. The first counted point, as its parameters on the surface and
    /// those of its foot on the other.
    On(Vec2, Vec2),
    /// No point is counted: nothing in common.
    NoCommonPoint,
}

/// How far a search for the first counted point goes on once it has one
/// ([`crate::GeometricAlgorithmsSurface::lying_at`]).
///
/// # Cost
/// 1 byte, `Copy`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Verify {
    /// Every further counted point is measured too, and one lying farther than the tolerance makes the surfaces
    /// apart.
    EveryPoint,
    /// The first counted point ends the search: the surfaces are known to be one set of points (equal definitions),
    /// so that every counted point lies on the other surface.
    FirstCounted,
}

/// A point where two curves cross or touch.
///
/// # Cost
/// 48 bytes.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct CurvePoint {
    /// The parameter on the first curve (self).
    pub t: f64,
    /// The parameter on the second curve (other).
    pub s: f64,
    /// The point, on the first curve.
    pub position: Vec3,
    /// Transversal: the curves cross; tangential: they only touch.
    pub contact: Contact,
}

/// A section on which the first curve over [t0, t1] and the second over [s0, s1] lie on each other within the
/// tolerance.
///
/// Invariant: t0 < t1; s0 and s1 are the parameters of the second curve at the start and the end of the section of
/// the first, each in the range the second curve was intersected over, so s0 > s1 exactly when the curves run in
/// opposite directions, except where the section crosses the end of the range of a closed second curve: then s1 lies
/// past the seam, and [`CurveOverlap::second_range`] gives the range of the section on the second curve.
///
/// # Cost
/// 48 bytes.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct CurveOverlap {
    /// Start of the section on the first curve.
    pub t0: f64,
    /// End of the section on the first curve.
    pub t1: f64,
    /// Parameter of the second curve at the start of the section of the first.
    pub s0: f64,
    /// Parameter of the second curve at the end of the section of the first.
    pub s1: f64,
    /// True if both curves run through the section in the same direction.
    pub same_direction: bool,
    /// Largest distance of the curves in the section, from the check of the largest distance, as measured (0 where
    /// the curves are the same); [`CurveOverlap::tolerance`] is the tolerance of the section.
    pub deviation: f64,
}

impl CurveOverlap {
    /// The tolerance of the section: its stored deviation, at least the linear resolution, the lower bound of every
    /// tolerance. The one place of this rule for every question asked of the section with a tolerance, e.g. the
    /// tolerance of an edge made from it.
    ///
    /// # Cost
    /// O(1).
    pub fn tolerance(&self) -> f64 {
        floored_tolerance(self.deviation)
    }

    /// The range of the section on the second curve, ascending: from s0 in the direction of the section (along the
    /// second curve if both run the same way, otherwise against it) to s1. On a closed second curve with the period
    /// `period`, s1 is moved by periods to the representative that the section reaches from s0 in that direction,
    /// within one turn, so that a section across the seam of the range of the second curve is one range; otherwise
    /// it is [s0, s1] or [s1, s0]. The direction decides, not the length of the section on the first curve: the
    /// parameters of two curves that lie on each other need not run at the same speed.
    ///
    /// # Preconditions
    /// `period`, if given, is positive and finite.
    ///
    /// # Cost
    /// O(1).
    pub fn second_range(&self, period: Option<f64>) -> (f64, f64) {
        let end = match period {
            Some(p) => {
                assert!(
                    compare_exact(p, 0.0, "a period, whose sign is a precondition checked as given")
                        == Ordering::Greater
                        && p.is_finite(),
                    "a period is positive and finite, got {p}"
                );
                if self.same_direction {
                    // A section is longer than the tolerance, so an end at s0 itself, within the parameter
                    // resolution, is a whole turn.
                    let end = representative_from(self.s1, self.s0, p);
                    if same_parameter(end, self.s0) { self.s0 + p } else { end }
                } else {
                    representative_from(self.s1, self.s0 - p, p)
                }
            }
            None => self.s1,
        };
        (
            smaller_exact(self.s0, end, "the ends of a section, ordered; a tie changes nothing"),
            larger_exact(self.s0, end, "the ends of a section, ordered; a tie changes nothing"),
        )
    }
}

/// The result of the intersection of two curves.
///
/// Invariant: `points` ascend by t, `overlaps` by t0, and they do not overlap each other; no point lies in an
/// overlap (its ends included, which the overlap reports itself), and where two points lie within the tolerance of each
/// other, one of the curves goes away and comes back between them (the sides of a sharp turn across the other curve):
/// it passes the place twice, once in each point. Established by the intersection.
///
/// # Cost
/// 48 bytes plus 48 bytes per point and per overlap on the heap.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct CurveIntersection {
    /// Points where the curves cross or touch, ascending by t.
    pub points: Vec<CurvePoint>,
    /// Sections where the curves lie on each other, ascending by t0.
    pub overlaps: Vec<CurveOverlap>,
}

impl CurveIntersection {
    /// The same intersection with the roles of the curves swapped: t and s exchanged, the sections stated on the other
    /// curve (reversed where the curves run oppositely), sorted again.
    pub fn swapped(&self) -> CurveIntersection {
        let mut points: Vec<CurvePoint> = self
            .points
            .iter()
            .map(|p| CurvePoint { t: p.s, s: p.t, ..*p })
            .collect();
        points.sort_by(|a, b| {
            compare_exact(
                a.t,
                b.t,
                "parameters of points, sorted exactly: a tolerance would not be transitive",
            )
        });
        let mut overlaps: Vec<CurveOverlap> = self
            .overlaps
            .iter()
            .map(|o| {
                if o.same_direction {
                    CurveOverlap {
                        t0: o.s0,
                        t1: o.s1,
                        s0: o.t0,
                        s1: o.t1,
                        ..*o
                    }
                } else {
                    CurveOverlap {
                        t0: o.s1,
                        t1: o.s0,
                        s0: o.t1,
                        s1: o.t0,
                        ..*o
                    }
                }
            })
            .collect();
        overlaps.sort_by(|a, b| {
            compare_exact(
                a.t0,
                b.t0,
                "starts of sections, sorted exactly: a tolerance would not be transitive",
            )
        });
        CurveIntersection { points, overlaps }
    }
}

/// How a result of an intersection was decided: from what the objects are, or within the tolerance. A result
/// [`Origin::Within`] is a statement about the tolerance model, not about the exact objects, and a caller may tell the
/// two apart.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Origin {
    /// Known from the construction without a measurement: a relation of the objects (a curve that lies on a surface
    /// because it was made on it), a hint of the caller, or a contact of a closed form that does not depend on the
    /// tolerance (a clearly transversal crossing inside the range).
    Constructed,
    /// Decided against the tolerance, also by a closed form (a touch, a section, a curve that ends within the
    /// tolerance of a surface): `gap` holds the signed distance of the objects at the point or over the part, an
    /// enclosure rounded outward where the band or a closed form decided it (its value or its distance widened by the
    /// accuracy), and the value as measured where the probes did.
    Within(Range),
}

/// A point where a curve pierces or touches a surface.
///
/// # Cost
/// 96 bytes.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct CurveSurfacePoint {
    /// The parameter on the curve.
    pub t: f64,
    /// The parameters on the surface.
    pub uv: Vec2,
    /// The point, on the curve.
    pub position: Vec3,
    /// Transversal: the curve pierces the surface; tangential: it only touches.
    pub contact: Contact,
    /// The parameters of the curve about the point over which it lies within the tolerance of the surface, the part of
    /// the band that holds it where the band decided it: for a crossing the uncertainty of its place, τ / sin θ along
    /// the curve to each side (θ the angle of the curve with the surface), for a touch its zone. The parameter of the
    /// point alone where a closed form or the probes give it.
    pub zone: Range,
    /// How the point was decided.
    pub origin: Origin,
}

/// A section on which the curve over [t0, t1] lies on the surface within the tolerance.
///
/// Invariant: t0 < t1; `pcurve` is the curve on the surface with the parameter of the curve, within `deviation` of
/// it. Established by the intersection.
///
/// # Cost
/// About 96 bytes.
#[derive(Clone, Debug, PartialEq)]
pub struct CurveSurfaceSection {
    /// Start of the section on the curve.
    pub t0: f64,
    /// End of the section on the curve.
    pub t1: f64,
    /// The curve on the surface, in the parameter of the curve.
    pub pcurve: PCurve,
    /// Largest distance of the curve from the surface in the section, as the construction measures it (0 where the
    /// curve lies on the surface exactly); [`CurveSurfaceSection::tolerance`] is the tolerance of the section.
    pub deviation: f64,
    /// How the section was decided.
    pub origin: Origin,
}

impl CurveSurfaceSection {
    /// The tolerance of the section: its stored deviation, at least the linear resolution, the lower bound of every
    /// tolerance. The one place of this rule for every question asked of the section with a tolerance, e.g. the
    /// tolerance of an edge made from it.
    ///
    /// # Cost
    /// O(1).
    pub fn tolerance(&self) -> f64 {
        floored_tolerance(self.deviation)
    }
}

/// The result of the intersection of a curve with a surface.
///
/// Invariant: `points` ascend by t, `sections` by t0, and they do not overlap; no point lies in a section (its ends
/// included), and no two points lie within the tolerance of each other. Established by the intersection.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct CurveSurfaceIntersection {
    /// Points where the curve pierces or touches the surface, ascending by t.
    pub points: Vec<CurveSurfacePoint>,
    /// Sections where the curve lies on the surface, ascending by t0.
    pub sections: Vec<CurveSurfaceSection>,
}

/// Where the intersection of two surfaces a and b is sought: necessary because the intersection of two unbounded
/// surfaces can be unbounded.
///
/// # Cost
/// 112 bytes, `Copy`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SearchRegion {
    /// The parameter range on a.
    pub uv_a: Box2,
    /// The parameter range on b.
    pub uv_b: Box2,
    /// The range in space.
    pub space: Box3,
}

impl SearchRegion {
    /// The region with the roles of a and b swapped.
    pub fn swapped(&self) -> SearchRegion {
        SearchRegion {
            uv_a: self.uv_b,
            uv_b: self.uv_a,
            space: self.space,
        }
    }
}

/// What the caller already knows about an intersection of two surfaces.
///
/// Only what the intersections use is present; points near which a short branch may lie join with the tracing of
/// intersection curves, whose search for start points they help.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Hints {
    /// Points every branch through which is split there, e.g. the events of a boolean; each appears in the result as a
    /// point with its index as `hint`. Each lies on both surfaces within the tolerance (otherwise a bug of the caller).
    pub through: Vec<Vec3>,
    /// Branches already known, e.g. an edge that lies on both surfaces; they are taken over instead of computed, and
    /// a computed branch that runs along one is replaced by it. The ends of an open known branch are indices into
    /// `through`.
    pub known: Vec<IntersectionBranch>,
    /// The points of `through` (their indices) at which the caller knows that both surfaces touch, e.g. where the
    /// contact curves of two blends meet on a common support. Such a point is the singular point of the intersection
    /// there: a crossing or an isolated touch whose zone holds it lies at it, and the branches that end there end at
    /// it exactly (see the tracing of intersections). Within the zone the tolerance does not decide where the point
    /// lies, because the surfaces lie within it of each other everywhere there.
    ///
    /// # Preconditions
    /// Every index is an index into `through`.
    pub touching: Vec<usize>,
    /// Per surface (a, then b), boxes in its parameter plane that together hold all the caller asks about of its
    /// range in the region, where it knows that more closely than the range tells: the faces of a piece of a round lie
    /// in its band between its contact curves, which swings across the blend along its edge, and the box of the band
    /// holds stretches of the blend beside it too, through which a fold of the surface may run just outside the
    /// face. None for a surface: its whole range. Only the part of a box inside the range counts.
    ///
    /// The result is complete over these boxes: where a relation of the surfaces proves that they meet nowhere else
    /// in them, the search is spared, and a branch on which no point has its place on a in a box of a and its place
    /// on b in a box of b may be missing. Whoever asks with boxes uses nothing of the result beside them.
    pub asked: [Vec<Box2>; 2],
}

impl Hints {
    /// The hints with the roles of a and b swapped: the known branches swapped, the boxes asked about exchanged, the
    /// points as they are.
    ///
    /// # Cost
    /// A clone of the points and the boxes, and of the curves of the known branches.
    pub fn swapped(&self) -> Hints {
        let [of_a, of_b] = &self.asked;
        Hints {
            through: self.through.clone(),
            known: self.known.iter().map(IntersectionBranch::swapped).collect(),
            touching: self.touching.clone(),
            asked: [of_b.clone(), of_a.clone()],
        }
    }
}

/// Where the caller expects a branch of the intersection of two surfaces a and b: a point near it, a direction it runs
/// along there, and the parameters of the point on both surfaces, as far as the caller knows them. E.g. the mitre of an
/// edge whose two faces move, with the tangent of the edge and its parameters on both faces
/// ([`crate::GeometricAlgorithmsSurface::branch_near`]).
///
/// # Cost
/// 80 bytes, `Copy`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct BranchGuess {
    /// A point near the branch.
    pub point: Vec3,
    /// A direction along which the branch runs there, roughly; a unit vector. The point of the branch is sought in the
    /// plane through `point` perpendicular to it.
    pub along: Vec3,
    /// (u, v) near the point on a.
    pub uv_a: Vec2,
    /// (u, v) near the point on b.
    pub uv_b: Vec2,
}

impl BranchGuess {
    /// The guess with the roles of a and b swapped.
    pub fn swapped(&self) -> BranchGuess {
        BranchGuess {
            uv_a: self.uv_b,
            uv_b: self.uv_a,
            ..*self
        }
    }
}

/// The branch of an intersection near a guess ([`crate::GeometricAlgorithmsSurface::branch_near`]).
///
/// Invariant: the ends of `branch` are indices of `points`; its curve at `at` is the point of the branch in the plane of
/// the guess, within the tolerance of the call and that of the branch. Established by the intersection.
#[derive(Clone, Debug, PartialEq)]
pub struct BranchNear {
    /// The branch.
    pub branch: IntersectionBranch,
    /// The points of the intersection, among them those at the ends of the branch.
    pub points: Vec<IntersectionPoint>,
    /// The parameter of the point of the branch on its curve.
    pub at: f64,
}

/// What kind of point of an intersection of two surfaces.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum PointKind {
    /// An isolated point of the intersection, on no branch: where the surfaces touch in a point, or where they cross
    /// in two branches of which no half lies in the region, so that the regions meet in that point alone (a corner
    /// both ranges share, as of the bands of two rounds at a corner of a body).
    Touching,
    /// Branches meet: a branch is split here, at a point of [`Hints::through`].
    Junction,
    /// A branch leaves the search region here. With a reason where the range of a surface ends there (see the
    /// domain in the geometry); empty where only the search region ends.
    Boundary(Option<DomainLimit>),
    /// A branch runs into an undecided region here, the index into [`SurfaceIntersection::uncertain`]: the point lies
    /// on the rim of the region, and what the branch does beyond it is not decided.
    Uncertain(usize),
}

/// Why the intersection of two surfaces could not decide a region, see [`UncertainRegion`]. The order is that of
/// precedence: where regions merge, the merged one takes the reason that comes first.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub enum UncertainReason {
    /// Both pieces of a pair of the subdivision are at the minimum size of a node, and no test decides them.
    MinimumSize,
    /// The subdivision reached its largest number of pairs (or pieces) before every pair was decided: the pairs still
    /// open.
    PairLimit,
    /// The subdivision reached its largest depth before every pair was decided.
    DepthLimit,
    /// A surface gives no bound of its deviation over a piece.
    NoBound,
    /// The local method at a singularity of a surface (a pole, an apex) proves nothing.
    Singularity,
    /// The deviation of a piece of an intersection curve exceeds the largest local tolerance of an edge.
    Accuracy,
    /// Tracing a branch gives up: the corrector does not converge, a step falls below the smallest step, a start point
    /// on a rim cannot be found or traced, or a branch ends at a point that no singular point explains.
    Tracing,
    /// The reckoning of the crossings of the rims of the leaves against the branches does not come out.
    Reckoning,
    /// The surfaces touch along a curve that runs across the region (the gap stays within the tolerance along one
    /// direction over all of it), and no known touch, contact curve or crest gives that curve: where on the pieces
    /// they touch is not known.
    Flat,
}

/// A region in which the intersection of two surfaces decided nothing: a point whose parameters lie in `uv_a` on a
/// and in `uv_b` on b may or may not lie on the intersection, while outside every region the result is complete.
///
/// Invariant: `uv_a` and `uv_b` are not empty; `space` holds the points of both surfaces over them that the search
/// looked at. Established by the intersection.
///
/// # Cost
/// 128 bytes, `Copy`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct UncertainRegion {
    /// The rectangle in the parameter plane of a.
    pub uv_a: Box2,
    /// The rectangle in the parameter plane of b.
    pub uv_b: Box2,
    /// The box in space that holds both surfaces over the rectangles.
    pub space: Box3,
    /// Why the region is undecided.
    pub reason: UncertainReason,
}

impl UncertainRegion {
    /// The region with the roles of a and b swapped.
    pub fn swapped(&self) -> UncertainRegion {
        UncertainRegion {
            uv_a: self.uv_b,
            uv_b: self.uv_a,
            ..*self
        }
    }

    /// True if the rectangles of both regions touch or overlap on both surfaces: then a point may lie in both, and
    /// they are one region.
    fn meets(&self, other: &UncertainRegion) -> bool {
        self.uv_a.intersects(&other.uv_a) && self.uv_b.intersects(&other.uv_b)
    }

    /// The region that holds both: the hulls of the rectangles and the boxes, and the reason that comes first.
    fn joined(&self, other: &UncertainRegion) -> UncertainRegion {
        UncertainRegion {
            uv_a: self.uv_a.union(&other.uv_a),
            uv_b: self.uv_b.union(&other.uv_b),
            space: self.space.union(&other.space),
            reason: self.reason.min(other.reason),
        }
    }

    /// The regions `regions` merged and sorted, the invariant of [`SurfaceIntersection::uncertain`]: regions that
    /// touch or overlap on both surfaces become one with the hulls of their rectangles and boxes and the reason that
    /// comes first in [`UncertainReason`], until no two are left to merge; sorted by the lower corner of `uv_a`, then
    /// of `uv_b` (u before v). Returns them with, per region given, the index of the merged region that holds it.
    ///
    /// The merge repeats because the hull of two regions can reach a third that neither met. The order of the result
    /// depends only on the rectangles, not on the order of the regions given; on equal corners it is the order of the
    /// input.
    ///
    /// # Cost
    /// O(n² · m) for n regions and m rounds of merging, in practice one or two; an allocation per list. A region
    /// merged into another is marked, not moved out.
    pub fn merged(regions: &[UncertainRegion]) -> (Vec<UncertainRegion>, Vec<usize>) {
        // Every region keeps its slot. A slot that took another holds the hull of both; the one it took points to it
        // (`into`) and is passed over from then on.
        let mut slots: Vec<UncertainRegion> = regions.to_vec();
        let mut into: Vec<Option<usize>> = vec![None; regions.len()];
        loop {
            let mut changed = false;
            for i in 0..slots.len() {
                if into[i].is_some() {
                    continue;
                }
                for j in i + 1..slots.len() {
                    if into[j].is_none() && slots[i].meets(&slots[j]) {
                        slots[i] = slots[i].joined(&slots[j]);
                        into[j] = Some(i);
                        changed = true;
                    }
                }
            }
            if !changed {
                break;
            }
        }
        // The slots left in their order, and per region given the index of the one its chain of takings ends in.
        let mut index = vec![0; slots.len()];
        let mut merged: Vec<UncertainRegion> = Vec::new();
        for (k, slot) in slots.iter().enumerate() {
            if into[k].is_none() {
                index[k] = merged.len();
                merged.push(*slot);
            }
        }
        let owner: Vec<usize> = (0..slots.len())
            .map(|k| {
                let mut at = k;
                while let Some(next) = into[at] {
                    at = next;
                }
                index[at]
            })
            .collect();
        let key = |r: &UncertainRegion| [r.uv_a.min.x, r.uv_a.min.y, r.uv_b.min.x, r.uv_b.min.y];
        let mut order: Vec<usize> = (0..merged.len()).collect();
        order.sort_by(|&x, &y| {
            key(&merged[x])
                .iter()
                .zip(key(&merged[y]).iter())
                .map(|(p, q)| {
                    compare_exact(
                        *p,
                        *q,
                        "corners of rectangles, sorted exactly so that the order does not depend on the search; a tie \
                         keeps the order",
                    )
                })
                .find(|o| o.is_ne())
                .unwrap_or(Ordering::Equal)
        });
        let mut position = vec![0; merged.len()];
        for (k, &x) in order.iter().enumerate() {
            position[x] = k;
        }
        let sorted = order.iter().map(|&x| merged[x]).collect();
        (sorted, owner.into_iter().map(|o| position[o]).collect())
    }
}

/// A point of the intersection of two surfaces, with its parameters on both.
///
/// # Cost
/// 72 bytes.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct IntersectionPoint {
    /// The point.
    pub position: Vec3,
    /// The parameters on a.
    pub uv_a: Vec2,
    /// The parameters on b.
    pub uv_b: Vec2,
    /// What kind of point.
    pub kind: PointKind,
    /// The index in [`Hints::through`] if the point is one of them.
    pub hint: Option<usize>,
}

/// Where a branch ends.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum BranchEnds {
    /// A closed branch without ends.
    Closed,
    /// The points at the start and the end, as indices.
    Open(usize, usize),
}

/// A branch of the intersection of two surfaces: a curve with its curves in the parameter planes of both surfaces,
/// all with the same parameter.
///
/// Invariant: t0 < t1; `pcurve_a` and `pcurve_b` describe `curve` on a and b within `deviation`; a closed branch runs
/// over one period of its curve. Established by the intersection, or by the caller for a known branch.
///
/// # Cost
/// About 320 bytes.
#[derive(Clone, Debug, PartialEq)]
pub struct IntersectionBranch {
    /// The curve in space.
    pub curve: Curve,
    /// The curve on a, with the parameter of `curve`.
    pub pcurve_a: PCurve,
    /// The curve on b, with the parameter of `curve`.
    pub pcurve_b: PCurve,
    /// Start of the branch.
    pub t0: f64,
    /// End of the branch.
    pub t1: f64,
    /// The points at its ends.
    pub ends: BranchEnds,
    /// Transversal: the surfaces cross along it; tangential: they touch.
    pub contact: Contact,
    /// Largest deviation of the three curves from each other, as the construction measures it (0 where they are
    /// exact); [`IntersectionBranch::tolerance`] is the tolerance of the branch.
    pub deviation: f64,
}

impl IntersectionBranch {
    /// The tolerance of the branch: its stored deviation, at least the linear resolution, the lower bound of every
    /// tolerance. The one place of this rule for every question asked of the branch with a tolerance, e.g. whether a
    /// point lies on it, or the tolerance of an edge or a sewing point made from it.
    ///
    /// # Cost
    /// O(1).
    pub fn tolerance(&self) -> f64 {
        floored_tolerance(self.deviation)
    }

    /// The branch with the roles of the surfaces swapped.
    pub fn swapped(&self) -> IntersectionBranch {
        IntersectionBranch {
            pcurve_a: self.pcurve_b.clone(),
            pcurve_b: self.pcurve_a.clone(),
            ..self.clone()
        }
    }
}

/// How the normals of two surfaces lie to each other where they lie on each other.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum Orientation {
    /// The normals point the same way.
    Same,
    /// The normals point opposite ways.
    Opposite,
}

/// A region where the two surfaces lie on each other, without its boundary: the closed forms recognize where the
/// surfaces lie on each other (the same plane, coaxial cylinders of equal radius, a common piece of the profiles of
/// straight surfaces) but not where the faces end, and the search without a closed form gives one where the pieces of
/// the region overlap over an area on which the surfaces lie on each other. The caller bounds the region with its
/// edges, which it knows from the questions of lower dimension.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub struct CoincidentRegion {
    /// Whether the normals of a and b point the same way there.
    pub orientation: Orientation,
}

/// The intersection of two surfaces: a graph whose nodes are the points and whose edges are the branches, the regions
/// where the surfaces lie on each other, and the regions in which nothing was decided.
///
/// Invariant: every open branch ends at two of the points; every point of the hints appears once; the regions of
/// `uncertain` are those of [`UncertainRegion::merged`] (no two touch or overlap on both surfaces, sorted), and every
/// point [`PointKind::Uncertain`] names one of them. Outside the regions of `uncertain` the result is complete: an
/// intersection without branches, points and such regions has no common point in the search region. Established by
/// the intersection.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct SurfaceIntersection {
    /// The points.
    pub points: Vec<IntersectionPoint>,
    /// The branches.
    pub branches: Vec<IntersectionBranch>,
    /// The regions where the surfaces lie on each other.
    pub regions: Vec<CoincidentRegion>,
    /// The regions in which the intersection decided nothing.
    pub uncertain: Vec<UncertainRegion>,
}

impl SurfaceIntersection {
    /// The intersection with the roles of a and b swapped: the parameters of the points and the curves of the branches
    /// exchanged; the orientation of the regions stays; the rectangles of the undecided regions exchanged and sorted
    /// again (see [`UncertainRegion::merged`]), the points that name them following.
    pub fn swapped(&self) -> SurfaceIntersection {
        let swapped: Vec<UncertainRegion> = self.uncertain.iter().map(UncertainRegion::swapped).collect();
        let (uncertain, index) = UncertainRegion::merged(&swapped);
        SurfaceIntersection {
            points: self
                .points
                .iter()
                .map(|p| IntersectionPoint {
                    uv_a: p.uv_b,
                    uv_b: p.uv_a,
                    kind: match p.kind {
                        PointKind::Uncertain(i) => PointKind::Uncertain(index[i]),
                        kind @ (PointKind::Touching | PointKind::Junction | PointKind::Boundary(_)) => kind,
                    },
                    ..*p
                })
                .collect(),
            branches: self.branches.iter().map(IntersectionBranch::swapped).collect(),
            regions: self.regions.clone(),
            uncertain,
        }
    }

    /// The indices of the branches that end at the undecided region `region` (an index into `uncertain`), ascending.
    ///
    /// # Cost
    /// O(branches).
    pub fn ending_at(&self, region: usize) -> impl Iterator<Item = usize> + '_ {
        self.branches.iter().enumerate().filter_map(move |(i, b)| match b.ends {
            BranchEnds::Open(s, e) => [s, e]
                .iter()
                .any(|&k| self.points[k].kind == PointKind::Uncertain(region))
                .then_some(i),
            BranchEnds::Closed => None,
        })
    }
}

#[cfg(test)]
mod tests {
    use std::f64::consts::TAU;

    use pm_numerics::LINEAR_RESOLUTION;

    use super::*;

    fn overlap(s0: f64, s1: f64, same_direction: bool) -> CurveOverlap {
        CurveOverlap {
            t0: 0.0,
            t1: 1.0,
            s0,
            s1,
            same_direction,
            deviation: 0.0,
        }
    }

    #[test]
    fn the_range_of_a_section_on_the_second_curve_runs_across_the_seam_of_a_closed_one() {
        // Within the range: as given, ascending, with and without a period.
        for period in [None, Some(TAU)] {
            assert_eq!(overlap(1.0, 2.0, true).second_range(period), (1.0, 2.0));
            assert_eq!(overlap(2.0, 1.0, false).second_range(period), (1.0, 2.0));
        }
        // Across the seam of a circle over [1, 1 + 2π]: s1 lies a turn on, or a turn back.
        let (lo, hi) = overlap(3.0, 1.5, true).second_range(Some(TAU));
        assert_eq!((lo, hi), (3.0, 1.5 + TAU));
        let (lo, hi) = overlap(1.5, 3.0, false).second_range(Some(TAU));
        assert_eq!((lo, hi), (3.0 - TAU, 1.5));
        // A whole turn in either direction.
        assert_eq!(overlap(1.0, 1.0 + TAU, true).second_range(Some(TAU)), (1.0, 1.0 + TAU));
        assert_eq!(overlap(1.0, 1.0, true).second_range(Some(TAU)), (1.0, 1.0 + TAU));
        assert_eq!(overlap(1.0 + TAU, 1.0, false).second_range(Some(TAU)), (1.0, 1.0 + TAU));
        // An open curve takes the ends as they are.
        assert_eq!(overlap(3.0, 1.5, true).second_range(None), (1.5, 3.0));
    }

    fn rect(x0: f64, y0: f64, x1: f64, y1: f64) -> Box2 {
        Box2::new(Vec2::new(x0, y0), Vec2::new(x1, y1))
    }

    fn undecided(uv_a: Box2, uv_b: Box2, reason: UncertainReason) -> UncertainRegion {
        UncertainRegion {
            uv_a,
            uv_b,
            space: Box3::new(Vec3::ZERO, Vec3::new(1.0, 1.0, 1.0)),
            reason,
        }
    }

    #[test]
    fn undecided_regions_merge_where_they_meet_on_both_surfaces_and_are_sorted() {
        let unit = rect(0.0, 0.0, 1.0, 1.0);
        // Touching on a and overlapping on b: one region, with the hulls and the reason that comes first.
        let first = undecided(rect(2.0, 0.0, 3.0, 1.0), unit, UncertainReason::Tracing);
        let second = undecided(
            rect(3.0, 0.0, 4.0, 1.0),
            rect(0.5, 0.5, 2.0, 2.0),
            UncertainReason::PairLimit,
        );
        // Overlapping on a, apart on b: a region of its own.
        let apart = undecided(
            rect(2.5, 0.0, 3.5, 1.0),
            rect(5.0, 5.0, 6.0, 6.0),
            UncertainReason::MinimumSize,
        );
        // Lower in a: sorted first.
        let lower = undecided(
            rect(0.0, 0.0, 0.5, 0.5),
            rect(9.0, 9.0, 9.5, 9.5),
            UncertainReason::Tracing,
        );
        let (merged, owner) = UncertainRegion::merged(&[first, second, apart, lower]);
        assert_eq!(merged.len(), 3);
        assert_eq!(merged[0], lower);
        assert_eq!(merged[1].uv_a, rect(2.0, 0.0, 4.0, 1.0));
        assert_eq!(merged[1].uv_b, rect(0.0, 0.0, 2.0, 2.0));
        assert_eq!(merged[1].reason, UncertainReason::PairLimit);
        assert_eq!(merged[2], apart);
        assert_eq!(owner, vec![1, 1, 2, 0]);
        // Merging again changes nothing, and the order of the input does not matter.
        assert_eq!(UncertainRegion::merged(&merged).0, merged);
        assert_eq!(UncertainRegion::merged(&[lower, apart, second, first]).0, merged);
    }

    #[test]
    fn the_hull_of_two_regions_merges_a_third_that_neither_met() {
        let left = undecided(
            rect(0.0, 0.0, 1.0, 1.0),
            rect(0.0, 0.0, 1.0, 1.0),
            UncertainReason::Tracing,
        );
        let right = undecided(
            rect(1.0, 0.0, 3.0, 1.0),
            rect(1.0, 0.0, 2.0, 1.0),
            UncertainReason::Tracing,
        );
        // Beside the left on a and beside the right on b, but within the hull of both on each surface.
        let between = undecided(
            rect(2.0, 0.0, 2.5, 1.0),
            rect(0.2, 0.0, 0.5, 1.0),
            UncertainReason::Tracing,
        );
        assert!(left.meets(&right) && !left.meets(&between) && !right.meets(&between));
        let (merged, owner) = UncertainRegion::merged(&[left, between, right]);
        assert_eq!(merged.len(), 1);
        assert_eq!(merged[0].uv_a, rect(0.0, 0.0, 3.0, 1.0));
        assert_eq!(merged[0].uv_b, rect(0.0, 0.0, 2.0, 1.0));
        assert_eq!(owner, vec![0, 0, 0]);
    }

    #[test]
    fn many_regions_merge_into_the_hulls_of_their_groups_whatever_their_order() {
        // Small rectangles strewn over a field, many of which meet, some through the hull of others: the result is the
        // unique one where no two merged regions meet, each the hull of the regions it holds, with their first reason.
        let mut random = pm_numerics::SplitMix64::new(7);
        let mut unit = || (random.next_u64() >> 11) as f64 / (1_u64 << 53) as f64;
        let reasons = [
            UncertainReason::Tracing,
            UncertainReason::PairLimit,
            UncertainReason::MinimumSize,
        ];
        // 300 regions in 30 clusters apart on a, each of two groups apart on b: about 60 groups of regions strewn
        // about one spot, which meet in chains and through the hulls of others.
        let regions: Vec<UncertainRegion> = (0..300)
            .map(|k| {
                let cluster = (k % 30) as f64;
                let group = ((k / 30) % 2) as f64;
                let (x, y) = (cluster * 10.0 + unit() * 0.9, unit() * 0.9);
                let (s, t) = (group * 10.0 + unit() * 0.9, unit() * 0.9);
                undecided(
                    rect(x, y, x + 0.6, y + 0.6),
                    rect(s, t, s + 0.6, t + 0.6),
                    reasons[k % reasons.len()],
                )
            })
            .collect();
        let (merged, owner) = UncertainRegion::merged(&regions);
        for (i, a) in merged.iter().enumerate() {
            assert!(merged[i + 1..].iter().all(|b| !a.meets(b)), "merged regions are apart");
            let held: Vec<&UncertainRegion> = regions
                .iter()
                .zip(&owner)
                .filter(|(_, o)| **o == i)
                .map(|(r, _)| r)
                .collect();
            let hull = held.iter().skip(1).fold(*held[0], |h, r| h.joined(r));
            assert_eq!(*a, hull, "a merged region is the hull of those it holds");
        }
        let reversed: Vec<UncertainRegion> = regions.iter().rev().copied().collect();
        assert_eq!(UncertainRegion::merged(&reversed).0, merged);
        assert!((60..=120).contains(&merged.len()), "{} merged regions", merged.len());
    }

    #[test]
    fn swapped_regions_swap_their_rectangles_and_the_points_follow_them() {
        let (a, b) = (rect(0.0, 0.0, 1.0, 1.0), rect(5.0, 5.0, 6.0, 6.0));
        let regions = UncertainRegion::merged(&[
            undecided(a, b, UncertainReason::Tracing),
            undecided(b, a, UncertainReason::PairLimit),
        ])
        .0;
        let (curve, pcurve) = line();
        let point = |kind: PointKind| IntersectionPoint {
            position: Vec3::ZERO,
            uv_a: Vec2::ZERO,
            uv_b: Vec2::ZERO,
            kind,
            hint: None,
        };
        let x = SurfaceIntersection {
            points: vec![point(PointKind::Uncertain(0)), point(PointKind::Boundary(None))],
            branches: vec![IntersectionBranch {
                curve,
                pcurve_a: pcurve.clone(),
                pcurve_b: pcurve,
                t0: 0.0,
                t1: 1.0,
                ends: BranchEnds::Open(0, 1),
                contact: Contact::Transversal,
                deviation: 0.0,
            }],
            regions: Vec::new(),
            uncertain: regions.clone(),
        };
        assert_eq!(x.ending_at(0).collect::<Vec<_>>(), vec![0]);
        assert_eq!(x.ending_at(1).count(), 0);
        let y = x.swapped();
        assert_eq!(y.uncertain[1], regions[0].swapped());
        assert_eq!(y.points[0].kind, PointKind::Uncertain(1));
        assert_eq!(y.ending_at(1).collect::<Vec<_>>(), vec![0]);
        assert_eq!(y.swapped(), x);
    }

    #[test]
    fn swapped_hints_exchange_what_belongs_to_a_surface_and_keep_the_points() {
        let (curve, on_a) = line();
        let on_b = PCurve::Line2(pm_geometry::Line2::new(Vec2::new(3.0, 4.0), Vec2::Y));
        let (of_a, of_b) = (rect(0.0, 0.0, 1.0, 1.0), rect(5.0, 5.0, 6.0, 6.0));
        let hints = Hints {
            through: vec![Vec3::ZERO, Vec3::X],
            known: vec![IntersectionBranch {
                curve,
                pcurve_a: on_a.clone(),
                pcurve_b: on_b.clone(),
                t0: 0.0,
                t1: 1.0,
                ends: BranchEnds::Open(0, 1),
                contact: Contact::Tangential,
                deviation: 0.0,
            }],
            touching: vec![1],
            asked: [vec![of_a], vec![of_b, of_a]],
        };
        let swapped = hints.swapped();
        assert_eq!(swapped.through, hints.through);
        assert_eq!(swapped.touching, hints.touching);
        assert_eq!(swapped.known[0].pcurve_a, on_b);
        assert_eq!(swapped.known[0].pcurve_b, on_a);
        assert_eq!(swapped.asked, [vec![of_b, of_a], vec![of_a]]);
        assert_eq!(swapped.swapped(), hints);
        // Nothing known is nothing known either way round.
        assert_eq!(Hints::default().swapped(), Hints::default());
    }

    #[test]
    fn a_failure_says_where() {
        let p = Vec3::new(1.0, 2.0, 3.0);
        for e in [
            IntersectionError::NotConverged(p),
            IntersectionError::Coincident(p),
            IntersectionError::Tangential(p),
            IntersectionError::Unsupported(p),
        ] {
            assert_eq!(e.near(), p);
        }
    }

    #[test]
    fn swapped_restates_overlaps_on_the_other_curve() {
        let x = CurveIntersection {
            points: vec![
                CurvePoint {
                    t: 1.0,
                    s: 5.0,
                    position: Vec3::ZERO,
                    contact: Contact::Transversal,
                },
                CurvePoint {
                    t: 2.0,
                    s: 3.0,
                    position: Vec3::X,
                    contact: Contact::Tangential,
                },
            ],
            overlaps: vec![CurveOverlap {
                t0: 3.0,
                t1: 4.0,
                s0: 2.0,
                s1: 1.0,
                same_direction: false,
                deviation: 0.0,
            }],
        };
        let y = x.swapped();
        assert_eq!(y.points[0].t, 3.0);
        assert_eq!(y.points[1].t, 5.0);
        assert_eq!(y.overlaps[0].t0, 1.0);
        assert_eq!(y.overlaps[0].t1, 2.0);
        assert_eq!(y.overlaps[0].s0, 4.0);
        assert_eq!(y.overlaps[0].s1, 3.0);
        assert_eq!(y.swapped(), x);
    }

    fn line() -> (Curve, PCurve) {
        let line = pm_geometry::Line2::new(Vec2::ZERO, Vec2::new(1.0, 0.0));
        (
            Curve::Line(pm_geometry::Line::new(Vec3::ZERO, Vec3::X)),
            PCurve::Line2(line),
        )
    }

    /// The tolerances of the three kinds of results from a deviation: exact, below the resolution, at it, a fit
    /// above it.
    fn tolerances(of: impl Fn(f64) -> f64) {
        assert_eq!(of(0.0), LINEAR_RESOLUTION, "an exact result");
        assert_eq!(of(0.5 * LINEAR_RESOLUTION), LINEAR_RESOLUTION);
        assert_eq!(of(LINEAR_RESOLUTION), LINEAR_RESOLUTION, "the bound");
        assert_eq!(of(3e-4), 3e-4, "a fit");
    }

    #[test]
    fn the_tolerance_of_an_overlap_is_its_deviation_at_least_the_linear_resolution() {
        tolerances(|deviation| {
            CurveOverlap {
                deviation,
                ..overlap(0.0, 1.0, true)
            }
            .tolerance()
        });
    }

    #[test]
    fn the_tolerance_of_a_section_on_a_surface_is_its_deviation_at_least_the_linear_resolution() {
        tolerances(|deviation| {
            CurveSurfaceSection {
                t0: 0.0,
                t1: 1.0,
                pcurve: line().1,
                deviation,
                origin: Origin::Constructed,
            }
            .tolerance()
        });
    }

    #[test]
    fn the_tolerance_of_a_branch_is_its_deviation_at_least_the_linear_resolution() {
        tolerances(|deviation| {
            let (curve, pcurve) = line();
            IntersectionBranch {
                curve,
                pcurve_a: pcurve.clone(),
                pcurve_b: pcurve,
                t0: 0.0,
                t1: 1.0,
                ends: BranchEnds::Closed,
                contact: Contact::Transversal,
                deviation,
            }
            .tolerance()
        });
    }
}
