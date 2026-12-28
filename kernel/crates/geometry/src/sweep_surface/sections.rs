//! The sections of a sweep: the profile as the motion carries it to each place along its spine, and what is needed to
//! tell whether the sections over two parts of a path stay apart ([`CarriedProfile`]).
//!
//! A sweep is the product of its profile with its path, and it runs through itself exactly where two of its sections
//! meet. Three things keep them apart, from near to far:
//!
//! - **On two sides of a plane.** A point of the profile that is carried along moves with the velocity v = α·T + λ:
//!   along the tangent T, and across it only by the twist τ and where the profile leans, |λ| ≤ τ·g + κ·h for a point at
//!   the distance g from the tangent and h from the normal plane, κ the curvature. The motion carries it forward
//!   through its own plane with the unit normal n (the run does so everywhere, J = v · n > 0). With m the normal of the
//!   plane of another section, m_T and n_T their parts along T and m_⊥ and n_⊥ those across it, it follows
//!   v · m = J·(m_T / n_T) + λ · (m_⊥ − (m_T / n_T)·n_⊥). So as long as the tangent runs to one side of that plane, the
//!   distance of the point from it grows or falls all along but for the second term, and the section at one end of a
//!   part tells for the whole part on which side of the plane it lies ([`CarriedProfile::lies_off`]). Without a twist
//!   and for a profile across the path that term is 0, however near the profile comes to the centre of a bend.
//! - **One behind the other.** Over a stretch along which the tangent turns by less than a right angle, every section
//!   lies behind the planes of those after it by the same equation, where the first term outweighs the second
//!   ([`CarriedProfile::follows`]).
//! - **Beside each other.** The sections over a part of the path lie within the extent of the spine there and that of
//!   the profile in the frame at the middle of the part, grown by the angle by which the frame turns from there times
//!   the reach of the profile ([`CarriedProfile::extent_along`]).

use std::cmp::Ordering;
use std::f64::consts::PI;

use pm_numerics::{Box3, LowerBound, Range, UpperBound, Vec3, compare_exact, larger_exact, smaller_exact};

use super::{SweepMotion, Turning};
use crate::curve::Curve;
use crate::eval::CurveEval;

/// How often a curve of the profile is halved at most to tell whether the planes of the sections pass its points
/// forward ([`CarriedProfile::follows`]) or lie off them ([`CarriedProfile::lies_off`]): 2⁻¹² of a full circle bulges
/// off its chord by a three-millionth of its radius, less than the linear resolution up to radii of some thirty
/// millimetres. Only the pieces next to the point nearest to the centre of a bend are halved that often. Depends on the
/// linear resolution.
const PIECE_HALVINGS: usize = 12;

/// A profile of curves in a plane carried by a motion along a run of its spine: the sections of a sweep over one
/// segment of its path.
///
/// Invariant: the curves lie in one plane, each over a range within its domain; `normal` is the unit normal of that
/// plane to the side to which the motion carries the profile along the run, all in the frame at the start of the
/// motion; `forward` is 1 where the run goes along the parameter of the spine, −1 against it. Established by
/// [`CarriedProfile::new`], the side by its caller.
///
/// # Cost
/// The motion and the curves of the profile.
#[derive(Clone, Debug)]
pub struct CarriedProfile {
    motion: SweepMotion,
    curves: Vec<(Curve, f64, f64)>,
    normal: Vec3,
    forward: f64,
    /// The largest distance of a point of the profile from the point of the spine at the start.
    reach: f64,
    /// The largest distance of a point of the profile from the normal plane of the spine at the start: 0 for a profile
    /// across it.
    height: f64,
}

/// The plane of one section of a sweep ([`CarriedProfile::plane_at`]).
///
/// Invariant: `normal` is a unit vector, to the side to which the profile moves on. Established by
/// [`CarriedProfile::plane_at`].
///
/// # Cost
/// 6 numbers.
#[derive(Clone, Copy, Debug)]
pub struct SectionPlane {
    point: Vec3,
    normal: Vec3,
}

/// A side of the plane of a section.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum PlaneSide {
    /// Where the profile came from.
    Behind,
    /// Where it moves on to.
    Ahead,
}

/// The sections of a [`CarriedProfile`] over a part of the spine, enclosed.
///
/// Invariant: every frame of the motion over `range`, with its twist, is `frame` turned by at most `angle`, and it
/// turns as `turning` says, none where the motion has no bound there; `reach` is the length of the spine from the
/// middle of `range` to the farther end. Established by [`CarriedProfile::sections`].
///
/// # Cost
/// 30 numbers.
#[derive(Clone, Debug)]
pub struct CarriedSections {
    range: Range,
    reach: f64,
    turning: Option<Turning>,
    /// The axes N and B, turned by the twist, and T at the middle of the range.
    frame: [Vec3; 3],
    angle: f64,
    bounds: Box3,
}

impl CarriedSections {
    /// The part of the spine.
    pub fn range(&self) -> Range {
        self.range
    }

    /// A box that surely holds the sections, and all of the plane of the profile within their curves.
    pub fn bounding_box(&self) -> &Box3 {
        &self.bounds
    }

    /// The axes of the frame of the motion at the middle of the part: across the tangent of the spine, turned with the
    /// twist, and along it. The directions along which flat sections and those of a straight part are told apart.
    pub fn frame(&self) -> [Vec3; 3] {
        self.frame
    }
}

impl CarriedProfile {
    /// The profile `curves` carried by `motion` from where it lies.
    ///
    /// # Parameters
    /// - `motion`: the motion, which starts where the profile lies.
    /// - `curves`: the curves of the profile in the world, each over a range of its parameter.
    /// - `normal`: the unit normal of its plane, to the side to which the motion carries it along the run.
    /// - `forward`: 1 where the run goes along the parameter of the spine, −1 against it.
    ///
    /// # Preconditions
    /// At least one curve; the invariant of the type; the frame of the motion follows the spine
    /// ([`SweepMotion::follows`]).
    ///
    /// # Cost
    /// The image of every curve and its box.
    ///
    /// # Examples
    /// See [`CarriedProfile::follows`].
    pub fn new(motion: SweepMotion, curves: &[(Curve, f64, f64)], normal: Vec3, forward: f64) -> CarriedProfile {
        assert!(!curves.is_empty(), "a profile has a curve");
        assert!(
            motion.follows(),
            "sections are told apart by a frame that follows the spine"
        );
        let local = motion.start().to_world().inverse();
        let placed: Vec<(Curve, f64, f64)> = curves
            .iter()
            .map(|(curve, t0, t1)| (curve.transformed(&local), *t0, *t1))
            .collect();
        let whole = placed
            .iter()
            .map(|(curve, t0, t1)| curve.bounding_box(*t0, *t1))
            .reduce(|a, b| a.union(&b))
            .expect("a profile has a curve");
        let far = |lo: f64, hi: f64| Range::new(lo, hi).largest_magnitude();
        CarriedProfile {
            normal: local.apply_vector(normal),
            forward,
            reach: UpperBound::length(Vec3::new(
                far(whole.min.x, whole.max.x),
                far(whole.min.y, whole.max.y),
                far(whole.min.z, whole.max.z),
            ))
            .value(),
            height: far(whole.min.z, whole.max.z),
            curves: placed,
            motion,
        }
    }

    /// The motion.
    pub fn motion(&self) -> &SweepMotion {
        &self.motion
    }

    /// The largest distance of a point of the profile from the point of the spine at the start of the motion.
    pub fn reach(&self) -> f64 {
        self.reach
    }

    /// The length of the spine over `range`.
    ///
    /// # Preconditions
    /// `range` is finite and lies in the reach of the motion.
    ///
    /// # Cost
    /// The arc lengths of both ends ([`SweepMotion::spine_length`]).
    pub fn length_over(&self, range: Range) -> f64 {
        self.motion.spine_length(range.hi()) - self.motion.spine_length(range.lo())
    }

    /// The sections over the part `range` of the spine, enclosed.
    ///
    /// # Preconditions
    /// `range` is finite and lies in the reach of the motion.
    ///
    /// # Cost
    /// The enclosure of the turn of the frame, the frame at the middle, the arc lengths there and at both ends and
    /// three extents of the profile and of the spine.
    pub fn sections(&self, range: Range) -> CarriedSections {
        let motion = &self.motion;
        let (lo, hi) = range.ends();
        let middle = range.middle();
        let at = motion.moving(middle, 0);
        let reach = larger_exact(
            self.length_over(Range::new(lo, middle)),
            self.length_over(Range::new(middle, hi)),
            "the lengths of the halves of a part, the larger of which bounds both; a tie changes nothing",
        );
        let turning = motion.turning(lo, hi);
        let angle = turning.map_or(f64::INFINITY, |turning| {
            let (across, about) = turning.across_and_about();
            ((across + about) * UpperBound::new(reach)).value()
        });
        let mut sections = CarriedSections {
            range,
            reach,
            turning,
            frame: [at.c1, at.c2, at.c3],
            angle: smaller_exact(
                angle,
                PI,
                "a bound of an angle against the whole turn, beyond which it says nothing; a tie changes nothing",
            ),
            bounds: Box3::from_point(at.point[0]),
        };
        let [x, y, z] = [Vec3::X, Vec3::Y, Vec3::Z].map(|d| self.extent_along(&sections, d));
        sections.bounds = Box3::new(Vec3::new(x.lo(), y.lo(), z.lo()), Vec3::new(x.hi(), y.hi(), z.hi()));
        sections
    }

    /// A range that surely contains d · p for every point p of `sections` and of the plane of the profile within its
    /// curves: that of the spine over their part and that of the profile in their frame, grown by the angle by which
    /// the frame turns from there times the reach of the profile.
    ///
    /// # Parameters
    /// - `sections`: sections of this profile.
    /// - `d`: the direction to measure along, a unit vector.
    ///
    /// # Cost
    /// The extent of the spine over the part and that of every curve of the profile ([`CurveEval::extent_along`]).
    pub fn extent_along(&self, sections: &CarriedSections, d: Vec3) -> Range {
        let [n, b, t] = sections.frame;
        let local = Vec3::new(d.dot(n), d.dot(b), d.dot(t));
        let (from, to) = self
            .motion
            .spine()
            .extent_along(sections.range.lo(), sections.range.hi(), d);
        let profile = self
            .curves
            .iter()
            .map(|(curve, t0, t1)| {
                let (from, to) = curve.extent_along(*t0, *t1, local);
                Range::new(from, to)
            })
            .reduce(Range::union)
            .expect("a profile has a curve");
        Range::new(from, to)
            .plus(profile)
            .plus(Range::around(0.0, sections.angle * self.reach))
    }

    /// Whether the sections over `range` are proven to lie one behind the other: every one ahead, in the direction of
    /// the run, of the planes of those before it and behind the planes of those after it, so that no two of them meet
    /// (see the module).
    ///
    /// # Parameters
    /// - `tol`: how far a point may lie on the wrong side of such a plane, as far as two sections that follow each
    ///   other may overlap.
    ///
    /// # Returns
    /// True where it is proven. False is no proof that they meet.
    ///
    /// # Preconditions
    /// `range` is finite and lies in the reach of the motion; over it the motion carries every point of the profile
    /// forward through its plane, in the direction of the run; `tol` > 0 and finite.
    ///
    /// # Cost
    /// The enclosure of the turn of the frame and the arc lengths of both ends; for a profile that leans or is twisted
    /// by more than the tolerance over the range also, per curve of the profile, two extents of it and some hundred
    /// operations on ranges, for a few pieces of it where the profile nearly reaches the centre of a bend.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{CarriedProfile, Circle, Curve, Frame, Line, SweepMotion, Twist};
    /// use pm_numerics::{LINEAR_RESOLUTION, Range, Vec3};
    ///
    /// // Around the circle of radius 2, a segment that reaches from 0.001 to 2.5 from its centre. Over a radian the
    /// // sections follow each other; those three radians apart lie on both sides of their planes.
    /// let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("a frame");
    /// let motion = SweepMotion::new(Curve::Circle(Circle::new(frame, 2.0)), Vec3::Z, 0.0, Twist::Rate(0.0));
    /// let segment = Curve::Line(Line::new(Vec3::X * 0.001, Vec3::X));
    /// let profile = CarriedProfile::new(motion, &[(segment, 0.0, 2.499)], Vec3::Y, 1.0);
    /// assert!(profile.follows(Range::new(0.0, 1.0), LINEAR_RESOLUTION));
    /// assert!(!profile.follows(Range::new(0.0, 3.0), LINEAR_RESOLUTION));
    /// ```
    pub fn follows(&self, range: Range, tol: f64) -> bool {
        let Some(turning) = self.motion.turning(range.lo(), range.hi()) else {
            return false;
        };
        let (bend, twist) = turning.across_and_about();
        let length = UpperBound::new(self.length_over(range));
        let (lean, slope) = self.lean();
        // Between two sections of the range the tangent turns by at most `turned`, and the normal by at most `tilted`.
        // The part of the normal of the one along the tangent of the other, over that of its own, is at least
        // cos − slope·sin of that angle.
        let turned = bend * length;
        let share = LowerBound::new(1.0).minus(turned * turned.scaled(0.5) + slope * turned);
        if !share.exceeds(UpperBound::ZERO) {
            return false;
        }
        let tilted = turned + twist * length * lean;
        let off = tilted * (UpperBound::new(1.0) + slope);
        let overlap = self.sideways(&turning) * off * length;
        LowerBound::new(tol).exceeds(overlap)
            || self.holds_within(|point| {
                let carried = turning.carry(&Box3::from_point(point));
                let speed = carried.speed_along(self.normal).scaled(self.forward);
                LowerBound::new(speed.lo()).exceeds((Self::sideways_at(point, &turning) * off).over(share))
            })
    }

    /// The plane of the section at `v`.
    ///
    /// # Preconditions
    /// `v` is finite and lies in the reach of the motion.
    ///
    /// # Cost
    /// The frame at `v` and one evaluation of a curve.
    ///
    /// # Examples
    /// See [`CarriedProfile::lies_off`].
    pub fn plane_at(&self, v: f64) -> SectionPlane {
        let at = self.motion.moving(v, 0);
        let turned = |p: Vec3| at.c1 * p.x + at.c2 * p.y + at.c3 * p.z;
        let (curve, t0, _) = &self.curves[0];
        SectionPlane {
            point: at.point[0] + turned(curve.eval(*t0)),
            normal: turned(self.normal),
        }
    }

    /// Whether all points of `sections` are proven to lie farther than `gap` from `plane` on its side `side` (see the
    /// module).
    ///
    /// # Parameters
    /// - `sections`: sections of this profile.
    /// - `plane`: the plane of a section, of this run or of another one of the same path.
    ///
    /// # Returns
    /// True where it is proven. False is no proof that one of them does not.
    ///
    /// # Preconditions
    /// Over the part of `sections` the motion carries every point of the profile forward through its plane, in the
    /// direction of the run; `gap` ≥ 0 and finite.
    ///
    /// # Cost
    /// The frame at an end of the part, and per curve of the profile two extents of it and some fifty operations; where
    /// the profile nearly reaches the plane as much again for a few pieces of it per halving, at most
    /// [`PIECE_HALVINGS`] times.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{CarriedProfile, Circle, Curve, Frame, Line, PlaneSide, SweepMotion, Twist};
    /// use pm_numerics::{Range, Vec3};
    ///
    /// // Around the circle of radius 2, a segment that reaches from 0.001 to 2.5 from its centre. The sections up to
    /// // half a radian lie behind that at 0.51, and those from 0.52 on ahead of it.
    /// let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("a frame");
    /// let motion = SweepMotion::new(Curve::Circle(Circle::new(frame, 2.0)), Vec3::Z, 0.0, Twist::Rate(0.0));
    /// let segment = Curve::Line(Line::new(Vec3::X * 0.001, Vec3::X));
    /// let profile = CarriedProfile::new(motion, &[(segment, 0.0, 2.499)], Vec3::Y, 1.0);
    /// let between = profile.plane_at(0.51);
    /// let before = profile.sections(Range::new(0.0, 0.5));
    /// assert!(profile.lies_off(&before, &between, PlaneSide::Behind, 0.0));
    /// assert!(!profile.lies_off(&before, &between, PlaneSide::Ahead, 0.0));
    /// assert!(profile.lies_off(&profile.sections(Range::new(0.52, 1.5)), &between, PlaneSide::Ahead, 0.0));
    /// ```
    pub fn lies_off(&self, sections: &CarriedSections, plane: &SectionPlane, side: PlaneSide, gap: f64) -> bool {
        let Some(turning) = &sections.turning else {
            return false;
        };
        let n = self.normal;
        let (_, slope) = self.lean();
        let (bend, _) = turning.across_and_about();
        let reach = UpperBound::new(sections.reach);
        // The normal of the plane in the frame at the middle of the part, and its part along the tangent over that of
        // the normal of the profile, which tells whether the profile moves to the side the normal of the plane points
        // to: over the part it changes by at most the turn of the tangent over n_T, at most 1 + slope times that turn.
        let [x, y, t] = sections.frame.map(|axis| plane.normal.dot(axis));
        let ratio = t / n.z;
        let along = LowerBound::new(ratio.abs()).exceeds(bend * reach * (UpperBound::new(1.0) + slope));
        if !along {
            return false;
        }
        let forward = compare_exact(ratio, 0.0, "a share proven to differ from 0") == Ordering::Greater;
        let (first, last) = match compare_exact(self.forward, 0.0, "the direction of the run, 1 or −1") {
            Ordering::Greater => sections.range.ends(),
            Ordering::Equal | Ordering::Less => (sections.range.hi(), sections.range.lo()),
        };
        // The section of the part that comes nearest to the plane.
        let (away, nearest) = match side {
            PlaneSide::Behind => (-plane.normal, if forward { last } else { first }),
            PlaneSide::Ahead => (plane.normal, if forward { first } else { last }),
        };
        let at = self.motion.moving(nearest, 0);
        let local = Vec3::new(away.dot(at.c1), away.dot(at.c2), away.dot(at.c3));
        let from = (at.point[0] - plane.point).dot(away);
        let off = UpperBound::length(Vec3::new(x - ratio * n.x, y - ratio * n.y, 0.0))
            + UpperBound::new(sections.angle) * (UpperBound::new(1.0) + slope);
        let back = off * reach.scaled(2.0);
        self.holds_within(|point| {
            let least = LowerBound::new(from + point.dot(local));
            least.exceeds(Self::sideways_at(point, turning) * back + UpperBound::new(gap))
        })
    }

    /// How far the plane of the profile leans against the normal plane of the spine: the length of its unit normal
    /// across the tangent, and that over its part along the tangent.
    fn lean(&self) -> (UpperBound, UpperBound) {
        let n = self.normal;
        let lean = UpperBound::length(Vec3::new(n.x, n.y, 0.0));
        (lean, lean.over(LowerBound::new(n.z.abs())))
    }

    /// A bound of the speed of `point`, in the frame at the start of the motion, across the tangent, where the frame
    /// turns as `turning` says.
    fn sideways_at(point: Vec3, turning: &Turning) -> UpperBound {
        let (bend, twist) = turning.across_and_about();
        let from_tangent = UpperBound::length(Vec3::new(point.x, point.y, 0.0));
        twist * from_tangent + bend * UpperBound::new(point.z.abs())
    }

    /// The bound of [`Self::sideways_at`] for all points of the profile.
    fn sideways(&self, turning: &Turning) -> UpperBound {
        let (bend, twist) = turning.across_and_about();
        twist * UpperBound::new(self.reach) + bend * UpperBound::new(self.height)
    }

    /// Whether `passes` holds for all points of the plane of the profile within its curves, in the frame at the start
    /// of the motion: that a quantity concave in the point is positive.
    ///
    /// Such a quantity is positive in a rectangle where it is so at the corners. Each curve is halved into pieces, down
    /// to [`PIECE_HALVINGS`], until it is at the corners of the rectangle in the plane of the profile, along the chord
    /// of the piece and across it, that holds the piece; what the curves surround lies between points of theirs.
    fn holds_within(&self, passes: impl Fn(Vec3) -> bool) -> bool {
        self.curves.iter().all(|(curve, t0, t1)| {
            let mut pending = vec![(*t0, *t1, 0)];
            while let Some((u0, u1, halvings)) = pending.pop() {
                let (start, end) = (curve.eval(u0), curve.eval(u1));
                if let Some(chord) = (end - start).normalized() {
                    let across = self.normal.cross(chord);
                    let [along, off] = [chord, across].map(|d| {
                        let (from, to) = curve.extent_along(u0, u1, d);
                        [from - start.dot(d), to - start.dot(d)]
                    });
                    let corners = along.map(|s| off.map(|h| start + chord * s + across * h));
                    if corners.as_flattened().iter().all(|&corner| passes(corner)) {
                        continue;
                    }
                }
                let middle = (u0 + u1) / 2.0;
                // A point that fails on its own fails in every piece that holds it.
                if halvings == PIECE_HALVINGS || !passes(curve.eval(middle)) {
                    return false;
                }
                pending.extend([(u0, middle, halvings + 1), (middle, u1, halvings + 1)]);
            }
            true
        })
    }
}

#[cfg(test)]
#[path = "sections_tests.rs"]
mod tests;
