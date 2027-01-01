//! Whether a sweep runs through itself: whether two of its sections, the profile carried to two places of the path,
//! touch or cross ([`SweptPath::meeting`]).
//!
//! Each run of the path along one segment is halved, and what the two halves hold is asked of each half on its own and
//! of the pair:
//!
//! 1. A part of a run whose sections lie one behind the other ([`pm_geometry::CarriedProfile::follows`]) does not meet
//!    itself.
//! 2. Two parts are apart where a section between them has the one behind its plane and the other ahead of it
//!    ([`pm_geometry::CarriedProfile::lies_off`]); where it is the last section of the one part or the first of the
//!    other, the sections of that part lie one behind the other.
//! 3. Two parts are apart where their boxes are, or their extents along an axis of one of the two frames or along the
//!    line between their middles ([`pm_geometry::CarriedProfile::extent_along`]).
//! 4. Two parts that are short beside the width of the profile ([`SURFACE_LENGTH`]) are apart where the surfaces that
//!    its curves sweep over them are ([`EnclosedSurface::is_apart_from`]), and the caps at the ends of an open path
//!    from these. Of parts that lie near each other along the path too this is asked once they are shorter
//!    ([`MEETING_LENGTH`]).
//! 5. Otherwise the longer part is halved. Where nothing of this is proven of parts of [`MEETING_LENGTH`] of the width
//!    of the profile, the sweep touches or crosses itself there; parts that lie near each other along the path too are
//!    halved down to the least length of a feature before, since the parts over which rule 1 holds are the shorter the
//!    more the profile is twisted or leans and the nearer it reaches the centre of a bend.
//!
//! A sweep that is regular meets itself first on its boundary: on two side surfaces, or on a cap and a side surface.
//! Two caps are not asked.

use std::cell::{OnceCell, RefCell};
use std::cmp::Ordering;
use std::f64::consts::PI;
use std::rc::Rc;
use std::sync::Arc;

use pm_geometry::{CarriedProfile, CarriedSections, Curve, CurveEval, PlaneSide, Surface, SweepMotion, SweepSurface};
use pm_numerics::{
    Box2, LowerBound, MIN_FEATURE_FACTOR, Range, UpperBound, Vec2, Vec3, compare_exact, is_sliver, larger_exact,
};

use crate::EnclosedSurface;

/// The length of a part of the path, as a share of the width of the profile, at which two parts whose surfaces are not
/// proven apart count as meeting: an eighth. The side surfaces over such a part are nearly flat strips, whose boxes
/// tell them apart down to about a hundred-thousandth of the width; what stays open there touches within the tolerance
/// or crosses. Depends on nothing else.
const MEETING_LENGTH: f64 = 1.0 / 8.0;

/// The length of two parts, as a share of the width of the profile, up to which their surfaces are asked where they lie
/// far from each other along the path: a quarter. The boxes of longer parts are wide beside the gap between them by the
/// height of the arc of the path in them, and halving them costs less than enclosing their surfaces, by about a third
/// over random splines, as much from an eighth to a half. Only a matter of cost.
const SURFACE_LENGTH: f64 = 1.0 / 4.0;

/// An end of an open path ([`SweptPath::meeting`]).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum PathEnd {
    /// Where the first run starts.
    Start,
    /// Where the last run ends.
    End,
}

/// What is known of the sections of one run among themselves ([`SweptRun::new`]).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum RunSections {
    /// Nothing: whether two of them meet is asked.
    Asked,
    /// No two of them meet: the run goes along a line, or turns as a helix whose turns are known to stay apart.
    Apart,
    /// They lie in half planes about the axis of a circular spine, at different angles within one turn, so that no two
    /// of them meet beside the axis: the turn about an axis in the plane of the profile.
    AboutAxis {
        /// Whether the profile reaches the axis, where all the sections meet.
        reached: bool,
    },
}

/// The run of a profile along one segment of the path of a sweep.
///
/// Invariant: `range` runs from the start of the run to its end, two different parameters of the spine of `profile`;
/// over it the motion carries every point of the profile forward through its plane (J > 0), but for the points on the
/// axis of a run about one ([`RunSections::AboutAxis`]). Established by [`SweptRun::new`], the last by its caller.
///
/// # Cost
/// The profile, and the surfaces of its curves once two parts come near each other.
#[derive(Debug)]
pub struct SweptRun {
    profile: CarriedProfile,
    curves: Vec<(Curve, f64, f64)>,
    range: (f64, f64),
    /// The width of the profile: the diagonal of its box.
    width: f64,
    sections: RunSections,
    /// The surfaces its curves sweep, by curve.
    sides: OnceCell<Vec<Surface>>,
}

impl SweptRun {
    /// The run of the profile `curves` by `motion` over `range`.
    ///
    /// # Parameters
    /// - `motion`: the motion, which starts where the profile lies.
    /// - `curves`: the curves of the profile in the world, where the motion starts, each over a range of its parameter.
    /// - `normal`: the unit normal of the plane of the profile, to the side to which the motion carries it.
    /// - `range`: where the run starts and where it ends, parameters of the spine in the order of travel; around a
    ///   closed spine at most a period apart.
    /// - `sections`: what is known of the sections of the run among themselves.
    ///
    /// # Preconditions
    /// At least one curve; the invariant of the type; `sections` holds; the frame of `motion` follows its spine
    /// ([`SweepMotion::follows`]).
    ///
    /// # Cost
    /// That of [`CarriedProfile::new`].
    ///
    /// # Examples
    /// See [`SweptPath::meeting`].
    pub fn new(
        motion: SweepMotion,
        curves: Vec<(Curve, f64, f64)>,
        normal: Vec3,
        range: (f64, f64),
        sections: RunSections,
    ) -> SweptRun {
        let forward = match compare_exact(range.1, range.0, "the ends of a run, which differ") {
            Ordering::Less => -1.0,
            Ordering::Equal | Ordering::Greater => 1.0,
        };
        let whole = curves
            .iter()
            .map(|(curve, t0, t1)| curve.bounding_box(*t0, *t1))
            .reduce(|a, b| a.union(&b))
            .expect("a profile has a curve");
        SweptRun {
            profile: CarriedProfile::new(motion, &curves, normal, forward),
            curves,
            range,
            width: whole.diagonal(),
            sections,
            sides: OnceCell::new(),
        }
    }

    /// The surfaces that its curves sweep, over the curve in u and the spine in v.
    fn sides(&self) -> &[Surface] {
        self.sides.get_or_init(|| {
            let motion = self.profile.motion();
            self.curves
                .iter()
                .map(|(curve, ..)| Surface::Sweep(Arc::new(SweepSurface::along(curve.clone(), motion.clone()))))
                .collect()
        })
    }

    /// True if the parameter `a` of the run does not come after `b` in the order of travel.
    fn is_in_order(&self, a: f64, b: f64) -> bool {
        let order = compare_exact(
            a,
            b,
            "two bounds of parts of one run, the same number where they are one place",
        );
        order == Ordering::Equal
            || order == compare_exact(self.range.0, self.range.1, "the ends of a run, which differ")
    }

    /// Whether the sections from `a` to `b` are proven to lie one behind the other. About an axis those within half a
    /// turn do: the half planes up to there lie on one side of the plane of the first.
    fn follows(&self, a: f64, b: f64, tol: f64) -> bool {
        let part = Range::spanning(a, b);
        match self.sections {
            RunSections::Asked | RunSections::Apart => self.profile.follows(part, tol),
            RunSections::AboutAxis { .. } => is_at_most(part.hi() - part.lo(), PI),
        }
    }
}

/// A part of a run, halved and enclosed once it is asked.
struct Part<'s> {
    /// The run, by its position in the path.
    run: usize,
    /// Where the part starts and ends, in the order of travel.
    from: f64,
    to: f64,
    length: f64,
    sections: OnceCell<CarriedSections>,
    /// Whether its sections are proven to lie one behind the other.
    follows: OnceCell<bool>,
    /// The side surfaces over the part, by curve, with what the questions about them have enclosed so far.
    sides: OnceCell<RefCell<Vec<EnclosedSurface<'s>>>>,
    halves: OnceCell<[Rc<Part<'s>>; 2]>,
}

/// A way along the path from one part to another over at most one joint, divided at a section between them: within a
/// run the one in the middle between the two, across a joint the one there.
struct Way<'p, 's> {
    /// The part where the way starts, and the one where it ends.
    ends: [&'p Part<'s>; 2],
    /// From the start of the first part to the section, and from there to the end of the last part: each as the run and
    /// its bounds in the order of travel.
    stretches: [(usize, f64, f64); 2],
}

impl Way<'_, '_> {
    /// For each of the two parts whether the section is its own last or first one.
    fn touches(&self) -> [bool; 2] {
        let ([first, last], [before, after]) = (self.ends, self.stretches);
        [is_same(before.2, first.to), is_same(after.1, last.from)]
    }
}

/// What is left to ask of a path.
enum Question<'s> {
    /// Whether two sections of a part meet.
    Within(Rc<Part<'s>>),
    /// Whether a section of the one part meets one of the other.
    Between(Rc<Part<'s>>, Rc<Part<'s>>),
}

/// The path of a sweep as the runs of its profile along its segments, asked whether two sections meet (see the module).
///
/// Invariant: every run starts with the profile where the run before it ended; `asked[k]` tells whether the run k and
/// the next one are asked about each other, which then goes on tangentially from it, with as many entries as runs
/// around a closed path, whose last run goes on into the first, and one less along an open one. Established by
/// [`SweptPath::new`], the first by its caller.
#[derive(Debug)]
pub struct SweptPath {
    runs: Vec<SweptRun>,
    asked: Vec<bool>,
    tol: f64,
}

impl SweptPath {
    /// The path of the runs `runs`.
    ///
    /// # Parameters
    /// - `runs`: the runs in the order of travel.
    /// - `asked`: per joint between two runs whether these are asked about each other: as many as runs for a closed
    ///   path, the last joint that from the last run to the first; one less for an open one.
    /// - `tol`: the distance up to which two surfaces of the sweep count as touching.
    ///
    /// # Preconditions
    /// At least one run; the invariant of the type; `tol` > 0 and finite.
    ///
    /// # Cost
    /// O(1).
    ///
    /// # Examples
    /// See [`SweptPath::meeting`].
    pub fn new(runs: Vec<SweptRun>, asked: Vec<bool>, tol: f64) -> SweptPath {
        assert!(!runs.is_empty(), "a path has a run");
        assert!(
            asked.len() == runs.len() || asked.len() + 1 == runs.len(),
            "a path of {} runs has as many joints or one less, got {}",
            runs.len(),
            asked.len()
        );
        SweptPath { runs, asked, tol }
    }

    /// Two runs of the path with sections that touch or cross each other, the same one twice where a run meets itself.
    /// Asked are the sections of each run of which nothing is known ([`RunSections::Asked`]), and those of two runs
    /// that follow each other where [`SweptPath::new`] says so; a caller that builds the faces of the sweep finds all
    /// others as faces that share no edge.
    ///
    /// # Parameters
    /// - `cap_is_apart`: whether the cap at an end of an open path is proven to lie farther than the tolerance from a
    ///   surface over a region of its parameters; true for every question where the sweep has no caps.
    ///
    /// # Returns
    /// The runs in the order of the path; one that meets itself, where there is one, before two that meet each other;
    /// none where no two sections meet. A sweep that comes nearer to itself than the tolerance, or so near that the
    /// enclosures cannot tell, counts as meeting.
    ///
    /// # Cost
    /// The enclosure of the sections of each part, a few per radian that the path turns by, and a box test per pair of
    /// parts met on the way down two binary trees; for the pairs whose boxes meet some extents and halvings, and the
    /// surfaces only where the sweep comes nearer to itself than about a tenth of the width of its profile.
    ///
    /// # Examples
    /// ```
    /// use pm_geometric_algorithms::{RunSections, SweptPath, SweptRun};
    /// use pm_geometry::{Circle, Curve, Frame, Line, SweepMotion, Twist};
    /// use pm_numerics::{LINEAR_RESOLUTION, Vec3};
    ///
    /// // A circle of radius 1 carried along a line of the length 8 onto an arc about the z axis of radius 5: around by
    /// // 5.2 the arc still keeps 0.6 off the line, around by 5.6 it has come into it.
    /// let meeting = |angle: f64| {
    ///     let profile = |centre: Vec3| {
    ///         let frame = Frame::new(centre, Vec3::Y, Vec3::X).expect("a frame");
    ///         vec![(Curve::Circle(Circle::new(frame, 1.0)), 0.0, std::f64::consts::TAU)]
    ///     };
    ///     let (start, joint) = (Vec3::new(5.0, -8.0, 0.0), Vec3::new(5.0, 0.0, 0.0));
    ///     let line = SweepMotion::new(Curve::Line(Line::new(start, Vec3::Y)), Vec3::Z, 0.0, Twist::Rate(0.0));
    ///     let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("a frame");
    ///     let arc = SweepMotion::new(Curve::Circle(Circle::new(frame, 5.0)), Vec3::Z, 0.0, Twist::Rate(0.0));
    ///     let about = RunSections::AboutAxis { reached: false };
    ///     let runs = vec![
    ///         SweptRun::new(line, profile(start), Vec3::Y, (0.0, 8.0), RunSections::Apart),
    ///         SweptRun::new(arc, profile(joint), Vec3::Y, (0.0, angle), about),
    ///     ];
    ///     SweptPath::new(runs, vec![true], LINEAR_RESOLUTION).meeting(|_, _, _| true)
    /// };
    /// assert_eq!(meeting(5.2), None);
    /// assert_eq!(meeting(5.6), Some([0, 1]));
    /// ```
    pub fn meeting(&self, mut cap_is_apart: impl FnMut(PathEnd, &Surface, Box2) -> bool) -> Option<[usize; 2]> {
        let wholes: Vec<Rc<Part>> = (0..self.runs.len())
            .map(|k| Rc::new(self.part(k, self.runs[k].range.0, self.runs[k].range.1)))
            .collect();
        // The last question is asked first: each run about itself, then two about each other.
        let mut pending = Vec::new();
        for (k, whole) in wholes.iter().enumerate() {
            let next = (k + 1) % wholes.len();
            // Two runs around a closed path are one pair.
            let again = next == 0 && wholes.len() == 2;
            if next != k && !again && self.goes_on(k) {
                pending.push(Question::Between(whole.clone(), wholes[next].clone()));
            }
        }
        for (k, whole) in wholes.iter().enumerate() {
            if self.runs[k].sections == RunSections::Asked {
                pending.push(Question::Within(whole.clone()));
            }
        }
        while let Some(question) = pending.pop() {
            match question {
                Question::Within(part) => {
                    if !self.follows_itself(&part) && !self.is_short(&part) {
                        let [first, second] = self.halves(&part);
                        pending.extend([
                            Question::Within(first.clone()),
                            Question::Within(second.clone()),
                            Question::Between(first.clone(), second.clone()),
                        ]);
                    }
                }
                Question::Between(a, b) => match self.between(&a, &b, &mut cap_is_apart) {
                    Pair::Apart => {}
                    Pair::Meets => return Some([a.run, b.run]),
                    Pair::Open => {
                        let of_a = is_at_most(b.length, a.length);
                        let [first, second] = self.halves(if of_a { &a } else { &b });
                        pending.extend([first, second].map(|half| match of_a {
                            true => Question::Between(half.clone(), b.clone()),
                            false => Question::Between(a.clone(), half.clone()),
                        }));
                    }
                },
            }
        }
        None
    }

    /// What the rules of the module tell of two parts.
    fn between<'s>(
        &'s self,
        a: &Part<'s>,
        b: &Part<'s>,
        cap_is_apart: &mut impl FnMut(PathEnd, &Surface, Box2) -> bool,
    ) -> Pair {
        let short = self.is_short(a) && self.is_short(b);
        if self.are_joined(a, b) {
            // The one place where two such parts always meet; around it every section moves forward.
            return match short || self.is_a_section_between(a, b) {
                true => Pair::Apart,
                false => Pair::Open,
            };
        }
        if !self.may_meet(a, b) || self.lie_beside(a, b) || self.is_a_section_between(a, b) {
            return Pair::Apart;
        }
        let width = self.runs[a.run].width;
        let longest = larger_exact(
            a.length,
            b.length,
            "two lengths, the larger of which bounds both; a tie changes nothing",
        );
        let far = self.ways(a, b).all(|way| self.is_wide(&way));
        // The surfaces of parts near each other along the path share or nearly share a rim: shorter parts tell them
        // apart by their sections, at less cost.
        let small = short || is_at_most(longest, width * MEETING_LENGTH);
        if !small && !(far && is_at_most(longest, width * SURFACE_LENGTH)) {
            return Pair::Open;
        }
        if self.surfaces_apart(a, b, cap_is_apart) || small && self.meet_on_an_axis(a, b) {
            return Pair::Apart;
        }
        match small && far || short {
            true => Pair::Meets,
            false => Pair::Open,
        }
    }

    /// The length of the path along the run `run` from `from` to `to`.
    fn length(&self, run: usize, from: f64, to: f64) -> f64 {
        self.runs[run].profile.length_over(Range::spanning(from, to))
    }

    /// The part of the run `run` from `from` to `to`.
    fn part(&self, run: usize, from: f64, to: f64) -> Part<'_> {
        Part {
            run,
            from,
            to,
            length: self.length(run, from, to),
            sections: OnceCell::new(),
            follows: OnceCell::new(),
            sides: OnceCell::new(),
            halves: OnceCell::new(),
        }
    }

    /// The sections over a part.
    fn sections<'p>(&self, part: &'p Part<'_>) -> &'p CarriedSections {
        part.sections.get_or_init(|| {
            self.runs[part.run]
                .profile
                .sections(Range::spanning(part.from, part.to))
        })
    }

    /// The halves of a part, in the order of travel.
    fn halves<'p, 's>(&'s self, part: &'p Part<'s>) -> &'p [Rc<Part<'s>>; 2] {
        part.halves.get_or_init(|| {
            let middle = Range::spanning(part.from, part.to).middle();
            [(part.from, middle), (middle, part.to)].map(|(from, to)| Rc::new(self.part(part.run, from, to)))
        })
    }

    /// True for a part no longer than the least length of a feature, or that cannot be halved.
    fn is_short(&self, part: &Part<'_>) -> bool {
        let middle = Range::spanning(part.from, part.to).middle();
        is_at_most(part.length, MIN_FEATURE_FACTOR * self.tol)
            || is_sliver(part.from, middle)
            || is_sliver(middle, part.to)
    }

    /// Whether the run `k` goes on into the next one and the two are asked about each other. Around a closed path of
    /// one run or two every run goes on into itself or into the other one at both ends.
    fn goes_on(&self, k: usize) -> bool {
        let closed = self.asked.len() == self.runs.len();
        match self.runs.len() {
            1 => closed,
            2 if closed => self.asked[0] || self.asked[1],
            _ => self.asked.get(k) == Some(&true),
        }
    }

    /// The ways along the path between two parts, from `a` to `b` and from `b` to `a`.
    fn ways<'p, 's>(&self, a: &'p Part<'s>, b: &'p Part<'s>) -> impl Iterator<Item = Way<'p, 's>> {
        [(a, b), (b, a)].into_iter().filter_map(|(first, last)| {
            let run = &self.runs[first.run];
            let stretches = if first.run == last.run && run.is_in_order(first.to, last.from) {
                let section = Range::spanning(first.to, last.from).middle();
                [(first.run, first.from, section), (last.run, section, last.to)]
            } else if self.goes_on(first.run) && (first.run + 1) % self.runs.len() == last.run {
                [
                    (first.run, first.from, run.range.1),
                    (last.run, self.runs[last.run].range.0, last.to),
                ]
            } else {
                return None;
            };
            Some(Way {
                ends: [first, last],
                stretches,
            })
        })
    }

    /// Whether the sections over a part are proven to lie one behind the other.
    fn follows_itself(&self, part: &Part<'_>) -> bool {
        *part
            .follows
            .get_or_init(|| self.runs[part.run].follows(part.from, part.to, self.tol))
    }

    /// Whether a section between two parts is proven to have the one behind its plane and the other ahead of it:
    /// farther than the tolerance, where the way from the one to the other is longer than the width of the profile and
    /// the two do not go on into each other. On a shorter way the sweep comes back to itself nowhere but at the centre
    /// of a bend, which the profile does not reach.
    fn is_a_section_between<'s>(&self, a: &Part<'s>, b: &Part<'s>) -> bool {
        self.ways(a, b).any(|way| {
            let plane = OnceCell::new();
            let gap = if self.is_wide(&way) { self.tol } else { 0.0 };
            let sides = [PlaneSide::Behind, PlaneSide::Ahead];
            let parts = way.ends.into_iter().zip(way.touches()).zip(way.stretches).zip(sides);
            parts.into_iter().all(|(((part, touches), (run, from, to)), side)| {
                let run = &self.runs[run];
                if touches {
                    return self.follows_itself(part);
                }
                match run.sections {
                    RunSections::AboutAxis { .. } => run.follows(from, to, self.tol),
                    RunSections::Asked | RunSections::Apart => {
                        let plane = plane.get_or_init(|| {
                            let (run, _, section) = way.stretches[0];
                            self.runs[run].profile.plane_at(section)
                        });
                        run.profile.lies_off(self.sections(part), plane, side, gap)
                    }
                }
            })
        })
    }

    /// Whether a way is longer than the profile is wide.
    fn is_wide(&self, way: &Way<'_, '_>) -> bool {
        let length = way.stretches.iter().map(|&(run, from, to)| self.length(run, from, to));
        !is_at_most(length.sum(), self.runs[way.ends[0].run].width)
    }

    /// Whether the one part goes on into the other: they share a section.
    fn are_joined<'s>(&self, a: &Part<'s>, b: &Part<'s>) -> bool {
        self.ways(a, b).any(|way| way.touches() == [true, true])
    }

    /// Whether two parts of different runs meet on an axis for certain, which is no fault: all the sections of a turn
    /// whose profile reaches its axis hold the points there, and so does the section where the path goes on into the
    /// next run, which the other part holds.
    fn meet_on_an_axis<'s>(&self, a: &Part<'s>, b: &Part<'s>) -> bool {
        let reached = |part: &Part<'_>| self.runs[part.run].sections == RunSections::AboutAxis { reached: true };
        self.ways(a, b).any(|way| {
            let ([first, last], [first_touches, last_touches]) = (way.ends, way.touches());
            first.run != last.run && (reached(first) && last_touches || reached(last) && first_touches)
        })
    }

    /// Whether the boxes of two parts come as near each other as the tolerance.
    fn may_meet<'s>(&self, a: &Part<'s>, b: &Part<'s>) -> bool {
        let [a, b] = [a, b].map(|part| self.sections(part).bounding_box());
        a.expanded(self.tol).intersects(b)
    }

    /// Whether the extents of two parts are farther apart than the tolerance along an axis of one of their frames or
    /// along the line between the middles of their boxes.
    fn lie_beside<'s>(&self, a: &Part<'s>, b: &Part<'s>) -> bool {
        let [of_a, of_b] = [a, b].map(|part| self.sections(part));
        let between = (of_b.bounding_box().center() - of_a.bounding_box().center()).normalized();
        let axes = of_a.frame().into_iter().chain(of_b.frame());
        between.into_iter().chain(axes).any(|d| {
            let of_a = self.runs[a.run].profile.extent_along(of_a, d);
            let of_b = self.runs[b.run].profile.extent_along(of_b, d);
            let gap = larger_exact(
                of_a.lo() - of_b.hi(),
                of_b.lo() - of_a.hi(),
                "the gap between two extents, positive on one side at most; a tie changes nothing",
            );
            LowerBound::new(gap).exceeds(UpperBound::new(self.tol))
        })
    }

    /// Whether the side surfaces over the one part are proven apart from those over the other, and the caps at the ends
    /// of an open path that one of the parts reaches from the side surfaces over the other.
    fn surfaces_apart<'s>(
        &'s self,
        a: &Part<'s>,
        b: &Part<'s>,
        cap_is_apart: &mut impl FnMut(PathEnd, &Surface, Box2) -> bool,
    ) -> bool {
        let sides_apart = {
            let mut sides_a = self.sides(a).borrow_mut();
            let mut sides_b = self.sides(b).borrow_mut();
            sides_a
                .iter_mut()
                .all(|x| sides_b.iter_mut().all(|y| x.is_apart_from(y, self.tol)))
        };
        sides_apart
            && [(a, b), (b, a)].into_iter().all(|(part, other)| {
                let mut ends = self.ends_of(part).into_iter().flatten();
                ends.all(|end| {
                    self.regions(other)
                        .all(|(side, region)| cap_is_apart(end, side, region))
                })
            })
    }

    /// The side surfaces over a part, by curve.
    fn sides<'p, 's>(&'s self, part: &'p Part<'s>) -> &'p RefCell<Vec<EnclosedSurface<'s>>> {
        part.sides.get_or_init(|| {
            let enclosed = |(side, region)| EnclosedSurface::new(side, region);
            RefCell::new(self.regions(part).map(enclosed).collect())
        })
    }

    /// The side surfaces of a run with the regions of their parameters over a part of it.
    fn regions<'s>(&'s self, part: &Part<'_>) -> impl Iterator<Item = (&'s Surface, Box2)> {
        let run = &self.runs[part.run];
        let (from, to) = Range::spanning(part.from, part.to).ends();
        run.sides()
            .iter()
            .zip(&run.curves)
            .map(move |(side, (_, t0, t1))| (side, Box2::new(Vec2::new(*t0, from), Vec2::new(*t1, to))))
    }

    /// The ends of an open path that a part reaches.
    fn ends_of(&self, part: &Part<'_>) -> [Option<PathEnd>; 2] {
        let run = &self.runs[part.run];
        let open = self.asked.len() < self.runs.len();
        [
            (open && part.run == 0 && run.is_in_order(part.from, run.range.0)).then_some(PathEnd::Start),
            (open && part.run + 1 == self.runs.len() && run.is_in_order(run.range.1, part.to)).then_some(PathEnd::End),
        ]
    }
}

/// What is told of two parts of a path.
enum Pair {
    /// No section of the one meets one of the other, but for the one they share.
    Apart,
    /// Two of their sections meet.
    Meets,
    /// Neither is known yet.
    Open,
}

/// Whether the bounds `a` and `b` of two parts are one place.
fn is_same(a: f64, b: f64) -> bool {
    compare_exact(a, b, "two bounds of parts, the same number where they are one place") == Ordering::Equal
}

/// Whether `a` is at most `b`, both measures of a search that a tie does not change.
fn is_at_most(a: f64, b: f64) -> bool {
    compare_exact(
        a,
        b,
        "a measure against the bound of a search, where a tie changes only the work",
    ) != Ordering::Greater
}

#[cfg(test)]
#[path = "swept_path_tests.rs"]
mod tests;
