//! The cross sections of a blend beyond an end of its edge, solved one after another and fitted nowhere.
//!
//! A blend surface tells where its cross sections lie over the range it is fitted over. Whether a face ends its band
//! beyond the end of the edge is a question about the ball alone: it goes on as long as it touches both supports, and
//! what the supports do beyond the edge says where its contact points come to. A [`SectionWalk`] rolls it there. It
//! needs no continuation of the edge for that, no fit and no band, so that nothing fails but the ball itself.
//!
//! **Course.** The centre of a ball that touches both supports runs along a curve of its own, whatever planes its
//! cross sections are taken in, and so does the centre of a chamfer, which lies at its offsets from both. From the end
//! of the edge on the walk takes them across a straight course, the line through the centre along the way it goes
//! there, and lays a new one before the way has turned far from it ([`COURSE_STRETCH`]). A size that changes along the
//! edge goes on by its course over the length walked.
//!
//! **Beyond an edge a chord is measured from.** Such a chamfer ([`pm_geometry::EdgeChord`]) has no edge there to be
//! measured from. It goes on with the offsets at which its two contact points at the end of the edge are the feet of
//! one centre ([`by_offsets`]): between two planes with the lengths it had, and over supports that bend with them.
//!
//! **Steps.** The march of the blend surface ([`super::system`]) finds the cross sections: a step is as long as the
//! ball turns little over it, the whole way where the supports are straight. Between two of them the centre and the
//! contact points run on the cubic through both with their rates; a cross section solved in the middle measures how far
//! that is off, and a step above [`LINEAR_RESOLUTION`] is halved.

use std::cmp::Ordering;
use std::f64::consts::SQRT_2;
use std::sync::Arc;

use pm_geometry::{
    BallCurve, BlendBuild, BlendCourse, BlendDefinition, BlendSection, BlendStart, BlendSupport, BlendSurfaceError,
    Circle, Curve, CurveEval, Frame, Law, Line, NurbsCurve, NurbsCurve2, PCurve, PCurveEval, SectionRejection,
    SectionSolution, SectionStop, Segment, SurfaceEval,
};
use pm_numerics::{
    Comparison, LINEAR_RESOLUTION, Range, SolveError, Vec2, Vec3, classify, compare_exact, compare_with_tolerance,
    floored_tolerance, larger_exact, same_parameter,
};

use super::Build;
use super::frames::framed;

/// How much longer the way of the centre may be than the straight course its cross sections stand across before a new
/// course begins: by the factor √2, where both part by an eighth of a turn. At a quarter no plane across the course
/// meets the way any more. A choice, not a tolerance: where a new course begins changes no cross section.
const COURSE_STRETCH: f64 = SQRT_2;

/// By how much the way of one go grows after a go that reached its end on one course: fourfold, so that a straight way of
/// a thousand sizes takes five goes. A choice between the marches of long goes that end early and the number of short
/// ones.
const STRIDE_GROWTH: f64 = 4.0;

/// How often a step between two cross sections is halved until the cubic through both meets the one in the middle: ten
/// times, down to a thousandth of the step. The error of the cubic falls to a sixteenth per halving, so that a way as
/// smooth as its supports needs one or two; one that still misses it runs over a place where a support is not smooth.
const STEP_HALVINGS: usize = 10;

/// The end of an edge beyond which a walk goes.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum WalkDirection {
    /// Beyond the smaller parameter of the edge, towards smaller ones.
    Down,
    /// Beyond the greater parameter of the edge, towards greater ones.
    Up,
}

impl WalkDirection {
    /// The way from the parameter `from` to `to` in this direction, below 0 where `to` lies behind.
    ///
    /// # Examples
    /// ```
    /// use pm_geometric_algorithms::WalkDirection;
    ///
    /// assert_eq!(WalkDirection::Up.way(1.0, 3.0), 2.0);
    /// assert_eq!(WalkDirection::Down.way(1.0, 3.0), -2.0);
    /// ```
    pub fn way(self, from: f64, to: f64) -> f64 {
        match self {
            WalkDirection::Up => to - from,
            WalkDirection::Down => from - to,
        }
    }

    /// The parameter `way` further on from `from` in this direction.
    ///
    /// # Examples
    /// ```
    /// use pm_geometric_algorithms::WalkDirection;
    ///
    /// assert_eq!(WalkDirection::Up.on(1.0, 2.0), 3.0);
    /// assert_eq!(WalkDirection::Down.on(1.0, 2.0), -1.0);
    /// ```
    pub fn on(self, from: f64, way: f64) -> f64 {
        match self {
            WalkDirection::Up => from + way,
            WalkDirection::Down => from - way,
        }
    }

    /// Two things in the order of their parameters in the order of the walk, or the other way round.
    ///
    /// # Examples
    /// ```
    /// use pm_geometric_algorithms::WalkDirection;
    ///
    /// assert_eq!(WalkDirection::Up.ordered([1.0, 2.0]), [1.0, 2.0]);
    /// assert_eq!(WalkDirection::Down.ordered([1.0, 2.0]), [2.0, 1.0]);
    /// ```
    pub fn ordered<T>(self, [a, b]: [T; 2]) -> [T; 2] {
        match self {
            WalkDirection::Up => [a, b],
            WalkDirection::Down => [b, a],
        }
    }
}

/// The ball of a blend, or its chord, on its way beyond an end of the edge ([`Self::advance`]).
///
/// The parameter of the walk begins at that of the end of the edge and counts the length along the straight courses
/// from there on; it is monotone, and one place has the same parameter in every step.
///
/// Invariant: `at` is a cross section of the definition of `build`, whose contact points lie on `supports` at `places`.
/// Established by [`SectionWalk::new`], and kept by [`SectionWalk::lay_course`] and [`SectionWalk::go_to`].
pub struct SectionWalk {
    /// The supports as the caller gave them, left and right.
    supports: [BlendSupport; 2],
    /// The cross section over the edge, a ball or a chamfer by offsets.
    section: Arc<BlendSection>,
    /// The range of the edge, over which a size that changes has its course.
    edge: Range,
    direction: WalkDirection,
    /// The length over which a new course runs in the parameter: that of the edge where the size changes along it, so
    /// that it changes on by the same course, and the size where it does not.
    length: f64,
    build: BlendBuild,
    at: SectionSolution,
    places: [Vec2; 2],
    /// Whether the course of `build` leads on from there.
    laid: bool,
    /// How far the next go leads.
    stride: f64,
}

/// The way of a contact point over a step on its support ([`SectionStep::contact`]).
#[derive(Clone, Debug)]
pub struct ContactPath {
    /// The curve in space, in the parameter of the walk.
    pub curve: Curve,
    /// The same way in the parameters of the support as the caller gave it.
    pub on_support: PCurve,
}

/// The way of a blend from one cross section to the next ([`SectionWalk::advance`]).
///
/// Invariant: `ends` are two cross sections of one walk on the same supports in the order of their parameters, apart by
/// more than the parameter resolution; between them the centre and the contact points lie within `tolerance` of the
/// curves through both. Established by [`SectionStep::between`].
#[derive(Clone, Debug)]
pub struct SectionStep {
    ends: [SectionSolution; 2],
    contacts: [Option<ContactPath>; 2],
    /// The ball has an arc between its contact points, a chamfer a chord.
    round: bool,
    tolerance: f64,
}

/// A cross section of a blend between its contact points ([`SectionStep::section`]).
#[derive(Clone, Debug)]
pub struct SectionCurve {
    /// The arc of the ball about its centre, or the chord.
    pub curve: Curve,
    /// Its range from the left contact point to the right one.
    pub range: Range,
    /// Both contact points, left and right.
    pub contacts: [Vec3; 2],
}

/// Why a walk ends ([`SectionWalk::advance`]).
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum WalkEnd {
    /// No cross section follows the last one, not even within the linear resolution: the supports become tangent, the
    /// ball fits between them no more, or a support ends. With the error of the solve that failed there.
    NoSection(SolveError),
    /// The centre stands still, so that no course leads on.
    Stands,
}

impl SectionCurve {
    /// The arc about `centre` from `contacts[0]` the shorter way to `contacts[1]`. Empty where both are one point within
    /// the linear resolution, and where they lie opposite each other, which leaves the plane of the arc open.
    ///
    /// # Cost
    /// O(1).
    ///
    /// # Examples
    /// ```
    /// use pm_geometric_algorithms::SectionCurve;
    /// use pm_geometry::CurveEval;
    /// use pm_numerics::{Vec3, sqrt};
    ///
    /// // A quarter of the unit circle about the origin.
    /// let arc = SectionCurve::arc(Vec3::ZERO, [Vec3::X, Vec3::Y]).expect("a quarter turn");
    /// assert!(arc.curve.eval(arc.range.hi()).coincides(Vec3::Y, 1e-12));
    /// assert!(arc.curve.eval(arc.range.middle()).coincides((Vec3::X + Vec3::Y) * sqrt(0.5), 1e-12));
    /// assert!(SectionCurve::arc(Vec3::ZERO, [Vec3::X, -Vec3::X]).is_none());
    /// ```
    pub fn arc(centre: Vec3, contacts: [Vec3; 2]) -> Option<SectionCurve> {
        if contacts[0].coincides(contacts[1], LINEAR_RESOLUTION) {
            return None;
        }
        let [a, b] = contacts.map(|p| p - centre);
        let across = a.cross(b).normalized()?;
        Some(SectionCurve {
            curve: Curve::Circle(Circle::new(Frame::new(centre, across, a)?, a.length())),
            range: Range::new(0.0, a.angle(b)),
            contacts,
        })
    }

    /// The chord from `contacts[0]` to `contacts[1]`; empty where both are one point within the linear resolution.
    ///
    /// # Cost
    /// O(1).
    ///
    /// # Examples
    /// ```
    /// use pm_geometric_algorithms::SectionCurve;
    /// use pm_geometry::CurveEval;
    /// use pm_numerics::Vec3;
    ///
    /// let chord = SectionCurve::chord([Vec3::ZERO, Vec3::X * 2.0]).expect("two points");
    /// assert!(chord.curve.eval(chord.range.middle()).coincides(Vec3::X, 1e-12));
    /// assert!(SectionCurve::chord([Vec3::X, Vec3::X]).is_none());
    /// ```
    pub fn chord(contacts: [Vec3; 2]) -> Option<SectionCurve> {
        if contacts[0].coincides(contacts[1], LINEAR_RESOLUTION) {
            return None;
        }
        let way = contacts[1] - contacts[0];
        Some(SectionCurve {
            curve: Curve::Line(Line::new(contacts[0], way.normalized()?)),
            range: Range::new(0.0, way.length()),
            contacts,
        })
    }
}

/// The cubic over a step through a point of both its ends with its rate there.
fn path_of(ends: &[SectionSolution; 2], motion: impl Fn(&SectionSolution) -> (Vec3, Vec3)) -> Segment<Vec3> {
    let [(a, da), (b, db)] = [motion(&ends[0]), motion(&ends[1])];
    Segment::hermite(ends[0].u, ends[1].u, &[a, da], &[b, db])
}

/// The unknowns of `s` on the support `side` (0 left, 1 right) in the parameters of the solver.
fn solved_place(s: &SectionSolution, side: usize) -> Vec2 {
    Vec2::new(s.x[2 * side], s.x[2 * side + 1])
}

/// The place of the contact point of `s` on the support `side` as the caller gave it, with its rate. Empty where the
/// solver takes a frame of its own and the frame given has no direction there (a pole).
fn given_motion(definition: &BlendDefinition, side: usize, s: &SectionSolution) -> Option<(Vec2, Vec2)> {
    let place = definition.given_place(side, solved_place(s, side));
    if !definition.reframes(side) {
        return Some((place, Vec2::new(s.rate[2 * side], s.rate[2 * side + 1])));
    }
    let surface = support_surface(definition, side);
    let rate = surface
        .derivatives(place.x, place.y, 1)
        .parameters_of(s.contact_rates[side])?;
    Some((place, rate))
}

/// The surface of the support `side` as the caller gave it.
fn support_surface(definition: &BlendDefinition, side: usize) -> &pm_geometry::Surface {
    match definition.given_support(side) {
        BlendSupport::Surface(surface, _) => surface,
        BlendSupport::Curve(_) => unreachable!("a walk rolls on two surfaces ([`SectionWalk::new`])"),
    }
}

impl SectionStep {
    /// The parameters of the walk over which the step leads, ascending also where the walk goes down.
    ///
    /// # Cost
    /// O(1).
    pub fn range(&self) -> Range {
        Range::new(self.ends[0].u, self.ends[1].u)
    }

    /// How far the curves of the step may lie from the exact cross sections: the deviation measured in its middle, at
    /// least the linear resolution.
    ///
    /// # Cost
    /// O(1).
    pub fn tolerance(&self) -> f64 {
        self.tolerance
    }

    /// The way of the contact point on the support `side` (0 left, 1 right); empty where it stands still, as at the
    /// pole of a surface of revolution about whose axis the ball turns.
    ///
    /// # Cost
    /// O(1).
    pub fn contact(&self, side: usize) -> Option<&ContactPath> {
        self.contacts[side].as_ref()
    }

    /// The contact point on the support `side` at `u`.
    ///
    /// # Preconditions
    /// `u` lies in the range of the step.
    ///
    /// # Cost
    /// An evaluation.
    pub fn contact_point(&self, side: usize, u: f64) -> Vec3 {
        match &self.contacts[side] {
            Some(path) => path.curve.eval(u),
            None => self.ends[0].contacts[side],
        }
    }

    /// The cross section at `u` between its contact points: the arc of the ball the shorter way, also of a round whose
    /// curve is another one between the same contact points, or the chord of a chamfer. Empty where both contact points
    /// are one or lie opposite each other on the ball.
    ///
    /// # Preconditions
    /// `u` lies in the range of the step.
    ///
    /// # Cost
    /// Three evaluations.
    pub fn section(&self, u: f64) -> Option<SectionCurve> {
        let contacts = [0, 1].map(|side| self.contact_point(side, u));
        if self.round {
            SectionCurve::arc(self.centre(u), contacts)
        } else {
            SectionCurve::chord(contacts)
        }
    }

    /// The centre at `u`.
    fn centre(&self, u: f64) -> Vec3 {
        path_of(&self.ends, |s| (s.ball, s.ball_rate)).value(u)
    }

    /// The step between `ends`, two cross sections of `definition` in the order of their parameters, and how far its
    /// curves lie from `middle`, a cross section between them.
    ///
    /// # Cost
    /// O(1): the evaluation of both curves and both supports.
    fn between(definition: &BlendDefinition, ends: [SectionSolution; 2], middle: &SectionSolution) -> (Self, f64) {
        let path = |side: usize| {
            let space = path_of(&ends, |s| (s.contacts[side], s.contact_rates[side]));
            let [(a, da), (b, db)] = [
                given_motion(definition, side, &ends[0])?,
                given_motion(definition, side, &ends[1])?,
            ];
            let plane = Segment::hermite(ends[0].u, ends[1].u, &[a, da], &[b, db]);
            // A single piece has no knot between its ends, whatever the multiplicity.
            Some(ContactPath {
                curve: Curve::Nurbs(Arc::new(NurbsCurve::from_joined_pieces(&[space], 1).ok()?)),
                on_support: PCurve::Nurbs2(Arc::new(NurbsCurve2::from_joined_pieces(&[plane], 1).ok()?)),
            })
        };
        let section = definition.section();
        let mut step = SectionStep {
            contacts: [path(0), path(1)],
            round: section.ball_size().is_some(),
            tolerance: LINEAR_RESOLUTION,
            ends,
        };
        let on_both = [0, 1].map(|side| {
            let point = middle.contacts[side];
            let in_space = step.contact_point(side, middle.u).dist(point);
            let on_support = step.contacts[side].as_ref().map_or(0.0, |path| {
                let place = path.on_support.eval(middle.u);
                support_surface(definition, side).eval(place.x, place.y).dist(point)
            });
            larger_exact(
                in_space,
                on_support,
                "distances from one point, the larger of which bounds both",
            )
        });
        let off = on_both
            .into_iter()
            .fold(step.centre(middle.u).dist(middle.ball), |most, off| {
                larger_exact(
                    most,
                    off,
                    "distances from the points of one cross section, the largest bounds the step",
                )
            });
        step.tolerance = floored_tolerance(off);
        (step, off)
    }
}

/// The chamfer by offsets whose contact points lie at `places` on `supports`, with its centre: that of the points
/// nearest to each other on the normals there, which meet in it where the normals lie in one plane. An offset is below
/// 0 where the centre lies beyond its support. Empty where the normals are parallel, as where one support goes over
/// into the other.
///
/// # Preconditions
/// Both supports are surfaces.
///
/// # Cost
/// The evaluation of both supports.
fn by_offsets(supports: &[BlendSupport; 2], places: [Vec2; 2]) -> Option<(BlendSection, Vec3)> {
    let foot = |side: usize| match &supports[side] {
        BlendSupport::Surface(surface, centre) => {
            let at = places[side];
            (surface.eval(at.x, at.y), surface.normal(at.x, at.y) * centre.sign())
        }
        BlendSupport::Curve(_) => unreachable!("a walk rolls on two surfaces ([`SectionWalk::new`])"),
    };
    let ((left, up_left), (right, up_right)) = (foot(0), foot(1));
    if up_left.is_parallel_within(up_right, left.dist(right), LINEAR_RESOLUTION) {
        return None;
    }
    let (on_left, on_right) = Vec3::nearest_on_lines(left, up_left, right, up_right);
    let centre = (left + up_left * on_left + right + up_right * on_right) * 0.5;
    Some((
        BlendSection::Chamfer(Law::Constant(on_left), Law::Constant(on_right)),
        centre,
    ))
}

impl SectionWalk {
    /// The walk beyond the end of `edge` in `direction`, from the cross section there.
    ///
    /// # Parameters
    /// - `supports`: left and right, as for a [`BlendDefinition`].
    /// - `section`: the cross section over `range`; of a round only its ball counts.
    /// - `edge`, `range`: the edge.
    /// - `places`: the places of the contact points of the cross section at the end of the edge on both supports.
    ///
    /// # Preconditions
    /// `range` is longer than the parameter resolution; both supports are surfaces.
    ///
    /// # Errors
    /// [`BlendSurfaceError::Unsupported`] for a cross section a blend surface does not have;
    /// [`BlendSurfaceError::NoSection`] where none stands at the end of the edge, and for a chord measured from the edge
    /// between supports whose normals are parallel there.
    ///
    /// # Cost
    /// A solve of the first cross section; for a size that changes the length of the edge.
    pub fn new(
        supports: [BlendSupport; 2],
        section: &Arc<BlendSection>,
        (edge, range): (&Curve, Range),
        direction: WalkDirection,
        places: [Vec2; 2],
    ) -> Result<SectionWalk, BlendSurfaceError> {
        assert!(
            supports.iter().all(|s| matches!(s, BlendSupport::Surface(..))),
            "a walk beyond the end of an edge rolls on two surfaces"
        );
        let [_, end] = direction.ordered([range.lo(), range.hi()]);
        let size = section.max_size();
        let (section, course) = match section.as_ref() {
            BlendSection::Ball { size, .. } => {
                let round = BlendSection::Ball {
                    size: size.clone(),
                    curve: BallCurve::Arc,
                };
                (Arc::new(round), (edge.clone(), range))
            }
            BlendSection::Chamfer(..) => (section.clone(), (edge.clone(), range)),
            BlendSection::EdgeChord(_) => {
                let none = || unsolved(end, SolveError::Singular);
                let (offsets, centre) = by_offsets(&supports, places).ok_or_else(none)?;
                let along = edge.derivative(end).normalized().ok_or_else(none)?;
                let line = Curve::Line(Line::new(centre - along * end, along));
                (Arc::new(offsets), (line, Range::spanning(end, direction.on(end, size))))
            }
        };
        let (build, at) = Self::solved(&supports, &section, &course, (end, places))?;
        let length = if section.is_constant() {
            size
        } else {
            BlendCourse::of(build.definition(), build.data())
                .length(range.lo(), range.hi())
                .map_err(|error| unsolved(end, error))?
        };
        Ok(SectionWalk {
            supports,
            edge: range,
            direction,
            length,
            laid: false,
            section,
            build,
            at,
            places,
            stride: size,
        })
    }

    /// The definition of the cross sections `section` on `supports` across `course` before its fit, with the one at
    /// `at`, an end of the range of the course, whose contact points lie near `places`.
    ///
    /// # Errors
    /// Those of [`BlendDefinition::new`] and [`BlendBuild::new`]; [`BlendSurfaceError::NoSection`] where Newton finds none.
    fn solved(
        supports: &[BlendSupport; 2],
        section: &Arc<BlendSection>,
        (course, range): &(Curve, Range),
        (at, places): (f64, [Vec2; 2]),
    ) -> Result<(BlendBuild, SectionSolution), BlendSurfaceError> {
        let [left, right] = supports.clone();
        let definition = BlendDefinition::new(
            left,
            right,
            section.clone(),
            course.clone(),
            (range.lo(), range.hi()),
            BlendStart::Section(at, places),
        )?;
        let build = BlendBuild::new(framed(definition), None)?;
        let first = Build::of(&build).first().map_err(|error| unsolved(at, error))?;
        Ok((build, first))
    }

    /// The parameter of the cross section the walk has come to.
    ///
    /// # Cost
    /// O(1).
    pub fn station(&self) -> f64 {
        self.at.u
    }

    /// The contact points of the cross section the walk has come to, left and right.
    ///
    /// # Cost
    /// O(1).
    pub fn contacts(&self) -> [Vec3; 2] {
        self.at.contacts
    }

    /// The next steps on the way: on one course, as far as the stride of the walk, but not beyond `limit`.
    ///
    /// # Preconditions
    /// `limit` lies ahead of [`Self::station`] by more than the parameter resolution.
    ///
    /// # Returns
    /// At least one step, in the order of the walk, each beginning where the one before ends.
    ///
    /// # Errors
    /// [`WalkEnd`] where the way ends: no cross section stands farther on than [`LINEAR_RESOLUTION`] from the one the
    /// walk has come to.
    ///
    /// # Cost
    /// The march of the cross sections, one more in the middle of each step, and one more per halving of a step; towards
    /// the end of the way again for each share of the way that no step leads over.
    pub fn advance(&mut self, limit: f64) -> Result<Vec<SectionStep>, WalkEnd> {
        let rest = self.direction.way(self.at.u, limit);
        assert!(
            !same_parameter(self.at.u, limit)
                && compare_exact(rest, 0.0, "a way told from none by the parameter resolution") == Ordering::Greater,
            "a walk goes on from {} to a place ahead, got {limit}",
            self.at.u
        );
        loop {
            if !self.laid {
                self.lay_course()?;
            }
            let from = self.at.u;
            let to = match compare_exact(self.stride, rest, "ways in the parameter, the shorter of which is gone") {
                Ordering::Less => self.direction.on(from, self.stride),
                Ordering::Equal | Ordering::Greater => limit,
            };
            let mut trail = Vec::new();
            let march = Build::of(&self.build).march_trailed(&self.at, to, Some(&mut trail), None);
            let mut failed = march.err().map(|stopped| stopped.error);
            let mut steps = Vec::new();
            let mut parted = false;
            for next in trail {
                if let Err(error) = self.go_to(&next, STEP_HALVINGS, &mut steps) {
                    failed = Some(error);
                    break;
                }
                if self.parts_from_course() {
                    parted = true;
                    break;
                }
            }
            self.laid = failed.is_none() && !parted;
            let gone = self.direction.way(from, self.at.u);
            if self.laid {
                self.stride *= STRIDE_GROWTH;
                return Ok(steps);
            }
            // The shortest step the march has tried in vain is a share of the way asked. Where that leads no farther than
            // the linear resolution, no shorter one tells more.
            let tried = self.direction.way(from, to) / f64::from(1u32 << super::system::BLEND_MARCH_HALVINGS);
            if let Some(error) = failed {
                match compare_with_tolerance(gone + tried, 0.0, LINEAR_RESOLUTION) {
                    Comparison::Less | Comparison::Within => return Err(WalkEnd::NoSection(error)),
                    Comparison::Greater => {}
                }
            }
            if !steps.is_empty() {
                self.stride = gone;
                return Ok(steps);
            }
            self.stride = tried;
        }
    }

    /// Whether the way of the centre has turned as far from the straight course as [`COURSE_STRETCH`] allows. The
    /// parameter counts the length along the course, so that the rate of the centre is as long as the way is longer.
    fn parts_from_course(&self) -> bool {
        compare_exact(
            self.at.ball_rate.length(),
            COURSE_STRETCH,
            "where a new course begins, which changes no cross section",
        ) == Ordering::Greater
    }

    /// Lay the course of the next go through the cross section the walk has come to, straight along the way of the
    /// centre there.
    ///
    /// # Errors
    /// [`WalkEnd::Stands`] where the centre goes nowhere; [`WalkEnd::NoSection`] where no cross section stands there, as
    /// after a change of support that does not join smoothly.
    fn lay_course(&mut self) -> Result<(), WalkEnd> {
        let u = self.at.u;
        let heading = self.at.ball_rate.normalized().ok_or(WalkEnd::Stands)?;
        let line = Curve::Line(Line::new(self.at.ball - heading * u, heading));
        let range = Range::spanning(u, self.direction.on(u, self.length));
        // The share of the length of the edge at the smaller end of the course: 0 and 1 at the ends of the edge.
        let gone = |end: f64| self.direction.way(end, u) / self.length;
        let share = match self.direction {
            WalkDirection::Up => 1.0 + gone(self.edge.hi()),
            WalkDirection::Down => -1.0 - gone(self.edge.lo()),
        };
        let section = BlendSection::restricted(&self.section, share, share + 1.0);
        let (build, at) = Self::solved(&self.supports, &section, &(line, range), (u, self.places))
            .map_err(|_| WalkEnd::NoSection(SolveError::NotConverged))?;
        self.build = build;
        self.at = at;
        Ok(())
    }

    /// Take the walk to `next`, a cross section of its course, and append the steps to there: one where the cubics through
    /// both meet the cross section in the middle, else those over both halves, at most `halvings` times.
    ///
    /// # Errors
    /// The error of the solve in a middle; [`SolveError::NotConverged`] where the halvings do not suffice. The walk stands
    /// at the end of the last step appended then.
    fn go_to(
        &mut self,
        next: &SectionSolution,
        halvings: usize,
        steps: &mut Vec<SectionStep>,
    ) -> Result<(), SolveError> {
        if same_parameter(self.at.u, next.u) {
            return Ok(());
        }
        let middle = Build::of(&self.build).march(&self.at, (self.at.u + next.u) / 2.0)?;
        let ends = self.direction.ordered([self.at, *next]);
        let (step, off) = SectionStep::between(self.build.definition(), ends, &middle);
        match classify(off, LINEAR_RESOLUTION) {
            Comparison::Less | Comparison::Within => {
                self.move_to(next);
                steps.push(step);
                Ok(())
            }
            Comparison::Greater if halvings == 0 => Err(SolveError::NotConverged),
            Comparison::Greater => {
                self.go_to(&middle, halvings - 1, steps)?;
                self.go_to(next, halvings - 1, steps)
            }
        }
    }

    /// Take the walk to `s`, a cross section of its course.
    fn move_to(&mut self, s: &SectionSolution) {
        let definition = self.build.definition();
        self.places = [0, 1].map(|side| definition.given_place(side, solved_place(s, side)));
        self.at = *s;
    }

    /// Take the walk back to `station` of `step`, one of the steps of the last [`Self::advance`], and roll on from there
    /// on `support` instead of the support `side` (0 left, 1 right): where the contact point goes over an edge onto the
    /// next face, on which it lies at `place`.
    ///
    /// # Preconditions
    /// `station` lies in the range of `step`; `support` is a surface that joins the one before smoothly at `place`.
    ///
    /// # Errors
    /// [`WalkEnd::NoSection`] where the march within the step fails. That no cross section stands on the new supports is
    /// found by the next [`Self::advance`].
    ///
    /// # Cost
    /// A march within the step.
    pub fn onto(
        &mut self,
        (step, station): (&SectionStep, f64),
        side: usize,
        (support, place): (BlendSupport, Vec2),
    ) -> Result<(), WalkEnd> {
        assert!(
            matches!(support, BlendSupport::Surface(..)),
            "a walk beyond the end of an edge rolls on two surfaces"
        );
        let [from, _] = self.direction.ordered(step.ends);
        let at = Build::of(&self.build)
            .march(&from, station)
            .map_err(WalkEnd::NoSection)?;
        self.move_to(&at);
        self.places[side] = place;
        self.supports[side] = support;
        self.laid = false;
        self.stride = self.section.max_size();
        Ok(())
    }
}

/// The failure of the solve of the cross section at `at`.
fn unsolved(at: f64, error: SolveError) -> BlendSurfaceError {
    BlendSurfaceError::NoSection(SectionStop::unresolved(at, SectionRejection::Solve { at, error }))
}
