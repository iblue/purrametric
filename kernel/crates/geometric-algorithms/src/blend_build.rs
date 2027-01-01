//! The build of the data of a blend surface: the exact cross sections (the Newton of the system of four unknowns,
//! [`system`]), the march along the edge, the limits at the run-outs and the cross sections modelled beside them
//! ([`run_out`]), and the fit of the cross sections in chunks ([`chunks`], [`section`]); what the evaluation of the
//! surface does not do.
//!
//! The build reads the definition and the data built so far through the seam of the blend surface
//! ([`BlendDefinition`], [`BlendData`], [`BlendCourse`]) and hands its results to it ([`BlendBuild`],
//! [`BlendSurface::with_chunks`]); it holds both during its work in [`Build`].
//!
//! **Exact cross section.** Four unknowns, (u, v) on each support, and four equations: the contact point plus σ·r
//! times the normal of its support gives the same centre on both sides (σ = 1 for `centre` Positive, −1 for Negative),
//! and the centre lies in the plane perpendicular to the edge at u. The signs pick one of the four solutions. Newton
//! of the numerics solves the system, started from a neighbouring cross section with the predictor of the implicit
//! function theorem (dx/du = −F_x⁻¹ · F_u), which also gives the motion of the centre M′ that tilts the plane of the
//! circle for a variable radius. A chamfer has the same system with one offset per side; one measured from its edge has
//! its own, without a ball ([`edge_chord`]).
//!
//! **Fit.** The spline C3 of the curves M, X, Y and of the contact points on both supports through the exact cross
//! sections at its nodes and their derivatives by u in closed form, refined where the middle of a span deviates; the
//! core over [t0, t1] and the chunks beyond it at the ends the definition fixes, each joined C2 to the one before.
//!
//! **Run-out.** Where the supports become tangent at an end of [t0, t1] ([`BlendRunOuts`](pm_geometry::BlendRunOuts)),
//! the contact points fall together in the common point S of the supports and the system is singular, since all its
//! columns lie in the common tangent plane. The cross section there is the limit: the centre S ± r·n in closed form
//! with the common normal n, the full circle about it, and both contact points at the shoulder, which the data keep
//! ([`RunOutSection`](pm_geometry::RunOutSection)). Beside that end the supports open too little for the system to tell
//! how the cross sections move, and nearer to it where across the edge they lie: up to the limit the motion alone or
//! the cross sections as a whole are modelled, as the definition says for that end ([`run_out`]). Where
//! a contact curve meets the edge at an end while the supports still open
//! ([`RunOutEnd::Meets`](pm_geometry::RunOutEnd::Meets)), the system is regular there and the surface grows from inside
//! the range as at a tangent end, without a limit; before the surface is built, the side test of
//! [`GeometricAlgorithmsBlendSurface::contact_offsets`] tells where that happens.
//!
//! **Guide.** The fourth equation holds the centre in the normal plane of the curve that guides the cross sections
//! ([`pm_geometry::BlendGuide`]). The guide is the Edge where its normal planes stay ordered. A ball
//! that runs out at tangency or loses its Edge coordinate travels along the spine of its centres
//! ([`guide`]). The same section solve and fit apply to both.

use pm_geometry::SectionStop;
use std::cmp::Ordering;
use std::sync::Arc;

use pm_geometry::{
    BlendBuild, BlendCourse, BlendData, BlendDefinition, BlendSection, BlendStart, BlendSupport, BlendSurface,
    BlendSurfaceError, ContactPoint, Continuation, CrossSection, Curve, CurveEval, DomainLimit, Law, PCurve,
    SectionRejection, SectionSolution, SupportSide, SurfaceEval,
};
use pm_numerics::{
    Comparison, Placement, Range, SolveError, Vec2, Vec3, compare_exact, compare_parameters, parameter_resolution_at,
    same_parameter,
};

mod blended;
mod chunks;
mod closing;
mod conic_band;
mod contact;
mod curvature;
mod curvature_fit;
mod edge_chord;
mod frames;
mod guide;
mod longitudinal;
mod opening;
mod ridge;
mod run_out;
mod section;
mod support;
mod system;
mod walk;

pub use blended::GeometricAlgorithmsBlended;
pub(crate) use blended::blend_opening;
pub use contact::ContactContinuation;
pub use curvature::{CurvatureBounds, FittedCurvatureStrip, GeometricAlgorithmsBlendBuild, RowsBeyond};
pub use curvature_fit::{GeometricAlgorithmsCurvatureStrip, SupportSearch};
pub use edge_chord::{ContactCrossing, ContactWay, OnTheWay, SoughtContact};
pub use opening::ExposedSection;
pub use ridge::BlendRidge;
pub use run_out::run_out_opening;
pub use system::BLEND_MARCH_HALVINGS;
pub(crate) use system::{Refused, aim_of, marched, refusal, way_of};
pub use walk::{ContactPath, SectionCurve, SectionStep, SectionWalk, WalkDirection, WalkEnd};

#[cfg(test)]
mod blended_tests;
#[cfg(test)]
mod chord_tests;
#[cfg(test)]
mod conic_tests;
#[cfg(test)]
mod contact_tests;
#[cfg(test)]
mod course_tests;
#[cfg(test)]
mod curvature_tests;
#[cfg(test)]
mod folds_tests;
#[cfg(test)]
mod guide_tests;
#[cfg(test)]
mod nearest_tests;
#[cfg(test)]
mod seam_tests;
#[cfg(test)]
mod spine_tests;
#[cfg(test)]
pub(crate) mod tests;
#[cfg(test)]
mod tube_tests;
#[cfg(test)]
mod walk_tests;
#[cfg(test)]
mod width_tests;

#[cfg(test)]
pub(crate) use chunks::nearest_solution;
use support::Closing;
#[cfg(test)]
pub(crate) use support::SupportPoint;

/// A blend surface as its build reads it: the definition and the data so far, of a build before its core
/// ([`BlendBuild`]) or of a surface ([`BlendSurface`]). Carries the steps of the build.
///
/// Invariant: `data` are those of `definition`. Established by [`Build::of`] and [`Build::of_surface`], which take
/// both from one build or one surface.
///
/// # Cost
/// Two pointers and the closings, `Copy`.
#[derive(Clone, Copy)]
pub(crate) struct Build<'s> {
    definition: &'s BlendDefinition,
    data: &'s BlendData,
    /// What closes the gap between the supports at the tangent ends of `definition`.
    closings: [Option<Closing>; 2],
}

/// A window ending within parameter resolution of the available
/// stations asks nothing beyond them.
fn needs_extension(ahead: bool, wanted: f64, end: f64) -> bool {
    match compare_parameters(wanted, end) {
        Comparison::Greater => ahead,
        Comparison::Less => !ahead,
        Comparison::Within => false,
    }
}

impl<'s> Build<'s> {
    /// The build `build` before its core.
    ///
    /// # Cost
    /// That of [`Closing::at_ends`].
    pub(crate) fn of(build: &'s BlendBuild) -> Build<'s> {
        Build {
            definition: build.definition(),
            data: build.data(),
            closings: Closing::at_ends(build.definition()),
        }
    }

    /// The surface `surface`, for a cross section of it or a chunk beyond its data.
    ///
    /// # Cost
    /// That of [`Closing::at_ends`].
    pub(crate) fn of_surface(surface: &'s BlendSurface) -> Build<'s> {
        Build {
            definition: surface.definition(),
            data: surface.data(),
            closings: Closing::at_ends(surface.definition()),
        }
    }

    /// The curve whose normal planes carry the cross sections ([`BlendCourse::guiding`]): the edge, continued beyond
    /// the ends of its data where a continuation is given, or the spine.
    ///
    /// # Cost
    /// O(1).
    fn course(&self) -> BlendCourse<'s> {
        BlendCourse::guiding(self.definition, self.data)
    }

    /// The edge itself, continued beyond the ends of its data where a continuation is given ([`BlendCourse::of`]),
    /// whatever guides the cross sections. The law of a variable radius uses its arc length.
    ///
    /// # Cost
    /// O(1).
    fn edge_course(&self) -> BlendCourse<'s> {
        BlendCourse::of(self.definition, self.data)
    }
}

/// The build with the limit of the cross section ([`Build::run_out_section`]) at every end where its supports become
/// tangent; `build` itself where they do so at none.
///
/// # Preconditions
/// No limit is set yet.
///
/// # Errors
/// [`BlendSurfaceError::NoSection`] at the start where it has no cross section, and at an end where the limit there is
/// not found.
///
/// # Cost
/// The first cross section and that of each limit.
fn with_run_outs(mut build: BlendBuild) -> Result<BlendBuild, BlendSurfaceError> {
    let ends = [build.definition().t0(), build.definition().t1()];
    if let BlendStart::RunOuts(r) = *build.definition().start() {
        let first = Build::of(&build).first().map_err(unsolved(r.start.at()))?;
        for (k, end) in ends.into_iter().enumerate() {
            let limit = Build::of(&build).run_out_section(k, first).map_err(unsolved(end))?;
            if let Some(limit) = limit {
                build.set_run_out(k, limit);
            }
        }
    }
    Ok(build)
}

/// The surface of the build `build` from its first cross section on: where it runs out at an end where its supports
/// become tangent the limit of the cross section there ([`with_run_outs`]), then the core of the fit over [t0, t1]
/// ([`Build::core`]), whatever guides its cross sections ([`pm_geometry::BlendGuide`]).
///
/// # Errors
/// [`BlendSurfaceError::NoSection`] at the start where it has no cross section, at an end where the limit there is
/// not found, and where the core has no cross section.
///
/// # Cost
/// That of the limits and of the fit of the core.
fn built(build: BlendBuild, continuation: Option<Arc<dyn Continuation>>) -> Result<BlendSurface, BlendSurfaceError> {
    let build = with_run_outs(build)?;
    let data = Build::of(&build);
    match data.core() {
        Ok(core) => Ok(build.finished(core)),
        Err(stop) if guide::can_follow_centres(build.definition()) => {
            // The plane field of the Edge could not carry the full run.
            // A second parameterization has to establish the same branch
            // and endpoints. Preserve the first rejection if neither works.
            data.follow_centres(continuation).map_err(|why| {
                pm_trace::Trace::step(pm_trace::Module::GeometricAlgorithms, "procedural.spine", || {
                    (format!("Edge {stop:?}, centre path {why:?}"), Vec::new())
                });
                BlendSurfaceError::NoSection(stop)
            })
        }
        Err(stop) => Err(BlendSurfaceError::NoSection(stop)),
    }
}

/// A failed solve at a known station of the guide.
fn unsolved(at: f64) -> impl Fn(SolveError) -> BlendSurfaceError {
    move |error| BlendSurfaceError::NoSection(SectionStop::unresolved(at, SectionRejection::Solve { at, error }))
}

/// The surface of `definition` along an edge that `continuation` continues beyond the ends of the data of its curve
/// ([`BlendSurface::new_continued`](GeometricAlgorithmsBlendSurface::new_continued)): a definition guided by its edge
/// runs over its spine where the rule of the spine asks for one ([`guide::spine_guides`]); a definition guided by a
/// spine already, that of the blend it continues on other supports, runs over that spine. A sphere support with a pole
/// near the piece is solved in a frame of its own ([`frames::framed`]).
///
/// # Errors
/// As for [`BlendSurface::new_continued`](GeometricAlgorithmsBlendSurface::new_continued).
///
/// # Cost
/// As for [`BlendSurface::new_continued`](GeometricAlgorithmsBlendSurface::new_continued).
pub(crate) fn defined(
    definition: BlendDefinition,
    continuation: Option<Arc<dyn Continuation>>,
) -> Result<BlendSurface, BlendSurfaceError> {
    // Only a circle has a limit where its supports touch; the band of a conic closes there as a strip ([`conic_band`]).
    if !definition.profile().is_circle()
        && matches!(definition.start(), BlendStart::RunOuts(r) if r.touches().iter().any(Option::is_some))
    {
        return Err(BlendSurfaceError::Unsupported);
    }
    let definition = frames::framed(definition);
    let (t0, t1) = (definition.t0(), definition.t1());
    let start = *definition.start();
    let build = BlendBuild::new(definition, continuation.clone())?;
    if let BlendStart::RunOuts(r) = start {
        for (k, end) in r.touches().iter().enumerate() {
            if let Some(seeds) = end
                && Build::of(&build).offset_collapses(if k == 0 { t0 } else { t1 }, *seeds)
            {
                return Err(BlendSurfaceError::NoSection(SectionStop::limit(if k == 0 {
                    t0
                } else {
                    t1
                })));
            }
        }
    }
    if !guide::spine_guides(build.definition()) {
        return built(build, continuation);
    }
    let on_spine = Build::of(&build).spine_definition()?;
    built(BlendBuild::new(on_spine, continuation)?, None)
}

/// What the supports of a round and what lies beside them tell of its ball along a run of an Edge
/// ([`GeometricAlgorithmsBlendSurface::ball_along`]).
///
/// Invariant: `crosses_at` lies in the range of the run. The walk along the balls establishes it.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct BallAlong {
    /// The place of the Edge beside the contact on the crossed support of the first ball that the walk meets beyond a
    /// centre of curvature of a support: it crosses that support, and the round has no cross section there. None where
    /// the walk meets no such ball, which proves nothing.
    pub crosses_at: Option<f64>,
    /// Whether the ball fits somewhere on the run.
    pub room: Room,
}

/// Whether a ball that touches both supports of a round fits somewhere along a run of an Edge, so that it crosses
/// nothing of what it must not cross.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Room {
    /// It fits at a place of the run.
    Somewhere,
    /// It crosses something at every place of the run, also between those that were asked.
    Nowhere,
    /// Neither is known.
    Untold,
}

impl Room {
    /// The answer for two runs together.
    ///
    /// # Examples
    /// ```
    /// use pm_geometric_algorithms::Room;
    ///
    /// assert_eq!(Room::Nowhere.with(Room::Nowhere), Room::Nowhere);
    /// // One place where it fits is enough, and only both runs together tell that there is none.
    /// assert_eq!(Room::Untold.with(Room::Somewhere), Room::Somewhere);
    /// assert_eq!(Room::Nowhere.with(Room::Untold), Room::Untold);
    /// ```
    pub fn with(self, other: Room) -> Room {
        match (self, other) {
            (Room::Somewhere, _) | (_, Room::Somewhere) => Room::Somewhere,
            (Room::Untold, _) | (_, Room::Untold) => Room::Untold,
            (Room::Nowhere, Room::Nowhere) => Room::Nowhere,
        }
    }
}

/// The extension of the geometric algorithms on [`BlendSurface`]: its build from a definition, the extension of its
/// data to a window, and the questions to it that need an exact cross section. The geometry evaluates the surface on
/// its data; what solves a cross section is here.
pub trait GeometricAlgorithmsBlendSurface {
    /// A place of `edge` in `range` at which the supports `left` and `right` alone prove that a round of the radius
    /// `radius` has no cross section: where the ball that touches both lies beyond a centre of curvature of one of them
    /// and so crosses that support. How far a construction of the band gets is not asked, and where a Face on a
    /// support ends neither. And whether the ball fits somewhere along `range`: `clearance` gives for the centre of a
    /// ball how far the nearest point of what it must not cross lies from it.
    ///
    /// The balls are followed by the travel of a contact point, at each station that of the support whose offset the
    /// ball shrinks most, which stays regular where the centre and the other contact stand still at a centre of
    /// curvature of that support; so the order of the supports does not matter wherever the parameters of both are
    /// regular along the walk. A sphere beside a support without a signed distance in closed form keeps the frame it is
    /// given, also where a pole of it lies between `edge` and the contacts, and a contact across that pole is out of
    /// the reach of Newton: under a dome whose pole lies on the axis of a rim, whether the walk proves depends on where
    /// it starts and on which support is `left` (open). The walk starts at the first ball along the run whose contact
    /// on `left`, or where there is none on `right`, lies in a normal plane of `edge`, tried from the start of `range`
    /// on a step of a march apart, each grown from the seeds `seeds`, the parameters of the start of `edge` on both
    /// supports, the largest ball at one place starting the continuation at the next. It goes ahead to where it has
    /// covered the run: where its contact leaves an open run past an end after it was on it, or where it comes back to
    /// its seed. On an open run it also goes back from the seed. A station belongs to the run where the place of `edge`
    /// beside the contact it follows lies in `range`, however far the run turns; for a ball beyond a centre of
    /// curvature that is its contact on the support it crosses. Beside an end of an open run the contact it follows may
    /// change sides, and its place may leave the run and come back; the walk ends where it first leaves. At each
    /// station both supports are asked. The walk follows the least stretch of their offsets (`Principal::stretch` of
    /// the geometry) and narrows each of its least values down to a short step, so that no stretch beyond a centre of
    /// curvature between two of its stations is missed, unless the stretch of the other support lies lower at both,
    /// within what the least value rises over a step, a thousandth on a rod; it bisects back to the first contact
    /// beyond one. A ball that only reaches a centre of curvature within the linear resolution is not beyond it.
    ///
    /// As long as no ball fits, the walk goes on around the whole run, with neighbouring stations so close that they
    /// tell for every place between them too. Either both lie beyond a centre, the stretch at both farther below 0 than
    /// it changes between them; or their balls cross deeper together than the way of the centre between them is long:
    /// a ball crosses as deep as the radius exceeds the clearance about its centre, and that depth changes from place to
    /// place by no more than the centre moves. What stays unproved is that the curvature of a support does not go back
    /// and forth within one step, less than a tenth of the radius: that would hide a place at which the ball fits.
    ///
    /// # Returns
    /// The place of `edge` beside the contact on the crossed support of the first such ball on the run that the walk
    /// meets, in `range`, and whether the ball fits somewhere on the run. Neither is told where no ball along the run
    /// has its contact on either support across it, and where a support is a curve. The contacts of a ball many times
    /// the radius of a rod lie far along its wall, across the rim from a window of its normal planes only, which
    /// narrows as the ball grows. The places tried miss it where it is narrower than their step, and the search misses
    /// it where its continuation from the largest ball of the place before keeps a ball across the window without
    /// reaching the full radius, since the ball is then not grown from `edge` there. Within the domain of the wall
    /// such balls form an arc instead of a ring as well: the walk ends where a contact comes to the end of the domain,
    /// and whether the ball fits stays untold.
    ///
    /// # Preconditions
    /// `radius` is above 0, `range` has increasing ends in the domain of `edge`, and `seeds` are the parameters of `edge`
    /// at the start of `range` on the supports. `clearance` gives no less than the distance to the nearest point, and any length from the
    /// radius on where that lies no nearer than the contacts.
    ///
    /// # Cost
    /// The length of `edge` over `range`. The seed, on each support in turn until one has it: per place tried a Newton
    /// solve for the smallest ball and one for the largest ball of the place before, then the continuation in the
    /// radius from there, about three solves in all, one of them refused, where the scale at which the ball stops
    /// existing moves by less than 2⁻ᴷ to the next place (`BLEND_MARCH_HALVINGS`), and at most about 5 K + 3 where it
    /// moves far; as many places as steps of a march cover the run, at most `BLEND_MARCH_STEPS`, and a continuation
    /// from `edge` where the full radius is reached. Where no ball of the full radius exists along the run, that search
    /// of both supports is the whole cost, at most about 2 (5 K + 3) `BLEND_MARCH_STEPS` solves. Then at most two
    /// walks, each of at most `BLEND_MARCH_STEPS` Newton solves of the section system for every `BLEND_MARCH_STEPS`
    /// steps of a tenth of the radius that the length asks, with the curvatures of both supports and two feet on `edge`
    /// at each, those of narrowing per least value of the stretch, and `clearance` at those that do not lie well beyond
    /// a centre, up to the first ball that fits. A walk whose steps have to be much shorter than a tenth of the radius
    /// over much of the run ends before it covers it.
    ///
    /// # Examples
    /// ```
    /// use pm_geometric_algorithms::{GeometricAlgorithmsBlendSurface, Room};
    /// use pm_geometry::{BlendSupport, BlendSurface, Circle, Curve, Cylinder, Frame, NormalSide, Plane, Surface};
    /// use pm_numerics::{Vec2, Vec3};
    /// use std::f64::consts::TAU;
    ///
    /// // The inside of the rim of a Cylinder of radius 2 under its top: a ball of 3 crosses the mantle everywhere,
    /// // already at the start; a ball of 1.9 rolls around it.
    /// let axis = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("perpendicular axes");
    /// let top = Frame::new(Vec3::new(0.0, 0.0, 3.0), Vec3::Z, Vec3::X).expect("perpendicular axes");
    /// let along = |r: f64| {
    ///     BlendSurface::ball_along(
    ///         [
    ///             BlendSupport::Surface(Surface::Cylinder(Cylinder::new(axis, 2.0)), NormalSide::Negative),
    ///             BlendSupport::Surface(Surface::Plane(Plane::new(top)), NormalSide::Negative),
    ///         ],
    ///         r,
    ///         Curve::Circle(Circle::new(top, 2.0)),
    ///         (0.0, TAU),
    ///         [Vec2::new(0.0, 3.0), Vec2::new(2.0, 0.0)],
    ///         // The mantle lies 2 from the axis.
    ///         |centre| 2.0 - Vec2::new(centre.x, centre.y).length(),
    ///     )
    /// };
    /// // Beyond the axis the ball touches the mantle from the far side and crosses it all around the rim.
    /// let large = along(3.0);
    /// assert!(large.crosses_at.is_some_and(|at| at.abs() < 1e-9) && large.room == Room::Nowhere);
    /// let small = along(1.9);
    /// assert_eq!((small.crosses_at, small.room), (None, Room::Somewhere));
    /// ```
    fn ball_along(
        supports: [BlendSupport; 2],
        radius: f64,
        edge: Curve,
        range: (f64, f64),
        seeds: [Vec2; 2],
        clearance: impl Fn(Vec3) -> f64,
    ) -> BallAlong;

    /// Rolls between two known terminal sections on open supports. The
    /// two pairs of contact parameters are in support order, at the start
    /// and end of `range`. The order from left to right orients the march
    /// and the midpoint of the arc defines its angular origin. Neither
    /// terminal requires a foot or a tangent on the Edge.
    ///
    /// # Preconditions
    /// The interval has increasing ends in the domain of the Edge and each
    /// contact is in the domain of its support.
    ///
    /// # Errors
    /// [`BlendSurfaceError::Unsupported`] for a closed run, a support other
    /// than a Surface or a section other than a constant ball. A failure to
    /// reach a terminal section or to fit returns [`BlendSurfaceError::NoSection`].
    ///
    /// # Cost
    /// One offset march and one band fit, linear storage in the number
    /// of accepted stations and fitting spans.
    ///
    /// # Examples
    /// ```
    /// use pm_geometric_algorithms::GeometricAlgorithmsBlendSurface;
    /// use pm_geometry::{BlendSection, BlendSupport, BlendSurface, Curve, Frame, Law, Line, NormalSide, Plane, Surface};
    /// use pm_numerics::{LINEAR_RESOLUTION, Vec2, Vec3};
    /// use std::sync::Arc;
    /// let support = |normal| {
    ///     let frame = Frame::new(Vec3::ZERO, normal, Vec3::X).expect("perpendicular axes");
    ///     BlendSupport::Surface(Surface::Plane(Plane::new(frame)), NormalSide::Negative)
    /// };
    /// let roll = BlendSurface::between_contacts(
    ///     [support(-Vec3::Y), support(Vec3::Z)],
    ///     Arc::new(BlendSection::circular(Law::Constant(1.0))),
    ///     Curve::Line(Line::new(Vec3::ZERO, Vec3::X)),
    ///     (0.0, 5.0),
    ///     [1.0, 4.0].map(|x| [Vec2::new(x, -1.0), Vec2::new(x, 1.0)]),
    /// ).expect("two tangent sections on the same straight run");
    /// let last = roll.section_at(5.0).expect("the prescribed limit");
    /// assert!(last.ball.coincides(Vec3::new(4.0, 1.0, -1.0), LINEAR_RESOLUTION));
    /// ```
    fn between_contacts(
        supports: [BlendSupport; 2],
        section: Arc<BlendSection>,
        edge: Curve,
        range: (f64, f64),
        contacts: [[Vec2; 2]; 2],
    ) -> Result<BlendSurface, BlendSurfaceError>;

    /// The blend surface between `left` and `right` along `edge`, whose face lies over [t0, t1], its first cross
    /// section found at `start` ([`BlendStart`]). Checks that there is a cross section at every t of [t0, t1] by
    /// building the chunk of the fit over it.
    ///
    /// # Preconditions
    /// t0 < t1; the left support lies at negative place on the cross section at the start (see [`SupportSide`]); a
    /// start at a cross section lies at t0 or t1; a start between run-outs strictly between them. A support may be a
    /// surface or a curve on the surface of a face ([`BlendSupport`]).
    ///
    /// # Errors
    /// [`BlendSurfaceError::NoSection`] at the first t where there is no cross section;
    /// [`BlendSurfaceError::Unsupported`] for a chamfer whose offsets vary, or that lies on a curve or runs out: its
    /// cross section has no meaning where a support is a line in it, and a chord without a width has no cross section.
    ///
    /// # Cost
    /// The fit over [t0, t1]: a few Newton solves of the system of four unknowns per node
    /// and per check, one of each per span; for a course that is not constant the arc length of the edge.
    ///
    /// # Examples
    /// ```
    /// use std::sync::Arc;
    ///
    /// use pm_geometric_algorithms::GeometricAlgorithmsBlendSurface;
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
    ///         Arc::new(BlendSection::circular(Law::Constant(r))),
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
    fn new(
        left: BlendSupport,
        right: BlendSupport,
        section: Arc<BlendSection>,
        edge: Curve,
        t0: f64,
        t1: f64,
        start: BlendStart,
    ) -> Result<Self, BlendSurfaceError>
    where
        Self: Sized;

    /// [`BlendSurface::new`] over `range` = (t0, t1) along an edge that `continuation` continues beyond the ends of the
    /// data of its curve (the data of an intersection, bounded where they end): the cross sections there, of the range
    /// or of an extension
    /// ([`BlendSurface::extended`]), lie along the pieces it gives, which the surface keeps with its data. The
    /// definition holds the edge as built: the surface is the same (==, its hash) whatever it was extended to. A
    /// surface that runs out where its supports become tangent, a circle of constant radius between two surfaces along
    /// an open Edge, runs over its spine ([`pm_geometry::BlendGuide::Spine`]). A constant ball between two
    /// Surfaces can also use its spine when the Edge cannot carry the whole run.
    ///
    /// # Preconditions
    /// As for [`BlendSurface::new`]; `continuation` continues `edge`, and its answers depend on the edge alone: two
    /// continuations of the same edge give the same pieces for the same questions, whatever was asked of them before.
    /// The data over a place and the arc length beyond the data of the edge rest on this.
    ///
    /// # Errors
    /// As for [`BlendSurface::new`]; [`BlendSurfaceError::NoSection`] also where the edge cannot be continued up to an
    /// end of [t0, t1].
    ///
    /// # Cost
    /// As for [`BlendSurface::new`], and the pieces of the continuation over [t0, t1] beyond the data of the edge.
    #[allow(
        clippy::too_many_arguments,
        reason = "the parameters of a blend surface, its start and what continues its edge"
    )]
    fn new_continued(
        left: BlendSupport,
        right: BlendSupport,
        section: Arc<BlendSection>,
        edge: Curve,
        range: (f64, f64),
        start: BlendStart,
        continuation: Option<Arc<dyn Continuation>>,
    ) -> Result<BlendSurface, BlendSurfaceError>;

    /// Where the contact points of the ball of the blend between `left` and `right` along `edge` lie at u, from the
    /// edge across it: the cross section at u found by continuation in the radius from edge(u) at `seeds`, the
    /// parameters on the left and the right support of a point near it (as [`BlendStart::Edge`] finds it at t0), and
    /// per side the signed length along its circle from the shoulder point, the point of the circle towards the edge,
    /// to the contact point. Each contact point lies on its side of the edge where its length is negative on the left
    /// and positive on the right; there the cross section has it ([`BlendSurface::section_at`]). Where the band is
    /// narrow, the shoulder point lies at edge(u) moved along the motion of the ball into the plane of the circle: a
    /// length that vanishes tells that the contact curve of its side passes through edge(u), and its sign on which side
    /// of the edge the contact curve runs there. Where the plane of the circle holds edge(u), the lengths are the
    /// distances of the contact points from the edge up to the second order of the band. The side test of a blend that
    /// may run out along the edge, before its surface is built: no surface is built, only the first cross section of
    /// one at u.
    ///
    /// # Preconditions
    /// As for [`BlendSurface::new`] with the range `range` and u in it; the supports are surfaces, not curves.
    ///
    /// # Errors
    /// [`BlendSurfaceError::NoSection`] at u where the continuation in the radius finds no ball (the supports are
    /// tangent at edge(u), where the system is singular), or the ball has no circle ([`BlendSurface::section_at`]);
    /// [`BlendSurfaceError::Unsupported`] as for [`BlendSurface::new`].
    ///
    /// # Cost
    /// [`BLEND_MARCH_HALVINGS`] + 2 Newton solves of the system of four unknowns; for a course that is not constant the
    /// arc length of the edge over `range`.
    ///
    /// # Examples
    /// ```
    /// use std::sync::Arc;
    ///
    /// use pm_geometric_algorithms::GeometricAlgorithmsBlendSurface;
    /// use pm_geometry::{BlendSection, BlendSupport, BlendSurface, Curve, Frame, Law, Line, NormalSide};
    /// use pm_geometry::{Plane, Surface};
    /// use pm_numerics::{Vec2, Vec3};
    ///
    /// let plane = |origin, normal| Surface::Plane(Plane::new(Frame::new(origin, normal, Vec3::X).expect("a frame")));
    /// let (front, top) = (plane(Vec3::ZERO, -Vec3::Y), plane(Vec3::new(0.0, 0.0, 10.0), Vec3::Z));
    /// let corner = Vec3::new(0.0, 0.0, 10.0);
    /// let seed = |s: &Surface| s.uv_of(corner, Vec2::ZERO).expect("a plane has the parameters of every point");
    /// // The ball of r = 2 between two perpendicular planes touches each on its side, an eighth of a turn about its
    /// // centre from the shoulder point at the edge: π/4 · r along its circle.
    /// let [left, right] = BlendSurface::contact_offsets(
    ///     BlendSupport::Surface(front.clone(), NormalSide::Negative),
    ///     BlendSupport::Surface(top.clone(), NormalSide::Negative),
    ///     Arc::new(BlendSection::circular(Law::Constant(2.0))),
    ///     Curve::Line(Line::new(corner, Vec3::X)),
    ///     (0.0, 5.0),
    ///     1.0,
    ///     [seed(&front), seed(&top)],
    /// )
    /// .expect("a ball fits between two perpendicular planes");
    /// let quarter = std::f64::consts::FRAC_PI_4 * 2.0;
    /// assert!((left + quarter).abs() < 1e-9 && (right - quarter).abs() < 1e-9);
    /// ```
    fn contact_offsets(
        left: BlendSupport,
        right: BlendSupport,
        section: Arc<BlendSection>,
        edge: Curve,
        range: (f64, f64),
        u: f64,
        seeds: [Vec2; 2],
    ) -> Result<[f64; 2], BlendSurfaceError>;

    /// The contact points of the ball of the blend between `left` and `right` along `edge` at u, left and right: the
    /// cross section at u found as for [`GeometricAlgorithmsBlendSurface::contact_offsets`], from edge(u) at `seeds`.
    ///
    /// # Preconditions
    /// As for [`GeometricAlgorithmsBlendSurface::contact_offsets`].
    ///
    /// # Errors
    /// As for [`GeometricAlgorithmsBlendSurface::contact_offsets`].
    ///
    /// # Cost
    /// As for [`GeometricAlgorithmsBlendSurface::contact_offsets`].
    ///
    /// # Examples
    /// ```
    /// use std::sync::Arc;
    ///
    /// use pm_geometric_algorithms::GeometricAlgorithmsBlendSurface;
    /// use pm_geometry::{BlendSection, BlendSupport, BlendSurface, Curve, Frame, Law, Line, NormalSide};
    /// use pm_geometry::{Plane, Surface};
    /// use pm_numerics::{Vec2, Vec3};
    ///
    /// let plane = |origin, normal| Surface::Plane(Plane::new(Frame::new(origin, normal, Vec3::X).expect("a frame")));
    /// let (front, top) = (plane(Vec3::ZERO, -Vec3::Y), plane(Vec3::new(0.0, 0.0, 10.0), Vec3::Z));
    /// let corner = Vec3::new(0.0, 0.0, 10.0);
    /// let seed = |s: &Surface| s.uv_of(corner, Vec2::ZERO).expect("a plane has the parameters of every point");
    /// // The ball of r = 2 between two perpendicular planes touches each 2 from the edge.
    /// let [left, right] = BlendSurface::contact_points(
    ///     BlendSupport::Surface(front.clone(), NormalSide::Negative),
    ///     BlendSupport::Surface(top.clone(), NormalSide::Negative),
    ///     Arc::new(BlendSection::circular(Law::Constant(2.0))),
    ///     Curve::Line(Line::new(corner, Vec3::X)),
    ///     (0.0, 5.0),
    ///     1.0,
    ///     [seed(&front), seed(&top)],
    /// )
    /// .expect("a ball fits between two perpendicular planes");
    /// assert!(left.coincides(Vec3::new(1.0, 0.0, 8.0), 1e-9));
    /// assert!(right.coincides(Vec3::new(1.0, 2.0, 10.0), 1e-9));
    /// ```
    fn contact_points(
        left: BlendSupport,
        right: BlendSupport,
        section: Arc<BlendSection>,
        edge: Curve,
        range: (f64, f64),
        u: f64,
        seeds: [Vec2; 2],
    ) -> Result<[Vec3; 2], BlendSurfaceError>;

    /// The surface over the window [w0, w1] of u, as far as its cross sections reach: a new value with every chunk of
    /// this one, and on each side where the window reaches beyond the end of the data the next chunks up to the first
    /// that holds the end of the window, each whole, at the end the definition fixes for it
    /// ([`BlendDefinition::chunk_end`]), and joined C2 to the chunk before. The data so reach the window or beyond it.
    /// An end at which the data end for a reason of their own ([`DomainLimit`]) stays where it is, and so do the data
    /// of a closed edge, which repeat. This surface itself where the window asks nothing beyond its data. The extension
    /// of whoever needs the surface beyond its data, who names the window: the surface itself never grows.
    ///
    /// The result follows from the definition and the window alone, whatever was extended before: a surface extended
    /// to a window and then to a wider one is the surface extended to the wider one at once, and two extensions of one
    /// surface have the same values wherever both have data. The chunks double in length outwards.
    ///
    /// # Preconditions
    /// w0 ≤ w1, both finite, and so is the end of the chunk that holds each: it lies within twice the reach of the
    /// window beyond [t0, t1] and a quarter of its length.
    ///
    /// # Cost
    /// The fit of each new chunk, up to twice the stretch the window reaches beyond the data and a
    /// quarter of [t0, t1]; a copy of the pointers to the chunks. O(1) where the window asks nothing beyond the data.
    fn extended(&self, w0: f64, w1: f64) -> BlendSurface;

    /// The exact cross section at u, in the space of the definition, its contact points on the supports in the
    /// parameters of the solver ([`pm_geometry::BlendDefinition::left`]): Newton from the fitted contact points; beyond
    /// an end of the data where the window ends ([`DomainLimit::EndOfData`]), marched from the cross section at that end
    /// through the breaks of the edge, as the fit of an extension would march, without fitting. None where the blended
    /// edge is not defined at u ([`CurveEval::domain`](pm_geometry::CurveEval::domain)): the system of the cross
    /// section holds the point of the edge at u; none beyond an end of the data with another limit, where the cross
    /// sections end. Where the edge ends no farther than the parameter resolution before u, the cross section is that
    /// of its end.
    ///
    /// # Errors
    /// [`BlendSurfaceError::NoSection`] if there is none at u, also where the edge is not defined at u or u lies beyond
    /// an end of the data where the cross sections end, or the march there stops.
    ///
    /// # Cost
    /// The domain of the edge at u (for an intersection curve its tracing up to u, on first use), then one Newton;
    /// beyond the data a march and a cross section per break of the edge up to u.
    fn section_at(&self, u: f64) -> Result<CrossSection, BlendSurfaceError>;

    /// The exact point at (u, v), for checks and for building the fit: the cross section at u from the system, the
    /// point at v on its circle, mapped with the placement.
    ///
    /// # Errors
    /// [`BlendSurfaceError::NoSection`] if there is no cross section at u.
    fn exact(&self, u: f64, v: f64) -> Result<Vec3, BlendSurfaceError>;

    /// The contact point with a support at u: in space (with the placement), on the support as its caller gave it
    /// ([`pm_geometry::BlendDefinition::given_place`]) and on the blend. On the support in the parameters of its image
    /// under the placement ([`pm_geometry::SurfaceEval::similar`]), which lies in the world beside the blend: those of
    /// the support itself, times its factors under a placement with a scale.
    ///
    /// # Errors
    /// [`BlendSurfaceError::NoSection`] if there is no cross section at u.
    fn contact(&self, u: f64, side: SupportSide) -> Result<ContactPoint, BlendSurfaceError>;

    /// The first knot of the fit from `from` towards `to` at which the band between the contact points does not move
    /// forward everywhere ([`BlendSurface::band_folds_with`]), with the exact cross sections of [`Self::section_at`].
    ///
    /// # Cost
    /// Per knot an exact cross section and the first derivatives of the fit.
    fn band_folds(&self, from: f64, to: f64) -> Option<f64>;

    /// Whether the contact point with the support on `side` goes forward nowhere from `from` to `to`
    /// ([`BlendSurface::contact_runs_back_throughout_with`]), with the exact cross sections of [`Self::section_at`].
    ///
    /// # Preconditions
    /// `from` < `to`.
    ///
    /// # Cost
    /// Per knot, and some tens of times per knot at which the point goes forward most, an exact cross section and the
    /// first derivatives of the fit.
    fn contact_runs_back_throughout(&self, side: SupportSide, from: f64, to: f64) -> bool;

    /// Find a single ridge inside a closed band of balls of constant radius.
    /// The two PCurves bound the region covered by other balls. Returns none
    /// for a regular band, a ridge reaching the contacts or an unresolved fold.
    ///
    /// # Preconditions
    /// The band has fitted sections over its original range.
    ///
    /// # Cost
    /// One scan over the knots followed by a bounded refinement of the ridge.
    /// Each station solve integrates over the spans between its two contacts.
    fn inner_ridge(&self) -> Option<BlendRidge>;

    /// Find the exposed arc of a planar opening of a round. The plane must contain
    /// the circular section at `u`. The retained wall continues towards `other`.
    /// Returns none for a regular section or a fold without two resolved cusps
    /// inside `arc`, or where the cut cannot be verified against the rolling balls.
    ///
    /// # Preconditions
    /// Both stations are finite and `arc` is a finite interval of section angles.
    ///
    /// # Cost
    /// A section evaluation, then for a folded arc one pass over the knots
    /// up to the tangency, with a bounded fit and distance checks along the trace.
    fn exposed_section(&self, plane: &pm_geometry::Plane, arc: Range, u: f64, other: f64) -> Option<ExposedSection>;

    /// The contact curve with the support `side` in the parameter plane of the blend over [u0, u1], and on the support,
    /// with their deviation ([`BlendSurface::contact_pcurves_with`]), fitted through the exact contact points of
    /// [`Self::contact`] where the fit of the cross sections does not carry them accurately enough. On the support as
    /// its caller gave it ([`BlendSurface::support`]): where the solver parametrizes it in a frame of its own
    /// ([`pm_geometry::BlendDefinition::reframes`]), the curve on the support of the solver taken into the parameter
    /// plane of the given one, the one place where a curve goes back from the solver's frame, its deviation added. In
    /// the parameters of the image of that support under the placement, as the place of [`Self::contact`].
    ///
    /// # Errors
    /// [`BlendSurfaceError::NoSection`] where a cross section is missing or a fit does not converge.
    ///
    /// # Cost
    /// As for [`BlendSurface::contact_pcurves_with`]; where the solver has a frame of its own, the curve on the given
    /// support as [`GeometricAlgorithmsCurve::pcurve_on`](crate::GeometricAlgorithmsCurve::pcurve_on) fits it.
    fn contact_pcurves(&self, side: SupportSide, u0: f64, u1: f64) -> Result<(PCurve, PCurve, f64), BlendSurfaceError>;
}

/// What `read` takes from the cross section at u of the blend between `supports` along `edge` over `range`, found by
/// continuation in the radius from edge(u) at `seeds` ([`GeometricAlgorithmsBlendSurface::contact_offsets`]): no
/// surface is built, only that cross section.
///
/// # Errors
/// As for [`GeometricAlgorithmsBlendSurface::contact_offsets`]; [`BlendSurfaceError::NoSection`] where `read` fails.
///
/// # Cost
/// As for [`GeometricAlgorithmsBlendSurface::contact_offsets`], and `read`.
fn grown_section<T>(
    [left, right]: [BlendSupport; 2],
    section: Arc<BlendSection>,
    edge: Curve,
    range: (f64, f64),
    (u, seeds): (f64, [Vec2; 2]),
    read: impl FnOnce(&Build<'_>, &SectionSolution) -> Result<T, SolveError>,
) -> Result<T, BlendSurfaceError> {
    let definition = frames::framed(BlendDefinition::new(
        left,
        right,
        section,
        edge,
        range,
        BlendStart::Edge(seeds),
    )?);
    // The solver may parametrize a support in a frame of its own, and the seeds with it.
    let BlendStart::Edge(seeds) = *definition.start() else {
        unreachable!("the solver keeps the kind of the start")
    };
    let build = BlendBuild::new(definition, None)?;
    let at = Build::of(&build);
    at.grown_at(u, seeds, &mut Vec::new())
        .and_then(|s| read(&at, &s))
        .map_err(unsolved(u))
}

/// The exact solution of the system of the cross section of `surface` at u, with `build` the build of the surface: as
/// [`GeometricAlgorithmsBlendSurface::section_at`] finds it, which says where there is none. Where the course of the
/// cross sections ends no farther than the parameter resolution before u, it is that of the end: a place that comes to
/// the end by another way than the edge does, as a length along a chain, lies a rounding beside it.
///
/// # Errors
/// [`BlendSurfaceError::NoSection`] if there is none at u; unresolved where the course of the cross sections is not
/// defined at u, which says nothing about their size.
///
/// # Cost
/// That of [`GeometricAlgorithmsBlendSurface::section_at`].
fn solution_at(surface: &BlendSurface, build: &Build<'_>, u: f64) -> Result<SectionSolution, BlendSurfaceError> {
    let resolution = parameter_resolution_at(u);
    let course = build.course().domain(u - resolution, u + resolution);
    if course.range.is_none() {
        let ended = course.start.or(course.end);
        let why = SectionRejection::Domain(ended.expect("an empty domain names why it ends"));
        return Err(BlendSurfaceError::NoSection(SectionStop::unresolved(u, why)));
    }
    let u = course.end_within(u, resolution);
    let (lo, hi) = surface.data_range();
    let at = if surface.is_closed() {
        Placement::Within
    } else {
        Range::new(lo, hi).holds(u)
    };
    match at {
        Placement::Within => {
            let fitted = surface.fitted_point(u);
            build
                .solve(u, [fitted.left.x, fitted.left.y, fitted.right.x, fitted.right.y])
                .map_err(unsolved(u))
        }
        Placement::Before | Placement::Beyond => {
            let ahead = at == Placement::Beyond;
            if surface.data().ends()[usize::from(ahead)] != Some(DomainLimit::EndOfData) {
                return Err(BlendSurfaceError::NoSection(SectionStop::limit(u)));
            }
            let end = if ahead { hi } else { lo };
            let fitted = surface.fitted_point(end);
            let start = build
                .solve(end, [fitted.left.x, fitted.left.y, fitted.right.x, fitted.right.y])
                .map_err(unsolved(end))?;
            let breaks = if ahead {
                build.course().spans(end, u)
            } else {
                build.course().spans(u, end)
            };
            match build.march_breaks(&breaks, start) {
                (marched, None) => Ok(marched[marched.len() - 1]),
                (_, Some((_, stop))) => Err(BlendSurfaceError::NoSection(SectionStop::unresolved(u, stop.rejection))),
            }
        }
    }
}

/// The contact point of `surface` with the support `side` at u, of its exact cross section
/// ([`GeometricAlgorithmsBlendSurface::section_at`]): in space with the placement, on the support in the parameters of
/// the solver, and on the blend.
///
/// # Errors
/// [`BlendSurfaceError::NoSection`] if there is no cross section at u.
///
/// # Cost
/// That of the cross section.
fn solver_contact(surface: &BlendSurface, u: f64, side: SupportSide) -> Result<ContactPoint, BlendSurfaceError> {
    let point = surface.section_at(u)?.contacts[side.index()];
    Ok(ContactPoint {
        position: surface.placement().apply_point(point.position),
        ..point
    })
}

impl GeometricAlgorithmsBlendSurface for BlendSurface {
    fn between_contacts(
        [left, right]: [BlendSupport; 2],
        section: Arc<BlendSection>,
        edge: Curve,
        range: (f64, f64),
        [start, end]: [[Vec2; 2]; 2],
    ) -> Result<BlendSurface, BlendSurfaceError> {
        let def = BlendDefinition::new(left, right, section, edge, range, BlendStart::Section(range.0, start))?;
        if def.is_closed() || !guide::can_follow_centres(&def) {
            return Err(BlendSurfaceError::Unsupported);
        }
        let frames = frames::solver_frames(&def);
        let terminal = def.restarted(BlendStart::Section(range.1, end))?.solved_in(frames);
        let BlendStart::Section(_, end) = *terminal.start() else {
            unreachable!("the solver keeps the prescribed section")
        };
        let build = BlendBuild::new(def.solved_in(frames), None)?;
        Build::of(&build).between_contacts(end)
    }

    fn ball_along(
        [left, right]: [BlendSupport; 2],
        radius: f64,
        edge: Curve,
        range: (f64, f64),
        seeds: [Vec2; 2],
        clearance: impl Fn(Vec3) -> f64,
    ) -> BallAlong {
        let section = Arc::new(BlendSection::circular(Law::Constant(radius)));
        let build = BlendDefinition::new(left, right, section, edge, range, BlendStart::Edge(seeds))
            .map(frames::framed)
            .and_then(|definition| BlendBuild::new(definition, None));
        match build {
            Ok(build) if guide::can_follow_centres(build.definition()) => Build::of(&build).ball_along(clearance),
            Ok(_) | Err(_) => BallAlong {
                crosses_at: None,
                room: Room::Untold,
            },
        }
    }

    fn new(
        left: BlendSupport,
        right: BlendSupport,
        section: Arc<BlendSection>,
        edge: Curve,
        t0: f64,
        t1: f64,
        start: BlendStart,
    ) -> Result<BlendSurface, BlendSurfaceError> {
        BlendSurface::new_continued(left, right, section, edge, (t0, t1), start, None)
    }

    fn new_continued(
        left: BlendSupport,
        right: BlendSupport,
        section: Arc<BlendSection>,
        edge: Curve,
        (t0, t1): (f64, f64),
        start: BlendStart,
        continuation: Option<Arc<dyn Continuation>>,
    ) -> Result<BlendSurface, BlendSurfaceError> {
        let definition = BlendDefinition::new(left, right, section, edge, (t0, t1), start)?;
        defined(definition, continuation)
    }

    fn contact_offsets(
        left: BlendSupport,
        right: BlendSupport,
        section: Arc<BlendSection>,
        edge: Curve,
        range: (f64, f64),
        u: f64,
        seeds: [Vec2; 2],
    ) -> Result<[f64; 2], BlendSurfaceError> {
        grown_section([left, right], section, edge, range, (u, seeds), |at, s| {
            at.contact_offsets(s)
        })
    }

    fn contact_points(
        left: BlendSupport,
        right: BlendSupport,
        section: Arc<BlendSection>,
        edge: Curve,
        range: (f64, f64),
        u: f64,
        seeds: [Vec2; 2],
    ) -> Result<[Vec3; 2], BlendSurfaceError> {
        grown_section([left, right], section, edge, range, (u, seeds), |_, s| Ok(s.contacts))
    }

    fn extended(&self, w0: f64, w1: f64) -> BlendSurface {
        assert!(
            w0.is_finite()
                && w1.is_finite()
                && compare_exact(w0, w1, "the ends of a window as given") != Ordering::Greater,
            "a blend surface is extended to a finite window, got [{w0}, {w1}]"
        );
        if self.is_closed() {
            return self.clone();
        }
        let build = Build::of_surface(self);
        let mut chunks = self.data().chunks().to_vec();
        let (mut core, mut ends) = (self.data().core(), self.data().ends());
        for (k, wanted) in [w0, w1].into_iter().enumerate() {
            let ahead = k == 1;
            while ends[k] == Some(DomainLimit::EndOfData) {
                let outermost = if ahead { chunks.last() } else { chunks.first() }
                    .expect("the data of a blend surface hold its core")
                    .clone();
                let end = if ahead { outermost.hi() } else { outermost.lo() };
                if !needs_extension(ahead, wanted, end) {
                    break;
                }
                let index = if ahead { chunks.len() - core } else { core + 1 };
                // Where the course of the edge ends at the end of the data, the data end with its reason: the end of
                // the data of the edge where nothing continues it, or why its continuation does not go on.
                let course = if ahead {
                    build.course().domain(end, self.definition().chunk_end(ahead, index))
                } else {
                    build.course().domain(self.definition().chunk_end(ahead, index), end)
                };
                let reach = course.range.map(|r| if ahead { r.hi() } else { r.lo() });
                if reach.is_none_or(|r| same_parameter(r, end)) {
                    ends[k] = Some(if ahead { course.end } else { course.start }.unwrap_or(DomainLimit::NoSection));
                    break;
                }
                match build.chunk(ahead, &outermost, self.definition().chunk_end(ahead, index)) {
                    Some(chunk) => {
                        ends[k] = Some(chunk.limit().unwrap_or(DomainLimit::EndOfData));
                        if ahead {
                            chunks.push(Arc::new(chunk));
                        } else {
                            chunks.insert(0, Arc::new(chunk));
                            core += 1;
                        }
                    }
                    None => ends[k] = Some(DomainLimit::NoSection),
                }
            }
        }
        if chunks.len() == self.data().chunks().len() && ends == self.data().ends() {
            return self.clone();
        }
        // Every chunk added ends at its chunk end of the definition, or before it with its limit, and a limited one
        // stays the outermost, as `with_chunks` asserts: a limit other than `EndOfData` ends the loop, and after one
        // with `EndOfData` (the course of the edge ends there) the next round finds the course ending at that end and
        // stops without a chunk.
        self.with_chunks(chunks, core, ends)
    }

    fn section_at(&self, u: f64) -> Result<CrossSection, BlendSurfaceError> {
        let build = Build::of_surface(self);
        let solved = solution_at(self, &build, u)?;
        build.cross_section(&solved).map_err(unsolved(u))
    }

    fn exact(&self, u: f64, v: f64) -> Result<Vec3, BlendSurfaceError> {
        let c = self.section_at(u)?;
        let (a, b) = self.profile().point(v);
        Ok(self.placement().apply_point(c.centre + c.x * a + c.y * b))
    }

    fn contact(&self, u: f64, side: SupportSide) -> Result<ContactPoint, BlendSurfaceError> {
        let point = solver_contact(self, u, side)?;
        let place = self.definition().given_place(side.index(), point.uv);
        let uv = match self.support(side) {
            BlendSupport::Surface(surface, _) => {
                let factors = surface.parameter_factors(self.placement());
                Vec2::new(place.x * factors.x, place.y * factors.y)
            }
            // On a curve the place is its parameter.
            BlendSupport::Curve(on) => Vec2::new(place.x * on.curve().parameter_factor(self.placement()), place.y),
        };
        Ok(ContactPoint { uv, ..point })
    }

    fn exposed_section(&self, plane: &pm_geometry::Plane, arc: Range, u: f64, other: f64) -> Option<ExposedSection> {
        ExposedSection::of(self, plane, arc, u, other)
    }

    fn inner_ridge(&self) -> Option<BlendRidge> {
        if self.is_closed() { BlendRidge::of(self) } else { None }
    }

    fn band_folds(&self, from: f64, to: f64) -> Option<f64> {
        self.band_folds_with(from, to, |u| self.section_at(u))
    }

    fn contact_runs_back_throughout(&self, side: SupportSide, from: f64, to: f64) -> bool {
        self.contact_runs_back_throughout_with(side, from, to, |u| self.section_at(u))
    }

    fn contact_pcurves(&self, side: SupportSide, u0: f64, u1: f64) -> Result<(PCurve, PCurve, f64), BlendSurfaceError> {
        let (on_blend, on_support, deviation) =
            self.contact_pcurves_with(side, u0, u1, |u| solver_contact(self, u, side))?;
        let (given, fit) = frames::given_curve(self.definition(), side, on_support, (u0, u1))?;
        let factors = self.support(side).surface().parameter_factors(self.placement());
        let placed = given.mapped(1.0, factors).expect(
            "a contact curve on a support is a NURBS curve, which follows every factor, and on a sphere, where it may \
             be another, both parameters are angles, whose factors are 1",
        );
        Ok((on_blend, placed, deviation + self.length_in_world(fit)))
    }
}
