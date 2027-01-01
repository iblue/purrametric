//! The definition of a blend surface as its build reads it: its parts and the values that follow from them alone, and
//! the supports and the cross section of a fitted point evaluated without data. The build of the data reads the
//! definition only through these; the evaluation of the surface uses them as well.

use std::cmp::Ordering;
use std::sync::Arc;

use pm_numerics::{Vec2, Vec3, compare_exact};

use super::{
    BlendDefinition, BlendGuide, BlendRunOuts, BlendStart, BlendSurfaceError, GivenSupport, RunOutEnd, RunOutStart,
    SectionCircle, SectionPoint, SectionProfile, SectionShape, chunk_end_of,
};
use crate::blend::{BallCurve, BallSize, BlendSection, BlendSupport, ContactPoint};
use crate::curve::Curve;
use crate::eval::{CurveEval, SurfaceEval};
use crate::sphere::Sphere;
use crate::surface::Surface;

impl BlendDefinition {
    /// The left support, at negative place on the cross section, as the solver of the cross sections parametrizes it.
    ///
    /// # Cost
    /// O(1).
    pub fn left(&self) -> &BlendSupport {
        &self.left
    }

    /// The right support, at positive place on the cross section, as the solver of the cross sections parametrizes it.
    ///
    /// # Cost
    /// O(1).
    pub fn right(&self) -> &BlendSupport {
        &self.right
    }

    /// The same definition with the solver of the cross sections parametrizing the sphere support of each side that
    /// `frames` gives a sphere for in the frame of that sphere: the support taken as that sphere and the places of the
    /// start on it taken into its parameters ([`Sphere::place_from`]), the one place where places come into the
    /// solver's frame; the support as given kept beside it, with the place of the start on it, next to which every
    /// place handed back is unrolled ([`BlendDefinition::given_place`]). A side without a sphere stays as it is.
    ///
    /// # Parameters
    /// - `frames`: per side (left, right) the sphere of the support in the frame of the solver, or none.
    ///
    /// # Returns
    /// The definition, the same surface as a set of points.
    ///
    /// # Preconditions
    /// Where `frames` gives a sphere, the support of that side is a sphere as given
    /// ([`BlendDefinition::given_support`]), with the centre and the radius of the one given, each within the linear
    /// resolution, and with the same handedness of its frame, so that its normal keeps its direction.
    ///
    /// # Cost
    /// Per sphere given an inversion per place of the start on its side, and a shared copy of the support as given.
    ///
    /// # Examples
    /// ```
    /// use std::sync::Arc;
    ///
    /// use pm_geometry::{BlendDefinition, BlendSection, BlendStart, BlendSupport, Circle, Curve, Frame, Law};
    /// use pm_geometry::{NormalSide, Plane, Sphere, Surface, SurfaceEval};
    /// use pm_numerics::{Vec2, Vec3, asin};
    ///
    /// // A ball on a plate: the edge is the circle of radius 4 around the pole of the sphere about z.
    /// let ball = Sphere::new(Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("a frame"), 5.0);
    /// let top = Frame::new(Vec3::new(0.0, 0.0, 3.0), Vec3::Z, Vec3::X).expect("a frame");
    /// let seed = Vec2::new(0.0, asin(0.6));
    /// let given = BlendDefinition::new(
    ///     BlendSupport::Surface(Surface::Sphere(ball), NormalSide::Positive),
    ///     BlendSupport::Surface(Surface::Plane(Plane::new(top)), NormalSide::Positive),
    ///     Arc::new(BlendSection::circular(Law::Constant(1.0))),
    ///     Curve::Circle(Circle::new(top, 4.0)),
    ///     (0.0, 1.0),
    ///     BlendStart::Edge([seed, Vec2::new(4.0, 0.0)]),
    /// )
    /// .expect("a ball");
    /// // The solver takes the sphere about x; the start comes along, the given sphere stays.
    /// let about_x = Sphere::new(Frame::new(Vec3::ZERO, Vec3::X, Vec3::Y).expect("a frame"), 5.0);
    /// let solved = given.clone().solved_in([Some(about_x), None]);
    /// assert_eq!(solved.given_support(0), given.left());
    /// assert!(solved.reframes(0) && !solved.reframes(1));
    /// assert_eq!(solved.left(), &BlendSupport::Surface(Surface::Sphere(about_x), NormalSide::Positive));
    /// let BlendStart::Edge([place, _]) = *solved.start() else { panic!("the start stays a start at the edge") };
    /// assert!(about_x.eval(place.x, place.y).coincides(ball.eval(seed.x, seed.y), 1e-12));
    /// // A place handed back by the solver is one of the sphere as given.
    /// assert!(solved.given_place(0, place).coincides(seed, 1e-12));
    /// ```
    pub fn solved_in(mut self, frames: [Option<Sphere>; 2]) -> BlendDefinition {
        for (side, frame) in frames.into_iter().enumerate() {
            let Some(frame) = frame else {
                continue;
            };
            let given = self.given_support(side).clone();
            let BlendSupport::Surface(Surface::Sphere(sphere), normal) = &given else {
                panic!("the solver takes a frame of its own for a sphere support, got {given:?}");
            };
            assert!(
                sphere.frame().is_mirrored() == frame.frame().is_mirrored(),
                "the frame of the solver keeps the handedness of the sphere as given, so that its normal stays"
            );
            let reference = start_places(&self.start)[side];
            self.start = start_mapped(&self.start, side, |place| frame.place_from(sphere, place, Vec2::ZERO));
            let solver = BlendSupport::Surface(Surface::Sphere(frame), *normal);
            match side {
                0 => self.left = solver,
                _ => self.right = solver,
            }
            self.given[side] = Some(Arc::new(GivenSupport {
                support: given,
                reference,
            }));
        }
        self
    }

    /// The support of `side` (0 left, 1 right) as its caller gave it: the one the solver parametrizes in a frame of its
    /// own ([`BlendDefinition::solved_in`]), otherwise the support itself ([`BlendDefinition::support_at`]). The places
    /// on it that the surface hands back are in its parameters ([`BlendDefinition::given_place`]).
    ///
    /// # Preconditions
    /// `side` is 0 or 1.
    ///
    /// # Cost
    /// O(1).
    pub fn given_support(&self, side: usize) -> &BlendSupport {
        match &self.given[side] {
            Some(given) => &given.support,
            None => self.support_at(side),
        }
    }

    /// Whether the solver of the cross sections parametrizes the support of `side` (0 left, 1 right) in a frame of its
    /// own ([`BlendDefinition::solved_in`]): the places it carries on that support are then not those of the support
    /// as given.
    ///
    /// # Preconditions
    /// `side` is 0 or 1.
    ///
    /// # Cost
    /// O(1).
    pub fn reframes(&self, side: usize) -> bool {
        self.given[side].is_some()
    }

    /// The place on the support of `side` (0 left, 1 right) as its caller gave it of the place `place` of the solver:
    /// the one place where places go back from the solver's frame to the given one, u unrolled next to the place of
    /// the start as given ([`Sphere::place_from`]); `place` itself where the solver takes the support as given.
    ///
    /// # Preconditions
    /// `side` is 0 or 1; `place` lies in the domain of the support of the solver.
    ///
    /// # Cost
    /// O(1): an evaluation and an inversion of a sphere where the solver has a frame of its own.
    pub fn given_place(&self, side: usize, place: Vec2) -> Vec2 {
        let Some(given) = &self.given[side] else {
            return place;
        };
        match (&given.support, self.support_at(side)) {
            (BlendSupport::Surface(Surface::Sphere(to), _), BlendSupport::Surface(Surface::Sphere(from), _)) => {
                to.place_from(from, place, given.reference)
            }
            _ => unreachable!("only a sphere support is parametrized in a frame of the solver's own"),
        }
    }

    /// The same definition started at `start` instead, a start in the parameters of the solver: the supports, the
    /// supports as given, the cross section, the edge and the range stay, and the edge guides the cross sections
    /// ([`BlendGuide::Edge`]). For a definition of the same blend over its spine
    /// ([`BlendDefinition::guided_by_spine`]).
    ///
    /// # Preconditions
    /// As for [`BlendDefinition::new`] with this range and `start`.
    ///
    /// # Errors
    /// As for [`BlendDefinition::new`].
    ///
    /// # Cost
    /// O(1).
    pub fn restarted(&self, start: BlendStart) -> Result<BlendDefinition, BlendSurfaceError> {
        let mut restarted = BlendDefinition::new(
            self.left.clone(),
            self.right.clone(),
            self.section.clone(),
            self.edge.clone(),
            (self.t0, self.t1),
            start,
        )?;
        restarted.given = self.given.clone();
        Ok(restarted)
    }

    /// The cross section, shared with the face.
    ///
    /// # Cost
    /// O(1).
    pub fn section(&self) -> &Arc<BlendSection> {
        &self.section
    }

    /// The blended edge, in the space of the definition.
    ///
    /// # Cost
    /// O(1).
    pub fn edge(&self) -> &Curve {
        &self.edge
    }

    /// The curve whose normal planes carry the balls ([`BlendGuide`]).
    ///
    /// # Cost
    /// O(1).
    pub fn guide(&self) -> &BlendGuide {
        &self.guide
    }

    /// The same definition with the cross sections carried by the normal planes of `spine` instead of the edge
    /// ([`BlendGuide::Spine`]); its start, a cross section ([`RunOutStart::Section`] or [`BlendStart::Section`]), holds
    /// the parameters of the contact points there, which is solved with the full radius.
    ///
    /// # Preconditions
    /// The section uses a ball of constant radius with at least one Surface support. The blend
    /// starts at a known cross section. The normal planes of `spine` carry the centres of the
    /// connected branch over [t0, t1]. On a closed run the guide is periodic over that interval
    /// and both contacts return on the same supports.
    ///
    /// # Errors
    /// None. The builder checks the section equations and fit separately.
    ///
    /// # Cost
    /// O(1).
    pub fn guided_by_spine(mut self, spine: Curve) -> BlendDefinition {
        assert!(
            self.section.constant_ball_radius().is_some()
                && (matches!(self.left, BlendSupport::Surface(..)) || matches!(self.right, BlendSupport::Surface(..)))
                && (!self.is_closed()
                    || spine
                        .period()
                        .is_some_and(|p| pm_numerics::same_parameter(self.t0 + p, self.t1)))
                && matches!(
                    self.start,
                    BlendStart::RunOuts(BlendRunOuts {
                        start: RunOutStart::Section(..),
                        ..
                    }) | BlendStart::Section(..)
                ),
            "a spine guides a ball of one radius along a compatible guide from a cross section, with a support that is a \
             surface, got {:?} from {:?}",
            self.section,
            self.start
        );
        self.guide = BlendGuide::Spine(Arc::new(spine));
        self
    }

    /// The blend over the part `range` of its Edge, whose cross sections are solved as anywhere else up to both ends: an
    /// end where the supports become tangent is one at which the blend only runs out ([`RunOutEnd::Meets`]). What
    /// solves the sections before such an end asks for this definition, which has no limit there.
    ///
    /// # Preconditions
    /// The blend runs out and is guided by its Edge, and its section is constant: a course runs over the whole range, and
    /// would run over the part instead. `range` lies in [t0, t1] and holds the place of the start, inside
    /// or at an end where the blend does not run out.
    ///
    /// # Cost
    /// A copy of the definition.
    pub fn opened_within(&self, range: (f64, f64)) -> BlendDefinition {
        let BlendStart::RunOuts(run_outs) = self.start else {
            panic!("a blend that runs out, got {:?}", self.start);
        };
        assert!(matches!(self.guide, BlendGuide::Edge), "a blend guided by its Edge");
        assert!(self.section.is_constant(), "a section without a course along the Edge");
        let order = |a, b| compare_exact(a, b, "ends of the parts of one Edge and its start, as given");
        let at = run_outs.start.at();
        assert!(
            order(self.t0, range.0) != Ordering::Greater
                && order(range.0, at) != Ordering::Greater
                && order(at, range.1) != Ordering::Greater
                && order(range.1, self.t1) != Ordering::Greater,
            "a part of [{}, {}] with the start {at}, got {range:?}",
            self.t0,
            self.t1
        );
        BlendDefinition {
            t0: range.0,
            t1: range.1,
            start: BlendStart::RunOuts(BlendRunOuts {
                ends: run_outs.ends.map(|end| end.map(|_| RunOutEnd::Meets)),
                ..run_outs
            }),
            closed: false,
            ..self.clone()
        }
    }

    /// The blend of the same ball with its arc between the contacts. The balls and their contacts do not depend on the
    /// curve between them, and only the arc has a cross section where the contacts fall together: whoever solves the
    /// balls up to such an end asks for this definition.
    ///
    /// # Preconditions
    /// The section is a ball given by its radius.
    ///
    /// # Cost
    /// A copy of the definition and of the law of the radius.
    pub fn with_arc(&self) -> BlendDefinition {
        let BlendSection::Ball {
            size: size @ BallSize::Radius(_),
            ..
        } = self.section.as_ref()
        else {
            panic!("a ball given by its radius, got {:?}", self.section);
        };
        BlendDefinition {
            section: Arc::new(BlendSection::Ball {
                size: size.clone(),
                curve: BallCurve::Arc,
            }),
            profile: SectionProfile::Circle,
            ..self.clone()
        }
    }

    /// The start t0 of the range of the face on the edge.
    ///
    /// # Cost
    /// O(1).
    pub fn t0(&self) -> f64 {
        self.t0
    }

    /// The end t1 of the range of the face on the edge, t0 < t1.
    ///
    /// # Cost
    /// O(1).
    pub fn t1(&self) -> f64 {
        self.t1
    }

    /// Where the first cross section is found.
    ///
    /// # Cost
    /// O(1).
    pub fn start(&self) -> &BlendStart {
        &self.start
    }

    /// Per end of the range, t0 and t1, how the blend runs out there ([`BlendRunOuts::ends`]); none at an end where it
    /// does not.
    ///
    /// # Cost
    /// O(1).
    pub fn run_out_ends(&self) -> [Option<RunOutEnd>; 2] {
        match &self.start {
            BlendStart::RunOuts(run_outs) => run_outs.ends,
            BlendStart::Edge(_) | BlendStart::Section(..) => [None; 2],
        }
    }

    /// Whether u is periodic: the edge is closed and [t0, t1] one period of it.
    ///
    /// # Cost
    /// O(1).
    pub fn is_closed(&self) -> bool {
        self.closed
    }

    /// Per side the distance of the centre from that support as a fraction of the larger one: 1 on both for a circle
    /// and for a chord measured from the edge, the offsets over their larger one for a chord by offsets.
    ///
    /// # Cost
    /// O(1).
    pub fn offset_scale(&self) -> [f64; 2] {
        self.offset_scale
    }

    /// Whether the cross section is a chord ([`BlendSection::is_chord`]), not the curve of a ball.
    ///
    /// # Cost
    /// O(1).
    pub fn is_chord(&self) -> bool {
        matches!(self.profile, SectionProfile::Chord)
    }

    /// The profile of the cross section ([`SectionProfile`]): the curve in the frame of its fitted vectors.
    ///
    /// # Cost
    /// O(1).
    pub fn profile(&self) -> SectionProfile {
        self.profile
    }

    /// The cross section of the fitted point `p` as a line of the surface, in the space `p` is in: the circle of its
    /// centre and axes, the line of a chord or the conic in its frame.
    ///
    /// # Cost
    /// O(1).
    pub fn section_circle(&self, p: &SectionPoint) -> SectionCircle {
        self.section_line(&p.shape())
    }

    /// A support, 0 left, 1 right, as the solver of the cross sections parametrizes it.
    ///
    /// # Preconditions
    /// `side` is 0 or 1.
    ///
    /// # Cost
    /// O(1).
    pub fn support_at(&self, side: usize) -> &BlendSupport {
        match side {
            0 => &self.left,
            1 => &self.right,
            _ => panic!("a blend has the supports 0 (left) and 1 (right), asked for {side}"),
        }
    }

    /// The point of the support `side` (0 left, 1 right) at its parameters `place`: on a surface at (u, v), on a
    /// curve at the place u along it.
    ///
    /// # Preconditions
    /// `side` is 0 or 1; `place` lies in the domain of the support.
    ///
    /// # Cost
    /// One evaluation of the support.
    pub fn support_position(&self, side: usize, place: Vec2) -> Vec3 {
        match self.support_at(side) {
            BlendSupport::Surface(s, _) => s.eval(place.x, place.y),
            BlendSupport::Curve(c) => c.point(place.x),
        }
    }

    /// (u, v) on the surface of the support `side` of its parameters `place`, which on a curve are not those of the
    /// surface of its face.
    pub(super) fn on_support_surface(&self, side: usize, place: Vec2) -> Vec2 {
        match self.support_at(side) {
            BlendSupport::Surface(..) => place,
            BlendSupport::Curve(c) => c.on_surface(place.x),
        }
    }

    /// The cross section of the fitted point `p` as a line of the surface, in the space `p` is in.
    pub(super) fn section_line(&self, p: &SectionShape) -> SectionCircle {
        SectionCircle {
            centre: p.centre,
            x: p.x,
            y: p.y,
            profile: self.profile,
        }
    }

    /// The contact point with the support `side` (0 left, 1 right) that the fitted point `p` carries, in the space of
    /// the definition: on the support at the parameters of its coordinates `left` or `right`, and on the blend at the
    /// place of that point on the fitted circle ([`SectionCircle::nearest_place`]); with the point of the circle there.
    ///
    /// # Preconditions
    /// `side` is 0 or 1; `p` is a point of a fit of this definition.
    ///
    /// # Cost
    /// An evaluation of the support and an arc tangent.
    pub fn carried_contact(&self, p: &SectionPoint, side: usize) -> (ContactPoint, Vec3) {
        let uv = if side == 0 { p.left } else { p.right };
        let position = self.support_position(side, uv);
        let circle = self.section_line(&p.shape());
        let v = circle.nearest_place(position);
        (ContactPoint { position, uv, v }, circle.at(v))
    }

    /// The outer end of chunk k ≥ 1 beyond [t0, t1] towards growing u (`ahead`) or before it: (2ᵏ − 1) · L / D beyond
    /// that end of the range of length L, with D [`BLEND_FIRST_CHUNK_DIVISOR`](super::BLEND_FIRST_CHUNK_DIVISOR), so
    /// that the chunks double in length from L / D. The ends depend only on the definition, never on the window
    /// somebody asked for.
    ///
    /// # Preconditions
    /// k ≥ 1.
    ///
    /// # Cost
    /// O(k).
    pub fn chunk_end(&self, ahead: bool, k: usize) -> f64 {
        chunk_end_of((self.t0, self.t1), ahead, k)
    }
}

/// The places of the start of a blend on the left and the right support where its first cross section is sought.
///
/// # Cost
/// O(1).
fn start_places(start: &BlendStart) -> [Vec2; 2] {
    match *start {
        BlendStart::Edge(places)
        | BlendStart::Section(_, places)
        | BlendStart::RunOuts(BlendRunOuts {
            start: RunOutStart::Grown(_, places) | RunOutStart::Section(_, places),
            ..
        }) => places,
    }
}

/// The start `start` with every place on the support `side` (0 left, 1 right) mapped by `map`: those of its first cross
/// section and those where the supports touch at an end that runs out.
///
/// # Cost
/// O(1) and a call of `map` per place.
fn start_mapped(start: &BlendStart, side: usize, map: impl Fn(Vec2) -> Vec2) -> BlendStart {
    let mapped = |mut places: [Vec2; 2]| {
        places[side] = map(places[side]);
        places
    };
    match *start {
        BlendStart::Edge(places) => BlendStart::Edge(mapped(places)),
        BlendStart::Section(u, places) => BlendStart::Section(u, mapped(places)),
        BlendStart::RunOuts(r) => BlendStart::RunOuts(BlendRunOuts {
            start: match r.start {
                RunOutStart::Grown(u, places) => RunOutStart::Grown(u, mapped(places)),
                RunOutStart::Section(u, places) => RunOutStart::Section(u, mapped(places)),
            },
            ends: r.ends.map(|end| {
                end.map(|end| match end {
                    RunOutEnd::Tangent(places) => RunOutEnd::Tangent(mapped(places)),
                    RunOutEnd::Modelled(places) => RunOutEnd::Modelled(mapped(places)),
                    RunOutEnd::Meets => RunOutEnd::Meets,
                })
            }),
        }),
    }
}

#[cfg(test)]
mod tests {
    use std::f64::consts::TAU;

    use pm_numerics::Vec3;

    use super::*;
    use crate::blend::{BallCurve, BallSize, Law, NormalSide, Sample};
    use crate::blend_surface::{BlendRunOuts, BlendSurfaceError, RunOutEnd, RunOutStart};
    use crate::circle::Circle;
    use crate::eval::AnalyticSurface;
    use crate::frame::Frame;
    use crate::line::Line;
    use crate::surface::Surface;
    use crate::test_support::plane;

    /// The front y = 0 and the top z = 10 of a box with their edge along x, rounded with `section` over [0, 10].
    fn box_definition(section: BlendSection) -> Result<BlendDefinition, BlendSurfaceError> {
        let top = plane(Vec3::new(0.0, 0.0, 10.0), Vec3::Z);
        let front = plane(Vec3::ZERO, -Vec3::Y);
        let edge = Curve::Line(Line::new(Vec3::new(0.0, 0.0, 10.0), Vec3::X));
        BlendDefinition::new(
            BlendSupport::Surface(front, NormalSide::Negative),
            BlendSupport::Surface(top, NormalSide::Negative),
            Arc::new(section),
            edge,
            (0.0, 10.0),
            BlendStart::Edge([Vec2::ZERO; 2]),
        )
    }

    #[test]
    fn a_definition_reads_back_its_parts_and_what_follows_from_them() {
        let d = box_definition(BlendSection::circular(Law::Constant(2.0))).expect("a circle");
        assert_eq!((d.t0(), d.t1()), (0.0, 10.0));
        assert_eq!(d.start(), &BlendStart::Edge([Vec2::ZERO; 2]));
        assert!(std::ptr::eq(d.support_at(0), d.left()) && std::ptr::eq(d.support_at(1), d.right()));
        assert_eq!(d.edge(), &Curve::Line(Line::new(Vec3::new(0.0, 0.0, 10.0), Vec3::X)));
        assert_eq!(d.section().constant_size(), Some(2.0));
        assert!(!d.is_closed() && !d.is_chord());
        assert_eq!(d.offset_scale(), [1.0, 1.0]);
        // The points of the supports at their parameters: the front at (u, v) of its frame, the top likewise.
        let place = Vec2::new(3.0, 4.0);
        assert_eq!(d.support_position(0, place), d.left().surface().eval(3.0, 4.0));
        assert_eq!(d.support_position(1, place), d.right().surface().eval(3.0, 4.0));
        // The chunks beyond the ends double from a quarter of the length of [0, 10].
        assert_eq!([d.chunk_end(true, 1), d.chunk_end(true, 2)], [12.5, 17.5]);
        assert_eq!([d.chunk_end(false, 1), d.chunk_end(false, 2)], [-2.5, -7.5]);
    }

    #[test]
    #[should_panic(expected = "a blend has the supports 0 (left) and 1 (right), asked for 2")]
    fn a_support_other_than_left_and_right_is_a_violated_precondition() {
        let d = box_definition(BlendSection::circular(Law::Constant(2.0))).expect("a circle");
        d.support_at(2);
    }

    #[test]
    #[should_panic(expected = "a blend has the supports 0 (left) and 1 (right), asked for 2")]
    fn a_contact_with_a_support_other_than_left_and_right_is_a_violated_precondition() {
        let d = box_definition(BlendSection::circular(Law::Constant(2.0))).expect("a circle");
        let p = SectionPoint {
            centre: Vec3::new(0.0, 2.0, 8.0),
            x: Vec3::new(0.0, -2.0, 0.0),
            y: Vec3::new(0.0, 0.0, 2.0),
            left: Vec2::ZERO,
            right: Vec2::ZERO,
        };
        d.carried_contact(&p, 2);
    }

    #[test]
    fn a_chord_scales_its_offsets_by_the_larger_and_a_varying_one_is_unsupported() {
        let d = box_definition(BlendSection::Chamfer(Law::Constant(1.0), Law::Constant(2.0))).expect("a chord");
        assert!(d.is_chord());
        assert_eq!(d.offset_scale(), [0.5, 1.0]);
        let varying = Law::linear(Sample { at: 0.0, value: 1.0 }, Sample { at: 1.0, value: 2.0 });
        assert!(matches!(
            box_definition(BlendSection::Chamfer(varying, Law::Constant(2.0))),
            Err(BlendSurfaceError::Unsupported)
        ));
    }

    #[test]
    fn the_profile_follows_from_the_curve_of_the_section_and_a_conic_that_varies_has_none() {
        let circle = box_definition(BlendSection::circular(Law::Constant(2.0))).expect("a circle");
        assert_eq!(circle.profile(), SectionProfile::Circle);
        let chord = box_definition(BlendSection::Chamfer(Law::Constant(1.0), Law::Constant(2.0))).expect("a chord");
        assert_eq!(chord.profile(), SectionProfile::Chord);
        let conic = box_definition(BlendSection::conic(Law::Constant(2.0), Law::Constant(0.6))).expect("a conic");
        assert_eq!(conic.profile(), SectionProfile::conic(0.6));
        assert_eq!(conic.offset_scale(), [1.0, 1.0]);
        // A conic of a radius that varies keeps its profile; one whose ρ varies has none.
        let growing = Law::linear(Sample { at: 0.0, value: 1.0 }, Sample { at: 1.0, value: 2.0 });
        let radius = box_definition(BlendSection::conic(growing, Law::Constant(0.6))).expect("a conic of a course");
        assert_eq!(radius.profile(), SectionProfile::conic(0.6));
        let rho = Law::linear(Sample { at: 0.0, value: 0.4 }, Sample { at: 1.0, value: 0.6 });
        assert!(matches!(
            box_definition(BlendSection::conic(Law::Constant(2.0), rho)),
            Err(BlendSurfaceError::Unsupported)
        ));
        // A width is the circle or the conic of the ball of its place.
        let width = |curve: BallCurve| BlendSection::Ball {
            size: BallSize::Width(Law::Constant(2.0)),
            curve,
        };
        let circle_of_a_width = box_definition(width(BallCurve::Arc)).expect("a width");
        assert_eq!(circle_of_a_width.profile(), SectionProfile::Circle);
        let conic_of_a_width = box_definition(width(BallCurve::Conic {
            rho: Law::Constant(0.6),
        }))
        .expect("the conic of a width");
        assert_eq!(conic_of_a_width.profile(), SectionProfile::conic(0.6));
        // The curvature-continuous curve is no profile.
        let curvature = BlendSection::Ball {
            size: BallSize::Radius(Law::Constant(2.0)),
            curve: BallCurve::Curvature { shape: 0.5, g3: false },
        };
        assert!(matches!(box_definition(curvature), Err(BlendSurfaceError::Unsupported)));
    }

    #[test]
    fn a_definition_over_one_period_of_a_closed_edge_is_closed() {
        let rim = Curve::Circle(Circle::new(
            Frame::new(Vec3::new(0.0, 0.0, 3.0), Vec3::Z, Vec3::X).expect("a frame"),
            5.0,
        ));
        let mantle = Surface::Cylinder(crate::cylinder::Cylinder::new(
            Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("a frame"),
            5.0,
        ));
        let top = plane(Vec3::new(0.0, 0.0, 3.0), Vec3::Z);
        let over = |t1: f64| {
            BlendDefinition::new(
                BlendSupport::Surface(mantle.clone(), NormalSide::Negative),
                BlendSupport::Surface(top.clone(), NormalSide::Negative),
                Arc::new(BlendSection::circular(Law::Constant(1.0))),
                rim.clone(),
                (0.0, t1),
                BlendStart::Edge([Vec2::ZERO; 2]),
            )
            .expect("a circle")
        };
        assert!(over(TAU).is_closed());
        let spine = Curve::Circle(Circle::new(
            Frame::new(Vec3::Z * 2.0, Vec3::Z, Vec3::X).expect("a frame"),
            4.0,
        ));
        let start = BlendStart::Section(TAU, [Vec2::new(TAU, 2.0), Vec2::new(4.0, 0.0)]);
        let guided = over(TAU).restarted(start).expect("a known end").guided_by_spine(spine);
        assert!(guided.is_closed());
        assert_eq!(*guided.start(), start);
        assert!(!over(3.0).is_closed());
    }

    /// The box of [`box_definition`] with a start at the cross section at 5 between run-outs, at both ends a contact
    /// curve meeting the edge: the start of a blend over its spine.
    fn box_between_run_outs() -> BlendDefinition {
        let d = box_definition(BlendSection::circular(Law::Constant(2.0))).expect("a circle");
        BlendDefinition::new(
            d.left().clone(),
            d.right().clone(),
            d.section().clone(),
            d.edge().clone(),
            (0.0, 10.0),
            BlendStart::RunOuts(BlendRunOuts {
                start: RunOutStart::Section(5.0, [Vec2::ZERO; 2]),
                ends: [Some(RunOutEnd::Meets), Some(RunOutEnd::Meets)],
            }),
        )
        .expect("a circle")
    }

    #[test]
    fn a_definition_names_the_ends_at_which_it_runs_out() {
        assert_eq!(box_between_run_outs().run_out_ends(), [Some(RunOutEnd::Meets); 2]);
        let whole = box_definition(BlendSection::circular(Law::Constant(2.0))).expect("a circle");
        assert_eq!(whole.run_out_ends(), [None; 2]);
    }

    /// A conic of a radius runs out where a contact curve meets the edge and where its supports touch, in which its
    /// triangle shrinks to a point. A width runs out at neither end.
    #[test]
    fn a_conic_of_a_radius_runs_out_and_one_of_a_width_does_not() {
        let d = box_definition(BlendSection::circular(Law::Constant(2.0))).expect("a circle");
        let ends_at = |size: BallSize, end: RunOutEnd| {
            let curve = BallCurve::Conic {
                rho: Law::Constant(0.6),
            };
            let start = BlendStart::RunOuts(BlendRunOuts {
                start: RunOutStart::Grown(5.0, [Vec2::ZERO; 2]),
                ends: [None, Some(end)],
            });
            let supports = [d.left(), d.right()].map(BlendSupport::clone);
            let [left, right] = supports;
            let section = Arc::new(BlendSection::Ball { size, curve });
            BlendDefinition::new(left, right, section, d.edge().clone(), (0.0, 10.0), start)
        };
        let radius = || BallSize::Radius(Law::Constant(2.0));
        let meets = ends_at(radius(), RunOutEnd::Meets).expect("a conic up to where its contact curve meets the edge");
        assert_eq!(meets.profile(), SectionProfile::conic(0.6));
        let touch = RunOutEnd::Tangent([Vec2::ZERO; 2]);
        let closes = ends_at(radius(), touch).expect("a conic up to where its supports touch");
        assert_eq!(closes.run_out_ends(), [None, Some(touch)]);
        // The same blend with the arc of its ball, as if it had been asked for.
        let arc = closes.with_arc();
        assert_eq!((arc.profile(), arc.start()), (SectionProfile::Circle, closes.start()));
        assert_eq!(**arc.section(), BlendSection::circular(Law::Constant(2.0)));
        for (size, end) in [
            (BallSize::Width(Law::Constant(2.0)), RunOutEnd::Meets),
            (BallSize::Width(Law::Constant(2.0)), touch),
        ] {
            assert!(matches!(ends_at(size, end), Err(BlendSurfaceError::Unsupported)));
        }
    }

    #[test]
    fn a_definition_opened_within_a_part_only_meets_its_edge_at_both_ends() {
        let whole = box_between_run_outs();
        let start = BlendStart::RunOuts(BlendRunOuts {
            start: RunOutStart::Grown(5.0, [Vec2::ZERO; 2]),
            ends: [Some(RunOutEnd::Tangent([Vec2::ZERO; 2])), None],
        });
        let supports = [whole.left(), whole.right()].map(BlendSupport::clone);
        let [left, right] = supports;
        let d = BlendDefinition::new(
            left,
            right,
            whole.section().clone(),
            whole.edge().clone(),
            (0.0, 10.0),
            start,
        )
        .expect("a circle");
        let part = d.opened_within((1.0, 10.0));
        assert_eq!((part.t0(), part.t1()), (1.0, 10.0));
        assert_eq!(part.run_out_ends(), [Some(RunOutEnd::Meets), None]);
        assert_eq!((part.edge(), part.section()), (d.edge(), d.section()));
    }

    #[test]
    #[should_panic(expected = "with the start 5")]
    fn a_part_without_the_start_is_a_violated_precondition() {
        let _ = box_between_run_outs().opened_within((6.0, 10.0));
    }

    #[test]
    fn a_definition_guided_by_its_spine_keeps_its_edge_and_is_another_surface() {
        let d = box_between_run_outs();
        assert_eq!(d.guide(), &BlendGuide::Edge);
        // The line of the centres of the ball of r = 2 in the corner of the box.
        let spine = Curve::Line(Line::new(Vec3::new(0.0, 2.0, 8.0), Vec3::X));
        let guided = d.clone().guided_by_spine(spine.clone());
        assert_eq!(guided.guide(), &BlendGuide::Spine(Arc::new(spine)));
        assert_eq!(guided.edge(), d.edge());
        assert_eq!((guided.t0(), guided.t1(), guided.start()), (d.t0(), d.t1(), d.start()));
        assert!(guided != d, "the guide is part of what the surface is");
    }

    #[test]
    fn a_blend_that_continues_another_from_its_cross_section_may_run_over_its_spine() {
        // A change of support: the blend on the new supports starts at a cross section of the blend it continues and
        // keeps its course, its spine, so that both share that cross section.
        let d = box_definition(BlendSection::circular(Law::Constant(2.0))).expect("a circle");
        let continued = BlendDefinition::new(
            d.left().clone(),
            d.right().clone(),
            d.section().clone(),
            d.edge().clone(),
            (4.0, 10.0),
            BlendStart::Section(4.0, [Vec2::ZERO; 2]),
        )
        .expect("a circle");
        let spine = Curve::Line(Line::new(Vec3::new(0.0, 2.0, 8.0), Vec3::X));
        let guided = continued.clone().guided_by_spine(spine.clone());
        assert_eq!(guided.guide(), &BlendGuide::Spine(Arc::new(spine)));
        assert_eq!(
            (guided.t0(), guided.t1(), guided.start()),
            (4.0, 10.0, continued.start())
        );
    }

    #[test]
    #[should_panic(expected = "a spine guides a ball of one radius along a compatible guide from a cross section")]
    fn a_spine_of_a_blend_started_at_its_edge_is_a_violated_precondition() {
        let d = box_definition(BlendSection::circular(Law::Constant(2.0))).expect("a circle");
        let _ = d.guided_by_spine(Curve::Line(Line::new(Vec3::new(0.0, 2.0, 8.0), Vec3::X)));
    }

    /// A ball of radius 5 about the origin on a plate z = 3, its sphere in the frame about `axis`, the round of radius
    /// 1 along the circle where they meet, started as `start` with the places of the sphere on the left.
    fn ball_on_plate(axis: Vec3, start: impl Fn([Vec2; 2]) -> BlendStart) -> BlendDefinition {
        let ball = Sphere::new(
            Frame::new(Vec3::ZERO, axis, axis.any_perpendicular()).expect("a frame"),
            5.0,
        );
        let top = Frame::new(Vec3::new(0.0, 0.0, 3.0), Vec3::Z, Vec3::X).expect("a frame");
        let edge = Circle::new(top, 4.0);
        let at = |t: f64| {
            let p = edge.eval(t);
            [ball.uv_of(p, Vec2::ZERO), Vec2::new(p.x, p.y)]
        };
        BlendDefinition::new(
            BlendSupport::Surface(Surface::Sphere(ball), NormalSide::Positive),
            BlendSupport::Surface(plane(Vec3::new(0.0, 0.0, 3.0), Vec3::Z), NormalSide::Positive),
            Arc::new(BlendSection::circular(Law::Constant(1.0))),
            Curve::Circle(edge),
            (0.0, 2.0),
            start(at(1.0)),
        )
        .expect("a circle")
    }

    /// The ball of [`ball_on_plate`] about x: another frame of the same sphere.
    fn about_x() -> Sphere {
        Sphere::new(Frame::new(Vec3::ZERO, Vec3::X, Vec3::Y).expect("a frame"), 5.0)
    }

    #[test]
    fn a_definition_solved_in_a_frame_of_its_own_takes_every_place_of_its_start_there_and_keeps_the_given_support() {
        let run_outs = |places: [Vec2; 2]| {
            BlendStart::RunOuts(BlendRunOuts {
                start: RunOutStart::Grown(1.0, places),
                ends: [Some(RunOutEnd::Tangent(places)), Some(RunOutEnd::Meets)],
            })
        };
        let given = ball_on_plate(Vec3::Z, run_outs);
        let solved = given.clone().solved_in([Some(about_x()), None]);
        assert!(solved.reframes(0) && !solved.reframes(1));
        assert_eq!(solved.given_support(0), given.left());
        assert_eq!(solved.given_support(1), given.right());
        assert_eq!(solved.right(), given.right());
        assert_eq!(solved.left().surface(), &Surface::Sphere(about_x()));
        let BlendStart::RunOuts(BlendRunOuts {
            start: RunOutStart::Grown(_, [from, plate]),
            ends: [Some(RunOutEnd::Tangent([touch, _])), Some(RunOutEnd::Meets)],
        }) = *solved.start()
        else {
            panic!("the start keeps its kind: {:?}", solved.start());
        };
        let BlendStart::RunOuts(BlendRunOuts {
            start: RunOutStart::Grown(_, [seed, given_plate]),
            ..
        }) = *given.start()
        else {
            unreachable!("started so");
        };
        // Every place on the sphere is the same point in the solver's frame, the plate stays.
        let ball = given.left().surface();
        for place in [from, touch] {
            assert!(
                about_x().eval(place.x, place.y).dist(ball.eval(seed.x, seed.y)) < 1e-12,
                "{place:?}"
            );
        }
        assert_eq!(plate, given_plate);
        // And back: the place of the start as given.
        assert!(solved.given_place(0, from).coincides(seed, 1e-12));
        assert_eq!(solved.given_place(1, plate), plate);
    }

    #[test]
    fn a_definition_solved_in_no_frame_is_the_definition_and_hands_back_the_places_of_the_solver() {
        let given = ball_on_plate(Vec3::Z, BlendStart::Edge);
        let solved = given.clone().solved_in([None, None]);
        assert!(solved == given);
        assert!(!solved.reframes(0) && !solved.reframes(1));
        assert!(std::ptr::eq(solved.given_support(0), solved.left()));
        let place = Vec2::new(0.3, 0.2);
        assert_eq!(solved.given_place(0, place), place);
        // The general case gives the same point: the sphere in its own frame.
        let Surface::Sphere(ball) = solved.left().surface() else {
            unreachable!("a ball");
        };
        let same = solved.clone().solved_in([Some(*ball), None]);
        assert!(same != solved, "the solver's frame is part of the definition");
        assert!(same.given_place(0, place).coincides(place, 1e-12));
    }

    #[test]
    fn a_definition_restarted_keeps_its_supports_as_given_and_the_frame_of_its_solver() {
        let solved = ball_on_plate(Vec3::Z, BlendStart::Edge).solved_in([Some(about_x()), None]);
        let start = BlendStart::Section(0.0, [Vec2::new(0.1, 0.2), Vec2::new(4.0, 0.0)]);
        let restarted = solved.restarted(start).expect("a circle");
        assert_eq!(restarted.start(), &start);
        assert!(restarted.reframes(0));
        assert_eq!(restarted.given_support(0), solved.given_support(0));
        assert_eq!(restarted.left(), solved.left());
        assert_eq!((restarted.t0(), restarted.t1()), (solved.t0(), solved.t1()));
    }

    #[test]
    #[should_panic(expected = "the solver takes a frame of its own for a sphere support")]
    fn a_frame_of_the_solver_for_a_support_that_is_no_sphere_is_a_violated_precondition() {
        let _ = ball_on_plate(Vec3::Z, BlendStart::Edge).solved_in([None, Some(about_x())]);
    }

    #[test]
    #[should_panic(expected = "keeps the handedness of the sphere as given")]
    fn a_frame_of_the_solver_of_the_other_handedness_is_a_violated_precondition() {
        let x = Vec3::Y;
        let mirrored = Sphere::new(Frame::from_axes(Vec3::ZERO, x, Vec3::Z, -x.cross(Vec3::Z)), 5.0);
        let _ = ball_on_plate(Vec3::Z, BlendStart::Edge).solved_in([Some(mirrored), None]);
    }

    #[test]
    #[should_panic(expected = "a blend surface lies over t0 < t1")]
    fn a_definition_over_an_empty_range_is_a_violated_precondition() {
        let top = plane(Vec3::new(0.0, 0.0, 10.0), Vec3::Z);
        let _ = BlendDefinition::new(
            BlendSupport::Surface(top.clone(), NormalSide::Negative),
            BlendSupport::Surface(top, NormalSide::Negative),
            Arc::new(BlendSection::circular(Law::Constant(1.0))),
            Curve::Line(Line::new(Vec3::ZERO, Vec3::X)),
            (1.0, 1.0),
            BlendStart::Edge([Vec2::ZERO; 2]),
        );
    }
}
