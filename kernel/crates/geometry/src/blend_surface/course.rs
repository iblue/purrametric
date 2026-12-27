//! The course of the edge of a blend surface ([`BlendCourse`]): its curve as built, and beyond an end of the data of
//! that curve the pieces that continue it ([`ContinuedPieces`]), read as one curve. The pieces end where the chunks of
//! the fit do ([`ChunkEnds`]), so that they follow from the definition alone. The cross sections read the course of
//! their guide ([`BlendCourse::guiding`]): that of the edge, or the spine in its place over the domain of the edge.

use std::cmp::Ordering;

use pm_numerics::{Comparison, LINEAR_RESOLUTION, Range, SolveError, Vec3, compare_exact, compare_parameters};

use super::{BlendData, BlendDefinition, BlendGuide, chunk_end_of};
use crate::blend::foot_on_edge;
use crate::continued::{ContinuedPieces, Holder, PieceEnds};
use crate::curve::Curve;
use crate::derivatives::{CurveDerivatives, MAX_DERIVATIVE_ORDER};
use crate::domain::CurveDomain;
use crate::eval::CurveEval;

/// The ends of the pieces of the continuation of the edge of a blend surface over [t0, t1]: the end of [t0, t1], then
/// the outer ends of the chunks of its fit ([`BlendDefinition::chunk_end`]).
///
/// Invariant: `t0` < `t1`, the range of the surface. Established by [`super::BlendBuild::new`].
#[derive(Clone, Copy, Debug)]
pub(super) struct ChunkEnds {
    pub(super) t0: f64,
    pub(super) t1: f64,
}

impl PieceEnds for ChunkEnds {
    /// The first end the definition fixes at `end` beyond `from` by more than the parameter resolution.
    fn stop_after(&self, end: usize, from: f64) -> f64 {
        let ahead = end == 1;
        let outwards = if ahead { Comparison::Greater } else { Comparison::Less };
        for k in 0.. {
            let at = match (k, ahead) {
                (0, true) => self.t1,
                (0, false) => self.t0,
                _ => chunk_end_of((self.t0, self.t1), ahead, k),
            };
            if compare_parameters(at, from) == outwards {
                return at;
            }
        }
        unreachable!("the ends of the chunks grow without bound")
    }
}

/// The edge of a blend surface as it is read along u: the curve as built within the data of its curve, the pieces of
/// its continuation beyond them, where its creator gave one ([`BlendCourse::of`]); for the cross sections the curve
/// that guides them ([`BlendCourse::guiding`]), which a spine is in place of the edge: its points, derivatives and
/// spans are those of the spine, its domain and its length those of the edge, since the shoulder of every cross
/// section lies towards the edge. A view of a definition and its data, which the evaluation and the build of the data
/// read alike.
///
/// Invariant: the pieces are those of the data of the definition of the edge, and the spine is that of the definition.
/// Established by [`BlendCourse::of`] and [`BlendCourse::guiding`].
///
/// # Cost
/// Three pointers, `Copy`; the pieces of the continuation are built on first use and kept with the data.
#[derive(Clone, Copy)]
pub struct BlendCourse<'s> {
    edge: &'s Curve,
    beyond: Option<&'s ContinuedPieces<ChunkEnds>>,
    /// The spine read in place of the edge, where it guides the cross sections.
    spine: Option<&'s Curve>,
}

impl<'s> BlendCourse<'s> {
    /// The course of the edge of `definition` with the continuation its data hold.
    ///
    /// # Preconditions
    /// `data` are those of `definition` (of a surface of it, or of its build).
    ///
    /// # Cost
    /// O(1).
    pub fn of(definition: &'s BlendDefinition, data: &'s BlendData) -> BlendCourse<'s> {
        BlendCourse {
            edge: &definition.edge,
            beyond: data.beyond.as_deref(),
            spine: None,
        }
    }

    /// The course whose normal planes carry the cross sections of `definition` ([`BlendGuide`]): that of the edge
    /// ([`BlendCourse::of`]), or the spine read in its place over the domain of the edge; the spine is defined wherever
    /// the edge is.
    ///
    /// # Preconditions
    /// `data` are those of `definition`.
    ///
    /// # Cost
    /// O(1).
    pub fn guiding(definition: &'s BlendDefinition, data: &'s BlendData) -> BlendCourse<'s> {
        let edge = BlendCourse::of(definition, data);
        match &definition.guide {
            BlendGuide::Edge => edge,
            BlendGuide::Spine(spine) => BlendCourse {
                spine: Some(spine),
                ..edge
            },
        }
    }

    fn edge(&self) -> &'s Curve {
        self.edge
    }

    /// The pieces beyond the data where a continuation is given and [t0, t1] reaches past the data by more than the
    /// parameter resolution at an end where they end with [`crate::DomainLimit::EndOfData`]; empty where the edge
    /// answers alone.
    fn continued(&self, t0: f64, t1: f64) -> Option<&'s ContinuedPieces<ChunkEnds>> {
        self.beyond.filter(|pieces| pieces.needed(self.edge(), t0, t1))
    }

    /// The curve read at `t`: the spine where it is read in place of the edge, otherwise the curve of the edge that
    /// holds `t` ([`Self::on_edge`]).
    ///
    /// # Preconditions
    /// t lies in the domain of the course ([`BlendCourse::domain`]).
    fn at(&self, t: f64) -> &'s Curve {
        self.spine.unwrap_or_else(|| self.on_edge(t))
    }

    /// The curve of the edge that holds `t`: the edge or a piece of its continuation.
    ///
    /// # Preconditions
    /// t lies in the domain of the course ([`BlendCourse::domain`]).
    fn on_edge(&self, t: f64) -> &'s Curve {
        let Some(pieces) = self.beyond else {
            return self.edge();
        };
        match pieces.holder(self.edge(), t) {
            Holder::Data => self.edge(),
            Holder::Piece(piece) => &piece.curve,
            Holder::Ends(why) => panic!("the course of an edge holds t = {t}, ended with {why:?}"),
        }
    }

    /// The point at t.
    ///
    /// # Preconditions
    /// t lies in the domain of the course ([`BlendCourse::domain`]).
    pub fn eval(&self, t: f64) -> Vec3 {
        self.at(t).eval(t)
    }

    /// The first derivative at t.
    ///
    /// # Preconditions
    /// t lies in the domain of the course ([`BlendCourse::domain`]).
    pub fn derivative(&self, t: f64) -> Vec3 {
        self.at(t).derivative(t)
    }

    /// The derivatives at t up to `order`.
    ///
    /// # Preconditions
    /// t lies in the domain of the course ([`BlendCourse::domain`]).
    pub fn derivatives(&self, t: f64, order: usize) -> CurveDerivatives {
        self.at(t).derivatives(t, order)
    }

    /// The foot of `q` on the course over `reach`: the parameter where the plane perpendicular to the course holds
    /// `q` and the distance of `q` has a minimum, by Newton from `near` ([`crate::blend::foot_on_edge`]). On the course
    /// of the edge, the parameter of the cross section whose ball has its centre at `q`.
    ///
    /// # Preconditions
    /// The course is defined over `reach`.
    ///
    /// # Errors
    /// As for [`crate::blend::foot_on_edge`]: [`SolveError::Beyond`] where the foot lies beyond an end of `reach`,
    /// [`SolveError::NotConverged`] or [`SolveError::Singular`] where Newton finds none.
    ///
    /// # Cost
    /// A few evaluations of the second derivatives of the course.
    pub fn foot(&self, q: Vec3, near: f64, reach: Range) -> Result<f64, SolveError> {
        foot_on_edge(|t| self.derivatives(t, 2), q, near, reach)
    }

    /// The period of the edge; a closed edge has no ends, and no continuation.
    pub fn period(&self) -> Option<f64> {
        self.edge().period()
    }

    /// The domain of the course over [t0, t1], also where a spine is read: that of the edge, continued by the pieces
    /// where the data of the edge end ([`crate::DomainLimit::EndOfData`]), the request reaches past them by more than
    /// the parameter resolution and a continuation is given, up to where it ends with its reason.
    pub fn domain(&self, t0: f64, t1: f64) -> CurveDomain {
        match self.continued(t0, t1) {
            Some(pieces) => pieces.domain(self.edge(), t0, t1),
            None => self.edge().domain(t0, t1),
        }
    }

    /// The ends of the spans of the course over [t0, t1], with t0 and t1: those of the spine where it is read, otherwise
    /// those of the edge and of each piece over its part, the joints between them once, as far as they lie apart in
    /// space ([`BlendCourse::apart`]). The ends of a range are parameters of points known within the linear resolution
    /// (the start of an edge at its vertex), so a boundary of the curve (a quarter of a circle, a knot) may lie beside
    /// one by far more than the parameter resolution and far less than anything the model resolves.
    ///
    /// # Preconditions
    /// [t0, t1] lies in the domain of the course.
    ///
    /// # Cost
    /// The spans of the edge and of the pieces over [t0, t1], and one point per end.
    pub fn spans(&self, t0: f64, t1: f64) -> Vec<f64> {
        let ends = match (self.spine, self.continued(t0, t1)) {
            (Some(spine), _) => spine.spans(t0, t1),
            (None, None) => self.edge().spans(t0, t1),
            (None, Some(pieces)) => {
                let mut ends: Vec<f64> = Vec::new();
                for (lo, hi, curve) in pieces.parts(self.edge(), t0, t1) {
                    let skip = usize::from(!ends.is_empty());
                    ends.extend(curve.spans(lo, hi).into_iter().skip(skip));
                }
                ends
            }
        };
        self.apart(ends)
    }

    /// The `ends` of spans along the course that lie apart in space, with the first and the last: one whose point lies
    /// within the linear resolution of the point of the one kept before it, or of the last, is none. Closer than that
    /// two points are one, and the span between them is no span of its own. What is built through the ends of the
    /// spans, the march of the cross sections and their fit, would take such a span for one of the curve: an
    /// interpolation with continuous second derivatives divides the rounding of its values by the square of the width
    /// of a span, and beside a span of the width 10⁻¹⁰ its second derivative is rounding alone.
    ///
    /// Fewer than three ends are returned as they are.
    ///
    /// # Preconditions
    /// The ends ascend and lie in the domain of the course.
    ///
    /// # Cost
    /// One point of the course per end.
    pub fn apart(&self, ends: Vec<f64>) -> Vec<f64> {
        let [first, inner @ .., last] = &ends[..] else {
            return ends;
        };
        // Each end against the one kept before it, then the ends kept against the last: neighbours along the course,
        // whose distance in space is that along it.
        let mut apart: Vec<(f64, Vec3)> = vec![(*first, self.eval(*first))];
        for &t in inner {
            let p = self.eval(t);
            let (_, before) = apart[apart.len() - 1];
            if !p.coincides(before, LINEAR_RESOLUTION) {
                apart.push((t, p));
            }
        }
        let end = self.eval(*last);
        while apart.len() > 1 && apart[apart.len() - 1].1.coincides(end, LINEAR_RESOLUTION) {
            apart.pop();
        }
        apart.into_iter().map(|(t, _)| t).chain([*last]).collect()
    }

    /// The length of the course of the edge over [t0, t1], the sum over its parts.
    ///
    /// # Errors
    /// As for [`CurveEval::length`].
    pub fn length(&self, t0: f64, t1: f64) -> Result<f64, SolveError> {
        let Some(pieces) = self.continued(t0, t1) else {
            return self.edge().length(t0, t1);
        };
        pieces
            .parts(self.edge(), t0, t1)
            .into_iter()
            .map(|(lo, hi, c)| c.length(lo, hi))
            .sum()
    }

    /// The arc length of the edge from t0 to t and its derivatives by t up to `order` ([`Curve::arc_length_from`]),
    /// over the parts of the course of the edge.
    ///
    /// # Errors
    /// As for [`Curve::arc_length_from`].
    pub fn arc_length_from(
        &self,
        t0: f64,
        t: f64,
        order: usize,
    ) -> Result<[f64; MAX_DERIVATIVE_ORDER + 1], SolveError> {
        let curve = self.on_edge(t);
        let (lo, hi) =
            if compare_exact(t, t0, "a parameter against the start, ordered for the range between") == Ordering::Less {
                (t, t0)
            } else {
                (t0, t)
            };
        let on_edge = self.edge().domain(lo, hi);
        // The edge reaches the whole stretch where its domain names no end within it.
        if std::ptr::eq(curve, self.edge())
            && on_edge.range.is_some()
            && on_edge.start.is_none()
            && on_edge.end.is_none()
        {
            return self.edge().arc_length_from(t0, t, order);
        }
        let mut out = curve.arc_length_from(t, t, order)?;
        out[0] = match compare_exact(t, t0, "a parameter against the start, where both arc lengths are zero") {
            Ordering::Less => -self.length(t, t0)?,
            Ordering::Equal | Ordering::Greater => self.length(t0, t)?,
        };
        Ok(out)
    }
}

#[cfg(test)]
mod tests {

    use pm_numerics::{LINEAR_RESOLUTION, Range, SolveError, Vec2, Vec3};

    use super::super::tests::{circular, seeds};
    use super::super::{BlendBuild, BlendDefinition, BlendRunOuts, BlendStart, RunOutEnd, RunOutStart};
    use super::BlendCourse;
    use crate::blend::{BlendSupport, Law, NormalSide};
    use crate::curve::Curve;
    use crate::line::Line;
    use crate::test_support::plane;

    use crate::test_support::blend_fixtures::box_edge_as_data;

    #[test]
    fn the_ends_of_spans_that_lie_apart_are_kept_with_the_first_and_the_last() {
        let (front, top, edge, _) = box_edge_as_data((-100.0, 100.0));
        let definition = BlendDefinition::new(
            BlendSupport::Surface(front.clone(), NormalSide::Negative),
            BlendSupport::Surface(top.clone(), NormalSide::Negative),
            circular(Law::Constant(2.0)),
            edge.clone(),
            (0.0, 10.0),
            BlendStart::Edge(seeds(&front, &top, &edge, 0.0)),
        )
        .expect("a circle");
        let build = BlendBuild::new(definition.clone(), None).expect("a hull");
        let course = BlendCourse::of(&definition, build.data());
        // Along the edge of unit speed: half a resolution from the first, from the one kept before and from the last.
        let near = LINEAR_RESOLUTION / 2.0;
        assert_eq!(
            course.apart(vec![0.0, near, 3.0, 3.0 + near, 7.0, 10.0 - near, 10.0]),
            vec![0.0, 3.0, 7.0, 10.0]
        );
        // The ends of the range stay however near they are; fewer than three ends are no choice.
        assert_eq!(
            course.apart(vec![3.0, 3.0 + near / 2.0, 3.0 + near]),
            vec![3.0, 3.0 + near]
        );
        for few in [vec![], vec![3.0], vec![3.0, 3.0 + near]] {
            assert_eq!(course.apart(few.clone()), few);
        }
    }

    #[test]
    fn data_hold_a_continuation_where_their_creator_gave_one() {
        let (front, top, edge, continuation) = box_edge_as_data((-100.0, 100.0));
        let definition = BlendDefinition::new(
            BlendSupport::Surface(front.clone(), NormalSide::Negative),
            BlendSupport::Surface(top.clone(), NormalSide::Negative),
            circular(Law::Constant(2.0)),
            edge.clone(),
            (0.0, 10.0),
            BlendStart::Edge(seeds(&front, &top, &edge, 0.0)),
        )
        .expect("a circle");
        let continued = BlendBuild::new(definition.clone(), Some(continuation)).expect("a hull");
        let alone = BlendBuild::new(definition, None).expect("a hull");
        assert!(continued.data().continues());
        assert!(!alone.data().continues());
    }

    /// The round of r = 2 of the front y = 0 and the top z = 10 of a box along their edge on x over [0, 10], with a
    /// start at its cross section at 5 between run-outs, as a spine starts, and the line of its centres.
    fn box_round_and_spine() -> (BlendDefinition, Curve) {
        let top = plane(Vec3::new(0.0, 0.0, 10.0), Vec3::Z);
        let front = plane(Vec3::ZERO, -Vec3::Y);
        let edge = Curve::Line(Line::new(Vec3::new(0.0, 0.0, 10.0), Vec3::X));
        let definition = BlendDefinition::new(
            BlendSupport::Surface(front.clone(), NormalSide::Negative),
            BlendSupport::Surface(top.clone(), NormalSide::Negative),
            circular(Law::Constant(2.0)),
            edge.clone(),
            (0.0, 10.0),
            BlendStart::RunOuts(BlendRunOuts {
                start: RunOutStart::Section(
                    5.0,
                    [
                        front.uv_of(Vec3::new(5.0, 0.0, 8.0), Vec2::ZERO).expect("a plane"),
                        top.uv_of(Vec3::new(5.0, 2.0, 10.0), Vec2::ZERO).expect("a plane"),
                    ],
                ),
                ends: [Some(RunOutEnd::Meets), None],
            }),
        )
        .expect("a circle");
        (definition, Curve::Line(Line::new(Vec3::new(0.0, 2.0, 8.0), Vec3::X)))
    }

    #[test]
    fn the_cross_sections_read_the_course_of_their_guide() {
        let (definition, spine) = box_round_and_spine();
        let build = BlendBuild::new(definition.clone(), None).expect("a hull");
        let edge = BlendCourse::guiding(build.definition(), build.data());
        assert_eq!(edge.eval(3.0), Vec3::new(3.0, 0.0, 10.0), "along the edge, the edge");
        let guided = BlendBuild::new(definition.guided_by_spine(spine), None).expect("a hull");
        let on_spine = BlendCourse::guiding(guided.definition(), guided.data());
        assert_eq!(
            on_spine.eval(3.0),
            Vec3::new(3.0, 2.0, 8.0),
            "over the spine, the spine"
        );
        let of_edge = BlendCourse::of(guided.definition(), guided.data());
        assert_eq!(
            on_spine.domain(-5.0, 15.0),
            of_edge.domain(-5.0, 15.0),
            "over the domain of the edge"
        );
        assert_eq!(
            of_edge.eval(3.0),
            Vec3::new(3.0, 0.0, 10.0),
            "the course of the edge stays the edge"
        );
    }

    #[test]
    fn the_foot_of_a_point_is_where_the_normal_plane_of_the_course_holds_it() {
        let (definition, _) = box_round_and_spine();
        let build = BlendBuild::new(definition, None).expect("a hull");
        let course = BlendCourse::of(build.definition(), build.data());
        let reach = Range::new(0.0, 10.0);
        // The centre of the ball at 4 lies in the plane of the edge at 4.
        let foot = course.foot(Vec3::new(4.0, 2.0, 8.0), 5.0, reach).expect("a foot");
        assert!((foot - 4.0).abs() < 1e-12, "{foot}");
        // A point beyond the end of the reach has its foot beyond it.
        assert_eq!(
            course.foot(Vec3::new(12.0, 2.0, 8.0), 5.0, reach),
            Err(SolveError::Beyond)
        );
    }
}
