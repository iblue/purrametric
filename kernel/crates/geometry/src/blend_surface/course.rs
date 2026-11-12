//! The course of the edge of a blend surface ([`BlendCourse`]): its curve as built, and beyond an end of the data of
//! that curve the pieces that continue it ([`ContinuedPieces`]), read as one curve by the cross sections. The pieces
//! end where the chunks of the fit do ([`ChunkEnds`]), so that they follow from the definition alone.

use std::cmp::Ordering;

use pm_numerics::{Comparison, SolveError, Vec3, compare_exact, compare_parameters};

use super::{BlendData, BlendDefinition, chunk_end_of};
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

/// The edge of a blend surface as the cross sections read it: the curve as built within the data of its curve, the
/// pieces of its continuation beyond them, where its creator gave one. A view of a definition and its data, which the
/// evaluation and the build of the data read alike.
///
/// Invariant: the pieces are those of the data of the definition of the edge. Established by [`BlendCourse::of`].
///
/// # Cost
/// Two pointers, `Copy`; the pieces of the continuation are built on first use and kept with the data.
#[derive(Clone, Copy)]
pub struct BlendCourse<'s> {
    edge: &'s Curve,
    beyond: Option<&'s ContinuedPieces<ChunkEnds>>,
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
        }
    }

    fn edge(&self) -> &'s Curve {
        self.edge
    }

    /// The pieces beyond the data where a continuation is given and [t0, t1] reaches past the data by more than the
    /// parameter resolution at an end where they end with [`crate::DomainLimit::EndOfData`]; empty where the edge
    /// answers alone.
    fn continued(&self, t0: f64, t1: f64) -> Option<&'s ContinuedPieces<ChunkEnds>> {
        self.beyond
            .filter(|_| ContinuedPieces::<ChunkEnds>::needed(self.edge(), t0, t1))
    }

    /// The curve that holds `t`: the edge or a piece of its continuation.
    ///
    /// # Preconditions
    /// t lies in the domain of the course ([`BlendCourse::domain`]).
    fn at(&self, t: f64) -> &'s Curve {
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

    /// The period of the edge; a closed edge has no ends, and no continuation.
    pub fn period(&self) -> Option<f64> {
        self.edge().period()
    }

    /// The domain of the course over [t0, t1]: that of the edge, continued by the pieces where the data of the edge
    /// end ([`crate::DomainLimit::EndOfData`]), the request reaches past them by more than the parameter resolution
    /// and a continuation is given, up to where it ends with its reason.
    pub fn domain(&self, t0: f64, t1: f64) -> CurveDomain {
        match self.continued(t0, t1) {
            Some(pieces) => pieces.domain(self.edge(), t0, t1),
            None => self.edge().domain(t0, t1),
        }
    }

    /// The ends of the spans of the course over [t0, t1], with t0 and t1: those of the edge and of each piece over
    /// its part, the joints between them once.
    ///
    /// # Preconditions
    /// [t0, t1] lies in the domain of the course.
    pub fn spans(&self, t0: f64, t1: f64) -> Vec<f64> {
        let Some(pieces) = self.continued(t0, t1) else {
            return self.edge().spans(t0, t1);
        };
        let mut out: Vec<f64> = Vec::new();
        for (lo, hi, curve) in pieces.parts(self.edge(), t0, t1) {
            let skip = usize::from(!out.is_empty());
            out.extend(curve.spans(lo, hi).into_iter().skip(skip));
        }
        out
    }

    /// The length of the course over [t0, t1], the sum over its parts.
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

    /// The arc length from t0 to t and its derivatives by t up to `order` ([`Curve::arc_length_from`]), over the
    /// parts of the course.
    ///
    /// # Errors
    /// As for [`Curve::arc_length_from`].
    pub fn arc_length_from(
        &self,
        t0: f64,
        t: f64,
        order: usize,
    ) -> Result<[f64; MAX_DERIVATIVE_ORDER + 1], SolveError> {
        let curve = self.at(t);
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
    use std::sync::Arc;

    use pm_numerics::{Vec3, is_sliver, parameter_resolution_at};

    use super::super::fixtures::box_parts;
    use super::super::tests::{circular, seeds};
    use super::super::{BlendBuild, BlendDefinition, BlendStart, BlendSurface};
    use crate::blend::{BlendSupport, Law, NormalSide};
    use crate::curve::Curve;
    use crate::domain::DomainLimit;
    use crate::eval::CurveEval;
    use crate::surface::Surface;
    use crate::test_support::{StraightContinuation, straight_data};

    /// The front y = 0 and the top z = 10 of a box, and their edge along x as data over [0, 10], continued along the
    /// line as far as `reach`.
    fn box_edge_as_data(reach: (f64, f64)) -> (Surface, Surface, Curve, Arc<StraightContinuation>) {
        let (front, top, _) = box_parts();
        let origin = Vec3::new(0.0, 0.0, 10.0);
        let edge = Curve::Nurbs(Arc::new(straight_data(
            origin,
            Vec3::X,
            (0.0, 10.0),
            [DomainLimit::EndOfData; 2],
        )));
        let continuation = StraightContinuation::new(origin, Vec3::X, [&front, &top], (0.0, 10.0), reach);
        (front, top, edge, Arc::new(continuation))
    }

    /// The round of radius 2 of that edge over [t0, t1], with the continuation.
    fn round_over(t0: f64, t1: f64, continuation: &Arc<StraightContinuation>) -> BlendSurface {
        let (front, top, edge, _) = box_edge_as_data((-100.0, 100.0));
        BlendSurface::new_continued(
            BlendSupport::Surface(front.clone(), NormalSide::Negative),
            BlendSupport::Surface(top.clone(), NormalSide::Negative),
            circular(Law::Constant(2.0)),
            edge.clone(),
            (t0, t1),
            BlendStart::Edge(seeds(&front, &top, &edge, t0)),
            Some(continuation.clone()),
        )
        .expect("a cross section everywhere")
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

    #[test]
    fn a_course_asked_within_the_resolution_before_its_data_continues_nothing_and_has_no_sliver() {
        // The range of the blend starts half a parameter resolution before the data of its edge: that end is the end
        // of the data. No piece of the continuation is asked for it, and no span of the course is a sliver.
        let (.., continuation) = box_edge_as_data((-100.0, 100.0));
        let t0 = -0.5 * parameter_resolution_at(0.0);
        let b = round_over(t0, 10.0, &continuation);
        let course = b.course();
        let spans = course.spans(t0, 10.0);
        assert_eq!(spans[0], t0);
        assert!(spans.windows(2).all(|w| !is_sliver(w[0], w[1])), "{spans:?}");
        assert_eq!(course.domain(t0, 10.0), b.edge().domain(t0, 10.0));
        assert_eq!(continuation.asked(0), 0, "a piece before the data");
        // Within the data the course is the edge.
        assert_eq!(course.eval(t0), b.edge().eval(t0));
    }

    #[test]
    fn a_course_beyond_the_data_runs_along_the_pieces_and_ends_where_they_end() {
        // The general case: over [−5, 15] the course is the line, along the data and the pieces of the continuation,
        // which end at the chunk ends of the range [0, 10]; beyond the reach of the continuation it ends with its
        // reason.
        let (.., continuation) = box_edge_as_data((-30.0, 40.0));
        let b = round_over(0.0, 10.0, &continuation);
        let course = b.course();
        let domain = course.domain(-5.0, 15.0);
        assert_eq!(
            (domain.range.map(|r| (r.lo(), r.hi())), domain.start, domain.end),
            (Some((-5.0, 15.0)), None, None)
        );
        for t in [-5.0, -0.5, 3.0, 10.5, 15.0] {
            let p = course.eval(t);
            assert!(p.dist(Vec3::new(t, 0.0, 10.0)) < 1e-12, "at {t}: {p:?}");
        }
        let spans = course.spans(-5.0, 15.0);
        assert!(
            spans.contains(&0.0) && spans.contains(&10.0),
            "the ends of the data are joints: {spans:?}"
        );
        assert!(
            spans.windows(2).all(|w| w[0] < w[1] && !is_sliver(w[0], w[1])),
            "{spans:?}"
        );
        assert!((course.length(-5.0, 15.0).expect("a line") - 20.0).abs() < 1e-12);
        let far = course.domain(0.0, 60.0);
        assert_eq!(far.end, Some(DomainLimit::Singular));
        assert!(far.range.is_some_and(|r| r.hi() <= 40.0 && r.hi() > 10.0), "{far:?}");
    }

    #[test]
    #[should_panic(expected = "the course of an edge holds t = 60, ended with Singular")]
    fn reading_a_course_beyond_where_it_ends_is_a_violated_precondition() {
        let (.., continuation) = box_edge_as_data((-30.0, 40.0));
        round_over(0.0, 10.0, &continuation).course().eval(60.0);
    }
}
