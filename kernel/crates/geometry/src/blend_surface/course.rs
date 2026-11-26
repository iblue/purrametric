//! The course of the edge of a blend surface ([`BlendCourse`]): its curve as built, and beyond an end of the data of
//! that curve the pieces that continue it ([`ContinuedPieces`]), read as one curve by the cross sections. The pieces
//! end where the chunks of the fit do ([`ChunkEnds`]), so that they follow from the definition alone.

use std::cmp::Ordering;

use pm_numerics::{Comparison, LINEAR_RESOLUTION, SolveError, Vec3, compare_exact, compare_parameters};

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
    /// its part, the joints between them once, as far as they lie apart in space.
    ///
    /// An end whose point lies within the linear resolution of the end before it, or of the point at t1, is none:
    /// closer than that two points are one, and the span between them is no span of its own. The ends of a range are
    /// parameters of points known within that resolution (the start of an edge at its vertex), so a boundary of the
    /// curve (a quarter of a circle, a knot) may lie beside one by far more than the parameter resolution and far
    /// less than anything the model resolves. What is built through the ends of the spans, the march of the cross
    /// sections and their fit, would take such a span for one of the curve: an interpolation with continuous second
    /// derivatives divides the rounding of its values by the square of the width of a span, and beside a span of the
    /// width 10⁻¹⁰ its second derivative is rounding alone.
    ///
    /// # Preconditions
    /// [t0, t1] lies in the domain of the course.
    ///
    /// # Cost
    /// The spans of the edge and of the pieces over [t0, t1], and one point per end.
    pub fn spans(&self, t0: f64, t1: f64) -> Vec<f64> {
        let ends = match self.continued(t0, t1) {
            None => self.edge().spans(t0, t1),
            Some(pieces) => {
                let mut ends: Vec<f64> = Vec::new();
                for (lo, hi, curve) in pieces.parts(self.edge(), t0, t1) {
                    let skip = usize::from(!ends.is_empty());
                    ends.extend(curve.spans(lo, hi).into_iter().skip(skip));
                }
                ends
            }
        };
        let (Some(&first), Some(&last)) = (ends.first(), ends.last()) else {
            return ends;
        };
        // Each end against the one kept before it, then the ends kept against the last: neighbours along the course,
        // whose distance in space is that along it.
        let mut apart: Vec<(f64, Vec3)> = vec![(first, self.eval(first))];
        for &t in &ends[1..ends.len() - 1] {
            let p = self.eval(t);
            let (_, before) = apart[apart.len() - 1];
            if !p.coincides(before, LINEAR_RESOLUTION) {
                apart.push((t, p));
            }
        }
        let end = self.eval(last);
        while apart.len() > 1 && apart[apart.len() - 1].1.coincides(end, LINEAR_RESOLUTION) {
            apart.pop();
        }
        let mut out: Vec<f64> = apart.into_iter().map(|(t, _)| t).collect();
        if ends.len() > 1 {
            out.push(last);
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

    use super::super::tests::{circular, seeds};
    use super::super::{BlendBuild, BlendDefinition, BlendStart};
    use crate::blend::{BlendSupport, Law, NormalSide};

    use crate::test_support::blend_fixtures::box_edge_as_data;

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
}
