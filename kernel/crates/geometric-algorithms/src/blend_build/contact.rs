//! The continuation of the contact curve of a blend surface beyond the ends of its data ([`ContactContinuation`]). The
//! data of a contact curve are pieces over the range somebody asked for; the curve itself is defined by the blend: the
//! place where each cross section touches the support. More of it is computed from the blend, which is extended first
//! where its own data end before the range: the surface grows, then the curve on it.

use std::sync::Arc;

use pm_geometry::{
    BlendSupport, BlendSurface, Continuation, Curve, CurveContinuation, CurveEval, DomainLimit, PCurve, PCurveEval,
    SupportSide, Surface, SurfaceCurve, SurfaceEval, SurfaceSide,
};
use pm_numerics::{Box2, Vec2};

use crate::GeometricAlgorithmsBlendSurface;

/// The continuation of the contact curve of a blend surface with one of its supports beyond the ends of its data
/// ([`Continuation`]), for an object that grows along the edge between the blend and the support: the contact curve
/// over a longer range, from the blend extended to that range ([`GeometricAlgorithmsBlendSurface::extended`],
/// [`GeometricAlgorithmsBlendSurface::contact_pcurves`]).
///
/// Invariant: `known` is the contact curve of `blend` with its support `side` over the range of its data, with its
/// curves on the two surfaces; the curve at `on_blend` lies on the blend, the other one on `support`, the surface of
/// the support with the parameters the blend has for it. Established by [`ContactContinuation::of`].
///
/// # Cost
/// The blend surface, the support and three curves, all shared where they hold data.
#[derive(Debug)]
pub struct ContactContinuation {
    blend: BlendSurface,
    side: SupportSide,
    known: CurveContinuation,
    support: Surface,
    on_blend: usize,
}

impl ContactContinuation {
    /// The continuation of `curve`, which lies on the surfaces of `carriers` with their curves, if it is the contact
    /// curve of a blend surface whose data end: one of the two surfaces is a blend surface, the other one a support of
    /// it that is a surface, and at both ends of the data of the curve its point is the contact point of the blend
    /// with that support, which the surface of the support has at the parameters of the blend, all within `tol`. Empty
    /// for every other curve: one that goes on as it is, one without ends, and one that is not the contact curve of
    /// one of the two surfaces with the other, among them one between surfaces whose data end before those of the
    /// curve.
    ///
    /// # Parameters
    /// - `curve`: the curve in space, in the parameter of the blended edge.
    /// - `carriers`: the two surfaces the curve lies on with its curve in the parameter plane of each.
    /// - `tol`: the tolerance of the object the curve belongs to, within which its points are those of the contact
    ///   curve.
    ///
    /// # Returns
    /// The continuation, with the curves on the surfaces in the order of `carriers`.
    ///
    /// # Preconditions
    /// `curve` lies on both surfaces with the curves of the carriers at its parameter.
    ///
    /// # Cost
    /// The domain of the curve; for a curve on a blend surface whose data end, two exact cross sections per support
    /// that is a surface.
    pub fn of(curve: &Curve, carriers: [(Surface, PCurve); 2], tol: f64) -> Option<ContactContinuation> {
        // A contact curve is a curve on its blend, and its data are those of its curve in the parameter plane.
        let Curve::Surface(on) = curve else {
            return None;
        };
        let data = on.pcurve().domain(f64::NEG_INFINITY, f64::INFINITY);
        if ![data.start, data.end].contains(&Some(DomainLimit::EndOfData)) {
            return None;
        }
        let range = data.range?;
        let ends = [range.lo(), range.hi()];
        // The PCurve can run beyond the data of the Surface carrying the space Curve.
        if !ends.iter().all(|&u| u.is_finite() && curve.evaluated_at(u)) {
            return None;
        }
        let found = (0..2).find_map(|on_blend| {
            let Surface::Blend(blend) = &carriers[on_blend].0 else {
                return None;
            };
            let support = &carriers[1 - on_blend].0;
            // Either surface may be another than the pair of a contact curve has, with data that end before the places
            // asked.
            if !ends
                .iter()
                .all(|&u| carriers[on_blend].0.evaluated_at(Vec2::new(u, 0.0)))
            {
                return None;
            }
            [SupportSide::Left, SupportSide::Right]
                .into_iter()
                .find(|&side| {
                    matches!(blend.support(side), BlendSupport::Surface(..))
                        && ends.iter().all(|&u| {
                            blend.contact(u, side).is_ok_and(|contact| {
                                curve.eval(u).coincides(contact.position, tol)
                                    && support.evaluated_at(contact.uv)
                                    && support
                                        .eval(contact.uv.x, contact.uv.y)
                                        .coincides(contact.position, tol)
                            })
                        })
                })
                .map(|side| (on_blend, side))
        });
        let (on_blend, side) = found?;
        let Surface::Blend(blend) = &carriers[on_blend].0 else {
            unreachable!("the surface found is a blend surface");
        };
        let blend = blend.as_ref().clone();
        let [(first, on_first), (second, on_second)] = carriers;
        Some(ContactContinuation {
            blend,
            side,
            known: CurveContinuation {
                curve: curve.clone(),
                pcurves: [on_first, on_second],
            },
            support: if on_blend == 0 { second } else { first },
            on_blend,
        })
    }

    /// The contact curve over [lo, hi] with its curves on the two surfaces, in the order of the continuation: from the
    /// blend extended to that range, each curve in a parameter plane laid where that of `laid` lies at its parameter
    /// `at` ([`SurfaceEval::unrolled_pcurve`]).
    ///
    /// # Preconditions
    /// lo < hi, both finite; `at` lies in [lo, hi] and in the domain of the curves of `laid`.
    ///
    /// # Errors
    /// The reason why the data of the blend end before the range, where they do; [`DomainLimit::NoSection`] where a
    /// cross section is missing in it or a fit of the contact curve does not converge.
    ///
    /// # Cost
    /// The chunks the blend lacks over the range, and the pieces of the contact curve over it.
    fn over(&self, (lo, hi): (f64, f64), at: f64, laid: &CurveContinuation) -> Result<CurveContinuation, DomainLimit> {
        let wide = self.blend.extended(lo, hi);
        let domain = wide.domain(Box2::new(Vec2::new(lo, 0.0), Vec2::new(hi, 0.0)));
        if let Some(limit) = domain.limit(SurfaceSide::UMin).or(domain.limit(SurfaceSide::UMax)) {
            return Err(limit);
        }
        let (on_blend, on_support, _) = wide
            .contact_pcurves(self.side, lo, hi)
            .map_err(|_| DomainLimit::NoSection)?;
        let wide = Surface::Blend(Arc::new(wide));
        let curve = Curve::Surface(Arc::new(SurfaceCurve::new(wide.clone(), on_blend.clone())));
        let lay = |surface: &Surface, pcurve: &PCurve, k: usize| {
            surface.unrolled_pcurve(pcurve, at, laid.pcurves[k].eval(at))
        };
        let on_blend = lay(&wide, &on_blend, self.on_blend);
        let on_support = lay(&self.support, &on_support, 1 - self.on_blend);
        Ok(CurveContinuation {
            curve,
            pcurves: if self.on_blend == 0 {
                [on_blend, on_support]
            } else {
                [on_support, on_blend]
            },
        })
    }
}

/// The end `end` of the data of `curve` (0 its start, 1 its end).
///
/// # Preconditions
/// The curve has data that end there.
fn data_end(curve: &Curve, end: usize) -> (f64, f64) {
    let range = curve
        .domain(f64::NEG_INFINITY, f64::INFINITY)
        .range
        .expect("a curve that is continued has a domain");
    let (at, other) = if end == 0 {
        (range.lo(), range.hi())
    } else {
        (range.hi(), range.lo())
    };
    assert!(
        at.is_finite(),
        "a curve is continued beyond an end of its data, got the end {end} of a curve without one"
    );
    (at, other)
}

impl Continuation for ContactContinuation {
    /// The contact curve over the range from the end of the data (or of `from`) to `target`, from the blend extended
    /// to it.
    fn beyond(
        &self,
        from: Option<&CurveContinuation>,
        end: usize,
        target: f64,
    ) -> Result<CurveContinuation, DomainLimit> {
        assert!(end < 2, "a curve has the ends 0 and 1, got {end}");
        let before = from.unwrap_or(&self.known);
        let (at, _) = data_end(&before.curve, end);
        let range = if end == 0 { (target, at) } else { (at, target) };
        self.over(range, at, before)
    }

    /// The contact curve over the range of the data of `own` and on to `target`, from the blend extended to it: where
    /// its pieces follow from the fit of the cross sections span by span, the pieces it had and those over the new
    /// data, joined C2; a fit over the whole range otherwise (`BlendSurface::contact_pcurves_with`).
    fn extended(&self, own: &CurveContinuation, end: usize, target: f64) -> Result<CurveContinuation, DomainLimit> {
        assert!(end < 2, "a curve has the ends 0 and 1, got {end}");
        let (at, other) = data_end(&own.curve, end);
        assert!(
            other.is_finite(),
            "a contact curve extended across an end of its data has data that end at both ends"
        );
        let range = if end == 0 { (target, other) } else { (other, target) };
        self.over(range, at, own)
    }
}
