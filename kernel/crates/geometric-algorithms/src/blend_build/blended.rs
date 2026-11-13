//! The blends of the operation built on their surfaces: the surface of a piece of a blend, folded where the types
//! allow it, otherwise the blend surface with its build, and the questions to a blend that need an exact cross section.

use std::sync::Arc;

use pm_geometry::{
    BlendSection, BlendStart, BlendSupport, BlendSurface, BlendSurfaceError, Blended, ContactCurve, Continuation,
    Curve, SupportSide, Surface, SurfaceCurve,
};
use pm_numerics::{Vec2, Vec3};

use crate::GeometricAlgorithmsBlendSurface;

/// The body of [`GeometricAlgorithmsSurface::blend_opening`](crate::GeometricAlgorithmsSurface::blend_opening),
/// which documents it.
#[allow(
    clippy::too_many_arguments,
    reason = "the parameters of a blend surface, as the geometry names them, and the start of its Newton"
)]
pub(crate) fn blend_opening(
    left: &BlendSupport,
    right: &BlendSupport,
    section: &Arc<BlendSection>,
    edge: &Curve,
    (t0, t1): (f64, f64),
    on_supports: bool,
    start: BlendStart,
    opening: Option<Vec3>,
    continuation: Option<Arc<dyn Continuation>>,
) -> Result<Blended, BlendSurfaceError> {
    if let Some(folded) = Surface::folded_blend(left, right, section, edge, (t0, t1), on_supports, start, opening) {
        return folded;
    }
    let surface = BlendSurface::new_continued(
        left.clone(),
        right.clone(),
        section.clone(),
        edge.clone(),
        (t0, t1),
        start,
        continuation,
    )?;
    Blended::new(surface)
}

/// The extension of the geometric algorithms on [`Blended`]: the blend that does not fold on its blend surface, its
/// extension to a window, and the questions to a blend that need an exact cross section of its blend surface; a folded
/// blend answers them from its closed form in the geometry.
pub trait GeometricAlgorithmsBlended {
    /// The blend that does not fold, on `surface`: not reversed, without symmetry, its reference the cross section at
    /// the start of the edge.
    ///
    /// # Errors
    /// [`BlendSurfaceError::NoSection`] if there is no cross section at the start of the edge.
    fn new(surface: BlendSurface) -> Result<Self, BlendSurfaceError>
    where
        Self: Sized;

    /// The blend over the window [w0, w1] of u: a blend surface extended to it ([`BlendSurface::extended`]), as far as
    /// its cross sections reach, the same surface with the same bits wherever it had data before; a folded blend as it
    /// is, whose analytic surface reaches along the whole edge. Everything else stays: the reference and the contact
    /// points there lie on the core of the fit, which the extension keeps.
    ///
    /// # Preconditions
    /// Those of [`BlendSurface::extended`]: w0 ≤ w1, both finite.
    ///
    /// # Cost
    /// That of [`BlendSurface::extended`]; O(1) folded.
    fn extended(&self, w0: f64, w1: f64) -> Blended;

    /// The first u in [u0, u1] at which the band between the contact curves folds over itself (a swallowtail): a point
    /// of its cross section moves backwards against the motion of the cross section, 1 − r · κ · cos θ ≤ 0 for a
    /// constant radius r, κ the curvature of the path of the centre and θ the angle of the point from its principal
    /// normal. At a contact point it is a contact curve that runs backwards and forms a loop on its support; between
    /// them the shoulder of a full round of a tightly curved wall. A blend surface is checked at the knots of its fit
    /// ([`BlendSurface::band_folds`]); a cylinder never folds; a torus or a sphere folds along its whole length where
    /// the band crosses the axis, R + r · cos w < 0 over its arc (R the radius of the path of the centre, w the place
    /// on the circle of the torus), and touches it in a pole where that is 0 within the linear resolution, no fold. A
    /// folded chord never folds: its contact points lie on one side of the axis, and a line between them stays there.
    ///
    /// Addition: the check of the operation for the second self-intersection over the whole band, not only at its
    /// contact curves.
    ///
    /// # Cost
    /// A blend surface: an exact cross section and the first derivatives of its fit per knot. Folded: O(1).
    fn band_folds(&self, u0: f64, u1: f64) -> Option<f64>;

    /// The centre of the cross section at u.
    ///
    /// Addition: where the ball is, e.g. for the centre of a sphere at a corner where three blends meet. A chord has it
    /// too: the point at the offsets from both supports, not on the surface.
    fn centre_at(&self, u: f64) -> Vec3;

    /// The parameters of both contact points of a blend at u on the surfaces of its supports, from which another blend
    /// can start ([`BlendStart::Section`]). Empty where there is no cross section, or on a folded blend whose support
    /// holds no such parameters.
    fn start_places(&self, u: f64) -> Option<[Vec2; 2]>;

    /// The contact point with the support `side` at u: of the exact cross section of a blend surface, or the contact
    /// point of the reference moved by the symmetry.
    ///
    /// Addition: the width of the strip at a place, without fitting a contact curve over a range.
    ///
    /// # Errors
    /// [`BlendSurfaceError::NoSection`] where a blend surface has no cross section at u.
    fn contact_at(&self, side: SupportSide, u: f64) -> Result<Vec3, BlendSurfaceError>;

    /// The contact curve with the support `side` over [u0, u1], in the parameter of the edge.
    ///
    /// Folded: the path of the contact point under the symmetry, a line or a circle about the axis; on the blend the
    /// line of constant v of the contact point; on the support the line of constant parameter through its (u, v), on a
    /// plane the line or circle in the coordinates of its frame. Exact and defined beyond [u0, u1]. On a sphere whose
    /// axis is not that of the symmetry, the fit through the parameters of the points of the circle over the turn from
    /// u0 ([`Surface::fit_pcurve`]), periodic and so defined beyond [u0, u1] as well, its deviation that of the fit.
    ///
    /// Decision: the circle of latitude is the special case of the sphere about the axis of the symmetry, where the
    /// isoline is exact; about another axis it is no line of constant parameter. A sphere keeps its shape under the
    /// rotation about every axis through its centre, so the blend folds whatever its axis, and the circle where two
    /// spheres of a spindle meet runs about the line through their centres, not about the axes they were revolved
    /// about: the isoline through the contact point lay up to 148 from the contact curve. Whether the axes agree is
    /// the rule for directions: the angle times the radius of the sphere within the linear resolution. Rejected: not
    /// folding there, which trades the exact torus for the procedural blend surface of a closed edge; on that spindle
    /// it built only up to r = 2.
    ///
    /// Otherwise: the curve on the blend surface along its contact curve in its parameter plane
    /// ([`BlendSurface::contact_pcurves`]), on the support the parameters of the contact points; both over [u0, u1],
    /// their deviation that of the curves from the exact contact points.
    ///
    /// # Preconditions
    /// The side has no pole ([`Blended::pole`]).
    ///
    /// # Errors
    /// [`BlendSurfaceError::NoSection`] where a blend surface has no cross section in [u0, u1].
    fn contact(&self, side: SupportSide, u0: f64, u1: f64) -> Result<ContactCurve, BlendSurfaceError>;
}

impl GeometricAlgorithmsBlended for Blended {
    fn new(surface: BlendSurface) -> Result<Blended, BlendSurfaceError> {
        let (t0, _) = surface.range();
        let c = surface.section_at(t0)?;
        Ok(Blended::with_reference(surface, c))
    }

    fn extended(&self, w0: f64, w1: f64) -> Blended {
        match &self.surface {
            Surface::Blend(b) => self.with_extension(b.extended(w0, w1)),
            _ => self.clone(),
        }
    }

    fn band_folds(&self, u0: f64, u1: f64) -> Option<f64> {
        if let Surface::Blend(b) = &self.surface {
            return b.band_folds(u0, u1);
        }
        self.folded_band_folds(u0)
    }

    fn centre_at(&self, u: f64) -> Vec3 {
        match self.procedural() {
            Some(b) => b
                .section_at(u)
                .map_or(self.reference_centre(), |c| b.placement().apply_point(c.ball)),
            None => self.folded_centre_at(u),
        }
    }

    fn start_places(&self, u: f64) -> Option<[Vec2; 2]> {
        match self.procedural() {
            Some(b) => {
                let c = b.section_at(u).ok()?;
                Some(c.contacts.map(|contact| contact.uv))
            }
            None => self.folded_start_places(u),
        }
    }

    fn contact_at(&self, side: SupportSide, u: f64) -> Result<Vec3, BlendSurfaceError> {
        match self.procedural() {
            Some(b) => Ok(b
                .placement()
                .apply_point(b.section_at(u)?.contacts[side.index()].position)),
            None => Ok(self.folded_contact_at(side, u)),
        }
    }

    fn contact(&self, side: SupportSide, u0: f64, u1: f64) -> Result<ContactCurve, BlendSurfaceError> {
        assert!(
            self.pole(side).is_none(),
            "the contact curve of a side whose contact point is a pole is a point, which the callers leave out"
        );
        if let Some(b) = self.procedural() {
            let (on_blend, on_support, deviation) = b.contact_pcurves(side, u0, u1)?;
            return Ok(ContactCurve {
                curve: Curve::Surface(Arc::new(SurfaceCurve::new(self.surface.clone(), on_blend.clone()))),
                on_blend,
                on_support,
                deviation,
            });
        }
        self.folded_contact(side, u0)
    }
}
