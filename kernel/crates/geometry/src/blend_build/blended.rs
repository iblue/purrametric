//! The blends of the operation built on their surfaces: the surface of a piece of a blend, folded where the types
//! allow it, otherwise the blend surface with its build, and the questions to a blend that need an exact cross section.

use std::sync::Arc;

use pm_numerics::{Vec2, Vec3};

use crate::blend::{BlendSection, BlendSupport, Blended, ContactCurve, SupportSide};
use crate::blend_surface::{BlendStart, BlendSurface, BlendSurfaceError};
use crate::curve::{Continuation, Curve};
use crate::surface::Surface;
use crate::surface_curve::SurfaceCurve;

impl Surface {
    /// The surface of a piece of a blend between `left` and `right` along `edge` over [t0, t1], with its contact and
    /// cross curves: folded where the types allow it, otherwise the procedural [`BlendSurface`] through
    /// [`Blended::new`], its first cross section found at `start` (see [`BlendSurface::new`]).
    ///
    /// Folding:
    ///
    /// 1. **Symmetry** of the edge (a line or a circle); folded only if `on_supports`, both supports keep their shape
    ///    under it ([`Surface::invariant_under`]) and the courses of the section are constant.
    /// 2. **Cross section at t0**, in the plane perpendicular to the edge at E = edge(t0) (for a rotation the half
    ///    plane through the axis): every support is a line or a circle there, moved by r to the side `centre` of its
    ///    normal; the centre M is where both meet, of two such points the one nearer to E. Every contact point is the
    ///    foot of M on its support.
    /// 3. **Surface:** for a translation the cylinder about the path of M with radius r, for a rotation the torus about
    ///    the axis with the major radius ρ(M) and the minor radius r, or the sphere about M where M lies on the axis
    ///    within the linear resolution (then taken onto it); where M lies beyond the axis by less than r, the lemon
    ///    torus with ρ(M) < 0, whose band folds beyond the axis ([`Blended::apex`]). A rotation with a contact point on
    ///    the far side of the axis does not fold unless M lies there too, nor one with a contact point on the axis
    ///    unless the surface is the sphere: such a blend is procedural. The frames are chosen so that u is the
    ///    parameter of the edge and the contact and cross curves are lines of constant parameter: the cylinder with the
    ///    frame (M − t0·d, −d, e) and the parameters (v, −u), the torus and the sphere with the frame (o + h(M)·z, z,
    ///    x) and (u, v + β), β the angle of e in the half plane.
    /// 4. **Facing of the normal:** the normal of the surface at the shoulder point against e.
    ///
    /// A chamfer follows steps 1 and 2 with one offset per support; its surface and map are those of the line through
    /// its contact points ([`Surface::fold_chord`]). A chamfer that does not fold fails.
    ///
    /// # Parameters
    /// - `left`: the support at negative place on the cross section, with the side of its normal the centre lies on.
    /// - `right`: the support at positive place, likewise.
    /// - `section`: the shape of the cross section and the courses of its sizes along the edge, in model units.
    /// - `edge`: the curve the ball rolls along; its parameter becomes u of the blend.
    /// - `t0`: the start of the piece on `edge`; a folded blend takes its cross section here.
    /// - `t1`: the end of the piece. Only the procedural surface uses it, a folded one reaches along the whole edge.
    /// - `on_supports`: `edge` lies on both supports. Only the caller knows this from the topology; without it nothing
    ///   folds.
    /// - `start`: where the first cross section of a procedural surface is found. A folded blend ignores it.
    ///
    /// # Returns
    /// The blend. Folded, `surface` is a cylinder, torus or sphere (a chamfer: a plane, cone or cylinder) and
    /// `symmetry` is set; otherwise `surface` is a [`BlendSurface`] and `symmetry` is empty. With `normal_reversed` the
    /// normal of `surface` points towards the centre of the cross section instead of away from it.
    ///
    /// # Preconditions
    /// With `on_supports` the edge lies on both supports over its range; the left support lies at negative place on
    /// the cross section (see [`SupportSide`]), otherwise a bug of the caller. A blend that does not fold also has
    /// t0 < t1 and a start at a cross section at t0 or t1.
    ///
    /// # Errors
    /// [`BlendSurfaceError::NoSection`] with the place that has no cross section. Folded this is always t0: no ball of
    /// the radius touches both supports on their sides, or its centre lies beyond the axis of the edge by the radius or
    /// more, where its tube no longer crosses the axis, or a contact point of the lemon lies beyond the axis by no more
    /// than the minimum size, where its swallowtail is a detail below it; for a chamfer also where its centre is not
    /// decided (supports nearly parallel) or a contact point lies beyond the axis. Otherwise it is the first t without
    /// a cross section. [`BlendSurfaceError::TooNarrow`] for a chamfer whose contact points lie closer than the minimum
    /// size. [`BlendSurfaceError::Unsupported`] for a chamfer whose offsets vary,
    /// or that lies on a curve or runs out.
    ///
    /// # Cost
    /// Folded O(1): the cross sections of the supports, the meeting of two lines or circles, a few evaluations; one
    /// small allocation for the points of the meeting besides the result. Otherwise that of [`BlendSurface::new`] and
    /// two contact curves.
    ///
    /// # Examples
    /// ```
    /// use std::sync::Arc;
    ///
    /// use pm_geometry::{BlendSection, BlendStart, BlendSupport, Curve, Frame, Law, Line, NormalSide, Plane, Surface};
    /// use pm_numerics::{Vec2, Vec3};
    ///
    /// let plane = |origin, normal| Surface::Plane(Plane::new(Frame::new(origin, normal, Vec3::X).expect("a frame")));
    /// let front = plane(Vec3::ZERO, -Vec3::Y);
    /// let top = plane(Vec3::new(0.0, 0.0, 10.0), Vec3::Z);
    /// let edge = Curve::Line(Line::new(Vec3::new(0.0, 0.0, 10.0), Vec3::X));
    ///
    /// // A line between two planes keeps its shape along itself: the blend is a cylinder, and the ball of radius 2
    /// // sits at distance 2 behind both planes.
    /// let blended = Surface::blend(
    ///     &BlendSupport::Surface(front, NormalSide::Negative),
    ///     &BlendSupport::Surface(top, NormalSide::Negative),
    ///     &Arc::new(BlendSection::Circular(Law::Constant(2.0))),
    ///     &edge,
    ///     0.0,
    ///     5.0,
    ///     true,
    ///     BlendStart::Edge([Vec2::ZERO, Vec2::ZERO]),
    /// )
    /// .expect("a ball of radius 2 fits between two perpendicular planes");
    /// assert!(matches!(blended.surface, Surface::Cylinder(_)));
    /// assert!(blended.centre_at(3.0).dist(Vec3::new(3.0, 2.0, 8.0)) < 1e-12);
    /// ```
    #[allow(
        clippy::too_many_arguments,
        reason = "the parameters of a blend surface, as the geometry names them, and the start of its Newton"
    )]
    pub fn blend(
        left: &BlendSupport,
        right: &BlendSupport,
        section: &Arc<BlendSection>,
        edge: &Curve,
        t0: f64,
        t1: f64,
        on_supports: bool,
        start: BlendStart,
    ) -> Result<Blended, BlendSurfaceError> {
        Surface::blend_opening(left, right, section, edge, (t0, t1), on_supports, start, None, None)
    }

    /// [`Surface::blend`] of an edge that opens towards `opening` at t0: the direction from the edge between its two
    /// faces, which of two balls that touch both supports equally near the edge lie on that side. Where the supports
    /// are tangent along the edge (a blade of material between a plane and a cylinder), the surfaces go on beyond the
    /// edge, and the ball beside the faces lies as near as the one between them; only the faces tell them apart. A
    /// blend surface along an edge that `continuation` continues beyond the ends of the data of its curve lies along
    /// its pieces there ([`BlendSurface::new_continued`]).
    ///
    /// # Preconditions
    /// As for [`Surface::blend`]; `continuation` continues `edge`.
    ///
    /// # Errors
    /// As for [`Surface::blend`].
    ///
    /// # Cost
    /// As for [`Surface::blend`].
    #[allow(
        clippy::too_many_arguments,
        reason = "the parameters of a blend surface, as the geometry names them, and the start of its Newton"
    )]
    pub fn blend_opening(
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
}

impl Blended {
    /// The blend that does not fold, on `surface`: not reversed, without symmetry, its reference the cross section at
    /// the start of the edge.
    ///
    /// # Errors
    /// [`BlendSurfaceError::NoSection`] if there is no cross section at the start of the edge.
    pub fn new(surface: BlendSurface) -> Result<Blended, BlendSurfaceError> {
        let (t0, _) = surface.range();
        let c = surface.section_at(t0)?;
        Ok(Blended::with_reference(surface, c))
    }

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
    pub fn extended(&self, w0: f64, w1: f64) -> Blended {
        match &self.surface {
            Surface::Blend(b) => self.with_extension(b.extended(w0, w1)),
            _ => self.clone(),
        }
    }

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
    pub fn band_folds(&self, u0: f64, u1: f64) -> Option<f64> {
        if let Surface::Blend(b) = &self.surface {
            return b.band_folds(u0, u1);
        }
        self.folded_band_folds(u0)
    }

    /// The centre of the cross section at u.
    ///
    /// Addition: where the ball is, e.g. for the centre of a sphere at a corner where three blends meet. A chord has it
    /// too: the point at the offsets from both supports, not on the surface.
    pub fn centre_at(&self, u: f64) -> Vec3 {
        match self.procedural() {
            Some(b) => b
                .section_at(u)
                .map_or(self.reference_centre(), |c| b.placement().apply_point(c.ball)),
            None => self.folded_centre_at(u),
        }
    }

    /// The parameters of both contact points of a blend at u on the surfaces of its supports, from which another blend
    /// can start ([`BlendStart::Section`]). Empty where there is no cross section, or on a folded blend whose support
    /// holds no such parameters.
    pub fn start_places(&self, u: f64) -> Option<[Vec2; 2]> {
        match self.procedural() {
            Some(b) => {
                let c = b.section_at(u).ok()?;
                Some(c.contacts.map(|contact| contact.uv))
            }
            None => self.folded_start_places(u),
        }
    }

    /// The contact point with the support `side` at u: of the exact cross section of a blend surface, or the contact
    /// point of the reference moved by the symmetry.
    ///
    /// Addition: the width of the strip at a place, without fitting a contact curve over a range.
    ///
    /// # Errors
    /// [`BlendSurfaceError::NoSection`] where a blend surface has no cross section at u.
    pub fn contact_at(&self, side: SupportSide, u: f64) -> Result<Vec3, BlendSurfaceError> {
        match self.procedural() {
            Some(b) => Ok(b
                .placement()
                .apply_point(b.section_at(u)?.contacts[side.index()].position)),
            None => Ok(self.folded_contact_at(side, u)),
        }
    }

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
    pub fn contact(&self, side: SupportSide, u0: f64, u1: f64) -> Result<ContactCurve, BlendSurfaceError> {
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
