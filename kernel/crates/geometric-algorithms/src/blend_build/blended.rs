//! The blends of the operation built on their surfaces: the surface of a piece of a blend, folded where the types
//! allow it, otherwise the blend surface with its build, and the questions to a blend that need an exact cross section.

use std::sync::Arc;

use pm_geometry::{
    BallCurve, BlendBuild, BlendDefinition, BlendGuide, BlendRunOuts, BlendSection, BlendStart, BlendSupport,
    BlendSurface, BlendSurfaceError, Blended, ContactCurve, Continuation, Curve, RunOutStart, SectionStop, SupportSide,
    Surface, SurfaceCurve, SurfaceEval, Touch,
};
use pm_numerics::{ANGULAR_RESOLUTION, Comparison, Range, SolveError, Vec2, Vec3, classify, same_parameter};

use super::curvature::RowsBeyond;
use super::edge_chord::{self, ContactCrossing};
use crate::{
    GeometricAlgorithmsBlendBuild, GeometricAlgorithmsBlendSurface, GeometricAlgorithmsCurvatureStrip,
    GeometricAlgorithmsSurface,
};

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
    if let BlendSection::Ball {
        size,
        curve: BallCurve::Curvature { shape, g3: false },
    } = section.as_ref()
    {
        if !matches!((left, right), (BlendSupport::Surface(..), BlendSupport::Surface(..))) {
            return Err(BlendSurfaceError::Unsupported);
        }
        // Only the size enters the offset equations. The section between
        // their feet is supplied by the curvature layout at each station.
        let spring = Arc::new(BlendSection::Ball {
            size: size.clone(),
            curve: BallCurve::Arc,
        });
        let definition = BlendDefinition::new(left.clone(), right.clone(), spring, edge.clone(), (t0, t1), start)?;
        let build = super::with_run_outs(BlendBuild::new(super::frames::framed(definition), continuation)?)?;
        let fit = build
            .fitted_curvature_strips(*shape, &[])
            .map_err(|why| BlendSurfaceError::NoSection(SectionStop::unresolved(t0, why)))?
            .pop()
            .expect("a single interval gives one curvature strip");
        let reference = fit.reference;
        return Blended::with_curvature(build.definition().clone(), fit.into_data(), reference)
            .map_err(super::unsolved(t0));
    }
    // A conic shrinks with its chord, and closes where its supports touch.
    if let BlendSection::Ball {
        curve: BallCurve::Conic { .. },
        ..
    } = section.as_ref()
        && matches!(start, BlendStart::RunOuts(r) if r.touches().iter().any(Option::is_some))
    {
        let definition = BlendDefinition::new(
            left.clone(),
            right.clone(),
            section.clone(),
            edge.clone(),
            (t0, t1),
            start,
        )?;
        return super::conic_band::conic_band(&super::frames::framed(definition), continuation, [t0, t1]);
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

/// The build of the sections of an accepted curvature strip, for more of its rows and for their proofs.
fn strip_build(definition: &BlendDefinition) -> BlendBuild {
    BlendBuild::new(definition.clone(), None).expect("the accepted strip has a regular guide on the selection")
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

    /// The blend between `left` and `right` along `edge` over `range`, with the cross section `section`, that continues
    /// this one on other supports from a cross section of it, `start`: a change of support, where both share that
    /// cross section. Where a spine guides this blend ([`pm_geometry::BlendGuide::Spine`], moved into the world by its
    /// placement), the part runs over that spine from the change on, ending in the normal plane of the edge at its far
    /// end where this blend does not run out there ([`super::guide::part_spine`]): at the change both hold the same
    /// ball, and at the far end the part holds the ball of the edge on its own supports, which a neighbour there holds.
    /// Otherwise it is built as [`Surface::blend_opening`] builds it along the edge, without lying on the supports there
    /// and without an opening to choose a ball by.
    ///
    /// # Preconditions
    /// As for [`Surface::blend_opening`]; `left`, `right` and `edge` are in the world, `section` and `edge` those of
    /// this blend, `range` within that of its course, and `start` a cross section ([`BlendStart::Section`]) or one from
    /// which the blend runs out ([`pm_geometry::RunOutStart::Section`]).
    ///
    /// # Errors
    /// As for [`Surface::blend_opening`].
    ///
    /// # Cost
    /// As for [`Surface::blend_opening`].
    #[allow(
        clippy::too_many_arguments,
        reason = "the parameters of a blend surface, as the geometry names them, and what continues its edge"
    )]
    fn continued_on(
        &self,
        left: &BlendSupport,
        right: &BlendSupport,
        section: &Arc<BlendSection>,
        edge: &Curve,
        range: (f64, f64),
        start: BlendStart,
        continuation: Option<Arc<dyn Continuation>>,
    ) -> Result<Blended, BlendSurfaceError>;

    /// The blend over the window [w0, w1] of u: a blend surface extended to it ([`BlendSurface::extended`]), as far as
    /// its cross sections reach, the same surface, unchanged wherever it had data before; a folded blend as it
    /// is, whose analytic surface reaches along the whole edge. Everything else stays: the reference and the contact
    /// points there lie on the core of the fit, which the extension keeps.
    ///
    /// # Parameters
    /// - `rows` says what the new rows of a fitted curvature strip rest on. Other bands do not ask it.
    ///
    /// # Preconditions
    /// Those of [`BlendSurface::extended`]: w0 ≤ w1, both finite. With [`RowsBeyond::Owed`] the caller keeps no Face on
    /// a new row of a curvature strip before [`Self::proven_over`] has proven it.
    ///
    /// # Cost
    /// O(1) folded. Each new curvature span requires a fit and the inverse check of the combined net, with
    /// [`RowsBeyond::Proven`] also the proofs of its rows, which cost several times as much. Other profiles have the
    /// cost of [`BlendSurface::extended`].
    fn extended(&self, w0: f64, w1: f64, rows: RowsBeyond) -> Blended;

    /// This band as a Face over `needed` keeps it: every row of a fitted curvature strip under the Face proven, and
    /// beyond it the rows under `room` as far as they find a proof one after the other from the Face. The Surface ends
    /// with the last proven row ([`pm_geometry::DomainLimit::EndOfData`]), so that no operation that grows the Face
    /// later comes onto another. The polynomials and the parameters stay as they are, and with them every Curve on the
    /// band. Any other band as it is.
    ///
    /// # Parameters
    /// - `needed` is the range of u that the Faces on the band take up, all of them together.
    /// - `room` is the range beyond them to keep where it can be proven.
    ///
    /// # Preconditions
    /// `needed` lies in the range of the data of the band, within its tolerance.
    ///
    /// # Errors
    /// [`BlendSurfaceError::NoSection`] with the rejection of the first row under `needed` that finds no proof. The
    /// band extended with [`RowsBeyond::Proven`] has none.
    ///
    /// # Cost
    /// The proofs of the rows that have none yet. O(1) for a band that owes none.
    ///
    /// # Examples
    /// ```
    /// # use std::sync::Arc;
    /// use pm_geometric_algorithms::prelude::*;
    /// # use pm_geometric_algorithms::RowsBeyond;
    /// # use pm_geometry::{BlendSection, BlendStart, BlendSupport, Curve, Frame, Law, Line, NormalSide};
    /// # use pm_geometry::{Plane, Surface};
    /// # use pm_numerics::{Range, Vec2, Vec3};
    /// # let wall = |n| {
    /// #     let frame = Frame::new(Vec3::ZERO, n, Vec3::X).expect("perpendicular axes");
    /// #     BlendSupport::Surface(Surface::Plane(Plane::new(frame)), NormalSide::Negative)
    /// # };
    /// # let band = Surface::blend(
    /// #     &wall(-Vec3::Y), &wall(Vec3::Z), &Arc::new(BlendSection::circular(Law::Constant(2.0))),
    /// #     &Curve::Line(Line::new(Vec3::ZERO, Vec3::X)), 0.0, 5.0, true,
    /// #     BlendStart::Edge([Vec2::ZERO; 2]),
    /// # ).expect("perpendicular supports");
    /// // The round of a straight Edge between two planes is a cylinder: no row of it owes a proof.
    /// let face = Range::new(-1.0, 6.0);
    /// let kept = band.extended(-9.0, 14.0, RowsBeyond::Owed).proven_over(face, face).expect("nothing to prove");
    /// assert_eq!(kept.surface, band.surface);
    /// ```
    fn proven_over(&self, needed: Range, room: Range) -> Result<Blended, BlendSurfaceError>;

    /// The first u from `from` towards `to`, in either direction, at which the band between the contact curves folds
    /// over itself (a swallowtail): a point of its cross section moves backwards against the motion of the cross
    /// section, 1 − r · κ · cos θ ≤ 0 for a constant radius r, κ the curvature of the path of the centre and θ the
    /// angle of the point from its principal normal. At a contact point it is a contact curve that runs backwards and
    /// forms a loop on its support; between them the shoulder of a full round of a tightly curved wall. A blend surface
    /// is checked at the knots of its fit ([`BlendSurface::band_folds`]); a cylinder never folds; a torus or a sphere
    /// folds along its whole length where the band crosses the axis, R + r · cos w < 0 over its arc (R the radius of
    /// the path of the centre, w the place on the circle of the torus), and touches it in a pole where that is 0 within
    /// half the linear resolution, no fold; so does the cone of a chord with a contact point beyond the axis
    /// ([`Blended::apex`]).
    ///
    /// A curvature strip must already have passed the inverse check
    /// over its complete represented domain.
    ///
    /// # Cost
    /// A blend surface: an exact cross section and the first derivatives of its fit per knot. Folded: O(1).
    fn band_folds(&self, from: f64, to: f64) -> Option<f64>;

    /// Whether the contact point with the support on `side` goes forward nowhere from `from` to `to`: a blend surface as
    /// [`BlendSurface::contact_runs_back_throughout`] says; one about an axis where the point lies beyond the axis
    /// ([`Blended::apex`]).
    ///
    /// What says that a fold leaves nothing of the contact curve on a face that this curve would have to bound alone.
    ///
    /// # Preconditions
    /// `from` < `to`.
    ///
    /// # Cost
    /// That of [`BlendSurface::contact_runs_back_throughout`]. Folded: O(1).
    fn contact_runs_back_throughout(&self, side: SupportSide, from: f64, to: f64) -> bool;

    /// Returns the rolling centre and both contact points in world coordinates
    /// at one station, ordered left then right. All three share one cross section.
    ///
    /// # Parameters
    /// - `u` locates the cross section on the guide.
    ///
    /// # Returns
    /// The centre and the left and right points of contact in the same placement.
    /// On a curvature strip the fitted centre and contacts share the
    /// station and the verified position budget.
    ///
    /// # Preconditions
    /// The station is finite and in the parameter of the blend.
    ///
    /// # Errors
    /// [`BlendSurfaceError::NoSection`] if the station cannot be reached or solved.
    ///
    /// # Cost
    /// On a curvature strip one centre evaluation and the two
    /// parameter lines of the net. One exact solve on a procedural
    /// Surface, constant work under a symmetry.
    ///
    /// # Examples
    /// ```
    /// # use std::sync::Arc;
    /// use pm_geometric_algorithms::prelude::*;
    /// # use pm_geometry::{BlendSection, BlendStart, BlendSupport, Curve, Frame, Law, Line, NormalSide};
    /// # use pm_geometry::{Plane, Surface};
    /// use pm_numerics::{LINEAR_RESOLUTION, Vec2, Vec3};
    /// # let wall = |n| {
    /// #     let frame = Frame::new(Vec3::ZERO, n, Vec3::X).expect("perpendicular axes");
    /// #     BlendSupport::Surface(Surface::Plane(Plane::new(frame)), NormalSide::Negative)
    /// # };
    /// # let band = Surface::blend(
    /// #     &wall(-Vec3::Y), &wall(Vec3::Z), &Arc::new(BlendSection::circular(Law::Constant(2.0))),
    /// #     &Curve::Line(Line::new(Vec3::ZERO, Vec3::X)), 0.0, 5.0, true,
    /// #     BlendStart::Edge([Vec2::ZERO; 2]),
    /// # ).expect("perpendicular supports");
    /// // The radius-two ball travels along x, touching the planes y = 0 and z = 0.
    /// let (centre, [front, top]) = band.ball_and_contacts(3.0).expect("regular section");
    /// assert!(centre.dist(Vec3::new(3.0, 2.0, -2.0)) < LINEAR_RESOLUTION);
    /// assert!(front.dist(Vec3::new(3.0, 0.0, -2.0)) < LINEAR_RESOLUTION);
    /// assert!(top.dist(Vec3::new(3.0, 2.0, 0.0)) < LINEAR_RESOLUTION);
    /// ```
    fn ball_and_contacts(&self, u: f64) -> Result<(Vec3, [Vec3; 2]), BlendSurfaceError>;

    /// The centre of the cross section at u.
    ///
    /// Where the ball is, e.g. for the centre of a sphere at a corner where three blends meet. A chord has it too: the
    /// point at the offsets from both supports, not on the surface, or the point of the edge where the chord is
    /// measured from it ([`Blended::edge_chord`]).
    fn centre_at(&self, u: f64) -> Vec3;

    /// The parameters of both contact points of a blend at u on the surfaces of its supports as their callers gave them
    /// ([`pm_geometry::BlendDefinition::given_place`]), from which another blend can start ([`BlendStart::Section`]).
    /// Empty where there is no cross section, or on a folded blend whose support holds no such parameters.
    fn start_places(&self, u: f64) -> Option<[Vec2; 2]>;

    /// The unit normals of both supports at their contact points at u, each on the side of its support to which the
    /// cross section leaves it, the side of the centre of a ball: the other contact point lies there.
    ///
    /// Where the centre says it, as for a ball, that side is the way to the centre. A chamfer measured from its edge
    /// has no such centre ([`Blended::edge_chord`]).
    ///
    /// # Returns
    /// The normals; empty where there is no cross section, where a support has no place or no normal there, or where a
    /// support runs along the line of both contact points within the angular resolution.
    ///
    /// # Cost
    /// That of [`GeometricAlgorithmsBlended::start_places`] and [`GeometricAlgorithmsBlended::contact_at`].
    ///
    /// # Examples
    /// ```
    /// # use std::sync::Arc;
    /// use pm_geometric_algorithms::prelude::*;
    /// # use pm_geometry::{BlendSection, BlendStart, BlendSupport, Curve, EdgeChord, Frame, Line, NormalSide};
    /// # use pm_geometry::{Plane, Surface};
    /// # use pm_numerics::{Vec2, Vec3};
    /// # let wall = |n| {
    /// #     let frame = Frame::new(Vec3::ZERO, n, Vec3::X).expect("perpendicular axes");
    /// #     BlendSupport::Surface(Surface::Plane(Plane::new(frame)), NormalSide::Negative)
    /// # };
    /// # let chamfer = Surface::blend(
    /// #     &wall(-Vec3::Y), &wall(Vec3::Z),
    /// #     &Arc::new(BlendSection::EdgeChord(EdgeChord::Lengths([1.0, 2.0]))),
    /// #     &Curve::Line(Line::new(Vec3::ZERO, Vec3::X)), 0.0, 5.0, true,
    /// #     BlendStart::Edge([Vec2::ZERO; 2]),
    /// # ).expect("perpendicular supports");
    /// // The chamfer of the upper front edge of a box: the normals point into the box.
    /// assert_eq!(chamfer.contact_normals(3.0), Some([Vec3::Y, -Vec3::Z]));
    /// ```
    fn contact_normals(&self, u: f64) -> Option<[Vec3; 2]>;

    /// Contact point with the support `side` at u. A curvature strip
    /// supplies its fitted point on the corresponding spring. Other
    /// profiles solve the section or move the reference by symmetry.
    ///
    /// It gives the width of the strip at a place without fitting a contact curve over a range.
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
    /// Whether the axis of the sphere is that of the symmetry is decided by the rule for directions: the angle times
    /// the radius of the sphere within the linear resolution.
    ///
    /// A fitted curvature strip: its spring on the side, proven over [u0, u1] against the strip and the given support,
    /// in position, normal and second order ([`crate::GeometricAlgorithmsCurvatureStrip::verified_spring`]); a proof
    /// over [u0, u1] holds over every part of it.
    ///
    /// Otherwise: the curve on the blend surface along its contact curve in its parameter plane
    /// ([`BlendSurface::contact_pcurves`]), on the support the parameters of the contact points; both over [u0, u1],
    /// their deviation that of the curves from the exact contact points.
    ///
    /// # Preconditions
    /// The side has no pole ([`Blended::touch`] in a point).
    ///
    /// # Errors
    /// [`BlendSurfaceError::NoSection`] where a blend surface has no cross section in [u0, u1], or where the spring of
    /// a curvature strip is not proven there.
    fn contact(&self, side: SupportSide, u0: f64, u1: f64) -> Result<ContactCurve, BlendSurfaceError>;

    /// How far the point `p` of the support `side` lies beyond the contact curve of this chamfer measured from its edge
    /// ([`pm_geometry::BlendSection::EdgeChord`]), told in the plane across the edge that holds it: below zero between
    /// the edge and the contact curve. Where a length is given for this support, that is the distance of `p` from the
    /// point of the edge less the length; on the other side of the edge, where the support does not run, the distance
    /// counts negative. Beside an angle it is the distance of `p` from the line of the chord, which starts at the other
    /// contact point.
    ///
    /// # Parameters
    /// - `near`: a place along the edge near that plane, from which it is sought.
    ///
    /// # Preconditions
    /// The section of the blend is one measured from its edge; `p` and `near` are finite.
    ///
    /// # Errors
    /// Those of the search for the place along the edge and of the contact point of the given length there, which a
    /// support may not reach; [`SolveError::Unheld`] where the edge is not defined there. No error where the chord at an
    /// angle does not meet this support: the line of the chord still tells its side.
    ///
    /// # Cost
    /// O(1) folded; otherwise a search along the edge and a contact point on one support, solved at the nearest place
    /// with data and marched from there.
    ///
    /// # Examples
    /// ```
    /// # use std::sync::Arc;
    /// use pm_geometric_algorithms::prelude::*;
    /// # use pm_geometry::{BlendSection, BlendStart, BlendSupport, Curve, EdgeChord, Frame, Line, NormalSide};
    /// # use pm_geometry::{Plane, SupportSide, Surface};
    /// # use pm_numerics::{Vec2, Vec3};
    /// # let wall = |n| {
    /// #     let frame = Frame::new(Vec3::ZERO, n, Vec3::X).expect("perpendicular axes");
    /// #     BlendSupport::Surface(Surface::Plane(Plane::new(frame)), NormalSide::Negative)
    /// # };
    /// # let chamfer = Surface::blend(
    /// #     &wall(-Vec3::Y), &wall(Vec3::Z),
    /// #     &Arc::new(BlendSection::EdgeChord(EdgeChord::Lengths([1.0, 2.0]))),
    /// #     &Curve::Line(Line::new(Vec3::ZERO, Vec3::X)), 0.0, 5.0, true,
    /// #     BlendStart::Edge([Vec2::ZERO; 2]),
    /// # ).expect("perpendicular supports");
    /// // The edge runs along x; the top z = 0 is the right support, with the contact curve at y = 2.
    /// let beyond = |y: f64| chamfer.beyond_contact(SupportSide::Right, Vec3::new(3.0, y, 0.0), 0.0);
    /// assert!((beyond(2.5).expect("a cross section everywhere") - 0.5).abs() < 1e-12);
    /// assert!((beyond(0.5).expect("a cross section everywhere") + 1.5).abs() < 1e-12);
    /// assert!((beyond(-1.0).expect("a cross section everywhere") + 3.0).abs() < 1e-12);
    /// ```
    fn beyond_contact(&self, side: SupportSide, p: Vec3, near: f64) -> Result<f64, SolveError>;

    /// The first place along `curve`, a curve on the support `side`, from the first parameter of `range` towards the
    /// second, at which it meets the contact curve of this chamfer measured from its edge within `tol`; empty where it
    /// stays on one side of the contact curve. Found by a walk along `curve` on [`Self::beyond_contact`], like
    /// [`LiftedCurve::first_reaching`](crate::LiftedCurve::first_reaching) for the centre of a ball: neither the
    /// contact curve nor the extension of the blend up to that place is asked for.
    ///
    /// # Parameters
    /// - `range`: the parameters of `curve` between which the walk goes, in its direction.
    /// - `near`: a place along the edge near the cross section through the start of the walk.
    /// - `tol`: the distance from the contact curve that counts as meeting it, in mm.
    ///
    /// # Preconditions
    /// Those of [`Self::beyond_contact`] at every place of the walk; `range` is finite, `tol` > 0.
    ///
    /// # Errors
    /// Those of [`Self::beyond_contact`]; [`SolveError::Singular`] where the curve stands still, or passes the line in
    /// which the planes across a bent edge meet; [`SolveError::Unheld`] where it meets the line of the chord of an angle
    /// behind the contact point the chord starts at.
    ///
    /// # Cost
    /// One [`Self::beyond_contact`] per step, each marched from the one before: few where the curve runs across the
    /// contact curve, and none more where the supports come to turn by no more than the angle.
    ///
    /// # Examples
    /// ```
    /// # use std::sync::Arc;
    /// use pm_geometric_algorithms::prelude::*;
    /// # use pm_geometry::{BlendSection, BlendStart, BlendSupport, Curve, EdgeChord, Frame, Line, NormalSide};
    /// # use pm_geometry::{Plane, SupportSide, Surface};
    /// # use pm_numerics::{Vec2, Vec3};
    /// # let wall = |n| {
    /// #     let frame = Frame::new(Vec3::ZERO, n, Vec3::X).expect("perpendicular axes");
    /// #     BlendSupport::Surface(Surface::Plane(Plane::new(frame)), NormalSide::Negative)
    /// # };
    /// # let chamfer = Surface::blend(
    /// #     &wall(-Vec3::Y), &wall(Vec3::Z),
    /// #     &Arc::new(BlendSection::EdgeChord(EdgeChord::Lengths([1.0, 2.0]))),
    /// #     &Curve::Line(Line::new(Vec3::ZERO, Vec3::X)), 0.0, 5.0, true,
    /// #     BlendStart::Edge([Vec2::ZERO; 2]),
    /// # ).expect("perpendicular supports");
    /// // The top ends in a slanted edge at the end x = 5: it meets the contact curve y = 2 of the top at x = 6.5.
    /// let slanted = Curve::Line(Line::new(Vec3::new(5.0, 0.0, 0.0), Vec3::new(0.6, 0.8, 0.0)));
    /// let found = chamfer
    ///     .first_on_contact(SupportSide::Right, &slanted, (0.0, 10.0), 5.0, 1e-9)
    ///     .expect("a cross section everywhere")
    ///     .expect("it crosses the contact curve");
    /// assert!(found.edge_point.coincides(Vec3::new(6.5, 0.0, 0.0), 1e-9) && (found.u - 6.5).abs() < 1e-9);
    /// ```
    fn first_on_contact(
        &self,
        side: SupportSide,
        curve: &Curve,
        range: (f64, f64),
        near: f64,
        tol: f64,
    ) -> Result<Option<ContactCrossing>, SolveError>;
}

impl GeometricAlgorithmsBlended for Blended {
    fn new(surface: BlendSurface) -> Result<Blended, BlendSurfaceError> {
        let (t0, _) = surface.range();
        let c = surface.section_at(t0)?;
        Ok(Blended::with_reference(surface, c))
    }

    fn continued_on(
        &self,
        left: &BlendSupport,
        right: &BlendSupport,
        section: &Arc<BlendSection>,
        edge: &Curve,
        range: (f64, f64),
        start: BlendStart,
        continuation: Option<Arc<dyn Continuation>>,
    ) -> Result<Blended, BlendSurfaceError> {
        let piece = self.procedural().and_then(|b| match b.definition().guide() {
            BlendGuide::Spine(spine) => Some((b, spine.clone())),
            BlendGuide::Edge => None,
        });
        let Some((piece, spine)) = piece else {
            return Surface::blend_opening(left, right, section, edge, range, false, start, None, continuation);
        };
        let from = match start {
            BlendStart::Section(at, _)
            | BlendStart::RunOuts(BlendRunOuts {
                start: RunOutStart::Section(at, _),
                ..
            }) => at,
            BlendStart::Edge(_) | BlendStart::RunOuts(_) => {
                unreachable!("a blend continued from a cross section starts at it")
            }
        };
        // The far end of the part, and whether the piece runs out there where its supports touch.
        let far = if same_parameter(from, range.0) {
            range.1
        } else {
            range.0
        };
        let (t0, t1) = piece.range();
        let far_runs_out = piece
            .data()
            .run_outs()
            .iter()
            .zip([t0, t1])
            .any(|(limit, end)| limit.is_some() && same_parameter(far, end));
        let course = super::guide::part_spine(&spine, edge, range, from, far_runs_out)?;
        let definition =
            BlendDefinition::new(left.clone(), right.clone(), section.clone(), edge.clone(), range, start)?
                .guided_by_spine(course);
        Blended::new(super::defined(definition, continuation)?)
    }

    fn extended(&self, w0: f64, w1: f64, rows: RowsBeyond) -> Blended {
        if let Some((definition, core, arc)) = self.curvature() {
            let build = strip_build(definition);
            if let Some(strip) = super::Build::of(&build).extend_curvature(core, *arc, [w0, w1], rows) {
                return Blended::with_curvature(definition.clone(), strip, *arc).unwrap_or_else(|_| self.clone());
            }
            return self.clone();
        }
        if let Some((definition, _)) = self.fitted() {
            return super::conic_band::conic_band(definition, None, [w0, w1]).unwrap_or_else(|_| self.clone());
        }
        match &self.surface {
            Surface::Blend(b) => self.with_extension(b.extended(w0, w1)),
            _ => self.clone(),
        }
    }

    fn proven_over(&self, needed: Range, room: Range) -> Result<Blended, BlendSurfaceError> {
        let Some((definition, strip, arc)) = self.curvature() else {
            return Ok(self.clone());
        };
        let (lo, hi) = strip.net.u_knots().range();
        if strip.unproven_rows(Range::new(lo, hi)).is_empty() {
            return Ok(self.clone());
        }
        let build = strip_build(definition);
        let proven = super::Build::of(&build).proven_over(strip, *arc, needed, room)?;
        Blended::with_curvature(definition.clone(), proven, *arc).map_err(super::unsolved(definition.t0()))
    }

    fn band_folds(&self, from: f64, to: f64) -> Option<f64> {
        if let Surface::Blend(b) = &self.surface {
            return b.band_folds(from, to);
        }
        // The inverse of a fitted curvature strip has already been
        // certified over the complete net including its extensions.
        self.symmetry.and_then(|_| self.folded_band_folds(from))
    }

    fn contact_runs_back_throughout(&self, side: SupportSide, from: f64, to: f64) -> bool {
        match &self.surface {
            Surface::Blend(b) => b.contact_runs_back_throughout(side, from, to),
            _ => self.apex().is_some_and(|apex| apex.side == side),
        }
    }

    fn ball_and_contacts(&self, u: f64) -> Result<(Vec3, [Vec3; 2]), BlendSurfaceError> {
        if let Some((_, strip)) = self.fitted() {
            strip.check_station(u)?;
            let contacts = [-1.0, 1.0].map(|v| strip.net.eval(u, v));
            return Ok((strip.centre(u), contacts));
        }
        if let Some(b) = self.procedural() {
            let c = b.section_at(u)?;
            let placed = |p| b.placement().apply_point(p);
            Ok((placed(c.ball), c.contacts.map(|p| placed(p.position))))
        } else {
            Ok((
                self.folded_centre_at(u),
                [SupportSide::Left, SupportSide::Right].map(|s| self.folded_contact_at(s, u)),
            ))
        }
    }

    fn centre_at(&self, u: f64) -> Vec3 {
        if let Some((_, strip)) = self.fitted() {
            return strip
                .check_station(u)
                .map_or(self.reference_centre(), |()| strip.centre(u));
        }
        if self.symmetry.is_some() {
            return self.folded_centre_at(u);
        }
        self.ball_and_contacts(u)
            .map_or(self.reference_centre(), |(centre, _)| centre)
    }

    fn start_places(&self, u: f64) -> Option<[Vec2; 2]> {
        if let Some((definition, strip)) = self.fitted() {
            strip.check_station(u).ok()?;
            return Some([0, 1].map(|i| definition.given_place(i, strip.springs[i].eval(u))));
        }
        match self.procedural() {
            Some(b) => {
                let c = b.section_at(u).ok()?;
                let given = |side: usize| b.definition().given_place(side, c.contacts[side].uv);
                Some([given(0), given(1)])
            }
            None => self.folded_start_places(u),
        }
    }

    fn contact_normals(&self, u: f64) -> Option<[Vec3; 2]> {
        let places = self.start_places(u)?;
        let left = self.contact_at(SupportSide::Left, u).ok()?;
        let right = self.contact_at(SupportSide::Right, u).ok()?;
        let across = (right - left).normalized()?;
        let towards = |side: SupportSide, across: Vec3| {
            let place = places[side.index()];
            let normal = self.support_surface(side).derivatives(place.x, place.y, 1).normal()?;
            match classify(normal.dot(across), ANGULAR_RESOLUTION) {
                Comparison::Greater => Some(normal),
                Comparison::Less => Some(-normal),
                Comparison::Within => None,
            }
        };
        Some([
            towards(SupportSide::Left, across)?,
            towards(SupportSide::Right, -across)?,
        ])
    }

    fn contact_at(&self, side: SupportSide, u: f64) -> Result<Vec3, BlendSurfaceError> {
        if self.symmetry.is_some() {
            return Ok(self.folded_contact_at(side, u));
        }
        Ok(self.ball_and_contacts(u)?.1[side.index()])
    }

    fn contact(&self, side: SupportSide, u0: f64, u1: f64) -> Result<ContactCurve, BlendSurfaceError> {
        assert!(
            self.touch(side).and_then(Touch::point).is_none(),
            "the contact curve of a side whose contact point is a pole is a point, which the callers leave out"
        );
        if let Some((definition, strip)) = self.fitted() {
            return strip.verified_spring(definition, side, Range::new(u0, u1));
        }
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

    fn beyond_contact(&self, side: SupportSide, p: Vec3, near: f64) -> Result<f64, SolveError> {
        edge_chord::beyond_contact(self, side, p, near)
    }

    fn first_on_contact(
        &self,
        side: SupportSide,
        curve: &Curve,
        range: (f64, f64),
        near: f64,
        tol: f64,
    ) -> Result<Option<ContactCrossing>, SolveError> {
        edge_chord::first_on_contact(self, side, curve, range, near, tol)
    }
}
