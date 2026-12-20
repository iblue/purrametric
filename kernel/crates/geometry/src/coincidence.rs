//! Whether two surfaces, or two curves, are one set of points, decided from their definitions: one unbounded surface
//! reached by different values, as two features or the pieces of one profile make it (a frame turned about its own
//! axis, the origin of a line moved along it, a direction rounded in its last bit).
//!
//! The answer is three-valued ([`Coincidence`]): where the definitions decide it, the same set of points or two; where
//! they do not (no canonical form of the kind, or an answer that depends on the place it is asked), undecided, which a
//! caller treats as it treated two different values before.
//!
//! Beside it, whether two curves are one map, the same point at every parameter, within a tolerance
//! ([`Curve::equals_within`]): a copy of a curve that went through a sketch and back is no longer equal by value,
//! because the sketch holds it in its plane.

use std::cmp::Ordering;
use std::f64::consts::FRAC_PI_2;

use pm_numerics::{Box2, Comparison, Range, Vec2, Vec3, classify, compare_exact, is_sliver, same_parameter};

use crate::cone::Cone;
use crate::curve::Curve;
use crate::cylinder::Cylinder;
use crate::eval::SurfaceEval;
use crate::extrusion::ExtrusionSurface;
use crate::knots::KnotVector;
use crate::line::Line;
use crate::nurbs::NurbsCurve;
use crate::nurbs_surface::NurbsSurface;
use crate::plane::Plane;
use crate::sphere::Sphere;
use crate::surface::Surface;
use crate::sweep_surface::SweepSurface;
use crate::torus::Torus;

/// Whether two surfaces or two curves are one set of points, as their definitions decide it
/// ([`Surface::coincidence`], [`Curve::coincidence`]).
///
/// # Cost
/// 1 byte, `Copy`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Coincidence {
    /// One set of points: the positions and lengths of the definitions differ by at most the tolerance, their
    /// directions by at most the tolerance over the extent (the rules of the tolerance model).
    Same,
    /// Two sets of points: a position, a length or a direction differs by more, or the kinds differ by a curvature.
    Apart,
    /// The definitions do not tell: a kind without a canonical form to compare (NURBS, blends, lofts), different
    /// definitions of a kind that may still make one set of points (two profiles that sweep one surface), or a pair
    /// whose answer depends on the place where it is asked (a cone whose generators are parallel to the axis of a
    /// cylinder within the tolerance).
    Undecided,
}

impl Coincidence {
    /// `Same` where `same` holds, otherwise `Apart`: the answer of a pair the definitions decide.
    fn decided(same: bool) -> Coincidence {
        if same { Coincidence::Same } else { Coincidence::Apart }
    }
}

impl Surface {
    /// Whether this surface and `other` are one set of points as unbounded surfaces, decided from their definitions
    /// (see [`Coincidence`]): positions and lengths within the tolerance, directions by the rule of the tolerance model
    /// over the extent (the sine of their angle times the extent within the tolerance).
    ///
    /// Per pair, `Same` where the condition holds, otherwise the answer after the dash:
    /// - equal values: always.
    /// - two planes: normals parallel, the origin of one on the other; `Apart`.
    /// - two cylinders: axes parallel (either sense), the origin of one on the axis of the other, equal radii; `Apart`.
    /// - two cones: apexes on each other, axes the same way, equal half angles (their difference times the extent);
    ///   `Apart`.
    /// - two spheres: centres on each other, equal radii; `Apart`.
    /// - two tori: centres on each other, axes parallel (either sense), equal major radii (signed: the apple and the
    ///   lemon of one tube differ) and equal minor radii; `Apart`.
    /// - a sphere and a torus: the major radius of the torus 0 within the tolerance, then as two spheres; `Apart`.
    /// - a cone and a cylinder or a plane: never; `Undecided` where the generators are parallel to the axis of the
    ///   cylinder or to the plane, `Apart` elsewhere.
    /// - every other pair of analytic kinds: never; `Apart`.
    /// - two extrusions: directions parallel (either sense), profiles one set ([`Curve::coincidence`]); `Undecided`.
    /// - two sweeps: equal motions, profiles one set; `Undecided`.
    /// - two NURBS surfaces: the same map within the tolerance: polynomial, of equal degrees over the same range of
    ///   their knots, the control points of their polynomial pieces over every cell of the knots of both within the
    ///   tolerance of each other (a surface with knots inserted, or fitted again over finer breaks); `Undecided`.
    /// - blends, lofts, guided lofts, a NURBS against another kind, an analytic against a procedural kind, two
    ///   different procedural kinds: never; `Undecided`.
    ///
    /// The pairs of analytic kinds answer as `GeometricAlgorithmsSurface::lies_on` of the geometric algorithms does
    /// over a region whose diagonal is the extent. The motions of two sweeps are compared as defined. Two
    /// NURBS surfaces that are different maps onto one set of points stay undecided.
    ///
    /// # Parameters
    /// - `other`: the surface to compare with; the question is symmetric.
    /// - `tol`: the distance within which positions and lengths count as one, in model units, e.g. the tolerance
    ///   with which the faces on the surfaces are intersected.
    /// - `size`: called at most once, only for a pair whose positions and lengths agree and whose answer then depends
    ///   on a direction; returns the extent over which directions count, in model units, e.g. the diagonal of the box
    ///   of the faces on the surfaces. A caller whose extent costs something (the boxes of two faces) computes it only
    ///   where it decides.
    ///
    /// # Returns
    /// `Same`, `Apart` or `Undecided` as the list says.
    ///
    /// # Preconditions
    /// `tol` is not negative and finite; the extent that `size` returns is not negative.
    ///
    /// # Cost
    /// O(1) for analytic surfaces and for two sweeps or extrusions with analytic profiles; the comparison of the
    /// motions of two sweeps, O(data) for a spine with data. No allocation. Two NURBS surfaces: five evaluations of
    /// each, which tell most different surfaces apart, then per cell of the knots of both the Bernstein form of both
    /// pieces; two lists of knots.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{Coincidence, Cylinder, Frame, Surface};
    /// use pm_numerics::Vec3;
    ///
    /// // One cylinder of radius 2 about the z axis, once from the origin with x across it and once from a point
    /// // 5 up the axis with its frame turned and its axis reversed: the same set of points.
    /// let a = Cylinder::new(Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel"), 2.0);
    /// let b = Cylinder::new(Frame::new(Vec3::new(0.0, 0.0, 5.0), -Vec3::Z, Vec3::Y).expect("not parallel"), 2.0);
    /// let (a, b) = (Surface::Cylinder(a), Surface::Cylinder(b));
    /// assert_eq!(a.coincidence(&b, 1e-6, || 10.0), Coincidence::Same);
    /// // A cylinder of radius 2.5 about the same axis is another one, whatever the extent.
    /// let c = Surface::Cylinder(Cylinder::new(Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel"), 2.5));
    /// assert_eq!(a.coincidence(&c, 1e-6, || unreachable!("the radii decide")), Coincidence::Apart);
    /// ```
    pub fn coincidence(&self, other: &Surface, tol: f64, size: impl FnOnce() -> f64) -> Coincidence {
        assert!(
            compare_exact(tol, 0.0, "a tolerance as given, checked as the precondition") != Ordering::Less
                && tol.is_finite(),
            "a comparison of definitions has a finite tolerance that is not negative, got {tol}"
        );
        if self == other {
            return Coincidence::Same;
        }
        let size = || checked(size);
        match (self, other) {
            (Surface::Plane(a), Surface::Plane(b)) => planes(a, b, tol, size),
            (Surface::Cylinder(a), Surface::Cylinder(b)) => cylinders(a, b, tol, size),
            (Surface::Cone(a), Surface::Cone(b)) => cones(a, b, tol, size),
            (Surface::Sphere(a), Surface::Sphere(b)) => {
                spheres((a.frame().origin(), a.radius()), (b.frame().origin(), b.radius()), tol)
            }
            (Surface::Torus(a), Surface::Torus(b)) => tori(a, b, tol, size),
            (Surface::Sphere(s), Surface::Torus(t)) | (Surface::Torus(t), Surface::Sphere(s)) => {
                sphere_and_torus(s, t, tol)
            }
            (Surface::Cone(c), Surface::Cylinder(_)) | (Surface::Cylinder(_), Surface::Cone(c)) => {
                // The generators against the axis of the cylinder: the half angle itself.
                cone_against(c.half_angle(), tol, size)
            }
            (Surface::Cone(c), Surface::Plane(_)) | (Surface::Plane(_), Surface::Cone(c)) => {
                // The generators against the plane: what the half angle lacks of a right angle.
                cone_against(FRAC_PI_2 - c.half_angle(), tol, size)
            }
            (Surface::Extrusion(a), Surface::Extrusion(b)) => extrusions(a, b, tol, size),
            (Surface::Sweep(a), Surface::Sweep(b)) => sweeps(a, b, tol, size),
            (Surface::Nurbs(a), Surface::Nurbs(b)) => nurbs_surfaces(a, b, tol),
            _ if self.is_analytic() && other.is_analytic() => Coincidence::Apart,
            _ => Coincidence::Undecided,
        }
    }
}

impl Surface {
    /// Whether this surface over the range `own` of its parameters and `other` over the range `theirs` are one map
    /// within `tol`, as their definitions show it: one map that each surface is, within `tol`, at every parameter of
    /// its range. A continuation of a definition beyond a range of its parameters is that definition inside the range,
    /// so two continuations of one definition from different ranges are one map over ranges that lie each inside the
    /// range its surface continues from. Per pair, true where the condition holds:
    /// - equal values: always.
    /// - a straight surface ([`crate::StraightSurface`]) over a range inside its box: as its base.
    /// - two NURBS surfaces: one map within `tol` over all their parameters, as [`Surface::coincidence`] decides it.
    /// - two lofts: one blend, and per section one piece of a curve or one point, where every section run straight on
    ///   ([`crate::LoftSurface::straight_beyond`]) holds the range in u of its side between the ends of its rays.
    /// - two offset surfaces: distances within `tol`, and bases that are one map over the ranges exactly (within 0):
    ///   one map has one normal, so the points of the offsets lie as far apart as the distances.
    /// - every other pair: never.
    ///
    /// Over the ranges two such surfaces are pieces of one map: they meet where the ranges overlap, and only there
    /// where the map does not meet itself.
    ///
    /// # Parameters
    /// - `other`: the surface to compare with; the question is symmetric when the ranges are swapped with it.
    /// - `ranges`: the range of this surface, then that of `other`, over which each is asked.
    /// - `tol`: the distance within which points at one parameter count as one, in model units.
    ///
    /// # Returns
    /// True if the definitions show the surfaces to be one map over the ranges; false where they differ or where the
    /// definitions do not tell.
    ///
    /// # Preconditions
    /// `tol` is not negative and finite; the ranges are not empty.
    ///
    /// # Cost
    /// O(1) for equal values and for pairs without a rule; per section a comparison of the pieces for two lofts,
    /// without allocation; for two NURBS surfaces that of [`Surface::coincidence`], which builds the pieces of both.
    ///
    /// # Examples
    /// ```
    /// use std::sync::Arc;
    ///
    /// use pm_geometry::{
    ///     Circle, Curve, Frame, LoftBlend, LoftSection, LoftSurface, OffsetSurface, SectionMap, Surface,
    /// };
    /// use pm_numerics::{Box2, Range, Vec2, Vec3};
    ///
    /// // A quarter of a cylinder of radius 2 as a loft, run straight on beyond u in [0, 1] and beyond [−0.1, 1].
    /// let quarter = |z: f64| {
    ///     let frame = Frame::new(Vec3::new(0.0, 0.0, z), Vec3::Z, Vec3::X).expect("not parallel");
    ///     let map = SectionMap::Affine { t_start: 0.0, t_end: std::f64::consts::FRAC_PI_2 };
    ///     LoftSection::new(Curve::Circle(Circle::new(frame, 2.0)), map)
    /// };
    /// let loft = LoftSurface::new(vec![quarter(0.0), quarter(1.0)], LoftBlend::new(&[0.0, 1.0]));
    /// let from = |lo: f64| Surface::Loft(Arc::new(loft.straight_beyond(Range::new(lo, 0.8))));
    /// let (a, b) = (from(0.2), from(-0.1));
    /// assert_ne!(a, b);
    /// let range = |lo: f64, hi: f64| Box2::new(Vec2::new(lo, 0.0), Vec2::new(hi, 1.0));
    /// // Over ranges each between its own ends, both are the loft; their offsets by one distance are one map.
    /// assert!(a.equals_within_over(&b, [range(0.2, 0.9), range(-0.1, 0.5)], 1e-6));
    /// let offset = |s: &Surface| Surface::Offset(Arc::new(OffsetSurface::on(s.clone(), 0.5).expect("an offset")));
    /// assert!(offset(&a).equals_within_over(&offset(&b), [range(0.2, 0.9), range(-0.1, 0.5)], 1e-6));
    /// // Beyond u = 0 the first runs on along its rays, the second on its arcs: over a range there they part.
    /// assert!(!a.equals_within_over(&b, [range(-0.1, 0.5), range(-0.1, 0.5)], 1e-6));
    /// ```
    pub fn equals_within_over(&self, other: &Surface, ranges: [Box2; 2], tol: f64) -> bool {
        assert!(
            compare_exact(tol, 0.0, "a tolerance as given, checked as the precondition") != Ordering::Less
                && tol.is_finite(),
            "a comparison of definitions has a finite tolerance that is not negative, got {tol}"
        );
        let [own, theirs] = ranges;
        assert!(
            !own.is_empty() && !theirs.is_empty(),
            "a comparison of definitions over ranges asks ranges that are not empty, got {own:?} and {theirs:?}"
        );
        if self == other {
            return true;
        }
        let along_u = |b: Box2| Range::new(b.min.x, b.max.x);
        match (self, other) {
            (Surface::Straight(s), _) if s.holds(own) => s.base().equals_within_over(other, ranges, tol),
            (_, Surface::Straight(s)) if s.holds(theirs) => self.equals_within_over(s.base(), ranges, tol),
            (Surface::Nurbs(a), Surface::Nurbs(b)) => nurbs_surfaces(a, b, tol) == Coincidence::Same,
            (Surface::Loft(a), Surface::Loft(b)) => a.is_one_map_over(b, [along_u(own), along_u(theirs)]),
            (Surface::Offset(a), Surface::Offset(b)) => {
                same_length(a.distance(), b.distance(), tol) && a.base().equals_within_over(b.base(), ranges, 0.0)
            }
            _ => false,
        }
    }
}

impl Curve {
    /// Whether this curve and `other` are one set of points as unbounded curves, decided from their definitions, by the
    /// rules of [`Surface::coincidence`]: two lines where their directions are parallel (either sense) and the origin
    /// of one lies on the other, two circles where they coincide ([`crate::Circle::coincides`]); a line and a circle or
    /// an ellipse are apart (they differ by a curvature); every other pair is undecided unless the values are equal
    /// (two ellipses, NURBS curves and curves on surfaces have no canonical form here).
    ///
    /// # Parameters
    /// - `other`: the curve to compare with; the question is symmetric.
    /// - `tol`: the distance within which positions and lengths count as one, in model units.
    /// - `size`: called at most once, only where a direction decides; returns the extent over which directions
    ///   count, in model units.
    ///
    /// # Returns
    /// `Same`, `Apart` or `Undecided`.
    ///
    /// # Preconditions
    /// `tol` is not negative and finite; the extent that `size` returns is not negative.
    ///
    /// # Cost
    /// O(1) for analytic curves, the comparison of the values for others. No allocation.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{Coincidence, Curve, Line};
    /// use pm_numerics::Vec3;
    ///
    /// // The y axis from two of its points, once each way: one line. Its parallel through x = 1 is another.
    /// let a = Curve::Line(Line::new(Vec3::new(0.0, -29.2, 0.0), Vec3::Y));
    /// let b = Curve::Line(Line::new(Vec3::new(0.0, 32.3, 0.0), -Vec3::Y));
    /// let c = Curve::Line(Line::new(Vec3::X, Vec3::Y));
    /// assert_eq!(a.coincidence(&b, 1e-6, || 100.0), Coincidence::Same);
    /// assert_eq!(a.coincidence(&c, 1e-6, || 100.0), Coincidence::Apart);
    /// ```
    pub fn coincidence(&self, other: &Curve, tol: f64, size: impl FnOnce() -> f64) -> Coincidence {
        assert!(
            compare_exact(tol, 0.0, "a tolerance as given, checked as the precondition") != Ordering::Less
                && tol.is_finite(),
            "a comparison of definitions has a finite tolerance that is not negative, got {tol}"
        );
        if self == other {
            return Coincidence::Same;
        }
        match (self, other) {
            (Curve::Line(a), Curve::Line(b)) => lines(a, b, tol, || checked(size)),
            (Curve::Circle(a), Curve::Circle(b)) => Coincidence::decided(a.coincides(b, tol)),
            (Curve::Line(_), Curve::Circle(_) | Curve::Ellipse(_))
            | (Curve::Circle(_) | Curve::Ellipse(_), Curve::Line(_)) => Coincidence::Apart,
            (Curve::Line(_) | Curve::Circle(_) | Curve::Ellipse(_) | Curve::Nurbs(_) | Curve::Surface(_), _) => {
                Coincidence::Undecided
            }
        }
    }
}

impl Curve {
    /// Whether `other` is this curve as a map, within `tol`: the same point at every parameter of the range the
    /// curves are used over, as a copy of a curve is that has been through a sketch and back (the sketch holds the
    /// curve in its plane, so a copy of a curve that lies within the tolerance beside the plane is that much beside
    /// the original). Decided from the definitions, per pair of kinds:
    /// - equal values: always.
    /// - two NURBS curves: polynomial, of the same degree, periodicity and knots (to the parameter resolution), whose
    ///   control points lie within `tol` of each other, and whose windings do. The difference of the two maps is the
    ///   curve whose control points are the differences, and the basis functions are not negative and sum to 1, so
    ///   the maps differ by at most `tol` (open) and by at most 2 `tol` over one period (periodic, where a control
    ///   point and its winding both count). A curve with weights, other knots or another degree is not decided: two
    ///   curves of one shape on other knots are not recognised.
    /// - every other pair: never; the values decide as they did before.
    ///
    /// # Parameters
    /// - `other`: the curve to compare with; the question is symmetric.
    /// - `tol`: the distance within which the maps count as one, in model units.
    ///
    /// # Returns
    /// True if the definitions show that the maps agree within the tolerance; false where they differ or where the
    /// definitions do not tell.
    ///
    /// # Preconditions
    /// `tol` is not negative and finite.
    ///
    /// # Cost
    /// O(1) for equal values and for kinds without a rule; O(control points) for two NURBS curves, no allocation.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{Curve, NurbsCurve};
    /// use pm_numerics::Vec3;
    ///
    /// // A cubic Bézier curve and a copy whose second control point lies 1e-7 beside it: one map within 1e-6, two
    /// // within 1e-8.
    /// let curve = |nudge: f64| {
    ///     let points = vec![
    ///         Vec3::ZERO,
    ///         Vec3::new(1.0, 2.0 + nudge, 0.0),
    ///         Vec3::new(2.0, 2.0, 0.0),
    ///         Vec3::new(3.0, 0.0, 0.0),
    ///     ];
    ///     Curve::Nurbs(std::sync::Arc::new(NurbsCurve::bezier(points).expect("regular")))
    /// };
    /// assert!(curve(0.0).equals_within(&curve(1e-7), 1e-6));
    /// assert!(!curve(0.0).equals_within(&curve(1e-7), 1e-8));
    /// ```
    pub fn equals_within(&self, other: &Curve, tol: f64) -> bool {
        assert!(
            compare_exact(tol, 0.0, "a tolerance as given, checked as the precondition") != Ordering::Less
                && tol.is_finite(),
            "a comparison of definitions has a finite tolerance that is not negative, got {tol}"
        );
        if self == other {
            return true;
        }
        match (self, other) {
            (Curve::Nurbs(a), Curve::Nurbs(b)) => nurbs_curves(a, b, tol),
            _ => false,
        }
    }
}

/// Two NURBS curves as one map within the tolerance: both polynomial, of the same degree and periodicity, with as many
/// knots (each pair the same to the parameter resolution) and control points, and the control points of the one within
/// `tol` of the same ones of the other, and so their windings. See [`Curve::equals_within`].
///
/// # Cost
/// O(control points + knots).
fn nurbs_curves(a: &NurbsCurve, b: &NurbsCurve, tol: f64) -> bool {
    let (ka, kb) = (a.knots(), b.knots());
    !a.is_rational()
        && !b.is_rational()
        && ka.degree() == kb.degree()
        && ka.is_periodic() == kb.is_periodic()
        && ka.knots().len() == kb.knots().len()
        && a.points().len() == b.points().len()
        && ka.knots().iter().zip(kb.knots()).all(|(&s, &t)| same_parameter(s, t))
        && a.points().iter().zip(b.points()).all(|(&p, &q)| p.coincides(q, tol))
        && a.winding().coincides(b.winding(), tol)
}

/// The extent of a comparison, with its precondition checked.
fn checked(size: impl FnOnce() -> f64) -> f64 {
    let size = size();
    assert!(
        compare_exact(size, 0.0, "an extent as given, checked as the precondition") != Ordering::Less,
        "a comparison of definitions has an extent that is not negative, got {size}"
    );
    size
}

/// True if `p` lies within `tol` of the line through `origin` along the unit `direction`.
fn on_line(p: Vec3, origin: Vec3, direction: Vec3, tol: f64) -> bool {
    classify((p - origin).perpendicular_to(direction).length(), tol) == Comparison::Within
}

/// True if the lengths `a` and `b` agree within `tol`.
fn same_length(a: f64, b: f64, tol: f64) -> bool {
    classify(a - b, tol) == Comparison::Within
}

/// Two planes: the origin of `b` within the tolerance of `a`, then normals parallel over the extent.
fn planes(a: &Plane, b: &Plane, tol: f64, size: impl FnOnce() -> f64) -> Coincidence {
    let n = a.frame().z();
    Coincidence::decided(
        classify((b.frame().origin() - a.frame().origin()).dot(n), tol) == Comparison::Within
            && n.is_parallel_within(b.frame().z(), size(), tol),
    )
}

/// Two cylinders: one radius and one axis line (the origin of `b` on the axis of `a`, then directions parallel over
/// the extent, either sense).
fn cylinders(a: &Cylinder, b: &Cylinder, tol: f64, size: impl FnOnce() -> f64) -> Coincidence {
    let (fa, fb) = (a.frame(), b.frame());
    Coincidence::decided(
        same_length(a.radius(), b.radius(), tol)
            && on_line(fb.origin(), fa.origin(), fa.z(), tol)
            && fa.z().is_parallel_within(fb.z(), size(), tol),
    )
}

/// Two half cones: one apex, then one axis pointing the same way (towards the opening, +z of each frame, the other
/// half being the other nappe) and one half angle, whose difference turns the generators over the extent.
fn cones(a: &Cone, b: &Cone, tol: f64, size: impl FnOnce() -> f64) -> Coincidence {
    if !a.apex().coincides(b.apex(), tol) {
        return Coincidence::Apart;
    }
    let size = size();
    Coincidence::decided(
        a.frame().z().is_same_direction_within(b.frame().z(), size, tol)
            && classify((a.half_angle() - b.half_angle()) * size, tol) == Comparison::Within,
    )
}

/// Two spheres, each given by its centre and radius: centres on each other, radii equal.
fn spheres((c, r): (Vec3, f64), (d, s): (Vec3, f64), tol: f64) -> Coincidence {
    Coincidence::decided(c.coincides(d, tol) && same_length(r, s, tol))
}

/// Two tori: centres on each other, the same signed major radius and the same minor radius, then axes parallel over
/// the extent in either sense (a torus is symmetric about its equatorial plane).
fn tori(a: &Torus, b: &Torus, tol: f64, size: impl FnOnce() -> f64) -> Coincidence {
    let (fa, fb) = (a.frame(), b.frame());
    Coincidence::decided(
        fa.origin().coincides(fb.origin(), tol)
            && same_length(a.major(), b.major(), tol)
            && same_length(a.minor(), b.minor(), tol)
            && fa.z().is_parallel_within(fb.z(), size(), tol),
    )
}

/// A sphere and a torus: the torus is the sphere of its tube where its major radius is 0 within the tolerance, which
/// moves no point of it by more; otherwise its tube circles an axis that no sphere has.
fn sphere_and_torus(s: &Sphere, t: &Torus, tol: f64) -> Coincidence {
    match classify(t.major(), tol) {
        Comparison::Within => spheres((s.frame().origin(), s.radius()), (t.frame().origin(), t.minor()), tol),
        Comparison::Less | Comparison::Greater => Coincidence::Apart,
    }
}

/// A cone against a cylinder or a plane, whose generators make the angle `angle` (in [0, π/2]) with the axis of the
/// cylinder or with the plane: apart where that angle turns them over the extent by more than the tolerance;
/// undecided within it, where the radius or the height at which they would agree depends on the place.
fn cone_against(angle: f64, tol: f64, size: impl FnOnce() -> f64) -> Coincidence {
    match classify(angle * size(), tol) {
        Comparison::Within => Coincidence::Undecided,
        // The angle is not negative: no generator lies beyond the axis.
        Comparison::Less | Comparison::Greater => Coincidence::Apart,
    }
}

/// Two NURBS surfaces: the same set of points where they are the same map within the tolerance. Both polynomial (not
/// rational) and not periodic, of the same degrees, over the same range of their knots to the parameter resolution;
/// and over every cell of the grid of the knots of both, the control points of their polynomial pieces in Bernstein
/// form ([`NurbsSurface::exact_patch`]) lie within `tol` of each other. The difference of the two maps over a cell
/// has the differences of those points as its Bernstein coefficients and lies in their convex hull, so the points at
/// equal parameters lie within `tol` of each other everywhere. Undecided otherwise, see [`Surface::coincidence`].
///
/// # Cost
/// Five evaluations of each surface first; then per cell of the knots of both the Bernstein form of both pieces and
/// the distances of their control points. Two lists of knots.
fn nurbs_surfaces(a: &NurbsSurface, b: &NurbsSurface, tol: f64) -> Coincidence {
    let degrees = |s: &NurbsSurface| (s.u_knots().degree(), s.v_knots().degree());
    let periodic = |s: &NurbsSurface| s.u_knots().is_periodic() || s.v_knots().is_periodic();
    if a.is_rational() || b.is_rational() || periodic(a) || periodic(b) || degrees(a) != degrees(b) {
        return Coincidence::Undecided;
    }
    let (range, other) = (a.knot_range(), b.knot_range());
    let same_range = same_parameter(range.min.x, other.min.x)
        && same_parameter(range.max.x, other.max.x)
        && same_parameter(range.min.y, other.min.y)
        && same_parameter(range.max.y, other.max.y);
    if !same_range {
        return Coincidence::Undecided;
    }
    // The middle and the corners: most surfaces that are not the same map differ there.
    let places = [
        range.center(),
        range.min,
        range.max,
        Vec2::new(range.min.x, range.max.y),
        Vec2::new(range.max.x, range.min.y),
    ];
    if places
        .iter()
        .any(|uv| !a.eval(uv.x, uv.y).coincides(b.eval(uv.x, uv.y), tol))
    {
        return Coincidence::Undecided;
    }
    // The ends of the cells of both along one direction, ascending, each once.
    let ends = |x: &KnotVector, y: &KnotVector| {
        let mut ends: Vec<f64> = x
            .intervals()
            .chain(y.intervals())
            .flat_map(|(_, from, to)| [from, to])
            .collect();
        ends.sort_by(|p, q| compare_exact(*p, *q, "knots of two surfaces, in their order"));
        ends.dedup_by(|p, q| same_parameter(*p, *q));
        ends
    };
    let (along_u, along_v) = (ends(a.u_knots(), b.u_knots()), ends(a.v_knots(), b.v_knots()));
    let (degree_u, degree_v) = degrees(a);
    for u in along_u.windows(2).filter(|u| !is_sliver(u[0], u[1])) {
        for v in along_v.windows(2).filter(|v| !is_sliver(v[0], v[1])) {
            let cell = Box2::new(Vec2::new(u[0], v[0]), Vec2::new(u[1], v[1]));
            let (Some(piece), Some(twin)) = (a.exact_patch(cell), b.exact_patch(cell)) else {
                return Coincidence::Undecided;
            };
            let same =
                (0..=degree_u).all(|i| (0..=degree_v).all(|j| piece.point(i, j).coincides(twin.point(i, j), tol)));
            if !same {
                return Coincidence::Undecided;
            }
        }
    }
    Coincidence::Same
}

/// Two extrusions: profiles that are one set of points and directions parallel over the extent (either sense, as the
/// surfaces are unbounded along them).
fn extrusions(a: &ExtrusionSurface, b: &ExtrusionSurface, tol: f64, size: impl FnOnce() -> f64) -> Coincidence {
    // The extent once, for the profiles and the directions both.
    let (mut size, mut known) = (Some(size), None);
    let mut extent =
        || *known.get_or_insert_with(|| size.take().expect("the extent is computed once, then kept in `known`")());
    let same = a.profile().coincidence(b.profile(), tol, &mut extent) == Coincidence::Same
        && a.direction().is_parallel_within(b.direction(), extent(), tol);
    if same {
        Coincidence::Same
    } else {
        Coincidence::Undecided
    }
}

/// Two sweeps: equal motions, and profiles that are one set of points.
fn sweeps(a: &SweepSurface, b: &SweepSurface, tol: f64, size: impl FnOnce() -> f64) -> Coincidence {
    let same = a.motion() == b.motion() && a.profile().coincidence(b.profile(), tol, size) == Coincidence::Same;
    if same {
        Coincidence::Same
    } else {
        Coincidence::Undecided
    }
}

/// Two lines: the origin of `b` on `a`, then directions parallel over the extent (either sense).
fn lines(a: &Line, b: &Line, tol: f64, size: impl FnOnce() -> f64) -> Coincidence {
    Coincidence::decided(
        on_line(b.origin(), a.origin(), a.direction(), tol)
            && a.direction().is_parallel_within(b.direction(), size(), tol),
    )
}

#[cfg(test)]
mod tests {
    use std::sync::Arc;

    use pm_numerics::{LINEAR_RESOLUTION, Vec3, sin_cos};

    use super::*;
    use crate::circle::Circle;
    use crate::ellipse::Ellipse;
    use crate::eval::CurveEval;
    use crate::frame::Frame;
    use crate::knots::KnotVector;
    use crate::loft_surface::{LoftBlend, LoftSection, LoftSurface, SectionMap};
    use crate::nurbs_surface::NurbsSurface;
    use crate::offset_surface::OffsetSurface;
    use crate::straight_surface::StraightSurface;
    use crate::sweep_surface::Twist;

    const TOL: f64 = LINEAR_RESOLUTION;
    const SIZE: f64 = 100.0;

    fn frame(origin: Vec3, z: Vec3, x: Vec3) -> Frame {
        Frame::new(origin, z, x).expect("not parallel")
    }

    fn size() -> f64 {
        SIZE
    }

    /// The answer for `a` and `b`, asked both ways round, which must agree.
    fn both(a: &Surface, b: &Surface) -> Coincidence {
        let (ab, ba) = (a.coincidence(b, TOL, size), b.coincidence(a, TOL, size));
        assert_eq!(ab, ba, "the question is symmetric: {a:?} and {b:?}");
        ab
    }

    #[test]
    fn equal_surfaces_are_one_without_an_extent() {
        let s = Surface::Torus(Torus::new(frame(Vec3::ZERO, Vec3::Z, Vec3::X), 5.0, 1.0));
        assert_eq!(
            s.coincidence(&s.clone(), TOL, || panic!("equal values need no extent")),
            Coincidence::Same
        );
    }

    #[test]
    fn two_planes_are_one_where_their_normals_are_parallel_over_the_extent_and_one_origin_lies_on_the_other() {
        let plane = |o: Vec3, z: Vec3, x: Vec3| Surface::Plane(Plane::new(frame(o, z, x)));
        let base = plane(Vec3::ZERO, Vec3::Z, Vec3::X);
        // Another origin in the plane, another x, the normal reversed: one plane.
        let turned = plane(Vec3::new(3.0, -4.0, 0.0), -Vec3::Z, Vec3::Y);
        assert_eq!(both(&base, &turned), Coincidence::Same);
        // Half the tolerance off and tilted by a tenth of it over the extent: one plane.
        let tilt = 0.1 * TOL / SIZE;
        let near = plane(Vec3::new(0.0, 0.0, 0.5 * TOL), Vec3::new(tilt, 0.0, 1.0), Vec3::X);
        assert_eq!(both(&base, &near), Coincidence::Same);
        // Twice the tolerance off, or tilted by ten times it over the extent: two planes.
        let off = plane(Vec3::new(0.0, 0.0, 2.0 * TOL), Vec3::Z, Vec3::X);
        assert_eq!(both(&base, &off), Coincidence::Apart);
        // Apart in position: no direction is asked, and no extent.
        assert_eq!(
            base.coincidence(&off, TOL, || panic!("planes apart need no extent")),
            Coincidence::Apart
        );
        let tilt = 10.0 * TOL / SIZE;
        let tilted = plane(Vec3::ZERO, Vec3::new(tilt, 0.0, 1.0), Vec3::X);
        assert_eq!(both(&base, &tilted), Coincidence::Apart);
    }

    #[test]
    fn two_cylinders_are_one_about_one_axis_line_with_one_radius_whatever_their_frames() {
        let cylinder = |o: Vec3, z: Vec3, x: Vec3, r: f64| Surface::Cylinder(Cylinder::new(frame(o, z, x), r));
        let base = cylinder(Vec3::ZERO, Vec3::Z, Vec3::X, 2.0);
        // Moved along the axis, turned about it and reversed: one cylinder; a radius off by half the tolerance too.
        let moved = cylinder(Vec3::new(0.0, 0.0, 7.0), -Vec3::Z, Vec3::Y, 2.0);
        assert_eq!(both(&base, &moved), Coincidence::Same);
        let wider = cylinder(Vec3::ZERO, Vec3::Z, Vec3::X, 2.0 + 0.5 * TOL);
        assert_eq!(both(&base, &wider), Coincidence::Same);
        // Another radius, a parallel axis, a tilted axis: another cylinder.
        let other = cylinder(Vec3::ZERO, Vec3::Z, Vec3::X, 2.5);
        assert_eq!(both(&base, &other), Coincidence::Apart);
        let beside = cylinder(Vec3::new(2.0 * TOL, 0.0, 0.0), Vec3::Z, Vec3::X, 2.0);
        assert_eq!(both(&base, &beside), Coincidence::Apart);
        let tilted = cylinder(Vec3::ZERO, Vec3::new(0.01, 0.0, 1.0), Vec3::X, 2.0);
        assert_eq!(both(&base, &tilted), Coincidence::Apart);
    }

    #[test]
    fn two_cones_are_one_with_one_apex_one_opening_and_one_half_angle() {
        let alpha = 0.3;
        let cone = |o: Vec3, z: Vec3, r: f64, a: f64| Surface::Cone(Cone::new(frame(o, z, Vec3::X), r, a));
        let base = Cone::new(frame(Vec3::ZERO, Vec3::Z, Vec3::X), 1.0, alpha);
        // Its frame moved up the axis by cot α, where the radius is 2: the same half cone.
        let (sin, cos) = sin_cos(alpha);
        let up = Vec3::Z * (cos / sin);
        let s = Surface::Cone(base);
        assert_eq!(both(&s, &cone(up, Vec3::Z, 2.0, alpha)), Coincidence::Same);
        // The other nappe about the same apex: apart, as is another half angle.
        let down = base.apex() - Vec3::Z * (cos / sin);
        assert_eq!(both(&s, &cone(down, -Vec3::Z, 1.0, alpha)), Coincidence::Apart);
        assert_eq!(
            both(&s, &cone(Vec3::ZERO, Vec3::Z, 1.0, alpha + 0.01)),
            Coincidence::Apart
        );
    }

    #[test]
    fn two_spheres_and_two_tori_are_one_about_one_centre_with_the_same_radii() {
        let sphere = |o: Vec3, r: f64| Surface::Sphere(Sphere::new(frame(o, Vec3::X, Vec3::Y), r));
        let torus =
            |z: Vec3, big: f64, small: f64| Surface::Torus(Torus::new(frame(Vec3::ZERO, z, Vec3::Y), big, small));
        let s = Surface::Sphere(Sphere::new(frame(Vec3::ZERO, Vec3::Z, Vec3::X), 3.0));
        assert_eq!(both(&s, &sphere(Vec3::ZERO, 3.0)), Coincidence::Same);
        assert_eq!(both(&s, &sphere(Vec3::X, 3.0)), Coincidence::Apart);
        assert_eq!(both(&s, &sphere(Vec3::ZERO, 3.1)), Coincidence::Apart);
        let t = Surface::Torus(Torus::new(frame(Vec3::ZERO, Vec3::Z, Vec3::X), 5.0, 1.0));
        // The axis reversed: a torus is symmetric about its equatorial plane.
        assert_eq!(both(&t, &torus(-Vec3::Z, 5.0, 1.0)), Coincidence::Same);
        assert_eq!(both(&t, &torus(Vec3::X, 5.0, 1.0)), Coincidence::Apart);
        assert_eq!(both(&t, &torus(Vec3::Z, 5.0, 1.5)), Coincidence::Apart);
        // The apple and the lemon of one tube are different parts of it.
        let apple = Surface::Torus(Torus::new(frame(Vec3::ZERO, Vec3::Z, Vec3::X), 0.5, 1.0));
        assert_eq!(both(&apple, &torus(Vec3::Z, -0.5, 1.0)), Coincidence::Apart);
        // A spindle whose major radius is within the tolerance of 0 is the sphere of its tube.
        assert_eq!(both(&s, &torus(Vec3::Z, 0.5 * TOL, 3.0)), Coincidence::Same);
        assert_eq!(both(&s, &torus(Vec3::Z, 2.0 * TOL, 3.0)), Coincidence::Apart);
    }

    #[test]
    fn analytic_kinds_that_differ_by_a_curvature_are_apart_and_a_cone_near_a_cylinder_or_a_plane_is_undecided() {
        let z = frame(Vec3::ZERO, Vec3::Z, Vec3::X);
        let plane = Surface::Plane(Plane::new(z));
        let wide = Surface::Cylinder(Cylinder::new(z, 1e9));
        let sphere = Surface::Sphere(Sphere::new(z, 2.0));
        let unscaled =
            |a: &Surface, b: &Surface| a.coincidence(b, TOL, || panic!("kinds apart by a curvature need no extent"));
        assert_eq!(unscaled(&plane, &wide), Coincidence::Apart);
        assert_eq!(unscaled(&sphere, &plane), Coincidence::Apart);
        assert_eq!(unscaled(&wide, &sphere), Coincidence::Apart);
        let cylinder = Surface::Cylinder(Cylinder::new(z, 2.0));
        let steep = Surface::Cone(Cone::new(z, 2.0, 0.1 * TOL / SIZE));
        let flat = Surface::Cone(Cone::new(z, 2.0, std::f64::consts::FRAC_PI_2 - 0.1 * TOL / SIZE));
        let cone = Surface::Cone(Cone::new(z, 2.0, 0.3));
        assert_eq!(both(&cylinder, &steep), Coincidence::Undecided);
        assert_eq!(both(&plane, &flat), Coincidence::Undecided);
        assert_eq!(both(&cylinder, &cone), Coincidence::Apart);
        assert_eq!(both(&plane, &cone), Coincidence::Apart);
    }

    #[test]
    fn two_sweeps_with_one_motion_are_one_where_their_profiles_are_one_line() {
        // The faces of one side of a twisted sweep along x whose profile line was cut into pieces: each piece starts at
        // its own end, and one direction is rounded in its last bit.
        let spine = Curve::Line(Line::new(Vec3::new(-20.0, 0.0, 0.0), -Vec3::X));
        let sweep = |origin: Vec3, direction: Vec3, rate: f64| {
            let profile = Curve::Line(Line::new(origin, direction));
            Surface::Sweep(Arc::new(SweepSurface::new(
                profile,
                spine.clone(),
                -Vec3::Y,
                0.0,
                Twist::Rate(rate),
            )))
        };
        let rate = 0.0267;
        let a = sweep(Vec3::new(-20.0, -32.314, -11.706), Vec3::Y, rate);
        let b = sweep(
            Vec3::new(-20.0, -29.179, -11.706),
            Vec3::new(0.0, 0.9999999999999999, 0.0),
            rate,
        );
        assert_eq!(both(&a, &b), Coincidence::Same);
        // The profile of the other side: another line, which the motion may still carry onto the first elsewhere.
        let across = sweep(Vec3::new(-20.0, 32.314, 11.706), -Vec3::Y, rate);
        assert_eq!(both(&a, &across), Coincidence::Undecided);
        // Another twist: another motion, undecided.
        let faster = sweep(Vec3::new(-20.0, -32.314, -11.706), Vec3::Y, 0.03);
        assert_eq!(both(&a, &faster), Coincidence::Undecided);
    }

    #[test]
    fn two_extrusions_are_one_where_their_directions_are_parallel_and_their_profiles_one_set() {
        let circle = |o: Vec3| Curve::Circle(Circle::new(frame(o, Vec3::Z, Vec3::X), 2.0));
        let extrusion = |profile: Curve, d: Vec3| Surface::Extrusion(Arc::new(ExtrusionSurface::new(profile, d)));
        let a = extrusion(circle(Vec3::ZERO), Vec3::Z);
        assert_eq!(both(&a, &extrusion(circle(Vec3::ZERO), -Vec3::Z)), Coincidence::Same);
        // The profile moved along the direction sweeps the same surface, but the profiles differ: undecided.
        assert_eq!(both(&a, &extrusion(circle(Vec3::Z), Vec3::Z)), Coincidence::Undecided);
    }

    #[test]
    fn procedural_kinds_without_a_canonical_form_are_undecided_unless_equal() {
        let knots = || Arc::new(KnotVector::new(1, vec![0.0, 0.0, 1.0, 1.0], false).expect("clamped"));
        let patch = |z: f64| {
            let points = vec![
                Vec3::new(0.0, 0.0, z),
                Vec3::new(0.0, 1.0, z),
                Vec3::new(1.0, 0.0, z),
                Vec3::new(1.0, 1.0, z),
            ];
            Surface::Nurbs(Arc::new(
                NurbsSurface::new(knots(), knots(), points, Vec::new()).expect("a flat patch"),
            ))
        };
        assert_eq!(both(&patch(0.0), &patch(0.0)), Coincidence::Same);
        assert_eq!(both(&patch(0.0), &patch(1.0)), Coincidence::Undecided);
        let plane = Surface::Plane(Plane::new(frame(Vec3::ZERO, Vec3::Z, Vec3::X)));
        assert_eq!(both(&patch(0.0), &plane), Coincidence::Undecided);
    }

    #[test]
    fn two_nurbs_surfaces_are_one_where_they_are_the_same_map_within_the_tolerance() {
        // The graph of a cubic over [−5, 5]², lifted, as a bicubic surface over the given breaks: exact for every
        // choice of them, so two choices give one map on different knots.
        let cubic = |x: f64, y: f64| 0.004 * (x * x * x - 3.0 * x * y * y) + 0.008 * y * y;
        let graph = |f: &dyn Fn(f64, f64) -> f64, breaks: Vec<f64>| {
            let (s, _) = NurbsSurface::fit(breaks.clone(), breaks, [false; 2], |x, y| Ok(Vec3::new(x, y, f(x, y))))
                .expect("a smooth graph");
            Surface::Nurbs(Arc::new(s))
        };
        let coarse = graph(&cubic, vec![-5.0, 0.0, 5.0]);
        let fine = |lift: f64| graph(&|x, y| cubic(x, y) + lift, vec![-5.0, -2.5, 0.0, 1.0, 5.0]);
        assert_eq!(both(&coarse, &fine(0.0)), Coincidence::Same);
        assert_eq!(both(&coarse, &fine(0.9 * TOL)), Coincidence::Same);
        assert_eq!(both(&coarse, &fine(-0.9 * TOL)), Coincidence::Same);
        // Farther apart than the tolerance at equal parameters: not the same map, and whether the sets lie on each
        // other along their tangents the definitions do not tell.
        assert_eq!(both(&coarse, &fine(1.5 * TOL)), Coincidence::Undecided);
        // Another map that agrees with the first at the corners and the middle of the range, where the surfaces are
        // compared first: the pieces differ.
        let bulged = graph(
            &|x, y| cubic(x, y) + 1e-6 * x * (x * x - 25.0) * (y * y - 25.0),
            vec![-5.0, -2.5, 0.0, 1.0, 5.0],
        );
        assert_eq!(both(&coarse, &bulged), Coincidence::Undecided);
        // Another range of the knots, other degrees, or weights: no comparison of the maps.
        let longer = graph(&cubic, vec![-5.0, 0.0, 6.0]);
        assert_eq!(both(&coarse, &longer), Coincidence::Undecided);
        let knots = || Arc::new(KnotVector::new(1, vec![-5.0, -5.0, 5.0, 5.0], false).expect("clamped"));
        let corners = vec![
            Vec3::new(-5.0, -5.0, 0.0),
            Vec3::new(-5.0, 5.0, 0.0),
            Vec3::new(5.0, -5.0, 0.0),
            Vec3::new(5.0, 5.0, 0.0),
        ];
        let flat = |weights: Vec<f64>| {
            Surface::Nurbs(Arc::new(
                NurbsSurface::new(knots(), knots(), corners.clone(), weights).expect("a flat patch"),
            ))
        };
        assert_eq!(
            both(&graph(&|_, _| 0.0, vec![-5.0, 5.0]), &flat(Vec::new())),
            Coincidence::Undecided
        );
        assert_eq!(
            both(&flat(vec![1.0, 2.0, 2.0, 1.0]), &flat(vec![1.0, 3.0, 3.0, 1.0])),
            Coincidence::Undecided
        );
        // The same bilinear patch built twice with other values of its knots is one map on other parameters: equal
        // ranges are asked first.
        assert_eq!(both(&flat(Vec::new()), &flat(Vec::new())), Coincidence::Same);
    }

    /// The cubic Bézier curve through four control points of which the second is lifted by `nudge`.
    fn bezier(nudge: f64) -> Curve {
        let points = vec![
            Vec3::ZERO,
            Vec3::new(1.0, 2.0 + nudge, 0.0),
            Vec3::new(2.0, 2.0, 0.0),
            Vec3::new(3.0, 0.0, 0.0),
        ];
        Curve::Nurbs(Arc::new(NurbsCurve::bezier(points).expect("regular")))
    }

    #[test]
    fn two_nurbs_curves_are_one_map_where_their_control_points_agree_within_the_tolerance() {
        let base = bezier(0.0);
        let near = bezier(0.9 * TOL);
        // Symmetric, and the same as the general case it bounds: the points at equal parameters.
        assert!(base.equals_within(&near, TOL) && near.equals_within(&base, TOL));
        for i in 0..=100 {
            let t = f64::from(i) / 100.0;
            assert!(base.eval(t).dist(near.eval(t)) <= TOL, "at {t}");
        }
        assert!(!base.equals_within(&bezier(1.5 * TOL), TOL));
        assert!(!bezier(1.5 * TOL).equals_within(&base, TOL));
        // A tolerance of zero is equal values.
        assert!(base.equals_within(&bezier(0.0), 0.0));
        assert!(!base.equals_within(&near, 0.0));
    }

    #[test]
    fn two_nurbs_curves_on_other_knots_with_weights_or_of_other_kinds_are_not_one_map() {
        let base = bezier(0.0);
        // Another degree, and the same shape on a knot vector with an inner knot: the knots decide, not the shape.
        let quadratic = Curve::Nurbs(Arc::new(
            NurbsCurve::bezier(vec![Vec3::ZERO, Vec3::new(1.5, 3.0, 0.0), Vec3::new(3.0, 0.0, 0.0)]).expect("regular"),
        ));
        assert!(!base.equals_within(&quadratic, TOL));
        let clamped = |inner: f64| {
            let knots =
                KnotVector::new(3, vec![0.0, 0.0, 0.0, 0.0, inner, 1.0, 1.0, 1.0, 1.0], false).expect("clamped");
            let points = vec![
                Vec3::ZERO,
                Vec3::new(0.25, 1.0, 0.0),
                Vec3::new(0.5, 0.0, 0.0),
                Vec3::new(0.75, 1.0, 0.0),
                Vec3::X,
            ];
            Curve::Nurbs(Arc::new(
                NurbsCurve::new(Arc::new(knots), points, Vec::new()).expect("regular"),
            ))
        };
        assert!(clamped(0.5).equals_within(&clamped(0.5), TOL));
        assert!(!clamped(0.5).equals_within(&clamped(0.5 + 1e-3), TOL));
        // Weights: equal values only.
        let rational = |nudge: f64| {
            let knots = Arc::new(KnotVector::new(2, vec![0.0, 0.0, 0.0, 1.0, 1.0, 1.0], false).expect("clamped"));
            let points = vec![Vec3::ZERO, Vec3::new(1.0, 1.0 + nudge, 0.0), Vec3::new(2.0, 0.0, 0.0)];
            Curve::Nurbs(Arc::new(
                NurbsCurve::new(knots, points, vec![1.0, 0.5, 1.0]).expect("an arc"),
            ))
        };
        assert!(rational(0.0).equals_within(&rational(0.0), TOL));
        assert!(!rational(0.0).equals_within(&rational(0.1 * TOL), TOL));
        // Another kind: the values decide.
        let line = |origin: Vec3| Curve::Line(Line::new(origin, Vec3::X));
        assert!(line(Vec3::ZERO).equals_within(&line(Vec3::ZERO), TOL));
        assert!(!line(Vec3::ZERO).equals_within(&line(Vec3::new(0.0, 0.1 * TOL, 0.0)), TOL));
        assert!(!line(Vec3::ZERO).equals_within(&base, TOL));
    }

    #[test]
    fn two_periodic_nurbs_curves_are_one_map_where_their_control_points_and_windings_agree() {
        // A closed cubic through six control points about a hexagon, and a helix-like one that rises by `rise` per
        // period.
        let hexagon = |nudge: f64, rise: f64| {
            let points: Vec<Vec3> = (0..6)
                .map(|i| {
                    let (s, c) = sin_cos(f64::from(i) * std::f64::consts::FRAC_PI_3);
                    Vec3::new(c, s + if i == 0 { nudge } else { 0.0 }, 0.0)
                })
                .collect();
            let knots = Arc::new(KnotVector::new(3, (0..7).map(f64::from).collect(), true).expect("periodic"));
            Curve::Nurbs(Arc::new(
                NurbsCurve::wound(knots, points, Vec::new(), Vec3::new(0.0, 0.0, rise)).expect("regular"),
            ))
        };
        let base = hexagon(0.0, 0.0);
        assert!(base.equals_within(&hexagon(0.9 * TOL, 0.0), TOL));
        assert!(!base.equals_within(&hexagon(1.5 * TOL, 0.0), TOL));
        assert!(hexagon(0.0, 1.0).equals_within(&hexagon(0.0, 1.0 + 0.9 * TOL), TOL));
        assert!(!hexagon(0.0, 1.0).equals_within(&hexagon(0.0, 1.0 + 1.5 * TOL), TOL));
        // A periodic curve is no open one, whatever its control points.
        assert!(!base.equals_within(&bezier(0.0), TOL));
    }

    #[test]
    fn two_curves_are_one_line_or_one_circle_and_a_line_is_no_circle() {
        let line = |o: Vec3, d: Vec3| Curve::Line(Line::new(o, d));
        let circle = |o: Vec3, r: f64| Curve::Circle(Circle::new(frame(o, Vec3::Z, Vec3::X), r));
        let curves = |a: &Curve, b: &Curve| {
            let (ab, ba) = (a.coincidence(b, TOL, size), b.coincidence(a, TOL, size));
            assert_eq!(ab, ba, "the question is symmetric: {a:?} and {b:?}");
            ab
        };
        let x = line(Vec3::ZERO, Vec3::X);
        assert_eq!(curves(&x, &line(Vec3::new(5.0, 0.0, 0.0), -Vec3::X)), Coincidence::Same);
        assert_eq!(curves(&x, &line(Vec3::Y, Vec3::X)), Coincidence::Apart);
        let c = circle(Vec3::ZERO, 2.0);
        assert_eq!(curves(&c, &circle(Vec3::ZERO, 2.0 + 0.5 * TOL)), Coincidence::Same);
        assert_eq!(curves(&c, &circle(Vec3::Z, 2.0)), Coincidence::Apart);
        assert_eq!(curves(&x, &circle(Vec3::ZERO, 1e9)), Coincidence::Apart);
        let ellipse = |major: f64| Curve::Ellipse(Ellipse::new(frame(Vec3::ZERO, Vec3::Z, Vec3::X), major, 1.0));
        assert_eq!(curves(&ellipse(2.0), &ellipse(3.0)), Coincidence::Undecided);
        assert_eq!(curves(&ellipse(2.0), &c), Coincidence::Undecided);
    }

    /// A box of parameters [u0, u1] × [v0, v1].
    fn uv(u: (f64, f64), v: (f64, f64)) -> Box2 {
        Box2::new(Vec2::new(u.0, v.0), Vec2::new(u.1, v.1))
    }

    /// Whether `a` over `own` and `b` over `theirs` are one map, asked both ways round, which must agree.
    fn one_map(a: &Surface, b: &Surface, own: Box2, theirs: Box2) -> bool {
        let (ab, ba) = (
            a.equals_within_over(b, [own, theirs], TOL),
            b.equals_within_over(a, [theirs, own], TOL),
        );
        assert_eq!(
            ab, ba,
            "the question is symmetric: {a:?} over {own:?} and {b:?} over {theirs:?}"
        );
        ab
    }

    /// The offset of `base` by `distance`.
    fn offset(base: &Surface, distance: f64) -> Surface {
        Surface::Offset(Arc::new(
            OffsetSurface::on(base.clone(), distance).expect("the base carries an offset"),
        ))
    }

    /// A bicubic patch over [0, 4]² on the parameters [0, 1]², bumped by `height` at the inner control points.
    fn bumped_patch(height: f64) -> Surface {
        let knots =
            || Arc::new(KnotVector::new(3, vec![0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0], false).expect("knots"));
        let inner = |i: usize| (1..3).contains(&i);
        let points = (0..4)
            .flat_map(|i| (0..4).map(move |j| (i, j)))
            .map(|(i, j)| {
                let z = if inner(i) && inner(j) { height } else { 0.0 };
                Vec3::new(4.0 * i as f64 / 3.0, 4.0 * j as f64 / 3.0, z)
            })
            .collect();
        Surface::Nurbs(Arc::new(
            NurbsSurface::new(knots(), knots(), points, Vec::new()).expect("a patch"),
        ))
    }

    /// A loft through quarters of circles of radius 2 about z at the heights 0 and 1, run straight on in u beyond
    /// [`lo`, 1] (its range in u is [0, 1]).
    fn quarter_loft(lo: f64) -> Surface {
        let quarter = |z: f64| {
            let map = SectionMap::Affine {
                t_start: 0.0,
                t_end: std::f64::consts::FRAC_PI_2,
            };
            LoftSection::new(
                Curve::Circle(Circle::new(frame(Vec3::new(0.0, 0.0, z), Vec3::Z, Vec3::X), 2.0)),
                map,
            )
        };
        let loft = LoftSurface::new(vec![quarter(0.0), quarter(1.0)], LoftBlend::new(&[0.0, 1.0]));
        Surface::Loft(Arc::new(loft.straight_beyond(Range::new(lo, 1.0))))
    }

    #[test]
    fn equal_surfaces_of_any_kind_are_one_map_over_any_ranges_and_other_kinds_without_a_rule_are_not() {
        // A circle of radius 2 about z, starting along `x`, extruded along z.
        let extrusion = |x: Vec3| {
            Surface::Extrusion(Arc::new(ExtrusionSurface::new(
                Curve::Circle(Circle::new(frame(Vec3::ZERO, Vec3::Z, x), 2.0)),
                Vec3::Z,
            )))
        };
        let (a, b) = (extrusion(Vec3::X), extrusion(Vec3::X));
        assert!(one_map(&a, &b, uv((0.0, 1.0), (0.0, 1.0)), uv((5.0, 6.0), (-3.0, 7.0))));
        // The same points on other parameters: no rule compares extrusions as maps.
        let unit = uv((0.0, 1.0), (0.0, 1.0));
        assert!(!one_map(&a, &extrusion(Vec3::Y), unit, unit));
        // A plane and a patch that lies in it are one set of points, not one map by their definitions.
        let plane = Surface::Plane(Plane::new(frame(Vec3::ZERO, Vec3::Z, Vec3::X)));
        assert!(!one_map(&plane, &bumped_patch(0.0), unit, unit));
    }

    #[test]
    fn two_nurbs_surfaces_are_one_map_over_any_ranges_where_they_are_the_same_map_within_the_tolerance() {
        let unit = uv((0.0, 1.0), (0.0, 1.0));
        let half = uv((0.0, 0.5), (0.0, 1.0));
        assert!(one_map(&bumped_patch(0.5), &bumped_patch(0.5 + 0.5 * TOL), unit, half));
        assert!(!one_map(&bumped_patch(0.5), &bumped_patch(0.5 + 2.0 * TOL), unit, half));
    }

    #[test]
    fn two_continuations_of_one_loft_are_one_map_over_ranges_inside_those_they_continue_from() {
        let (a, b) = (quarter_loft(0.0), quarter_loft(-0.1));
        assert_ne!(
            a, b,
            "the second continues the loft from u = −0.1, the first from u = 0"
        );
        // Each over a range between the ends from which it runs straight on: the loft, also where the range of one
        // reaches beyond the ends of the other.
        assert!(one_map(&a, &b, uv((0.0, 0.6), (0.0, 1.0)), uv((-0.1, 1.0), (0.0, 1.0))));
        // The first over a range that reaches beyond u = 0: along its rays there, where the second follows its arcs.
        assert!(!one_map(
            &a,
            &b,
            uv((-0.1, 0.6), (0.0, 1.0)),
            uv((-0.1, 1.0), (0.0, 1.0))
        ));
        // Lofts through other sections are other maps.
        let other = |lo: f64| match quarter_loft(lo) {
            Surface::Loft(loft) => {
                let sections: Vec<_> = loft.sections().iter().rev().cloned().collect();
                Surface::Loft(Arc::new(LoftSurface::new(sections, LoftBlend::new(&[0.0, 1.0]))))
            }
            _ => unreachable!("a loft"),
        };
        assert!(!one_map(
            &a,
            &other(0.0),
            uv((0.0, 0.6), (0.0, 1.0)),
            uv((0.0, 0.6), (0.0, 1.0))
        ));
    }

    #[test]
    fn a_straight_surface_over_a_range_inside_its_box_is_its_base_and_beyond_it_is_not() {
        let patch = bumped_patch(0.5);
        let over = uv((0.25, 0.75), (0.25, 0.75));
        let straight = Surface::Straight(Arc::new(
            StraightSurface::beside(patch.clone(), over).expect("a patch runs on"),
        ));
        assert!(one_map(
            &straight,
            &patch,
            uv((0.4, 0.6), (0.4, 0.6)),
            uv((0.0, 1.0), (0.0, 1.0))
        ));
        assert!(!one_map(
            &straight,
            &patch,
            uv((0.5, 1.5), (0.4, 0.6)),
            uv((0.0, 1.0), (0.0, 1.0))
        ));
    }

    #[test]
    fn two_offsets_are_one_map_by_distances_within_the_tolerance_of_bases_that_are_one_map_exactly() {
        let unit = uv((0.0, 1.0), (0.0, 1.0));
        let patch = bumped_patch(0.5);
        assert!(one_map(
            &offset(&patch, 1.2),
            &offset(&patch, 1.2 + 0.5 * TOL),
            unit,
            unit
        ));
        assert!(!one_map(
            &offset(&patch, 1.2),
            &offset(&patch, 1.2 + 2.0 * TOL),
            unit,
            unit
        ));
        assert!(!one_map(&offset(&patch, 1.2), &offset(&patch, -1.2), unit, unit));
        // Bases one map only within the tolerance: their normals may part by more than it does.
        let near = bumped_patch(0.5 + 0.5 * TOL);
        assert!(!one_map(&offset(&patch, 1.2), &offset(&near, 1.2), unit, unit));
        // Offsets of two continuations of one loft, each over a range it does not continue the loft beyond.
        let (a, b) = (offset(&quarter_loft(0.0), 1.2), offset(&quarter_loft(-0.1), 1.2));
        assert!(one_map(&a, &b, uv((0.0, 0.6), (0.0, 1.0)), uv((-0.1, 1.0), (0.0, 1.0))));
        assert!(!one_map(
            &a,
            &b,
            uv((-0.1, 0.6), (0.0, 1.0)),
            uv((-0.1, 1.0), (0.0, 1.0))
        ));
        // An offset is no map of its base.
        assert!(!one_map(&offset(&patch, 1.2), &patch, unit, unit));
    }

    #[test]
    #[should_panic(expected = "not empty")]
    fn an_empty_range_for_one_map_is_a_bug() {
        let unit = uv((0.0, 1.0), (0.0, 1.0));
        let nothing = unit.intersection(&uv((2.0, 3.0), (0.0, 1.0)));
        let _ = bumped_patch(0.0).equals_within_over(&bumped_patch(0.0), [unit, nothing], TOL);
    }

    #[test]
    #[should_panic(expected = "not negative")]
    fn a_negative_tolerance_for_one_map_is_a_bug() {
        let unit = uv((0.0, 1.0), (0.0, 1.0));
        let _ = bumped_patch(0.0).equals_within_over(&bumped_patch(1.0), [unit, unit], -TOL);
    }

    #[test]
    #[should_panic(expected = "not negative")]
    fn a_negative_tolerance_is_a_bug() {
        let plane = |z: f64| Surface::Plane(Plane::new(frame(Vec3::new(0.0, 0.0, z), Vec3::Z, Vec3::X)));
        let _ = plane(0.0).coincidence(&plane(1.0), -TOL, size);
    }
}
