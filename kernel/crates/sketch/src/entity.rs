//! Points and entities of a sketch.
//!
//! The entity classes carry the suffix `Entity` because they are solver objects that refer to points, not the
//! immutable curves of the geometry (`Line`, `Circle`) into which they are translated for regions and profiles.
//! Different things have different names.

use std::cmp::Ordering;
use std::convert::Infallible;
use std::sync::Arc;

use pm_geometry::{CubicEnds, Curve, CurveEval, KnotVector, NurbsError, greville_abscissae};
use pm_naming::{Name, Token};
use pm_numerics::{
    CONSTRAINT_RESOLUTION, Comparison, LINEAR_RESOLUTION, SolveError, Transform, Vec3, classify, compare_exact,
    equal_exact, smaller_exact,
};

use crate::curve::beyond_resolution;
use crate::curve_on_faces::CurveOnFaces;
use crate::id::{DerivationId, EntityId, SketchPointId};
use crate::pattern::InstanceOf;
use crate::quantity::{Axis, apex_weight, cross_over_length, foot_fraction, on_conic};
use crate::text::TextEntity;

/// The copy of a point or an entity of a Surface Sketch on another turn: the original moved by Rᵗᵘʳⁿ, R the motion by
/// which the flat of the sketch goes around its Faces (see [`crate::Sketch::turn_motion`]).
///
/// # Cost
/// 8 bytes, `Copy`.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct TurnCopy<T> {
    /// The original: a point or an entity that is no copy itself.
    pub of: T,
    /// The turn of the copy, counted from the original: never 0.
    pub turn: i32,
}

/// A point of a sketch: its own object with coordinates. Entities refer to points instead of storing coordinates.
///
/// Invariant: in a planar sketch `position.z` is exactly 0. Established by the sketch, which writes no other z there. A
/// point of derivations lies where they put it; a copy lies at its original moved by Rᵗᵘʳⁿ, and an instance at its
/// original moved by the motion of its instance. At most one of the three is set.
///
/// # Cost
/// 80 bytes, and an ID per derivation on the heap.
#[derive(Clone, Debug, PartialEq)]
pub struct SketchPoint {
    /// Sketch 1 / Point 7, given when the point is created.
    pub name: Name,
    /// The solved coordinates in the coordinate system of the sketch.
    pub position: Vec3,
    /// The derivations the point belongs to, if it is taken from outside the sketch, in the order in which they took
    /// it: the solver holds it where they put it. Several where what they take shares it, e.g. a vertex and an edge
    /// that ends there; it goes with the last of them. Empty for a point of the sketch itself.
    pub derivations: Vec<DerivationId>,
    /// Whether the one derivation of the point is an offset of entities of this sketch
    /// ([`crate::Derivation::own`]): the point goes with them in every solve, and nothing outside holds it.
    pub follows: bool,
    /// The point this one is the copy of on another turn of a Surface Sketch; none for every other point.
    pub copy: Option<TurnCopy<SketchPointId>>,
    /// The point this one repeats in an instance of a pattern; none for every other point.
    pub instance: Option<InstanceOf<SketchPointId>>,
}

impl SketchPoint {
    /// Whether the point belongs to a derivation, one from outside the sketch or an offset of its own entities: it is
    /// where these put it, and no edit moves it on its own.
    ///
    /// # Cost
    /// O(1).
    pub fn is_derived(&self) -> bool {
        !self.derivations.is_empty()
    }

    /// Whether the point is taken from outside the sketch: a derivation yields it, and none of the sketch's own
    /// entities.
    pub fn is_taken(&self) -> bool {
        !self.derivations.is_empty() && !self.follows
    }
}

/// An entity of a sketch.
///
/// Invariant: the points of `geometry` are points of the sketch, and those that must differ for the kind differ
/// (the two ends of a line; centre, start, mid and end of an arc). Established by the editing methods of the sketch.
#[derive(Clone, Debug, PartialEq)]
pub struct Entity {
    /// Given when the entity is created, e.g. Sketch 1 / Line 4.
    pub name: Name,
    /// The kind and the points.
    pub geometry: EntityGeometry<SketchPointId>,
    /// Construction geometry: solved like everything else, but part of no region. An entity of derivations is
    /// construction geometry if what each of them yields is.
    pub construction: bool,
    /// The derivations the entity belongs to, if it is taken from outside the sketch, in the order in which they took
    /// it: its points and its radius are held where they put them. Several where they take the same object, e.g. an
    /// edge alone and with the face it bounds; it goes with the last of them. Empty for an entity of the sketch itself.
    pub derivations: Vec<DerivationId>,
    /// Whether the one derivation of the entity is an offset of entities of this sketch
    /// ([`crate::Derivation::own`]): it goes with them in every solve, and nothing outside holds it.
    pub follows: bool,
    /// The entity this one is the copy of on another turn of a Surface Sketch; none for every other entity. A copy has
    /// the kind of its original, the copies of its points on its turn and, for a circle, its radius; it is
    /// construction and no geometry of its own, only what relations name.
    pub copy: Option<TurnCopy<EntityId>>,
    /// The entity this one repeats in an instance of a pattern; none for every other entity. It has the kind of its
    /// seed, the images of its points and, for a circle, its radius.
    pub instance: Option<InstanceOf<EntityId>>,
}

impl Entity {
    /// Whether the entity belongs to a derivation, one from outside the sketch or an offset of its own entities: it has
    /// the shape these give it, and an edit that gives it another one makes it the user's first.
    ///
    /// # Cost
    /// O(1).
    pub fn is_derived(&self) -> bool {
        !self.derivations.is_empty()
    }

    /// Whether the entity is taken from outside the sketch: a derivation yields it, and none of the sketch's own
    /// entities.
    pub fn is_taken(&self) -> bool {
        !self.derivations.is_empty() && !self.follows
    }
}

/// The kind of an entity with its points. `P` refers to a point: inside the sketch a [`SketchPointId`], at the
/// interface a [`Name`] or a reference into a batch of edits.
///
#[derive(Clone, Debug, PartialEq)]
pub enum EntityGeometry<P> {
    /// A single point that means something on its own, e.g. the centre of a hole.
    Point(PointEntity<P>),
    /// A line segment.
    Line(LineEntity<P>),
    /// A full circle.
    Circle(CircleEntity<P>),
    /// A circular arc.
    Arc(ArcEntity<P>),
    /// A full ellipse.
    Ellipse(EllipseEntity<P>),
    /// An arc of an ellipse.
    EllipticalArc(EllipticalArcEntity<P>),
    /// An arc of a conic by its end tangents and its shoulder.
    Conic(ConicEntity<P>),
    /// A spline through fit points.
    InterpolatingSpline(InterpolatingSplineEntity<P>),
    /// A spline by control points.
    ControlPointSpline(ControlPointSplineEntity<P>),
    /// A text set in a font: its curves are the strokes of its outline.
    Text(TextEntity<P>),
    /// A curve taken from outside the sketch as it is, which its points do not define.
    FixedCurve(FixedCurveEntity<P>),
    /// A plane of a spatial sketch, which points and lines are put on: one of the planes of its frame, or one taken
    /// from outside it.
    FixedPlane(FixedPlaneEntity),
}

/// A plane of a spatial sketch: the plane through `origin` across `normal`, in the coordinates of the sketch. It has no
/// points and no curve; the solver has no unknowns of it, and a point or a line is put on it by a constraint.
///
/// Invariant: `normal` is a unit vector and `origin` is finite; the sketch is spatial; it is one of the planes of the
/// frame of the sketch (x = 0, y = 0, z = 0, [`crate::Sketch::frame_plane`]) or belongs to a derivation (the plane of a
/// construction plane or a planar face). Established by the sketch, which makes the planes of its frame with itself, and
/// by the derivation that yields it.
///
/// # Cost
/// 48 bytes inline.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct FixedPlaneEntity {
    /// A point of the plane.
    pub origin: Vec3,
    /// Its unit normal.
    pub normal: Vec3,
}

/// A curve taken from outside the sketch as it is: the curve of its source over a range, in the coordinates of the
/// sketch, with the points at its ends (none for a closed curve). Its points do not define it, so the solver has no
/// unknowns and no equations of it; the ends are points of its derivation, held where it puts them. In a Surface
/// Sketch, a curve converted from a Curve on its Faces keeps that Curve, which is its image on the Faces
/// ([`CurveOnFaces`]).
///
/// Invariant: it belongs to a derivation; its curve is a line, a circle, an ellipse or a NURBS curve, no curve on a
/// surface (which the derivation fits); its range ascends; its ends lie at the ends of the curve over the range;
/// without ends, the range is the period of the curve, which goes on over its start wherever it is cut;
/// `on_faces`, where present, is kept for this curve over this range, and only a fixed curve of a Surface Sketch (and
/// its copies on other turns) has one. Established by the derivation that yields it (Convert of a curve for which the
/// sketch has no entity built from points, the boundary of a Surface Sketch or an offset of a fixed Curve).
///
/// # Cost
/// 48 bytes inline, the curve and the Curve on the Faces, shared.
#[derive(Clone, Debug, PartialEq)]
pub struct FixedCurveEntity<P> {
    /// The curve, in the coordinates of the sketch.
    pub curve: Arc<Curve>,
    /// The start of the range of its parameter.
    pub t0: f64,
    /// The end of the range of its parameter.
    pub t1: f64,
    /// The points at its start and its end, one point twice where it ends where it starts, with a corner there or
    /// without; none if the curve is closed over the range.
    pub ends: Option<[P; 2]>,
    /// The Curve on the Faces of a Surface Sketch the curve was converted from, its image there; none for a curve that
    /// lies in a plane or in space, or that no Curve on the Faces gives.
    pub on_faces: Option<Arc<CurveOnFaces>>,
}

/// The share of the length of a curve at which its middle lies: the middle halves the length.
pub const MIDDLE_SHARE: f64 = 0.5;

impl<P> FixedCurveEntity<P> {
    /// The parameter of the middle of the curve: where it halves its length over its range. The length does not
    /// depend on how the curve is parametrized, so the middle is the same place for every curve of the same shape.
    ///
    /// # Returns
    /// The parameter, in the range of the entity: exact on a line and a circle, otherwise found to the linear
    /// resolution along the curve.
    ///
    /// # Errors
    /// [`SolveError::NotConverged`] if the length of the curve does not converge ([`Curve::at_length_share`]).
    ///
    /// # Cost
    /// O(1) on a line and a circle; otherwise a few lengths of the curve, one per step of a root search.
    ///
    /// # Examples
    /// ```
    /// use std::sync::Arc;
    ///
    /// use pm_geometry::{Circle, Curve, Frame};
    /// use pm_numerics::Vec3;
    /// use pm_sketch::FixedCurveEntity;
    ///
    /// // A quarter of a circle of radius 2: its middle lies at half its angle.
    /// let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
    /// let quarter: FixedCurveEntity<u32> = FixedCurveEntity {
    ///     curve: Arc::new(Curve::Circle(Circle::new(frame, 2.0))),
    ///     t0: 0.0,
    ///     t1: std::f64::consts::FRAC_PI_2,
    ///     ends: Some([1, 2]),
    ///     on_faces: None,
    /// };
    /// let middle = quarter.middle().expect("a circle has its length in closed form");
    /// assert!((middle - std::f64::consts::FRAC_PI_4).abs() < 1e-15);
    /// ```
    pub fn middle(&self) -> Result<f64, SolveError> {
        self.curve.at_length_share(self.t0, self.t1, MIDDLE_SHARE)
    }

    /// The curve moved by the similarity `t`, over the same part of it: its range follows the parameter where that is
    /// a length. It keeps its ends, which whoever moves it puts where `t` takes them, and the Curve on the Faces it was
    /// converted from, kept for it over its new range.
    ///
    /// # Cost
    /// The image of the curve and a clone of the Curve on the Faces.
    pub(crate) fn moved(&self, t: &Transform) -> FixedCurveEntity<P>
    where
        P: Clone,
    {
        let factor = self.curve.parameter_factor(t);
        let curve = self.curve.similar(t);
        FixedCurveEntity {
            curve: Arc::new(curve.expect("a fixed curve is no curve on a surface, the only one without an image")),
            t0: self.t0 * factor,
            t1: self.t1 * factor,
            ends: self.ends.clone(),
            on_faces: self
                .on_faces
                .as_ref()
                .map(|kept| Arc::new(kept.reparametrized(1.0 / factor, 0.0))),
        }
    }
}

/// A single point that means something on its own. Points that are only ends or centres of other entities need no
/// point entity.
#[derive(Clone, Debug, PartialEq)]
pub struct PointEntity<P> {
    /// The point.
    pub point: P,
}

/// A line segment from `start` to `end`.
#[derive(Clone, Debug, PartialEq)]
pub struct LineEntity<P> {
    /// The start point.
    pub start: P,
    /// The end point.
    pub end: P,
}

/// A full circle around `center` in the plane of the sketch. Its radius is an unknown of the solver.
#[derive(Clone, Debug, PartialEq)]
pub struct CircleEntity<P> {
    /// The centre point.
    pub center: P,
    /// The solved radius in mm.
    pub radius: f64,
}

/// A circular arc from `start` over `mid` to `end` around `center`.
///
/// The solver keeps `start`, `mid` and `end` equally far from `center` and `mid` equally far from `start` and `end`.
/// `start`, `mid` and `end` never lie on a straight line, not even for an arc over 180°, so they fix the direction
/// of the arc; with a normal instead of `mid` the solver could flip the arc into its complement.
#[derive(Clone, Debug, PartialEq)]
pub struct ArcEntity<P> {
    /// The centre point.
    pub center: P,
    /// The start point; the arc runs from here over `mid` to `end`.
    pub start: P,
    /// A point on the arc, equally far from `start` and `end`.
    pub mid: P,
    /// The end point.
    pub end: P,
}

/// A full ellipse around `center`, given by the ends of its semi-axes: `major` along one axis, `minor` along the other.
///
/// The solver keeps the axes perpendicular. Which semi-axis is the longer one may change while the sketch is solved;
/// its curve takes the longer one as the major axis (see the curves of the entities). Points instead of lengths and an
/// angle as unknowns, so that the axes are dimensioned and constrained like any points.
#[derive(Clone, Debug, PartialEq)]
pub struct EllipseEntity<P> {
    /// The centre point.
    pub center: P,
    /// The end of one semi-axis, on the ellipse.
    pub major: P,
    /// The end of the other semi-axis, on the ellipse.
    pub minor: P,
}

/// An arc of an ellipse from `start` over `mid` to `end`, the ellipse given as by [`EllipseEntity`].
///
/// The solver keeps the axes perpendicular and `start`, `mid` and `end` on the ellipse; as for a circular arc, `mid`
/// fixes the direction of the arc.
#[derive(Clone, Debug, PartialEq)]
pub struct EllipticalArcEntity<P> {
    /// The centre point.
    pub center: P,
    /// The end of one semi-axis.
    pub major: P,
    /// The end of the other semi-axis.
    pub minor: P,
    /// The start point; the arc runs from here over `mid` to `end`.
    pub start: P,
    /// A point on the arc between `start` and `end`.
    pub mid: P,
    /// The end point.
    pub end: P,
}

/// An arc of an ellipse, a parabola or a hyperbola from `start` to `end`: its tangents there meet in `apex`, and it
/// passes `shoulder`, which lies on the way from the middle M of the chord to the apex at the fullness ρ of it,
/// `shoulder` = M + ρ · (`apex` − M) with ρ in (0, 1). Below 0.5 it is an arc of an ellipse, at 0.5 of a parabola,
/// above of a hyperbola. It is the rational quadratic Bézier curve of `start`, `apex` and `end` with the weights 1, w,
/// 1, w = ρ / (1 − ρ) ([`pm_geometry::Nurbs::conic`]).
///
/// The solver keeps the shoulder on the median, so the fullness is measured and not stored, as the radius of an arc.
/// The legs from the ends to the apex are its end tangents ([`EntityGeometry::leg_pairs`]). An arc of an ellipse of
/// half a turn or more has no apex and is no conic.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct ConicEntity<P> {
    /// The start point.
    pub start: P,
    /// The end point.
    pub end: P,
    /// Where the tangents at the start and at the end meet; off the curve.
    pub apex: P,
    /// The point of the curve on the way from the middle of the chord to the apex, where its tangent runs along the
    /// chord.
    pub shoulder: P,
}

impl<P> ConicEntity<P> {
    /// The conic with every point translated by `f`.
    pub(crate) fn map<Q>(&self, mut f: impl FnMut(&P) -> Q) -> ConicEntity<Q> {
        ConicEntity {
            start: f(&self.start),
            end: f(&self.end),
            apex: f(&self.apex),
            shoulder: f(&self.shoulder),
        }
    }
}

impl<P: Copy> ConicEntity<P> {
    /// Its points: the start, the end, the apex and the shoulder.
    pub(crate) fn to_array(self) -> [P; 4] {
        [self.start, self.end, self.apex, self.shoulder]
    }
}

impl ConicEntity<Vec3> {
    /// The fullness ρ of a placed conic: the fraction of the way from the middle of the chord to the apex at which the
    /// foot of the shoulder on it lies. Outside (0, 1) the points give no conic; 0 where the apex lies in the middle of
    /// the chord.
    ///
    /// # Cost
    /// O(1).
    ///
    /// # Examples
    /// ```
    /// use pm_numerics::Vec3;
    /// use pm_sketch::ConicEntity;
    ///
    /// let conic = ConicEntity {
    ///     start: Vec3::ZERO,
    ///     end: Vec3::new(4.0, 0.0, 0.0),
    ///     apex: Vec3::new(2.0, 8.0, 0.0),
    ///     shoulder: Vec3::new(2.0, 2.0, 0.0),
    /// };
    /// assert!((conic.fullness() - 0.25).abs() < 1e-12);
    /// ```
    pub fn fullness(&self) -> f64 {
        let middle = self.middle();
        foot_fraction(self.shoulder - middle, self.apex - middle)
    }

    /// The middle of the chord.
    pub(crate) fn middle(&self) -> Vec3 {
        (self.start + self.end) * 0.5
    }

    /// How far the apex lies from the straight line through the ends, in the plane z = 0: positive where it lies to the
    /// right of the way from the start to the end.
    pub(crate) fn height(&self) -> f64 {
        cross_over_length(self.apex - self.start, self.end - self.start, Axis::Z).0
    }

    /// Whether the apex lies on the side of the chord on which it lies in `was`, farther than the linear resolution
    /// from it. True where it lies on none in `was`.
    pub(crate) fn is_on_the_side_of(&self, was: &ConicEntity<Vec3>) -> bool {
        match classify(was.height(), LINEAR_RESOLUTION) {
            Comparison::Within => true,
            side => classify(self.height(), LINEAR_RESOLUTION) == side,
        }
    }

    /// Whether the shoulder lies between the chord and the apex, farther than the constraint resolution from each: only
    /// there the points give a conic.
    pub(crate) fn has_shoulder_between(&self) -> bool {
        let (fullness, median) = (self.fullness(), self.apex.dist(self.middle()));
        let is_off = |way: f64| match classify(way, CONSTRAINT_RESOLUTION) {
            Comparison::Greater => true,
            Comparison::Less | Comparison::Within => false,
        };
        is_off(fullness * median) && is_off((1.0 - fullness) * median)
    }

    /// The distance of `q` from the ellipse, parabola or hyperbola of the conic, all of it ([`on_conic`]), in the plane
    /// z = 0.
    ///
    /// # Preconditions
    /// The points give a conic ([`ConicEntity::has_shoulder_between`]).
    ///
    /// # Cost
    /// The roots of two polynomials of degree 5.
    pub(crate) fn distance_from_whole(&self, q: Vec3) -> f64 {
        let middle = self.middle();
        let (weight, ..) = apex_weight(self.shoulder - middle, self.apex - middle);
        on_conic(q.xy(), [self.start, self.apex, self.end].map(Vec3::xy), weight)
            .0
            .abs()
    }

    /// The place at the fraction `rho` of the way from the middle of the chord to the apex: that of the shoulder at
    /// this fullness.
    pub(crate) fn at_fullness(&self, rho: f64) -> Vec3 {
        let middle = self.middle();
        middle + (self.apex - middle) * rho
    }
}

/// The derivative of a spline by its parameter at an end with a handle, in lengths of the way between the two: that of
/// one cubic Bézier span whose second control point the handle is, its degree.
pub(crate) const HANDLE_REACH: f64 = 3.0;

/// A spline through fit points: the cubic B-spline through `points` in their order at its parameters, C2 everywhere,
/// its ends fixed by `ends` (see the curves of the entities). Its parameter runs from 0 at the first point to 1 at the
/// last, by the centripetal nodes of the points ([`pm_geometry::centripetal_nodes`]) or by nodes of its own: a piece of
/// another spline has that one's, as the same curve has no other ones.
///
/// The fit points are points of the sketch like any other, which other entities share and constraints hold; the
/// spline adds no equation of its own to the solver, it follows its points. So does an end with a handle: a point H of
/// the sketch off the curve, where the second control point would lie if the spline were one cubic Bézier span, the
/// derivative by the parameter of the spline 3·(H − P₀) at the start and 3·(Pₙ − H) at the end; it stays where it is
/// while the fit points move. An end without a handle is natural (no second derivative).
///
/// A closed spline returns to its first point after its last one, C2 there as everywhere; its points do not repeat
/// the first.
#[derive(Clone, Debug, PartialEq)]
pub struct InterpolatingSplineEntity<P> {
    /// The fit points in their order along the spline: at least two for an open spline and three for a closed one,
    /// none twice.
    pub points: Vec<P>,
    /// How the ends are fixed: open, with a handle point at an end or a natural end, or closed. A handle is no fit
    /// point and no handle of the other end.
    pub ends: CubicEnds<P>,
    /// The parameters at the fit points of a spline that has its own, ascending: one each, from 0 at the first to 1 at
    /// the last of an open spline, from 0 at the first of a closed one, with one more, 1, for its return to the first.
    /// They belong to the places of the points: a solve that moves the points takes them along, each interval with the
    /// distance of its two points ([`pm_geometry::moved_nodes`]). Empty for the centripetal ones, which are taken anew
    /// wherever the points lie.
    pub nodes: Option<Vec<f64>>,
}

impl InterpolatingSplineEntity<Vec3> {
    /// The ends of the curve of a spline whose points lie at these positions: at an end with a handle H the derivative by
    /// its parameter, 3·(H − P₀) at the start and 3·(Pₙ − H) at the end, where the second control point of one cubic
    /// Bézier span would lie; none at a natural end.
    ///
    /// # Cost
    /// O(1).
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::CubicEnds;
    /// use pm_numerics::Vec3;
    /// use pm_sketch::InterpolatingSplineEntity;
    ///
    /// let spline = InterpolatingSplineEntity {
    ///     points: vec![Vec3::ZERO, Vec3::new(3.0, 0.0, 0.0)],
    ///     ends: CubicEnds::Open([Some(Vec3::new(0.0, 1.0, 0.0)), None]),
    ///     nodes: None,
    /// };
    /// assert_eq!(spline.derivatives(), CubicEnds::Open([Some(Vec3::new(0.0, 3.0, 0.0)), None]));
    /// ```
    pub fn derivatives(&self) -> CubicEnds<Vec3> {
        match self.ends {
            CubicEnds::Open([start, end]) => {
                let first = self.points.first().expect("an open spline has fit points");
                let last = self.points.last().expect("an open spline has fit points");
                CubicEnds::Open([
                    start.map(|h| (h - *first) * HANDLE_REACH),
                    end.map(|h| (*last - h) * HANDLE_REACH),
                ])
            }
            CubicEnds::Closed => CubicEnds::Closed,
        }
    }

    /// The place of the handle at an open end of a spline that gives the end the derivative `derivative` by the
    /// parameter of the spline, the inverse of [`InterpolatingSplineEntity::derivatives`]: a third of the derivative
    /// from the fit point there, towards the inside of the spline, P₀ + D/3 at the start and Pₙ − D/3 at the end.
    ///
    /// # Parameters
    /// - `end`: which end, 0 for the start and 1 for the end.
    /// - `point`: the fit point at that end.
    /// - `derivative`: the derivative the end is to have, in the units of the positions per unit of the parameter.
    ///
    /// # Preconditions
    /// `end` is 0 or 1.
    ///
    /// # Cost
    /// O(1).
    ///
    /// # Examples
    /// ```
    /// use pm_numerics::Vec3;
    /// use pm_sketch::InterpolatingSplineEntity;
    ///
    /// // A start leaving along x at 3 mm per unit of the parameter has its handle 1 mm along x.
    /// let at = InterpolatingSplineEntity::handle_place(0, Vec3::ZERO, Vec3::new(3.0, 0.0, 0.0));
    /// assert_eq!(at, Vec3::new(1.0, 0.0, 0.0));
    /// // At the end the handle lies behind the end, against the way the spline arrives.
    /// let at = InterpolatingSplineEntity::handle_place(1, Vec3::ZERO, Vec3::new(3.0, 0.0, 0.0));
    /// assert_eq!(at, Vec3::new(-1.0, 0.0, 0.0));
    /// ```
    pub fn handle_place(end: usize, point: Vec3, derivative: Vec3) -> Vec3 {
        let third = derivative * (1.0 / HANDLE_REACH);
        match end {
            0 => point + third,
            1 => point - third,
            other => panic!("an open spline has the ends 0 and 1, not {other}"),
        }
    }
}

impl<P> InterpolatingSplineEntity<P> {
    /// True for a closed spline.
    pub fn is_closed(&self) -> bool {
        matches!(self.ends, CubicEnds::Closed)
    }

    /// The handle points at the start and the end of an open spline, none at a natural end; none for a closed spline.
    pub fn handles(&self) -> [Option<&P>; 2] {
        match &self.ends {
            CubicEnds::Open([start, end]) => [start.as_ref(), end.as_ref()],
            CubicEnds::Closed => [None, None],
        }
    }

    /// True if the spline has the centripetal nodes, or nodes of its own as it may have them: one per fit point (of a
    /// closed spline one more for its return), ascending from 0 to 1.
    ///
    /// # Cost
    /// O(nodes).
    pub fn has_valid_nodes(&self) -> bool {
        let Some(nodes) = &self.nodes else {
            return true;
        };
        let count = self.points.len() + usize::from(self.is_closed());
        if nodes.len() != count || !nodes.iter().all(|node| node.is_finite()) {
            return false;
        }
        let ascending = nodes.windows(2).all(|pair| {
            compare_exact(
                pair[0],
                pair[1],
                "nodes as given, checked against the rule that they ascend",
            ) == Ordering::Less
        });
        let spans = |first: &f64, last: &f64| {
            equal_exact(
                first,
                &0.0,
                "a node as given, checked against the rule that the first is 0",
            ) && equal_exact(
                last,
                &1.0,
                "a node as given, checked against the rule that the last is 1",
            )
        };
        ascending && nodes.first().zip(nodes.last()).is_some_and(|(a, b)| spans(a, b))
    }

    /// The fit points in their order, one per node: of a closed spline the first one again at the end, where it
    /// returns.
    ///
    /// # Cost
    /// O(1), and O(1) per point.
    pub fn chain(&self) -> impl Iterator<Item = &P> {
        let returns = if self.is_closed() { &self.points[..1] } else { &[] };
        self.points.iter().chain(returns)
    }

    /// The fewest fit points of a spline of its kind: [`OPEN_SPLINE_POINTS`] for an open spline,
    /// [`CLOSED_SPLINE_POINTS`] for a closed one.
    pub fn fewest_points(&self) -> usize {
        if self.is_closed() {
            CLOSED_SPLINE_POINTS
        } else {
            OPEN_SPLINE_POINTS
        }
    }
}

/// A spline by control points: the B-spline of degree `degree` over `points`, clamped from the first point to the last
/// (open) or periodic (closed), its parameter over [0, 1], over the uniform knots or its own.
///
/// The control points are points of the sketch like any other; the spline adds no equation of its own to the solver,
/// it follows its points. Its control polygon is made of legs, construction lines between neighbouring control points
/// (and from the last to the first of a closed spline), which ordinary relations hold.
///
/// Invariant, checked by [`EntityGeometry::is_degenerate`] where an entity enters a sketch: the degree, the points and
/// the knots make a knot vector of the kernel ([`ControlPointSplineEntity::has_valid_knots`]): 1 ≤ degree ≤
/// [`pm_geometry::MAX_NURBS_DEGREE`], degree + 1 points at least, every inner knot at most degree − 2 times (C2
/// everywhere), so that a spline of degree 1 or 2 is one Bézier span and a closed one has the degree 3 or more; no point
/// twice.
#[derive(Clone, Debug, PartialEq)]
pub struct ControlPointSplineEntity<P> {
    /// The control points in their order.
    pub points: Vec<P>,
    /// The degree of the B-spline.
    pub degree: usize,
    /// True for a periodic spline, which closes on itself; false for one clamped at its first and its last point.
    pub closed: bool,
    /// The knots as the curve takes them, of a spline that has its own: of an open spline the n + degree + 1 of its
    /// clamped knot vector from 0 to 1, of a closed one the n + 1 of one period from 0 to 1, for n points; empty for the
    /// uniform ones ([`ControlPointSplineEntity::knot_vector`]), which follow the number of points.
    pub knots: Option<Vec<f64>>,
}

impl<P> ControlPointSplineEntity<P> {
    /// The knot vector of the curve: its own knots, or the uniform ones, of an open spline degree + 1 at 0 and at 1 and
    /// n − degree − 1 evenly between, of a closed one the n + 1 of one period evenly from 0 to 1, for n points.
    ///
    /// # Errors
    /// The invariant of the knots that the degree, the number of points and the knots break ([`KnotVector::new`]).
    ///
    /// # Cost
    /// One allocation of the knots.
    ///
    /// # Examples
    /// ```
    /// use pm_sketch::ControlPointSplineEntity;
    ///
    /// let spline = ControlPointSplineEntity { points: vec![1, 2, 3, 4, 5], degree: 3, closed: false, knots: None };
    /// let knots = spline.knot_vector().expect("valid");
    /// assert_eq!(knots.knots(), [0.0, 0.0, 0.0, 0.0, 0.5, 1.0, 1.0, 1.0, 1.0]);
    /// ```
    pub fn knot_vector(&self) -> Result<KnotVector, NurbsError> {
        let knots = match &self.knots {
            Some(own) => own.clone(),
            None => uniform_knots(self.points.len(), self.degree, self.closed),
        };
        KnotVector::new(self.degree, knots, self.closed)
    }

    /// True if the knots fit the degree and the points: a knot vector of the kernel ([`Self::knot_vector`]) with one
    /// control point per point, over [0, 1].
    ///
    /// # Cost
    /// O(knots), one allocation of them.
    pub fn has_valid_knots(&self) -> bool {
        self.knot_vector().is_ok_and(|knots| {
            let (lo, hi) = knots.range();
            knots.count() == self.points.len()
                && equal_exact(
                    &lo,
                    &0.0,
                    "the start of the knots as given, checked against the invariant",
                )
                && equal_exact(
                    &hi,
                    &1.0,
                    "the end of the knots as given, checked against the invariant",
                )
        })
    }

    /// The fewest control points of a spline of its kind: [`OPEN_SPLINE_POINTS`] for an open one (a line),
    /// [`CLOSED_CONTROL_POINTS`] for a closed one.
    pub fn fewest_points(&self) -> usize {
        if self.closed {
            CLOSED_CONTROL_POINTS
        } else {
            OPEN_SPLINE_POINTS
        }
    }
}

impl<P: Clone> ControlPointSplineEntity<P> {
    /// The spline without its control point `index`, as long as the points left are enough for its kind
    /// ([`Self::fewest_points`]): the same degree over one knot less, of its own knots the one nearest to where the point
    /// acts most (its Greville abscissa, the mean of the degree knots after its first; around a closed spline the
    /// shorter way), of two equally near the earlier; uniform knots stay uniform. Where the points left are too few for
    /// the degree, it drops to their number less one, over uniform knots. A closed spline whose knot at 0 goes starts
    /// at the next knot: its knots are moved to start at 0 again, and its points to start with the one of that knot.
    ///
    /// # Preconditions
    /// `index` < the number of points; the knots are valid ([`Self::has_valid_knots`]).
    ///
    /// # Cost
    /// O(n) for n points; allocations of the points and the knots.
    ///
    /// # Examples
    /// ```
    /// use pm_sketch::ControlPointSplineEntity;
    ///
    /// let spline = |points: Vec<u32>, degree| ControlPointSplineEntity { points, degree, closed: false, knots: None };
    /// assert_eq!(spline(vec![1, 2, 3, 4, 5], 3).without(2), Some(spline(vec![1, 2, 4, 5], 3)));
    /// // A cubic of four points is one span; without one, a parabola of three.
    /// assert_eq!(spline(vec![1, 2, 4, 5], 3).without(0), Some(spline(vec![2, 4, 5], 2)));
    /// assert_eq!(spline(vec![1, 2], 1).without(0), None);
    /// ```
    pub fn without(&self, index: usize) -> Option<ControlPointSplineEntity<P>> {
        let n = self.points.len();
        assert!(index < n, "the spline has no control point {index}, only {n}");
        if n - 1 < self.fewest_points() {
            return None;
        }
        let degree = self.degree.min(n - 2);
        let mut points = self.points.clone();
        let knots = match &self.knots {
            Some(own) if degree == self.degree => {
                let (knots, moved) = knots_without(own, self.degree, self.closed, index);
                if moved {
                    points.rotate_left(1);
                }
                points.remove(if moved { (index + n - 1) % n } else { index });
                Some(knots)
            }
            Some(_) | None => {
                points.remove(index);
                None
            }
        };
        Some(ControlPointSplineEntity {
            points,
            degree,
            closed: self.closed,
            knots,
        })
    }
}

/// The uniform knots of a spline by `n` control points of `degree` ([`ControlPointSplineEntity::knot_vector`]); as
/// many as an open spline of fewer points than degree + 1 would need for one span, which its knot vector refuses.
fn uniform_knots(n: usize, degree: usize, closed: bool) -> Vec<f64> {
    if closed {
        return (0..=n).map(|i| i as f64 / n as f64).collect();
    }
    let spans = n.saturating_sub(degree).max(1);
    let mut knots = vec![0.0; degree + 1];
    knots.extend((1..spans).map(|i| i as f64 / spans as f64));
    knots.extend(std::iter::repeat_n(1.0, degree + 1));
    knots
}

/// The own knots `knots` of a spline of `degree` without the one nearest to the Greville abscissa of its control point
/// `index` ([`ControlPointSplineEntity::without`]), and whether a closed spline lost its knot at 0 and starts at the
/// next one.
fn knots_without(knots: &[f64], degree: usize, closed: bool, index: usize) -> (Vec<f64>, bool) {
    let n = knots.len() - if closed { 1 } else { degree + 1 };
    let greville = greville_abscissae(degree, knots, closed)[index];
    let candidates = if closed { 0..n } else { degree + 1..n };
    let distance = |r: usize| {
        let d = (knots[r] - greville).abs();
        if closed {
            smaller_exact(
                d,
                1.0 - d,
                "the two ways around a period between two of its knots: the shorter",
            )
        } else {
            d
        }
    };
    let mut nearest = candidates.start;
    for r in candidates {
        if compare_exact(
            distance(r),
            distance(nearest),
            "distances of knots of one spline from a mean of its knots: of two equally near the earlier",
        ) == Ordering::Less
        {
            nearest = r;
        }
    }
    if closed && nearest == 0 {
        let start = knots[1];
        let mut moved: Vec<f64> = knots[1..n].iter().map(|k| k - start).collect();
        moved.push(1.0);
        return (moved, true);
    }
    let mut left = knots.to_vec();
    left.remove(nearest);
    (left, false)
}

/// The fewest control points of a closed spline: four, as a periodic B-spline is C2 at every knot only from the degree
/// 3 on, which needs degree + 1 control points.
pub const CLOSED_CONTROL_POINTS: usize = 4;

/// Parameters of a part of a spline as nodes of a spline of its own, from 0 at the first to 1 at the last, and the size
/// of their range, by which a derivative by the parameters becomes one by the nodes.
///
/// # Preconditions
/// At least two parameters, ascending.
pub(crate) fn unit_nodes(parameters: &[f64]) -> (Vec<f64>, f64) {
    let (Some(&first), Some(&last)) = (parameters.first(), parameters.last()) else {
        panic!("a part of a spline has two ends");
    };
    let size = last - first;
    let mut nodes: Vec<f64> = parameters.iter().map(|t| (t - first) / size).collect();
    let end = nodes.len() - 1;
    nodes[end] = 1.0;
    (nodes, size)
}

/// The fewest fit points of an open spline: its two ends.
pub const OPEN_SPLINE_POINTS: usize = 2;

/// The fewest fit points of a closed spline: three, as a closed curve through two points would run back and forth on
/// the line between them and enclose nothing.
pub const CLOSED_SPLINE_POINTS: usize = 3;

/// A circle or an arc: the entities with one radius, e.g. what `EqualRadius` refers to.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum RoundEntity<'a, P> {
    /// A circle, with a radius of its own.
    Circle(&'a CircleEntity<P>),
    /// An arc, whose radius follows from its points.
    Arc(&'a ArcEntity<P>),
}

impl<P> EntityGeometry<P> {
    /// The line.
    ///
    /// # Preconditions
    /// The entity is a line, e.g. one a constraint refers to as a line: the kinds of a constraint are checked when it
    /// is added.
    pub fn line(&self) -> &LineEntity<P> {
        match self {
            EntityGeometry::Line(l) => l,
            EntityGeometry::Point(_)
            | EntityGeometry::Circle(_)
            | EntityGeometry::Arc(_)
            | EntityGeometry::Ellipse(_)
            | EntityGeometry::EllipticalArc(_)
            | EntityGeometry::Conic(_)
            | EntityGeometry::InterpolatingSpline(_)
            | EntityGeometry::ControlPointSpline(_)
            | EntityGeometry::Text(_)
            | EntityGeometry::FixedCurve(_)
            | EntityGeometry::FixedPlane(_) => {
                panic!("the entity is a line, as the kinds of a constraint are checked when it is added")
            }
        }
    }

    /// The arc.
    ///
    /// # Preconditions
    /// The entity is an arc, e.g. one a constraint refers to as an arc: the kinds of a constraint are checked when it
    /// is added.
    pub fn arc(&self) -> &ArcEntity<P> {
        match self {
            EntityGeometry::Arc(a) => a,
            EntityGeometry::Point(_)
            | EntityGeometry::Line(_)
            | EntityGeometry::Circle(_)
            | EntityGeometry::Ellipse(_)
            | EntityGeometry::EllipticalArc(_)
            | EntityGeometry::Conic(_)
            | EntityGeometry::InterpolatingSpline(_)
            | EntityGeometry::ControlPointSpline(_)
            | EntityGeometry::Text(_)
            | EntityGeometry::FixedCurve(_)
            | EntityGeometry::FixedPlane(_) => {
                panic!("the entity is an arc, as the kinds of a constraint are checked when it is added")
            }
        }
    }

    /// The conic.
    ///
    /// # Preconditions
    /// The entity is a conic, e.g. one a constraint refers to as a conic: the kinds of a constraint are checked when it
    /// is added.
    pub fn conic(&self) -> &ConicEntity<P> {
        match self {
            EntityGeometry::Conic(c) => c,
            EntityGeometry::Point(_)
            | EntityGeometry::Line(_)
            | EntityGeometry::Circle(_)
            | EntityGeometry::Arc(_)
            | EntityGeometry::Ellipse(_)
            | EntityGeometry::EllipticalArc(_)
            | EntityGeometry::InterpolatingSpline(_)
            | EntityGeometry::ControlPointSpline(_)
            | EntityGeometry::Text(_)
            | EntityGeometry::FixedCurve(_)
            | EntityGeometry::FixedPlane(_) => {
                panic!("the entity is a conic, as the kinds of a constraint are checked when it is added")
            }
        }
    }

    /// The circle or the arc.
    ///
    /// # Preconditions
    /// The entity is a circle or an arc, e.g. one a constraint refers to as such: the kinds of a constraint are
    /// checked when it is added.
    pub fn round(&self) -> RoundEntity<'_, P> {
        match self {
            EntityGeometry::Circle(c) => RoundEntity::Circle(c),
            EntityGeometry::Arc(a) => RoundEntity::Arc(a),
            EntityGeometry::Point(_)
            | EntityGeometry::Line(_)
            | EntityGeometry::Ellipse(_)
            | EntityGeometry::EllipticalArc(_)
            | EntityGeometry::Conic(_)
            | EntityGeometry::InterpolatingSpline(_)
            | EntityGeometry::ControlPointSpline(_)
            | EntityGeometry::Text(_)
            | EntityGeometry::FixedCurve(_)
            | EntityGeometry::FixedPlane(_) => {
                panic!("the entity is a circle or an arc, as the kinds of a constraint are checked when it is added")
            }
        }
    }

    /// The centre of a circle, an ellipse or an arc of either, which the entity is built on; none for another kind.
    ///
    /// # Cost
    /// O(1).
    ///
    /// # Examples
    /// ```
    /// use pm_sketch::{CircleEntity, EntityGeometry, LineEntity};
    ///
    /// let circle = EntityGeometry::Circle(CircleEntity { center: "c", radius: 2.0 });
    /// assert_eq!(circle.center(), Some(&"c"));
    /// assert_eq!(EntityGeometry::Line(LineEntity { start: "a", end: "b" }).center(), None);
    /// ```
    pub fn center(&self) -> Option<&P> {
        match self {
            EntityGeometry::Circle(c) => Some(&c.center),
            EntityGeometry::Arc(a) => Some(&a.center),
            EntityGeometry::Ellipse(e) => Some(&e.center),
            EntityGeometry::EllipticalArc(a) => Some(&a.center),
            EntityGeometry::Point(_)
            | EntityGeometry::Line(_)
            | EntityGeometry::Conic(_)
            | EntityGeometry::InterpolatingSpline(_)
            | EntityGeometry::ControlPointSpline(_)
            | EntityGeometry::Text(_)
            | EntityGeometry::FixedCurve(_)
            | EntityGeometry::FixedPlane(_) => None,
        }
    }

    /// The point in the middle of an arc of a circle or an ellipse, which the entity is built on; none for another
    /// kind.
    ///
    /// # Cost
    /// O(1).
    ///
    /// # Examples
    /// ```
    /// use pm_sketch::{ArcEntity, CircleEntity, EntityGeometry};
    ///
    /// let arc = EntityGeometry::Arc(ArcEntity { center: "c", start: "a", mid: "m", end: "b" });
    /// assert_eq!(arc.mid(), Some(&"m"));
    /// assert_eq!(EntityGeometry::Circle(CircleEntity { center: "c", radius: 2.0 }).mid(), None);
    /// ```
    pub fn mid(&self) -> Option<&P> {
        match self {
            EntityGeometry::Arc(a) => Some(&a.mid),
            EntityGeometry::EllipticalArc(a) => Some(&a.mid),
            EntityGeometry::Point(_)
            | EntityGeometry::Line(_)
            | EntityGeometry::Circle(_)
            | EntityGeometry::Ellipse(_)
            | EntityGeometry::Conic(_)
            | EntityGeometry::InterpolatingSpline(_)
            | EntityGeometry::ControlPointSpline(_)
            | EntityGeometry::Text(_)
            | EntityGeometry::FixedCurve(_)
            | EntityGeometry::FixedPlane(_) => None,
        }
    }

    /// The centre and the ends of the semi-axes of an ellipse or an arc of one, in this order, or none for another
    /// kind.
    pub fn ellipse_axes(&self) -> Option<[&P; 3]> {
        match self {
            EntityGeometry::Ellipse(e) => Some([&e.center, &e.major, &e.minor]),
            EntityGeometry::EllipticalArc(e) => Some([&e.center, &e.major, &e.minor]),
            EntityGeometry::Point(_)
            | EntityGeometry::Line(_)
            | EntityGeometry::Circle(_)
            | EntityGeometry::Arc(_)
            | EntityGeometry::Conic(_)
            | EntityGeometry::InterpolatingSpline(_)
            | EntityGeometry::ControlPointSpline(_)
            | EntityGeometry::Text(_)
            | EntityGeometry::FixedCurve(_)
            | EntityGeometry::FixedPlane(_) => None,
        }
    }

    /// The Curve on the Faces of a Surface Sketch a fixed curve was converted from, which is its image there
    /// ([`FixedCurveEntity::on_faces`]); none for a fixed curve without one and for every other kind.
    ///
    /// # Cost
    /// O(1).
    pub fn curve_on_faces(&self) -> Option<&CurveOnFaces> {
        match self {
            EntityGeometry::FixedCurve(f) => f.on_faces.as_deref(),
            EntityGeometry::Point(_)
            | EntityGeometry::Line(_)
            | EntityGeometry::Circle(_)
            | EntityGeometry::Arc(_)
            | EntityGeometry::Ellipse(_)
            | EntityGeometry::EllipticalArc(_)
            | EntityGeometry::Conic(_)
            | EntityGeometry::InterpolatingSpline(_)
            | EntityGeometry::ControlPointSpline(_)
            | EntityGeometry::Text(_)
            | EntityGeometry::FixedPlane(_) => None,
        }
    }
}

impl<P: Clone> EntityGeometry<P> {
    /// The token of the kind, which names the entity (Sketch 1 / Line 3).
    pub fn token(&self) -> Token {
        match self {
            EntityGeometry::Point(_) => Token::Point,
            EntityGeometry::Line(_) => Token::Line,
            EntityGeometry::Circle(_) => Token::Circle,
            EntityGeometry::Arc(_) => Token::Arc,
            EntityGeometry::Ellipse(_) => Token::Ellipse,
            EntityGeometry::EllipticalArc(_) => Token::EllipticalArc,
            EntityGeometry::Conic(_) => Token::Conic,
            EntityGeometry::InterpolatingSpline(_) => Token::InterpolatingSpline,
            EntityGeometry::ControlPointSpline(_) => Token::ControlPointSpline,
            EntityGeometry::Text(_) => Token::Text,
            EntityGeometry::FixedCurve(_) => Token::FixedCurve,
            EntityGeometry::FixedPlane(_) => Token::FixedPlane,
        }
    }

    /// The points the entity refers to, in the order of its fields; the fit points of a spline in their order, then its
    /// handles; the control points of a spline by them in their order; the origin and the top of a text.
    ///
    /// # Cost
    /// One allocation of at most six references, or of the fit points and the handles of a spline.
    pub fn points(&self) -> Vec<P> {
        match self {
            EntityGeometry::Point(p) => vec![p.point.clone()],
            EntityGeometry::Line(l) => vec![l.start.clone(), l.end.clone()],
            EntityGeometry::Circle(c) => vec![c.center.clone()],
            EntityGeometry::Arc(a) => vec![a.center.clone(), a.start.clone(), a.mid.clone(), a.end.clone()],
            EntityGeometry::Ellipse(e) => vec![e.center.clone(), e.major.clone(), e.minor.clone()],
            EntityGeometry::EllipticalArc(e) => vec![
                e.center.clone(),
                e.major.clone(),
                e.minor.clone(),
                e.start.clone(),
                e.mid.clone(),
                e.end.clone(),
            ],
            EntityGeometry::Conic(c) => {
                vec![c.start.clone(), c.end.clone(), c.apex.clone(), c.shoulder.clone()]
            }
            EntityGeometry::InterpolatingSpline(s) => s
                .points
                .iter()
                .chain(s.handles().into_iter().flatten())
                .cloned()
                .collect(),
            EntityGeometry::ControlPointSpline(s) => s.points.clone(),
            EntityGeometry::Text(t) => vec![t.origin.clone(), t.top.clone()],
            EntityGeometry::FixedCurve(f) => f.ends.iter().flatten().cloned().collect(),
            EntityGeometry::FixedPlane(_) => Vec::new(),
        }
    }

    /// The start and end point of a line, an arc of a circle, an ellipse or a conic, or an open spline (by control
    /// points its first and its last, where it is clamped); empty for a closed curve, a point entity and a text, whose
    /// strokes end at no point of the sketch.
    pub fn ends(&self) -> Option<(P, P)> {
        match self {
            EntityGeometry::Line(l) => Some((l.start.clone(), l.end.clone())),
            EntityGeometry::Arc(a) => Some((a.start.clone(), a.end.clone())),
            EntityGeometry::EllipticalArc(e) => Some((e.start.clone(), e.end.clone())),
            EntityGeometry::Conic(c) => Some((c.start.clone(), c.end.clone())),
            EntityGeometry::InterpolatingSpline(s) if !s.is_closed() => {
                Some((s.points.first()?.clone(), s.points.last()?.clone()))
            }
            EntityGeometry::ControlPointSpline(s) if !s.closed => {
                Some((s.points.first()?.clone(), s.points.last()?.clone()))
            }
            EntityGeometry::FixedCurve(f) => f.ends.as_ref().map(|[a, b]| (a.clone(), b.clone())),
            EntityGeometry::InterpolatingSpline(_)
            | EntityGeometry::ControlPointSpline(_)
            | EntityGeometry::Point(_)
            | EntityGeometry::Circle(_)
            | EntityGeometry::Ellipse(_)
            | EntityGeometry::Text(_)
            | EntityGeometry::FixedPlane(_) => None,
        }
    }

    /// The points of the entity that lie on its curve by its definition, the ends first: start and end of a line;
    /// start, end and mid of an arc of a circle or an ellipse; start, end and shoulder of a conic, whose apex lies off
    /// it; the ends of the semi-axes of an ellipse; the point of a point entity; none of a circle, whose only point is
    /// its centre, and of a text, whose points lie off its strokes; the fit points of a spline, of an open one its
    /// first and its last before the others; the ends of an open spline by control points, whose other control points
    /// lie off its curve.
    ///
    /// # Cost
    /// No allocation; at most three references, or the fit points of a spline.
    pub fn points_on_curve(&self) -> impl Iterator<Item = P> + '_ {
        let none: &[P] = &[];
        let (points, inner) = match self {
            EntityGeometry::Point(p) => ([Some(p.point.clone()), None, None], none),
            EntityGeometry::Line(l) => ([Some(l.start.clone()), Some(l.end.clone()), None], none),
            EntityGeometry::Circle(_) | EntityGeometry::Text(_) | EntityGeometry::FixedPlane(_) => {
                ([None, None, None], none)
            }
            EntityGeometry::Arc(a) => ([Some(a.start.clone()), Some(a.end.clone()), Some(a.mid.clone())], none),
            EntityGeometry::Ellipse(e) => ([Some(e.major.clone()), Some(e.minor.clone()), None], none),
            EntityGeometry::EllipticalArc(e) => {
                ([Some(e.start.clone()), Some(e.end.clone()), Some(e.mid.clone())], none)
            }
            EntityGeometry::Conic(c) => (
                [Some(c.start.clone()), Some(c.end.clone()), Some(c.shoulder.clone())],
                none,
            ),
            EntityGeometry::InterpolatingSpline(s) => match self.ends() {
                Some((first, last)) => ([Some(first), Some(last), None], &s.points[1..s.points.len() - 1]),
                None => ([None, None, None], &s.points[..]),
            },
            EntityGeometry::ControlPointSpline(_) => match self.ends() {
                Some((first, last)) => ([Some(first), Some(last), None], none),
                None => ([None, None, None], none),
            },
            EntityGeometry::FixedCurve(f) => match &f.ends {
                Some([a, b]) => ([Some(a.clone()), Some(b.clone()), None], none),
                None => ([None, None, None], none),
            },
        };
        points.into_iter().flatten().chain(inner.iter().cloned())
    }

    /// The pairs of points the legs of a spline or a conic join, the construction lines that ordinary relations hold
    /// its shape by: of a spline through points each end with its handle, the start first; of a spline by control
    /// points each two neighbours in their order, of a closed one the last and the first too (its control polygon); of
    /// a conic each end with the apex, the start first; none of any other kind.
    ///
    /// # Cost
    /// One allocation of a pair per leg.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::CubicEnds;
    /// use pm_sketch::{ControlPointSplineEntity, EntityGeometry, InterpolatingSplineEntity};
    ///
    /// let through = EntityGeometry::InterpolatingSpline(InterpolatingSplineEntity {
    ///     points: vec![1, 2, 3],
    ///     ends: CubicEnds::Open([None, Some(9)]),
    ///     nodes: None,
    /// });
    /// assert_eq!(through.leg_pairs(), [[3, 9]]);
    /// let polygon = ControlPointSplineEntity { points: vec![1, 2, 3, 4], degree: 3, closed: true, knots: None };
    /// assert_eq!(EntityGeometry::ControlPointSpline(polygon).leg_pairs(), [[1, 2], [2, 3], [3, 4], [4, 1]]);
    /// ```
    pub fn leg_pairs(&self) -> Vec<[P; 2]> {
        match self {
            EntityGeometry::InterpolatingSpline(s) => {
                let ends = [s.points.first(), s.points.last()];
                ends.into_iter()
                    .zip(s.handles())
                    .filter_map(|(end, handle)| Some([end?.clone(), handle?.clone()]))
                    .collect()
            }
            EntityGeometry::ControlPointSpline(s) => {
                let mut pairs: Vec<[P; 2]> = s.points.windows(2).map(|w| [w[0].clone(), w[1].clone()]).collect();
                if let (true, Some(last), Some(first)) = (s.closed, s.points.last(), s.points.first()) {
                    pairs.push([last.clone(), first.clone()]);
                }
                pairs
            }
            EntityGeometry::Conic(c) => vec![[c.start.clone(), c.apex.clone()], [c.end.clone(), c.apex.clone()]],
            EntityGeometry::Point(_)
            | EntityGeometry::Line(_)
            | EntityGeometry::Circle(_)
            | EntityGeometry::Arc(_)
            | EntityGeometry::Ellipse(_)
            | EntityGeometry::EllipticalArc(_)
            | EntityGeometry::Text(_)
            | EntityGeometry::FixedCurve(_)
            | EntityGeometry::FixedPlane(_) => Vec::new(),
        }
    }

    /// The points of an open spline by the end they lie next to, counted along the spline: those of its start, then
    /// those of its end, each from the end inwards. The middle one of an odd number is in both, a handle goes with its
    /// end. A spline bends between the two; none for every other kind, whose shape its points hold together.
    ///
    /// # Cost
    /// Two allocations of half of the points each.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::CubicEnds;
    /// use pm_sketch::{ControlPointSplineEntity, EntityGeometry, InterpolatingSplineEntity, LineEntity};
    ///
    /// let polygon = ControlPointSplineEntity { points: vec![1, 2, 3, 4, 5], degree: 3, closed: false, knots: None };
    /// let halves = EntityGeometry::ControlPointSpline(polygon).halves();
    /// assert_eq!(halves, Some([vec![1, 2, 3], vec![5, 4, 3]]));
    /// let through = EntityGeometry::InterpolatingSpline(InterpolatingSplineEntity {
    ///     points: vec![1, 2],
    ///     ends: CubicEnds::Open([Some(8), Some(9)]),
    ///     nodes: None,
    /// });
    /// assert_eq!(through.halves(), Some([vec![1, 8], vec![2, 9]]));
    /// assert_eq!(EntityGeometry::Line(LineEntity { start: 1, end: 2 }).halves(), None);
    /// ```
    pub fn halves(&self) -> Option<[Vec<P>; 2]> {
        self.ends()?;
        let (along, handles) = match self {
            EntityGeometry::InterpolatingSpline(s) => (&s.points, s.handles()),
            EntityGeometry::ControlPointSpline(s) => (&s.points, [None, None]),
            EntityGeometry::Point(_)
            | EntityGeometry::Line(_)
            | EntityGeometry::Circle(_)
            | EntityGeometry::Arc(_)
            | EntityGeometry::Ellipse(_)
            | EntityGeometry::EllipticalArc(_)
            | EntityGeometry::Conic(_)
            | EntityGeometry::Text(_)
            | EntityGeometry::FixedCurve(_)
            | EntityGeometry::FixedPlane(_) => return None,
        };
        let half = along.len().div_ceil(2);
        let [first, last] = handles.map(|handle| handle.into_iter().cloned());
        Some([
            along.iter().take(half).cloned().chain(first).collect(),
            along.iter().rev().take(half).cloned().chain(last).collect(),
        ])
    }

    /// The common end point of two lines or arcs: the start of `self` if `other` begins or ends there, otherwise
    /// the end of `self` if it does; empty if they share no end point or one of them has none.
    pub fn shared_end(&self, other: &EntityGeometry<P>) -> Option<P>
    where
        P: PartialEq,
    {
        let (a0, a1) = self.ends()?;
        let (b0, b1) = other.ends()?;
        [a0, a1].into_iter().find(|p| *p == b0 || *p == b1)
    }

    /// The same entity with every point reference translated by `f`, or the first error of `f`.
    pub fn try_map<Q, X>(&self, mut f: impl FnMut(&P) -> Result<Q, X>) -> Result<EntityGeometry<Q>, X> {
        Ok(match self {
            EntityGeometry::Point(p) => EntityGeometry::Point(PointEntity { point: f(&p.point)? }),
            EntityGeometry::Line(l) => EntityGeometry::Line(LineEntity {
                start: f(&l.start)?,
                end: f(&l.end)?,
            }),
            EntityGeometry::Circle(c) => EntityGeometry::Circle(CircleEntity {
                center: f(&c.center)?,
                radius: c.radius,
            }),
            EntityGeometry::Arc(a) => EntityGeometry::Arc(ArcEntity {
                center: f(&a.center)?,
                start: f(&a.start)?,
                mid: f(&a.mid)?,
                end: f(&a.end)?,
            }),
            EntityGeometry::Ellipse(e) => EntityGeometry::Ellipse(EllipseEntity {
                center: f(&e.center)?,
                major: f(&e.major)?,
                minor: f(&e.minor)?,
            }),
            EntityGeometry::EllipticalArc(e) => EntityGeometry::EllipticalArc(EllipticalArcEntity {
                center: f(&e.center)?,
                major: f(&e.major)?,
                minor: f(&e.minor)?,
                start: f(&e.start)?,
                mid: f(&e.mid)?,
                end: f(&e.end)?,
            }),
            EntityGeometry::Conic(c) => EntityGeometry::Conic(ConicEntity {
                start: f(&c.start)?,
                end: f(&c.end)?,
                apex: f(&c.apex)?,
                shoulder: f(&c.shoulder)?,
            }),
            EntityGeometry::InterpolatingSpline(s) => EntityGeometry::InterpolatingSpline(InterpolatingSplineEntity {
                points: s.points.iter().map(&mut f).collect::<Result<_, _>>()?,
                ends: match &s.ends {
                    CubicEnds::Open([start, end]) => CubicEnds::Open([
                        start.as_ref().map(&mut f).transpose()?,
                        end.as_ref().map(&mut f).transpose()?,
                    ]),
                    CubicEnds::Closed => CubicEnds::Closed,
                },
                nodes: s.nodes.clone(),
            }),
            EntityGeometry::ControlPointSpline(s) => EntityGeometry::ControlPointSpline(ControlPointSplineEntity {
                points: s.points.iter().map(&mut f).collect::<Result<_, _>>()?,
                degree: s.degree,
                closed: s.closed,
                knots: s.knots.clone(),
            }),
            EntityGeometry::Text(t) => EntityGeometry::Text(TextEntity {
                origin: f(&t.origin)?,
                top: f(&t.top)?,
                content: t.content.clone(),
            }),
            EntityGeometry::FixedCurve(c) => EntityGeometry::FixedCurve(FixedCurveEntity {
                curve: c.curve.clone(),
                t0: c.t0,
                t1: c.t1,
                ends: match &c.ends {
                    Some([a, b]) => Some([f(a)?, f(b)?]),
                    None => None,
                },
                on_faces: c.on_faces.clone(),
            }),
            EntityGeometry::FixedPlane(p) => EntityGeometry::FixedPlane(*p),
        })
    }

    /// The same entity with every point reference translated by `f`.
    pub fn map<Q>(&self, mut f: impl FnMut(&P) -> Q) -> EntityGeometry<Q> {
        match self.try_map(|p| Ok::<Q, Infallible>(f(p))) {
            Ok(mapped) => mapped,
            Err(never) => match never {},
        }
    }
}

impl<P: Clone + PartialEq> EntityGeometry<P> {
    /// Whether the entity ends at the point ([`EntityGeometry::ends`]).
    pub(crate) fn ends_at(&self, point: &P) -> bool {
        self.ends().is_some_and(|(start, end)| start == *point || end == *point)
    }

    /// True if two points that must differ for the kind are the same (the ends of a line, any two of centre, start, mid
    /// and end of an arc, the centre and the ends of the semi-axes of an ellipse, or start, mid and end of an arc of
    /// it, any two of the four points of a conic, any two of the fit points and the handles of a spline or of the
    /// control points of one, the origin and the top of a text), a spline has fewer points than its kind needs
    /// ([`InterpolatingSplineEntity::fewest_points`], [`ControlPointSplineEntity::fewest_points`]), nodes it cannot
    /// have ([`InterpolatingSplineEntity::has_valid_nodes`]) or knots that do not fit its degree and its points
    /// ([`ControlPointSplineEntity::has_valid_knots`]), or a circle has no radius above the linear resolution.
    ///
    /// # Cost
    /// O(1); for a spline of n fit points O(n²) comparisons of references and one allocation of n + 2 references.
    pub fn is_degenerate(&self) -> bool {
        let repeats = |p: &[&P]| (0..p.len()).any(|i| (i + 1..p.len()).any(|j| p[i] == p[j]));
        match self {
            // The points at the ends of a fixed curve do not define it: it may end where it starts.
            EntityGeometry::Point(_) | EntityGeometry::FixedPlane(_) | EntityGeometry::FixedCurve(_) => false,
            EntityGeometry::Circle(c) => !beyond_resolution(c.radius),
            EntityGeometry::Line(l) => l.start == l.end,
            EntityGeometry::Text(t) => t.origin == t.top,
            EntityGeometry::Arc(a) => repeats(&[&a.center, &a.start, &a.mid, &a.end]),
            EntityGeometry::Ellipse(e) => repeats(&[&e.center, &e.major, &e.minor]),
            EntityGeometry::EllipticalArc(e) => {
                repeats(&[&e.center, &e.major, &e.minor]) || repeats(&[&e.center, &e.start, &e.mid, &e.end])
            }
            EntityGeometry::Conic(c) => repeats(&[&c.start, &c.end, &c.apex, &c.shoulder]),
            EntityGeometry::InterpolatingSpline(s) => {
                s.points.len() < s.fewest_points()
                    || !s.has_valid_nodes()
                    || repeats(
                        &s.points
                            .iter()
                            .chain(s.handles().into_iter().flatten())
                            .collect::<Vec<_>>(),
                    )
            }
            EntityGeometry::ControlPointSpline(s) => {
                s.points.len() < s.fewest_points()
                    || !s.has_valid_knots()
                    || repeats(&s.points.iter().collect::<Vec<_>>())
            }
        }
    }

    /// Whether the entity is a spline, through points or by control points.
    pub fn is_spline(&self) -> bool {
        matches!(
            self,
            EntityGeometry::InterpolatingSpline(_) | EntityGeometry::ControlPointSpline(_)
        )
    }

    /// The entity that remains when one of its points is taken away: a spline goes on through its other fit points as
    /// long as they are enough for its kind ([`InterpolatingSplineEntity::fewest_points`]), and without a handle with a
    /// natural end there; a spline by control points goes on by its other ones as long as they are enough
    /// ([`ControlPointSplineEntity::without`]); every other kind needs each of its points. The handle of an end goes with
    /// the fit point at that end: the new end is natural. Nodes of its own the spline keeps at the other points; after an
    /// end they run from 0 to 1 over less of the curve, and a closed spline without its first point starts at the next
    /// one, its return a period after that.
    ///
    /// # Parameters
    /// - `point`: the point taken away.
    ///
    /// # Returns
    /// The remaining entity, or none if the entity needs the point.
    ///
    /// # Preconditions
    /// The point is one of the entity.
    ///
    /// # Cost
    /// For a spline of n fit points O(n) and one allocation of n references.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::CubicEnds;
    /// use pm_sketch::{EntityGeometry, InterpolatingSplineEntity, LineEntity};
    ///
    /// let spline = |points: &[u32]| {
    ///     let (points, ends) = (points.to_vec(), CubicEnds::Open([None, None]));
    ///     EntityGeometry::InterpolatingSpline(InterpolatingSplineEntity { points, ends, nodes: None })
    /// };
    /// assert_eq!(spline(&[1, 2, 3]).without_point(&2), Some(spline(&[1, 3])));
    /// // An open spline needs two fit points, a line both its ends.
    /// assert_eq!(spline(&[1, 3]).without_point(&1), None);
    /// assert_eq!(EntityGeometry::Line(LineEntity { start: 1, end: 2 }).without_point(&2), None);
    /// // Without its handle 9 the start is natural; without its first fit point the handle of the start goes along.
    /// let handled = EntityGeometry::InterpolatingSpline(InterpolatingSplineEntity {
    ///     points: vec![1, 2, 3],
    ///     ends: CubicEnds::Open([Some(9), None]),
    ///     nodes: None,
    /// });
    /// assert_eq!(handled.without_point(&9), Some(spline(&[1, 2, 3])));
    /// assert_eq!(handled.without_point(&1), Some(spline(&[2, 3])));
    /// ```
    pub fn without_point(&self, point: &P) -> Option<EntityGeometry<P>> {
        assert!(
            self.points().contains(point),
            "only a point of an entity can be taken away from it"
        );
        match self {
            EntityGeometry::InterpolatingSpline(s) if !s.points.contains(point) => {
                // A handle: its end becomes natural.
                let CubicEnds::Open([start, end]) = &s.ends else {
                    unreachable!("a point of a closed spline is a fit point")
                };
                let without = |h: &Option<P>| h.clone().filter(|h| h != point);
                Some(EntityGeometry::InterpolatingSpline(InterpolatingSplineEntity {
                    points: s.points.clone(),
                    ends: CubicEnds::Open([without(start), without(end)]),
                    nodes: s.nodes.clone(),
                }))
            }
            EntityGeometry::InterpolatingSpline(s) => {
                if s.points.len() <= s.fewest_points() {
                    return None;
                }
                let kept = || s.points.iter().enumerate().filter(|(_, p)| *p != point);
                let nodes: Option<Vec<f64>> = s.nodes.as_ref().map(|nodes| {
                    let mut parameters: Vec<f64> = kept().map(|(i, _)| nodes[i]).collect();
                    // A closed spline returns to its first point a period, 1, after it.
                    if s.is_closed() {
                        parameters.push(parameters[0] + 1.0);
                    }
                    unit_nodes(&parameters).0
                });
                // An end point taken away takes the handle of its end along.
                let ends = match &s.ends {
                    CubicEnds::Open([start, end]) => CubicEnds::Open([
                        start.clone().filter(|_| s.points.first() != Some(point)),
                        end.clone().filter(|_| s.points.last() != Some(point)),
                    ]),
                    CubicEnds::Closed => CubicEnds::Closed,
                };
                Some(EntityGeometry::InterpolatingSpline(InterpolatingSplineEntity {
                    points: kept().map(|(_, p)| p.clone()).collect(),
                    ends,
                    nodes,
                }))
            }
            EntityGeometry::ControlPointSpline(s) => {
                let index = s
                    .points
                    .iter()
                    .position(|p| p == point)
                    .expect("the point is one of the spline");
                s.without(index).map(EntityGeometry::ControlPointSpline)
            }
            EntityGeometry::Point(_)
            | EntityGeometry::Line(_)
            | EntityGeometry::Circle(_)
            | EntityGeometry::Arc(_)
            | EntityGeometry::Ellipse(_)
            | EntityGeometry::EllipticalArc(_)
            | EntityGeometry::Conic(_)
            | EntityGeometry::Text(_)
            | EntityGeometry::FixedCurve(_)
            | EntityGeometry::FixedPlane(_) => None,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_kinds_give_their_entities() {
        let line = EntityGeometry::Line(LineEntity { start: 1, end: 2 });
        assert_eq!(line.line(), &LineEntity { start: 1, end: 2 });
        let arc = ArcEntity {
            center: 1,
            start: 2,
            mid: 3,
            end: 4,
        };
        assert_eq!(EntityGeometry::Arc(arc.clone()).arc(), &arc);
        assert_eq!(EntityGeometry::Arc(arc.clone()).round(), RoundEntity::Arc(&arc));
        let circle = CircleEntity { center: 5, radius: 2.0 };
        assert_eq!(
            EntityGeometry::Circle(circle.clone()).round(),
            RoundEntity::Circle(&circle)
        );
    }

    /// A spline through `points`.
    fn spline(points: &[u32], ends: CubicEnds<u32>) -> EntityGeometry<u32> {
        EntityGeometry::InterpolatingSpline(InterpolatingSplineEntity {
            points: points.to_vec(),
            ends,
            nodes: None,
        })
    }

    /// A spline through `points` at `nodes`.
    fn spline_at(points: &[u32], ends: CubicEnds<u32>, nodes: &[f64]) -> EntityGeometry<u32> {
        EntityGeometry::InterpolatingSpline(InterpolatingSplineEntity {
            points: points.to_vec(),
            ends,
            nodes: Some(nodes.to_vec()),
        })
    }

    #[test]
    fn nodes_run_from_0_to_1_one_per_point_of_an_open_spline() {
        let natural = CubicEnds::Open([None, None]);
        assert!(!spline_at(&[1, 2, 3], natural, &[0.0, 0.2, 1.0]).is_degenerate());
        for nodes in [
            &[0.0, 1.0][..],
            &[0.0, 0.5, 0.5, 1.0],
            &[0.0, 0.0, 1.0],
            &[0.0, 1.0, 1.0],
            &[0.1, 0.5, 1.0],
            &[0.0, 0.5, 0.9],
            &[0.0, 1.5, 1.0],
            &[0.0, f64::NAN, 1.0],
            &[],
        ] {
            assert!(spline_at(&[1, 2, 3], natural, nodes).is_degenerate(), "{nodes:?}");
        }
        assert!(spline_at(&[1, 2, 3], CubicEnds::Closed, &[0.0, 0.5, 1.0]).is_degenerate());
    }

    #[test]
    fn a_spline_keeps_its_nodes_and_its_other_handle_without_a_point() {
        let given = |start, end| CubicEnds::Open([start, end]);
        let (h, k) = (Some(8), Some(9));
        let s = spline_at(&[1, 2, 3, 4], given(h, k), &[0.0, 0.5, 0.75, 1.0]);
        let without = |point| s.without_point(&point).expect("goes on");
        assert_eq!(without(2), spline_at(&[1, 3, 4], given(h, k), &[0.0, 0.75, 1.0]));
        assert_eq!(without(1), spline_at(&[2, 3, 4], given(None, k), &[0.0, 0.5, 1.0]));
        assert_eq!(
            without(4),
            spline_at(&[1, 2, 3], given(h, None), &[0.0, 0.5 / 0.75, 1.0])
        );
    }

    #[test]
    fn a_spline_goes_on_without_a_point_as_long_as_it_has_enough() {
        let natural = CubicEnds::Open([None, None]);
        let open = spline(&[1, 2, 3, 4], natural);
        for (taken, left) in [(1, [2, 3, 4]), (2, [1, 3, 4]), (4, [1, 2, 3])] {
            assert_eq!(open.without_point(&taken), Some(spline(&left, natural)));
        }
        let closed = spline(&[1, 2, 3, 4], CubicEnds::Closed);
        let left = closed.without_point(&1).expect("three points are enough");
        assert_eq!(left, spline(&[2, 3, 4], CubicEnds::Closed));
        assert_eq!(left.without_point(&3), None);
        assert_eq!(spline(&[1, 2], natural).without_point(&2), None);
    }

    #[test]
    fn a_handle_goes_with_the_point_at_its_end_and_alone_leaves_the_end_natural() {
        let given = |start, end| CubicEnds::Open([start, end]);
        let (h, k) = (Some(8), Some(9));
        let s = spline(&[1, 2, 3], given(h, k));
        assert_eq!(s.points(), vec![1, 2, 3, 8, 9], "the fit points, then the handles");
        assert_eq!(
            s.points_on_curve().collect::<Vec<_>>(),
            vec![1, 3, 2],
            "no handle on the curve"
        );
        assert_eq!(s.without_point(&1), Some(spline(&[2, 3], given(None, k))));
        assert_eq!(s.without_point(&2), Some(spline(&[1, 3], given(h, k))));
        assert_eq!(s.without_point(&3), Some(spline(&[1, 2], given(h, None))));
        assert_eq!(s.without_point(&8), Some(spline(&[1, 2, 3], given(None, k))));
        assert_eq!(s.without_point(&9), Some(spline(&[1, 2, 3], given(h, None))));
        // Mapped, the handles go along.
        assert_eq!(
            s.map(|p| p * 10),
            spline(&[10, 20, 30], given(Some(80), Some(90))).map(|p| *p)
        );
    }

    #[test]
    fn a_handle_that_is_a_fit_point_or_the_other_handle_is_degenerate() {
        let given = |start, end| CubicEnds::Open([start, end]);
        assert!(!spline(&[1, 2, 3], given(Some(8), Some(9))).is_degenerate());
        assert!(spline(&[1, 2, 3], given(Some(2), None)).is_degenerate());
        assert!(spline(&[1, 2, 3], given(Some(8), Some(8))).is_degenerate());
    }

    #[test]
    fn the_derivatives_of_a_placed_spline_are_three_times_the_legs() {
        let at = |x: f64, y: f64| Vec3::new(x, y, 0.0);
        let s = InterpolatingSplineEntity {
            points: vec![at(0.0, 0.0), at(2.0, 1.0), at(4.0, 0.0)],
            ends: CubicEnds::Open([Some(at(1.0, 1.0)), Some(at(3.0, -1.0))]),
            nodes: None,
        };
        assert_eq!(
            s.derivatives(),
            CubicEnds::Open([Some(at(3.0, 3.0)), Some(at(3.0, 3.0))])
        );
        let closed = InterpolatingSplineEntity {
            ends: CubicEnds::Closed,
            ..s
        };
        assert_eq!(closed.derivatives(), CubicEnds::Closed);
    }

    #[test]
    fn every_other_kind_needs_each_of_its_points() {
        let line = EntityGeometry::Line(LineEntity { start: 1, end: 2 });
        let circle = EntityGeometry::Circle(CircleEntity { center: 1, radius: 2.0 });
        let ellipse = EntityGeometry::Ellipse(EllipseEntity {
            center: 1,
            major: 2,
            minor: 3,
        });
        for entity in [line, circle, ellipse] {
            for point in entity.points() {
                assert_eq!(entity.without_point(&point), None);
            }
        }
    }

    #[test]
    #[should_panic(expected = "only a point of an entity")]
    fn a_point_of_another_entity_is_not_taken_away() {
        let _ = EntityGeometry::Line(LineEntity { start: 1, end: 2 }).without_point(&3);
    }

    #[test]
    #[should_panic(expected = "the entity is a line")]
    fn a_circle_is_no_line() {
        EntityGeometry::Circle(CircleEntity { center: 1, radius: 2.0 }).line();
    }

    #[test]
    #[should_panic(expected = "the entity is an arc")]
    fn a_line_is_no_arc() {
        EntityGeometry::Line(LineEntity { start: 1, end: 2 }).arc();
    }

    #[test]
    #[should_panic(expected = "the entity is a circle or an arc")]
    fn a_point_is_not_round() {
        EntityGeometry::Point(PointEntity { point: 1 }).round();
    }

    #[test]
    fn mapping_keeps_the_kind_and_the_radius() {
        let circle = EntityGeometry::Circle(CircleEntity { center: 3, radius: 2.5 });
        assert_eq!(
            circle.map(|p| p * 10),
            EntityGeometry::Circle(CircleEntity {
                center: 30,
                radius: 2.5
            })
        );
        let arc = EntityGeometry::Arc(ArcEntity {
            center: 1,
            start: 2,
            mid: 3,
            end: 4,
        });
        assert_eq!(arc.points(), vec![1, 2, 3, 4]);
        assert_eq!(arc.ends(), Some((2, 4)));
        assert_eq!(arc.token(), Token::Arc);
        let failed: Result<EntityGeometry<i32>, &str> = arc.try_map(|&p| if p == 3 { Err("three") } else { Ok(p) });
        assert_eq!(failed, Err("three"));
    }

    #[test]
    fn the_points_on_a_curve_leave_out_centres() {
        let arc = EntityGeometry::Arc(ArcEntity {
            center: 1,
            start: 2,
            mid: 3,
            end: 4,
        });
        let on = |e: EntityGeometry<i32>| e.points_on_curve().collect::<Vec<_>>();
        assert_eq!(on(arc), vec![2, 4, 3]);
        assert_eq!(on(EntityGeometry::Line(LineEntity { start: 1, end: 2 })), vec![1, 2]);
        assert_eq!(on(EntityGeometry::Point(PointEntity { point: 7 })), vec![7]);
        assert!(on(EntityGeometry::Circle(CircleEntity { center: 1, radius: 1.0 })).is_empty());
    }

    #[test]
    fn a_conic_has_its_ends_and_its_shoulder_on_its_curve_and_a_leg_from_each_end_to_its_apex() {
        let conic = ConicEntity {
            start: 1,
            end: 2,
            apex: 3,
            shoulder: 4,
        };
        let e = EntityGeometry::Conic(conic);
        assert_eq!(e.token(), Token::Conic);
        assert_eq!(e.points(), [1, 2, 3, 4]);
        assert_eq!(e.ends(), Some((1, 2)));
        assert_eq!(e.points_on_curve().collect::<Vec<_>>(), [1, 2, 4]);
        assert_eq!(e.leg_pairs(), [[1, 3], [2, 3]]);
        assert_eq!((e.center(), e.mid(), e.ellipse_axes()), (None, None, None));
        assert_eq!(e.map(|p| p * 10).points(), [10, 20, 30, 40]);
        for point in e.points() {
            assert_eq!(e.without_point(&point), None, "a conic needs each of its points");
        }
        assert!(!e.is_degenerate());
        for same in 2..=4 {
            assert!(e.map(|&p| if p == same { 1 } else { p }).is_degenerate());
        }
    }

    #[test]
    fn the_fullness_of_a_conic_is_the_place_of_its_shoulder_on_the_median() {
        let at = |x: f64, y: f64| Vec3::new(x, y, 0.0);
        let mut conic = ConicEntity {
            start: at(1.0, 1.0),
            end: at(5.0, 3.0),
            apex: at(2.0, 9.0),
            shoulder: Vec3::ZERO,
        };
        for rho in [-0.5, 0.02, 0.5, 0.98, 1.5] {
            conic.shoulder = conic.at_fullness(rho);
            assert!((conic.fullness() - rho).abs() < 1e-12);
        }
        conic.apex = conic.middle();
        assert_eq!(
            conic.fullness(),
            0.0,
            "an apex in the middle of the chord gives no fullness"
        );
    }

    #[test]
    fn degenerate_entities_reuse_a_point() {
        assert!(EntityGeometry::Line(LineEntity { start: 1, end: 1 }).is_degenerate());
        assert!(!EntityGeometry::Line(LineEntity { start: 1, end: 2 }).is_degenerate());
        let arc = |mid| {
            EntityGeometry::Arc(ArcEntity {
                center: 1,
                start: 2,
                mid,
                end: 4,
            })
        };
        assert!(arc(1).is_degenerate());
        assert!(!arc(3).is_degenerate());
        assert!(!EntityGeometry::Point(PointEntity { point: 1 }).is_degenerate());
        assert_eq!(
            EntityGeometry::Circle(CircleEntity { center: 1, radius: 1.0 }).ends(),
            None
        );
    }
}
