//! How an operation on a sketch fails.

use pm_expression::Quantity;
use pm_naming::Name;

use crate::constraint::ValueRange;

/// Why an edit, a solve, `regions` or `profiles` failed. A failure, not a bug: the application shows it and the
/// sketch stays as it was.
///
/// The error of splines (`InvalidSpline`) comes with the splines by control points.
#[derive(Clone, Debug, PartialEq)]
pub enum SketchError {
    /// Redundant constraints whose residual does not vanish: they contradict the others. Sorted by name. From `edit`
    /// those of the sketch they contradict follow, sorted by name as well.
    Overconstrained(Vec<Name>),
    /// `edit`: what a tool made, e.g. the constraint that keeps an extended line on its target, contradicts these
    /// constraints of the sketch before the edit. Sorted by name.
    Against(Vec<Name>),
    /// The arc's held ends are farther apart than the diameter set by its radius or diameter dimension.
    ArcDiameterTooSmall(Name),
    /// The solver found no solution. The constraint with the largest residual at the end; empty if the sketch has no
    /// constraint.
    NotConverged(Option<Name>),
    /// The name denotes no object of this sketch.
    Unknown(Name),
    /// The object has not the class or kind the constraint or the operation needs, e.g. a circle for `Parallel`, a
    /// point where an entity is needed, or a geometric constraint where a dimension is needed.
    WrongEntityKind(Name),
    /// The operation made the entity degenerate (e.g. `merge_points` with both ends of a line), or the entity gives
    /// no valid curve at its solved position (a length or a radius below the linear resolution, or a curve whose area
    /// or length does not converge).
    Degenerate(Name),
    /// The constraint takes the direction of this line, and the line has none: its ends lie at one place, e.g. a line
    /// drawn from the origin to a vertex of the model that lies there.
    NoDirection(Name),
    /// The value of a dimension lies outside the range of its kind, e.g. an angle between two lines above a half turn,
    /// or is not finite.
    OutOfRange(ValueRange),
    /// The value of an expression for a dimension is of a quantity the dimension does not take, e.g. a length for an
    /// angle.
    WrongQuantity {
        /// The dimension.
        dimension: Name,
        /// The quantity of the value.
        found: Quantity,
    },
    /// `add_shape`: the clicks determine no shape, e.g. three points on a line or two that coincide.
    NoShape,
    /// `add_shape`: a polygon has fewer sides than [`MIN_POLYGON_SIDES`](crate::MIN_POLYGON_SIDES) or more than
    /// [`MAX_POLYGON_SIDES`](crate::MAX_POLYGON_SIDES).
    PolygonSides {
        /// The number of sides asked for.
        sides: u32,
    },
    /// `split`: the point does not lie on the entity.
    NotOnEntity {
        /// The point.
        point: Name,
        /// The entity.
        entity: Name,
    },
    /// The constraint relates the two curves at an end of both, and they share none: the tangency of an arc in a spatial
    /// sketch, where curves that do not meet have no plane in common to touch in, and a line across one.
    NoSharedEnd {
        /// The first curve.
        a: Name,
        /// The second curve.
        b: Name,
    },
    /// `trim` and `extend`: no intersection with another entity or with the target.
    NoIntersection(Name),
    /// `regions` and `trim`: the intersection of two entities did not converge, or they touch at a node to second
    /// order or bound a cycle of no area (within the constraint resolution) without being recognised as lying on each
    /// other.
    IntersectionFailed {
        /// The first entity.
        a: Name,
        /// The second entity.
        b: Name,
    },
    /// `regions`: end and intersection points lie so close that they are neither one point nor apart. Sorted.
    Crowded(Vec<Name>),
    /// `profiles` and `contours`: a piece of a boundary or of a chain is shorter than the minimum size. The entities of
    /// the short pieces, sorted.
    BelowMinimumSize(Vec<Name>),
    /// `path`: the chosen entities form no single chain: they branch at a point, fall apart, or a closed entity is
    /// chosen together with others. The chosen entities, sorted.
    NotAChain(Vec<Name>),
    /// The object belongs to a derivation and follows what it is derived from, or is the copy of an entity on another
    /// turn and follows its original: it cannot be deleted or moved on its own, nor split, trimmed or extended unless
    /// the derivation is an offset, and two of its points (or one and the origin) cannot be merged.
    Derived(Name),
    /// The offset of the entity taken from this source degenerates: an arc or a circle whose radius would not stay above
    /// the linear resolution, a line cut back to nothing at a corner, or neighbours whose offsets cross nowhere.
    NotOffsettable(Name),
    /// `walls`: the offset of the piece of the entity to one side of its contour has no length or is no curve: the
    /// distance reaches a centre of its curvature on that side, or its joints with its neighbours meet or pass each
    /// other (the piece is shorter than they cut it back). The entity.
    WallTooThick(Name),
    /// `walls`: the offsets of the two entities that meet at a corner of a contour, continued, do not cross, or cross
    /// twice at the same distance from the corner. The entities, sorted.
    WallCornerOpen(Vec<Name>),
    /// `walls`: the contour runs back the way it came at the corner of the two entities. The entities, sorted.
    WallReverses(Vec<Name>),
    /// The operation would delete or move the origin of the sketch, which is held at (0, 0) and always stays, a plane
    /// of the frame of a spatial sketch, or remove or change the boundary of a Surface Sketch, which it has with itself
    /// as its origin.
    Origin,
    /// The entity, shape or operation exists only in a planar sketch, and the sketch is spatial: a circle, an ellipse,
    /// a conic, a text, a shape other than an arc, a mirror, a pattern about a point (in space it lies about a line) and
    /// a derivation other than Convert, which work in the plane. The entity or the one operated on, if there is one.
    PlanarOnly(Option<Name>),
    /// Regions and entities of a spatial sketch chosen for one profile do not lie in the plane of the first of the
    /// regions. Those outside it, sorted.
    NotInOnePlane(Vec<Name>),
    /// The constraint or the pattern exists only in a spatial sketch, and the sketch is planar: along the z axis and
    /// the distance in z, which a planar sketch, whose points have z = 0, has not, and a pattern about a line, which
    /// leads out of the plane. The line or the first point it refers to; of a pattern in a file the pattern.
    SpatialOnly(Name),
    /// Objects a derivation no longer yields (its source changed, e.g. an edge left the face it was converted from)
    /// while constraints or entities of the user still use them, or copies on other turns of a Surface Sketch whose
    /// Faces no longer form a band. Sorted.
    Lost(Vec<Name>),
    /// A point inserted into the spline by control points would give it a knot more often than its degree less two
    /// allows: it would lose the continuity of the second derivative there (a spline of degree 1 or 2 takes no point
    /// before its degree is raised). The spline.
    KnotMultiplicity(Name),
    /// The degree of the spline by control points is the highest a curve of the kernel has. The spline.
    DegreeLimit(Name),
    /// The spline by control points is no cubic, which a spline through points is: as one it would be another curve.
    /// The spline.
    NotCubic(Name),
    /// The spline through points holds a direction at its ends and no more: its curvature there follows from all its
    /// points, so it takes no G2 and no G3. The spline.
    OnlyTangent(Name),
    /// A bridge has both of its contacts on the curve, and its G2 or G3 at one of them could only be held at the other:
    /// the constraint names the two curves, not the point. The curve.
    MeetsTwice(Name),
    /// Surface Sketch: the point or entity is named on another turn, but the sketch does not go around (it is no
    /// Surface Sketch, or its Faces form no band), so it has no other turn. The point or entity.
    NoOtherTurn(Name),
    /// The curve lies on itself: a spline that turns and runs back along itself within the linear resolution, and in a
    /// Surface Sketch a curve that lies on its own copy on another turn, so that it lies over itself on the Faces (on a
    /// cylinder, a line along the circumference that is longer than the circumference). The entity or stroke.
    OverlapsItself(Name),
    /// Surface Sketch: the entity or point is taken as a whole on the Faces (a path, a guide, a point in space), but
    /// it leaves them: part of it lies beyond the Faces or beyond the cut. The entity or point.
    LeavesFaces(Name),
    /// Surface Sketch: Convert takes an object that does not lie on the Faces of the sketch: an Edge or a Vertex of
    /// other Faces, an object of a sketch that is not on them. Putting it onto the Faces would be a projection. The
    /// object.
    NotOnFaces(Name),
    /// `Mirror`: the entity has no image of its own kind that follows it: the strokes of a text would run backwards, and
    /// a fixed curve is not defined by its points. The entity.
    NoImage(Name),
    /// `Mirror`: a source is no object of the sketch but one of the model before it, which has to be taken into the
    /// sketch first (Convert). The object.
    SourceOutside(Name),
    /// `Mirror`: every source has its image about the line already, or is its own, with every relation this takes:
    /// there is nothing to make. The line.
    AlreadyMirrored(Name),
    /// A pattern takes an entity that has no image which its points define: a fixed curve or a fixed plane. The entity.
    NotRepeatable(Name),
    /// A pattern has no instance, not even its seed, or more than a sketch carries.
    InstanceCount {
        /// The number asked for, along both directions.
        count: u64,
        /// The most there may be.
        limit: u32,
    },
    /// The seed of a pattern, its instance (1, 1), cannot be skipped.
    SkipSeed,
    /// A pattern would follow from itself: its step, its centre or a seed is, or lies on, one of its own instances. The
    /// entity, or the pattern where a point brings it back to itself.
    PatternOfItself(Name),
    /// An offset would follow from itself: an entity it is taken from ends on a point that follows from the offset. The
    /// offset.
    OffsetOfItself(Name),
    /// The entity is the parallel of a freeform curve of the sketch, which it is offset from and follows, and which
    /// alone tells its shape: no relation but a point on it takes it, no pattern repeats it or goes along it, and it
    /// has no mirror image. The entity.
    FollowsSource(Name),
    /// The object belongs to an instance of a pattern and follows its seed, where alone this can be changed. The
    /// object.
    FollowsSeed(Name),
    /// The line or the arc is the step of a pattern: cutting it would move every instance. The step.
    StepOfPattern(Name),
    /// The derivation is held: it has no sources to derive from again, so what it does cannot change. The derivation.
    Held(Name),
}

impl SketchError {
    /// The same failure with every object it names as `f` names it.
    ///
    /// # Cost
    /// One call of `f` per name.
    pub(crate) fn map_names(self, f: impl Fn(Name) -> Name) -> SketchError {
        use SketchError as E;
        let all = |names: Vec<Name>| names.into_iter().map(&f).collect();
        match self {
            E::Overconstrained(names) => E::Overconstrained(all(names)),
            E::Against(names) => E::Against(all(names)),
            E::ArcDiameterTooSmall(name) => E::ArcDiameterTooSmall(f(name)),
            E::NotConverged(name) => E::NotConverged(name.map(f)),
            E::Unknown(name) => E::Unknown(f(name)),
            E::WrongEntityKind(name) => E::WrongEntityKind(f(name)),
            E::Degenerate(name) => E::Degenerate(f(name)),
            E::NoDirection(name) => E::NoDirection(f(name)),
            E::WrongQuantity { dimension, found } => E::WrongQuantity {
                dimension: f(dimension),
                found,
            },
            E::NotOnEntity { point, entity } => E::NotOnEntity {
                point: f(point),
                entity: f(entity),
            },
            E::NoSharedEnd { a, b } => E::NoSharedEnd { a: f(a), b: f(b) },
            E::NoIntersection(name) => E::NoIntersection(f(name)),
            E::IntersectionFailed { a, b } => E::IntersectionFailed { a: f(a), b: f(b) },
            E::Crowded(names) => E::Crowded(all(names)),
            E::BelowMinimumSize(names) => E::BelowMinimumSize(all(names)),
            E::NotAChain(names) => E::NotAChain(all(names)),
            E::Derived(name) => E::Derived(f(name)),
            E::NotOffsettable(name) => E::NotOffsettable(f(name)),
            E::WallTooThick(name) => E::WallTooThick(f(name)),
            E::WallCornerOpen(names) => E::WallCornerOpen(all(names)),
            E::WallReverses(names) => E::WallReverses(all(names)),
            E::PlanarOnly(name) => E::PlanarOnly(name.map(f)),
            E::NotInOnePlane(names) => E::NotInOnePlane(all(names)),
            E::SpatialOnly(name) => E::SpatialOnly(f(name)),
            E::Lost(names) => E::Lost(all(names)),
            E::KnotMultiplicity(name) => E::KnotMultiplicity(f(name)),
            E::DegreeLimit(name) => E::DegreeLimit(f(name)),
            E::NotCubic(name) => E::NotCubic(f(name)),
            E::OnlyTangent(name) => E::OnlyTangent(f(name)),
            E::MeetsTwice(name) => E::MeetsTwice(f(name)),
            E::NoOtherTurn(name) => E::NoOtherTurn(f(name)),
            E::OverlapsItself(name) => E::OverlapsItself(f(name)),
            E::LeavesFaces(name) => E::LeavesFaces(f(name)),
            E::NotOnFaces(name) => E::NotOnFaces(f(name)),
            E::NoImage(name) => E::NoImage(f(name)),
            E::SourceOutside(name) => E::SourceOutside(f(name)),
            E::AlreadyMirrored(name) => E::AlreadyMirrored(f(name)),
            E::NotRepeatable(name) => E::NotRepeatable(f(name)),
            E::PatternOfItself(name) => E::PatternOfItself(f(name)),
            E::OffsetOfItself(name) => E::OffsetOfItself(f(name)),
            E::FollowsSource(name) => E::FollowsSource(f(name)),
            E::FollowsSeed(name) => E::FollowsSeed(f(name)),
            E::StepOfPattern(name) => E::StepOfPattern(f(name)),
            E::Held(name) => E::Held(f(name)),
            E::OutOfRange(_)
            | E::NoShape
            | E::PolygonSides { .. }
            | E::Origin
            | E::InstanceCount { .. }
            | E::SkipSeed => self,
        }
    }
}
