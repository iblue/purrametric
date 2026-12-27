//! Editing a sketch: batches of edits that change, solve once and analyse once, and the single editing methods built
//! on them.
//!
//! A sketch is never changed. [`Sketch::edit`] applies a batch to a copy (O(1), the arenas share their parts), solves
//! and analyses, and returns the new sketch or the first error; the sketch it was called on stays as it was, a
//! half-changed sketch does not exist. Only because every edit also solves can it find that the result is no longer
//! solvable. A batch is one step for the user (a rectangle is one batch of points, lines and constraints); later edits
//! of a batch refer to objects earlier ones create through [`SketchRef::Created`].
//!
//! Every single method (`add_point`, `split`, …) is a batch of one edit, so there is one way of editing, not two.

use std::cmp::Ordering;
use std::sync::Arc;

use pm_expression::{Expression, ExpressionError, Number, Value};
use pm_geometry::{CubicEnds, CurveEval};

use pm_naming::{Name, NameBody, Reference, Token};
use pm_numerics::{Vec3, compare_exact};

use crate::bridge::{BridgeContact, BridgeEnd};
use crate::chamfer::ChamferSize;
use crate::constraint::{Constraint, GeometricConstraint, ValueConstraint, ValueRange};
use crate::curve::beyond_resolution;
use crate::derivation::{DerivationKind, Derived, OffsetSides};
use crate::entity::{EntityGeometry, InterpolatingSplineEntity, LineEntity};
use crate::error::SketchError;
use crate::id::{ConstraintId, DerivationId, EntityId, PatternId, SketchObject, SketchPointId};
use crate::pattern::{PatternExpressions, PatternSpec};
use crate::shape::Shape;
use crate::sketch::{Sketch, SketchSpace};
use crate::solve::{Diagnosis, solve};
use crate::text::{TextContent, TextEntity};

/// A reference to an object of the sketch in an edit: an existing name, or an object an earlier edit of the same
/// batch creates, or a point or an entity on another turn of a Surface Sketch.
#[derive(Clone, Debug, PartialEq)]
pub enum SketchRef {
    /// An object by its name; one an earlier edit of the batch created may also be named.
    Name(Name),
    /// The point or entity `of` on `turn` turns from it: its copy there under Rᵗᵘʳⁿ, made where it does not exist yet
    /// (see [`crate::TurnCopy`]); `of` itself for turn 0. Only points and entities have copies.
    OnTurn {
        /// The point or entity.
        of: Box<SketchRef>,
        /// The turn, counted from `of`.
        turn: i32,
    },
    /// The `index`-th object that edit `edit` of the batch creates, both counted from 0, in the order the edit
    /// returns its names (see [`SketchEdit`]).
    Created {
        /// The edit in the batch; it comes earlier.
        edit: usize,
        /// The object among those the edit creates.
        index: usize,
    },
}

/// The index of the first object a derivation yields among the names its `AddDerivation` creates: the derivation
/// itself comes first, at 0, then what it yields (see [`SketchEdit`]).
pub const FIRST_YIELDED: usize = 1;

/// Where a split cuts an entity. `P` refers to a point, as in [`EntityGeometry`].
#[derive(Clone, Debug, PartialEq)]
pub enum SplitPlace<P> {
    /// At a point that lies on the entity.
    At(P),
    /// At a new point: the point of the entity nearest to a position in the coordinates of the sketch, e.g. where the
    /// user picked; in a planar sketch its z is discarded.
    Nearest(Vec3),
}

impl<P> SplitPlace<P> {
    /// The same place with its point translated by `f`, or the error of `f`.
    ///
    /// # Parameters
    /// - `f`: translates a point.
    ///
    /// # Returns
    /// The place.
    ///
    /// # Errors
    /// The error of `f`; none for a position, which `f` is not called for.
    ///
    /// # Examples
    /// ```
    /// use pm_numerics::Vec3;
    /// use pm_sketch::SplitPlace;
    ///
    /// assert_eq!(SplitPlace::At(1).try_map(|p| Ok::<_, ()>(p + 1)), Ok(SplitPlace::At(2)));
    /// assert_eq!(SplitPlace::At(1).try_map(|_| Err::<i32, _>("unknown")), Err("unknown"));
    /// let nearest: SplitPlace<i32> = SplitPlace::Nearest(Vec3::ZERO);
    /// assert_eq!(nearest.try_map(|_| Err::<i32, _>("unknown")), Ok(SplitPlace::Nearest(Vec3::ZERO)));
    /// ```
    pub fn try_map<Q, X>(&self, f: impl FnOnce(&P) -> Result<Q, X>) -> Result<SplitPlace<Q>, X> {
        Ok(match self {
            SplitPlace::At(point) => SplitPlace::At(f(point)?),
            SplitPlace::Nearest(position) => SplitPlace::Nearest(*position),
        })
    }
}

/// One edit of a batch. Each creates names, in this order: `AddPoint`, `AddEntity` and `AddConstraint` their object;
/// `AddDerivation` the derivation, then its entities and its points in the order of what it yields; `Split` and `Trim`
/// the pieces in the order along the entity, then the new points, then the new constraints (of a split at the nearest
/// point the first new point is the one between the [`SPLIT_PIECES`] pieces); `AddShape` its entities, then its new
/// points, then its constraints; `Extend` for a spline its new points and its new legs, then the constraint that keeps
/// the new end on the target, if the target takes one, then for an arc whose middle something else holds its new middle
/// and the constraint of the old one on the circle, if it stays;
/// `Fillet` the arc, its centre, start, middle and end, then its constraints (see [`SketchEdit::Fillet`]); `Chamfer`
/// the line, its two ends and its constraints (see [`SketchEdit::Chamfer`]); `Mirror` the
/// images, each followed by its legs, then their new points, then the constraints; `AddPattern` the pattern and its
/// steps (see [`SketchEdit::AddPattern`]), `SetPattern` its new steps; the others nothing. The points and the legs of
/// the spline that the parallel of a freeform curve becomes with an edit ([`crate::released`]) are named by
/// `ConvertSpline` alone.
#[derive(Clone, Debug, PartialEq)]
pub enum SketchEdit {
    /// A new point; in a planar sketch its z is discarded.
    AddPoint {
        /// Where, in the coordinates of the sketch.
        position: Vec3,
    },
    /// A new entity on existing points, named after the sketch, its kind and the next number of its kind (e.g.
    /// Sketch 1 / Line 4).
    AddEntity {
        /// The kind and the points.
        geometry: EntityGeometry<SketchRef>,
        /// Construction geometry: solved, but part of no region.
        construction: bool,
    },
    /// What one gesture draws: new entities with their points and constraints, constructed from the given points and
    /// positions (see [`Shape`]).
    AddShape {
        /// The shape.
        shape: Shape<SketchRef>,
        /// Whether its entities are construction geometry; the diagonals of a centred rectangle always are.
        construction: bool,
    },
    /// A new constraint (e.g. Sketch 1 / Constraint 12), after checking that its entities have the kinds it needs. A
    /// continuity with a spline by control points starts the spline first ([`Sketch::start_continuity`]), raising its
    /// degree where its points are too few: the names of the points and legs that makes follow that of the constraint.
    /// A `Tangent` or a `Perpendicular` that names a spline through points is added as the relation of the leg of each
    /// end of the spline that lies on the other curve ([`Sketch::relate_spline_ends`]): the names of these relations
    /// come first, then those of what the edit made to hold them (a `PointOnCurve` of the end, its handle, its leg).
    AddConstraint {
        /// The condition.
        constraint: Constraint<SketchRef, SketchRef>,
    },
    /// Delete a constraint.
    RemoveConstraint {
        /// The constraint.
        constraint: SketchRef,
    },
    /// Delete an entity, every constraint that uses it, and those of its points nothing else uses afterwards; a point
    /// that ends no entity any more and that only `Symmetric` relates goes with these relations.
    RemoveEntity {
        /// The entity.
        entity: SketchRef,
    },
    /// Delete a point with what uses it, as `RemoveEntity` takes the constraints of its entity: every constraint on it,
    /// and every entity that needs the point (as `RemoveEntity` deletes it); one that does not, a spline with other fit
    /// points enough, goes on without it ([`EntityGeometry::without_point`]). A point of a derivation goes only with its
    /// derivation, and the origin stays.
    RemovePoint {
        /// The point.
        point: SketchRef,
    },
    /// Replace `remove` by `keep` everywhere and delete `remove`. The origin always stays; merging another
    /// point with it keeps the origin, whichever of the two is `keep`.
    MergePoints {
        /// The point that stays.
        keep: SketchRef,
        /// The point that goes.
        remove: SketchRef,
    },
    /// Split a curve with two ends at a point on it into two pieces.
    Split {
        /// The entity.
        entity: SketchRef,
        /// Where.
        at: SplitPlace<SketchRef>,
    },
    /// Cut an entity at its intersections with every other entity and delete the piece nearest to `pick`.
    Trim {
        /// The entity.
        entity: SketchRef,
        /// Where the user picked, in the coordinates of the sketch; z is discarded.
        pick: Vec3,
    },
    /// Extend a line, an arc or an open spline at one end up to its nearest intersection with `target`: the end point of
    /// a line or an arc moves there, a spline goes on through its old end, which stays, to a new one.
    Extend {
        /// The entity.
        entity: SketchRef,
        /// The end point of the entity to go on from.
        end: SketchRef,
        /// The entity it extends to.
        target: SketchRef,
    },
    /// Show the handle of an open spline at one of its ends: a new point where the derivative there puts it, H = P + D/3
    /// at the start and P − D/3 at the end, and its leg, a construction line from the end to it, so that the spline keeps
    /// its shape and ordinary relations hold the handle (the tangent by a `Parallel` or `Collinear` on the leg, the
    /// magnitude by a dimension of it). Creates the point, then the leg; nothing where the end has a handle already. The
    /// same in the planar and the spatial sketch.
    ShowHandle {
        /// The spline.
        entity: SketchRef,
        /// Its end point, the first or the last fit point.
        end: SketchRef,
    },
    /// Insert a point into a spline at the point of its curve nearest to `near` ([`Sketch::insert_spline_point`]): a fit
    /// point there, or a control point more by a knot there. Creates the new points of the spline, then its new legs.
    /// The same in the planar and the spatial sketch.
    InsertSplinePoint {
        /// The spline.
        entity: SketchRef,
        /// Where the user pointed, in the sketch's coordinates.
        near: Vec3,
    },
    /// Raise the degree of a spline by control points by one; its curve stays ([`Sketch::raise_spline_degree`]).
    /// Creates its new points, then its new legs.
    RaiseSplineDegree {
        /// The spline.
        entity: SketchRef,
    },
    /// Make a spline through points one by control points of the same curve, or the other way round
    /// ([`Sketch::convert_spline`]), or the parallel of a freeform curve in an offset one by control points of the user
    /// ([`crate::released`]). Creates its new points, then its new legs.
    ConvertSpline {
        /// The spline.
        entity: SketchRef,
    },
    /// Join two ends of curves by a bridge, a spline by control points with a continuity and a tension at each end
    /// ([`Sketch::bridge`]). Creates the spline, its new points, its legs and its constraints. The same in the planar
    /// and the spatial sketch.
    Bridge {
        /// The two ends, each a curve and one of its end points.
        ends: [BridgeEnd<SketchRef, SketchRef>; 2],
    },
    /// Round the corner of two Lines, Arcs or conics with a tangent Arc of `radius`. Distinct coincident ends of an
    /// unbranched corner merge at the selected Point. The corner stays on the supporting curves.
    /// Creates the Arc, its centre, its start (on the curve with the
    /// smaller ID), its middle and its end, then the two `Tangent`, the two `PointOnCurve` of the corner and the
    /// `Radius`. What was said of a whole segment (`EqualLength`, `Midpoint`) stays true of the sharp one: a Point held
    /// in the middle of a segment adds its relation to the curve. A shortened Arc with a referenced midpoint adds a new
    /// midpoint and a relation of the original Point to its circle. A shortened conic is the part of the same curve
    /// with a new apex and a new shoulder; its fullness (`Rho`) goes.
    Fillet {
        /// The corner point.
        corner: SketchRef,
        /// The radius of the arc, in mm.
        radius: f64,
    },
    /// Cut the corner of two lines straight. Distinct coincident ends of an unbranched corner merge at the selected
    /// point. The corner stays on the supporting lines, and the ends of the chamfer are held at their distances from
    /// it. Creates the line, its end on `first`, its end on the other line, then the two `PointOnCurve` of the corner,
    /// the first distance, and what holds the second end: `EqualDistance`, the second distance or the angle. What was
    /// said of a whole line stays true of the sharp one, as for `Fillet`.
    Chamfer {
        /// The corner point.
        corner: SketchRef,
        /// The line the first distance of `size` lies on.
        first: SketchRef,
        /// How the chamfer is measured.
        size: ChamferSize,
    },
    /// Mirror entities at a line of the sketch: each gets an image of its kind, an entity of its own that follows it by
    /// `Symmetric` per point and `EqualRadius` for a circle. A point on the line is shared by the source and the image
    /// and held on the line, sources that share points have images that share theirs, and what is its own image or has
    /// one already gets no other. Creates the images in the order of their sources in the sketch, each followed by its
    /// legs, then the new points, then the constraints. Only in a planar sketch.
    Mirror {
        /// The sources, at least one: entities whose points define them, so no text and no fixed curve.
        entities: Vec<SketchRef>,
        /// The line; it may be a source as well.
        line: SketchRef,
    },
    /// Repeat entities along one or two directions or about an axis ([`crate::SketchPattern`]): in a planar sketch
    /// about a point, in a spatial one about a line. Creates the pattern, then per direction the step, its new points
    /// (its end; of an arc its middle and its end, and before them its centre about a line), its direction and its
    /// dimension (of an arc the dimension alone). The instances are there for the next edit, by their names
    /// ([`Sketch::instance_name`]).
    AddPattern {
        /// The seeds, at least one: entities whose points define them, so no fixed curve. A conic brings its legs.
        seeds: Vec<SketchRef>,
        /// Where the instances lie; every step is new.
        layout: PatternSpec<SketchRef, SketchRef>,
        /// The expressions that the numbers of the layout follow, whose values they hold; none of a second number the
        /// layout does not have.
        expressions: PatternExpressions,
        /// The instances not to make, by their index from 1.
        skipped: Vec<(u32, u32)>,
    },
    /// Change what a pattern repeats, its numbers, what its steps span and what it skips; its kind stays. The spacing
    /// is the dimension of the step. Creates what new steps create, as `AddPattern` does.
    SetPattern {
        /// The pattern.
        pattern: SketchRef,
        /// The seeds from now on. A conic the pattern does not repeat yet brings its legs.
        seeds: Vec<SketchRef>,
        /// The layout from now on, with the steps it keeps and new ones.
        layout: PatternSpec<SketchRef, SketchRef>,
        /// The expressions that the numbers of the layout follow from now on, as for `AddPattern`: a number without one
        /// stops following any.
        expressions: PatternExpressions,
        /// The instances not to make from now on, by their index from 1.
        skipped: Vec<(u32, u32)>,
    },
    /// Delete a pattern with its instances and its steps; the seeds stay, and a point of an instance on which an entity
    /// of the user ends becomes a point of the user.
    RemovePattern {
        /// The pattern.
        pattern: SketchRef,
    },
    /// Make the instances of a pattern entities of the user, where they are and under their names, with everything on
    /// them, and delete the pattern and its steps, but for a step another pattern needs. Every instance gets the
    /// relations the seeds have among each other, but not their dimensions. Creates these relations.
    DissolvePattern {
        /// The pattern.
        pattern: SketchRef,
    },
    /// Change the value of a dimension; the constraint keeps its name. A typed value replaces an expression: a
    /// dimension that followed one ([`crate::SketchConstraint::expression`]) stops following it. Fills a gap: editing
    /// a dimension is the most frequent change of a sketch, and deleting and adding the constraint would give it a new
    /// name.
    SetValue {
        /// The dimension.
        constraint: SketchRef,
        /// The new value, checked against the range of the dimension (see [`Constraint::check_value`]).
        value: f64,
    },
    /// Set the value of a dimension to the value of an expression, as the kind of the dimension takes it
    /// ([`Constraint::number_kind`], [`pm_expression::NumberKind::accept`]), and the expression it follows
    /// afterwards ([`crate::SketchConstraint::expression`]): the expression where it names a variable, none where it
    /// names none and only its value counts. The constraint keeps its name.
    SetExpression {
        /// The dimension.
        constraint: SketchRef,
        /// The expression the dimension follows afterwards; none for none.
        expression: Option<Expression>,
        /// The value of the expression under the variables of the part, with its quantity.
        value: Value,
    },
    /// Change what a text shows (its string and font); the text keeps its name, its points and the constraints on
    /// them. Fills a gap: the user edits the string of a text, and deleting and adding it would give it a new name.
    SetText {
        /// The text.
        entity: SketchRef,
        /// What it shows now.
        content: Arc<TextContent>,
    },
    /// Place the label of a constraint (see [`crate::SketchConstraint::label`]). Fills a gap: the user moves a
    /// dimension's label; the geometry does not change.
    SetLabel {
        /// The constraint.
        constraint: SketchRef,
        /// The offset of the label from the anchor of the dimension, in the sketch's coordinates: finite, z = 0 in a
        /// planar sketch.
        label: Vec3,
    },
    /// A new derivation (e.g. Sketch 2 / Convert 1) with what it yields from its sources now, computed by whoever
    /// resolves them (see [`crate::derivation`]).
    AddDerivation {
        /// What it does with its sources; not the boundary, which a Surface Sketch makes with itself.
        kind: DerivationKind,
        /// The objects outside the sketch, at least one.
        sources: Vec<Reference>,
        /// Whether its entities are construction geometry.
        construction: bool,
        /// What it yields, with the invariants of [`Derived`].
        derived: Derived,
    },
    /// An offset of entities of the sketch itself, which goes with them ([`crate::OffsetSource`]). Creates the offset,
    /// its entities and its points.
    ///
    /// Refused with [`SketchError::WrongEntityKind`] for a source that is no curve, with
    /// [`SketchError::NotOffsettable`] for one that has no parallel at the distance.
    OffsetEntities {
        /// The entities, at least one; one given twice counts once, and a copy on another turn of a Surface Sketch
        /// stands for its original.
        sources: Vec<SketchRef>,
        /// How far, finite and not zero: positive outward of a closed chain and to the left of an open one, in the
        /// direction of its first entity.
        distance: f64,
        /// Whether the entities of the offset are construction geometry.
        construction: bool,
    },
    /// Change the distance of an offset of entities of the sketch. Refused with [`SketchError::NotOffsettable`] for a
    /// source that has no parallel there, with [`SketchError::WrongEntityKind`] for another derivation.
    SetOffsetDistance {
        /// The offset.
        offset: SketchRef,
        /// The new distance, as in [`SketchEdit::OffsetEntities`].
        distance: f64,
    },
    /// Delete a derivation with its entities and the constraints on them; a point of it the user still uses becomes
    /// a point of the user.
    RemoveDerivation {
        /// The derivation.
        derivation: SketchRef,
    },
    /// Hold a derivation: it keeps what it yields, fixed where it is, and no longer follows its sources (see
    /// [`crate::linked`]). Fills a gap: the user breaks the link of what the sketch took from outside. The constraints
    /// on it stay; an object it shares with derivations that go on following stays theirs, and it gets one of its own
    /// there. One that is held already is refused with [`SketchError::Held`], the boundary of a Surface Sketch with
    /// [`SketchError::Origin`]. An offset of entities of the sketch, which nothing outside holds, is taken over as a
    /// whole: its curves are the user's then, freeform ones as splines.
    HoldDerivation {
        /// The derivation.
        derivation: SketchRef,
    },
    /// Change what a derivation does within its kind, e.g. the distance of an offset, with what it yields from its
    /// sources then. Fills a gap: the user changes the distance of an offset afterwards. The derivation keeps its
    /// name, so what it still yields keeps its names and the constraints on them (see [`crate::derivation`]). A held
    /// derivation, which has no sources, is refused with [`SketchError::Held`].
    SetDerivationKind {
        /// The derivation.
        derivation: SketchRef,
        /// What it does now, of the same token as before (see [`DerivationKind::token`]), an offset with the same rule
        /// for its sides ([`DerivationKind::in_place_of`]).
        kind: DerivationKind,
        /// What it yields then, with the invariants of [`Derived`].
        derived: Derived,
    },
}

/// The kind of an offset of entities of the sketch by `distance`; no area beside its sources says where it goes.
///
/// # Preconditions
/// `distance` is finite and not zero.
fn offset_by(distance: f64) -> DerivationKind {
    DerivationKind::offset(distance, OffsetSides::LeftOfOrder).expect("an offset has a finite distance not zero")
}

impl Sketch {
    /// Applies a batch of edits in their order, then solves once and analyses once. Returns the new sketch and, per
    /// edit, the names it created (see [`SketchEdit`]). With no edits, solves and analyses the sketch as it is, e.g.
    /// at the end of a drag.
    ///
    /// A relation at a point of two curves goes with that point: where the batch leaves a tangency or a continuity
    /// without the point it is formulated at (the constraint that held the point on a curve was removed, or the point
    /// itself), the relation is removed with it ([`Sketch::release_relations`]), as a constraint goes with its entity.
    ///
    /// # Preconditions
    /// Every [`SketchRef::Created`] refers to an earlier edit of the batch and to an object it created; positions
    /// are finite; the new kind of a derivation has the token of its old one; an expression is given only for a number
    /// of instances the pattern has.
    ///
    /// # Errors
    /// The first error of an edit (see the single methods), or of the solve: [`SketchError::Overconstrained`] with
    /// the contradicting constraints, [`SketchError::Against`] with those of this sketch that a constraint contradicts
    /// which a tool of the batch made ([`Sketch::told`]), [`SketchError::NotConverged`], also with a new continuity that
    /// holds in a cusp alone ([`Sketch::new_cusp`]). Underdetermined is no error.
    /// Where an entity that has a size has none with the edits, [`SketchError::Overconstrained`] with the constraints
    /// that hold it at nothing or [`SketchError::Degenerate`] with the entity ([`Sketch::collapsing`]), and so where a
    /// curve is lost with them, e.g. a spline that would run back on itself. Where a constraint of the edits takes the
    /// direction of a line without a length, [`SketchError::NoDirection`] ([`Sketch::undirected`]). Where a curve of a
    /// Surface Sketch comes to lie over itself, [`SketchError::OverlapsItself`] ([`Sketch::winding`]). A piece the
    /// batch cut off an entity of this sketch is not there after a refusal: the error names the entity.
    ///
    /// # Cost
    /// The edits (each O(1) to O(entities + constraints)), one solve and one QR decomposition of the Jacobian,
    /// O(m · n²).
    pub fn edit(&self, edits: &[SketchEdit]) -> Result<(Sketch, Vec<Vec<Name>>), SketchError> {
        let mut work = self.clone();
        self.edited(&mut work, edits).map_err(|refusal| {
            let refusal = match refusal {
                SketchError::NotOffsettable(source) => SketchError::NotOffsettable(self.known_source(source, &work)),
                other => other,
            };
            refusal.map_names(|name| self.uncut(self.known(name, &work)))
        })
    }

    /// The source `name` of an offset of entities of `work`, a working copy of this sketch, or where only that has it,
    /// as the arc of a new fillet, the first source of the offset that this sketch has. The name itself for any other
    /// object.
    ///
    /// # Cost
    /// O(sources of the offsets).
    fn known_source(&self, name: Name, work: &Sketch) -> Name {
        let is_known = |name: &Name| self.object(&self.uncut(self.known(name.clone(), work))).is_ok();
        if is_known(&name) {
            return name;
        }
        let Ok(SketchObject::Entity(source)) = work.object(&name) else {
            return name;
        };
        let offsets = work.own_offsets().into_iter().map(|id| &work.derivation(id).own);
        let mut beside = offsets.filter(|own| own.iter().any(|s| s.entity == source)).flatten();
        beside
            .find_map(|s| Some(&work.try_entity(s.entity)?.name).filter(|name| is_known(name)))
            .map_or(name, Name::clone)
    }

    /// The name this sketch has the object under that `work`, a working copy of it, calls `name`: an edit gives what it
    /// takes over from a pattern or an offset another one. The name itself for an object only the working copy has.
    ///
    /// # Cost
    /// Two lookups in the index.
    fn known(&self, name: Name, work: &Sketch) -> Name {
        let had = work
            .object(&name)
            .ok()
            .and_then(|object| self.known_as(object).cloned());
        match self.object(&name) {
            Ok(_) => name,
            Err(_) => had.unwrap_or(name),
        }
    }

    /// The object of this sketch that a piece named `piece` was cut off, through pieces of pieces; the name itself for
    /// an object of this sketch and for one that no object of it was cut into.
    ///
    /// # Cost
    /// O(log n) per piece of a piece.
    pub(crate) fn uncut(&self, piece: Name) -> Name {
        let mut whole = &piece;
        while self.object(whole).is_err() {
            match whole.body() {
                NameBody::Linked { base, .. } => whole = base,
                _ => return piece,
            }
        }
        whole.clone()
    }

    /// [`Sketch::edit`] by way of the working copy `work`, a clone of this sketch, whose objects an error names.
    fn edited(&self, work: &mut Sketch, edits: &[SketchEdit]) -> Result<(Sketch, Vec<Vec<Name>>), SketchError> {
        let created = self.apply_to(work, edits)?;
        let solved = solve(work, self.into(), &[], Diagnosis::Conflicts).map_err(|refusal| {
            self.undirected(work)
                .unwrap_or_else(|| self.told(refusal, work, edits, &created))
        })?;
        if let Some(refusal) = self.collapsing(work, &solved, edits, &created) {
            return Err(refusal);
        }
        if let Some(refusal) = self.undirected(&solved.sketch) {
            return Err(refusal);
        }
        if let Some(cusp) = solved.sketch.new_cusp(self) {
            return Err(SketchError::NotConverged(Some(cusp.clone())));
        }
        if let Some(refusal) = self.winding(&solved.sketch) {
            return Err(refusal);
        }
        Ok((solved.analyzed(), created))
    }

    /// Makes `edits` in the working copy `work`, a clone of this sketch, without solving it. Returns per edit the names
    /// of what it created.
    ///
    /// # Errors
    /// The first error of an edit (see the single methods).
    ///
    /// # Cost
    /// The edits, each O(1) to O(entities + constraints), and after one that takes a pattern away that of
    /// [`Sketch::settle_patterns`]; with another distance of an offset that of [`Sketch::move_offsets_alone`].
    fn apply_to(&self, work: &mut Sketch, edits: &[SketchEdit]) -> Result<Vec<Vec<Name>>, SketchError> {
        let mut created: Vec<Vec<Name>> = Vec::with_capacity(edits.len());
        for edit in edits {
            let patterns: Vec<PatternId> = work.patterns().map(|(id, _)| id).collect();
            let names = work.apply(edit, &created)?;
            created.push(names);
            // The next edit finds no instance of a pattern that is gone.
            if work.has_lost_one_of(&patterns) {
                work.settle_patterns()?;
            }
        }
        work.release_relations();
        let moved = work.moved_since(self);
        work.lay_out_steps(self);
        if work.settle_followers()? {
            // A relation on an instance that went, or that stands on other points now, may have lost its contact.
            work.release_relations();
        }
        work.settle_copies()?;
        work.lay_out_followers(&moved, self);
        work.move_offsets_alone(self);
        Ok(created)
    }

    /// The sketch solved with other values of its dimensions, for a regeneration, e.g. of an instance of a pattern that
    /// varies them. As [`Sketch::edit`] with a [`SketchEdit::SetValue`] each, except that it is not refused where an
    /// entity can only have no size with them: nobody is there to take a refusal, and what needs the entity says that
    /// it fails.
    ///
    /// # Parameters
    /// - `values`: the dimensions by name, each with its new value.
    ///
    /// # Errors
    /// Those of [`Sketch::with_values`] and of [`Sketch::solve`]; [`SketchError::Overconstrained`] or
    /// [`SketchError::NoDirection`] where a line loses its length whose direction a constraint takes
    /// ([`Sketch::lost_direction`]).
    ///
    /// # Cost
    /// That of [`Sketch::edit`].
    ///
    /// # Examples
    /// ```
    /// use pm_numerics::Vec3;
    /// use pm_sketch::{Constraint, Sketch, SketchObject, ValueConstraint};
    /// # use pm_geometry::Frame;
    /// # use pm_naming::{Name, Token};
    ///
    /// # let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
    /// # let sketch = Sketch::new(Name::numbered(None, Token::Sketch, 1), frame);
    /// let (sketch, a) = sketch.add_point(Vec3::new(0.0, 0.0, 0.0))?;
    /// let (sketch, b) = sketch.add_point(Vec3::new(10.0, 0.0, 0.0))?;
    /// let distance = ValueConstraint::PointPointDistance { a: a.clone(), b: b.clone(), value: 10.0 };
    /// let (sketch, distance) = sketch.add_constraint(Constraint::Value(distance))?;
    /// let varied = sketch.solved_with_values(&[(distance, 25.0)])?;
    /// let at = |name| match varied.object(name) {
    ///     Ok(SketchObject::Point(p)) => varied.point(p).position,
    ///     _ => unreachable!(),
    /// };
    /// assert!((at(&a).dist(at(&b)) - 25.0).abs() < 1e-6);
    /// # Ok::<(), pm_sketch::SketchError>(())
    /// ```
    pub fn solved_with_values(&self, values: &[(Name, f64)]) -> Result<Sketch, SketchError> {
        let edits: Vec<SketchEdit> = values
            .iter()
            .map(|(name, value)| SketchEdit::SetValue {
                constraint: SketchRef::Name(name.clone()),
                value: *value,
            })
            .collect();
        let mut work = self.clone();
        self.apply_to(&mut work, &edits)?;
        let solved = solve(&work, self.into(), &[], Diagnosis::Conflicts)?;
        match work.lost_direction(self, &solved) {
            Some(error) => Err(error),
            None => Ok(solved.analyzed()),
        }
    }

    /// Offsets entities of the sketch by `distance`: curves beside them that go with them and whose distance can be
    /// changed ([`SketchEdit::OffsetEntities`]).
    ///
    /// # Parameters
    /// - `sources`: the entities, each once.
    /// - `distance`: how far, positive outward of a closed chain and to the left of an open one.
    ///
    /// # Returns
    /// The sketch and the names of the offset, its entities and its points.
    ///
    /// # Preconditions
    /// There is a source; `distance` is finite and not zero.
    ///
    /// # Errors
    /// [`SketchError::Unknown`] or [`SketchError::WrongEntityKind`] for a name that is no curve of the sketch;
    /// [`SketchError::NotOffsettable`] for one that has no parallel at the distance; [`SketchError::PlanarOnly`] in a
    /// spatial sketch; those of the solve ([`Sketch::edit`]).
    ///
    /// # Cost
    /// That of [`Sketch::edit`] and a fit per freeform curve.
    ///
    /// # Examples
    /// ```
    /// use pm_numerics::Vec3;
    /// use pm_sketch::{EntityGeometry, LineEntity, Sketch, SketchObject};
    /// # use pm_geometry::Frame;
    /// # use pm_naming::{Name, Token};
    ///
    /// # let sketch = Sketch::new(Name::numbered(None, Token::Sketch, 1), Frame::WORLD);
    /// let (sketch, start) = sketch.add_point(Vec3::ZERO)?;
    /// let (sketch, end) = sketch.add_point(Vec3::new(10.0, 0.0, 0.0))?;
    /// let line = EntityGeometry::Line(LineEntity { start, end: end.clone() });
    /// let (sketch, line) = sketch.add_entity(line, false)?;
    /// let (sketch, names) = sketch.offset_entities(&[line], 2.0)?;
    ///
    /// // The offset goes with the line.
    /// let sketch = sketch.drag(&end, Vec3::new(0.0, 10.0, 0.0))?;
    /// let at = |name| match sketch.object(name) {
    ///     Ok(SketchObject::Point(p)) => sketch.point(p).position,
    ///     _ => unreachable!(),
    /// };
    /// assert!(at(&names[2]).dist(Vec3::new(-2.0, 0.0, 0.0)) < 1e-6);
    /// assert!(at(&names[3]).dist(Vec3::new(-2.0, 10.0, 0.0)) < 1e-6);
    /// # Ok::<(), pm_sketch::SketchError>(())
    /// ```
    pub fn offset_entities(&self, sources: &[Name], distance: f64) -> Result<(Sketch, Vec<Name>), SketchError> {
        let (sketch, mut created) = self.edit(&[SketchEdit::OffsetEntities {
            sources: sources.iter().cloned().map(SketchRef::Name).collect(),
            distance,
            construction: false,
        }])?;
        Ok((sketch, created.remove(0)))
    }

    /// Adds a point and returns its name, e.g. Sketch 1 / Point 7. Its z is discarded.
    ///
    /// # Errors
    /// Those of the solve (see [`Sketch::edit`]).
    pub fn add_point(&self, position: Vec3) -> Result<(Sketch, Name), SketchError> {
        self.single(SketchEdit::AddPoint { position })
    }

    /// Adds an entity on existing points. It is named after the sketch, its kind and the next number of its kind,
    /// e.g. Sketch 1 / Line 4.
    ///
    /// # Errors
    /// [`SketchError::Unknown`] or [`SketchError::WrongEntityKind`] for a name that is no point of the sketch;
    /// [`SketchError::WrongEntityKind`] with the name it would have for a fixed curve or a fixed plane, which only a
    /// derivation yields (or the sketch, for the planes of its frame);
    /// [`SketchError::Degenerate`] if points that must differ are the same or a radius is not above the linear
    /// resolution; those of the solve.
    pub fn add_entity(
        &self,
        geometry: EntityGeometry<Name>,
        construction: bool,
    ) -> Result<(Sketch, Name), SketchError> {
        self.single(SketchEdit::AddEntity {
            geometry: geometry.map(|n| SketchRef::Name(n.clone())),
            construction,
        })
    }

    /// Adds a constraint, e.g. Sketch 1 / Constraint 12.
    ///
    /// # Errors
    /// [`SketchError::Unknown`] for a name of no object; [`SketchError::WrongEntityKind`] if an entity has not the
    /// kind the constraint needs (e.g. a circle for `Parallel`; for `CurvatureContinuous` and `G3` see
    /// [`GeometricConstraint::CurvatureContinuous`]; for `Tangent` with a fixed curve a line or an arc with a point on
    /// it: an end they share, or a point a constraint holds on one of them; for `Perpendicular`, which needs a line,
    /// see [`GeometricConstraint::Perpendicular`]); [`SketchError::NoSharedEnd`] for a `Tangent` or a `Perpendicular`
    /// with an arc in a spatial sketch that shares no end with the other curve;
    /// [`SketchError::NotOnEntity`] for a `Tangent` or a `Perpendicular` with a spline through points none of whose
    /// ends lies on the other curve; [`SketchError::OutOfRange`] for a value outside the range of the dimension
    /// (see [`Constraint::check_value`]); those of the solve, e.g. [`SketchError::Overconstrained`].
    pub fn add_constraint(&self, constraint: Constraint<Name, Name>) -> Result<(Sketch, Name), SketchError> {
        self.single(SketchEdit::AddConstraint {
            constraint: constraint.map(|n| SketchRef::Name(n.clone()), |n| SketchRef::Name(n.clone())),
        })
    }

    /// Deletes a constraint.
    ///
    /// # Errors
    /// [`SketchError::Unknown`] or [`SketchError::WrongEntityKind`] if the name is no constraint; those of the
    /// solve.
    pub fn remove_constraint(&self, constraint: &Name) -> Result<Sketch, SketchError> {
        self.single_without_names(SketchEdit::RemoveConstraint {
            constraint: SketchRef::Name(constraint.clone()),
        })
    }

    /// Deletes an entity, every constraint that uses it, and those of its points that afterwards no entity and no
    /// constraint but `Symmetric` uses, with these relations: the image of a point that ends nothing says nothing. A
    /// point the user created on its own, one something else still uses, or one of a derivation stays.
    ///
    /// # Errors
    /// [`SketchError::Unknown`] or [`SketchError::WrongEntityKind`] if the name is no entity; [`SketchError::Derived`]
    /// for an entity of a derivation, which goes only with its derivation; those of the solve.
    pub fn remove_entity(&self, entity: &Name) -> Result<Sketch, SketchError> {
        self.single_without_names(SketchEdit::RemoveEntity {
            entity: SketchRef::Name(entity.clone()),
        })
    }

    /// Replaces `remove` by `keep` in every entity and constraint and deletes `remove`. Merging a point with itself
    /// changes nothing. A held point ([`Sketch::is_held`]: the origin or a point of a derivation) always stays,
    /// whichever of the two it is, so that e.g. the end of a line drawn onto a vertex of the model becomes the point of
    /// the derivation there.
    ///
    /// # Errors
    /// [`SketchError::Unknown`] or [`SketchError::WrongEntityKind`] if a name is no point;
    /// [`SketchError::Degenerate`] if an entity would use one point twice where it needs two (both ends of a line);
    /// [`SketchError::Derived`] with the point of a derivation if both points are held; those of the solve.
    pub fn merge_points(&self, keep: &Name, remove: &Name) -> Result<Sketch, SketchError> {
        self.single_without_names(SketchEdit::MergePoints {
            keep: SketchRef::Name(keep.clone()),
            remove: SketchRef::Name(remove.clone()),
        })
    }

    /// Splits a curve with two ends (a line, an arc, an arc of an ellipse, a conic, an open spline) at `at` into two
    /// pieces of the same shape and returns their names in the order along the entity. The pieces are named after the
    /// original with a link `Piece` and a new number from the counter of pieces; the original is deleted. Its points
    /// stay, but for the apex and the shoulder of a conic, whose pieces have their own; two line pieces get
    /// `Collinear`, two pieces of a conic `Tangent`; constraints on the carrier go to the first piece, those at an end
    /// point to the piece that has it; `EqualLength`, `Midpoint`, `ArcAngle` and `Rho` on the original, whose extent no
    /// piece has, go.
    ///
    /// # Parameters
    /// - `entity`: the curve.
    /// - `at`: a point on it, or a position whose nearest point on it becomes a new point.
    ///
    /// # Returns
    /// The sketch and the names of the two pieces.
    ///
    /// # Errors
    /// [`SketchError::WrongEntityKind`] for a closed curve (it has no ends to split between), a point entity or a text;
    /// [`SketchError::Derived`] for an entity of a derivation but an offset, of which it becomes one of the user
    /// ([`crate::released`]);
    /// [`SketchError::NotOnEntity`] if the point lies farther than the linear resolution from the entity;
    /// [`SketchError::Degenerate`] if it lies, or the nearest point, at an end; those of the solve.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::Frame;
    /// use pm_naming::{Name, Token};
    /// use pm_numerics::Vec3;
    /// use pm_sketch::{EntityGeometry, LineEntity, Sketch, SplitPlace};
    ///
    /// let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("x is not parallel to z");
    /// let sketch = Sketch::new(Name::numbered(None, Token::Sketch, 1), frame);
    /// let (sketch, start) = sketch.add_point(Vec3::ZERO)?;
    /// let (sketch, end) = sketch.add_point(Vec3::new(10.0, 0.0, 0.0))?;
    /// let (sketch, line) = sketch.add_entity(EntityGeometry::Line(LineEntity { start, end }), false)?;
    /// // Picked beside the line: the point of the line nearest to the pick becomes the end of both pieces.
    /// let (split, pieces) = sketch.split(&line, SplitPlace::Nearest(Vec3::new(4.0, 0.1, 0.0)))?;
    /// assert_eq!(pieces.len(), 2);
    /// assert_eq!(split.points().count(), sketch.points().count() + 1);
    /// # Ok::<(), pm_sketch::SketchError>(())
    /// ```
    pub fn split(&self, entity: &Name, at: SplitPlace<Name>) -> Result<(Sketch, Vec<Name>), SketchError> {
        let at = match at {
            SplitPlace::At(point) => SplitPlace::At(SketchRef::Name(point)),
            SplitPlace::Nearest(position) => SplitPlace::Nearest(position),
        };
        let (sketch, mut created) = self.edit(&[SketchEdit::Split {
            entity: SketchRef::Name(entity.clone()),
            at,
        }])?;
        let mut names = created.remove(0);
        names.truncate(SPLIT_PIECES);
        Ok((sketch, names))
    }

    /// Cuts the entity at its intersections with every other entity and with itself and deletes the piece nearest to
    /// `pick`; what stays keeps its shape. The new ends get `PointOnCurve` on the entity that cuts there, if it takes
    /// that constraint. An end that is cut off and stays, because a constraint is on it or it is held where it is, gets
    /// `PointOnCurve` on the piece that is left, if that takes it, so that what held the entity through it holds the
    /// piece; an end that only another entity ends on is let go.
    ///
    /// # Errors
    /// [`SketchError::WrongEntityKind`] for a point entity or a text; [`SketchError::Derived`] for an entity of a
    /// derivation but an offset, of which it becomes one of the user ([`crate::released`]);
    /// [`SketchError::NoIntersection`] if nothing cuts a curve with ends between them, or a closed one in two places;
    /// [`SketchError::IntersectionFailed`]; those of the solve.
    pub fn trim(&self, entity: &Name, pick: Vec3) -> Result<Sketch, SketchError> {
        self.single_without_names(SketchEdit::Trim {
            entity: SketchRef::Name(entity.clone()),
            pick,
        })
    }

    /// Extends a line, an arc or an open spline at `end` up to its nearest intersection with `target`; the new end gets
    /// `PointOnCurve` on `target` where the target takes that constraint: on a spline, which takes none, it is free.
    /// A line and an arc go on along their line and their circle, and their end point moves; a spline keeps its shape
    /// and goes on from its old end, straight from a natural one and with its curvature fading out from any other, to a
    /// new end point.
    ///
    /// # Errors
    /// [`SketchError::WrongEntityKind`] if the entity is none of these or the target no curve;
    /// [`SketchError::Derived`] for an entity of a derivation but an offset, of which it becomes one of the user
    /// ([`crate::released`]), or for a line or an arc with the end if that is a point of another one;
    /// [`SketchError::Origin`] if that end is the origin; [`SketchError::NotOnEntity`] if `end` is no end of the
    /// entity; [`SketchError::NoIntersection`] if the extension meets the target nowhere; those of the solve.
    pub fn extend(&self, entity: &Name, end: &Name, target: &Name) -> Result<Sketch, SketchError> {
        self.single_without_names(SketchEdit::Extend {
            entity: SketchRef::Name(entity.clone()),
            end: SketchRef::Name(end.clone()),
            target: SketchRef::Name(target.clone()),
        })
    }

    /// Changes the value of a dimension; the constraint keeps its name, so references to regions and the user's
    /// view of the dimension survive.
    ///
    /// # Errors
    /// [`SketchError::Unknown`] for a name of no object; [`SketchError::WrongEntityKind`] if it is no dimension;
    /// [`SketchError::OutOfRange`] for a value outside the range of the dimension (see [`Constraint::check_value`]);
    /// those of the solve.
    pub fn set_value(&self, constraint: &Name, value: f64) -> Result<Sketch, SketchError> {
        self.single_without_names(SketchEdit::SetValue {
            constraint: SketchRef::Name(constraint.clone()),
            value,
        })
    }

    /// The sketch with the values of the named dimensions set and nothing else changed: nothing is solved, the analysis
    /// stays that of the last structural change, and no point moves. Fills a gap: the variables of a part set the
    /// values of the dimensions they drive into a sketch feature, which solves with them when it regenerates, from the
    /// positions it stores: as these are still those of the last solve, it tells what the change does to a conic, a
    /// cut corner or a curve that leaves another one.
    ///
    /// # Parameters
    /// - `values`: the dimensions by name, each with its new value in the unit of the dimension (mm, rad, plain).
    ///
    /// # Returns
    /// The sketch with the new values.
    ///
    /// # Errors
    /// [`SketchError::Unknown`] for a name of no object; [`SketchError::WrongEntityKind`] for one that is no dimension;
    /// [`SketchError::OutOfRange`] for a value outside the range of its dimension (see [`Constraint::check_value`]).
    /// The sketch is left as it was.
    ///
    /// # Cost
    /// O(log n) per name to find it, and the copy of the changed constraints.
    ///
    /// # Examples
    /// ```
    /// use pm_numerics::Vec3;
    /// use pm_sketch::{Constraint, Sketch, SketchObject, ValueConstraint};
    /// # use pm_geometry::Frame;
    /// # use pm_naming::{Name, Token};
    ///
    /// # let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
    /// # let sketch = Sketch::new(Name::numbered(None, Token::Sketch, 1), frame);
    /// let (sketch, a) = sketch.add_point(Vec3::new(0.0, 0.0, 0.0))?;
    /// let (sketch, b) = sketch.add_point(Vec3::new(10.0, 0.0, 0.0))?;
    /// let distance = Constraint::Value(ValueConstraint::PointPointDistance { a, b: b.clone(), value: 10.0 });
    /// let (sketch, d) = sketch.add_constraint(distance)?;
    /// let changed = sketch.with_values(&[(d.clone(), 25.0)])?;
    /// // The value changes; the point stays where it was until the sketch is solved.
    /// let SketchObject::Constraint(c) = changed.object(&d)? else { unreachable!() };
    /// assert_eq!(changed.constraint(c).constraint.value(), Some(25.0));
    /// let SketchObject::Point(p) = changed.object(&b)? else { unreachable!() };
    /// assert_eq!(changed.point(p).position, sketch.point(p).position);
    /// # Ok::<(), pm_sketch::SketchError>(())
    /// ```
    pub fn with_values(&self, values: &[(Name, f64)]) -> Result<Sketch, SketchError> {
        let mut sketch = self.clone();
        for (name, value) in values {
            sketch.put_value(name, *value)?;
        }
        Ok(sketch)
    }

    /// The sketch with the expressions of the named dimensions set or removed and nothing else changed: no value, no
    /// point, no analysis. Fills a gap: a variable of the part is renamed, which rewrites the expressions that name it
    /// and changes no value, so the sketch is not solved again.
    ///
    /// # Parameters
    /// - `expressions`: the dimensions by name, each with its new expression or none.
    ///
    /// # Returns
    /// The sketch with the new expressions.
    ///
    /// # Errors
    /// [`SketchError::Unknown`] for a name of no object; [`SketchError::WrongEntityKind`] for an expression on a name
    /// that is no dimension. The sketch is left as it was.
    ///
    /// # Cost
    /// O(log n) per name to find it, and the copy of the changed constraints.
    ///
    /// # Examples
    /// ```
    /// use pm_expression::Expression;
    /// use pm_numerics::Vec3;
    /// use pm_sketch::{Constraint, Sketch, SketchObject, ValueConstraint};
    /// # use pm_geometry::Frame;
    /// # use pm_naming::{Name, Token};
    ///
    /// # let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
    /// # let sketch = Sketch::new(Name::numbered(None, Token::Sketch, 1), frame);
    /// let (sketch, a) = sketch.add_point(Vec3::new(0.0, 0.0, 0.0))?;
    /// let (sketch, b) = sketch.add_point(Vec3::new(10.0, 0.0, 0.0))?;
    /// let distance = Constraint::Value(ValueConstraint::PointPointDistance { a, b, value: 10.0 });
    /// let (sketch, d) = sketch.add_constraint(distance)?;
    /// let width = Expression::parse("=width").expect("an expression");
    /// let driven = sketch.with_expressions(&[(d.clone(), Some(width.clone()))])?;
    /// let SketchObject::Constraint(c) = driven.object(&d)? else { unreachable!() };
    /// assert_eq!(driven.constraint(c).expression, Some(width));
    /// # Ok::<(), pm_sketch::SketchError>(())
    /// ```
    pub fn with_expressions(&self, expressions: &[(Name, Option<Expression>)]) -> Result<Sketch, SketchError> {
        let mut sketch = self.clone();
        for (name, expression) in expressions {
            sketch.put_expression(name, expression.clone())?;
        }
        Ok(sketch)
    }

    /// Sets the expression of the dimension `name` or removes it, the one place of this rule.
    ///
    /// # Errors
    /// [`SketchError::Unknown`] for a name of no object; [`SketchError::WrongEntityKind`] for a name that is no
    /// constraint, or an expression on a constraint without a value.
    fn put_expression(&mut self, name: &Name, expression: Option<Expression>) -> Result<(), SketchError> {
        let id = self.constraint_id(name)?;
        if expression.is_some() && self.constraint(id).constraint.value().is_none() {
            return Err(SketchError::WrongEntityKind(name.clone()));
        }
        self.set_expression(id, expression);
        Ok(())
    }

    /// Sets the value of the dimension `name`, the one place of this rule. No point moves.
    ///
    /// # Errors
    /// [`SketchError::Unknown`] for a name of no object; [`SketchError::WrongEntityKind`] for one that is no dimension;
    /// [`SketchError::OutOfRange`] for a value outside the range of the dimension.
    fn put_value(&mut self, name: &Name, value: f64) -> Result<(), SketchError> {
        let id = self.constraint_id(name)?;
        let changed = self
            .constraint(id)
            .constraint
            .with_value(value)
            .ok_or(SketchError::WrongEntityKind(name.clone()))?;
        changed.check_value()?;
        self.set_constraint(id, changed);
        Ok(())
    }

    /// Changes what the text `entity` shows; it keeps its name and its points.
    ///
    /// # Errors
    /// [`SketchError::Unknown`] for a name of no object; [`SketchError::WrongEntityKind`] if it is no text; those of
    /// the solve.
    pub fn set_text(&self, entity: &Name, content: Arc<TextContent>) -> Result<Sketch, SketchError> {
        self.single_without_names(SketchEdit::SetText {
            entity: SketchRef::Name(entity.clone()),
            content,
        })
    }

    /// A batch of one edit that creates one name.
    fn single(&self, edit: SketchEdit) -> Result<(Sketch, Name), SketchError> {
        let (sketch, mut created) = self.edit(&[edit])?;
        let name = created.remove(0).remove(0);
        Ok((sketch, name))
    }

    /// A batch of one edit whose names are not returned.
    fn single_without_names(&self, edit: SketchEdit) -> Result<Sketch, SketchError> {
        self.edit(&[edit]).map(|(sketch, _)| sketch)
    }

    /// The name a reference to an object without copies on other turns denotes (a constraint, a derivation).
    ///
    /// # Errors
    /// [`SketchError::NoOtherTurn`] for a reference on another turn, which only points and entities have.
    fn reference(&self, r: &SketchRef, created: &[Vec<Name>]) -> Result<Name, SketchError> {
        match r {
            SketchRef::Name(name) => Ok(name.clone()),
            SketchRef::Created { edit, index } => {
                assert!(
                    *edit < created.len() && *index < created[*edit].len(),
                    "a reference to an object created in the batch names an earlier edit and one of its objects, got \
                     edit {edit}, object {index}"
                );
                Ok(created[*edit][*index].clone())
            }
            SketchRef::OnTurn { of, .. } => Err(SketchError::NoOtherTurn(self.reference(of, created)?)),
        }
    }

    /// The point a reference denotes; on another turn its copy there, made where it does not exist yet.
    ///
    /// # Errors
    /// [`SketchError::Unknown`] or [`SketchError::WrongEntityKind`] for a name that is no point of the sketch;
    /// [`SketchError::NoOtherTurn`] for another turn of a sketch that does not go around.
    fn resolve_point(&mut self, r: &SketchRef, created: &[Vec<Name>]) -> Result<SketchPointId, SketchError> {
        match r {
            SketchRef::OnTurn { of, turn } => {
                let of = self.resolve_point(of, created)?;
                self.point_on_turn(of, *turn)
            }
            SketchRef::Name(_) | SketchRef::Created { .. } => self.point_id(&self.reference(r, created)?),
        }
    }

    /// The entity a reference denotes; on another turn its copy there, made where it does not exist yet.
    ///
    /// # Errors
    /// [`SketchError::Unknown`] or [`SketchError::WrongEntityKind`] for a name that is no entity of the sketch;
    /// [`SketchError::NoOtherTurn`] for another turn of a sketch that does not go around;
    /// [`SketchError::WrongEntityKind`] for a text or a plane of a frame on another turn.
    fn resolve_entity(&mut self, r: &SketchRef, created: &[Vec<Name>]) -> Result<EntityId, SketchError> {
        match r {
            SketchRef::OnTurn { of, turn } => {
                let of = self.resolve_entity(of, created)?;
                self.entity_on_turn(of, *turn)
            }
            SketchRef::Name(_) | SketchRef::Created { .. } => self.entity_id(&self.reference(r, created)?),
        }
    }

    /// The entities a tool makes images of.
    ///
    /// # Errors
    /// [`SketchError::SourceOutside`] for a name of no object of the sketch; those of [`Sketch::resolve_entity`].
    fn resolve_sources(&mut self, sources: &[SketchRef], created: &[Vec<Name>]) -> Result<Vec<EntityId>, SketchError> {
        sources
            .iter()
            .map(|source| {
                self.resolve_entity(source, created).map_err(|error| match error {
                    SketchError::Unknown(name) => SketchError::SourceOutside(name),
                    other => other,
                })
            })
            .collect()
    }

    /// The layout of a pattern on the objects its references denote.
    ///
    /// # Errors
    /// Those of [`Sketch::resolve_point`] and [`Sketch::resolve_entity`].
    fn resolve_pattern(
        &mut self,
        layout: &PatternSpec<SketchRef, SketchRef>,
        created: &[Vec<Name>],
    ) -> Result<PatternSpec<SketchPointId, EntityId>, SketchError> {
        // Every reference is resolved first, since on another turn its copy is made.
        let (mut points, mut entities) = (Vec::new(), Vec::new());
        layout.try_map(
            |p| {
                points.push(p.clone());
                Ok::<_, SketchError>(())
            },
            |e| {
                entities.push(e.clone());
                Ok(())
            },
        )?;
        let points: Vec<SketchPointId> = points
            .iter()
            .map(|p| self.resolve_point(p, created))
            .collect::<Result<_, _>>()?;
        let entities: Vec<EntityId> = entities
            .iter()
            .map(|e| self.resolve_entity(e, created))
            .collect::<Result<_, _>>()?;
        let (mut points, mut entities) = (points.into_iter(), entities.into_iter());
        layout.try_map(
            |_| Ok(points.next().expect("one point per reference")),
            |_| Ok(entities.next().expect("one entity per reference")),
        )
    }

    /// Applies one edit to this working copy and returns the names it created.
    fn apply(&mut self, edit: &SketchEdit, created: &[Vec<Name>]) -> Result<Vec<Name>, SketchError> {
        let point = |s: &mut Sketch, r: &SketchRef| s.resolve_point(r, created);
        let entity = |s: &mut Sketch, r: &SketchRef| s.resolve_entity(r, created);
        match edit {
            SketchEdit::AddPoint { position } => Ok(vec![self.insert_point(*position).1]),
            SketchEdit::AddEntity { geometry, construction } => {
                let geometry = geometry.try_map(|r| point(self, r))?;
                match geometry {
                    EntityGeometry::FixedCurve(_) | EntityGeometry::FixedPlane(_) => {
                        return Err(SketchError::WrongEntityKind(self.new_entity_name(geometry.token())));
                    }
                    EntityGeometry::Point(_)
                    | EntityGeometry::Line(_)
                    | EntityGeometry::Circle(_)
                    | EntityGeometry::Arc(_)
                    | EntityGeometry::Ellipse(_)
                    | EntityGeometry::EllipticalArc(_)
                    | EntityGeometry::Conic(_)
                    | EntityGeometry::InterpolatingSpline(_)
                    | EntityGeometry::ControlPointSpline(_)
                    | EntityGeometry::Text(_) => {}
                }
                self.add_checked_entity(geometry, *construction)
            }
            SketchEdit::AddShape { shape, construction } => {
                let shape = shape.try_map(|r| point(self, r))?;
                self.insert_shape(&shape, *construction)
            }
            SketchEdit::AddConstraint { constraint } => {
                // Every reference resolved first (on another turn its copy made), then the constraint mapped onto them.
                let mut points = Vec::new();
                for r in constraint.points() {
                    let id = point(self, &r)?;
                    points.push((r, id));
                }
                let mut entities = Vec::new();
                for r in constraint.entities() {
                    let id = entity(self, &r)?;
                    entities.push((r, id));
                }
                fn found<T: Copy>(resolved: &[(SketchRef, T)], r: &SketchRef) -> T {
                    resolved
                        .iter()
                        .find(|(s, _)| s == r)
                        .map(|&(_, id)| id)
                        .expect("every reference of the constraint was resolved")
                }
                let constraint = constraint.try_map(
                    |r| Ok::<_, SketchError>(found(&points, r)),
                    |r| Ok::<_, SketchError>(found(&entities, r)),
                )?;
                if let Some(made) = self.relate_spline_ends(&constraint)? {
                    return Ok(made);
                }
                self.check_constraint(&constraint)?;
                self.refuse_own_center(&constraint, |p| p)?;
                self.refuse_own_leg(&constraint)?;
                let raised = self.start_continuity(&constraint);
                let mut made = vec![self.insert_constraint(constraint).1];
                made.extend(raised);
                Ok(made)
            }
            SketchEdit::RemoveConstraint { constraint } => {
                let id = self.constraint_id(&self.reference(constraint, created)?)?;
                self.delete_constraint(id);
                Ok(Vec::new())
            }
            SketchEdit::RemoveEntity { entity: e } => {
                let id = entity(self, e)?;
                let patterns: Vec<_> = self.patterns_of_step(id).collect();
                match self.entity(id).instance {
                    Some(instance) => self.skip_instance(instance),
                    None if !patterns.is_empty() => patterns.into_iter().for_each(|p| self.remove_pattern(p)),
                    None => {
                        self.refuse_derived(id)?;
                        self.delete_entity(id);
                    }
                }
                Ok(Vec::new())
            }
            SketchEdit::RemovePoint { point: p } => {
                let id = point(self, p)?;
                self.delete_point(id)?;
                Ok(Vec::new())
            }
            SketchEdit::MergePoints { keep, remove } => {
                let (keep, remove) = (point(self, keep)?, point(self, remove)?);
                self.merge(keep, remove)?;
                Ok(Vec::new())
            }
            SketchEdit::Split { entity: e, at } => {
                let (e, at) = (entity(self, e)?, at.try_map(|p| point(self, p))?);
                let e = self.own_entity(e)?;
                self.refuse_derived(e)?;
                self.split_entity(e, at)
            }
            SketchEdit::Trim { entity: e, pick } => {
                let e = entity(self, e)?;
                let e = self.own_entity(e)?;
                self.refuse_derived(e)?;
                self.trim_entity(e, *pick)
            }
            SketchEdit::Extend { entity: e, end, target } => {
                let (e, end, target) = (entity(self, e)?, point(self, end)?, entity(self, target)?);
                let own = self.own_entity(e)?;
                // An entity of an instance that is its own target is that of the user in its place there as well.
                let (e, target) = (own, if target == e { own } else { target });
                self.refuse_derived(e)?;
                let geometry = &self.entity(e).geometry;
                // A spline goes on from its end, which stays where it is; the end of any other entity moves.
                let end = if geometry.is_spline() {
                    end
                } else if (self.point(end).instance.is_some() || self.is_of_offset(end)) && geometry.ends_at(&end) {
                    self.detach_end(e, end)
                } else {
                    self.refuse_held(end)?;
                    end
                };
                self.extend_entity(e, end, target)
            }
            SketchEdit::Fillet { corner, radius } => {
                let corner = point(self, corner)?;
                self.fillet_corner(corner, *radius)
            }
            SketchEdit::Chamfer { corner, first, size } => {
                let (corner, first) = (point(self, corner)?, entity(self, first)?);
                self.chamfer_corner(corner, first, *size)
            }
            SketchEdit::Mirror { entities, line } => {
                let line = entity(self, line)?;
                self.refuse_spatial(Some(line))?;
                let sources = self.resolve_sources(entities, created)?;
                self.mirror(&sources, line)
            }
            SketchEdit::ShowHandle { entity: e, end } => {
                let (e, end) = (entity(self, e)?, point(self, end)?);
                self.refuse_instance(e)?;
                self.show_handle(e, end)
            }
            SketchEdit::InsertSplinePoint { entity: e, near } => {
                let e = entity(self, e)?;
                self.refuse_instance(e)?;
                self.own_entity(e)?;
                self.refuse_derived(e)?;
                self.insert_spline_point(e, *near)
            }
            SketchEdit::RaiseSplineDegree { entity: e } => {
                let e = entity(self, e)?;
                self.refuse_instance(e)?;
                self.own_entity(e)?;
                self.refuse_derived(e)?;
                self.raise_spline_degree(e)
            }
            SketchEdit::ConvertSpline { entity: e } => {
                let e = entity(self, e)?;
                self.refuse_instance(e)?;
                if let (Some(_), EntityGeometry::FixedCurve(_)) = (self.offset_of(e), &self.entity(e).geometry) {
                    // A parallel is no spline yet: taken over it is one by control points.
                    return self.own_offset_entity(e);
                }
                self.refuse_derived(e)?;
                self.convert_spline(e)
            }
            SketchEdit::Bridge { ends } => {
                let mut resolved = Vec::with_capacity(ends.len());
                for end in ends {
                    resolved.push(BridgeEnd {
                        curve: entity(self, &end.curve)?,
                        contact: match &end.contact {
                            BridgeContact::End(p) => BridgeContact::End(point(self, p)?),
                            &BridgeContact::Near { near, flip } => BridgeContact::Near { near, flip },
                        },
                        continuity: end.continuity,
                        tension: end.tension,
                    });
                }
                let [a, b] = [resolved[0], resolved[1]];
                self.bridge([a, b])
            }
            SketchEdit::AddPattern {
                seeds,
                layout,
                expressions,
                skipped,
            } => {
                let seeds = self.resolve_sources(seeds, created)?;
                let layout = self.resolve_pattern(layout, created)?;
                self.add_pattern(&seeds, &layout, expressions, skipped)
            }
            SketchEdit::SetPattern {
                pattern,
                seeds,
                layout,
                expressions,
                skipped,
            } => {
                let id = self.pattern_id(&self.reference(pattern, created)?)?;
                let seeds = self.resolve_sources(seeds, created)?;
                let layout = self.resolve_pattern(layout, created)?;
                self.set_pattern(id, &seeds, &layout, expressions, skipped)
            }
            SketchEdit::RemovePattern { pattern } => {
                let id = self.pattern_id(&self.reference(pattern, created)?)?;
                self.remove_pattern(id);
                Ok(Vec::new())
            }
            SketchEdit::DissolvePattern { pattern } => {
                let id = self.pattern_id(&self.reference(pattern, created)?)?;
                self.dissolve_pattern(id)
            }
            SketchEdit::SetValue { constraint, value } => {
                let name = self.reference(constraint, created)?;
                self.put_value(&name, *value)?;
                self.put_expression(&name, None)?;
                Ok(Vec::new())
            }
            SketchEdit::SetExpression {
                constraint,
                expression,
                value,
            } => {
                let name = self.reference(constraint, created)?;
                let id = self.constraint_id(&name)?;
                let kind = self
                    .constraint(id)
                    .constraint
                    .number_kind()
                    .ok_or_else(|| SketchError::WrongEntityKind(name.clone()))?;
                let accepted = kind.accept(*value).map_err(|error| match error {
                    ExpressionError::WrongQuantity { found } => SketchError::WrongQuantity {
                        dimension: name.clone(),
                        found,
                    },
                    other => {
                        unreachable!("the kind of a dimension takes every finite real value of its quantity: {other:?}")
                    }
                })?;
                let Number::Real(accepted) = accepted else {
                    unreachable!("a dimension is no count")
                };
                self.put_value(&name, accepted)?;
                self.put_expression(&name, expression.clone())?;
                Ok(Vec::new())
            }
            SketchEdit::SetText { entity: e, content } => {
                let id = entity(self, e)?;
                self.refuse_instance(id)?;
                let EntityGeometry::Text(text) = &self.entity(id).geometry else {
                    return Err(SketchError::WrongEntityKind(self.entity(id).name.clone()));
                };
                let changed = EntityGeometry::Text(TextEntity {
                    content: content.clone(),
                    ..text.clone()
                });
                self.set_geometry(id, changed);
                Ok(Vec::new())
            }
            SketchEdit::SetLabel { constraint, label } => {
                assert!(
                    label.is_finite()
                        && (self.space() == SketchSpace::Spatial
                            || compare_exact(label.z, 0.0, "a coordinate as given, checked against the precondition")
                                == Ordering::Equal),
                    "the label of a dimension lies in the space of its sketch, got {label:?}"
                );
                let id = self.constraint_id(&self.reference(constraint, created)?)?;
                self.set_label(id, Some(*label));
                Ok(Vec::new())
            }
            SketchEdit::AddDerivation {
                kind,
                sources,
                construction,
                derived,
            } => {
                assert!(
                    *kind != DerivationKind::Boundary,
                    "the boundary of a Surface Sketch is made with the sketch"
                );
                match kind.space() {
                    Some(SketchSpace::Planar) => self.refuse_spatial(None)?,
                    Some(SketchSpace::Spatial) => self.refuse_planar(kind.token())?,
                    None => {}
                }
                self.add_derivation(*kind, sources.clone(), *construction, derived)
            }
            SketchEdit::OffsetEntities {
                sources,
                distance,
                construction,
            } => {
                self.refuse_spatial(None)?;
                let sources = self.resolve_sources(sources, created)?;
                self.add_own_offset(offset_by(*distance), &sources, *construction)
            }
            SketchEdit::SetOffsetDistance { offset, distance } => {
                let id = self.derivation_id(&self.reference(offset, created)?)?;
                if self.derivation(id).own_distance().is_none() {
                    return Err(SketchError::WrongEntityKind(self.derivation(id).name.clone()));
                }
                self.set_own_offset(id, offset_by(*distance))?;
                Ok(Vec::new())
            }
            SketchEdit::RemoveDerivation { derivation } => {
                let id = self.derivation_id(&self.reference(derivation, created)?)?;
                if self.boundary() == Some(id) {
                    return Err(SketchError::Origin);
                }
                self.remove_derivation(id);
                Ok(Vec::new())
            }
            SketchEdit::HoldDerivation { derivation } => {
                let id = self.followed_derivation(derivation, created)?;
                match self.derivation(id).own_distance() {
                    Some(_) => self.own_whole_offset(id)?,
                    None => self.hold_derivation(id),
                }
                Ok(Vec::new())
            }
            SketchEdit::SetDerivationKind {
                derivation,
                kind,
                derived,
            } => {
                let id = self.followed_derivation(derivation, created)?;
                self.set_derivation_kind(id, *kind, derived)?;
                Ok(Vec::new())
            }
        }
    }

    /// The derivation a reference names that follows its sources.
    ///
    /// # Errors
    /// Those of the reference; [`SketchError::Origin`] for the boundary of a Surface Sketch, [`SketchError::Held`] for
    /// a held derivation.
    fn followed_derivation(&self, derivation: &SketchRef, created: &[Vec<Name>]) -> Result<DerivationId, SketchError> {
        let id = self.derivation_id(&self.reference(derivation, created)?)?;
        if self.boundary() == Some(id) {
            return Err(SketchError::Origin);
        }
        match self.derivation(id) {
            held if held.held => Err(SketchError::Held(held.name.clone())),
            _ => Ok(id),
        }
    }

    /// Adds an entity with a new name after checking that it is not degenerate.
    pub(crate) fn add_checked_entity(
        &mut self,
        geometry: EntityGeometry<SketchPointId>,
        construction: bool,
    ) -> Result<Vec<Name>, SketchError> {
        let name = self.new_entity_name(geometry.token());
        let id = self.insert_checked_entity(name.clone(), geometry, construction)?;
        let mut names = vec![name];
        names.extend(self.add_legs(id));
        Ok(names)
    }

    /// Appends an entity with this name after checking that it is not degenerate ([`EntityGeometry::is_degenerate`]):
    /// a circle needs a radius above the linear resolution, a line or an arc distinct points. The check of every
    /// entity an edit or a derivation makes.
    ///
    /// # Preconditions
    /// The name is new in the sketch; the radius of a circle is finite.
    ///
    /// # Errors
    /// [`SketchError::PlanarOnly`] with the name for a circle, an ellipse, a conic or a text in a spatial sketch;
    /// [`SketchError::Degenerate`] with the name if the entity is degenerate.
    pub(crate) fn insert_checked_entity(
        &mut self,
        name: Name,
        geometry: EntityGeometry<SketchPointId>,
        construction: bool,
    ) -> Result<EntityId, SketchError> {
        self.refuse_unplaced(&name, &geometry)?;
        if geometry.is_degenerate() {
            return Err(SketchError::Degenerate(name));
        }
        Ok(self.insert_entity(name, geometry, construction))
    }

    /// Appends an entity of a sketch that is read, as [`Sketch::insert_checked_entity`] does, but with the size it has:
    /// a solve may have left a circle no radius, as it may put the ends of a line on each other. The sketch says so
    /// where it needs the curve ([`Sketch::entity_curve`]), after the reading as before.
    ///
    /// # Preconditions
    /// As for [`Sketch::insert_checked_entity`].
    ///
    /// # Errors
    /// Those of [`Sketch::insert_checked_entity`], for a circle only with a negative radius.
    pub(crate) fn insert_stored_entity(
        &mut self,
        name: Name,
        geometry: EntityGeometry<SketchPointId>,
        construction: bool,
    ) -> Result<EntityId, SketchError> {
        self.refuse_unplaced(&name, &geometry)?;
        let refused = match &geometry {
            EntityGeometry::Circle(c) => {
                compare_exact(c.radius, 0.0, "a stored radius against the least one there is") == Ordering::Less
            }
            other => other.is_degenerate(),
        };
        if refused {
            return Err(SketchError::Degenerate(name));
        }
        Ok(self.insert_entity(name, geometry, construction))
    }

    /// Refuses an entity of a kind this sketch cannot have, whatever its points.
    ///
    /// # Preconditions
    /// The radius of a circle is finite.
    ///
    /// # Errors
    /// [`SketchError::PlanarOnly`] with the name for a circle, an ellipse or a text in a spatial sketch.
    fn refuse_unplaced(&self, name: &Name, geometry: &EntityGeometry<SketchPointId>) -> Result<(), SketchError> {
        if let EntityGeometry::Circle(c) = geometry {
            assert!(c.radius.is_finite(), "a circle has a finite radius, got {}", c.radius);
        }
        match (self.space(), geometry) {
            (SketchSpace::Planar, _)
            | (
                SketchSpace::Spatial,
                EntityGeometry::Point(_)
                | EntityGeometry::Line(_)
                | EntityGeometry::Arc(_)
                | EntityGeometry::InterpolatingSpline(_)
                | EntityGeometry::ControlPointSpline(_)
                | EntityGeometry::FixedCurve(_)
                | EntityGeometry::FixedPlane(_),
            ) => Ok(()),
            (
                SketchSpace::Spatial,
                EntityGeometry::Circle(_)
                | EntityGeometry::Ellipse(_)
                | EntityGeometry::EllipticalArc(_)
                | EntityGeometry::Conic(_)
                | EntityGeometry::Text(_),
            ) => Err(SketchError::PlanarOnly(Some(name.clone()))),
        }
    }

    /// Refuses an operation that exists only in the plane (a mirror, a derivation other than Convert, which projects
    /// into the plane) in a spatial sketch.
    ///
    /// # Errors
    /// [`SketchError::PlanarOnly`] with the name of `entity`, if given, in a spatial sketch.
    fn refuse_spatial(&self, entity: Option<EntityId>) -> Result<(), SketchError> {
        match self.space() {
            SketchSpace::Planar => Ok(()),
            SketchSpace::Spatial => Err(SketchError::PlanarOnly(entity.map(|e| self.entity(e).name.clone()))),
        }
    }

    /// Refuses what exists only in a spatial sketch (a plane taken into it) in a planar one.
    ///
    /// # Errors
    /// [`SketchError::SpatialOnly`] in a planar sketch, with the name a new object of the kind `kind` would have.
    fn refuse_planar(&mut self, kind: Token) -> Result<(), SketchError> {
        match self.space() {
            SketchSpace::Spatial => Ok(()),
            SketchSpace::Planar => Err(SketchError::SpatialOnly(self.new_entity_name(kind))),
        }
    }

    /// Puts a handle at `at` for the end point `end` of a spline: a new point there and its leg, a construction line
    /// from the end to it, so that ordinary relations hold the handle (a `Parallel` or `Collinear` on the leg for the
    /// tangent, a dimension of it for the magnitude). Returns the point and the leg, and their names.
    ///
    /// # Preconditions
    /// `at` is finite and lies off `end` by more than the linear resolution.
    pub(crate) fn put_handle(&mut self, end: SketchPointId, at: Vec3) -> (SketchPointId, EntityId, [Name; 2]) {
        let (handle, point) = self.insert_point(at);
        let (leg, name) = self.insert_leg([end, handle]);
        (handle, leg, [point, name])
    }

    /// Inserts a leg from `pair[0]` to `pair[1]`: a construction line between them. Returns it and its name.
    ///
    /// # Preconditions
    /// The points differ.
    pub(crate) fn insert_leg(&mut self, pair: [SketchPointId; 2]) -> (EntityId, Name) {
        let name = self.new_entity_name(Token::Line);
        let geometry = EntityGeometry::Line(LineEntity {
            start: pair[0],
            end: pair[1],
        });
        (self.insert_entity(name.clone(), geometry, true), name)
    }

    /// The leg on `pair`: a construction line that joins its two points, in either direction; the first of several
    /// ([`Sketch::legs_on`]).
    ///
    /// # Cost
    /// O(points of all entities), as [`Sketch::entities_on_point`].
    pub(crate) fn leg(&self, pair: [SketchPointId; 2]) -> Option<EntityId> {
        self.legs_on(pair).next()
    }

    /// The construction lines that join the two points of `pair`, in either direction, ascending: more than one where
    /// points of two splines with legs of their own were merged.
    ///
    /// # Cost
    /// O(points of all entities), as [`Sketch::entities_on_point`].
    fn legs_on(&self, pair: [SketchPointId; 2]) -> impl Iterator<Item = EntityId> + '_ {
        let on = self.entities_on_point(pair[0]).into_iter();
        on.filter(move |&e| self.entity(e).construction && self.is_line_between(e, pair))
    }

    /// Whether the entity `line` is a line between the two points of `pair`, in either direction.
    pub(crate) fn is_line_between(&self, line: EntityId, [a, b]: [SketchPointId; 2]) -> bool {
        match &self.entity(line).geometry {
            EntityGeometry::Line(l) => [[a, b], [b, a]].contains(&[l.start, l.end]),
            _ => false,
        }
    }

    /// The first spline or conic other than `entity` that has a leg on `pair` ([`EntityGeometry::leg_pairs`]).
    ///
    /// # Cost
    /// O(points of all entities).
    pub(crate) fn curve_with_leg(&self, [a, b]: [SketchPointId; 2], entity: EntityId) -> Option<EntityId> {
        self.entities_on_point(a).into_iter().find(|&e| {
            let pairs = self.entity(e).geometry.leg_pairs();
            e != entity && pairs.into_iter().any(|pair| pair == [a, b] || pair == [b, a])
        })
    }

    /// The legs the spline or the conic `entity` has ([`EntityGeometry::leg_pairs`], [`Sketch::leg`]); none for any other
    /// kind.
    ///
    /// # Cost
    /// O(legs · points of all entities).
    pub(crate) fn legs_of(&self, entity: EntityId) -> Vec<EntityId> {
        let pairs = self.entity(entity).geometry.leg_pairs();
        pairs.into_iter().filter_map(|pair| self.leg(pair)).collect()
    }

    /// Adds the legs the spline or the conic `entity` lacks ([`EntityGeometry::leg_pairs`]): a construction line on
    /// each of its pairs that no construction line joins yet. Returns their names; none for any other kind.
    ///
    /// # Cost
    /// O(legs · entities on a point).
    pub(crate) fn add_legs(&mut self, entity: EntityId) -> Vec<Name> {
        let pairs = self.entity(entity).geometry.leg_pairs();
        let mut names = Vec::new();
        for pair in pairs {
            if self.leg(pair).is_none() {
                names.push(self.insert_leg(pair).1);
            }
        }
        names
    }

    /// Deletes the legs of `entity` on `pairs` (as [`Sketch::delete_entity`] deletes an entity), each pair's first one;
    /// the last one on a pair stays for another spline or conic that has a leg there.
    ///
    /// # Cost
    /// O(pairs · points of all entities), and that of the deletions.
    pub(crate) fn delete_legs(&mut self, entity: EntityId, pairs: &[[SketchPointId; 2]]) {
        for &pair in pairs {
            let mut legs = self.legs_on(pair);
            let (first, is_last) = (legs.next(), legs.next().is_none());
            drop(legs);
            if let Some(leg) = first
                && !(is_last && self.curve_with_leg(pair, entity).is_some())
            {
                self.delete_entity(leg);
            }
        }
    }

    /// Shows the handle of the open spline `entity` at its end point `end` ([`SketchEdit::ShowHandle`]): returns the
    /// names of the new point and of its leg, none where the end has a handle already.
    ///
    /// # Errors
    /// [`SketchError::WrongEntityKind`] for an entity that is no open spline; [`SketchError::NotOnEntity`] for a point
    /// that is none of its ends; [`SketchError::Degenerate`] for a spline whose derivative at the end does not reach
    /// beyond the linear resolution in a third.
    pub(crate) fn show_handle(&mut self, entity: EntityId, end: SketchPointId) -> Result<Vec<Name>, SketchError> {
        let e = self.entity(entity).clone();
        let (EntityGeometry::InterpolatingSpline(spline), Some((first, last))) = (&e.geometry, e.geometry.ends())
        else {
            return Err(SketchError::WrongEntityKind(e.name));
        };
        let k = if end == first {
            0
        } else if end == last {
            1
        } else {
            return Err(SketchError::NotOnEntity {
                point: self.point(end).name.clone(),
                entity: e.name,
            });
        };
        if spline.handles()[k].is_some() {
            return Ok(Vec::new());
        }
        let curve = self
            .entity_curve(entity)?
            .ok_or_else(|| SketchError::WrongEntityKind(e.name.clone()))?;
        let derivative = curve.curve.derivative(if k == 0 { curve.t0 } else { curve.t1 });
        let at = self.point(end).position;
        let place = InterpolatingSplineEntity::handle_place(k, at, derivative);
        if !beyond_resolution((place - at).length()) {
            return Err(SketchError::Degenerate(e.name));
        }
        let (handle, _, names) = self.put_handle(end, place);
        let mut handles = [spline.handles()[0].copied(), spline.handles()[1].copied()];
        handles[k] = Some(handle);
        let geometry = EntityGeometry::InterpolatingSpline(InterpolatingSplineEntity {
            ends: CubicEnds::Open(handles),
            ..spline.clone()
        });
        self.set_geometry(entity, geometry);
        Ok(names.to_vec())
    }

    /// Deletes an entity on every turn (its copies on other turns of a Surface Sketch with it), its constraints and its
    /// points that nothing uses afterwards. The legs of a spline and of a conic go with it
    /// ([`EntityGeometry::leg_pairs`]): they shape nothing else; so do its handles, control points and its apex, where
    /// nothing else uses them.
    pub(crate) fn delete_entity(&mut self, id: EntityId) {
        for copy in self.copies_of_entity(id) {
            self.delete_entity(copy);
        }
        // A copy on another turn has no legs of its own: the copies of the legs of its original are copies themselves,
        // and those of an entity of an instance are repeated only as seeds.
        let legs = match (self.entity(id).copy, self.entity(id).instance) {
            (Some(_), _) | (_, Some(_)) => Vec::new(),
            (None, None) => self.entity(id).geometry.leg_pairs(),
        };
        self.delete_legs(id, &legs);
        for c in self.constraints_on_entity(id) {
            self.delete_constraint(c);
        }
        let points = self.entity(id).geometry.points();
        self.remove_entity_only(id);
        self.remove_unused(&points);
    }

    /// Deletes a point: of an instance by skipping every instance that has it, with what else is on it
    /// ([`Sketch::delete_point_and_uses`]); every other one as [`Sketch::delete_own_point`].
    ///
    /// # Errors
    /// Those of [`Sketch::delete_own_point`] for a point of no instance.
    pub(crate) fn delete_point(&mut self, id: SketchPointId) -> Result<(), SketchError> {
        if self.point(id).instance.is_none() {
            return self.delete_own_point(id);
        }
        for e in self.entities_on_point(id) {
            if let Some(instance) = self.entity(e).instance {
                self.skip_instance(instance);
            }
        }
        self.delete_point_and_uses(id);
        Ok(())
    }

    /// Deletes a point of the user on every turn (its copies on other turns of a Surface Sketch with it), the entities
    /// that need it there (each as [`Sketch::delete_entity`] deletes it) and the constraints on it; the other entities
    /// on it go on without it ([`EntityGeometry::without_point`]), their copies with them.
    ///
    /// # Errors
    /// [`SketchError::Derived`] for a point of a derivation or a copy, [`SketchError::Origin`] for the origin: they
    /// are held where they are ([`Sketch::is_held`]); [`SketchError::NoOtherTurn`] if the point has copies in a
    /// sketch that no longer goes around, whose copies of entities cannot follow.
    fn delete_own_point(&mut self, id: SketchPointId) -> Result<(), SketchError> {
        self.refuse_held(id)?;
        let copies = self.copies_of_point(id);
        self.delete_point_and_uses(id);
        for copy in copies {
            // The copies of the entities that went on without the point follow them; what else is on the copy goes
            // with it as on the point.
            for e in self.entities_on_point(copy) {
                if self.entity(e).copy.is_some() {
                    self.recopy(e)?;
                }
            }
            if self.has_point(copy) {
                self.delete_point_and_uses(copy);
            }
        }
        Ok(())
    }

    /// Deletes the point, the entities that need it and the constraints on it; the other entities on it go on without
    /// it. Its copies on other turns stay.
    fn delete_point_and_uses(&mut self, id: SketchPointId) {
        // The points of the entities on it, of which those nothing uses afterwards go, whatever the order of the
        // entities: a spline that goes on without its end point no longer uses the handle of that end. An entity gone
        // with another one (the leg of a handle with its spline) is passed.
        let mut touched: Vec<SketchPointId> = Vec::new();
        for e in self.entities_on_point(id) {
            if !self.has_entity(e) {
                continue;
            }
            touched.extend(self.entity(e).geometry.points());
            match self.entity(e).geometry.without_point(&id) {
                // The legs on the point go with it as lines without it; the spline gets those of its new pairs.
                Some(rest) => {
                    self.set_geometry(e, rest);
                    self.add_legs(e);
                }
                None => self.delete_entity(e),
            }
        }
        touched.retain(|&p| p != id && self.has_point(p));
        self.remove_unused(&touched);
        // Deleting the last entity on it removes the point unless a constraint still holds it.
        if self.has_point(id) {
            for c in self.constraints_on_point(id) {
                self.delete_constraint(c);
            }
            self.remove_point(id);
        }
    }

    /// Replaces `remove` by `keep` everywhere and deletes `remove`; a held point among them stays.
    ///
    /// # Errors
    /// [`SketchError::Derived`] for two held points, [`SketchError::FollowsSeed`] if the one that would go is of an
    /// instance of a pattern; [`SketchError::Degenerate`] for an entity whose points would coincide, itself or as an
    /// image of them, or that would run through its own centre ([`Sketch::refuse_own_center`]), and with `remove` for a
    /// point and its own copy on another turn or its own image in an instance, which never lie at one place. The sketch
    /// is of no use after an error.
    pub(crate) fn merge(&mut self, keep: SketchPointId, remove: SketchPointId) -> Result<(), SketchError> {
        if keep == remove {
            return Ok(());
        }
        if self.root_of(keep) == self.root_of(remove) {
            return Err(SketchError::Degenerate(self.point(remove).name.clone()));
        }
        let (keep, remove) = match (self.is_held(keep), self.is_held(remove)) {
            (true, true) => {
                let held = if remove == self.origin() { keep } else { remove };
                self.refuse_held(held)?;
                unreachable!("the origin is refused by the other point, every other held point by itself");
            }
            (false, true) => (remove, keep),
            (true, false) | (false, false) => (keep, remove),
        };
        let swap = |p| if p == remove { keep } else { p };
        for c in [keep, remove].into_iter().flat_map(|p| self.constraints_on_point(p)) {
            self.refuse_own_center(&self.constraint(c).constraint, swap)?;
        }
        // The images of the two points become one with them.
        let on_turns = self.on_every_turn(remove).into_iter().map(|(p, _)| p);
        let replaced: Vec<SketchPointId> = on_turns
            .flat_map(|p| std::iter::once(p).chain(self.instances_behind(p)))
            .collect();
        let changed: Vec<EntityId> = replaced.into_iter().flat_map(|p| self.entities_on_point(p)).collect();
        self.replace_point(keep, remove);
        match changed.into_iter().find(|&e| self.entity(e).geometry.is_degenerate()) {
            Some(e) => Err(SketchError::Degenerate(self.entity(e).name.clone())),
            None => Ok(()),
        }
    }

    /// Refuses a point on the curve whose centre it is, with the points of both as `renamed` names them: only a curve
    /// of no size runs through its own centre, so the solve could do nothing but take its size from it.
    ///
    /// Asked where a user relates or merges points, not where a sketch is read: one that has such a relation opens.
    ///
    /// # Errors
    /// [`SketchError::Degenerate`] with the curve.
    fn refuse_own_center(
        &self,
        constraint: &Constraint<SketchPointId, EntityId>,
        renamed: impl Fn(SketchPointId) -> SketchPointId,
    ) -> Result<(), SketchError> {
        if let Constraint::Geometric(GeometricConstraint::PointOnCurve { point, curve }) = *constraint {
            let e = self.entity(curve);
            if e.geometry.center().is_some_and(|&c| renamed(c) == renamed(point)) {
                return Err(SketchError::Degenerate(e.name.clone()));
            }
        }
        Ok(())
    }

    /// Refuses a relation of direction of a spline by control points with a leg of its own, as one of a spline through
    /// points is refused ([`Sketch::relate_spline_ends`]): the leg is its tangent already, never across it, and is
    /// shaped by the points a continuity would move.
    ///
    /// Asked where a user relates two curves, not where a sketch is read: one that has such a relation opens.
    ///
    /// # Errors
    /// [`SketchError::WrongEntityKind`] with the leg.
    fn refuse_own_leg(&self, constraint: &Constraint<SketchPointId, EntityId>) -> Result<(), SketchError> {
        let Some([curve_a, curve_b]) = constraint.meeting_curves() else {
            return Ok(());
        };
        for (spline, leg) in [(curve_a, curve_b), (curve_b, curve_a)] {
            let geometry = &self.entity(spline).geometry;
            if matches!(geometry, EntityGeometry::ControlPointSpline(_))
                && geometry
                    .leg_pairs()
                    .into_iter()
                    .any(|pair| self.entity(leg).construction && self.is_line_between(leg, pair))
            {
                return Err(SketchError::WrongEntityKind(self.entity(leg).name.clone()));
            }
        }
        Ok(())
    }

    /// The point where two curves meet so that continuity takes them by their derivatives: an end they share, else an end
    /// of the one that a `CurveFraction` holds inside the other (the contact of a bridge there), where the parameter of
    /// the other is known. An end that lies on the other curve in another way is none, as its parameter there is not
    /// known.
    ///
    /// # Returns
    /// The point, of several the first along `a`, then along `b`; none if the curves do not meet.
    ///
    /// # Cost
    /// O(constraints).
    pub(crate) fn meeting_point(&self, a: EntityId, b: EntityId) -> Option<SketchPointId> {
        let kind = |e: EntityId| &self.entity(e).geometry;
        kind(a).shared_end(kind(b)).or_else(|| {
            [(a, b), (b, a)].into_iter().find_map(|(x, y)| {
                let (start, end) = kind(x).ends()?;
                [start, end].into_iter().find(|&p| self.fraction_of(p, y).is_some())
            })
        })
    }

    /// Whether two curves meet where continuity takes them by their derivatives ([`Sketch::meeting_point`]).
    ///
    /// # Cost
    /// O(constraints).
    pub(crate) fn meet(&self, a: EntityId, b: EntityId) -> bool {
        self.meeting_point(a, b).is_some()
    }

    /// Whether a relation that the solver formulates at a point of both its curves has that point, its contact:
    ///
    /// - a curvature continuity, a G3, and a tangency with a spline by control points: where the two meet
    ///   ([`Sketch::meet`]);
    /// - a tangency of a fixed curve or of a conic with another curve, and a line across one: their common point
    ///   ([`Sketch::common_point`]);
    /// - a line across a spline by control points: an end the two share;
    /// - a tangency of an arc in a spatial sketch and a line across one, where one anywhere on it is not formulated: an
    ///   end the two share.
    ///
    /// Every other constraint needs none and has it. A contact is an end the curves share or a point a constraint
    /// holds on a curve, so a relation can lose it when that constraint or the point goes.
    ///
    /// # Preconditions
    /// The entities of the constraint have the kinds it takes ([`Sketch::check_constraint`]).
    ///
    /// # Cost
    /// O(points of the curves · constraints) for a relation at a point, O(1) otherwise.
    pub(crate) fn has_contact(&self, constraint: &Constraint<SketchPointId, EntityId>) -> bool {
        use GeometricConstraint as G;
        let spline = |e: EntityId| matches!(self.entity(e).geometry, EntityGeometry::ControlPointSpline(_));
        let at_point = |e: EntityId| {
            matches!(
                self.entity(e).geometry,
                EntityGeometry::FixedCurve(_) | EntityGeometry::Conic(_)
            )
        };
        let share_end =
            |a: EntityId, b: EntityId| self.entity(a).geometry.shared_end(&self.entity(b).geometry).is_some();
        let arc = |e: EntityId| matches!(self.entity(e).geometry, EntityGeometry::Arc(_));
        match *constraint {
            Constraint::Geometric(G::Tangent { curve_a, curve_b } | G::Perpendicular { curve_a, curve_b }) => {
                if spline(curve_a) || spline(curve_b) {
                    match constraint.smooth_joint() {
                        Some(_) => self.meet(curve_a, curve_b),
                        None => share_end(curve_a, curve_b),
                    }
                } else if at_point(curve_a) || at_point(curve_b) {
                    self.common_point(curve_a, curve_b).is_some()
                } else {
                    match self.space() {
                        SketchSpace::Spatial if arc(curve_a) || arc(curve_b) => share_end(curve_a, curve_b),
                        SketchSpace::Spatial | SketchSpace::Planar => true,
                    }
                }
            }
            Constraint::Geometric(G::CurvatureContinuous { curve_a, curve_b } | G::G3 { curve_a, curve_b }) => {
                self.meet(curve_a, curve_b)
            }
            Constraint::Geometric(_) | Constraint::Value(_) => true,
        }
    }

    /// Removes the relations that have lost their contact ([`Sketch::has_contact`]), ascending by ID: the point they
    /// were formulated at is no longer held on both curves, so they have nothing left to hold.
    ///
    /// # Cost
    /// O(constraints) and, per relation at a point, the cost of [`Sketch::has_contact`].
    pub(crate) fn release_relations(&mut self) {
        let lost: Vec<ConstraintId> = self
            .constraints()
            .filter(|(_, c)| !self.has_contact(&c.constraint))
            .map(|(id, _)| id)
            .collect();
        for id in lost {
            self.delete_constraint(id);
        }
    }

    /// Checks a constraint that comes from outside the sketch (an edit or a file): its value lies in its range, and
    /// every entity has the kind it needs. A relation at a point of two curves is checked against the sketch as it
    /// is: the constraint that holds the point is in it already.
    ///
    /// # Errors
    /// [`SketchError::OutOfRange`] for a value outside the range of its dimension (see [`Constraint::check_value`]),
    /// [`SketchError::WrongEntityKind`] with the name of an entity of the wrong kind, [`SketchError::OnlyTangent`] with
    /// a spline through points in a G2 or G3, [`SketchError::Degenerate`] with a fixed curve that a `Midpoint` names
    /// and whose length does not converge, so that it has no middle; those of [`Sketch::refuse_linked_parallel`] for
    /// every constraint but a point on a curve.
    pub(crate) fn check_constraint(&self, constraint: &Constraint<SketchPointId, EntityId>) -> Result<(), SketchError> {
        use GeometricConstraint as G;
        constraint.check_value()?;
        self.parallels_by_points(constraint)
            .try_for_each(|e| self.refuse_linked_parallel(e))?;
        use ValueConstraint as V;
        let wrong = |e: EntityId| Err(SketchError::WrongEntityKind(self.entity(e).name.clone()));
        let kind = |e: EntityId| &self.entity(e).geometry;
        let line = |e: EntityId| match kind(e) {
            EntityGeometry::Line(_) => Ok(()),
            _ => wrong(e),
        };
        let round = |e: EntityId| match kind(e) {
            EntityGeometry::Circle(_) | EntityGeometry::Arc(_) => Ok(()),
            _ => wrong(e),
        };
        let centered = |e: EntityId| match kind(e).center() {
            Some(_) => Ok(()),
            None => wrong(e),
        };
        // Lines, circles and arcs: what tangency, which the solver formulates for these, takes.
        let curve = |e: EntityId| match kind(e) {
            EntityGeometry::Line(_) | EntityGeometry::Circle(_) | EntityGeometry::Arc(_) => Ok(()),
            _ => wrong(e),
        };
        // Every curve the solver holds a point on, ellipses, conics and fixed curves among them; a spline is none of
        // them.
        let any_curve = |e: EntityId| match kind(e) {
            EntityGeometry::Line(_)
            | EntityGeometry::Circle(_)
            | EntityGeometry::Arc(_)
            | EntityGeometry::Ellipse(_)
            | EntityGeometry::EllipticalArc(_)
            | EntityGeometry::Conic(_)
            | EntityGeometry::FixedCurve(_) => Ok(()),
            EntityGeometry::Point(_)
            | EntityGeometry::InterpolatingSpline(_)
            | EntityGeometry::ControlPointSpline(_)
            | EntityGeometry::Text(_)
            | EntityGeometry::FixedPlane(_) => wrong(e),
        };
        let arc = |e: EntityId| match kind(e) {
            EntityGeometry::Arc(_) => Ok(()),
            _ => wrong(e),
        };
        // The curves that take part in continuity where they meet, as the solver has their derivatives there: lines,
        // arcs, conics, fixed curves and splines by control points. A spline through points is none: its derivatives
        // at an end follow from all its points.
        let continues = |e: EntityId| {
            matches!(
                kind(e),
                EntityGeometry::Line(_)
                    | EntityGeometry::Arc(_)
                    | EntityGeometry::Conic(_)
                    | EntityGeometry::FixedCurve(_)
                    | EntityGeometry::ControlPointSpline(_)
            )
        };
        let no_shared_end = |a: EntityId, b: EntityId| {
            let [a, b] = [a, b].map(|curve| self.entity(curve).name.clone());
            Err(SketchError::NoSharedEnd { a, b })
        };
        let spline = |e: EntityId| matches!(kind(e), EntityGeometry::ControlPointSpline(_));
        let conic = |e: EntityId| match kind(e) {
            EntityGeometry::Conic(_) => Ok(()),
            _ => wrong(e),
        };
        // G2 and G3 exist where two curves of `continues` meet ([`Sketch::meet`]) of which one can be bent as the other
        // is there. A line is straight, so it takes another line, or a spline by control points, which can be straight
        // at its end: an arc and a conic never are. Two fixed curves are as they are. A circle has no end.
        let continuous = |a: EntityId, b: EntityId| {
            let through = |e: &EntityId| matches!(kind(*e), EntityGeometry::InterpolatingSpline(_));
            if let Some(e) = [a, b].into_iter().find(through) {
                return Err(SketchError::OnlyTangent(self.entity(e).name.clone()));
            }
            if let Some(e) = [a, b].into_iter().find(|&e| !continues(e)) {
                return wrong(e);
            }
            let is_fixed = |e: EntityId| matches!(kind(e), EntityGeometry::FixedCurve(_));
            let can_be_straight = |e: EntityId| line(e).is_ok() || spline(e);
            match (kind(a), kind(b)) {
                (EntityGeometry::Line(_), _) if !can_be_straight(b) => wrong(b),
                (_, EntityGeometry::Line(_)) if !can_be_straight(a) => wrong(a),
                _ if (is_fixed(a) && is_fixed(b)) || !self.meet(a, b) => wrong(b),
                _ => Ok(()),
            }
        };
        // A plane, which only a spatial sketch has.
        let plane = |e: EntityId| match kind(e) {
            EntityGeometry::FixedPlane(_) => Ok(()),
            _ => wrong(e),
        };
        // Along z and the distance in z: only in a spatial sketch.
        let spatial = |name: Name| match self.space() {
            SketchSpace::Spatial => Ok(()),
            SketchSpace::Planar => Err(SketchError::SpatialOnly(name)),
        };
        match constraint {
            Constraint::Geometric(g) => match *g {
                G::HorizontalLine { line: l } | G::VerticalLine { line: l } => line(l),
                G::DepthLine { line: l } => line(l).and_then(|()| spatial(self.entity(l).name.clone())),
                G::DepthPoints { a, .. } => spatial(self.point(a).name.clone()),
                G::PointOnPlane { plane: p, .. } => plane(p),
                G::LineOnPlane { line: l, plane: p } => line(l).and(plane(p)),
                G::HorizontalPoints { .. } | G::VerticalPoints { .. } | G::EqualDistance { .. } | G::Fix { .. } => {
                    Ok(())
                }
                G::Parallel { line_a, line_b }
                | G::Collinear { line_a, line_b }
                | G::EqualLength { line_a, line_b } => line(line_a).and(line(line_b)),
                // A line and a curve the solver has a direction of: that of a circle or an arc across its radius, that
                // of a fixed curve, a conic and a spline by control points where the line meets it.
                G::Perpendicular { curve_a, curve_b } => {
                    let other = match line(curve_a) {
                        Ok(()) => curve_b,
                        Err(_) => line(curve_b).map(|()| curve_a)?,
                    };
                    if !(continues(other) || round(other).is_ok()) {
                        return wrong(other);
                    }
                    if self.has_contact(constraint) {
                        return Ok(());
                    }
                    if arc(other).is_ok() {
                        return no_shared_end(curve_a, curve_b);
                    }
                    wrong(other)
                }
                G::Tangent { curve_a, curve_b } => {
                    // A fixed curve, a conic and a spline by control points are tangent to another curve at a point
                    // of both, where the solver takes their tangent: a fixed curve to a line or an arc at their common
                    // point (an end they share, or a point a constraint holds on a curve), a conic to these, a circle,
                    // a fixed curve or another conic at an end of it on the other curve, a spline by control points to
                    // a line, an arc, a conic, a fixed curve or another one where they meet, at an end of one of them.
                    // Two fixed curves are not related: both come from the model.
                    let at_point = |e: EntityId| {
                        matches!(
                            kind(e),
                            EntityGeometry::FixedCurve(_)
                                | EntityGeometry::Conic(_)
                                | EntityGeometry::ControlPointSpline(_)
                        )
                    };
                    if at_point(curve_a) || at_point(curve_b) {
                        let (f, other) = if at_point(curve_a) {
                            (curve_a, curve_b)
                        } else {
                            (curve_b, curve_a)
                        };
                        let fixed = |e: EntityId| matches!(kind(e), EntityGeometry::FixedCurve(_));
                        let both_fixed = fixed(f) && fixed(other);
                        let of_conic = matches!(
                            (kind(f), kind(other)),
                            (EntityGeometry::Conic(_), EntityGeometry::Circle(_))
                        );
                        if !(continues(other) || of_conic) || both_fixed {
                            return wrong(other);
                        }
                        if !self.has_contact(constraint) {
                            return wrong(f);
                        }
                        return Ok(());
                    }
                    curve(curve_a)?;
                    curve(curve_b)?;
                    match self.has_contact(constraint) {
                        true => Ok(()),
                        false => no_shared_end(curve_a, curve_b),
                    }
                }
                G::CurvatureContinuous { curve_a, curve_b } | G::G3 { curve_a, curve_b } => {
                    continuous(curve_a, curve_b)
                }
                G::Concentric { a, b } => centered(a).and(centered(b)),
                G::EqualRadius { a, b } => round(a).and(round(b)),
                G::Midpoint { curve, .. } | G::PointOnCurve { curve, .. }
                    if matches!(kind(curve), EntityGeometry::Point(_)) =>
                {
                    Ok(())
                }
                // The curves whose middle the solver holds: a line, an arc, and a fixed curve with ends, whose middle
                // by its length is found here as the solver finds it.
                G::Midpoint { curve: c, .. } => match kind(c) {
                    EntityGeometry::Line(_) | EntityGeometry::Arc(_) => Ok(()),
                    EntityGeometry::FixedCurve(f) if f.ends.is_some() => f
                        .middle()
                        .map(|_| ())
                        .map_err(|_| SketchError::Degenerate(self.entity(c).name.clone())),
                    _ => wrong(c),
                },
                G::Symmetric { line: l, .. } => line(l),
                G::PointOnCurve { curve: c, .. } => any_curve(c),
            },
            Constraint::Value(v) => match *v {
                V::PointPointDistance { .. } | V::HorizontalDistance { .. } | V::VerticalDistance { .. } => Ok(()),
                V::DepthDistance { a, .. } => spatial(self.point(a).name.clone()),
                V::PointLineDistance { line: l, .. } => line(l),
                V::LineLineDistance { line_a, line_b, .. } | V::Angle { line_a, line_b, .. } => {
                    line(line_a).and(line(line_b))
                }
                V::Radius { circle, .. } | V::Diameter { circle, .. } => round(circle),
                V::ArcAngle { arc: a, .. } => arc(a),
                V::Rho { conic: c, .. } => conic(c),
                V::CurveFraction { curve, .. } => match kind(curve) {
                    EntityGeometry::Line(_) | EntityGeometry::Arc(_) => Ok(()),
                    EntityGeometry::ControlPointSpline(s) if !s.closed => Ok(()),
                    EntityGeometry::FixedCurve(f) if f.ends.is_some() => Ok(()),
                    _ => wrong(curve),
                },
                // A reference distance in no parts has no part to count in.
                V::DistanceRatio { parts, .. } => match parts {
                    0 => Err(SketchError::OutOfRange(ValueRange::Positive)),
                    _ => Ok(()),
                },
            },
        }
    }
}

/// Number of pieces a split creates, which are the first names its edit creates; the new point between them, if it
/// creates one, is the next (see [`SketchEdit`]).
pub const SPLIT_PIECES: usize = 2;
