//! The sketch on the wire: the one place where operations of the protocol become edits of the kernel's sketch, and
//! where a sketch becomes a [`SketchView`] (the open sketch) or a [`SketchDisplay`] (a solved sketch in a model view).
//!
//! Curves are drawn as polylines from the sampling of the geometric algorithms ([`GeometricAlgorithmsCurve::sample`]),
//! areas as the constrained Delaunay triangulation of those polylines ([`Triangulation`]); both at a [`MeshQuality`]:
//! in a model view at the quality its request asks for, in the open sketch at the default ([`default_quality`]).

use std::cmp::Ordering;
use std::collections::BTreeMap;
use std::convert::Infallible;
use std::ops::RangeInclusive;
use std::sync::Arc;

use pm_analysis::MeshQuality;
use pm_assembly::{AssemblyError, Surroundings};
use pm_expression::{Expression, VariableValues};
use pm_features::{
    LaidFaces, LaidRegion, ParameterError, SketchEntry, SketchPlace, State, SurfacePlacement, SurfaceRegions,
};
use pm_font::FontSource;
use pm_geometric_algorithms::Turns;
use pm_geometric_algorithms::prelude::*;
use pm_geometry::{CubicEnds, Curve, Frame};
use pm_naming::{Name, NameBody, Token};
use pm_numerics::{Box2, LINEAR_RESOLUTION, NearestPlace, Vec2, Vec3, compare_exact, largest_exact};
use pm_protocol::EnvelopeWriter;
use pm_protocol::NameId;
use pm_protocol::feature::BasePlane;
use pm_protocol::model::{CurveKind, SketchCurveView, SketchDisplay, SketchDisplayPoint, SketchPieceView};
use pm_protocol::sketch::{
    BridgeContactSpec, BridgeEndSpec, ConstraintSpec, CopyLossView, CurveImageKind, CurveImageView, CurvePoint,
    DerivationKindSpec, DimensionCandidate, DimensionGeometryView, DimensionPick, DimensionView, EntitySpec, FrameView,
    LaidFaceView, LaidFacesView, LaidRegionView, PierceNear, RegionGapView, RegionView, SegmentEndView, ShapeSpec,
    SketchChamferSpec, SketchConstraintView, SketchDerivationView, SketchEntityView, SketchLinkView, SketchOp,
    SketchPointView, SketchRef as WireRef, SketchSpaceView, SketchView, SnapAxisView, SnapKindView, SnapPointView,
    SplineEndsSpec, SplitPlaceSpec, StagedFaceView, SurfaceSketchView, TurnCopyView, TurnView, TurnedRef,
    UnwrapStageView,
};
use pm_sketch::{
    ArcEntity, BridgeContact, BridgeEnd, ChamferSize, CircleEntity, ConicEntity, Constraint, ControlPointSplineEntity,
    CopyLoss, CurveOnFaces, Derivation, DerivationId, DerivationKind, Derived, DerivedPoint, DimensionGeometry,
    EllipseEntity, EllipticalArcEntity, Entity, EntityCurve, EntityGeometry, EntityId, FIRST_YIELDED, FramePlane,
    GeometricConstraint as G, InterpolatingSplineEntity, LineEntity, MeasuredDimension, OffsetSides, PointEntity,
    Pointer, Region, RegionGap, SegmentEnd, Shape, Sketch, SketchEdit, SketchObject, SketchRef, SketchSpace, SnapAxis,
    SnapCurve, SnapKind, SplitPlace, TextContent, TextEntity, ValueConstraint as V, snap_points,
};

use crate::errors::{Refusal, error_view};
use crate::evaluate::kernel_level;
use crate::names::NameTable;
use crate::sketch_pattern::{instance_view, numbers_of, outside_of, pattern_of, pattern_views, skipped_of};
use crate::variables::dimension_expression;
use crate::views::default_quality;

/// The edits of a batch of operations on the open sketch, with the names of the request resolved, and how many edits
/// at their front add implicit derivations.
#[derive(Clone, Debug)]
pub struct SketchBatch {
    /// The edits: first the implicit derivations, then one per operation.
    pub edits: Vec<SketchEdit>,
    /// The number of implicit derivations at the front, whose created names the request does not report.
    pub implicit: usize,
}

/// What the operations on the open sketch refer to: the sketch as it is before the batch, and the state before the
/// sketch (the input of its feature), whose objects become geometry of the sketch through derivations.
#[derive(Clone, Copy, Debug)]
pub struct SketchScope<'a> {
    /// The sketch before the batch.
    pub sketch: &'a Sketch,
    /// The state before the sketch.
    pub input: &'a State,
    /// The assembly around the part while it is edited in context, whose other components have objects as well.
    pub around: Option<&'a Surroundings>,
    /// The Faces of a Surface Sketch laid flat, which its derivations lay what they take into; none for every other
    /// sketch.
    pub faces: Option<&'a SurfacePlacement>,
    /// Where the fonts of texts come from.
    pub fonts: &'a dyn FontSource,
    /// The values of the variables of the part, which the expressions typed for dimensions are evaluated under.
    pub values: &'a VariableValues,
}

/// The edits of a batch of operations, with the names of the request resolved. A name of an object outside the sketch
/// (a vertex or an edge of the input, an entity or a point of an earlier sketch, or in the context of an assembly an
/// object of another component) stands for the reference geometry the sketch takes from it: the yielded object of an
/// implicit derivation, `Convert` as construction geometry, which the sketch already has from an earlier batch or which
/// is added once at the front of this one. The point where a curve outside pierces the plane is taken in the same way
/// by an implicit `Intersection`.
///
/// # Errors
/// [`Refusal::BadRequest`] for a name the session did not give or of no object of the sketch or the input, a
/// reference to an object of a later operation or of an operation that creates nothing, a reference to a second
/// object of an operation that creates one, and a pierce of a curve of the sketch or near to no point or place of it;
/// [`Refusal::Reference`] if an object outside the sketch cannot be referred to (it could not be found again) or a
/// derivation does not take its kind; [`Refusal::Parameter`] if it cannot be projected, or gives no one place where it
/// pierces the plane nearest to the point ([`ParameterError::NotPierced`], [`ParameterError::PierceTied`],
/// [`ParameterError::PierceFailed`]). Whether a reference to a piece of a split or trim exists only the sketch knows;
/// it requires it.
///
/// # Cost
/// O(operations) lookups, and per object outside the sketch a reference, a resolution and a projection.
pub fn sketch_edits(ops: &[SketchOp], names: &NameTable, scope: SketchScope<'_>) -> Result<SketchBatch, Refusal> {
    let translation = Translation::new(scope, names, outside(ops, names, scope.sketch)?)?;
    let mut edits = Vec::with_capacity(translation.implicit.len() + ops.len());
    for (at, op) in ops.iter().enumerate() {
        edits.push(translation.edit(op, at, ops)?);
    }
    let implicit = translation.implicit.len();
    let mut batch: Vec<SketchEdit> = translation.implicit.into_iter().map(|i| i.edit).collect();
    batch.extend(edits);
    Ok(SketchBatch { edits: batch, implicit })
}

/// What an operation refers to outside the sketch.
#[derive(Clone, Debug, PartialEq)]
enum Outside {
    /// An object, which stands for its reference geometry of a kind: its projection (`Convert`), or where the operation
    /// takes a plane, the plane of a construction plane or a planar face (`Plane`).
    Object(Name, DerivationKind),
    /// The point where a curve pierces the plane of the sketch, the one nearest to a place in it.
    Pierce {
        /// The curve.
        curve: Name,
        /// The place, in the coordinates of the sketch: given, or that of a point of the sketch before the batch.
        near: Vec2,
    },
}

/// What the operations refer to outside the sketch, in the order of the first reference, each once.
///
/// # Errors
/// [`Refusal::BadRequest`] for a name the session did not give.
fn outside(ops: &[SketchOp], names: &NameTable, sketch: &Sketch) -> Result<Vec<Outside>, Refusal> {
    let mut references: Vec<(WireRef, DerivationKind)> = Vec::new();
    for op in ops {
        let mut nested = Vec::new();
        let mut planes = Vec::new();
        let mut collect = |r: &WireRef| {
            nested.push(*r);
            Ok::<(), Infallible>(())
        };
        match op {
            // A text refers to its two points; its content needs no reference.
            SketchOp::AddEntity {
                geometry: EntitySpec::Text { origin, top, .. },
                ..
            } => nested.extend([*origin, *top]),
            // A fixed curve is refused when its edit is made; its ends are what it refers to.
            SketchOp::AddEntity {
                geometry: EntitySpec::FixedCurve { ends },
                ..
            } => nested.extend(ends.iter().flatten()),
            // A fixed plane is refused when its edit is made; it refers to nothing.
            SketchOp::AddEntity {
                geometry: EntitySpec::FixedPlane { .. },
                ..
            } => {}
            SketchOp::AddEntity { geometry, .. } => {
                let Ok(_) = entity_of(geometry, &mut collect, |_, _| {
                    unreachable!("a text is collected by its points above")
                });
            }
            SketchOp::AddShape { shape, .. } => {
                let Ok(_) = shape_of(shape, &mut collect, |_, _| Ok(()));
            }
            // The plane a point or a line is put on is a plane, of the sketch or taken from the model.
            SketchOp::AddConstraint {
                constraint:
                    ConstraintSpec::PointOnPlane { point: object, plane }
                    | ConstraintSpec::LineOnPlane { line: object, plane },
            } => {
                nested.push(*object);
                planes.push(*plane);
            }
            SketchOp::AddConstraint { constraint } => {
                let Ok(_) = constraint_of(constraint, &mut collect);
            }
            SketchOp::RemoveConstraint { constraint: r }
            | SketchOp::Fillet { corner: r, .. }
            // The sources of a mirror are entities of the sketch, so only its line is taken from outside.
            | SketchOp::Mirror { line: r, .. }
            // So is the first line of a chamfer.
            | SketchOp::Chamfer { corner: r, .. }
            | SketchOp::RemoveEntity { entity: r }
            | SketchOp::RemovePoint { point: r }
            | SketchOp::Trim { entity: r, .. }
            | SketchOp::SetValue { constraint: r, .. }
            | SketchOp::SetExpression { constraint: r, .. }
            | SketchOp::SetLabel { constraint: r, .. }
            | SketchOp::RemoveDerivation { derivation: r }
            | SketchOp::HoldDerivation { derivation: r }
            | SketchOp::SetDerivationKind { derivation: r, .. }
            | SketchOp::RemovePattern { pattern: r }
            | SketchOp::DissolvePattern { pattern: r }
            | SketchOp::SetText { entity: r, .. }
            | SketchOp::InsertSplinePoint { entity: r, .. }
            | SketchOp::RaiseSplineDegree { entity: r }
            | SketchOp::ConvertSpline { entity: r } => nested.push(*r),
            // The seeds of a pattern are entities of the sketch, so only its directions and its centre are taken from
            // outside.
            SketchOp::AddPattern { layout, .. } => nested.extend(outside_of(layout)),
            SketchOp::SetPattern { pattern, layout, .. } => {
                nested.push(*pattern);
                nested.extend(outside_of(layout));
            }
            SketchOp::MergePoints { keep, remove } => nested.extend([*keep, *remove]),
            SketchOp::Bridge { ends } => {
                for end in ends {
                    nested.push(end.curve);
                    if let BridgeContactSpec::End { point } = end.contact {
                        nested.push(point);
                    }
                }
            }
            SketchOp::Split { entity, at } => {
                let (Ok(()), Ok(_)) = (collect(entity), split_place_of(at, &mut collect));
            }
            SketchOp::Extend { entity, end, target } => nested.extend([*entity, *end, *target]),
            SketchOp::ShowHandle { entity, end } => nested.extend([*entity, *end]),
            // The sources of an offset are entities of the sketch.
            SketchOp::AddPoint { .. } | SketchOp::OffsetEntities { .. } | SketchOp::Derive { .. } => {}
        }
        references.extend(nested.into_iter().map(|r| (r, DerivationKind::Convert)));
        references.extend(planes.into_iter().map(|r| (r, DerivationKind::Plane)));
    }
    let mut found: Vec<Outside> = Vec::new();
    for (reference, kind) in references {
        let used = match reference {
            WireRef::Name { name }
            | WireRef::PointOf { curve: name, .. }
            | WireRef::OnTurn {
                of: TurnedRef::Name { name } | TurnedRef::PointOf { curve: name, .. },
                ..
            } => {
                let name = known(name, names)?;
                sketch.object(&name).is_err().then_some(Outside::Object(name, kind))
            }
            WireRef::Pierce { curve, near } => Some(Outside::Pierce {
                curve: known(curve, names)?,
                near: place_near(near, names, sketch)?,
            }),
            WireRef::Created { .. }
            | WireRef::OnTurn {
                of: TurnedRef::Created { .. },
                ..
            } => None,
        };
        found.extend(used.filter(|used| !found.contains(used)));
    }
    Ok(found)
}

/// The place in `sketch` that tells which point where a curve pierces its plane is meant.
///
/// # Errors
/// [`Refusal::BadRequest`] for a name the session did not give or of no point of the sketch, and for a place that is
/// not finite.
fn place_near(near: PierceNear, names: &NameTable, sketch: &Sketch) -> Result<Vec2, Refusal> {
    match near {
        PierceNear::Point { name } => {
            let name = known(name, names)?;
            match sketch.object(&name) {
                Ok(SketchObject::Point(point)) => Ok(sketch.point(point).position.xy()),
                _ => Err(Refusal::BadRequest(format!(
                    "{} is no point of the sketch",
                    name.to_text()
                ))),
            }
        }
        PierceNear::Place { at } => {
            let at = Vec3::from(at).xy();
            if !(at.x.is_finite() && at.y.is_finite()) {
                return Err(Refusal::BadRequest(format!(
                    "the place {at:?} of a pierce is not finite"
                )));
            }
            Ok(at)
        }
    }
}

/// An implicit derivation at the front of a batch.
struct Implicit {
    /// The object outside the sketch it takes geometry from.
    object: Name,
    /// What it takes: the projection, or the points where a curve pierces the plane.
    kind: DerivationKind,
    /// The edit that adds it.
    edit: SketchEdit,
}

/// The translation of one batch: the objects outside the sketch it refers to, by their reference geometry the sketch
/// already has, or by the implicit derivations at the front of the batch.
struct Translation<'a> {
    scope: SketchScope<'a>,
    names: &'a NameTable,
    /// The objects whose reference geometry of a kind the sketch has, with the kind and the yielded object.
    reused: Vec<(Name, DerivationKind, Name)>,
    implicit: Vec<Implicit>,
    /// The points where curves pierce the plane that the batch refers to, as they are used ([`Outside::Pierce`]).
    pierces: Vec<(Outside, SketchRef)>,
}

impl<'a> Translation<'a> {
    /// The translation for a batch that refers to `outside` the sketch: the reference geometry the sketch has is reused,
    /// for the rest implicit derivations are made.
    ///
    /// # Errors
    /// [`Refusal::BadRequest`] for a name of no object of the input; those of [`derivation_edit`] and of
    /// [`Translation::pierce`].
    fn new(scope: SketchScope<'a>, names: &'a NameTable, outside: Vec<Outside>) -> Result<Translation<'a>, Refusal> {
        let mut translation = Translation {
            scope,
            names,
            reused: Vec::new(),
            implicit: Vec::new(),
            pierces: Vec::new(),
        };
        for used in outside {
            let (Outside::Object(name, _) | Outside::Pierce { curve: name, .. }) = &used;
            if !scope.has_outside(name)? {
                return Err(Refusal::BadRequest(format!(
                    "{} is no object of the sketch or before it",
                    name.to_text()
                )));
            }
            match &used {
                Outside::Object(name, kind) => match reference_image(scope, *kind, name) {
                    Some(image) => translation.reused.push((name.clone(), *kind, image)),
                    None => translation.take(*kind, name)?,
                },
                Outside::Pierce { curve, near } => {
                    let point = translation.pierce(curve, *near)?;
                    translation.pierces.push((used, point));
                }
            }
        }
        Ok(translation)
    }

    /// Adds the implicit derivation of `kind` from the object named `object`.
    ///
    /// # Errors
    /// Those of [`derivation_edit`].
    fn take(&mut self, kind: DerivationKind, object: &Name) -> Result<(), Refusal> {
        let edit = derivation_edit(kind, std::slice::from_ref(object), true, self.scope)?;
        self.implicit.push(Implicit {
            object: object.clone(),
            kind,
            edit,
        });
        Ok(())
    }

    /// The position of the implicit derivation of `kind` from the object named `object`, if there is one, and what it
    /// yields.
    fn taken(&self, kind: DerivationKind, object: &Name) -> Option<(usize, &Derived)> {
        let at = self
            .implicit
            .iter()
            .position(|i| i.kind == kind && i.object == *object)?;
        let SketchEdit::AddDerivation { derived, .. } = &self.implicit[at].edit else {
            panic!("the implicit edits are derivations");
        };
        Some((at, derived))
    }

    /// The reference of the point where the curve named `curve`, outside the sketch, pierces its plane nearest to the
    /// place `near`: of an implicit `Intersection` of the curve, which the sketch or the batch has or which is added to
    /// the batch.
    ///
    /// # Errors
    /// Those of [`derivation_edit`]; [`Refusal::Parameter`] with [`ParameterError::NotPierced`] or
    /// [`ParameterError::PierceTied`].
    fn pierce(&mut self, curve: &Name, near: Vec2) -> Result<SketchRef, Refusal> {
        let sketch = self.scope.sketch;
        let kind = DerivationKind::Intersection;
        // The points where the curve pierces the plane, with the reference of each: those the sketch has, else those
        // the batch adds.
        let mut points: Vec<(Vec2, SketchRef)> = self
            .scope
            .reference_derivations(kind, curve)
            .flat_map(|(id, _)| sketch.images_of(id, Token::Pierce, curve))
            .filter_map(|object| match object {
                SketchObject::Point(p) => {
                    let p = sketch.point(p);
                    Some((p.position.xy(), SketchRef::Name(p.name.clone())))
                }
                SketchObject::Entity(_)
                | SketchObject::Constraint(_)
                | SketchObject::Derivation(_)
                | SketchObject::Pattern(_) => None,
            })
            .collect();
        if points.is_empty() {
            if self.taken(kind, curve).is_none() {
                self.take(kind, curve)?;
            }
            let (edit, derived) = self
                .taken(kind, curve)
                .expect("a curve the sketch has no pierce points of has them in the batch");
            let created = |(at, p): (usize, &DerivedPoint)| {
                let index = yielded_point(derived, at);
                (p.position.xy(), SketchRef::Created { edit, index })
            };
            points = derived.points.iter().enumerate().map(created).collect();
        }
        let places: Vec<Vec2> = points.iter().map(|(at, _)| *at).collect();
        // The sum of the tolerances of two places.
        let tol = LINEAR_RESOLUTION + LINEAR_RESOLUTION;
        let at = match near.nearest_of(&places, tol) {
            None => return Err(Refusal::Parameter(ParameterError::NotPierced { curve: curve.clone() })),
            Some(NearestPlace::Tied(..)) => {
                return Err(Refusal::Parameter(ParameterError::PierceTied { curve: curve.clone() }));
            }
            Some(NearestPlace::At(at)) => at,
        };
        Ok(points.swap_remove(at).1)
    }

    /// The edit of operation `at` of `ops`.
    fn edit(&self, op: &SketchOp, at: usize, ops: &[SketchOp]) -> Result<SketchEdit, Refusal> {
        let r = |reference: &WireRef| self.reference(reference, at, ops);
        Ok(match op {
            SketchOp::AddPoint { position } => SketchEdit::AddPoint {
                position: Vec3::from(*position),
            },
            SketchOp::AddEntity {
                geometry: EntitySpec::FixedCurve { .. } | EntitySpec::FixedPlane { .. },
                ..
            } => {
                return Err(Refusal::BadRequest(
                    "a fixed curve or plane is taken from the model by a derivation; no operation adds one".to_string(),
                ));
            }
            SketchOp::AddConstraint {
                constraint: ConstraintSpec::PointOnPlane { point, plane },
            } => SketchEdit::AddConstraint {
                constraint: Constraint::Geometric(G::PointOnPlane {
                    point: r(point)?,
                    plane: self.plane_reference(plane, at, ops)?,
                }),
            },
            SketchOp::AddConstraint {
                constraint: ConstraintSpec::LineOnPlane { line, plane },
            } => SketchEdit::AddConstraint {
                constraint: Constraint::Geometric(G::LineOnPlane {
                    line: r(line)?,
                    plane: self.plane_reference(plane, at, ops)?,
                }),
            },
            SketchOp::AddEntity { geometry, construction } => SketchEdit::AddEntity {
                geometry: entity_of(geometry, r, |text, font| text_content(text, font, self.scope.fonts))?,
                construction: *construction,
            },
            SketchOp::SetText { entity, text, font } => SketchEdit::SetText {
                entity: r(entity)?,
                content: text_content(text, font, self.scope.fonts)?,
            },
            SketchOp::AddShape { shape, construction } => SketchEdit::AddShape {
                shape: shape_of(shape, r, |text, font| text_content(text, font, self.scope.fonts))?,
                construction: *construction,
            },
            SketchOp::AddConstraint { constraint } => SketchEdit::AddConstraint {
                constraint: constraint_of(constraint, r)?,
            },
            SketchOp::RemoveConstraint { constraint } => SketchEdit::RemoveConstraint {
                constraint: r(constraint)?,
            },
            SketchOp::RemoveEntity { entity } => SketchEdit::RemoveEntity { entity: r(entity)? },
            SketchOp::RemovePoint { point } => SketchEdit::RemovePoint { point: r(point)? },
            SketchOp::MergePoints { keep, remove } => SketchEdit::MergePoints {
                keep: r(keep)?,
                remove: r(remove)?,
            },
            SketchOp::Split { entity, at } => SketchEdit::Split {
                entity: r(entity)?,
                at: split_place_of(at, r)?,
            },
            SketchOp::Trim { entity, pick } => SketchEdit::Trim {
                entity: r(entity)?,
                pick: Vec3::from(*pick),
            },
            SketchOp::Extend { entity, end, target } => SketchEdit::Extend {
                entity: r(entity)?,
                end: r(end)?,
                target: r(target)?,
            },
            SketchOp::Fillet { corner, radius } => SketchEdit::Fillet {
                corner: r(corner)?,
                radius: *radius,
            },
            SketchOp::Chamfer { corner, first, size } => SketchEdit::Chamfer {
                corner: r(corner)?,
                first: self.reference_within(first, at, ops)?,
                size: match *size {
                    SketchChamferSpec::Equal { distance } => ChamferSize::Equal { distance },
                    SketchChamferSpec::Distances { first, second } => ChamferSize::Distances { first, second },
                    SketchChamferSpec::DistanceAngle { distance, angle } => {
                        ChamferSize::DistanceAngle { distance, angle }
                    }
                },
            },
            SketchOp::Mirror { entities, line } => SketchEdit::Mirror {
                entities: self.sources(entities, at, ops)?,
                line: r(line)?,
            },
            SketchOp::OffsetEntities {
                entities,
                distance,
                construction,
            } => {
                kernel_kind(DerivationKindSpec::Offset { distance: *distance })?;
                SketchEdit::OffsetEntities {
                    sources: self.sources(entities, at, ops)?,
                    distance: *distance,
                    construction: *construction,
                }
            }
            SketchOp::AddPattern {
                seeds,
                layout,
                expressions,
                skipped,
            } => {
                let mut layout = pattern_of(layout, true, r)?;
                SketchEdit::AddPattern {
                    seeds: self.sources(seeds, at, ops)?,
                    expressions: numbers_of(&mut layout, expressions, self.scope.values)?,
                    layout,
                    skipped: skipped_of(skipped)?,
                }
            }
            SketchOp::SetPattern {
                pattern,
                seeds,
                layout,
                expressions,
                skipped,
            } => {
                let mut layout = pattern_of(layout, false, r)?;
                SketchEdit::SetPattern {
                    pattern: self.reference_within(pattern, at, ops)?,
                    seeds: self.sources(seeds, at, ops)?,
                    expressions: numbers_of(&mut layout, expressions, self.scope.values)?,
                    layout,
                    skipped: skipped_of(skipped)?,
                }
            }
            SketchOp::RemovePattern { pattern } => SketchEdit::RemovePattern {
                pattern: self.reference_within(pattern, at, ops)?,
            },
            SketchOp::DissolvePattern { pattern } => SketchEdit::DissolvePattern {
                pattern: self.reference_within(pattern, at, ops)?,
            },
            SketchOp::ShowHandle { entity, end } => SketchEdit::ShowHandle {
                entity: r(entity)?,
                end: r(end)?,
            },
            SketchOp::InsertSplinePoint { entity, position } => SketchEdit::InsertSplinePoint {
                entity: r(entity)?,
                near: Vec3::from(*position),
            },
            SketchOp::RaiseSplineDegree { entity } => SketchEdit::RaiseSplineDegree { entity: r(entity)? },
            SketchOp::Bridge { ends } => {
                let end = |spec: &BridgeEndSpec| -> Result<BridgeEnd<SketchRef, SketchRef>, Refusal> {
                    Ok(BridgeEnd {
                        curve: r(&spec.curve)?,
                        contact: match spec.contact {
                            BridgeContactSpec::End { point } => BridgeContact::End(r(&point)?),
                            BridgeContactSpec::Near { position, flip } => BridgeContact::Near {
                                near: Vec3::from(position),
                                flip,
                            },
                        },
                        continuity: kernel_level(spec.continuity),
                        tension: spec.tension,
                    })
                };
                SketchEdit::Bridge {
                    ends: [end(&ends[0])?, end(&ends[1])?],
                }
            }
            SketchOp::ConvertSpline { entity } => SketchEdit::ConvertSpline { entity: r(entity)? },
            SketchOp::SetValue { constraint, value } => SketchEdit::SetValue {
                constraint: r(constraint)?,
                value: *value,
            },
            SketchOp::SetExpression { constraint, expression } => {
                let (expression, value) = dimension_expression(expression, self.scope.values)?;
                SketchEdit::SetExpression {
                    constraint: r(constraint)?,
                    expression,
                    value,
                }
            }
            SketchOp::SetLabel { constraint, label } => SketchEdit::SetLabel {
                constraint: r(constraint)?,
                label: label_of(*label, self.scope.sketch.space())?,
            },
            SketchOp::RemoveDerivation { derivation } => SketchEdit::RemoveDerivation {
                derivation: r(derivation)?,
            },
            SketchOp::Derive {
                kind,
                sources,
                construction,
            } => {
                let sources = sources
                    .iter()
                    .map(|&s| known(s, self.names))
                    .collect::<Result<Vec<_>, _>>()?;
                derivation_edit(kernel_kind(*kind)?, &sources, *construction, self.scope)?
            }
            SketchOp::HoldDerivation { derivation } => {
                let (name, id) = self.derivation(derivation, at)?;
                let held = self.scope.sketch.derivation(id);
                let link = self.scope.around.and_then(|around| around.link_of(held));
                if let Some(path) = link.and_then(|link| link.from) {
                    return Err(Refusal::Assembly(AssemblyError::InContextElsewhere { path }));
                }
                SketchEdit::HoldDerivation {
                    derivation: SketchRef::Name(name),
                }
            }
            SketchOp::SetDerivationKind { derivation, kind } => {
                let (name, id) = self.derivation(derivation, at)?;
                let old = self.scope.sketch.derivation(id);
                let kind = kernel_kind(*kind)?.in_place_of(old.kind);
                if kind.token() != old.kind.token() {
                    return Err(Refusal::BadRequest(format!(
                        "{} cannot become a derivation of another kind",
                        name.to_text()
                    )));
                }
                if let (DerivationKind::Offset { distance, .. }, false) = (kind, old.own.is_empty()) {
                    return Ok(SketchEdit::SetOffsetDistance {
                        offset: SketchRef::Name(name),
                        distance,
                    });
                }
                SketchEdit::SetDerivationKind {
                    derivation: SketchRef::Name(name),
                    kind,
                    derived: self.scope.yielded(kind, &old.sources, Some(id))?,
                }
            }
        })
    }

    /// The derivation of the sketch operation `at` changes, with its name.
    ///
    /// # Errors
    /// [`Refusal::BadRequest`] for one of the batch and for a name of none.
    fn derivation(&self, reference: &WireRef, at: usize) -> Result<(Name, DerivationId), Refusal> {
        let WireRef::Name { name } = *reference else {
            return Err(Refusal::BadRequest(format!(
                "operation {at} changes a derivation of the batch, not one of the sketch"
            )));
        };
        let name = known(name, self.names)?;
        match self.scope.sketch.object(&name) {
            Ok(SketchObject::Derivation(id)) => Ok((name, id)),
            _ => Err(Refusal::BadRequest(format!(
                "{} is no derivation of the sketch",
                name.to_text()
            ))),
        }
    }

    /// The kernel's reference of a reference in operation `at` of `ops`; an earlier operation lies behind the implicit
    /// derivations.
    fn reference(&self, reference: &WireRef, at: usize, ops: &[SketchOp]) -> Result<SketchRef, Refusal> {
        match *reference {
            WireRef::Name { name } => self.named(known(name, self.names)?, DerivationKind::Convert),
            WireRef::Created { op, index } => {
                let earlier = usize::try_from(op).ok().filter(|&op| op < at);
                let Some(edit) = earlier else {
                    return Err(Refusal::BadRequest(format!(
                        "operation {at} refers to operation {op}, which is not earlier"
                    )));
                };
                if creates(&ops[edit]).is_some_and(|count| index >= count) {
                    return Err(Refusal::BadRequest(format!(
                        "operation {at} refers to object {index} of operation {op}, which creates fewer"
                    )));
                }
                Ok(SketchRef::Created {
                    edit: edit + self.implicit.len(),
                    index: index as usize,
                })
            }
            WireRef::PointOf { curve, role } => self.point_of(known(curve, self.names)?, role),
            WireRef::Pierce { curve, near } => {
                let used = Outside::Pierce {
                    curve: known(curve, self.names)?,
                    near: place_near(near, self.names, self.scope.sketch)?,
                };
                let (_, point) = self
                    .pierces
                    .iter()
                    .find(|(pierce, _)| *pierce == used)
                    .expect("every pierce of the batch was resolved at its front");
                Ok(point.clone())
            }
            WireRef::OnTurn { of, turn } => Ok(SketchRef::OnTurn {
                of: Box::new(match of {
                    TurnedRef::Name { name } => self.named(known(name, self.names)?, DerivationKind::Convert)?,
                    TurnedRef::Created { op, index } => self.reference(&WireRef::Created { op, index }, at, ops)?,
                    TurnedRef::PointOf { curve, role } => self.point_of(known(curve, self.names)?, role)?,
                }),
                turn,
            }),
        }
    }

    /// The kernel's reference of an entity or a pattern in operation `at` of `ops` that has to be one of the sketch: an
    /// object outside it keeps its name, for the kernel to refuse, instead of being taken into the sketch.
    ///
    /// # Errors
    /// [`Refusal::BadRequest`] for a point of a curve, which is no entity; else those of [`Translation::reference`].
    fn reference_within(&self, reference: &WireRef, at: usize, ops: &[SketchOp]) -> Result<SketchRef, Refusal> {
        match *reference {
            WireRef::Name { name } => Ok(SketchRef::Name(known(name, self.names)?)),
            WireRef::Created { .. } => self.reference(reference, at, ops),
            WireRef::OnTurn { of, turn } => {
                let of = match of {
                    TurnedRef::Name { name } => WireRef::Name { name },
                    TurnedRef::Created { op, index } => WireRef::Created { op, index },
                    TurnedRef::PointOf { curve, role } => WireRef::PointOf { curve, role },
                };
                Ok(SketchRef::OnTurn {
                    of: Box::new(self.reference_within(&of, at, ops)?),
                    turn,
                })
            }
            WireRef::PointOf { .. } | WireRef::Pierce { .. } => Err(Refusal::BadRequest(format!(
                "operation {at} names a point where it takes an entity"
            ))),
        }
    }

    /// The entities that operation `at` of `ops` makes images of, each one of the sketch
    /// ([`Translation::reference_within`]).
    ///
    /// # Errors
    /// [`Refusal::BadRequest`] for none; those of [`Translation::reference_within`].
    fn sources(&self, sources: &[WireRef], at: usize, ops: &[SketchOp]) -> Result<Vec<SketchRef>, Refusal> {
        if sources.is_empty() {
            return Err(Refusal::BadRequest(format!(
                "operation {at} repeats, mirrors or offsets nothing"
            )));
        }
        sources
            .iter()
            .map(|source| self.reference_within(source, at, ops))
            .collect()
    }

    /// The reference of the plane of operation `at` that a point or a line is put on: a plane of the sketch, or the
    /// fixed plane of an object outside it (see [`Outside::Object`]); other references as [`Translation::reference`].
    ///
    /// # Errors
    /// Those of [`Translation::reference`].
    fn plane_reference(&self, reference: &WireRef, at: usize, ops: &[SketchOp]) -> Result<SketchRef, Refusal> {
        match *reference {
            WireRef::Name { name } => self.named(known(name, self.names)?, DerivationKind::Plane),
            WireRef::Created { .. } | WireRef::PointOf { .. } | WireRef::Pierce { .. } | WireRef::OnTurn { .. } => {
                self.reference(reference, at, ops)
            }
        }
    }

    /// The reference of a point a curve is built on: the point of an entity of the sketch, or that of the image of an
    /// object outside it as [`SketchScope::point_in_role`] finds it.
    ///
    /// # Errors
    /// [`Refusal::BadRequest`] if the entity has no such point, or the object outside the sketch projects to no curve
    /// that has one.
    fn point_of(&self, curve: Name, role: CurvePoint) -> Result<SketchRef, Refusal> {
        let missing = || Refusal::BadRequest(format!("{} has no {role:?}", curve.to_text()));
        let sketch = self.scope.sketch;
        let token = match role {
            CurvePoint::Center => Token::Center,
            CurvePoint::Mid => Token::Mid,
            CurvePoint::Start => Token::Start,
            CurvePoint::End => Token::End,
        };
        let kind = DerivationKind::Convert;
        let is_outside = sketch.object(&curve).is_err();
        if let (true, Some((edit, derived))) = (is_outside, self.taken(kind, &curve)) {
            let point = self.scope.point_in_role(&curve, token, derived)?;
            let index = yielded_point(derived, point.ok_or_else(missing)?);
            return Ok(SketchRef::Created { edit, index });
        }
        let object = match self.reused.iter().find(|(n, k, _)| *n == curve && *k == kind) {
            Some((_, _, image)) if is_outside => image,
            _ => &curve,
        };
        let Ok(SketchObject::Entity(entity)) = sketch.object(object) else {
            return Err(missing());
        };
        // The same rule on what the sketch has already of the object.
        let key = match is_outside {
            true => self.scope.point_key_in_role(&curve, token)?,
            false => None,
        };
        let beside = || {
            let key = key.as_ref()?;
            let mut derivations = sketch.entity(entity).derivations.iter();
            derivations.find_map(|&d| match sketch.image_of(d, key.role, &key.sources[0]) {
                Some(SketchObject::Point(point)) => Some(point),
                _ => None,
            })
        };
        let point = point_in_role(&sketch.entity(entity).geometry, role)
            .copied()
            .or_else(beside)
            .ok_or_else(missing)?;
        Ok(SketchRef::Name(sketch.point(point).name.clone()))
    }

    /// The reference of a name: the object of the sketch, or the reference geometry of `kind` of an object outside it,
    /// which is the first object its derivation yields (the entity of an edge or an entity, the point of a vertex or a
    /// point, the plane of a construction plane or a face).
    fn named(&self, name: Name, kind: DerivationKind) -> Result<SketchRef, Refusal> {
        if self.scope.sketch.object(&name).is_ok() {
            return Ok(SketchRef::Name(name));
        }
        if let Some((_, _, yielded)) = self.reused.iter().find(|(n, k, _)| *n == name && *k == kind) {
            return Ok(SketchRef::Name(yielded.clone()));
        }
        let (edit, _) = self
            .taken(kind, &name)
            .expect("every name outside the sketch has its reference geometry or an implicit derivation");
        Ok(SketchRef::Created {
            edit,
            index: FIRST_YIELDED,
        })
    }
}

/// The index of point `at` of what a new derivation yields among the objects its edit creates.
fn yielded_point(derived: &Derived, at: usize) -> usize {
    FIRST_YIELDED + derived.entities.len() + at
}

/// The centre or the middle that a curve is built on; none for a curve that has no such point, and for its ends, which
/// the sketch names as points of its own.
fn point_in_role<P>(geometry: &EntityGeometry<P>, role: CurvePoint) -> Option<&P> {
    match role {
        CurvePoint::Center => geometry.center(),
        CurvePoint::Mid => geometry.mid(),
        CurvePoint::Start | CurvePoint::End => None,
    }
}

/// What an operation takes for the object named `source` outside the sketch, if the sketch has it by an implicit
/// derivation of `kind` already (as construction geometry of that object alone): the name of the first object that
/// derivation yields from it, what `Convert` projected from it in the role `Projected`, or the plane `Plane` took from
/// it in the role `Plane`.
///
/// # Preconditions
/// `kind` is `Convert` or `Plane`, the kinds of reference geometry.
fn reference_image(scope: SketchScope<'_>, kind: DerivationKind, source: &Name) -> Option<Name> {
    let sketch = scope.sketch;
    let role = match kind {
        DerivationKind::Convert => Token::Projected,
        DerivationKind::Plane => Token::Plane,
        DerivationKind::Offset { .. }
        | DerivationKind::Intersection
        | DerivationKind::Silhouette
        | DerivationKind::Boundary => {
            panic!("reference geometry is a projection or a plane, not {kind:?}")
        }
    };
    let mut derivations = scope.reference_derivations(kind, source);
    let image = derivations.find_map(|(id, _)| sketch.image_of(id, role, source))?;
    match image {
        SketchObject::Point(p) => Some(sketch.point(p).name.clone()),
        SketchObject::Entity(e) => Some(sketch.entity(e).name.clone()),
        SketchObject::Constraint(_) | SketchObject::Derivation(_) | SketchObject::Pattern(_) => None,
    }
}

/// The edit that adds a derivation of `kind` from the objects named `sources` outside the sketch, with what it yields
/// in the plane of the sketch now.
///
/// # Errors
/// [`Refusal::BadRequest`] without sources; those of [`SketchScope::references`] and [`SketchScope::yielded`].
fn derivation_edit(
    kind: DerivationKind,
    sources: &[Name],
    construction: bool,
    scope: SketchScope<'_>,
) -> Result<SketchEdit, Refusal> {
    if sources.is_empty() {
        return Err(Refusal::BadRequest("a derivation without sources".to_string()));
    }
    let references = scope.references(sources)?;
    let derived = scope.yielded(kind, &references, None)?;
    Ok(SketchEdit::AddDerivation {
        kind,
        sources: references,
        construction,
        derived,
    })
}

/// The kernel's kind of derivation of the wire.
///
/// # Errors
/// [`Refusal::BadRequest`] for an offset whose distance is zero or not finite.
fn kernel_kind(kind: DerivationKindSpec) -> Result<DerivationKind, Refusal> {
    Ok(match kind {
        DerivationKindSpec::Convert => DerivationKind::Convert,
        DerivationKindSpec::Offset { distance } => DerivationKind::offset(distance, OffsetSides::AwayFromAreas)
            .ok_or_else(|| Refusal::BadRequest(format!("an offset by {distance}")))?,
        DerivationKindSpec::Intersection => DerivationKind::Intersection,
        DerivationKindSpec::Silhouette => DerivationKind::Silhouette,
        DerivationKindSpec::Plane => DerivationKind::Plane,
        DerivationKindSpec::Boundary => {
            return Err(Refusal::BadRequest(
                "the boundary of a Surface Sketch is made with the sketch".to_string(),
            ));
        }
    })
}

/// The wire form of what a copy of a sketch does not keep of its source, by the names of the source.
pub(crate) fn copy_loss_view(loss: &CopyLoss, names: &mut NameTable) -> CopyLossView {
    match loss {
        CopyLoss::Held {
            derivation,
            kind,
            sources,
        } => CopyLossView::Held {
            derivation: names.id(derivation),
            kind: kind_spec(*kind),
            sources: sources.iter().map(|r| names.id(r.name())).collect(),
        },
        CopyLoss::Boundary {
            derivation,
            constraints,
        } => CopyLossView::Boundary {
            derivation: names.id(derivation),
            constraints: names.ids(constraints),
        },
        CopyLoss::Turns {
            points,
            entities,
            constraints,
        } => CopyLossView::Turns {
            points: names.ids(points),
            entities: names.ids(entities),
            constraints: names.ids(constraints),
        },
    }
}

/// The wire form of a kind of derivation.
fn kind_spec(kind: DerivationKind) -> DerivationKindSpec {
    match kind {
        DerivationKind::Convert => DerivationKindSpec::Convert,
        DerivationKind::Offset { distance, .. } => DerivationKindSpec::Offset { distance },
        DerivationKind::Intersection => DerivationKindSpec::Intersection,
        DerivationKind::Silhouette => DerivationKindSpec::Silhouette,
        DerivationKind::Plane => DerivationKindSpec::Plane,
        DerivationKind::Boundary => DerivationKindSpec::Boundary,
    }
}

/// The base plane of the part a plane of the frame of a 3D sketch is: the frame of a 3D sketch is that of the world, so
/// z = 0 is Top, x = 0 Right and y = 0 Front.
pub(crate) fn base_plane_of(plane: FramePlane) -> BasePlane {
    match plane {
        FramePlane::Xy => BasePlane::Top,
        FramePlane::Yz => BasePlane::Right,
        FramePlane::Zx => BasePlane::Front,
    }
}

/// The wire form of a dimension as the sketch measures it, with the offset of its label, if placed, and the expression
/// it follows, if any.
pub fn dimension_view(
    measured: &MeasuredDimension,
    label: Option<Vec3>,
    expression: Option<&Expression>,
) -> DimensionView {
    let xyz = <[f64; 3]>::from;
    let geometry = match measured.geometry {
        DimensionGeometry::Linear { a, b, axis } => DimensionGeometryView::Linear {
            a: xyz(a),
            b: xyz(b),
            axis: axis.map(xyz),
        },
        DimensionGeometry::Radial {
            center,
            radius,
            diameter,
            normal,
        } => DimensionGeometryView::Radial {
            center: xyz(center),
            radius,
            diameter,
            normal: xyz(normal),
        },
        DimensionGeometry::Angular {
            vertex,
            from,
            sweep,
            normal,
        } => DimensionGeometryView::Angular {
            vertex: xyz(vertex),
            from: xyz(from),
            sweep,
            normal: xyz(normal),
        },
    };
    DimensionView {
        value: measured.value,
        geometry,
        anchor: xyz(measured.geometry.anchor()),
        label: label.map(xyz),
        expression: expression.map(|e| e.text().to_string()),
    }
}

/// The dimensions a selection of the open sketch allows, measured, on references of the session's names. A pick
/// outside the sketch stands for its reference geometry, as in an operation ([`sketch_edits`]): the dimensions are
/// measured on the sketch with the implicit derivations the picks need, and name what these take as an operation does
/// ([`outside_reference`]), so that adding one adds them. A pick on another turn of a Surface Sketch is measured as its
/// copy there and named as [`WireRef::OnTurn`], so that adding the dimension makes the copy. A dimension of something
/// no operation can name is left out.
///
/// # Errors
/// [`Refusal::BadRequest`] for a name the session never gave or of no object of the sketch or before it; those of
/// [`sketch_edits`] for a pick outside the sketch, and of the sketch for its implicit derivations and for a pick on
/// another turn of a sketch that does not go around.
///
/// # Cost
/// O(1) per candidate, plus a solve and an analysis of the sketch if a pick lies outside it, and O(points + entities)
/// per pick on another turn to find or make its copy.
pub fn dimension_candidates(
    scope: SketchScope<'_>,
    picks: &[DimensionPick],
    names: &mut NameTable,
) -> Result<Vec<DimensionCandidate>, Refusal> {
    let picked = picks
        .iter()
        .map(|pick| Ok((known(pick.name, names)?, pick.turn)))
        .collect::<Result<Vec<_>, Refusal>>()?;
    let outside: Vec<Outside> = picked
        .iter()
        .filter(|(n, _)| scope.sketch.object(n).is_err())
        .map(|(n, _)| Outside::Object(n.clone(), DerivationKind::Convert))
        .collect();
    let (measured, back, measuring) = {
        let translation = Translation::new(scope, names, outside)?;
        let edits: Vec<SketchEdit> = translation.implicit.iter().map(|i| i.edit.clone()).collect();
        let (mut with_derivations, created) = if edits.is_empty() {
            (scope.sketch.clone(), Vec::new())
        } else {
            scope.sketch.edit(&edits).map_err(Refusal::Sketch)?
        };
        // The yielded object of each implicit derivation, with the pick it stands for.
        let back: Vec<(Name, Name)> = translation
            .implicit
            .iter()
            .zip(&created)
            .map(|(implicit, names)| (names[FIRST_YIELDED].clone(), implicit.object.clone()))
            .collect();
        let objects = picked
            .iter()
            .map(|(pick, turn)| {
                let object = match translation.named(pick.clone(), DerivationKind::Convert)? {
                    SketchRef::Name(name) => name,
                    SketchRef::Created { edit, index } => created[edit][index].clone(),
                    SketchRef::OnTurn { .. } => panic!("a name refers to an object on its own turn"),
                };
                with_derivations.object_on_turn(&object, *turn).map_err(Refusal::Sketch)
            })
            .collect::<Result<Vec<Name>, Refusal>>()?;
        let candidates = with_derivations
            .dimension_candidates(&objects)
            .map_err(|e| Refusal::BadRequest(format!("a pick of no object of the sketch: {e:?}")))?;
        (candidates, back, with_derivations)
    };
    let mut reference = |name: &Name| -> Option<WireRef> {
        let (original, turn) = match measuring.original_of(name) {
            Some((original, turn)) => (original, Some(turn)),
            None => (name.clone(), None),
        };
        let of = match back.iter().find(|(yielded, _)| *yielded == original) {
            Some((_, pick)) => TurnedRef::Name { name: names.id(pick) },
            None if scope.sketch.object(&original).is_ok() => TurnedRef::Name {
                name: names.id(&original),
            },
            None => outside_reference(&original, names)?,
        };
        Some(match (turn, of) {
            (Some(turn), of) => WireRef::OnTurn { of, turn },
            (None, TurnedRef::Name { name }) => WireRef::Name { name },
            (None, TurnedRef::PointOf { curve, role }) => WireRef::PointOf { curve, role },
            (None, TurnedRef::Created { op, index }) => WireRef::Created { op, index },
        })
    };
    let candidates = measured.iter().filter_map(|c| {
        let named = constraint_spec(&c.constraint, &mut reference);
        let named = constraint_of(&named, |reference| reference.ok_or(())).ok()?;
        Some(DimensionCandidate {
            constraint: constraint_spec(&named, |reference| *reference),
            dimension: dimension_view(&c.measured, None, None),
        })
    });
    Ok(candidates.collect())
}

/// How an operation names what a derivation would take into a sketch under `name`: by the object outside the sketch it
/// is the image of, or as the centre, the middle or an outermost point of that object's curve. The inverse of what
/// [`Translation::named`] and [`Translation::point_of`] resolve. None for what no operation can name, e.g. the ends of
/// the semi-axes of an ellipse.
fn outside_reference(name: &Name, names: &mut NameTable) -> Option<TurnedRef> {
    let NameBody::Created { role, sources, .. } = name.body() else {
        return None;
    };
    let [source] = sources.as_slice() else {
        return None;
    };
    let role = match role {
        Token::Projected => return Some(TurnedRef::Name { name: names.id(source) }),
        Token::Center => CurvePoint::Center,
        Token::Mid => CurvePoint::Mid,
        Token::Start => CurvePoint::Start,
        Token::End => CurvePoint::End,
        _ => return None,
    };
    Some(TurnedRef::PointOf {
        curve: names.id(source),
        role,
    })
}

/// The points of the open sketch's curves and of the curves outside it that the pointer snaps to, on the session's
/// names. In a spatial sketch only the points the curves outside it bring along, their middles and centres: the others
/// [`snap_points`] offers (crossings, quadrants, tangent and perpendicular points) are points of a plane.
///
/// # Parameters
/// - `sketch`: the current state of the sketch's history.
/// - `outside`: the curves of the model before the sketch, as it takes them.
/// - `anchor`: where a line being drawn starts, if one is.
/// - `shown`: the turns of the flat of a Surface Sketch that the last view of it showed, on which the points are
///   offered; turn 0 alone for a sketch in a plane.
/// - `names`: the session's names, which get the names of the curves.
///
/// # Returns
/// The points as [`snap_points`] offers them.
///
/// # Errors
/// [`Refusal::BadRequest`] for an anchor that is not finite; [`Refusal::Sketch`] if an intersection fails.
///
/// # Cost
/// That of [`snap_points`].
pub fn snap_point_views(
    sketch: &Sketch,
    outside: &[SnapCurve],
    anchor: Option<[f64; 3]>,
    shown: RangeInclusive<i32>,
    names: &mut NameTable,
) -> Result<Vec<SnapPointView>, Refusal> {
    let anchor = anchor
        .map(|at| {
            let at = Vec3::from(at);
            if at.is_finite() {
                Ok(at.xy().with_z(0.0))
            } else {
                Err(Refusal::BadRequest(format!("an anchor at {at:?}")))
            }
        })
        .transpose()?;
    let points = match sketch.space() {
        SketchSpace::Planar => {
            snap_points(&sketch.snap_curves(), outside, anchor, sketch.turns(), shown).map_err(Refusal::Sketch)?
        }
        SketchSpace::Spatial => outside.iter().flat_map(|curve| curve.points.iter().cloned()).collect(),
    };
    Ok(points
        .into_iter()
        .map(|point| SnapPointView {
            position: point.position.into(),
            seen: point.seen.into(),
            kind: match point.kind {
                SnapKind::Intersection { curve_a, curve_b, turn } => SnapKindView::Intersection {
                    curve_a: names.id(&curve_a),
                    curve_b: names.id(&curve_b),
                    turn,
                },
                SnapKind::Quadrant { curve, axis } => SnapKindView::Quadrant {
                    curve: names.id(&curve),
                    axis: match axis {
                        SnapAxis::Horizontal => SnapAxisView::Horizontal,
                        SnapAxis::Vertical => SnapAxisView::Vertical,
                    },
                },
                SnapKind::Tangent { curve } => SnapKindView::Tangent {
                    curve: names.id(&curve),
                },
                SnapKind::Foot { curve, round } => SnapKindView::Foot {
                    curve: names.id(&curve),
                    round,
                },
                SnapKind::Midpoint { curve } => SnapKindView::Midpoint {
                    curve: names.id(&curve),
                },
                SnapKind::ArcMiddle { curve } => SnapKindView::ArcMiddle {
                    curve: names.id(&curve),
                },
                SnapKind::Center { curve } => SnapKindView::Center {
                    curve: names.id(&curve),
                },
                SnapKind::Outermost { curve, end } => SnapKindView::Outermost {
                    curve: names.id(&curve),
                    end: match end {
                        SegmentEnd::Start => SegmentEndView::Start,
                        SegmentEnd::End => SegmentEndView::End,
                    },
                },
                SnapKind::Pierce { curve } => SnapKindView::Pierce {
                    curve: names.id(&curve),
                },
            },
            turn: point.turn,
        })
        .collect())
}

/// What the curves outside the open sketch become in it, on the session's names: the kind of the image a relation to
/// the curve holds for, with the direction of a line and the centre of a circle or an arc. A curve seen edge-on is a
/// line there and a circle in a tilted plane an ellipse, whatever they are in space.
///
/// # Parameters
/// - `outside`: the curves of the model before the sketch, as it takes them.
/// - `names`: the session's names, which get the names of the curves.
///
/// # Returns
/// The images in the order of `outside`.
///
/// # Preconditions
/// The curves are such as a derivation yields: none is a conic by its tangents, a spline of the sketch or a text.
///
/// # Cost
/// O(curves).
pub fn curve_image_views(outside: &[SnapCurve], names: &mut NameTable) -> Vec<CurveImageView> {
    let image = |geometry: &EntityGeometry<Vec3>| match geometry {
        // The ends of a line lie apart, or the curve would be a point there.
        EntityGeometry::Line(line) => (line.end - line.start)
            .normalized()
            .map(|direction| CurveImageKind::Line {
                direction: direction.into(),
            }),
        EntityGeometry::Circle(circle) => Some(CurveImageKind::Round {
            center: circle.center.into(),
        }),
        EntityGeometry::Arc(arc) => Some(CurveImageKind::Round {
            center: arc.center.into(),
        }),
        EntityGeometry::Ellipse(_) | EntityGeometry::EllipticalArc(_) => Some(CurveImageKind::Ellipse),
        EntityGeometry::FixedCurve(_) => Some(CurveImageKind::FixedCurve),
        EntityGeometry::Point(_)
        | EntityGeometry::Conic(_)
        | EntityGeometry::InterpolatingSpline(_)
        | EntityGeometry::ControlPointSpline(_)
        | EntityGeometry::Text(_)
        | EntityGeometry::FixedPlane(_) => panic!("no derivation of a curve yields {geometry:?} as its image"),
    };
    outside
        .iter()
        .filter_map(|curve| {
            let image = image(&curve.geometry)?;
            let curve = names.id(&curve.name);
            Some(CurveImageView { curve, image })
        })
        .collect()
}

/// How many objects an operation creates, if that is known before the sketch applies it: one for the additions but that
/// of a spline or a conic, as many as its kind says for a shape but a conic, none for the operations that only change
/// or remove; `Chamfer`, `Fillet`, `Mirror`, `OffsetEntities`, `AddPattern`, `SetPattern`, `Split`, `Trim`, `Extend`
/// and `Derive` depend on the geometry, `ShowHandle` creates two or none, a spline and a conic added the legs they lack
/// after themselves, and the edits of a spline's form the points and legs its new form takes.
fn creates(op: &SketchOp) -> Option<u32> {
    match op {
        SketchOp::AddEntity {
            geometry: EntitySpec::InterpolatingSpline { .. } | EntitySpec::ControlPointSpline { .. },
            ..
        }
        | SketchOp::AddEntity {
            geometry: EntitySpec::Conic { .. },
            ..
        } => None,
        SketchOp::AddPoint { .. } | SketchOp::AddEntity { .. } | SketchOp::AddConstraint { .. } => Some(1),
        SketchOp::Chamfer { .. }
        | SketchOp::Fillet { .. }
        | SketchOp::Mirror { .. }
        | SketchOp::OffsetEntities { .. }
        | SketchOp::AddPattern { .. }
        | SketchOp::SetPattern { .. }
        | SketchOp::DissolvePattern { .. } => None,
        SketchOp::AddShape { shape, .. } => {
            let Ok(shape) = shape_of(shape, |_| Ok::<(), Infallible>(()), |_, _| Ok(()));
            shape.created().map(|names| names as u32)
        }
        SketchOp::RemoveConstraint { .. }
        | SketchOp::RemoveEntity { .. }
        | SketchOp::RemovePoint { .. }
        | SketchOp::MergePoints { .. }
        | SketchOp::SetValue { .. }
        | SketchOp::SetExpression { .. }
        | SketchOp::SetLabel { .. }
        | SketchOp::RemoveDerivation { .. }
        | SketchOp::HoldDerivation { .. }
        | SketchOp::SetDerivationKind { .. }
        | SketchOp::RemovePattern { .. }
        | SketchOp::SetText { .. } => Some(0),
        SketchOp::Split { .. }
        | SketchOp::Trim { .. }
        | SketchOp::Extend { .. }
        | SketchOp::Derive { .. }
        | SketchOp::ShowHandle { .. }
        | SketchOp::InsertSplinePoint { .. }
        | SketchOp::RaiseSplineDegree { .. }
        | SketchOp::ConvertSpline { .. }
        | SketchOp::Bridge { .. } => None,
    }
}

/// The place of the label of a dimension of a sketch of `space` as it arrives.
///
/// # Errors
/// [`Refusal::BadRequest`] if a coordinate is not finite, or z is not 0 in a planar sketch.
pub(crate) fn label_of(label: [f64; 3], space: SketchSpace) -> Result<Vec3, Refusal> {
    let at = Vec3::from(label);
    let in_space = match space {
        SketchSpace::Planar => {
            compare_exact(at.z, 0.0, "a coordinate as it arrives, checked against the plane")
                == std::cmp::Ordering::Equal
        }
        SketchSpace::Spatial => true,
    };
    if at.is_finite() && in_space {
        Ok(at)
    } else {
        Err(Refusal::BadRequest(format!("a label at {label:?}")))
    }
}

/// The pointer of a drag at `target`, seen along `sight` in a sketch in space, both in the sketch's coordinates.
///
/// # Errors
/// [`Refusal::BadRequest`] for a target or a line of sight that is not finite, and for one without a direction.
pub fn pointer(target: [f64; 3], sight: Option<[f64; 3]>) -> Result<Pointer, Refusal> {
    let at = Vec3::from(target);
    let to = match sight.map(Vec3::from) {
        None => Some(Pointer::from(at)),
        Some(sight) if sight.is_finite() => Pointer::seen_along(at, sight),
        Some(_) => None,
    };
    to.filter(|to| to.at().is_finite())
        .ok_or_else(|| Refusal::BadRequest(format!("a pointer at {target:?} seen along {sight:?}")))
}

/// The name with this number.
///
/// # Errors
/// [`Refusal::BadRequest`] if the session did not give it.
pub fn known(id: NameId, names: &NameTable) -> Result<Name, Refusal> {
    names
        .name(id)
        .cloned()
        .ok_or_else(|| Refusal::BadRequest(format!("the session has no name {}", id.0)))
}

/// The characters of a text its font lacks ([`pm_font::TextOutline::missing`]); none for a text the font has all
/// characters of and for every other entity.
fn missing_characters(entity: &Entity) -> Option<String> {
    let EntityGeometry::Text(text) = &entity.geometry else {
        return None;
    };
    let missing = text.content.outline().missing();
    (!missing.is_empty()).then(|| missing.iter().collect())
}

/// The content of a text: `text` set in the font `font` of `fonts`.
///
/// # Errors
/// [`Refusal::Font`] if the font is missing or cannot be read, or the text cannot be set in it.
pub(crate) fn text_content(text: &str, font: &str, fonts: &dyn FontSource) -> Result<Arc<TextContent>, Refusal> {
    TextContent::set(text, font, fonts).map(Arc::new).map_err(Refusal::Font)
}

/// The kernel's geometry of an entity of the wire, with `r` translating each reference to a point and `content`
/// setting the string of a text in its font.
///
/// # Preconditions
/// The entity is no fixed curve, which only views carry and whose operations are refused before.
fn entity_of<R, Q, X>(
    spec: &EntitySpec<R>,
    mut r: impl FnMut(&R) -> Result<Q, X>,
    content: impl FnOnce(&str, &str) -> Result<Arc<TextContent>, X>,
) -> Result<EntityGeometry<Q>, X> {
    Ok(match spec {
        EntitySpec::Point { point } => EntityGeometry::Point(PointEntity { point: r(point)? }),
        EntitySpec::Line { start, end } => EntityGeometry::Line(LineEntity {
            start: r(start)?,
            end: r(end)?,
        }),
        EntitySpec::Circle { center, radius } => EntityGeometry::Circle(CircleEntity {
            center: r(center)?,
            radius: *radius,
        }),
        EntitySpec::Arc {
            center,
            start,
            mid,
            end,
        } => EntityGeometry::Arc(ArcEntity {
            center: r(center)?,
            start: r(start)?,
            mid: r(mid)?,
            end: r(end)?,
        }),
        EntitySpec::Ellipse { center, major, minor } => EntityGeometry::Ellipse(EllipseEntity {
            center: r(center)?,
            major: r(major)?,
            minor: r(minor)?,
        }),
        EntitySpec::EllipticalArc {
            center,
            major,
            minor,
            start,
            mid,
            end,
        } => EntityGeometry::EllipticalArc(EllipticalArcEntity {
            center: r(center)?,
            major: r(major)?,
            minor: r(minor)?,
            start: r(start)?,
            mid: r(mid)?,
            end: r(end)?,
        }),
        EntitySpec::Conic {
            start,
            end,
            apex,
            shoulder,
        } => EntityGeometry::Conic(ConicEntity {
            start: r(start)?,
            end: r(end)?,
            apex: r(apex)?,
            shoulder: r(shoulder)?,
        }),
        EntitySpec::InterpolatingSpline { points, ends, nodes } => {
            EntityGeometry::InterpolatingSpline(InterpolatingSplineEntity {
                points: points.iter().map(&mut r).collect::<Result<_, _>>()?,
                ends: spline_ends_of(ends, &mut r)?,
                nodes: nodes.clone(),
            })
        }
        EntitySpec::ControlPointSpline {
            points,
            degree,
            closed,
            knots,
        } => EntityGeometry::ControlPointSpline(ControlPointSplineEntity {
            points: points.iter().map(&mut r).collect::<Result<_, _>>()?,
            degree: *degree as usize,
            closed: *closed,
            knots: knots.clone(),
        }),
        EntitySpec::Text {
            origin,
            top,
            text,
            font,
        } => EntityGeometry::Text(TextEntity {
            origin: r(origin)?,
            top: r(top)?,
            content: content(text, font)?,
        }),
        EntitySpec::FixedCurve { .. } | EntitySpec::FixedPlane { .. } => {
            panic!("no fixed curve or plane reaches the geometry of an operation: its operation is refused before")
        }
    })
}

/// The kernel's ends of a spline of the wire: the derivatives in the plane of the sketch (z = 0).
pub(crate) fn spline_ends_of<R, Q, X>(
    spec: &SplineEndsSpec<R>,
    mut r: impl FnMut(&R) -> Result<Q, X>,
) -> Result<CubicEnds<Q>, X> {
    Ok(match spec {
        SplineEndsSpec::Open { start, end } => CubicEnds::Open([
            start.as_ref().map(&mut r).transpose()?,
            end.as_ref().map(&mut r).transpose()?,
        ]),
        SplineEndsSpec::Closed => CubicEnds::Closed,
    })
}

/// The wire form of the ends of a spline, the inverse of [`spline_ends_of`], with `r` translating each handle.
pub(crate) fn spline_ends_spec<P, R>(ends: &CubicEnds<P>, mut r: impl FnMut(&P) -> R) -> SplineEndsSpec<R> {
    match ends {
        CubicEnds::Open([start, end]) => SplineEndsSpec::Open {
            start: start.as_ref().map(&mut r),
            end: end.as_ref().map(&mut r),
        },
        CubicEnds::Closed => SplineEndsSpec::Closed,
    }
}

/// The kernel's place of a split of a place of the wire, with `r` translating the reference to a point.
fn split_place_of<R, Q, X>(spec: &SplitPlaceSpec<R>, r: impl FnOnce(&R) -> Result<Q, X>) -> Result<SplitPlace<Q>, X> {
    Ok(match spec {
        SplitPlaceSpec::At { point } => SplitPlace::At(r(point)?),
        SplitPlaceSpec::Nearest { position } => SplitPlace::Nearest(Vec3::from(*position)),
    })
}

/// The kernel's shape of a shape of the wire, with `r` translating each reference to a point and `content` setting the
/// string of a text in its font.
fn shape_of<R, Q, T, X>(
    spec: &ShapeSpec<R>,
    mut r: impl FnMut(&R) -> Result<Q, X>,
    content: impl FnOnce(&str, &str) -> Result<T, X>,
) -> Result<Shape<Q, T>, X> {
    Ok(match spec {
        ShapeSpec::ArcThrough { start, end, through } => Shape::ArcThrough {
            start: r(start)?,
            end: r(end)?,
            through: Vec3::from(*through),
        },
        ShapeSpec::TangentArc { start, end, tangent } => Shape::TangentArc {
            start: r(start)?,
            end: r(end)?,
            tangent: Vec3::from(*tangent),
        },
        ShapeSpec::CenterArc {
            center,
            start,
            towards,
            end,
            counterclockwise,
            normal,
        } => Shape::CenterArc {
            center: r(center)?,
            start: r(start)?,
            towards: Vec3::from(*towards),
            end: end.as_ref().map(&mut r).transpose()?,
            counterclockwise: *counterclockwise,
            normal: Vec3::from(*normal),
        },
        ShapeSpec::Slot { first, second, width } => Shape::Slot {
            first: r(first)?,
            second: r(second)?,
            width: Vec3::from(*width),
        },
        ShapeSpec::Rectangle { first, opposite } => Shape::Rectangle {
            first: r(first)?,
            opposite: r(opposite)?,
        },
        ShapeSpec::CenterRectangle { center, corner } => Shape::CenterRectangle {
            center: r(center)?,
            corner: r(corner)?,
        },
        ShapeSpec::Polygon { center, corner, sides } => Shape::Polygon {
            center: r(center)?,
            corner: r(corner)?,
            sides: *sides,
        },
        ShapeSpec::Text {
            origin,
            height,
            text,
            font,
        } => Shape::Text {
            origin: r(origin)?,
            height: *height,
            content: content(text, font)?,
        },
        ShapeSpec::Circle { center, on } => Shape::Circle {
            center: r(center)?,
            on: Vec3::from(*on),
        },
        ShapeSpec::Ellipse { center, major, width } => Shape::Ellipse {
            center: r(center)?,
            major: r(major)?,
            width: Vec3::from(*width),
        },
        ShapeSpec::Conic {
            start,
            end,
            apex,
            shoulder,
        } => Shape::Conic {
            start: r(start)?,
            end: r(end)?,
            apex: r(apex)?,
            shoulder: Vec3::from(*shoulder),
        },
    })
}

/// The wire form of the geometry of an entity, with `r` translating each point and `base` the base plane a plane of the
/// frame is.
fn entity_spec<Q, R>(
    geometry: &EntityGeometry<Q>,
    base: Option<BasePlane>,
    mut r: impl FnMut(&Q) -> R,
) -> EntitySpec<R> {
    match geometry {
        EntityGeometry::Point(p) => EntitySpec::Point { point: r(&p.point) },
        EntityGeometry::Line(l) => EntitySpec::Line {
            start: r(&l.start),
            end: r(&l.end),
        },
        EntityGeometry::Circle(c) => EntitySpec::Circle {
            center: r(&c.center),
            radius: c.radius,
        },
        EntityGeometry::Arc(a) => EntitySpec::Arc {
            center: r(&a.center),
            start: r(&a.start),
            mid: r(&a.mid),
            end: r(&a.end),
        },
        EntityGeometry::Ellipse(e) => EntitySpec::Ellipse {
            center: r(&e.center),
            major: r(&e.major),
            minor: r(&e.minor),
        },
        EntityGeometry::EllipticalArc(e) => EntitySpec::EllipticalArc {
            center: r(&e.center),
            major: r(&e.major),
            minor: r(&e.minor),
            start: r(&e.start),
            mid: r(&e.mid),
            end: r(&e.end),
        },
        EntityGeometry::Conic(c) => EntitySpec::Conic {
            start: r(&c.start),
            end: r(&c.end),
            apex: r(&c.apex),
            shoulder: r(&c.shoulder),
        },
        EntityGeometry::InterpolatingSpline(s) => EntitySpec::InterpolatingSpline {
            points: s.points.iter().map(&mut r).collect(),
            ends: spline_ends_spec(&s.ends, &mut r),
            nodes: s.nodes.clone(),
        },
        EntityGeometry::ControlPointSpline(s) => EntitySpec::ControlPointSpline {
            points: s.points.iter().map(&mut r).collect(),
            degree: u32::try_from(s.degree).expect("the degree of a spline is at most the highest degree of a NURBS"),
            closed: s.closed,
            knots: s.knots.clone(),
        },
        EntityGeometry::Text(t) => EntitySpec::Text {
            origin: r(&t.origin),
            top: r(&t.top),
            text: t.content.text().to_string(),
            font: t.content.font().to_string(),
        },
        EntityGeometry::FixedCurve(f) => EntitySpec::FixedCurve {
            ends: f.ends.as_ref().map(|[a, b]| [r(a), r(b)]),
        },
        EntityGeometry::FixedPlane(p) => EntitySpec::FixedPlane {
            origin: p.origin.into(),
            normal: p.normal.into(),
            base,
        },
    }
}

/// The kernel's constraint of a constraint of the wire, with `r` translating each reference to a point or entity.
pub fn constraint_of<R, Q: Clone, X>(
    spec: &ConstraintSpec<R>,
    mut r: impl FnMut(&R) -> Result<Q, X>,
) -> Result<Constraint<Q, Q>, X> {
    use ConstraintSpec as S;
    Ok(match spec {
        S::HorizontalLine { line } => Constraint::Geometric(G::HorizontalLine { line: r(line)? }),
        S::HorizontalPoints { a, b } => Constraint::Geometric(G::HorizontalPoints { a: r(a)?, b: r(b)? }),
        S::VerticalLine { line } => Constraint::Geometric(G::VerticalLine { line: r(line)? }),
        S::VerticalPoints { a, b } => Constraint::Geometric(G::VerticalPoints { a: r(a)?, b: r(b)? }),
        S::DepthLine { line } => Constraint::Geometric(G::DepthLine { line: r(line)? }),
        S::DepthPoints { a, b } => Constraint::Geometric(G::DepthPoints { a: r(a)?, b: r(b)? }),
        S::PointOnPlane { point, plane } => Constraint::Geometric(G::PointOnPlane {
            point: r(point)?,
            plane: r(plane)?,
        }),
        S::LineOnPlane { line, plane } => Constraint::Geometric(G::LineOnPlane {
            line: r(line)?,
            plane: r(plane)?,
        }),
        S::Parallel { line_a, line_b } => Constraint::Geometric(G::Parallel {
            line_a: r(line_a)?,
            line_b: r(line_b)?,
        }),
        S::Perpendicular { curve_a, curve_b } => Constraint::Geometric(G::Perpendicular {
            curve_a: r(curve_a)?,
            curve_b: r(curve_b)?,
        }),
        S::Collinear { line_a, line_b } => Constraint::Geometric(G::Collinear {
            line_a: r(line_a)?,
            line_b: r(line_b)?,
        }),
        S::Tangent { curve_a, curve_b } => Constraint::Geometric(G::Tangent {
            curve_a: r(curve_a)?,
            curve_b: r(curve_b)?,
        }),
        S::CurvatureContinuous { curve_a, curve_b } => Constraint::Geometric(G::CurvatureContinuous {
            curve_a: r(curve_a)?,
            curve_b: r(curve_b)?,
        }),
        S::G3 { curve_a, curve_b } => Constraint::Geometric(G::G3 {
            curve_a: r(curve_a)?,
            curve_b: r(curve_b)?,
        }),
        S::Concentric { a, b } => Constraint::Geometric(G::Concentric { a: r(a)?, b: r(b)? }),
        S::EqualLength { line_a, line_b } => Constraint::Geometric(G::EqualLength {
            line_a: r(line_a)?,
            line_b: r(line_b)?,
        }),
        S::EqualDistance { a, b, c, d } => Constraint::Geometric(G::EqualDistance {
            a: r(a)?,
            b: r(b)?,
            c: r(c)?,
            d: r(d)?,
        }),
        S::EqualRadius { a, b } => Constraint::Geometric(G::EqualRadius { a: r(a)?, b: r(b)? }),
        S::Midpoint { point, curve } => Constraint::Geometric(G::Midpoint {
            point: r(point)?,
            curve: r(curve)?,
        }),
        S::Symmetric { a, b, line } => Constraint::Geometric(G::Symmetric {
            a: r(a)?,
            b: r(b)?,
            line: r(line)?,
        }),
        S::PointOnCurve { point, curve } => Constraint::Geometric(G::PointOnCurve {
            point: r(point)?,
            curve: r(curve)?,
        }),
        S::Fix { point } => Constraint::Geometric(G::Fix { point: r(point)? }),
        S::PointPointDistance { a, b, value } => Constraint::Value(V::PointPointDistance {
            a: r(a)?,
            b: r(b)?,
            value: *value,
        }),
        S::PointLineDistance { point, line, value } => Constraint::Value(V::PointLineDistance {
            point: r(point)?,
            line: r(line)?,
            value: *value,
        }),
        S::LineLineDistance { line_a, line_b, value } => Constraint::Value(V::LineLineDistance {
            line_a: r(line_a)?,
            line_b: r(line_b)?,
            value: *value,
        }),
        S::HorizontalDistance { a, b, value } => Constraint::Value(V::HorizontalDistance {
            a: r(a)?,
            b: r(b)?,
            value: *value,
        }),
        S::VerticalDistance { a, b, value } => Constraint::Value(V::VerticalDistance {
            a: r(a)?,
            b: r(b)?,
            value: *value,
        }),
        S::DepthDistance { a, b, value } => Constraint::Value(V::DepthDistance {
            a: r(a)?,
            b: r(b)?,
            value: *value,
        }),
        S::Angle {
            line_a,
            line_b,
            value,
            supplementary,
        } => Constraint::Value(V::Angle {
            line_a: r(line_a)?,
            line_b: r(line_b)?,
            value: *value,
            supplementary: *supplementary,
        }),
        S::Radius { circle, value } => Constraint::Value(V::Radius {
            circle: r(circle)?,
            value: *value,
        }),
        S::Diameter { circle, value } => Constraint::Value(V::Diameter {
            circle: r(circle)?,
            value: *value,
        }),
        S::DistanceRatio {
            a,
            b,
            c,
            d,
            parts,
            value,
        } => Constraint::Value(V::DistanceRatio {
            a: r(a)?,
            b: r(b)?,
            c: r(c)?,
            d: r(d)?,
            parts: *parts,
            value: *value,
        }),
        S::CurveFraction { point, curve, value } => Constraint::Value(V::CurveFraction {
            point: r(point)?,
            curve: r(curve)?,
            value: *value,
        }),
        S::ArcAngle { arc, value } => Constraint::Value(V::ArcAngle {
            arc: r(arc)?,
            value: *value,
        }),
        S::Rho { conic, value } => Constraint::Value(V::Rho {
            conic: r(conic)?,
            value: *value,
        }),
    })
}

/// The wire form of a constraint, with `r` translating each point and entity.
pub fn constraint_spec<Q, R>(constraint: &Constraint<Q, Q>, mut r: impl FnMut(&Q) -> R) -> ConstraintSpec<R> {
    use ConstraintSpec as S;
    match constraint {
        Constraint::Geometric(g) => match g {
            G::HorizontalLine { line } => S::HorizontalLine { line: r(line) },
            G::HorizontalPoints { a, b } => S::HorizontalPoints { a: r(a), b: r(b) },
            G::VerticalLine { line } => S::VerticalLine { line: r(line) },
            G::VerticalPoints { a, b } => S::VerticalPoints { a: r(a), b: r(b) },
            G::DepthLine { line } => S::DepthLine { line: r(line) },
            G::DepthPoints { a, b } => S::DepthPoints { a: r(a), b: r(b) },
            G::PointOnPlane { point, plane } => S::PointOnPlane {
                point: r(point),
                plane: r(plane),
            },
            G::LineOnPlane { line, plane } => S::LineOnPlane {
                line: r(line),
                plane: r(plane),
            },
            G::Parallel { line_a, line_b } => S::Parallel {
                line_a: r(line_a),
                line_b: r(line_b),
            },
            G::Perpendicular { curve_a, curve_b } => S::Perpendicular {
                curve_a: r(curve_a),
                curve_b: r(curve_b),
            },
            G::Collinear { line_a, line_b } => S::Collinear {
                line_a: r(line_a),
                line_b: r(line_b),
            },
            G::Tangent { curve_a, curve_b } => S::Tangent {
                curve_a: r(curve_a),
                curve_b: r(curve_b),
            },
            G::CurvatureContinuous { curve_a, curve_b } => S::CurvatureContinuous {
                curve_a: r(curve_a),
                curve_b: r(curve_b),
            },
            G::G3 { curve_a, curve_b } => S::G3 {
                curve_a: r(curve_a),
                curve_b: r(curve_b),
            },
            G::Concentric { a, b } => S::Concentric { a: r(a), b: r(b) },
            G::EqualLength { line_a, line_b } => S::EqualLength {
                line_a: r(line_a),
                line_b: r(line_b),
            },
            G::EqualDistance { a, b, c, d } => S::EqualDistance {
                a: r(a),
                b: r(b),
                c: r(c),
                d: r(d),
            },
            G::EqualRadius { a, b } => S::EqualRadius { a: r(a), b: r(b) },
            G::Midpoint { point, curve } => S::Midpoint {
                point: r(point),
                curve: r(curve),
            },
            G::Symmetric { a, b, line } => S::Symmetric {
                a: r(a),
                b: r(b),
                line: r(line),
            },
            G::PointOnCurve { point, curve } => S::PointOnCurve {
                point: r(point),
                curve: r(curve),
            },
            G::Fix { point } => S::Fix { point: r(point) },
        },
        Constraint::Value(v) => match v {
            V::PointPointDistance { a, b, value } => S::PointPointDistance {
                a: r(a),
                b: r(b),
                value: *value,
            },
            V::PointLineDistance { point, line, value } => S::PointLineDistance {
                point: r(point),
                line: r(line),
                value: *value,
            },
            V::LineLineDistance { line_a, line_b, value } => S::LineLineDistance {
                line_a: r(line_a),
                line_b: r(line_b),
                value: *value,
            },
            V::HorizontalDistance { a, b, value } => S::HorizontalDistance {
                a: r(a),
                b: r(b),
                value: *value,
            },
            V::VerticalDistance { a, b, value } => S::VerticalDistance {
                a: r(a),
                b: r(b),
                value: *value,
            },
            V::DepthDistance { a, b, value } => S::DepthDistance {
                a: r(a),
                b: r(b),
                value: *value,
            },
            V::Angle {
                line_a,
                line_b,
                value,
                supplementary,
            } => S::Angle {
                line_a: r(line_a),
                line_b: r(line_b),
                value: *value,
                supplementary: *supplementary,
            },
            V::Radius { circle, value } => S::Radius {
                circle: r(circle),
                value: *value,
            },
            V::Diameter { circle, value } => S::Diameter {
                circle: r(circle),
                value: *value,
            },
            V::DistanceRatio {
                a,
                b,
                c,
                d,
                parts,
                value,
            } => S::DistanceRatio {
                a: r(a),
                b: r(b),
                c: r(c),
                d: r(d),
                parts: *parts,
                value: *value,
            },
            V::CurveFraction { point, curve, value } => S::CurveFraction {
                point: r(point),
                curve: r(curve),
                value: *value,
            },
            V::ArcAngle { arc, value } => S::ArcAngle {
                arc: r(arc),
                value: *value,
            },
            V::Rho { conic, value } => S::Rho {
                conic: r(conic),
                value: *value,
            },
        },
    }
}

/// The wire form of a frame.
pub fn frame_view(frame: &Frame) -> FrameView {
    FrameView {
        origin: frame.origin().into(),
        x: frame.x().into(),
        y: frame.y().into(),
        z: frame.z().into(),
    }
}

/// What a request on the open sketch reports with its view.
#[derive(Clone, Copy, Debug)]
pub struct SketchViewParts<'a> {
    /// The sketch feature.
    pub feature: NameId,
    /// The names the request created, per operation.
    pub created: &'a [Vec<Name>],
    /// The state of the sketch's history that a preview is shown over, which tells what the preview adds
    /// ([`Sketch::added_since`]); none unless the sketch is a preview.
    pub previewed_over: Option<&'a Sketch>,
    /// Whether to send the regions: not while dragging or previewing, where the shape changes with every step of the
    /// pointer (in a Surface Sketch they are an imprint into its Faces, which costs about a tenth of a second).
    pub regions: bool,
    /// Whether the sketch's history has a step back.
    pub can_undo: bool,
    /// Whether the sketch's history has a step forward.
    pub can_redo: bool,
    /// The revision of the sketch's history.
    pub revision: u32,
    /// The assembly around the part while it is edited in context.
    pub around: Option<&'a Surroundings>,
    /// What a Surface Sketch adds; none for a sketch in a plane or in space.
    pub surface: Option<SurfaceViewParts<'a>>,
    /// How far what the derivations take lies beside the plane of the sketch ([`BesidePlane`]).
    pub beside: &'a BesidePlane,
}

/// How far what a derivation takes lies beside the plane of the open sketch, nearest and farthest, by the names of its
/// sources ([`beside_key`]); none where it lies in the plane. Kept by the sources and not by the derivation, whose name
/// another one gets once a step of the history is taken back.
pub type BesidePlane = BTreeMap<Vec<Name>, Option<[f64; 2]>>;

/// The key of a derivation in [`BesidePlane`], the names of its sources; none for one that has no distance from the
/// plane: of another kind than `Convert`, held, or without sources.
fn beside_key(derivation: &Derivation) -> Option<Vec<Name>> {
    let measured = derivation.kind == DerivationKind::Convert && !derivation.held && !derivation.sources.is_empty();
    measured.then(|| derivation.sources.iter().map(|source| source.name().clone()).collect())
}

/// Measures into `beside` what the derivations of the sketch of `scope` take that is not in it yet: those of `Convert`
/// that follow their sources, in a planar sketch on no Faces.
///
/// # Cost
/// Per derivation a lookup; per new one that of [`State::beside_plane`].
pub(crate) fn measure_beside(scope: SketchScope<'_>, beside: &mut BesidePlane) {
    if scope.faces.is_some() || scope.sketch.space() == SketchSpace::Spatial {
        return;
    }
    for (_, derivation) in scope.sketch.derivations() {
        if let Some(key) = beside_key(derivation) {
            beside
                .entry(key)
                .or_insert_with(|| scope.beside_plane(&derivation.sources));
        }
    }
}

/// What the view of an open Surface Sketch is drawn on.
#[derive(Clone, Copy, Debug)]
pub struct SurfaceViewParts<'a> {
    /// The placement on its Faces.
    pub placement: &'a SurfacePlacement,
    /// The state the sketch lies on, before it: what its regions are found on.
    pub input: &'a State,
    /// The Faces laid into the flat as the UI holds them, which the regions are laid on.
    pub laid: &'a LaidFaces,
    /// The quality `laid` was laid at, at which the regions are laid alike.
    pub quality: MeshQuality,
    /// Whether to send `laid`: when the sketch opens, since they do not change while it is open.
    pub send_laid: bool,
}

/// The open sketch as the UI draws it, in the sketch's coordinates, its curves and regions at the default quality; for
/// a Surface Sketch its Faces in the flat and the turns that reach as far as the sketch does ([`surface_view`]), and
/// its regions on its Faces, laid on the laid Faces ([`laid_region_view`]).
///
/// # Cost
/// O(objects) plus the sampling of every entity, with regions the regions and their triangulation, for a Surface
/// Sketch found on its Faces and laid on them ([`SurfaceRegions::new`], [`SurfaceRegions::laid`]), and for a Surface
/// Sketch the copying of its laid Faces into the envelope.
pub fn sketch_view(
    sketch: &Sketch,
    parts: SketchViewParts<'_>,
    names: &mut NameTable,
    writer: &mut EnvelopeWriter,
) -> SketchView {
    let analysis = sketch.analysis();
    let partners = sketch.corner_partners();
    let points = sketch
        .points()
        .map(|(id, p)| SketchPointView {
            corner_partner: partners.get(&id).map(|&other| names.id(&sketch.point(other).name)),
            held_on: analysis.held_on(&p.name).map(|curve| names.id(curve)).collect(),
            same_x: analysis.level_with(&p.name, 0).map(|first| names.id(first)),
            same_y: analysis.level_with(&p.name, 1).map(|first| names.id(first)),
            name: names.id(&p.name),
            position: p.position.into(),
            defined: analysis.is_determined(&p.name),
            derivation: sketch
                .derivation_of(SketchObject::Point(id))
                .map(|d| names.id(&sketch.derivation(d).name)),
            copy: p.copy.map(|c| TurnCopyView {
                of: names.id(&sketch.point(c.of).name),
                turn: c.turn,
            }),
            instance: p
                .instance
                .map(|i| instance_view(sketch, i, |s, of| &s.point(of).name, names)),
        })
        .collect();
    let mut content = Box2::from_points(sketch.points().map(|(_, p)| p.position.xy()));
    let entities = sketch
        .entities()
        .map(|(id, e)| SketchEntityView {
            name: names.id(&e.name),
            geometry: entity_spec(
                &sketch.named_geometry(id),
                sketch.frame_plane_of(id).map(base_plane_of),
                |p| names.id(p),
            ),
            construction: e.construction,
            defined: analysis.is_determined(&e.name),
            polylines: entity_polylines(sketch, id, default_quality())
                .iter()
                .map(|polyline| {
                    content = content.union(&Box2::from_points(polyline.iter().map(|p| p.xy())));
                    writer.push_f32(&flat(polyline, None))
                })
                .collect(),
            derivation: sketch
                .derivation_of(SketchObject::Entity(id))
                .map(|d| names.id(&sketch.derivation(d).name)),
            copy: e.copy.map(|c| TurnCopyView {
                of: names.id(&sketch.entity(c.of).name),
                turn: c.turn,
            }),
            instance: e
                .instance
                .map(|i| instance_view(sketch, i, |s, of| &s.entity(of).name, names)),
            fullness: sketch.fullness(id),
            missing_characters: missing_characters(sketch.entity(id)),
        })
        .collect();
    let constraints = sketch
        .constraints()
        .map(|(id, c)| SketchConstraintView {
            name: names.id(&c.name),
            constraint: constraint_spec(&sketch.named_constraint(id), |n| names.id(n)),
            dimension: sketch
                .measure(id)
                .map(|m| dimension_view(&m, c.label, c.expression.as_ref())),
        })
        .collect();
    // Regions that cannot be formed (e.g. curves touching to second order) leave no area a feature could use.
    let regions = match (parts.regions, parts.surface) {
        (false, _) => Vec::new(),
        (true, None) => sketch.regions().map_or_else(
            |_| Vec::new(),
            |regions| {
                regions
                    .iter()
                    .map(|r| region_view(r, None, default_quality(), names, writer))
                    .collect()
            },
        ),
        (true, Some(surface)) => SurfaceRegions::new(surface.input, surface.placement, sketch).map_or_else(
            |_| Vec::new(),
            |regions| {
                let laid = regions.laid(surface.placement, surface.laid, surface.quality);
                regions
                    .regions()
                    .iter()
                    .zip(&laid)
                    .map(|(region, on)| laid_region_view(&region.name, on, Some(surface.laid), None, names, writer))
                    .collect()
            },
        ),
    };
    SketchView {
        feature: parts.feature,
        space: match sketch.space() {
            SketchSpace::Planar => SketchSpaceView::Planar,
            SketchSpace::Spatial => SketchSpaceView::Spatial,
        },
        frame: frame_view(sketch.frame()),
        points,
        origin: names.id(&sketch.point(sketch.origin()).name),
        entities,
        constraints,
        regions,
        created: parts.created.iter().map(|c| names.ids(c)).collect(),
        previewed: parts
            .previewed_over
            .map_or_else(Vec::new, |history| names.ids(&sketch.added_since(history))),
        derivations: sketch
            .derivations()
            .map(|(_, d)| SketchDerivationView {
                name: names.id(&d.name),
                kind: kind_spec(d.kind),
                sources: d.sources.iter().map(|r| names.id(r.name())).collect(),
                own_sources: d
                    .own
                    .iter()
                    .map(|source| names.id(&sketch.entity(source.entity).name))
                    .collect(),
                construction: d.construction,
                held: d.held,
                link: parts
                    .around
                    .and_then(|around| around.link_of(d))
                    .map(|link| SketchLinkView {
                        component: names.ids(link.component.names()),
                        from: link.from.map(|from| names.ids(from.names())),
                    }),
                beside: beside_key(d).and_then(|key| parts.beside.get(&key).copied().flatten()),
            })
            .collect(),
        patterns: pattern_views(sketch, names),
        can_undo: parts.can_undo,
        can_redo: parts.can_redo,
        revision: parts.revision,
        surface: parts.surface.map(|surface| {
            surface_view(
                surface.placement,
                surface.send_laid.then_some(surface.laid),
                &content,
                names,
                writer,
            )
        }),
    }
}

/// The Faces `laid` of the Surface Sketch placed by `placement` at the stage `stage` between the Faces and the flat
/// ([`UnwrapStageView`]), with their corners on the turns `turns`.
///
/// # Preconditions
/// `laid` are the Faces of `placement` laid; `turns` holds no turn where the flat does not go around.
///
/// # Errors
/// [`Refusal::BadRequest`] for a stage outside [0, 1].
///
/// # Cost
/// That of [`SurfacePlacement::bent_stage`], and the copying of its points into the envelope.
pub(crate) fn unwrap_stage_view(
    placement: &SurfacePlacement,
    laid: &LaidFaces,
    turns: Vec<i32>,
    stage: f64,
    writer: &mut EnvelopeWriter,
) -> Result<UnwrapStageView, Refusal> {
    let within = !stage.is_nan()
        && compare_exact(stage, 0.0, "a stage as asked") != Ordering::Less
        && compare_exact(stage, 1.0, "a stage as asked") != Ordering::Greater;
    if !within {
        return Err(Refusal::BadRequest(format!("a stage lies in [0, 1], not {stage}")));
    }
    let staged = placement.bent_stage(laid, &turns, stage);
    let faces = staged
        .faces
        .iter()
        .map(|face| StagedFaceView {
            positions: writer.push_f32(&flat(&face.points, None)),
            normals: writer.push_f32(&flat(&face.normals, None)),
            side_normals: writer.push_f32(&flat(&face.side_normals, None)),
            on_turns: face
                .on_turns
                .iter()
                .map(|points| writer.push_f32(&flat(points, None)))
                .collect(),
        })
        .collect();
    Ok(UnwrapStageView { stage, turns, faces })
}

/// What the view of a Surface Sketch adds (`SurfaceSketchView`): its Faces laid into the flat where given, and the turns
/// shown
/// around the sketch, whose box in the flat is `content` ([`Turns::shown`]), each with its motion, its label
/// ([`Turns::label`]) and, with turns about a point, the outline of its sector ([`Turns::sector_outline`]) and the cut
/// out to the farthest point of the sketch and the Faces from the centre, where every turn ends.
///
/// # Cost
/// The copying of the laid Faces into the envelope where given, and O(1) per turn shown.
fn surface_view(
    placement: &SurfacePlacement,
    laid: Option<&LaidFaces>,
    content: &Box2,
    names: &mut NameTable,
    writer: &mut EnvelopeWriter,
) -> SurfaceSketchView {
    let flattening = placement.flattening();
    let (turns, extent) = (flattening.turns(), flattening.extent());
    let laid = laid.map(|laid| LaidFacesView {
        faces: laid
            .faces
            .iter()
            .map(|face| LaidFaceView {
                face: names.id(&placement.faces()[face.face].name),
                flat: writer.push_f32(&flat_xy(&face.flat)),
                positions: writer.push_f32(&flat(&face.points, None)),
                normals: writer.push_f32(&flat(&face.normals, None)),
                side_normals: writer.push_f32(&flat(&face.side_normals, None)),
                triangles: writer.push_u32(&face.triangles),
                outline: face.outline.iter().map(|chain| writer.push_u32(chain)).collect(),
                changes: writer.push_f32(
                    &face
                        .changes
                        .iter()
                        .flat_map(|change| [change.length as f32, change.angle as f32])
                        .collect::<Vec<f32>>(),
                ),
            })
            .collect(),
        joins: laid.joins.iter().map(|j| writer.push_f32(&flat_xy(j))).collect(),
        ends: laid.ends.iter().map(|c| writer.push_f32(&flat_xy(c))).collect(),
    });
    let drawn = content.union(&extent);
    // Rotations keep the distance from the centre, so every turn of what is drawn lies within this radius.
    let reach = turns.cut().map(|(center, direction)| {
        let radius = largest_exact(
            drawn.corners().map(|c| (c - center).length()),
            0.0,
            "the farthest corner of a box, which is its farthest point",
        );
        (center, direction, radius)
    });
    let shown = turns
        .shown(content, &extent)
        .map(|k| {
            let motion = turns.power(k);
            let (rotation, shift) = (motion.rotation(), motion.shift());
            TurnView {
                turn: k,
                motion: [rotation.x, rotation.y, shift.x, shift.y],
                label: (k != 0).then(|| turns.label(k, &extent).into()),
                clip: reach.and_then(|(_, _, radius)| {
                    let outline = turns.sector_outline(k, radius)?;
                    Some(outline.into_iter().map(Into::into).collect())
                }),
            }
        })
        .collect();
    SurfaceSketchView {
        laid,
        turns: shown,
        cut: reach.map(|(center, direction, radius)| [center.into(), (center + direction * radius).into()]),
        face_count: placement.faces().len() as u32,
        largest_strain: flattening.largest_change().map(|change| change.length),
        largest_angle_change: flattening.largest_change().map(|change| change.angle),
        goes_around: !matches!(turns, Turns::None),
    }
}

/// The solved sketch `sketch` of `state` as a model view shows it, in world coordinates: the entities that are not
/// construction geometry as polylines with the middle of each, the regions, and the pieces of the curves as polylines
/// with the middle of each, all at `quality`. Pieces that cannot be formed leave none to pick; a feature that takes
/// one reports why.
///
/// # Preconditions
/// The index `sketch` is below the number of sketches of the state.
///
/// # Cost
/// The sampling of every entity and every piece, the forming of the pieces on first use
/// ([`State::sketch_pieces`]), and the triangulation of every region.
pub fn sketch_display(
    state: &State,
    sketch: u32,
    quality: MeshQuality,
    names: &mut NameTable,
    writer: &mut EnvelopeWriter,
) -> SketchDisplay {
    let entry = state.sketch_at(sketch);
    let cut = state.sketch_pieces(sketch).unwrap_or_default();
    let sketch = &entry.sketch;
    let place = entry.place();
    let curves = sketch
        .entities()
        .filter(|(_, e)| !e.construction)
        .map(|(id, e)| {
            let (polylines, middle) = placed_entity(sketch, place, id, quality);
            SketchCurveView {
                entity: names.id(&e.name),
                curve: sketch.entity_curve(id).ok().flatten().map(|c| curve_kind(&c.curve)),
                middle: middle.map(Into::into),
                polylines: polylines
                    .iter()
                    .map(|polyline| writer.push_f32(&flat(polyline, None)))
                    .collect(),
            }
        })
        .collect();
    SketchDisplay {
        feature: names.id(&entry.name),
        frame: frame_view(sketch.frame()),
        curves,
        regions: match (entry.faces(), entry.regions_on_faces()) {
            (Some(placement), Some(regions)) => {
                let laid = regions.laid_faces(placement, quality);
                regions
                    .regions()
                    .iter()
                    .zip(regions.laid(placement, &laid, quality))
                    .map(|(region, on)| laid_region_view(&region.name, &on, None, Some(&laid), names, writer))
                    .collect()
            }
            _ => entry
                .regions
                .iter()
                .map(|r| region_view(r, Some(entry), quality, names, writer))
                .collect(),
        },
        region_gaps: entry.gaps.iter().map(|gap| region_gap_view(gap, names)).collect(),
        points: sketch
            .points()
            .filter_map(|(_, p)| {
                let at = place.point_in_space(p.position)?;
                Some(SketchDisplayPoint {
                    point: names.id(&p.name),
                    position: [at.x, at.y, at.z],
                })
            })
            .collect(),
        pieces: cut
            .iter()
            .filter_map(|piece| {
                // A piece lies on the Faces of a Surface Sketch as a whole or not at all: the boundary cuts it.
                let on_faces = sketch.entity(piece.entity).geometry.curve_on_faces();
                let (polyline, middle) = placed_polyline(place, (&piece.curve, on_faces), piece.t0, piece.t1, quality)?;
                Some(SketchPieceView {
                    name: names.id(&piece.name),
                    entity: names.id(&sketch.entity(piece.entity).name),
                    polyline: writer.push_f32(&flat(&polyline, None)),
                    middle: middle.into(),
                })
            })
            .collect(),
    }
}

/// An entity as a model view shows it, carried by the place `place` of its sketch: the polylines along it in world
/// coordinates, one per connected piece, and the point in the middle of its curve for a label; no point for a point
/// entity, a text (whose curves are its strokes), a degenerate entity and a curve of which nothing lies on the Faces.
/// In a frame the polylines are those of [`entity_polylines`]; on Faces the images of its curves
/// ([`placed_polyline`]) and the points of its point entity or of a degenerate entity that lie on the Faces.
fn placed_entity(
    sketch: &Sketch,
    place: SketchPlace<'_>,
    id: EntityId,
    quality: MeshQuality,
) -> (Vec<Vec<Vec3>>, Option<Vec3>) {
    // The curve of an entity that is one curve; none for the others.
    let curve = sketch.entity_curve(id).ok().flatten();
    if let SketchPlace::Frame(frame) = place {
        let polylines = entity_polylines(sketch, id, quality)
            .into_iter()
            .map(|polyline| polyline.into_iter().map(|p| frame.global(p)).collect())
            .collect();
        return (polylines, curve.and_then(|c| place.point_in_space(c.middle())));
    }
    let on_faces = sketch.entity(id).geometry.curve_on_faces();
    match sketch.entity_curves(id) {
        Ok(curves) if !curves.is_empty() => {
            let (polylines, middles): (Vec<_>, Vec<_>) = curves
                .iter()
                .filter_map(|n| placed_polyline(place, (&n.curve.curve, on_faces), n.curve.t0, n.curve.t1, quality))
                .unzip();
            (polylines, curve.and(middles.first().copied()))
        }
        Ok(_) | Err(_) => {
            let points = sketch.entity(id).geometry.points();
            let placed = points
                .into_iter()
                .filter_map(|p| place.point_in_space(sketch.point(p).position));
            (vec![placed.collect()], None)
        }
    }
}

/// The curve `curve` of a sketch over [t0, t1], with the Curve on the Faces it was converted from, in world
/// coordinates as one polyline at `quality` and the point in its middle for a label, carried by the place `place` of
/// its sketch ([`SketchPlace::placed_curve`]): on Faces the pieces of its image joined in their order; none where
/// nothing of it lies on the Faces or its image cannot be formed.
fn placed_polyline(
    place: SketchPlace<'_>,
    (curve, on_faces): (&Curve, Option<&CurveOnFaces>),
    t0: f64,
    t1: f64,
    quality: MeshQuality,
) -> Option<(Vec<Vec3>, Vec3)> {
    let placed = place.placed_curve(curve, on_faces, t0, t1).ok()?;
    let mut polyline: Vec<Vec3> = Vec::new();
    for (piece, a, b) in placed.pieces {
        let sampled = piece.polyline(a, b, quality.chord(), Some(quality.angle()));
        // Each piece begins where the one before it ends, on the Edge between them.
        let skip = usize::from(!polyline.is_empty());
        polyline.extend(sampled.into_iter().skip(skip));
    }
    Some((polyline, placed.middle?))
}

/// Polylines along an entity in the sketch's coordinates, one per connected piece: its curve sampled at `quality`, of
/// a text each contour of its outline (its strokes in their order, joined); the point of a point entity; for an entity
/// without a valid curve at its solved position (degenerate) its points, which is what is left of it to see.
fn entity_polylines(sketch: &Sketch, id: EntityId, quality: MeshQuality) -> Vec<Vec<Vec3>> {
    let points = || {
        sketch
            .entity(id)
            .geometry
            .points()
            .into_iter()
            .map(|p| sketch.point(p).position)
            .collect()
    };
    let sample = |c: &EntityCurve| c.curve.polyline(c.t0, c.t1, quality.chord(), Some(quality.angle()));
    if let EntityGeometry::Text(text) = &sketch.entity(id).geometry {
        let Ok(strokes) = sketch.entity_curves(id) else {
            return vec![points()];
        };
        let mut strokes = strokes.into_iter();
        return text
            .content
            .outline()
            .contours()
            .iter()
            .map(|contour| {
                let mut polyline: Vec<Vec3> = Vec::new();
                for stroke in strokes.by_ref().take(contour.len()) {
                    let sampled = sample(&stroke.curve);
                    // Each stroke begins where the one before it ends.
                    let skip = usize::from(!polyline.is_empty());
                    polyline.extend(sampled.into_iter().skip(skip));
                }
                polyline
            })
            .collect();
    }
    match sketch.entity_curve(id) {
        Ok(Some(c)) => vec![sample(&c)],
        Ok(None) | Err(_) => vec![points()],
    }
}

/// The wire form of why curves of a spatial sketch bound no regions.
fn region_gap_view(gap: &RegionGap, names: &mut NameTable) -> RegionGapView {
    match gap {
        RegionGap::NotClosed => RegionGapView::NotClosed,
        RegionGap::NotFlat { entities, deviation } => RegionGapView::NotFlat {
            entities: names.ids(entities),
            deviation: *deviation,
        },
        RegionGap::Failed { entities, error } => RegionGapView::Failed {
            entities: names.ids(entities),
            error: error_view(error, names),
        },
    }
}

/// A region as triangles at `quality`: in world coordinates in a model view, which gives the `entry` of its sketch, in
/// the coordinates of the sketch otherwise.
fn region_view(
    region: &Region,
    entry: Option<&SketchEntry>,
    quality: MeshQuality,
    names: &mut NameTable,
    writer: &mut EnvelopeWriter,
) -> RegionView {
    let (points, triangles) = region.mesh(quality.chord(), quality.angle());
    let place = entry.map_or_else(|| region.plane.to_world(), |entry| entry.region_to_world(region));
    let points: Vec<Vec3> = points.into_iter().map(|p| place.apply_point(p)).collect();
    RegionView {
        name: names.id(&region.name),
        positions: writer.push_f32(&flat(&points, None)),
        triangles: writer.push_u32(&triangles),
        in_sketch_profile: region.in_sketch_profile(),
        starts_reversed: entry.is_some_and(|entry| entry.starts_reversed(region)),
        laid: None,
    }
}

/// A region of a Surface Sketch named `name` laid on the laid Faces as triangles: in an open sketch's view (`open`
/// given) at its points in the flat as the sketch's coordinates, with where it lies on the laid Faces; in a model view
/// (`on_faces` given) at its points on the Faces, in world coordinates. A region of a Surface Sketch is no part of a
/// profile of the sketch as a whole.
///
/// # Preconditions
/// Exactly one of `open` and `on_faces` is given: the laid Faces `region` was laid on.
///
/// # Cost
/// O(corners + triangles) of the region, copied into the envelope.
fn laid_region_view(
    name: &Name,
    region: &LaidRegion,
    open: Option<&LaidFaces>,
    on_faces: Option<&LaidFaces>,
    names: &mut NameTable,
    writer: &mut EnvelopeWriter,
) -> RegionView {
    let (positions, laid) = match (open, on_faces) {
        (Some(laid), None) => {
            let flat: Vec<Vec3> = region.flat(laid).into_iter().map(|p| p.with_z(0.0)).collect();
            let triangles: Vec<u32> = region
                .corners
                .iter()
                .flat_map(|(face, corner)| [*face as u32, corner.triangle])
                .collect();
            let weights: Vec<f64> = region.corners.iter().flat_map(|(_, corner)| corner.weights).collect();
            let laid = LaidRegionView {
                triangles: writer.push_u32(&triangles),
                weights: writer.push_f32(&single(&weights)),
            };
            (flat, Some(laid))
        }
        (None, Some(laid)) => (region.points(laid), None),
        _ => panic!("a region is laid for one view: the open sketch or a model view"),
    };
    RegionView {
        name: names.id(name),
        positions: writer.push_f32(&flat(&positions, None)),
        triangles: writer.push_u32(&region.triangles),
        in_sketch_profile: false,
        starts_reversed: false,
        laid,
    }
}

/// The wire form of the kind of a curve.
pub fn curve_kind(curve: &Curve) -> CurveKind {
    match curve {
        Curve::Line(_) => CurveKind::Line,
        Curve::Circle(_) => CurveKind::Circle,
        Curve::Ellipse(_) => CurveKind::Ellipse,
        Curve::Nurbs(_) => CurveKind::Nurbs,
        Curve::Surface(_) => CurveKind::OnSurface,
    }
}

/// Points as `x, y, z` per point in `f32`, carried into the world by `frame` if given.
pub fn flat(points: &[Vec3], frame: Option<&Frame>) -> Vec<f32> {
    single(&Vec3::flatten(points.iter().map(|&p| frame.map_or(p, |f| f.global(p)))))
}

/// Points of a plane as `x, y` per point in `f32`.
pub fn flat_xy(points: &[Vec2]) -> Vec<f32> {
    single(&Vec2::flatten(points.iter().copied()))
}

/// Coordinates in `f32`, as the buffers of the protocol carry them: the only narrowing of the kernel's numbers.
pub(crate) fn single(values: &[f64]) -> Vec<f32> {
    values.iter().map(|&v| v as f32).collect()
}

#[cfg(test)]
mod tests {
    use pm_naming::Token;
    use pm_sketch::GeometricConstraint;

    use super::*;

    fn frame() -> Frame {
        Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel")
    }

    fn square(size: f64) -> Sketch {
        let created = |edit| pm_sketch::SketchRef::Created { edit, index: 0 };
        let corners = [(0.0, 0.0), (size, 0.0), (size, size), (0.0, size)];
        let mut edits: Vec<SketchEdit> = corners
            .iter()
            .map(|&(x, y)| SketchEdit::AddPoint {
                position: Vec3::new(x, y, 0.0),
            })
            .collect();
        for i in 0..4 {
            edits.push(SketchEdit::AddEntity {
                geometry: EntityGeometry::Line(LineEntity {
                    start: created(i),
                    end: created((i + 1) % 4),
                }),
                construction: false,
            });
        }
        Sketch::new(Name::numbered(None, Token::Sketch, 1), frame())
            .edit(&edits)
            .expect("solves")
            .0
    }

    #[test]
    fn a_line_is_drawn_by_its_ends_and_a_point_by_itself() {
        let sketch = square(10.0);
        let (line, _) = sketch.entities().next().expect("a line");
        assert_eq!(
            entity_polylines(&sketch, line, default_quality()),
            vec![vec![Vec3::ZERO, Vec3::new(10.0, 0.0, 0.0)]]
        );
    }

    #[test]
    fn references_to_earlier_operations_are_checked() {
        let names = NameTable::new();
        let (sketch, input) = (square(1.0), State::empty());
        let scope = SketchScope {
            sketch: &sketch,
            input: &input,
            around: None,
            faces: None,
            fonts: &pm_font::NoFonts,
            values: &VariableValues::default(),
        };
        let line = |start, end| SketchOp::AddEntity {
            geometry: EntitySpec::Line { start, end },
            construction: false,
        };
        let point = SketchOp::AddPoint { position: [0.0; 3] };
        let created = |op, index| WireRef::Created { op, index };
        assert!(
            sketch_edits(
                &[point.clone(), point.clone(), line(created(0, 0), created(1, 0))],
                &names,
                scope
            )
            .is_ok()
        );
        for bad in [created(2, 0), created(0, 1)] {
            let ops = [point.clone(), point.clone(), line(bad, created(1, 0))];
            assert!(matches!(sketch_edits(&ops, &names, scope), Err(Refusal::BadRequest(_))));
        }
        let unknown = [SketchOp::RemoveEntity {
            entity: WireRef::Name { name: NameId(9) },
        }];
        assert!(matches!(
            sketch_edits(&unknown, &names, scope),
            Err(Refusal::BadRequest(_))
        ));
    }

    #[test]
    fn constraints_map_both_ways() {
        let angle: Constraint<u32, u32> = Constraint::Value(V::Angle {
            line_a: 1,
            line_b: 2,
            value: 0.5,
            supplementary: true,
        });
        let g2: Constraint<u32, u32> =
            Constraint::Geometric(GeometricConstraint::CurvatureContinuous { curve_a: 1, curve_b: 2 });
        let g3: Constraint<u32, u32> = Constraint::Geometric(GeometricConstraint::G3 { curve_a: 1, curve_b: 2 });
        for c in [angle, g2, g3] {
            let spec = constraint_spec(&c, |&n| n);
            assert_eq!(constraint_of(&spec, |&n| Ok::<u32, ()>(n)), Ok(c));
        }
    }
}
