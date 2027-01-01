//! The features on the wire: the one place where a [`FeatureSpec`] becomes a feature of the kernel and back, where a
//! [`FeatureEdit`] changes a part, and where a part becomes a [`PartView`].

use std::cmp::Ordering;
use std::collections::BTreeSet;
use std::sync::Arc;

use pm_features::prelude::*;
use pm_features::{
    BasePlane as KernelPlane, Feature, FeatureError, FeatureFailure, ImportFeature, LoftConnectors, Need, OutlinePoint,
    ParameterGeometry, ParameterLocation, Part, PlaneDefinition as KernelDefinition, PlanePick as KernelPick,
    ReferenceError, SketchFeature, SketchPlacement, SketchResult as KernelSketchResult, State, SubdFeature,
    SurfacePlacement, copy_of, resolve_faces, seed_numbers,
};
use pm_geometric_algorithms::NetSpace;
use pm_geometry::{CarriedParameters, JOINT_LIMITS};
use pm_naming::{EntityKind, Name, Reference, Token};
use pm_numerics::{Range, Vec2, Vec3, compare_exact};
use pm_protocol::NameId;
use pm_protocol::appearance::AppearanceTarget;
use pm_protocol::feature::{
    AngleFrom, BasePlane, BooleanOperation, ControlMarkerView, CurveFitView, CurvePreviewView, DeviationView,
    DirectionMarkerView, EditCurveView, EndCondition, ExtendEnd, ExtrudeExtent, FeatureSpec, FilletPreviewView,
    FreeformCutView, FreeformEdgeChoiceView, FreeformEdgeView, FreeformEntryView, FreeformFaceView, FreeformFrame,
    FreeformJointView, FreeformStrokeSpec, FreeformView, InstanceIndex, InstanceMarkerView, LightestNetView,
    LoftConnectorView, LoftConnectorsView, MissedLevelView, MoveTargetView, NetSpace as WireNetSpace, OutlinePointView,
    ParameterGeometryView, ParameterView, PlaneChoice, PlaneDefinition, PlaneMiddle, PlanePick, PointChoice,
    SeedParameterView, SketchResult, SpringView, SurfaceOrigin, TransformPlacement, TrimPieceView, Vary,
};
use pm_protocol::part::{BasePlaneView, FeatureEdit, FeatureStatus, FeatureView, PartView};
use pm_protocol::sketch::FrameView;
use pm_sketch::{Sketch, SketchSpace, SurfacePlace};
use pm_subd::Cage;
use pm_topology::{EdgeId, FaceId};

use crate::errors::{Refusal, error_view, warning_view};
use crate::evaluate::level_view;
use crate::form::{
    ReadObjects, WriteObjects, definition_view, feature_of, feature_spec, kernel_choice, kernel_plane,
    kernel_subd_faces, layer_spec, references, sketch_transform, transformed_sketch, wire_net, wire_number,
    wire_parameter,
};
use crate::names::NameTable;
use crate::sketch::{frame_view, known};
use crate::{DISPLAY_ANGLE, DISPLAY_CHORD};

/// The base planes, in the order the UI lists them.
pub const BASE_PLANES: [BasePlane; 3] = [BasePlane::Top, BasePlane::Front, BasePlane::Right];

/// The base planes with their frames, for the handshake.
pub fn base_plane_views() -> Vec<BasePlaneView> {
    BASE_PLANES
        .iter()
        .map(|&plane| BasePlaneView {
            plane,
            frame: frame_view(&kernel_plane(plane).frame(false)),
        })
        .collect()
}

/// The part as the feature tree shows it: every feature with its parameters, the feature that consumes it and how its
/// last regeneration went, `failure` being the failure of that regeneration.
///
/// # Cost
/// O(features), the consumers ([`Part::consumers`]), plus the numbering of new names.
pub fn part_view(
    part: &Part,
    failure: Option<&FeatureFailure>,
    can_undo: bool,
    can_redo: bool,
    names: &mut NameTable,
) -> PartView {
    let computed = part.first_uncomputed().unwrap_or(part.rollback());
    let consumers = part.consumers();
    let features = part
        .features()
        .iter()
        .enumerate()
        .map(|(at, feature)| FeatureView {
            name: names.id(feature.name()),
            spec: feature_spec(feature, names),
            optimization: crate::optimization::report(part, at, names),
            optimization_cages: crate::optimization::cages_view(part, at),
            drivers: crate::variables::driver_views(feature),
            suppressed: feature.is_suppressed(),
            hidden: feature.is_hidden(),
            consumed_by: consumers[at].map(|by| names.id(part.features()[by].name())),
            status: match failure {
                _ if at < computed => FeatureStatus::Ok,
                Some(f) if f.feature == at => FeatureStatus::Failed {
                    error: error_view(&f.error, names),
                },
                _ => FeatureStatus::NotComputed,
            },
            warnings: part.warnings(at).iter().map(|w| warning_view(w, names)).collect(),
        })
        .collect();
    PartView {
        features,
        rollback: index(part.rollback()),
        can_undo,
        can_redo,
        appearance: Box::new(crate::appearance::appearance_view(
            part.appearance(),
            part.current(),
            names,
        )),
        variables: crate::variables::variable_value_views(part),
    }
}

/// A position in the list of features as the wire counts it; a part has far fewer than `u32::MAX` features.
fn index(at: usize) -> u32 {
    u32::try_from(at).expect("a part has fewer than u32::MAX features")
}

/// The names a definition of a construction plane refers to.
fn definition_names(definition: &PlaneDefinition) -> Vec<NameId> {
    let plane = PlaneChoice::reference;
    let point = PointChoice::reference;
    match definition {
        PlaneDefinition::Offset { base, .. } => plane(base).into_iter().collect(),
        PlaneDefinition::ThroughPoint { base, point: through } => {
            plane(base).into_iter().chain(point(through)).collect()
        }
        PlaneDefinition::ThreePoints { points } => points.iter().filter_map(point).collect(),
        PlaneDefinition::NormalToLine { line, point: through }
        | PlaneDefinition::NormalToCurve {
            curve: line,
            point: through,
        } => line.iter().copied().chain(point(through)).collect(),
        PlaneDefinition::OfCurves { curves } => curves.clone(),
        PlaneDefinition::Middle { of } => match of {
            PlaneMiddle::Planes { first, second, .. } => plane(first).into_iter().chain(plane(second)).collect(),
            PlaneMiddle::Line { line } => line.iter().copied().collect(),
            PlaneMiddle::Points { first, second } => point(first).into_iter().chain(point(second)).collect(),
        },
        PlaneDefinition::AtAngle { line, from, .. } => {
            let other = match from {
                None => None,
                Some(AngleFrom::Plane { plane: on }) => plane(on),
                Some(AngleFrom::Point { point: on }) => point(on),
                Some(AngleFrom::Line { line: second }) => Some(*second),
            };
            line.and_then(|line| line.name()).into_iter().chain(other).collect()
        }
        PlaneDefinition::Fixed { .. } => Vec::new(),
    }
}

/// The kind of feature the parameters describe, the token of its name.
fn kind_of(spec: &FeatureSpec) -> Token {
    match spec {
        FeatureSpec::Sketch { .. } => Token::Sketch,
        FeatureSpec::SpatialSketch => Token::SpatialSketch,
        FeatureSpec::SurfaceSketch { .. } => Token::SurfaceSketch,
        FeatureSpec::TransformSketch { .. } => Token::TransformSketch,
        FeatureSpec::Extrude { .. } => Token::Extrude,
        FeatureSpec::Revolve { .. } => Token::Revolve,
        FeatureSpec::Sweep { .. } => Token::Sweep,
        FeatureSpec::Loft { .. } => Token::Loft,
        FeatureSpec::Boolean { .. } => Token::Boolean,
        FeatureSpec::Fillet { .. } => Token::Fillet,
        FeatureSpec::Chamfer { .. } => Token::Chamfer,
        FeatureSpec::Plane { .. } => Token::Plane,
        FeatureSpec::Point { .. } => Token::ConstructionPoint,
        FeatureSpec::Helix { .. } => Token::Helix,
        FeatureSpec::ProjectCurve { .. } => Token::ProjectCurve,
        FeatureSpec::EditCurve { .. } => Token::EditCurve,
        FeatureSpec::Hole { .. } => Token::Hole,
        FeatureSpec::Rib { .. } => Token::Rib,
        FeatureSpec::Mirror { .. } => Token::Mirror,
        FeatureSpec::LinearPattern { .. } => Token::LinearPattern,
        FeatureSpec::CircularPattern { .. } => Token::CircularPattern,
        FeatureSpec::DeleteFace { .. } => Token::DeleteFace,
        FeatureSpec::DeleteBody { .. } => Token::DeleteBody,
        FeatureSpec::TrimSurface { .. } => Token::TrimSurface,
        FeatureSpec::CutWithSurface { .. } => Token::CutWithSurface,
        FeatureSpec::ExtendSurface { .. } => Token::ExtendSurface,
        FeatureSpec::OffsetSurface { .. } => Token::OffsetSurface,
        FeatureSpec::PlanarSurface { .. } => Token::PlanarSurface,
        FeatureSpec::MeowNurbs { .. } => Token::MeowNurbs,
        FeatureSpec::Freeform { .. } => Token::Freeform,
        FeatureSpec::Knit { .. } => Token::Knit,
        FeatureSpec::Unknit { .. } => Token::Unknit,
        FeatureSpec::Thicken { .. } => Token::Thicken,
        FeatureSpec::Transform { .. } => Token::Transform,
        FeatureSpec::Hollow { .. } => Token::Hollow,
        FeatureSpec::MoveFace { .. } => Token::MoveFace,
        FeatureSpec::Lip { .. } => Token::Lip,
        FeatureSpec::PipeCut { .. } => Token::PipeCut,
        FeatureSpec::MutualTrim { .. } => Token::MutualTrim,
        FeatureSpec::OptimizeTopology { .. } => Token::OptimizeTopology,
        FeatureSpec::Enclose { .. } => Token::Enclose,
        FeatureSpec::Draft { .. } => Token::Draft,
        FeatureSpec::SplitLine { .. } => Token::SplitLine,
        FeatureSpec::Subd { .. } => Token::Subd,
        FeatureSpec::Import { .. } => Token::Import,
    }
}

/// Names the objects of a form on the wire by the numbers of the session.
impl WriteObjects for NameTable {
    type Reference = NameId;
    type Name = NameId;

    fn reference(&mut self, reference: &Reference) -> NameId {
        self.id(reference.name())
    }

    fn name(&mut self, name: &Name) -> NameId {
        self.id(name)
    }
}

/// Reads the objects of a form of the wire: references are made in the state the feature regenerates on.
struct FromWire<'a, 'p> {
    input: &'a mut Input<'p>,
    names: &'a NameTable,
}

impl ReadObjects for FromWire<'_, '_> {
    type Reference = NameId;
    type Name = NameId;

    fn reference(&mut self, &id: &NameId) -> Result<Reference, Refusal> {
        reference(id, self.input, self.names)
    }

    fn piece(&mut self, &id: &NameId) -> Result<Reference, Refusal> {
        let name = known(id, self.names)?;
        Ok(self
            .input
            .kept(&name)
            .unwrap_or_else(|| Reference::restore(EntityKind::Body, name)))
    }

    fn name(&mut self, &id: &NameId) -> Result<Name, Refusal> {
        known(id, self.names)
    }

    fn first_vertex(&mut self, &edge: &NameId) -> Result<Option<Reference>, Refusal> {
        first_vertex(edge, self.input, self.names)
    }

    fn placed_faces(
        &mut self,
        faces: &[NameId],
        origin: &SurfaceOrigin,
    ) -> Result<(Vec<Reference>, SurfacePlace), Refusal> {
        let (faces, origin, _) = laid_faces(faces, origin, self.input, self.names)?;
        Ok((faces, origin))
    }
}

/// The feature named `name` with the parameters `spec`; its references are made in `input`, the state the feature
/// regenerates on, which is only computed if the parameters have references. A sketch keeps the content of
/// `previous` (applying the spec to an existing sketch feature changes only where it lies); a new sketch is empty.
///
/// # Errors
/// [`Refusal::BadRequest`] for an extrusion, revolution, sweep or loft without regions, a revolution without an axis,
/// a sweep without a path, a fillet or a chamfer without sets or a set without targets, or a name the session did not
/// give;
/// [`Refusal::NotInInput`] or [`Refusal::Lost`] for an object that is not in `input` (see [`Input::missing`]);
/// [`Refusal::Reference`] for an object that cannot be
/// found again reliably; [`Refusal::WrongState`] with `InputComputed` if `input` cannot be computed.
pub fn build_feature(
    spec: &FeatureSpec,
    name: pm_naming::Name,
    previous: Option<&Feature>,
    input: &mut Input<'_>,
    names: &NameTable,
) -> Result<Feature, Refusal> {
    match spec {
        FeatureSpec::Sketch { placement, flip } => {
            let placement = kernel_choice(placement, &mut FromWire { input, names })?;
            // The frame of the stored sketch does not matter: the feature places the sketch at every regeneration,
            // and a new sketch has no coordinates yet. The frame of Top is a right-handed one at hand.
            let sketch = match previous {
                Some(Feature::Sketch(f)) => f.sketch().clone(),
                _ => Sketch::new(name.clone(), KernelPlane::Top.frame(false)),
            };
            Ok(Feature::Sketch(SketchFeature::new(name, placement, *flip, sketch)))
        }
        FeatureSpec::SpatialSketch => {
            // The frame of the stored sketch does not matter, as for a sketch in a plane: the feature places it in the
            // frame of the world.
            let sketch = match previous {
                Some(Feature::Sketch(f)) if f.sketch().space() == SketchSpace::Spatial => f.sketch().clone(),
                _ => Sketch::new_spatial(name.clone(), KernelPlane::Top.frame(false)),
            };
            Ok(Feature::Sketch(SketchFeature::spatial(name, sketch)))
        }
        FeatureSpec::SurfaceSketch { faces, origin } => {
            let (faces, origin, placement) = laid_faces(faces, origin, input, names)?;
            let sketch = match previous {
                Some(Feature::Sketch(f)) if f.sketch().boundary().is_some() => f.sketch().clone(),
                _ => Sketch::new_on_faces(name.clone(), placement.frame(), placement.clone(), placement.boundary())
                    .map_err(Refusal::Sketch)?,
            };
            Ok(Feature::Sketch(SketchFeature::placed(
                name,
                SketchPlacement::Faces { faces, origin },
                sketch,
            )))
        }
        FeatureSpec::TransformSketch { source, result, .. } => {
            // A copy of the same source keeps its sketch, as the sketcher edited it, and its reference to the source: it
            // takes nothing of it anew, so that it is changed also where the source is gone.
            let kept = match previous {
                Some(Feature::TransformSketch(f)) if *result == SketchResult::Copy => f
                    .copy()
                    .filter(|_| names.name(*source) == Some(f.source().name()))
                    .map(|sketch| (f.source().clone(), sketch.clone())),
                _ => None,
            };
            let source = transformed_sketch(match &kept {
                Some((source, _)) => source.clone(),
                None => reference(*source, input, names)?,
            })?;
            let transform = sketch_transform(spec, &mut FromWire { input, names })?;
            let result = match transform.result {
                SketchResult::Move => KernelSketchResult::Move,
                SketchResult::Link => KernelSketchResult::Link,
                SketchResult::Copy => KernelSketchResult::Copy(match kept {
                    Some((_, sketch)) => sketch,
                    None => {
                        let state = input.state()?;
                        let entry = state
                            .sketch(source.name())
                            .expect("a reference of kind Sketch made in the input names a sketch there");
                        Arc::new(copy_of(entry, &name).map_err(Refusal::Sketch)?)
                    }
                }),
            };
            Ok(transform.feature(name, source, result))
        }
        FeatureSpec::Subd { faces } => {
            // The cage is edited in the mode of the cage and not part of the spec: applying the spec to a Subd feature
            // keeps its cage, and a new one has none.
            let cage = match previous {
                Some(Feature::Subd(f)) => f.cage().clone(),
                _ => Arc::new(Cage::new()),
            };
            Ok(Feature::Subd(SubdFeature::new(name, cage, kernel_subd_faces(*faces))))
        }
        FeatureSpec::Import { file, text } => {
            // The text is sent only where it changes: without it, the import keeps the text it holds.
            let text: Arc<str> = match (text, previous) {
                (Some(text), _) => Arc::from(text.as_str()),
                (None, Some(Feature::Import(f))) => f.text().clone(),
                (None, _) => {
                    return Err(Refusal::BadRequest(
                        "a new import needs the text of its file".to_string(),
                    ));
                }
            };
            Ok(Feature::Import(ImportFeature::new(name, file.clone(), text)))
        }
        spec => feature_of(spec, name, &mut FromWire { input, names }),
    }
}

/// The ways to make a construction plane of the objects `picks` ([`KernelDefinition::of_picks`],
/// [`RequestBody::PlaneWays`]), in the input of the plane feature `feature` of `part` or, for a new plane, of a feature
/// inserted at the marker. A way with a free number takes it from `distance` (in mm) or `angle` (in rad).
///
/// # Errors
/// [`Refusal::BadRequest`] for a feature the part does not have, a number the session never gave or an object picked
/// twice; those of [`Input::state`] and of [`reference`].
///
/// # Cost
/// That of [`KernelDefinition::of_picks`] and of [`Input::state`].
///
/// [`RequestBody::PlaneWays`]: pm_protocol::RequestBody::PlaneWays
pub fn plane_ways(
    part: &Part,
    feature: Option<NameId>,
    picks: &[PlanePick],
    (distance, angle): (f64, f64),
    names: &mut NameTable,
) -> Result<Vec<PlaneDefinition>, Refusal> {
    let twice = (1..picks.len()).any(|i| picks[..i].contains(&picks[i]));
    if twice {
        return Err(Refusal::BadRequest("an object is picked twice for a plane".to_string()));
    }
    let at = match feature {
        Some(feature) => feature_at(part, feature, names)?,
        None => part.rollback(),
    };
    let mut input = match feature {
        Some(_) => Input::of(part, at),
        None => Input::new(part, at),
    };
    let picks = picks
        .iter()
        .map(|pick| {
            Ok(match pick {
                PlanePick::Base { plane } => KernelPick::Base(kernel_plane(*plane)),
                PlanePick::Origin => KernelPick::Origin,
                PlanePick::On { reference: on } => KernelPick::On(reference(*on, &mut input, names)?),
            })
        })
        .collect::<Result<Vec<KernelPick>, Refusal>>()?;
    let ways = KernelDefinition::of_picks(input.state()?, &picks, distance, angle);
    Ok(ways.iter().map(|way| definition_view(way, names)).collect())
}

/// The place of the origin of a Surface Sketch on its Faces `faces` (per reference the Faces it resolves to) in
/// `state`: the place given, or the place of the Faces of its reference nearest to the point given
/// ([`SurfacePlacement::place_near`]).
///
/// # Errors
/// [`Refusal::BadRequest`] for a Face beyond the Faces, a place or point that is not finite, or a range of the data
/// that is not finite or not wider than a point.
fn surface_origin(origin: &SurfaceOrigin, faces: &[Vec<FaceId>], state: &State) -> Result<SurfacePlace, Refusal> {
    let face = match *origin {
        SurfaceOrigin::Place { face, .. } | SurfaceOrigin::Near { face, .. } => face,
    };
    let bad = || {
        Refusal::BadRequest(format!(
            "the origin {origin:?} lies on no place of Face {face} of {}",
            faces.len()
        ))
    };
    if face as usize >= faces.len() {
        return Err(bad());
    }
    match *origin {
        SurfaceOrigin::Place { face, uv, ranges } => {
            let parameters = carried_parameters(uv, ranges).ok_or_else(bad)?;
            Ok(SurfacePlace { face, parameters })
        }
        SurfaceOrigin::Near { face, point } => {
            let point = Vec3::from(point);
            if !point.is_finite() {
                return Err(bad());
            }
            Ok(SurfacePlacement::place_near(state, faces, face, point))
        }
    }
}

/// The carried parameters ([`CarriedParameters`]) of the parameters `uv` with the ranges `ranges` as a request or a
/// file gives them; none where `uv` or a range is not finite or a range is not wider than a point.
pub(crate) fn carried_parameters(uv: [f64; 2], ranges: [Option<[f64; 2]>; 2]) -> Option<CarriedParameters> {
    let uv = Vec2::from(uv);
    if !uv.is_finite() {
        return None;
    }
    let mut checked = [None; 2];
    for (k, range) in ranges.into_iter().enumerate() {
        if let Some([lo, hi]) = range {
            let wide = lo.is_finite()
                && hi.is_finite()
                && compare_exact(lo, hi, "the ends of a range as a request or a file gives them") == Ordering::Less;
            if !wide {
                return None;
            }
            checked[k] = Some(Range::new(lo, hi));
        }
    }
    Some(CarriedParameters { uv, ranges: checked })
}

/// The Faces `faces` with the origin `origin` on them as a sketch on Faces takes them, made in `input`: their
/// references, the place of the origin and the Faces laid flat from it. The Faces are laid flat before the feature is
/// made, so that a set that cannot be is refused as a whole.
///
/// # Errors
/// [`Refusal::BadRequest`] without Faces; those of [`references`], of [`surface_origin`] and of laying the Faces flat
/// ([`placement_refusal`]).
///
/// # Cost
/// The resolution of the Faces and their flattening.
fn laid_faces(
    faces: &[NameId],
    origin: &SurfaceOrigin,
    input: &mut Input<'_>,
    names: &NameTable,
) -> Result<(Vec<Reference>, SurfacePlace, Arc<SurfacePlacement>), Refusal> {
    let faces = references(
        faces,
        "a sketch on Faces lies on at least one Face",
        &mut FromWire { input, names },
    )?;
    let state = input.state()?;
    let resolved = resolve_faces(&faces, state).map_err(placement_refusal)?;
    let origin = surface_origin(origin, &resolved, state)?;
    let placement = Arc::new(SurfacePlacement::new(state, &resolved, &origin).map_err(placement_refusal)?);
    Ok((faces, origin, placement))
}

/// The refusal of a set of Faces whose references do not resolve or that cannot be laid flat, as the feature would
/// report it.
fn placement_refusal(error: FeatureError) -> Refusal {
    match error {
        FeatureError::Parameter(e) => Refusal::Parameter(e),
        FeatureError::Reference(_, e) => Refusal::Reference(e),
        FeatureError::Sketch(e) => Refusal::Sketch(e),
        other => {
            panic!("Faces are resolved and laid flat or refused with their references or parameters, got {other:?}")
        }
    }
}

/// The vertex a place inside the edge `id` is measured from where the user gave none: the start of the edge in the
/// input, where the name is one edge with a start; none for a ring edge, which has no vertex, and for a name that is
/// not one edge there, which the feature then reports.
///
/// # Errors
/// Those of [`reference`] for the edge.
fn first_vertex(id: NameId, input: &mut Input<'_>, names: &NameTable) -> Result<Option<Reference>, Refusal> {
    let name = known(id, names)?;
    let state = input.state()?;
    let start = match state.candidates(&name, EntityKind::Edge)[..] {
        [pm_features::Located::Edge(edge)] => state.world().edge(edge).start().map(|v| v.id()),
        _ => None,
    };
    let Some(vertex) = start else {
        return Ok(None);
    };
    Reference::new(state, state.name_of(pm_features::Located::Vertex(vertex)))
        .map(Some)
        .map_err(Refusal::Reference)
}

/// The reference to the object named `id` in `input`. A name no object there carries, but which the feature being
/// changed refers to already, keeps that reference as long as something corresponds to it ([`Input::held`]): e.g. an
/// Edge that a feature before has split since. So the page of a feature changes its numbers although its references go
/// by the names of a model that has moved on.
///
/// # Errors
/// [`Refusal::NotInInput`] or [`Refusal::Lost`] if the object is not in the input of the feature (see
/// [`Input::missing`]); [`Refusal::Reference`] if it cannot be found again reliably; [`Refusal::BadRequest`] for a
/// number the session never gave.
fn reference(id: NameId, input: &mut Input<'_>, names: &NameTable) -> Result<Reference, Refusal> {
    let name = known(id, names)?;
    match Reference::new(input.state()?, name.clone()) {
        Ok(reference) => Ok(reference),
        Err(ReferenceError::Lost) => match input.held(&name)? {
            Some(reference) => Ok(reference),
            None => Err(input.missing(name)),
        },
        Err(other) => Err(Refusal::Reference(other)),
    }
}

/// Every name a change of the feature list refers to, in the order of its fields, each once.
pub fn names_in_edit(edit: &FeatureEdit) -> Vec<NameId> {
    let mut found = Vec::new();
    let spec = match edit {
        FeatureEdit::Insert { spec, .. } => Some(spec),
        FeatureEdit::Replace { feature, spec, .. } => {
            found.push(*feature);
            Some(spec)
        }
        FeatureEdit::Remove { feature }
        | FeatureEdit::Move { feature, .. }
        | FeatureEdit::Suppress { feature, .. }
        | FeatureEdit::Hide { feature, .. } => {
            found.push(*feature);
            None
        }
        FeatureEdit::SetAppearance { target, .. } => {
            match target {
                AppearanceTarget::Part => {}
                AppearanceTarget::Features { features } => found.extend(features),
                AppearanceTarget::Faces { faces } => found.extend(faces),
            }
            None
        }
        FeatureEdit::Several { edits } => {
            found.extend(edits.iter().flat_map(names_in_edit));
            None
        }
        FeatureEdit::SetRollback { .. } | FeatureEdit::ResetAppearance | FeatureEdit::SetVariables { .. } => None,
    };
    match spec {
        Some(FeatureSpec::Sketch {
            placement: PlaneChoice::On { reference },
            ..
        }) => found.push(*reference),
        Some(FeatureSpec::Sketch { .. } | FeatureSpec::SpatialSketch) => {}
        Some(FeatureSpec::SurfaceSketch { faces, .. }) => found.extend(faces),
        Some(FeatureSpec::TransformSketch {
            source,
            placement,
            origin,
            ..
        }) => {
            found.push(*source);
            match placement {
                TransformPlacement::Plane {
                    placement: PlaneChoice::On { reference },
                    ..
                } => found.push(*reference),
                TransformPlacement::Faces { faces, .. } => found.extend(faces),
                TransformPlacement::Source | TransformPlacement::Plane { .. } | TransformPlacement::Space => {}
            }
            found.extend(origin.as_ref().and_then(PointChoice::reference));
        }
        Some(FeatureSpec::Plane { definition, .. }) => found.extend(definition_names(definition)),
        Some(FeatureSpec::Point { definition }) => found.extend(definition.references()),
        Some(FeatureSpec::Helix { circle, .. }) => found.extend(circle),
        Some(FeatureSpec::ProjectCurve {
            source, along, faces, ..
        }) => {
            found.extend(source);
            found.extend(along.and_then(|plane| plane.reference()));
            found.extend(faces.iter().flatten());
        }
        Some(FeatureSpec::EditCurve {
            inputs,
            moves,
            flatten_onto,
            ..
        }) => {
            found.extend(inputs);
            found.extend(moves.iter().filter_map(|m| m.to));
            found.extend(flatten_onto.and_then(|plane| plane.reference()));
        }
        Some(FeatureSpec::Extrude {
            profile,
            extent,
            result,
            direction,
            ..
        }) => {
            found.extend(profile);
            let ends = match extent {
                ExtrudeExtent::OneSide { end } => vec![end],
                ExtrudeExtent::TwoSides { first, second } => vec![first, second],
                ExtrudeExtent::Symmetric { .. } => vec![],
            };
            found.extend(ends.into_iter().filter_map(EndCondition::reference));
            found.extend(direction.and_then(|d| d.name()));
            found.extend(result.scope());
        }
        Some(FeatureSpec::Revolve {
            profile, axis, result, ..
        }) => {
            found.extend(profile);
            found.extend(*axis);
            found.extend(result.scope());
        }
        Some(FeatureSpec::Sweep {
            profile,
            path,
            result,
            direction,
            ..
        }) => {
            found.extend(profile);
            found.extend(path);
            found.extend(direction.and_then(|d| d.name()));
            found.extend(result.scope());
        }
        Some(FeatureSpec::Loft {
            profile,
            start,
            connections,
            guides,
            first_point,
            last_point,
            result,
            ..
        }) => {
            found.extend(profile);
            found.extend(*start);
            found.extend(connections.iter().flat_map(|c| c.points.iter().map(|p| p.entity)));
            found.extend(guides);
            found.extend(first_point.iter().chain(last_point).filter_map(PointChoice::reference));
            found.extend(result.scope());
        }
        Some(FeatureSpec::Boolean { operation }) => match operation {
            BooleanOperation::Unite { bodies } | BooleanOperation::Intersect { bodies } => found.extend(bodies),
            BooleanOperation::Subtract { targets, tools, .. } => found.extend(targets.iter().chain(tools)),
        },
        Some(FeatureSpec::Fillet { sets, .. }) => {
            found.extend(sets.iter().flat_map(|s| s.targets.iter().copied()));
            found.extend(sets.iter().flat_map(|s| &s.controls).flat_map(|c| c.place.names()));
        }
        Some(FeatureSpec::Chamfer { sets, .. }) => found.extend(sets.iter().flat_map(|s| s.targets.iter().copied())),
        Some(FeatureSpec::Hole { locations, scope, .. }) => found.extend(locations.iter().chain(scope)),
        Some(FeatureSpec::Rib { profile, scope, .. }) => found.extend(profile.iter().chain(scope)),
        Some(FeatureSpec::Mirror { plane, seed, .. }) => {
            found.extend(plane.reference());
            found.extend(seed.names());
        }
        Some(FeatureSpec::LinearPattern {
            seed,
            first,
            second,
            vary,
            ..
        }) => {
            for direction in std::iter::once(first).chain(second) {
                found.extend(direction.direction.name());
                found.extend(
                    direction
                        .up_to
                        .iter()
                        .flat_map(|u| std::iter::once(u.reference).chain(u.from)),
                );
            }
            found.extend(seed.names());
            found.extend(vary_names(vary));
        }
        Some(FeatureSpec::CircularPattern { seed, axis, vary, .. }) => {
            found.extend(axis.name());
            found.extend(seed.names());
            found.extend(vary_names(vary));
        }
        Some(FeatureSpec::DeleteFace { faces, .. }) => found.extend(faces),
        Some(FeatureSpec::DeleteBody { bodies }) => found.extend(bodies),
        Some(FeatureSpec::SplitLine { sketch, line }) => {
            found.extend(sketch);
            found.extend(line.as_ref().and_then(|line| line.face));
        }
        Some(FeatureSpec::Subd { .. }) | Some(FeatureSpec::Import { .. }) => {}
        Some(FeatureSpec::Transform { bodies, motion, .. }) => {
            found.extend(bodies);
            found.extend(motion.names());
        }
        Some(FeatureSpec::TrimSurface { targets, tool, .. })
        | Some(FeatureSpec::CutWithSurface { targets, tool, .. }) => {
            found.extend(tool.references());
            found.extend(targets);
        }
        Some(FeatureSpec::ExtendSurface { edges, end, .. }) => {
            found.extend(edges);
            if let ExtendEnd::UpToSurface { plane } = end {
                found.extend(plane.reference());
            }
        }
        Some(FeatureSpec::OffsetSurface { faces, .. }) | Some(FeatureSpec::MoveFace { faces, .. }) => {
            found.extend(faces)
        }
        Some(FeatureSpec::Draft { neutral, faces, .. }) => {
            found.extend(neutral.reference());
            found.extend(faces);
        }
        Some(FeatureSpec::PlanarSurface { boundary }) => found.extend(boundary),
        Some(FeatureSpec::MeowNurbs { boundary, guides, .. }) => {
            found.extend(boundary.iter().map(|p| p.piece));
            found.extend(guides);
        }
        Some(FeatureSpec::Freeform {
            faces,
            direction,
            corners,
            edges,
            edits,
            strokes,
            ..
        }) => {
            found.extend(faces);
            found.extend(direction);
            found.extend(corners);
            for condition in edges {
                found.push(condition.edge);
                found.extend(condition.target.map(|target| target.edge));
            }
            let framed = edits.iter().map(|entry| (entry.frame, entry.symmetric));
            let stroked = strokes.iter().filter_map(|stroke| match stroke {
                FreeformStrokeSpec::Move { entry } => Some((entry.frame, entry.symmetric)),
                FreeformStrokeSpec::Transform { frame, .. } => Some((*frame, None)),
                FreeformStrokeSpec::Even { .. } => None,
            });
            for (frame, symmetric) in framed.chain(stroked) {
                if let FreeformFrame::Plane { plane } = frame {
                    found.extend(plane.reference());
                }
                found.extend(symmetric.and_then(|plane| plane.reference()));
            }
        }
        Some(FeatureSpec::Knit { bodies, .. }) | Some(FeatureSpec::Thicken { bodies, .. }) => found.extend(bodies),
        Some(FeatureSpec::Hollow { faces, bodies, .. }) | Some(FeatureSpec::Unknit { faces, bodies, .. }) => {
            found.extend(faces);
            found.extend(bodies);
        }
        Some(FeatureSpec::Lip { rim, edges, .. }) => {
            found.extend(rim);
            found.extend(edges);
        }
        Some(FeatureSpec::PipeCut { edges, faces, .. }) => {
            found.extend(edges);
            found.extend(faces);
        }
        Some(FeatureSpec::OptimizeTopology { study }) => crate::optimization::collect(study, &mut found),
        Some(FeatureSpec::MutualTrim {
            sheets, solid, picks, ..
        }) => {
            found.extend(sheets);
            found.extend(solid);
            found.extend(picks);
        }
        Some(FeatureSpec::Enclose {
            sheets, solids, picks, ..
        }) => {
            found.extend(sheets);
            found.extend(solids);
            found.extend(picks);
        }
        None => {}
    }
    let mut seen = BTreeSet::new();
    found.retain(|id| seen.insert(*id));
    found
}

/// The index of the feature named `id`.
///
/// # Errors
/// [`Refusal::BadRequest`] if the name is no feature of the part.
pub fn feature_at(part: &Part, id: NameId, names: &NameTable) -> Result<usize, Refusal> {
    let name = known(id, names)?;
    part.position(&name)
        .ok_or_else(|| Refusal::BadRequest(format!("{} is no feature of the part", name.to_text())))
}

/// The lengths and angles of the feature that `edit` inserts or replaces in `part` (the part with the edit applied and
/// regenerated), with where their marks stand in the state before it ([`Feature::parameter_marks`]), for the reply to a
/// preview. Empty for other edits, if the state before the feature is not computed (a feature before it fails), and
/// if the references the locations need do not resolve: the status of the feature tells the user why then.
///
/// # Cost
/// That of [`Feature::parameter_marks`]; finding a replaced feature is O(features).
pub fn parameter_views(part: &Part, edit: &FeatureEdit, names: &NameTable) -> Vec<ParameterView> {
    let locations = edited_at(part, edit, names)
        .and_then(|at| Some((&part.features()[at], part.state_before(at)?)))
        .and_then(|(feature, input)| feature.parameter_marks(input).ok())
        .unwrap_or_default();
    locations.iter().map(parameter_view).collect()
}

/// Where the manipulator of the motion of the feature stands that `edit` inserts or replaces in `part` (the part with
/// the edit applied and regenerated), in the state before it ([`Feature::manipulator`]), for the reply to a preview.
/// None for other edits and for features without such a motion, if the state before the feature is not computed, and
/// if the frame is not found (a reference does not resolve, the middle of the faces has no quadrature): the status of
/// the feature tells the user why then.
///
/// # Cost
/// That of [`Feature::manipulator`]; finding a replaced feature is O(features).
pub fn manipulator_view(part: &Part, edit: &FeatureEdit, names: &NameTable) -> Option<FrameView> {
    let at = edited_at(part, edit, names)?;
    let input = part.state_before(at)?;
    let frame = part.features()[at].manipulator(input).ok()??;
    Some(crate::sketch::frame_view(&frame))
}

/// The connectors of the loft that `edit` inserts or replaces in `part` (the part with the edit applied and
/// regenerated), in the state before it, its outlines sampled at [`DISPLAY_CHORD`] and [`DISPLAY_ANGLE`]
/// ([`Feature::loft_connectors`]), for the reply to a preview. None for other edits and other features, if the state
/// before the feature is not computed, and if its sections cannot be matched: the status of the feature tells the user
/// why then.
///
/// # Cost
/// That of [`Feature::loft_connectors`]; finding a replaced feature is O(features).
pub fn connector_views(part: &Part, edit: &FeatureEdit, names: &mut NameTable) -> Option<LoftConnectorsView> {
    let at = edited_at(part, edit, names)?;
    let input = part.state_before(at)?;
    let connectors = part.features()[at]
        .loft_connectors(input, DISPLAY_CHORD, DISPLAY_ANGLE)
        .ok()??;
    Some(connectors_view(&connectors, names))
}

/// The markers of the instances of the pattern that `edit` inserts or replaces in `part` (the part with the edit applied
/// and regenerated), in the state before it ([`Feature::pattern_markers`]), for the reply to a preview. Empty for other
/// edits and other features, if the state before the feature is not computed, and if the instances cannot be placed:
/// the status of the feature tells the user why then.
///
/// # Cost
/// That of [`Feature::pattern_markers`]; finding a replaced feature is O(features).
pub fn marker_views(part: &Part, edit: &FeatureEdit, names: &NameTable) -> Vec<InstanceMarkerView> {
    let markers = edited_at(part, edit, names)
        .and_then(|at| Some((at, part.state_before(at)?)))
        .and_then(|(at, input)| {
            let features = part.features();
            features[at].pattern_markers(input, &features[..at]).ok().flatten()
        })
        .unwrap_or_default();
    markers
        .iter()
        .map(|marker| InstanceMarkerView {
            index: InstanceIndex {
                first: marker.index.0,
                second: marker.index.1,
            },
            position: marker.point.into(),
        })
        .collect()
}

/// The pieces of the sheets of the mutual trim, or the regions of the enclose, that `edit` inserts or replaces in
/// `part` (the part with the edit applied and regenerated), in the state before it ([`Feature::trim_pieces`]), for the
/// reply to a preview. Empty for other edits and other features, if the state before the feature is not computed, and
/// if the sheets cannot be cut: the status of the feature tells the user why then.
///
/// # Cost
/// That of [`Feature::trim_pieces`]; finding a replaced feature is O(features).
pub fn trim_piece_views(part: &Part, edit: &FeatureEdit, names: &mut NameTable) -> Vec<TrimPieceView> {
    let pieces = edited_at(part, edit, names)
        .and_then(|at| Some((&part.features()[at], part.state_before(at)?)))
        .and_then(|(feature, input)| feature.trim_pieces(input).ok().flatten())
        .unwrap_or_default();
    pieces
        .iter()
        .map(|piece| TrimPieceView {
            piece: names.id(&piece.name),
            sheet: piece.sheet.as_ref().map(|sheet| names.id(sheet)),
            position: piece.position.into(),
            picked: piece.picked,
        })
        .collect()
}

/// The control places and the springs of the fillet that `edit` inserts or replaces in `part` (the part with the edit
/// applied), in the state before it ([`Feature::fillet_markers`], [`Feature::fillet_springs`]), for the reply to a
/// preview; none for other edits and other features, and where the state before the fillet is not computed or it has
/// neither: no controls or none that can be placed, and no springs to show.
///
/// # Cost
/// That of [`Feature::fillet_markers`] and [`Feature::fillet_springs`].
pub fn fillet_preview_view(part: &Part, edit: &FeatureEdit, names: &mut NameTable) -> Option<FilletPreviewView> {
    let at = edited_at(part, edit, names)?;
    let input = part.state_before(at)?;
    let features = part.features();
    let markers = features[at]
        .fillet_markers(input, &features[..at])
        .ok()
        .flatten()
        .unwrap_or_default();
    let springs = features[at]
        .fillet_springs(input, &features[..at])
        .ok()
        .flatten()
        .unwrap_or_default();
    if markers.is_empty() && springs.is_empty() {
        return None;
    }
    let index = |i: usize| u32::try_from(i).expect("an index of a set or a control fits in 32 bits");
    Some(FilletPreviewView {
        springs: springs
            .iter()
            .map(|s| SpringView {
                set: index(s.set),
                distance: s.distance,
                angle: s.angle,
            })
            .collect(),
        controls: markers
            .iter()
            .map(|m| ControlMarkerView {
                set: index(m.set),
                control: m.control.map(index),
                position: m.point.into(),
                vertex: m.vertex.as_ref().map(|v| names.id(v)),
                value: m.size,
                rho: m.rho,
            })
            .collect(),
    })
}

/// What the curve feature that `edit` inserts or replaces in `part` (the part with the edit applied) reports for its
/// page ([`pm_features::CurveReport::of`] of its curve in the state after it, and the report of an Edit Curve that its
/// regeneration handed out with the curve, [`pm_features::CurveEntry::edit`]), with the direction of a projection in
/// the state before it ([`Feature::projection_direction`]); none for other edits and other features. Where the curve
/// fails the report counts nothing and only the direction is given, where it resolves.
///
/// # Cost
/// The length of the curve, a copy of the report of an Edit Curve, and for a projection the resolution of its source
/// and plane: no rebuild.
pub fn curve_preview_view(part: &Part, edit: &FeatureEdit, names: &NameTable) -> Option<CurvePreviewView> {
    let at = edited_at(part, edit, names)?;
    let features = part.features();
    let name = features[at].name();
    let direction = part
        .state_before(at)
        .and_then(|input| features[at].projection_direction(input, &features[..at]))
        .map(|(at, direction)| DirectionMarkerView {
            at: at.into(),
            direction: direction.into(),
        });
    let entry = part.state_after(at).and_then(|state| match state.locate(name) {
        Some(pm_features::Located::Curve(c)) => Some(state.curve_at(c)),
        _ => None,
    });
    let report = entry.map(pm_features::CurveReport::of);
    let count = |n: usize| u32::try_from(n).expect("a curve has fewer than 2³² pieces");
    let edit = entry.and_then(pm_features::CurveEntry::edit).map(edit_curve_view);
    match (report, direction) {
        (None, None) => None,
        (report, direction) => Some(CurvePreviewView {
            pieces: report.map_or(0, |r| count(r.pieces)),
            corners: report.map_or(0, |r| count(r.corners)),
            length: report.and_then(|r| r.length),
            closed: report.is_some_and(|r| r.closed),
            direction,
            fit: report.and_then(|r| r.fit).map(|fit| CurveFitView {
                count: count(fit.count),
                deviation: fit.deviation,
            }),
            edit,
        }),
    }
}

/// The nets of the Freeform that `edit` inserts or replaces in `part` (the part with the edit applied), from the report
/// its regeneration put into the state after it ([`pm_features::State::freeform`]); none for other edits and other
/// features, and where the Freeform fails. The Edges are named as they are before the feature, as its definition names
/// them: along a Face that came off its Body an Edge is two after it, neither of its old name, and the parts of a
/// divided one have its condition. Cuts are named as they are after it.
///
/// # Cost
/// O(control points) and the measure of the distance from the Face before ([`pm_operations::FreeformFace::deviation`])
/// per Face: no rebuild.
pub fn freeform_preview_view(part: &Part, edit: &FeatureEdit, names: &mut NameTable) -> Option<FreeformView> {
    let at = edited_at(part, edit, names)?;
    let before = part.state_before(at)?.world();
    let state = part.state_after(at)?;
    let report = state.freeform()?;
    let after = state.world();
    let id = |name: Option<pm_naming::Name>, names: &mut NameTable| {
        names.id(&name.expect("the faces and edges of a regenerated state are named"))
    };
    let references = match &part.features()[at] {
        Feature::Freeform(freeform) => &freeform.parameters().faces,
        other => unreachable!("only a Freeform reports nets, not {:?}", other.kind()),
    };
    let cuts: BTreeSet<EdgeId> = report.report.cuts.iter().map(|cut| cut.edge).collect();
    let faces = report
        .report
        .faces
        .iter()
        .zip(report.frames.iter().zip(&report.rows))
        .enumerate()
        .map(|(at, (face, (frames, rows)))| {
            let points = |net: &pm_geometry::NurbsSurface| net.points().iter().map(|&p| p.into()).collect();
            let level = |condition: Option<pm_geometry::Continuity>| condition.map(level_view);
            let deviation = face.deviation();
            // The first direction runs along the first Edge, which may be a cut or a part of a divided one.
            let direction = match cuts.contains(&face.direction) {
                true => after.edge_name(face.direction),
                false => before.edge_name(face.edges[0].whole),
            };
            FreeformFaceView {
                face: id(after.face_name(face.face), names),
                edited_as: report.edited_by[at].map(|index| names.id(references[index].name())),
                direction: id(direction, names),
                counts: [face.surface.u_knots().count(), face.surface.v_knots().count()].map(wire_net),
                degree: [face.surface.u_knots().degree(), face.surface.v_knots().degree()].map(wire_net),
                spans: [face.surface.u_knots(), face.surface.v_knots()]
                    .map(|knots| wire_net(knots.intervals().count())),
                base_deviation: face.base_deviation,
                nodes: points(&face.surface),
                base: points(&face.base),
                bound: face.bound.clone(),
                frames: frames.iter().map(|axes| axes.map(|axis| axis.into())).collect(),
                rows: rows.iter().map(|axes| axes.map(|axis| axis.into())).collect(),
                edges: face
                    .edges
                    .iter()
                    .filter(|e| !cuts.contains(&e.edge))
                    .map(|e| FreeformEdgeView {
                        edge: id(before.edge_name(e.whole), names),
                        default: level(e.default),
                        used: level(e.used),
                        target: e.target.map(|target| id(before.edge_name(target), names)),
                        side: e.side.map(wire_net),
                        joint: e.joint.map(|joint| FreeformJointView {
                            gap: joint.gap,
                            angle: joint.angle,
                            curvature: Some(joint.curvature).filter(|c| c.is_finite()),
                            rate: Some(joint.rate).filter(|r| r.is_finite()),
                        }),
                        missed: e
                            .missed
                            .iter()
                            .map(|missed| MissedLevelView {
                                level: level_view(missed.order),
                                value: missed.value,
                            })
                            .collect(),
                    })
                    .collect(),
                entries: report
                    .entries
                    .iter()
                    .zip(&report.axes)
                    .map(|(entry, axes)| {
                        entry.filter(|&(of, _)| of == at).map(|(_, k)| {
                            let done = &face.entries[k];
                            FreeformEntryView {
                                moved: done.moved.iter().map(|&i| wire_net(i)).collect(),
                                kept: done.kept,
                                replaced: done.replaced,
                                axes: axes.map(|axes| axes.map(|axis| axis.into())),
                            }
                        })
                    })
                    .collect(),
                layer: face.layer.as_ref().map(|layer| {
                    let of = report.edited_by[at].expect("a face with a layer is named by a reference of its own");
                    layer_spec(of, layer)
                }),
                stroke_kept: face.stroke_kept,
                own: face.own.map(space_view),
                deviation: deviation.largest.distance,
                deviation_at: deviation.largest.point.into(),
                needles: deviation
                    .needles
                    .iter()
                    .map(|needle| [needle.foot.into(), needle.point.into()])
                    .collect(),
            }
        })
        .collect();
    let cuts = report.report.cuts.iter().map(|cut| FreeformCutView {
        face: id(before.face_name(cut.face), names),
        edge: id(after.edge_name(cut.edge), names),
        vertices: cut
            .jumps
            .iter()
            .map(|&vertex| id(before.vertex_name(vertex), names))
            .collect(),
        angle: cut.missed.map(|missed| missed.value.to_degrees()),
        sharp: cut.missed.is_some_and(|missed| !missed.is_within(&JOINT_LIMITS)),
    });
    let cuts = cuts.collect();
    Some(FreeformView { faces, cuts })
}

/// The edges of the faces that the Freeform which `edit` inserts or replaces in `part` (the part with the edit applied)
/// rebuilds, with their conditions, from the state before it ([`Feature::freeform_edges`]): also where the Freeform
/// fails. Empty for other edits and other features, and where the state before it is not computed.
///
/// # Cost
/// That of [`Feature::freeform_edges`]; finding a replaced feature is O(features).
pub fn freeform_edge_views(part: &Part, edit: &FeatureEdit, names: &mut NameTable) -> Vec<FreeformEdgeChoiceView> {
    let edges = edited_at(part, edit, names)
        .and_then(|at| Some(part.features()[at].freeform_edges(part.state_before(at)?)))
        .unwrap_or_default();
    edges
        .into_iter()
        .map(|(choice, name)| FreeformEdgeChoiceView {
            edge: names.id(&name.expect("the edges of a regenerated state are named")),
            default: choice.default.map(level_view),
            used: choice.used.map(level_view),
            side: choice.side.map(wire_net),
        })
        .collect()
}

/// The degree and spans of a net of a Freeform on the wire.
pub(crate) fn space_view(space: NetSpace) -> WireNetSpace {
    WireNetSpace {
        degree: space.degree.map(wire_net),
        spans: space.spans.map(wire_net),
    }
}

/// The net with the fewest control points that stays within `tolerance` of the Face of the index `face` of the Freeform
/// `edit` inserts or replaces in `part`, the part with the edit applied but not regenerated
/// ([`pm_features::Feature::lightest_net`]).
///
/// # Errors
/// [`Refusal::WrongState`] with `InputComputed` if a feature before it fails, [`Refusal::BadRequest`] for another edit
/// or feature, [`Refusal::Model`] for a reference that does not resolve or a Face without a net.
///
/// # Cost
/// That of [`pm_features::Feature::lightest_net`].
pub fn lightest_freeform_view(
    part: &Part,
    edit: &FeatureEdit,
    face: u32,
    tolerance: f64,
    names: &mut NameTable,
) -> Result<Option<LightestNetView>, Refusal> {
    let none = || Refusal::BadRequest("the lightest net of another feature than a Freeform".to_string());
    let at = edited_at(part, edit, names).ok_or_else(none)?;
    let feature = &part.features()[at];
    if !matches!(feature, Feature::Freeform(_)) {
        return Err(none());
    }
    let input = part.state_before(at).ok_or(Refusal::WrongState("InputComputed"))?;
    let face = usize::try_from(face).expect("an index on the wire fits an index");
    let found = feature.lightest_net(input, face, tolerance).map_err(Refusal::Model)?;
    Ok(found.map(|(net, direction)| LightestNetView {
        space: space_view(net.space),
        direction: names.id(&direction.expect("the edges of a regenerated state are named")),
        deviation: net.deviation.distance,
    }))
}

/// The wire form of the report of an Edit Curve.
fn edit_curve_view(report: &pm_features::EditCurveReport) -> EditCurveView {
    let index = |i: usize| u32::try_from(i).expect("a curve has fewer than 2³² control points");
    let points = |points: &[Vec3]| points.iter().map(|&p| p.into()).collect();
    EditCurveView {
        degree: index(report.degree),
        base: points(&report.base),
        points: points(&report.points),
        weights: report.weights.clone(),
        shares: report.shares.clone(),
        frames: report.frames.iter().map(|axes| axes.map(Into::into)).collect(),
        moves: report
            .moves
            .iter()
            .map(|target| MoveTargetView {
                point: index(target.point),
                by_place: target.by_place,
            })
            .collect(),
        corners: report.corners.iter().map(|&c| index(c)).collect(),
        base_deviation: report.base_deviation,
        edited_deviation: report.edited_deviation,
        deviations: report
            .deviations
            .iter()
            .map(|&(at, deviation)| DeviationView {
                at: at.into(),
                deviation,
            })
            .collect(),
        reached: report.reached,
    }
}

/// The numbers of the seed of the pattern that `edit` inserts or replaces in `part` (the part with the edit applied),
/// each with its value ([`pm_features::seed_numbers`]), for the reply to a preview; empty for other edits, other
/// features, patterns of bodies or planes, and where the state before the pattern is not computed.
///
/// # Cost
/// O(features) to find the seed features, and their numbers.
pub fn seed_parameter_views(part: &Part, edit: &FeatureEdit, names: &mut NameTable) -> Vec<SeedParameterView> {
    let Some(at) = edited_at(part, edit, names) else {
        return Vec::new();
    };
    let (features, Some(input)) = (part.features(), part.state_before(at)) else {
        return Vec::new();
    };
    let Feature::Pattern(pattern) = &features[at] else {
        return Vec::new();
    };
    let seeds: Vec<&Feature> = features[..at]
        .iter()
        .filter(|f| pattern.seed().features().contains(f.name()))
        .collect();
    seed_numbers(&seeds, input)
        .into_iter()
        .map(|n| SeedParameterView {
            feature: names.id(&n.feature),
            number: wire_number(&n.number, names),
            value: n.value,
            kind: crate::variables::number_kind_view(n.kind),
        })
        .collect()
}

/// The wire form of the connectors of a loft.
fn connectors_view(connectors: &LoftConnectors, names: &mut NameTable) -> LoftConnectorsView {
    let mut point = |p: &OutlinePoint| OutlinePointView {
        entity: names.id(&p.entity),
        at: p.at,
        position: p.position.into(),
    };
    LoftConnectorsView {
        outlines: connectors
            .outlines
            .iter()
            .map(|outline| outline.iter().map(&mut point).collect())
            .collect(),
        closed: connectors.closed,
        connectors: connectors
            .connectors
            .iter()
            .map(|c| LoftConnectorView {
                points: c.points.iter().map(&mut point).collect(),
                connection: c
                    .connection
                    .map(|i| u32::try_from(i).expect("a loft has fewer than 2³² connections")),
                fixed: c.fixed,
                anchor: c
                    .anchor
                    .map(|i| u32::try_from(i).expect("a radial matching has two sections")),
            })
            .collect(),
    }
}

/// The index of the feature that `edit` inserts or replaces in `part`, the part with the edit applied; none for other
/// edits, several changes as one among them, and for a replaced feature the part does not hold.
pub(crate) fn edited_at(part: &Part, edit: &FeatureEdit, names: &NameTable) -> Option<usize> {
    match edit {
        // The marker moves behind an inserted feature.
        FeatureEdit::Insert { .. } => part.rollback().checked_sub(1),
        FeatureEdit::Replace { feature, .. } => feature_at(part, *feature, names).ok(),
        FeatureEdit::Remove { .. }
        | FeatureEdit::Move { .. }
        | FeatureEdit::Suppress { .. }
        | FeatureEdit::Hide { .. }
        | FeatureEdit::Several { .. }
        | FeatureEdit::SetAppearance { .. }
        | FeatureEdit::ResetAppearance
        | FeatureEdit::SetRollback { .. }
        | FeatureEdit::SetVariables { .. } => None,
    }
}

/// The features the instances to vary of a pattern name, in their order.
fn vary_names(vary: &Vary) -> Vec<NameId> {
    vary.variations
        .iter()
        .map(|v| v.feature)
        .chain(vary.modified.iter().flat_map(|m| m.values.iter().map(|v| v.feature)))
        .collect()
}

fn parameter_view(location: &ParameterLocation) -> ParameterView {
    let parameter = wire_parameter(location.parameter);
    let geometry = match location.geometry {
        ParameterGeometry::Direction { frame } => ParameterGeometryView::Direction {
            frame: frame_view(&frame),
        },
        ParameterGeometry::Linear { frame, rate } => ParameterGeometryView::Linear {
            frame: frame_view(&frame),
            rate,
        },
        ParameterGeometry::Angular { frame, radius, rate } => ParameterGeometryView::Angular {
            frame: frame_view(&frame),
            radius,
            rate,
        },
    };
    ParameterView { parameter, geometry }
}

/// The input of `features[at]` (the empty state for the first), the state its references are made in. Computed when
/// a reference asks for it, on a clone of the part if the part has not computed it, e.g. behind the rollback marker.
pub struct Input<'a> {
    part: &'a Part,
    at: usize,
    state: Option<State>,
    /// Whether the feature at `at` is the one being changed, whose references may be kept.
    changes: bool,
}

impl<'a> Input<'a> {
    /// The input of a feature inserted at `at`, or of `part.features()[at]` where it only is read.
    pub fn new(part: &'a Part, at: usize) -> Input<'a> {
        Input {
            part,
            at,
            state: None,
            changes: false,
        }
    }

    /// The input of `part.features()[at]` for changing that feature, whose references may be kept ([`Input::held`]).
    ///
    /// # Preconditions
    /// `at` < the number of features.
    pub fn of(part: &'a Part, at: usize) -> Input<'a> {
        Input {
            changes: true,
            ..Input::new(part, at)
        }
    }

    /// The reference by the name `name` that the feature being changed holds, if anything of the input corresponds to
    /// it, clearly or not; none for a feature being inserted. Its feature resolves it at the regeneration, and reports
    /// it there where it is not clear.
    ///
    /// # Errors
    /// Those of [`Input::state`].
    ///
    /// # Cost
    /// The references of the feature and, for the one of that name, [`FeaturesReference::resolve`].
    pub fn held(&mut self, name: &Name) -> Result<Option<Reference>, Refusal> {
        let Some(held) = self.kept(name) else {
            return Ok(None);
        };
        let gone = matches!(
            held.resolve(self.state()?, Need::Many),
            Err(ReferenceError::Lost | ReferenceError::NotFlat { .. })
        );
        Ok((!gone).then_some(held))
    }

    /// The reference by the name `name` that the feature being changed holds, whether or not anything of the input
    /// corresponds to it; none for a feature being inserted.
    ///
    /// # Cost
    /// The references of the feature.
    fn kept(&self, name: &Name) -> Option<Reference> {
        if !self.changes {
            return None;
        }
        let references = self.part.features()[self.at].references();
        references.into_iter().find(|held| held.name() == name).cloned()
    }

    /// The state.
    ///
    /// # Errors
    /// [`Refusal::WrongState`] with `InputComputed` if a feature before fails, so that the input does not exist.
    ///
    /// # Cost
    /// The first time a clone of the state (O(bodies + sketches)) and, if it is not computed, the regeneration of the
    /// features before.
    pub fn state(&mut self) -> Result<&State, Refusal> {
        if self.state.is_none() {
            let state = match self.part.state_before(self.at) {
                Some(state) => state.clone(),
                None => {
                    let mut clone = self.part.clone();
                    clone.set_rollback(self.at);
                    if let Some(from) = clone.first_uncomputed() {
                        clone
                            .regenerate(from)
                            .map_err(|_| Refusal::WrongState("InputComputed"))?;
                    }
                    clone
                        .state_before(self.at)
                        .expect("every feature before the marker is computed after a successful regeneration")
                        .clone()
                }
            };
            self.state = Some(state);
        }
        Ok(self.state.as_ref().expect("set above"))
    }

    /// Why an object the input does not carry cannot be referred to, by the features its name is made of
    /// ([`Name::features`]): [`Refusal::NotInInput`] if one of them does not lie before the input (the feature itself,
    /// a later one, or one the part does not have yet, e.g. a feature being inserted), so that the object comes into
    /// being only there; [`Refusal::Lost`] if all lie before it, so that the object existed there once and no longer
    /// does (e.g. an entity deleted from its sketch, a face removed by a feature in between).
    ///
    /// # Cost
    /// O(nodes of the name + features of the part).
    pub fn missing(&self, name: pm_naming::Name) -> Refusal {
        let before = |feature: &pm_naming::Name| self.part.position(feature).is_some_and(|at| at < self.at);
        if name.features().iter().all(before) {
            Refusal::Lost(name)
        } else {
            Refusal::NotInInput(name)
        }
    }
}

/// The feature at `at` with the sketch the sketcher edits ([`Feature::edited_sketch`]): a sketch feature, or a
/// Transform Sketch that makes a copy.
///
/// # Preconditions
/// `at` < the number of features.
///
/// # Errors
/// [`Refusal::BadRequest`] if the feature there edits no sketch.
pub fn sketch_feature(part: &Part, at: usize) -> Result<&Feature, Refusal> {
    let feature = &part.features()[at];
    match feature.edited_sketch() {
        Some(_) => Ok(feature),
        None => Err(Refusal::BadRequest(format!(
            "{} edits no sketch",
            feature.name().to_text()
        ))),
    }
}

/// Applies an edit to the part; the caller regenerates it.
///
/// A construction feature the edit makes consumed ([`Part::consumers`]) is hidden, e.g. the sketch of a new
/// extrusion or the plane a new sketch lies on, and one the edit leaves unconsumed is shown again, e.g. the sketch of
/// a deleted extrusion. As systems on the market do, the input of a feature disappears into it. A sketch or
/// plane consumed before and after the edit keeps whether it is hidden, which the user may have changed to go on
/// working with it.
///
/// # Errors
/// [`Refusal::BadRequest`] for a feature that does not exist, a feature to hide that shows nothing of its own
/// ([`Feature::is_hideable`]), a position outside the list or no change among several, and those of [`build_feature`]
/// and [`Input::state`]; [`Refusal::Reorder`] for a feature that cannot move there. A refused edit may leave `part`
/// with the first of several changes: the caller applies it to a clone.
///
/// # Cost
/// The input of the changed feature if its parameters have references (see [`Input::state`]) plus O(features) and
/// twice the consumers ([`Part::consumers`]).
pub fn apply_edit(part: &mut Part, edit: &FeatureEdit, names: &NameTable) -> Result<(), Refusal> {
    let consumed_before = consumed(part);
    apply_change(part, edit, names)?;
    follow_consumption(part, &consumed_before);
    Ok(())
}

/// The names of the construction features of `part` that a feature consumes ([`Part::consumers`]), sorted.
///
/// # Cost
/// The consumers, a clone of a name per consumed feature and the sort.
fn consumed(part: &Part) -> Vec<Name> {
    let mut names: Vec<Name> = part
        .consumers()
        .iter()
        .zip(part.features())
        .filter(|(consumer, _)| consumer.is_some())
        .map(|(_, feature)| feature.name().clone())
        .collect();
    names.sort();
    names
}

/// Hides every construction feature of `part` a feature consumes that was not consumed before (`before`, the names
/// [`consumed`] gave then), and shows every one that was consumed before and is not any more; see [`apply_edit`].
///
/// # Cost
/// [`consumed`] and a binary search in both lists per feature.
fn follow_consumption(part: &mut Part, before: &[Name]) {
    let after = consumed(part);
    let changes: Vec<(usize, bool)> = part
        .features()
        .iter()
        .enumerate()
        .filter_map(|(at, feature)| {
            let name = feature.name();
            match (before.binary_search(name).is_ok(), after.binary_search(name).is_ok()) {
                (false, true) => Some((at, true)),
                (true, false) => Some((at, false)),
                (true, true) | (false, false) => None,
            }
        })
        .collect();
    for (at, hidden) in changes {
        part.hide(at, hidden);
    }
}

/// The features whose own construction geometry the views of an edit show whether the
/// part hides it or not: the feature the edit inserts or replaces, which is what the user is editing, and the
/// construction features it consumes ([`Feature::consumes`]). For an inserted feature what it consumes in
/// `edited`, the part with the edit applied; for a replaced one also what it consumed in `part`, the part before the
/// edit, so that a sketch stays in the set while the user takes its regions out of the feature. Empty for the other
/// edits.
///
/// # Cost
/// The consumed names of one or two features.
pub(crate) fn shown_in_edit(part: &Part, edited: &Part, edit: &FeatureEdit, names: &NameTable) -> Vec<Name> {
    let mut shown = edited_at(edited, edit, names).map_or_else(Vec::new, |at| {
        let feature = &edited.features()[at];
        let mut shown = vec![feature.name().clone()];
        shown.extend(feature.consumes());
        shown
    });
    if let FeatureEdit::Replace { feature, .. } = edit
        && let Ok(at) = feature_at(part, *feature, names)
    {
        shown.extend(part.features()[at].consumes());
    }
    shown
}

/// The change of [`apply_edit`] itself, before the consumed inputs follow it.
///
/// # Errors
/// Those of [`apply_edit`].
fn apply_change(part: &mut Part, edit: &FeatureEdit, names: &NameTable) -> Result<(), Refusal> {
    match edit {
        FeatureEdit::Insert { spec, expressions } => {
            let kind = kind_of(spec);
            let name = part.new_feature_name(kind);
            let feature = build_feature(spec, name, None, &mut Input::new(part, part.rollback()), names)?;
            let feature = crate::variables::with_expressions(feature, expressions, part.variable_values())?;
            part.insert(feature);
        }
        FeatureEdit::Replace {
            feature,
            spec,
            expressions,
        } => {
            let at = feature_at(part, *feature, names)?;
            let old = &part.features()[at];
            if kind_of(spec) != old.kind() {
                return Err(Refusal::BadRequest(format!(
                    "the parameters of {} are of another kind",
                    old.name().to_text()
                )));
            }
            let old = old.clone();
            let new = build_feature(spec, old.name().clone(), Some(&old), &mut Input::of(part, at), names)?;
            let mut new = crate::variables::with_expressions(new, expressions, part.variable_values())?;
            new.adopt_settings(&old);
            part.replace(at, new);
        }
        FeatureEdit::Remove { feature } => {
            let at = feature_at(part, *feature, names)?;
            part.remove(at);
        }
        FeatureEdit::Move { feature, to } => {
            let at = feature_at(part, *feature, names)?;
            let to = *to as usize;
            if to >= part.features().len() {
                return Err(Refusal::BadRequest(format!("position {to} lies outside the list")));
            }
            part.move_feature(at, to).map_err(Refusal::Reorder)?;
        }
        FeatureEdit::Suppress { feature, suppressed } => {
            let at = feature_at(part, *feature, names)?;
            part.suppress(at, *suppressed);
        }
        FeatureEdit::Hide { feature, hidden } => {
            let at = feature_at(part, *feature, names)?;
            let target = &part.features()[at];
            if !target.is_hideable() {
                return Err(Refusal::BadRequest(format!(
                    "{} shows nothing of its own to hide",
                    target.name().to_text()
                )));
            }
            part.hide(at, *hidden);
        }
        FeatureEdit::SetAppearance { target, look } => {
            crate::appearance::set_appearance(part, target, look.as_ref(), names)?;
        }
        FeatureEdit::Several { edits } => {
            if edits.is_empty() {
                return Err(Refusal::BadRequest("several changes are at least one".to_string()));
            }
            for edit in edits {
                apply_change(part, edit, names)?;
            }
        }
        FeatureEdit::ResetAppearance => part.replace_appearance(pm_features::Appearance::default()),
        FeatureEdit::SetRollback { position } => {
            let position = *position as usize;
            if position > part.features().len() {
                return Err(Refusal::BadRequest(format!(
                    "the marker {position} lies outside the list"
                )));
            }
            part.set_rollback(position);
        }
        FeatureEdit::SetVariables { variables, renames } => {
            crate::variables::set_variables(part, variables, renames)?;
        }
    }
    Ok(())
}
