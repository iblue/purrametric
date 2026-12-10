//! What a pattern or a mirror copies, its seed: bodies, features, or construction planes. A copy of bodies is a copy of
//! each body moved by the motion of the copy ([`crate::copies::image`]); the copies of all instances are then the tools
//! of the operation of the seed, as the tools of an extrude are ([`ToolOperation::apply`]). A copy of a construction
//! plane is a new plane
//! through the image of the plane. A copy of features is the seed features regenerated again where
//! the motion puts them, by one rule for every feature:
//!
//! 1. **A sketch a seed feature uses moves**: the copy sees it with its frame moved ([`State::move_sketch`]), and with
//!    it everything the sketch places in space (profile, path, points, the normal as a direction, a line as an axis).
//!    Under a reflection the feature is also taken into the mirror image ([`Feature::reflect`]). What a feature holds in
//!    space itself, the cage of a Subd feature, is carried by the motion ([`Feature::carry`]).
//! 2. **An object an earlier seed feature created is replaced by its copy**: a reference to it names its copy
//!    ([`CopyOf::mapped`]), e.g. the edge of an extrusion a fillet rounds.
//! 3. **Everything else stays and is resolved again for each copy**: an end at a face, a vertex or a body, up to
//!    next, through all, the scope, an edge of the model as an axis or a guide.
//!
//! The copy of an object a seed feature creates is named after the object ([`crate::copies::Creator`]).

use pm_expression::{Number, NumberKind};
use pm_naming::{EntityKind, Name, Reference};
use pm_numerics::{Box3, Transform};
use pm_sketch::{SketchEdit, SketchRef};
use pm_topology::{BodyId, BodyKind};

use crate::copies::{CopyOf, copy_threads, image};
use crate::error::{FeatureError, ParameterError};
use crate::feature::Feature;
use crate::parameter::FeatureParameter;
use crate::plane_choice::ChosenPlane;
use crate::reference::{Located, Need};
use crate::regeneration::Regeneration;
use crate::state::{PlaneEntry, State};
use crate::tool::{Tool, ToolOperation, bodies_box};

/// What a pattern or a mirror copies.
///
/// Invariant: none beyond its fields; that there is something to copy is checked when the feature regenerates.
///
/// # Cost
/// A pointer per body or per feature, 8 bytes each; for bodies the operation with its scope.
#[derive(Clone, Debug, PartialEq)]
pub enum Seed {
    /// Bodies, solids or sheets, each copied; the copies of all instances are the tools of `operation`.
    Bodies {
        /// The bodies.
        bodies: Vec<Reference>,
        /// What happens to the copies, as to the tools of an extrude ([`ToolOperation::apply`]): each a body of its
        /// own, or united with, subtracted from or intersected with the bodies of its scope, all copies in one
        /// operation. Uniting the images of a mirror with their originals (merge solids) is `Add` with the bodies of
        /// the seed as the scope. Any operation but `NewBody` takes solids.
        operation: ToolOperation,
    },
    /// Features of the part before the pattern or the mirror, by their names, regenerated again for each copy in the
    /// order of the part.
    Features(Vec<Name>),
    /// Construction planes, each copied as a construction plane of its own; the sketches on them are not copied.
    Planes(Vec<Reference>),
}

impl Seed {
    /// Bodies as the seed, each copy a body of its own ([`ToolOperation::NewBody`]).
    ///
    /// # Examples
    /// ```
    /// use pm_features::{Seed, ToolOperation};
    ///
    /// let seed = Seed::bodies(Vec::new());
    /// assert!(matches!(seed, Seed::Bodies { operation: ToolOperation::NewBody, .. }));
    /// ```
    pub fn bodies(bodies: Vec<Reference>) -> Seed {
        Seed::Bodies {
            bodies,
            operation: ToolOperation::NewBody,
        }
    }

    /// Bodies as the seed, each united with its copies (merge solids): [`ToolOperation::Add`] with the bodies as the
    /// scope.
    ///
    /// # Examples
    /// ```
    /// use pm_features::{Seed, ToolOperation};
    /// use pm_naming::{EntityKind, Name, Reference, Token};
    ///
    /// let body = Reference::restore(EntityKind::Body, Name::numbered(None, Token::Extrude, 1));
    /// let seed = Seed::merged(vec![body.clone()]);
    /// assert_eq!(seed, Seed::Bodies { bodies: vec![body.clone()], operation: ToolOperation::Add(vec![body]) });
    /// ```
    pub fn merged(bodies: Vec<Reference>) -> Seed {
        Seed::Bodies {
            operation: ToolOperation::Add(bodies.clone()),
            bodies,
        }
    }

    /// The references of the seed: the bodies and then the scope of their operation, or the planes; none for features,
    /// which are no objects of a state.
    pub fn references(&self) -> Vec<&Reference> {
        match self {
            Seed::Bodies { bodies, operation } => bodies.iter().chain(operation.scope()).collect(),
            Seed::Planes(references) => references.iter().collect(),
            Seed::Features(_) => Vec::new(),
        }
    }

    /// The references of the seed in the order of [`Seed::references`], writable.
    pub(crate) fn references_mut(&mut self) -> Vec<&mut Reference> {
        match self {
            Seed::Bodies { bodies, operation } => bodies.iter_mut().chain(operation.scope_mut()).collect(),
            Seed::Planes(references) => references.iter_mut().collect(),
            Seed::Features(_) => Vec::new(),
        }
    }

    /// The seed features by their names; none for bodies and planes.
    pub fn features(&self) -> &[Name] {
        match self {
            Seed::Bodies { .. } | Seed::Planes(_) => &[],
            Seed::Features(features) => features,
        }
    }

    /// The seed resolved in `ctx`: the bodies its references at `first` and after resolve to, ordered by name, with
    /// the bodies of the scope of their operation ([`ToolOperation::resolve_scope`]); the planes they resolve to, each with [`Need::One`], each once, in their order; or the seed features found among the
    /// features before the one of `ctx`, in the order of the part. A suppressed seed
    /// feature is in the part as if it were not: it is left out.
    ///
    /// # Errors
    /// [`FeatureError::Reference`] for a body or a plane that does not resolve; [`ParameterError::TooFewBodies`],
    /// [`ParameterError::TooFewPlanes`] or [`ParameterError::TooFewFeatures`] if nothing is left; for bodies with an
    /// operation other than `NewBody` [`ParameterError::NotSolid`] for a sheet among them or in the scope, unless the
    /// operation is `Add` and all of them are sheets, which it knits, and those of
    /// [`ToolOperation::resolve_scope_bodies`]; [`ParameterError::SeedNotBefore`] for a feature that is
    /// not before the one of `ctx`; [`ParameterError::NotPatternable`] for a feature that changes no body or has
    /// nothing that moves with a copy (no sketch and no object of an earlier seed feature);
    /// [`ParameterError::SketchOnFaces`] for the first sketch by name that the seed features use and that lies on
    /// Faces.
    ///
    /// # Cost
    /// The resolutions of the bodies; O(features of the part + references of the seed features) for features.
    pub(crate) fn resolve<'r>(&self, ctx: &mut Regeneration<'r>, first: usize) -> Result<Seeds<'r>, FeatureError> {
        match self {
            Seed::Bodies { bodies, operation } => {
                let resolved = ctx.resolve_bodies(first..first + bodies.len())?;
                if resolved.is_empty() {
                    return Err(FeatureError::Parameter(ParameterError::TooFewBodies { count: 0 }));
                }
                let scope = operation.resolve_scope_bodies(ctx, first + bodies.len())?;
                if *operation != ToolOperation::NewBody {
                    // Add knits sheets as it unites solids; every other operation, and a mixture, takes solids.
                    let world = ctx.input().world();
                    let all = || resolved.iter().chain(&scope);
                    let sheets = matches!(operation, ToolOperation::Add(_))
                        && all().all(|(_, b)| world.body(*b).kind() == BodyKind::Sheet);
                    if !sheets && let Some((name, _)) = all().find(|(_, b)| world.body(*b).kind() != BodyKind::Solid) {
                        return Err(FeatureError::Parameter(ParameterError::NotSolid { body: name.clone() }));
                    }
                }
                let scope = scope.into_iter().map(|(_, b)| b).collect();
                Ok(Seeds::Bodies {
                    bodies: resolved,
                    operation: operation.clone(),
                    scope,
                })
            }
            Seed::Planes(planes) => {
                let mut resolved = Vec::new();
                for index in first..first + planes.len() {
                    for hit in ctx.resolve(index, EntityKind::Plane, Need::One)?.hits {
                        let Located::Plane(plane) = hit else {
                            panic!("a reference to a plane resolves to planes");
                        };
                        if !resolved.contains(&plane) {
                            resolved.push(plane);
                        }
                    }
                }
                if resolved.is_empty() {
                    return Err(FeatureError::Parameter(ParameterError::TooFewPlanes { count: 0 }));
                }
                Ok(Seeds::Planes(resolved))
            }
            Seed::Features(names) => {
                let earlier = ctx.earlier();
                for name in names {
                    if !earlier.iter().any(|f| f.name() == name) {
                        return Err(FeatureError::Parameter(ParameterError::SeedNotBefore {
                            feature: name.clone(),
                        }));
                    }
                }
                let features: Vec<&'r Feature> = earlier
                    .iter()
                    .filter(|f| names.contains(f.name()) && !f.is_suppressed())
                    .collect();
                if features.is_empty() {
                    return Err(FeatureError::Parameter(ParameterError::TooFewFeatures { count: 0 }));
                }
                for (k, feature) in features.iter().enumerate() {
                    if !moves(ctx.input(), feature, &features[..k]) {
                        return Err(FeatureError::Parameter(ParameterError::NotPatternable {
                            feature: feature.name().clone(),
                        }));
                    }
                }
                if let Some(sketch) = used_sketches(ctx.input(), &features)
                    .into_iter()
                    .find(|s| ctx.input().sketch(s).is_some_and(|entry| entry.faces().is_some()))
                {
                    return Err(FeatureError::Parameter(ParameterError::SketchOnFaces { sketch }));
                }
                Ok(Seeds::Features(features))
            }
        }
    }
}

/// Whether `feature` has something that moves with a copy: it changes bodies (no sketch, no construction plane, point or
/// curve), and it holds content in space itself that the copy carries ([`Feature::carry`]: the cage of a Subd feature),
/// or one of its references names an object of a sketch (rule 1) or an object of one of `before`, the seed features
/// before it (rule 2).
fn moves(input: &State, feature: &Feature, before: &[&Feature]) -> bool {
    if matches!(
        feature,
        Feature::Sketch(_) | Feature::Plane(_) | Feature::Point(_) | Feature::Helix(_) | Feature::ProjectCurve(_)
    ) {
        return false;
    }
    if matches!(feature, Feature::Subd(_)) {
        return true;
    }
    feature.references().iter().any(|reference| {
        let name = reference.name();
        let of_sketch = name.owning_feature().is_some_and(|f| input.sketch(&f).is_some());
        let of_seed = name.features().iter().any(|f| before.iter().any(|b| b.name() == f));
        of_sketch || of_seed
    })
}

/// The sketches the references of `features` name objects of, sorted, without duplicates: those a copy moves.
pub(crate) fn used_sketches(input: &State, features: &[&Feature]) -> Vec<Name> {
    let mut sketches: Vec<Name> = features
        .iter()
        .flat_map(|f| f.references())
        .filter_map(|r| r.name().owning_feature())
        .filter(|f| input.sketch(f).is_some())
        .collect();
    sketches.sort();
    sketches.dedup();
    sketches
}

/// A number of a seed that can change from instance to instance: a parameter of a seed feature, as the marks of its
/// parameters name it, or a dimension of a sketch a seed feature uses, by the name of its constraint (e.g. Sketch 3 /
/// Constraint 12), which the instance solves its sketch with before it moves it.
#[derive(Clone, Debug, PartialEq)]
pub enum VariedNumber {
    /// A parameter of the seed feature.
    Parameter(FeatureParameter),
    /// A dimension of the sketch.
    Dimension(Name),
}

/// The value of a number of the seed in one instance: the seed feature or sketch, the number, the value.
pub(crate) type SeedValue = (Name, VariedNumber, f64);

/// A number of the seed with its value in the seed, for an application that lets the user pick numbers to vary.
#[derive(Clone, Debug, PartialEq)]
pub struct SeedNumber {
    /// The seed feature, or for a dimension its sketch.
    pub feature: Name,
    /// The number.
    pub number: VariedNumber,
    /// Its value in the seed, in the unit of its kind (mm, rad, a share, plain).
    pub value: f64,
    /// Its kind; never a count.
    pub kind: NumberKind,
}

/// The real numbers of the seed features `features` in `state`, the state before the pattern: per feature in their
/// order its parameters ([`Feature::parameters`]) but its counts, then per sketch they use ([`used_sketches`]) its
/// dimensions in the order of the sketch. A count is no number a pattern varies: an increment of a count from instance
/// to instance has no meaning the pattern could build.
///
/// # Cost
/// O(parameters + constraints of the sketches used).
pub fn seed_numbers(features: &[&Feature], state: &State) -> Vec<SeedNumber> {
    let parameters = features.iter().flat_map(|f| {
        f.parameters()
            .into_iter()
            .filter_map(|(parameter, kind, number)| match number {
                Number::Real(value) => Some(SeedNumber {
                    feature: f.name().clone(),
                    number: VariedNumber::Parameter(parameter),
                    value,
                    kind,
                }),
                Number::Count(_) => None,
            })
    });
    let dimensions = used_sketches(state, features).into_iter().flat_map(|sketch| {
        let entry = state.sketch(&sketch).expect("a used sketch is solved in the state");
        entry
            .sketch
            .constraints()
            .filter_map(|(_, c)| {
                Some(SeedNumber {
                    feature: sketch.clone(),
                    number: VariedNumber::Dimension(c.name.clone()),
                    value: c.constraint.value()?,
                    kind: c.constraint.number_kind()?,
                })
            })
            .collect::<Vec<_>>()
    });
    parameters.chain(dimensions).collect()
}

/// The value in the seed of the number `number` of `feature`, one of the seed features `features` or a sketch they use,
/// in `state`.
///
/// # Errors
/// [`ParameterError::VariedNotSeed`] for a feature that is neither; [`ParameterError::NoSuchParameter`] for a number
/// it does not have, and for a count, which a pattern does not vary.
pub(crate) fn seed_value(
    features: &[&Feature],
    state: &State,
    feature: &Name,
    number: &VariedNumber,
) -> Result<f64, ParameterError> {
    let not_seed = || ParameterError::VariedNotSeed {
        feature: feature.clone(),
    };
    let missing = || ParameterError::NoSuchParameter {
        feature: feature.clone(),
    };
    match number {
        VariedNumber::Parameter(parameter) => features
            .iter()
            .find(|f| f.name() == feature)
            .ok_or_else(not_seed)?
            .number(*parameter)
            .and_then(|number| match number {
                Number::Real(value) => Some(value),
                Number::Count(_) => None,
            })
            .ok_or_else(missing),
        VariedNumber::Dimension(dimension) => {
            if !used_sketches(state, features).contains(feature) {
                return Err(not_seed());
            }
            let entry = state.sketch(feature).ok_or_else(not_seed)?;
            entry
                .sketch
                .constraints()
                .find(|(_, c)| c.name == *dimension)
                .and_then(|(_, c)| c.constraint.value())
                .ok_or_else(missing)
        }
    }
}

/// A seed resolved in the state before the pattern or the mirror ([`Seed::resolve`]).
pub(crate) enum Seeds<'f> {
    /// The bodies with their names, ordered by name; the operation of their copies and the bodies of its scope.
    Bodies {
        bodies: Vec<(Name, BodyId)>,
        operation: ToolOperation,
        scope: Vec<BodyId>,
    },
    /// The seed features, in the order of the part.
    Features(Vec<&'f Feature>),
    /// The construction planes, by their indices in the planes of the state.
    Planes(Vec<u32>),
}

impl Seeds<'_> {
    /// The box of what the seed is in `state`: the box of the bodies; of the faces the seed features created (those
    /// whose owning feature is a seed feature), empty if they left none; or of the unit squares of the planes about
    /// their origins (origin ± x ± y of their frames), which tell turned planes apart that share their origin.
    ///
    /// # Cost
    /// O(faces of the bodies) for bodies; O(faces of the part) for features.
    pub(crate) fn bounds(&self, state: &State) -> Box3 {
        match self {
            Seeds::Bodies { bodies, .. } => {
                let ids: Vec<BodyId> = bodies.iter().map(|(_, body)| *body).collect();
                bodies_box(state, &ids, &Transform::IDENTITY)
            }
            Seeds::Features(features) => {
                let world = state.world();
                let mut bounds = Box3::empty();
                for &body in state.bodies() {
                    for face in world.body(body).faces() {
                        let seeded = face
                            .name()
                            .owning_feature()
                            .is_some_and(|owner| features.iter().any(|f| *f.name() == owner));
                        if seeded {
                            let face_box = state
                                .box_of(Located::Face(face.id()), &Transform::IDENTITY)
                                .expect("a face of the topology has a box");
                            bounds = bounds.union(&face_box);
                        }
                    }
                }
                bounds
            }
            Seeds::Planes(planes) => Box3::from_points(planes.iter().flat_map(|&p| {
                let frame = state.plane_at(p).frame;
                let (o, x, y) = (frame.origin(), frame.x(), frame.y());
                [o + x + y, o + x - y, o - x + y, o - x - y]
            })),
        }
    }

    /// Makes the copy `copy` of the seed moved by `motion` (a rigid motion or a reflection) in the state of `ctx`:
    /// each body copied and moved, a body of its own ([`image`]); or the seed features regenerated again, one after
    /// the other on the state the one before left, by the rule of this module, each named as the copy and finished as
    /// every feature is (naming, check). The sketches return to their place afterwards; warnings of the copies are
    /// kept. With `propagate` the copies keep their cosmetic threads: a seed hole leaves the thread of its copy, and a
    /// thread on a copied body is copied with it ([`crate::ThreadEntry`] of the copied creator, its placements moved);
    /// without, a copy has none.
    ///
    /// # Returns
    /// The copies of the bodies, in the order of the bodies, none for features and planes; or, if a seed feature has no effect in
    /// the copy (its tools reach no body of its scope: [`ParameterError::NoContact`],
    /// [`ParameterError::NothingRemoved`], [`ParameterError::NoOverlap`]), that feature, and the copy is not made: the
    /// state of `ctx` stays as it was.
    ///
    /// # Errors
    /// The seed feature that fails in the copy, with its error there.
    ///
    /// # Cost
    /// Per body a copy, O(objects of the body); per seed feature its regeneration, and per moved sketch a clone.
    pub(crate) fn copy(
        &self,
        ctx: &mut Regeneration<'_>,
        motion: &Transform,
        copy: &CopyOf,
        propagate: bool,
        values: &[SeedValue],
    ) -> Result<Copied, (Name, FeatureError)> {
        match self {
            Seeds::Bodies { bodies, .. } => {
                let ids: Vec<BodyId> = bodies.iter().map(|(_, body)| *body).collect();
                if propagate {
                    copy_threads(ctx.state_mut(), &ids, motion, copy);
                }
                Ok(Copied::Made(
                    ids.iter()
                        .map(|&body| {
                            image(ctx, body, motion, copy.instance.as_ref())
                                .expect("a rigid motion has an image of every body")
                        })
                        .collect(),
                ))
            }
            Seeds::Features(features) => copy_features(ctx, features, motion, copy, propagate, values),
            Seeds::Planes(planes) => {
                for &plane in planes {
                    let entry = ctx.state().plane_at(plane);
                    let (origin, normal) = (entry.frame.origin(), entry.frame.z());
                    let image = ChosenPlane::free(motion.apply_point(origin), motion.apply_vector(normal));
                    let copied = PlaneEntry {
                        name: copy.copied(&entry.name),
                        frame: image.frame(false),
                        parallel_to_z: image.parallel_to_z,
                    };
                    ctx.state_mut().push_plane(copied);
                }
                Ok(Copied::Made(Vec::new()))
            }
        }
    }

    /// Applies the operation of a seed of bodies to `copies`, the copies of the bodies of all instances the feature
    /// made ([`Seeds::copy`]), as an extrude applies its operation to its tools ([`ToolOperation::apply`]): nothing for
    /// `NewBody`, and nothing for features and planes, whose copies act by their own operations. Every copy is a tool,
    /// told apart after a union by its first face and named in an error by its name.
    ///
    /// # Errors
    /// Those of [`ToolOperation::apply`]: [`ParameterError::NoContact`] with the copies that would stay bodies of their
    /// own under `Add`, [`ParameterError::NothingRemoved`], [`ParameterError::NoOverlap`], and the errors of the
    /// booleans.
    ///
    /// # Cost
    /// That of [`ToolOperation::apply`] on the copies, plus a visit of the faces of each copy for its first face.
    pub(crate) fn apply(&self, ctx: &mut Regeneration<'_>, copies: &[BodyId]) -> Result<(), FeatureError> {
        let Seeds::Bodies { operation, scope, .. } = self else {
            return Ok(());
        };
        if *operation == ToolOperation::NewBody || copies.is_empty() {
            return Ok(());
        }
        let world = ctx.state().world();
        let tools: Vec<Tool> = copies
            .iter()
            .map(|&body| {
                let copy = world.body(body);
                Tool {
                    body,
                    marker: copy.faces().next().expect("a copy of a solid has faces").name().clone(),
                    regions: vec![copy.name().clone()],
                }
            })
            .collect();
        operation.apply(ctx, scope, &tools)
    }
}

/// The seed features `features` regenerated as the copy `copy` moved by `motion` ([`Seeds::copy`]).
///
/// # Errors
/// The seed feature that failed with its error, unless the error is that it has no effect.
fn copy_features(
    ctx: &mut Regeneration<'_>,
    features: &[&Feature],
    motion: &Transform,
    copy: &CopyOf,
    propagate: bool,
    values: &[SeedValue],
) -> Result<Copied, (Name, FeatureError)> {
    let names: Vec<Name> = features.iter().map(|f| f.name().clone()).collect();
    let sketches = used_sketches(ctx.state(), features);
    let threads = ctx.state().thread_count();
    let warnings = ctx.state().warnings().to_vec();
    let mut state = ctx.state().clone();
    for sketch in &sketches {
        let dimensions: Vec<SketchEdit> = values
            .iter()
            .filter(|(feature, _, _)| feature == sketch)
            .filter_map(|(_, number, value)| match number {
                VariedNumber::Dimension(dimension) => Some(SketchEdit::SetValue {
                    constraint: SketchRef::Name(dimension.clone()),
                    value: *value,
                }),
                VariedNumber::Parameter(_) => None,
            })
            .collect();
        if !dimensions.is_empty() {
            state
                .solve_sketch_with(sketch, &dimensions)
                .map_err(|error| (sketch.clone(), FeatureError::Sketch(error)))?;
        }
        state.move_sketch(sketch, motion);
    }
    for (k, seed) in features.iter().enumerate() {
        let mut feature = (*seed).clone();
        for (index, reference) in seed.references().iter().enumerate() {
            let mapped = copy.mapped(reference.name(), &names[..k]);
            if !mapped.same_node(reference.name()) {
                feature.set_reference(index, Reference::restore(reference.kind(), mapped));
            }
        }
        if motion.is_mirror() {
            feature.reflect();
        }
        feature.carry(motion);
        for (_, number, value) in values.iter().filter(|(name, _, _)| name == seed.name()) {
            if let VariedNumber::Parameter(parameter) = number {
                // The values of an instance are of real numbers its seed features have ([`seed_value`]).
                feature = feature.with_number(*parameter, Number::Real(*value));
            }
        }
        let next = {
            let mut nested = ctx.copying(&feature, &state, copy.clone());
            feature
                .regenerate(&mut nested)
                .and_then(|()| nested.finish())
                .map(|()| nested.into_parts().0)
        };
        state = match next {
            Ok(next) => next,
            Err(error) if without_effect(&error) => return Ok(Copied::WithoutEffect(seed.name().clone())),
            Err(error) => return Err((seed.name().clone(), error)),
        };
    }
    state.restore_sketches(ctx.state(), &sketches);
    if !propagate {
        state.truncate_threads(threads);
    }
    state.prepend_warnings(&warnings);
    *ctx.state_mut() = state;
    Ok(Copied::Made(Vec::new()))
}

/// Whether `error` says that a feature has no effect: its tools reach no body of its scope (an addition that touches
/// nothing, a removal or an intersection that shares no volume).
fn without_effect(error: &FeatureError) -> bool {
    matches!(
        error,
        FeatureError::Parameter(
            ParameterError::NoContact(_) | ParameterError::NothingRemoved | ParameterError::NoOverlap(_)
        )
    )
}

/// What a copy of a seed made ([`Seeds::copy`]).
pub(crate) enum Copied {
    /// The copy is made; the copies of the bodies, in the order of the bodies, none for features.
    Made(Vec<BodyId>),
    /// The copy is not made: this seed feature has no effect there.
    WithoutEffect(Name),
}
