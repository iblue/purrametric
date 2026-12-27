//! What a pattern or a mirror copies, its seed: bodies, features, or construction planes. A copy of bodies is a copy of
//! each body moved by the motion of the copy ([`crate::copies::image`]); the copies of all instances are then the tools
//! of the operation of the seed, as the tools of an extrude are ([`ToolOperation::apply`]). A copy of a construction
//! plane is a new plane through the image of the plane. With Geometry pattern a copy of features copies what the seed
//! features built ([`crate::geometry_seed`]). Without, a copy of features is the seed features regenerated again where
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
//!
//! The copies are made one after the other, each on the state the one before left ([`copies_in_turn`]); those of one
//! feature that removes material and whose tools lie apart in one operation, with the same result
//! ([`crate::seed_at_once`]).

use pm_expression::{Number, NumberKind};
use pm_naming::{EntityKind, Name, Reference};
use pm_numerics::{Box3, Transform};
use pm_topology::{BodyId, BodyKind};

use crate::copies::{CopyOf, Creator, copy_threads, image};
use crate::error::{FeatureError, FeatureWarning, ParameterError};
use crate::feature::Feature;
use crate::geometry_seed::GeometrySeeds;
use crate::held_references::holds_references;
use crate::parameter::FeatureParameter;
use crate::plane_choice::{ChosenPlane, PlanePlace};
use crate::reference::{Located, Need};
use crate::regeneration::Regeneration;
use crate::seed_at_once::copies_at_once;
#[cfg(any(test, feature = "verify-special-cases"))]
use crate::seed_at_once::verify_at_once;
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
    /// Features of the part before the pattern or the mirror, by their names, whose geometry is copied (Geometry
    /// pattern): the tools a seed feature built, copied and moved, applied with the operation of that feature; a seed
    /// feature that builds no tools regenerated again on the copies; a Geometry pattern among them standing for its
    /// seeds and their copies.
    Geometry(Vec<Name>),
    /// Construction planes, each copied as a construction plane of its own; the sketches on them are not copied.
    Planes(Vec<Reference>),
}

holds_references!(Seed:
    Seed::Bodies { bodies, operation } => [bodies, operation],
    Seed::Planes(planes) => [planes],
    Seed::Features(_) | Seed::Geometry(_) => [],
);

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

    /// The seed features by their names, with or without Geometry pattern; none for bodies and planes.
    ///
    /// # Examples
    /// ```
    /// use pm_features::Seed;
    /// use pm_naming::{Name, Token};
    ///
    /// let extrude = Name::numbered(None, Token::Extrude, 1);
    /// assert_eq!(Seed::Geometry(vec![extrude.clone()]).features(), [extrude.clone()]);
    /// assert_eq!(Seed::Features(vec![extrude.clone()]).features(), [extrude]);
    /// assert!(Seed::bodies(Vec::new()).features().is_empty());
    /// ```
    pub fn features(&self) -> &[Name] {
        match self {
            Seed::Bodies { .. } | Seed::Planes(_) => &[],
            Seed::Features(features) | Seed::Geometry(features) => features,
        }
    }

    /// The seed resolved in `ctx`: the bodies its references at `first` and after resolve to, ordered by name, with
    /// the bodies of the scope of their operation ([`ToolOperation::resolve_scope`]); the planes they resolve to, each
    /// with [`Need::One`], each once, in their order; or the seed features found among the features before the one of
    /// `ctx`, in the order of the part ([`seed_features`]), with Geometry pattern as [`GeometrySeeds::resolve`]
    /// resolves them. A suppressed seed feature is in the part as if it were not: it is left out.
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
    /// Faces. For Geometry pattern those of [`GeometrySeeds::resolve`].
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
                let features: Vec<&'r Feature> = seed_features(earlier, names)?
                    .into_iter()
                    .map(|k| &earlier[k])
                    .collect();
                let names: Vec<Name> = features.iter().map(|f| f.name().clone()).collect();
                for (k, feature) in features.iter().enumerate() {
                    if !moves(ctx.input(), feature, &names[..k]) {
                        return Err(FeatureError::Parameter(ParameterError::NotPatternable {
                            feature: feature.name().clone(),
                        }));
                    }
                }
                sketches_in_planes(ctx.input(), &features)?;
                Ok(Seeds::Features(features))
            }
            Seed::Geometry(names) => GeometrySeeds::resolve(ctx, names).map(Seeds::Geometry),
        }
    }
}

/// The seed features `names` found among `earlier`, the features before the pattern or the mirror, by their indices
/// there, in the order of the part; a suppressed seed feature is in the part as if it were not: it is left out.
///
/// # Errors
/// [`ParameterError::SeedNotBefore`] for a name of no feature of `earlier`; [`ParameterError::TooFewFeatures`] if no
/// feature is left.
///
/// # Cost
/// O(features of the part · seed features).
pub(crate) fn seed_features(earlier: &[Feature], names: &[Name]) -> Result<Vec<usize>, FeatureError> {
    if let Some(name) = names.iter().find(|name| !earlier.iter().any(|f| f.name() == *name)) {
        return Err(FeatureError::Parameter(ParameterError::SeedNotBefore {
            feature: name.clone(),
        }));
    }
    let found: Vec<usize> = earlier
        .iter()
        .enumerate()
        .filter(|(_, f)| names.contains(f.name()) && !f.is_suppressed())
        .map(|(k, _)| k)
        .collect();
    if found.is_empty() {
        return Err(FeatureError::Parameter(ParameterError::TooFewFeatures { count: 0 }));
    }
    Ok(found)
}

/// Checks that no sketch `features` use lies on Faces: a copy moves the sketches it uses, and a sketch on Faces has no
/// frame that a motion carries.
///
/// # Errors
/// [`ParameterError::SketchOnFaces`] for the first such sketch by name.
pub(crate) fn sketches_in_planes(input: &State, features: &[&Feature]) -> Result<(), FeatureError> {
    match used_sketches(input, features)
        .into_iter()
        .find(|s| input.sketch(s).is_some_and(|entry| entry.faces().is_some()))
    {
        Some(sketch) => Err(FeatureError::Parameter(ParameterError::SketchOnFaces { sketch })),
        None => Ok(()),
    }
}

/// Whether `feature` has something that moves with a copy: it changes bodies (it is no construction feature,
/// [`Feature::is_construction`]: no sketch, no construction plane, point or curve), it builds from the state it is
/// regenerated on (it is no pattern or mirror with Geometry pattern, which copies the tools its seed features built
/// in their own inputs, where no copy moves them), and it holds content in space itself that the copy carries
/// ([`Feature::holds_content_in_space`]: the cage of a Subd feature, the bodies of an import), or one of its
/// references names an object of a sketch (rule 1) or an object of one of the features `seeds`, whose objects the
/// copy replaces by their copies (rule 2).
pub(crate) fn moves(input: &State, feature: &Feature, seeds: &[Name]) -> bool {
    if feature.is_construction() || matches!(feature.seed(), Some(Seed::Geometry(_))) {
        return false;
    }
    if feature.holds_content_in_space() {
        return true;
    }
    feature.references().iter().any(|reference| {
        let name = reference.name();
        let of_sketch = name.owning_feature().is_some_and(|f| input.sketch(&f).is_some());
        let of_seed = name.features().iter().any(|f| seeds.contains(f));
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
    /// The seed features with Geometry pattern.
    Geometry(GeometrySeeds<'f>),
    /// The construction planes, by their indices in the planes of the state.
    Planes(Vec<u32>),
}

impl Seeds<'_> {
    /// The box of what the seed is in `state`: the box of the bodies; of the faces the seed features created (those
    /// whose owning feature is a seed feature), with Geometry pattern also those of the seeds of a Geometry pattern
    /// among them ([`GeometrySeeds::names`]), empty if they left none; or of the unit squares of the planes about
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
                let names: Vec<Name> = features.iter().map(|f| f.name().clone()).collect();
                faces_box(state, &names)
            }
            Seeds::Geometry(geometry) => faces_box(state, geometry.names()),
            Seeds::Planes(planes) => Box3::from_points(planes.iter().flat_map(|&p| {
                let frame = state.plane_at(p).frame;
                let (o, x, y) = (frame.origin(), frame.x(), frame.y());
                [o + x + y, o + x - y, o - x + y, o - x - y]
            })),
        }
    }

    /// Makes the copies `copies` of the seed in the state of `ctx`, in their order: per copy each body copied and
    /// moved, a body of its own ([`image`]); or the seed features regenerated again, one after the other on the state
    /// the one before left, by the rule of this module, each named as the copy and finished as every feature is
    /// (naming, check), the sketches back at their place afterwards and the warnings of the copies kept; or a plane
    /// through the image of each plane. With Geometry pattern all copies at once ([`GeometrySeeds::copy`]). With
    /// `propagate` the copies keep their cosmetic threads: a seed hole leaves the thread of its copy, and a thread on a
    /// copied body is copied with it ([`crate::ThreadEntry`] of the copied creator, its placements moved); without, a
    /// copy has none.
    ///
    /// A copy of seed features in which a seed feature has no effect (its tools and the bodies of its scope do not
    /// meet: [`ParameterError::NoContact`], [`ParameterError::NothingRemoved`], [`ParameterError::NoOverlap`],
    /// [`ParameterError::NothingTrimmed`]) is not made: the state stays as it was, and the feature of `ctx` warns
    /// ([`FeatureWarning::CopyWithoutEffect`]).
    ///
    /// # Returns
    /// The copies of the bodies, in the order of the copies and per copy of the bodies; none for features and planes.
    ///
    /// # Preconditions
    /// The motion of every copy is a rigid motion or a reflection.
    ///
    /// # Errors
    /// [`FeatureError::Instance`] with the index of the copy, the seed feature or sketch that fails in it and its error
    /// there ([`InstanceCopy::failed`]); with Geometry pattern those of [`GeometrySeeds::copy`].
    ///
    /// # Cost
    /// Per copy and body a copy, O(objects of the body); per copy and seed feature its regeneration, and per moved
    /// sketch a clone; with Geometry pattern that of [`GeometrySeeds::copy`].
    pub(crate) fn copy(
        &self,
        ctx: &mut Regeneration<'_>,
        copies: &[InstanceCopy],
        propagate: bool,
    ) -> Result<Vec<BodyId>, FeatureError> {
        match self {
            Seeds::Bodies { bodies, .. } => {
                let ids: Vec<BodyId> = bodies.iter().map(|(_, body)| *body).collect();
                let mut made = Vec::with_capacity(ids.len() * copies.len());
                for instance in copies {
                    if propagate {
                        copy_threads(ctx.state_mut(), &ids, &instance.motion, &instance.copy);
                    }
                    for &body in &ids {
                        made.push(
                            image(ctx, body, &instance.motion, instance.copy.instance.as_ref())
                                .expect("a rigid motion or a reflection has an image of every body"),
                        );
                    }
                }
                Ok(made)
            }
            Seeds::Features(features) => {
                if let [seed] = features[..]
                    && let Some(state) = copies_at_once(ctx, seed, copies, propagate)
                {
                    #[cfg(any(test, feature = "verify-special-cases"))]
                    verify_at_once(ctx, seed, copies, propagate, &state);
                    *ctx.state_mut() = state;
                    return Ok(Vec::new());
                }
                copies_in_turn(ctx, features, copies, propagate)?;
                Ok(Vec::new())
            }
            Seeds::Geometry(geometry) => {
                geometry.copy(ctx, copies, propagate)?;
                Ok(Vec::new())
            }
            Seeds::Planes(planes) => {
                for instance in copies {
                    for &plane in planes {
                        let entry = ctx.state().plane_at(plane);
                        let (origin, normal) = (entry.frame.origin(), entry.frame.z());
                        let image = ChosenPlane::free(
                            instance.motion.apply_point(origin),
                            instance.motion.apply_vector(normal),
                        );
                        let copied = PlaneEntry {
                            name: instance.copy.copied(&entry.name),
                            frame: image.frame(false),
                            parallel_to_z: image.parallel_to_z,
                            place: entry.place.map(|place| PlanePlace {
                                centre: image.foot(instance.motion.apply_point(place.centre)),
                                reach: place.reach,
                            }),
                        };
                        ctx.state_mut().push_plane(copied);
                    }
                }
                Ok(Vec::new())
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
        let tools: Vec<Tool> = copies.iter().map(|&body| Tool::of_copy(world, body)).collect();
        operation.apply(ctx, scope, &tools)
    }
}

/// One copy a pattern or a mirror makes of its seed: the index of its instance, the copy that names what it makes, its
/// motion, and the numbers of the seed it varies.
///
/// Invariant: `motion` is a rigid motion or a reflection; `values` are numbers of the seed features or of the sketches
/// they use ([`seed_value`]), empty for a mirror and with Geometry pattern. Established by the pattern or the mirror
/// that places its instances.
///
/// # Cost
/// The copy (16 bytes), the motion (96 bytes) and a value per varied number.
#[derive(Clone, Debug)]
pub(crate) struct InstanceCopy {
    /// The index of the instance of a pattern; none for the image of a mirror.
    pub(crate) index: Option<(u32, u32)>,
    /// The copy, which names what it makes.
    pub(crate) copy: CopyOf,
    /// The motion that moves the seed to the copy.
    pub(crate) motion: Transform,
    /// The numbers of the seed in this copy.
    pub(crate) values: Vec<SeedValue>,
}

impl InstanceCopy {
    /// The failure of the pattern or the mirror where `feature`, a seed feature or a sketch it uses, fails with `error`
    /// in this copy: [`FeatureError::Instance`] with the index of the copy.
    pub(crate) fn failed(&self, feature: Name, error: FeatureError) -> FeatureError {
        FeatureError::Instance {
            index: self.index,
            feature,
            error: Box::new(error),
        }
    }
}

/// The copies `copies` of the seed features `features` made in the state of `ctx` one after the other, each on the
/// state the one before left ([`Seeds::copy`]): the general way, which [`copies_at_once`] shortens.
///
/// # Errors
/// [`FeatureError::Instance`] with the index of the copy, the seed feature or sketch that fails in it and its error.
///
/// # Cost
/// Per copy and seed feature its regeneration with the check of the bodies it changed, so for n holes in one body the
/// check of up to n holes n times.
pub(crate) fn copies_in_turn(
    ctx: &mut Regeneration<'_>,
    features: &[&Feature],
    copies: &[InstanceCopy],
    propagate: bool,
) -> Result<(), FeatureError> {
    for instance in copies {
        match copy_features(ctx, features, instance, propagate) {
            Ok(Copied::Made) => {}
            Ok(Copied::WithoutEffect(feature)) => ctx.warn(FeatureWarning::CopyWithoutEffect {
                index: instance.index,
                feature,
            }),
            Err((feature, error)) => return Err(instance.failed(feature, error)),
        }
    }
    Ok(())
}

/// `state` with the sketches of the names `sketches` as the copy `instance` sees them: solved with the dimensions it
/// varies and moved by its motion.
///
/// # Preconditions
/// `state` has the sketches, none of them on Faces.
///
/// # Errors
/// The first sketch that does not solve with the values of the copy, with its error.
///
/// # Cost
/// A clone of the state and of every sketch, and a solve of each sketch of which the copy varies a dimension.
pub(crate) fn placed_for_copy(
    state: &State,
    sketches: &[Name],
    instance: &InstanceCopy,
) -> Result<State, (Name, FeatureError)> {
    let mut state = state.clone();
    for sketch in sketches {
        let dimensions: Vec<(Name, f64)> = instance
            .values
            .iter()
            .filter(|(feature, _, _)| feature == sketch)
            .filter_map(|(_, number, value)| match number {
                VariedNumber::Dimension(dimension) => Some((dimension.clone(), *value)),
                VariedNumber::Parameter(_) => None,
            })
            .collect();
        if !dimensions.is_empty() {
            state
                .solve_sketch_with(sketch, &dimensions)
                .map_err(|error| (sketch.clone(), FeatureError::Sketch(error)))?;
        }
        state.move_sketch(sketch, &instance.motion);
    }
    Ok(state)
}

/// The seed feature `seed` with the numbers the copy `instance` varies.
///
/// # Cost
/// A clone of the feature, one more per number.
pub(crate) fn with_values(seed: &Feature, instance: &InstanceCopy) -> Feature {
    let mut feature = seed.clone();
    for (_, number, value) in instance.values.iter().filter(|(name, _, _)| name == seed.name()) {
        if let VariedNumber::Parameter(parameter) = number {
            // The values of an instance are of real numbers its seed features have ([`seed_value`]).
            feature = feature.with_number(*parameter, Number::Real(*value));
        }
    }
    feature
}

/// The seed features `features` regenerated as the copy `instance` ([`Seeds::copy`]).
///
/// # Errors
/// The seed feature or the sketch that failed with its error, unless the error is that the feature has no effect.
fn copy_features(
    ctx: &mut Regeneration<'_>,
    features: &[&Feature],
    instance: &InstanceCopy,
    propagate: bool,
) -> Result<Copied, (Name, FeatureError)> {
    let names: Vec<Name> = features.iter().map(|f| f.name().clone()).collect();
    let sketches = used_sketches(ctx.state(), features);
    let threads = ctx.state().thread_count();
    let warnings = ctx.state().warnings().to_vec();
    let mut state = placed_for_copy(ctx.state(), &sketches, instance)?;
    let creator = |feature: &Feature| Creator::copying(feature.name().clone(), instance.copy.clone());
    for (k, seed) in features.iter().enumerate() {
        let feature = with_values(seed, instance);
        let mapped = |name: &Name| instance.copy.mapped(name, &names[..k]);
        state = match regenerated_copy(ctx, &feature, &state, creator(seed), mapped, &instance.motion) {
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
    Ok(Copied::Made)
}

/// The seed feature `seed` as a copy moved by `motion` (a rigid motion or a reflection) has it, to regenerate in
/// `state`: every reference whose name `mapped` changes names the copy of its object instead (rule 2 of the module), the
/// feature is taken into the mirror image under a reflection ([`Feature::reflect`]) and what it holds in space is
/// carried ([`Feature::carry`]).
///
/// # Cost
/// A clone of the feature.
pub(crate) fn copied_feature(
    seed: &Feature,
    state: &State,
    mapped: impl Fn(&Name) -> Name,
    motion: &Transform,
) -> Feature {
    let mut feature = seed.with_references_mapped(mapped);
    if motion.is_mirror() {
        feature.reflect(state);
    }
    feature.carry(motion);
    feature
}

/// The seed feature `seed` regenerated in `state` as a copy moved by `motion` (a rigid motion or a reflection), by the
/// rule of this module: the feature of the copy ([`copied_feature`]) regenerates in a context of the feature of `ctx`
/// that names what it creates with `creator`, and finishes as every feature does (naming, check).
///
/// # Returns
/// The state after the copy, with only the warnings of the copy.
///
/// # Preconditions
/// The sketches `seed` uses are moved in `state` by `motion` (rule 1).
///
/// # Errors
/// The error of the feature in the copy, and of the check of its result.
///
/// # Cost
/// A clone of the feature, its regeneration and its end.
pub(crate) fn regenerated_copy(
    ctx: &Regeneration<'_>,
    seed: &Feature,
    state: &State,
    creator: Creator,
    mapped: impl Fn(&Name) -> Name,
    motion: &Transform,
) -> Result<State, FeatureError> {
    let feature = copied_feature(seed, state, mapped, motion);
    let mut nested = ctx.copying(&feature, state, creator);
    feature.regenerate(&mut nested)?;
    nested.finish()?;
    Ok(nested.into_parts().state)
}

/// Whether `error` says that a feature has no effect: its tools and the bodies of its scope do not meet (an addition
/// that touches nothing, a removal or an intersection that shares no volume, a trim whose tools cut no body it trims,
/// sheets that do not divide each other).
fn without_effect(error: &FeatureError) -> bool {
    matches!(
        error,
        FeatureError::Parameter(
            ParameterError::NoContact(_)
                | ParameterError::NothingRemoved
                | ParameterError::NoOverlap(_)
                | ParameterError::NothingTrimmed(_)
                | ParameterError::NothingDivided(_)
                | ParameterError::NothingEnclosed(_)
        )
    )
}

/// What a copy of seed features made ([`copy_features`]).
enum Copied {
    /// The copy is made.
    Made,
    /// The copy is not made: this seed feature has no effect there.
    WithoutEffect(Name),
}

/// The box of the faces of the bodies of `state` that the features `owners` created: those whose owning feature is
/// one of them ([`Name::owning_feature`]), empty if there is none.
///
/// # Cost
/// O(faces of the part · owners), plus a box per such face.
fn faces_box(state: &State, owners: &[Name]) -> Box3 {
    let world = state.world();
    let mut bounds = Box3::empty();
    for &body in state.bodies() {
        for face in world.body(body).faces() {
            if face
                .name()
                .owning_feature()
                .is_some_and(|owner| owners.contains(&owner))
            {
                let face_box = state
                    .box_of(Located::Face(face.id()), &Transform::IDENTITY)
                    .expect("a face of the topology has a box");
                bounds = bounds.union(&face_box);
            }
        }
    }
    bounds
}
