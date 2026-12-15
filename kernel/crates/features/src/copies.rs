//! Copies under a motion, named after their originals: the images of a mirror, the instances of a pattern and the
//! copies of a transform. Copying, moving and naming a copy happen here and nowhere else: the name of a copy
//! ([`CopyOf`]) and of a copy of a copy ([`Chain`]), the copy of a body ([`image`]) with its cosmetic threads
//! ([`copy_threads`]), the copy of a tool a seed feature built in its own input ([`copied_tool`]), and the name a
//! feature gives what it creates, which for a feature regenerated as a copy is the name of the copy ([`Creator`]).

use std::sync::Arc;

use pm_naming::{Name, NameBody, Token};
use pm_numerics::{Transform, Vec3};
use pm_topology::{BodyId, FaceId, ImageError, World};

use crate::index::{IndexChange, IndexEntry};
use crate::regeneration::Regeneration;
use crate::state::State;
use crate::thread::ThreadEntry;

/// The image of `body` under `motion` as a new body of the state of `ctx`, named after its original: the body and
/// every face `Copy(original)` of the running feature (as it names what it creates, [`Creator::created`]), with
/// `instance` as a second source where the feature makes several copies of one original (the instance of a pattern,
/// e.g. Linear Pattern 1 / Instance 2 / Instance 1); an edge or a vertex `Copy` of its original likewise if a feature
/// prescribed that name ([`Name::is_implicit`] false), unnamed otherwise, for the naming at the end of the feature,
/// which forms its name from the faces around. So an image of a mirror has the face `Mirror 1 · Copy(f)` for the face
/// `f` of its original, and the instance (2, 1) of a pattern has
/// `Linear Pattern 1 · Copy(f, Linear Pattern 1 / Instance 2 / Instance 1)`.
///
/// The copy takes over the names of its original ([`pm_topology::World::copy_body`]), so the name of the original of
/// every object is read at its copy; nothing has to match the objects of the two bodies.
///
/// # Preconditions
/// `body` is a body of the state of `ctx`; `motion` is a rigid motion or a reflection.
///
/// # Cost
/// A copy of the body and an image of its geometry, O(objects of the body) plus O(faces of the world) to find them.
pub(crate) fn image(
    ctx: &mut Regeneration<'_>,
    body: BodyId,
    motion: &Transform,
    instance: Option<&Name>,
) -> Result<BodyId, ImageError> {
    let creator = ctx.creator().clone();
    let copy_of = |original: &Name| {
        let sources = std::iter::once(original).chain(instance).cloned().collect();
        creator.created(Token::Copy, sources)
    };
    let world = ctx.state_mut().world_mut();
    let image = world.copy_body(body);
    world.transform_body(image, motion)?;
    name_copy(world, image, copy_of);
    Ok(image)
}

/// The copy in `world` of the tool `body` that a seed feature built in `source`, the state of its own input in which
/// it built its tools ([`Regeneration::of_earlier`]), moved by the motion of `chain` and named by its copies as
/// [`image`] names a copy: the body and every face [`Chain::copied`] of its original, an edge or a vertex likewise
/// where a feature prescribed its name, unnamed otherwise.
///
/// # Preconditions
/// `body` is a body of `source`; the motion of `chain` is a rigid motion or a reflection, under which every body has
/// its image.
///
/// # Cost
/// A copy of the body and an image of its geometry, O(objects of the body) plus O(faces of the world) to find them.
pub(crate) fn copied_tool(world: &mut World, source: &State, body: BodyId, chain: &Chain) -> BodyId {
    let copy = world.copy_body_from(source.world(), body).body;
    world
        .transform_body(copy, &chain.motion())
        .expect("a rigid motion or a reflection has an image of every body");
    name_copy(world, copy, |original| chain.copied(original));
    copy
}

/// Names `body` of `world`, a copy just made, after its original by `copy_of`: the body, every face and the sides of
/// blends its lanes record take the name `copy_of` gives the name of their original; an edge or a vertex likewise if a
/// feature prescribed its name ([`Name::is_implicit`] false), and is unnamed otherwise, for the naming at the end of
/// the feature, which forms its name from the faces around.
///
/// # Cost
/// A name per object of the body, plus O(faces of the world) to find the faces.
fn name_copy(world: &mut World, body: BodyId, copy_of: impl Fn(&Name) -> Name) {
    let name = copy_of(world.body(body).name());
    world.body_mut(body).set_name(name);
    let faces: Vec<FaceId> = world.body(body).faces().map(|f| f.id()).collect();
    let (edges, vertices) = world.edges_and_vertices(&faces);
    for &face in &faces {
        let name = copy_of(world.face(face).name());
        world.face_mut(face).set_name(name);
    }
    world.rename_blend_edges(&faces, |old| Some(copy_of(old)));
    // A name that follows from the faces around is formed again from their new names; a prescribed one is carried
    // over.
    let prescribed = |original: Option<&Name>| original.filter(|n| !n.is_implicit()).map(&copy_of);
    for edge in edges {
        match prescribed(world.edge(edge).name()) {
            Some(name) => world.edge_mut(edge).set_name(name),
            None => world.edge_mut(edge).clear_name(),
        }
    }
    for vertex in vertices {
        match prescribed(world.vertex(vertex).name()) {
            Some(name) => world.vertex_mut(vertex).set_name(name),
            None => world.vertex_mut(vertex).clear_name(),
        }
    }
}

/// The copies a copy is made by, innermost first, each with its motion and the seed features of the feature that makes
/// it (the features whose objects it replaces by their copies): one copy for a seed feature regenerated in an instance
/// of a pattern, several for a copy of a copy, which a Geometry pattern makes of the seeds of a pattern among its
/// seeds. A copy made by the instance J of Q and then by the instance I of P is moved by M_Q(J), then by M_P(I), and the
/// object x is named `P · Copy(Q · Copy(x, J), I)` in it.
///
/// Invariant: none beyond its levels.
///
/// # Cost
/// Per level a copy (16 bytes), a motion (96 bytes) and a shared list of names.
#[derive(Clone, Debug, Default)]
pub(crate) struct Chain {
    levels: Vec<(CopyOf, Transform, Arc<[Name]>)>,
}

impl Chain {
    /// This chain followed by the copy `copy`, moved by `motion`, made by a feature whose seed features are `seeds`.
    pub(crate) fn then(&self, copy: CopyOf, motion: Transform, seeds: Arc<[Name]>) -> Chain {
        let mut levels = self.levels.clone();
        levels.push((copy, motion, seeds));
        Chain { levels }
    }

    /// `original` naming as this copy: what it names copied by every level in turn ([`Creator::copied`]), e.g. the
    /// creator of a seed feature regenerated as the copy, or of a cosmetic thread copied with the tools of a hole.
    pub(crate) fn creator(&self, original: &Creator) -> Creator {
        self.levels
            .iter()
            .fold(original.clone(), |creator, (copy, _, _)| creator.copied(copy.clone()))
    }

    /// Whether two chains are made by the same copies, in the same order.
    pub(crate) fn same_copies(&self, other: &Chain) -> bool {
        self.levels.len() == other.levels.len() && self.levels.iter().zip(&other.levels).all(|(a, b)| a.0 == b.0)
    }

    /// The motion of the copy: the motion of every level in turn, the innermost first; the identity for no level.
    pub(crate) fn motion(&self) -> Transform {
        self.levels
            .iter()
            .fold(Transform::IDENTITY, |motion, (_, next, _)| motion.then(next))
    }

    /// The name of the copy of the object named `original`: copied by every level in turn ([`CopyOf::copied`]).
    pub(crate) fn copied(&self, original: &Name) -> Name {
        self.levels
            .iter()
            .fold(original.clone(), |name, (copy, _, _)| copy.copied(&name))
    }

    /// `name` with every object of a seed feature replaced by its copy, level by level ([`CopyOf::mapped`] with the
    /// seed features of each level): what a reference of a seed feature regenerated as this copy names.
    pub(crate) fn mapped(&self, name: &Name) -> Name {
        self.levels
            .iter()
            .fold(name.clone(), |name, (copy, _, seeds)| copy.mapped(&name, seeds))
    }
}

/// Copies the cosmetic threads that lie on `bodies` in `state` as the copy `copy` moved by `motion` makes them: per
/// thread with a face on one of the bodies a thread of the copied creator ([`crate::Creator::copied`], which names the faces as
/// [`image`] names the copies of the faces) with every placement moved. Before the copies of the bodies are made, so
/// that the faces are those of the originals.
///
/// # Cost
/// Per thread its faces in `state` ([`ThreadEntry::faces`]).
pub(crate) fn copy_threads(state: &mut State, bodies: &[BodyId], motion: &Transform, copy: &CopyOf) {
    let world = state.world();
    let on_bodies: Vec<ThreadEntry> = state
        .threads()
        .filter(|entry| {
            entry
                .faces(state)
                .iter()
                .any(|&face| bodies.contains(&world.face(face).body().id()))
        })
        .map(|entry| entry.copied(entry.creator.copied(copy.clone()), motion))
        .collect();
    for entry in on_bodies {
        state.push_thread(entry);
    }
}

impl State {
    /// The mirror image of the bodies of this state in the plane x = 0 as a state of its own, on a new family of IDs:
    /// per body its image under the reflection x ↦ −x ([`pm_topology::World::transform_body`], which keeps the
    /// parametrization of every surface and turns the faces to keep the material inside), and nothing else of this
    /// state (no sketch, plane, point, curve or thread). Every object of an image is named after its original as the
    /// copy `copy` names
    /// it ([`CopyOf::copied`]), the body, the faces, the edges and the vertices alike: the names of the originals are
    /// unique, so are those of their copies, and no naming has to run. E.g. the opposite-hand definition of an
    /// assembly, whose objects are found by the names of the original under its creator.
    ///
    /// # Parameters
    /// - `copy`: the copy the images are, whose owner names them.
    ///
    /// # Returns
    /// The state of the images, the bodies in the order of this state.
    ///
    /// # Preconditions
    /// The state is the state after a feature: every edge and vertex has a name.
    ///
    /// # Errors
    /// The [`ImageError`] of an image the reflection does not have, in the world of the result.
    ///
    /// # Cost
    /// A copy of every body and its image, O(objects of the bodies); a node per name of the copies.
    ///
    /// # Examples
    /// ```
    /// use pm_features::{CopyOf, State};
    /// use pm_naming::{Name, Token};
    ///
    /// let copy = CopyOf { owner: Name::numbered(None, Token::MirroredDefinition, 1), instance: None };
    /// let image = State::empty().mirror_image(&copy).expect("nothing to mirror");
    /// assert!(image.bodies().is_empty());
    /// ```
    pub fn mirror_image(&self, copy: &CopyOf) -> Result<State, ImageError> {
        let reflection = Transform::from_reflection(Vec3::ZERO, Vec3::X);
        let mut image = State::empty();
        let mut bodies = Vec::with_capacity(self.bodies().len());
        for &body in self.bodies() {
            let world = image.world_mut();
            let copied = world.copy_body_from(self.world(), body);
            world.transform_body(copied.body, &reflection)?;
            let name = copy.copied(world.body(copied.body).name());
            world.body_mut(copied.body).set_name(name);
            let faces: Vec<FaceId> = copied.faces.iter().map(|&(_, face)| face).collect();
            let (edges, vertices) = world.edges_and_vertices(&faces);
            let named = |name: Option<&Name>| {
                copy.copied(name.expect("every edge and vertex of the state after a feature has a name"))
            };
            let mut entries = Vec::with_capacity(faces.len() + edges.len() + vertices.len());
            for &face in &faces {
                let name = copy.copied(world.face(face).name());
                world.face_mut(face).set_name(name.clone());
                entries.push((name, IndexEntry::Face(face)));
            }
            world.rename_blend_edges(&faces, |old| Some(copy.copied(old)));
            for edge in edges {
                let name = named(world.edge(edge).name());
                world.edge_mut(edge).set_name(name.clone());
                entries.push((name, IndexEntry::Edge(edge)));
            }
            for vertex in vertices {
                let name = named(world.vertex(vertex).name());
                world.vertex_mut(vertex).set_name(name.clone());
                entries.push((name, IndexEntry::Vertex(vertex)));
            }
            let changes: Vec<IndexChange> = entries
                .into_iter()
                .map(|(name, entry)| IndexChange {
                    entry,
                    before: None,
                    after: Some(name),
                })
                .collect();
            image.index_mut().update(&changes);
            bodies.push(copied.body);
        }
        image.set_bodies(bodies);
        Ok(image)
    }
}

/// One copy made by a feature: the feature that makes it (a mirror, a pattern or a transform) and, where the feature
/// makes several copies of one original, the instance (e.g. Linear Pattern 1 / Instance 2 / Instance 1).
///
/// The copy of an object named x is named `owner · Copy(x, instance)` ([`CopyOf::copied`]). Mapping names between an
/// original and its copy happens here and nowhere else.
///
/// # Cost
/// Two shared names, 16 bytes.
#[derive(Clone, Debug, PartialEq)]
pub struct CopyOf {
    /// The feature that makes the copy.
    pub owner: Name,
    /// The instance, if the owner makes several copies of one original.
    pub instance: Option<Name>,
}

impl CopyOf {
    /// The name of the copy of the object named `original`: `owner · Copy(original, instance)`.
    ///
    /// # Examples
    /// ```
    /// use pm_features::CopyOf;
    /// use pm_naming::{Name, Token};
    ///
    /// let mirror = Name::numbered(None, Token::Mirror, 1);
    /// let face = Name::created(Name::numbered(None, Token::Extrude, 1), Token::End, vec![]);
    /// let copy = CopyOf { owner: mirror.clone(), instance: None };
    /// assert_eq!(copy.copied(&face), Name::created(mirror, Token::Copy, vec![face]));
    /// ```
    pub fn copied(&self, original: &Name) -> Name {
        let sources = std::iter::once(original).chain(&self.instance).cloned().collect();
        Name::created(self.owner.clone(), Token::Copy, sources)
    }

    /// The original of a name of this copy: `x` for `owner · Copy(x, instance)`; none for any other name.
    pub fn original_of(&self, name: &Name) -> Option<Name> {
        let NameBody::Created {
            creator,
            role: Token::Copy,
            sources,
        } = name.body()
        else {
            return None;
        };
        if creator != &self.owner {
            return None;
        }
        match (&self.instance, sources.as_slice()) {
            (None, [original]) => Some(original.clone()),
            (Some(instance), [a, b]) if a == instance => Some(b.clone()),
            (Some(instance), [a, b]) if b == instance => Some(a.clone()),
            _ => None,
        }
    }

    /// The copy a name of a copy belongs to and its original: for `owner · Copy(x)` the copy without an instance and x,
    /// for `owner · Copy(x, instance)` with the instance (the source that is an instance of a pattern) and x; none for
    /// any other name.
    ///
    /// # Examples
    /// ```
    /// use pm_features::{CopyOf, PatternFeature};
    /// use pm_naming::{Name, Token};
    ///
    /// let pattern = Name::numbered(None, Token::LinearPattern, 1);
    /// let copy = CopyOf { owner: pattern.clone(), instance: Some(PatternFeature::instance_name(&pattern, (2, 1))) };
    /// let face = Name::created(Name::numbered(None, Token::Extrude, 1), Token::End, vec![]);
    /// assert_eq!(CopyOf::of_name(&copy.copied(&face)), Some((copy, face.clone())));
    /// assert_eq!(CopyOf::of_name(&face), None);
    /// ```
    pub fn of_name(name: &Name) -> Option<(CopyOf, Name)> {
        let NameBody::Created {
            creator,
            role: Token::Copy,
            sources,
        } = name.body()
        else {
            return None;
        };
        let is_instance = |n: &Name| {
            matches!(
                n.body(),
                NameBody::Numbered {
                    kind: Token::Instance,
                    ..
                }
            )
        };
        let (instance, original) = match sources.as_slice() {
            [original] => (None, original),
            [a, b] if is_instance(a) => (Some(a.clone()), b),
            [a, b] if is_instance(b) => (Some(b.clone()), a),
            _ => return None,
        };
        let copy = CopyOf {
            owner: creator.clone(),
            instance,
        };
        Some((copy, original.clone()))
    }

    /// `name` with every object of the features `seeds` replaced by its copy ([`CopyOf::copied`]), the rest of the
    /// name as it is ([`Name::substituted`]): an object a seed feature created (its owning feature one of `seeds`)
    /// becomes its copy, an edge between such faces the edge between their copies. What a reference of a later seed
    /// feature names in the original names its copy.
    ///
    /// # Cost
    /// O(nodes of the name), O(seeds) per node.
    pub fn mapped(&self, name: &Name, seeds: &[Name]) -> Name {
        name.substituted(&mut |n| {
            let created = matches!(n.body(), NameBody::Created { .. });
            let seeded = n.owning_feature().is_some_and(|f| seeds.contains(&f));
            (created && seeded).then(|| self.copied(n))
        })
    }

    /// `name` with every name of this copy taken back to its original ([`CopyOf::original_of`]), the rest as it is:
    /// the inverse of [`CopyOf::mapped`] on what it maps.
    ///
    /// # Cost
    /// O(nodes of the name).
    pub fn unmapped(&self, name: &Name) -> Name {
        name.substituted(&mut |n| self.original_of(n))
    }
}

/// How a feature names what it creates: as itself, `feature · role(sources)`, or, regenerating as a copy made by
/// another feature (an instance of a pattern, the image of a mirror), as the copy of the name it would give in the
/// original: `owner · Copy(feature · role(sources'), instance)`, where sources' are the sources taken back to their
/// originals ([`CopyOf::unmapped`]). So the copy of an object is named after the object, also where it was made from
/// copies of other objects (a fillet of an instance on the edge of the instance). A copy of a copy (the cosmetic thread
/// of a hole on a body a pattern copies) is named by the copies in turn, the first innermost.
///
/// Invariant: none beyond its parts. Established by [`Creator::of`], [`Creator::copying`] and [`Creator::copied`].
///
/// # Cost
/// The feature and 16 bytes per copy.
#[derive(Clone, Debug, PartialEq)]
pub struct Creator {
    feature: Name,
    copies: Vec<CopyOf>,
}

impl Creator {
    /// The creator of `feature` naming as itself.
    pub fn of(feature: Name) -> Creator {
        Creator {
            feature,
            copies: Vec::new(),
        }
    }

    /// The creator of `feature` regenerating as the copy `copy`.
    pub fn copying(feature: Name, copy: CopyOf) -> Creator {
        Creator {
            feature,
            copies: vec![copy],
        }
    }

    /// This creator with what it names copied once more by `copy`: the names of the copy of what it named.
    ///
    /// # Examples
    /// ```
    /// use pm_features::{CopyOf, Creator};
    /// use pm_naming::{Name, Token};
    ///
    /// let hole = Name::numbered(None, Token::Hole, 1);
    /// let mirror = CopyOf { owner: Name::numbered(None, Token::Mirror, 1), instance: None };
    /// let bore = Creator::of(hole.clone()).created(Token::Bore, vec![]);
    /// assert_eq!(Creator::of(hole).copied(mirror.clone()).created(Token::Bore, vec![]), mirror.copied(&bore));
    /// ```
    pub fn copied(&self, copy: CopyOf) -> Creator {
        let mut copies = self.copies.clone();
        copies.push(copy);
        Creator {
            feature: self.feature.clone(),
            copies,
        }
    }

    /// The name of the feature as this creator acts: the feature itself, or for a copy the copy of the feature,
    /// `owner · Copy(feature, instance)` per copy, the first innermost. A group of same-named objects that arises in a
    /// copy arises in the copy, and its links name it so ([`pm_naming::Link`]): a copy that splits an object the seed
    /// or another copy split as well gives other names than they did.
    ///
    /// # Examples
    /// ```
    /// use pm_features::{CopyOf, Creator, PatternFeature};
    /// use pm_naming::{Name, Token};
    ///
    /// let trim = Name::numbered(None, Token::TrimSurface, 1);
    /// let pattern = Name::numbered(None, Token::LinearPattern, 1);
    /// let copy = CopyOf { owner: pattern.clone(), instance: Some(PatternFeature::instance_name(&pattern, (2, 1))) };
    /// assert_eq!(Creator::of(trim.clone()).acting(), trim);
    /// assert_eq!(Creator::copying(trim.clone(), copy.clone()).acting(), copy.copied(&trim));
    /// ```
    pub fn acting(&self) -> Name {
        self.copies.iter().fold(self.feature.clone(), |n, copy| copy.copied(&n))
    }

    /// The feature that owns what this creator names: the feature itself, or for a copy the feature that makes the
    /// outermost copy (a pattern or a mirror).
    pub fn owner(&self) -> &Name {
        self.copies.last().map_or(&self.feature, |copy| &copy.owner)
    }

    /// Whether `name` is a name this creator gives in the role `role`, from any sources ([`Creator::created`]).
    ///
    /// # Examples
    /// ```
    /// use pm_features::{CopyOf, Creator};
    /// use pm_naming::{Name, Token};
    ///
    /// let hole = Name::numbered(None, Token::Hole, 1);
    /// let mirror = CopyOf { owner: Name::numbered(None, Token::Mirror, 1), instance: None };
    /// let copying = Creator::copying(hole.clone(), mirror);
    /// let bore = copying.created(Token::Bore, vec![]);
    /// assert!(copying.made(&bore, Token::Bore) && !copying.made(&bore, Token::Shoulder));
    /// assert!(!Creator::of(hole).made(&bore, Token::Bore), "the bore of the image is not the bore of the hole");
    /// ```
    pub fn made(&self, name: &Name, role: Token) -> bool {
        let original = self
            .copies
            .iter()
            .rev()
            .try_fold(name.clone(), |n, copy| copy.original_of(&n));
        original.is_some_and(|n| {
            matches!(n.body(), NameBody::Created { creator, role: r, .. } if *creator == self.feature && *r == role)
        })
    }

    /// The name of an object created in the role `role` from `sources`.
    ///
    /// # Examples
    /// ```
    /// use pm_features::{CopyOf, Creator};
    /// use pm_naming::{Name, Token};
    ///
    /// let extrude = Name::numbered(None, Token::Extrude, 1);
    /// let pattern = Name::numbered(None, Token::LinearPattern, 1);
    /// let instance = Name::numbered(Some(pattern.clone()), Token::Instance, 2);
    /// let copy = CopyOf { owner: pattern, instance: Some(instance) };
    /// let end = Name::created(extrude.clone(), Token::End, vec![]);
    /// assert_eq!(Creator::of(extrude.clone()).created(Token::End, vec![]), end);
    /// assert_eq!(Creator::copying(extrude, copy.clone()).created(Token::End, vec![]), copy.copied(&end));
    /// ```
    pub fn created(&self, role: Token, sources: Vec<Name>) -> Name {
        let sources = sources
            .iter()
            .map(|s| self.copies.iter().rev().fold(s.clone(), |n, copy| copy.unmapped(&n)))
            .collect();
        let original = Name::created(self.feature.clone(), role, sources);
        self.copies.iter().fold(original, |n, copy| copy.copied(&n))
    }

    /// The name of an object created in the role `role` from each of several choices of sources at once: the name
    /// [`Creator::created`] gives for each choice, merged where there is more than one ([`Name::merged_or_single`]).
    /// An object made of a place that lies on several sources (a stretch several entities share is a piece of each) is
    /// named after every choice of one source per place ([`Name::one_of_each`]): the side face of an edge on the
    /// entities a and b swept along the segment q of a path is `Merged(Side(a, q), Side(b, q))`, of an edge on a alone
    /// `Side(a, q)`.
    ///
    /// # Examples
    /// ```
    /// use pm_features::Creator;
    /// use pm_naming::{Name, Token};
    ///
    /// let extrude = Creator::of(Name::numbered(None, Token::Extrude, 1));
    /// let [a, b] = [1, 2].map(|k| Name::numbered(None, Token::Line, k));
    /// let side = extrude.created_for_each(Token::Side, Name::one_of_each(&[&[a.clone(), b.clone()]]));
    /// let parts = vec![extrude.created(Token::Side, vec![a.clone()]), extrude.created(Token::Side, vec![b])];
    /// assert_eq!(side, Name::merged(parts));
    /// let one = extrude.created_for_each(Token::Side, Name::one_of_each(&[&[a.clone()]]));
    /// assert_eq!(one, extrude.created(Token::Side, vec![a]));
    /// ```
    ///
    /// # Preconditions
    /// There is at least one choice.
    ///
    /// # Cost
    /// One name per choice.
    pub fn created_for_each(&self, role: Token, mut choices: Vec<Vec<Name>>) -> Name {
        assert!(!choices.is_empty(), "a created name has at least one choice of sources");
        if choices.len() == 1 {
            return self.created(role, choices.remove(0));
        }
        Name::merged_or_single(choices.into_iter().map(|sources| self.created(role, sources)).collect())
    }
}
