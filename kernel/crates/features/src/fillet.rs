//! The fillet feature: rounds edges of one or more bodies with a constant radius per set. The operation is the blend;
//! the feature collects the edges, splits them by body and gives the names.

use std::cmp::Ordering;
use std::collections::BTreeMap;
use std::sync::Arc;

use pm_geometry::{BlendSection, CurveEval, Law};
use pm_naming::{EntityKind, Name, Reference, Token};
use pm_numerics::{ANGULAR_RESOLUTION, Vec3, compare_exact};
use pm_operations::prelude::*;
use pm_operations::{
    BlendCell, BlendChainSpec, BlendError, BlendOptions, BlendUnsupported, ExtendTarget, OlderRounds, OverflowPolicy,
    SewPartner,
};
use pm_oriented_geometry::prelude::*;
use pm_topology::{BodyId, EdgeId, World};

use crate::error::{FeatureError, OperationError, OperationFailure, OperationKind, ParameterError};
use crate::feature::FeatureHeader;
use crate::parameter::{FeatureParameter, ParameterGeometry, ParameterLocation};
use crate::reference::{Located, Need, ReferenceError};
use crate::regeneration::Regeneration;

/// A set of edges rounded with one radius.
///
/// Invariant: none beyond its fields; the radius is checked when the feature regenerates.
#[derive(Clone, Debug, PartialEq)]
pub struct FilletSet {
    /// Edges, or faces whose edges are rounded; each resolved with [`Need::Many`].
    pub targets: Vec<Reference>,
    /// The radius, greater than 0.
    pub radius: f64,
}

/// What a fillet does where a round overflows an edge of its support, e.g. the round of the foot of a boss
/// standing nearer to the rim of the block than the radius, whose contact curve on the top runs past that rim, or the
/// round of the rim of a wall lower than the radius, whose contact line on the wall would lie below its foot.
///
/// Supplement to the fillet of the architecture, whose overflow stays on the defaults of the blend: the user chooses
/// between those defaults and one resolution for every overflowed edge, the choices systems on the market offer (e.g.
/// Default, Keep edge and Keep surface). Rejected: a flag, as the choice names resolutions, neither of them the absence
/// of the other; the whole policy of the blend, whose combinations the user has no words for; a flag that keeps every
/// overflowed edge beside a choice between the defaults and the notch, which named the cliff edge twice.
///
/// Decision: the defaults of the blend stay the default of the fillet, and keeping the edge is a choice of its own,
/// not the default. Keeping every overflowed edge by default changed the result of 21 of the 297 part tests, rounds
/// over edges of the same convexity that the defaults notch (the lids of blocks rounded as hip roofs, rounds wider
/// than the face beside them), and failed on several of them; the programs of the library leave the overflow to the
/// defaults of their system unless they ask to keep the edges. Where the overflowed edge has the opposite convexity
/// in the middle of its chain both choices keep the edge, as systems on the market do by default and keeping the edge
/// (measured 2026-11-01 on the round of the foot of a boss beside the rim of a block and the round of the rim of a
/// wall lower than the radius).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Overflow {
    /// The defaults of the blend, by the convexity of the overflowed edge: a cliff edge over one of the opposite
    /// convexity in the middle of the chain, a notch otherwise; the default.
    #[default]
    ByConvexity,
    /// The ball rolls along every overflowed boundary edge, which stays (a cliff edge), whatever its convexity or
    /// earlier G1 status: also along the rim of a hole, from where its contact curve leaves the support to where it
    /// comes back. A smooth rim of an earlier blend remains a constraint and may become a crease.
    ///
    /// Decision: where no such cliff edge can be built the fillet fails with [`BlendError::Overflow`] naming the edge,
    /// and never notches over it: an option that asks to keep an edge and silently removes it builds geometry the user
    /// did not ask for. Rejected: falling back to the defaults of the blend, which made the choice look without effect
    /// (a round over a hole gave the same body with all three choices); a warning beside the fallback, which still
    /// leaves that body in the model.
    KeepEdge,
    /// [`Overflow::KeepEdge`] as far as it can be built, and the notch or the defaults of the blend where not: what a
    /// program from another system means that asks to keep the edges, whose references hold the notch where the edge
    /// cannot stay (library parts 00736335, 00740638). For translated programs only: the user chooses between the other
    /// three, and a part that holds this one shows it without offering it.
    ///
    /// Decision: a choice of its own and not a flag of the translator, as the feature has to rebuild alike from the
    /// file. Rejected: translating to [`Overflow::KeepEdge`], which fails where those references hold a body (20 parts
    /// of 10,000); to [`Overflow::ByConvexity`], which loses the kept edges where they can be built.
    KeepEdgeOrFallback,
    /// The round runs on along the continuation of its support and is cut off by the face behind every overflowed
    /// edge, which grows or shrinks up to it (a notch), e.g. the side of a block that grows up to the round of a boss
    /// standing near its rim.
    KeepSurface,
}

impl Overflow {
    /// The policy of the blend for the choice: its defaults for [`Overflow::ByConvexity`]; the cliff edge over every
    /// overflowed edge ([`OverflowPolicy::keep`]) for [`Overflow::KeepEdge`], and no notch where none can be built; with
    /// the notch for [`Overflow::KeepEdgeOrFallback`];
    /// the notch alone for [`Overflow::KeepSurface`].
    pub fn policy(self) -> OverflowPolicy {
        match self {
            Overflow::ByConvexity => OverflowPolicy::default(),
            Overflow::KeepEdge => OverflowPolicy {
                cliff: true,
                notch: false,
                keep: true,
                keep_before_rounds: false,
            },
            Overflow::KeepEdgeOrFallback => OverflowPolicy {
                cliff: true,
                notch: true,
                keep: true,
                keep_before_rounds: false,
            },
            Overflow::KeepSurface => OverflowPolicy {
                cliff: false,
                notch: true,
                keep: false,
                keep_before_rounds: false,
            },
        }
    }
}

/// Edges rounded with a constant radius per set.
///
/// Invariant: at least one set. Established by [`FilletFeature::new`].
#[derive(Clone, Debug, PartialEq)]
pub struct FilletFeature {
    header: FeatureHeader,
    sets: Vec<FilletSet>,
    propagate: bool,
    overflow: Overflow,
}

impl FilletFeature {
    /// A fillet named `name` (e.g. Fillet 1), not suppressed, with `sets`; with `propagate`, edges that continue a
    /// chosen edge tangentially are rounded with it.
    ///
    /// # Preconditions
    /// At least one set.
    pub fn new(name: Name, sets: Vec<FilletSet>, propagate: bool) -> FilletFeature {
        assert!(!sets.is_empty(), "a fillet has at least one set");
        FilletFeature {
            header: FeatureHeader::new(name),
            sets,
            propagate,
            overflow: Overflow::default(),
        }
    }

    /// The fillet with `overflow` as what it does where a round overflows a sharp edge; [`Overflow::ByConvexity`] by
    /// default.
    #[must_use]
    pub fn with_overflow(mut self, overflow: Overflow) -> FilletFeature {
        self.overflow = overflow;
        self
    }

    /// What the fillet does where a round overflows a sharp edge ([`FilletFeature::with_overflow`]).
    pub fn overflow(&self) -> Overflow {
        self.overflow
    }

    /// The fillet with every set rounded with `radius` and everything else kept (its name, targets, propagation,
    /// overflow and whether it is suppressed), e.g. for a sweep of the radius. Fills a gap: the architecture changes a
    /// radius only by editing the parameters of the feature.
    #[must_use]
    pub fn with_radius(&self, radius: f64) -> FilletFeature {
        let mut changed = self.clone();
        for set in &mut changed.sets {
            set.radius = radius;
        }
        changed
    }

    /// The name and whether the feature is suppressed.
    pub fn header(&self) -> &FeatureHeader {
        &self.header
    }

    /// The header, to suppress the feature or bring it back.
    pub(crate) fn header_mut(&mut self) -> &mut FeatureHeader {
        &mut self.header
    }

    /// The sets.
    pub fn sets(&self) -> &[FilletSet] {
        &self.sets
    }

    /// True if edges that continue a chosen edge tangentially are rounded with it.
    pub fn propagate(&self) -> bool {
        self.propagate
    }

    /// The targets of all sets, set by set.
    pub fn references(&self) -> Vec<&Reference> {
        self.sets.iter().flat_map(|s| &s.targets).collect()
    }

    /// Replaces the reference at `index` (in the order of [`FilletFeature::references`]).
    ///
    /// # Preconditions
    /// `index` is below the number of references.
    pub(crate) fn set_reference(&mut self, index: usize, reference: Reference) {
        let slot = self
            .sets
            .iter_mut()
            .flat_map(|s| &mut s.targets)
            .nth(index)
            .unwrap_or_else(|| panic!("the fillet has no reference at {index}"));
        *slot = reference;
    }

    /// Regenerates the fillet:
    ///
    /// 1. **Radii:** a radius not above 0 in a set is an error.
    /// 2. **Resolving** every reference with [`Need::Many`]: the hits of a reference to an edge are chosen edges
    ///    (explicit), the edges of all loops of the faces of a reference to a face are taken along. Any other kind is
    ///    [`ReferenceError::WrongKind`].
    /// 3. **Merging:** per edge its radius and whether it is explicit in one of the sets; the same edge in two sets
    ///    with different radii is an error, with the same radius it counts once.
    /// 4. **By body:** the body of every edge through one of its faces; bodies and the edges in each by the order of
    ///    their names, so that the order of the chains does not depend on IDs.
    /// 5. **Per body** one blend, a chain per edge with its radius; edges taken along that cannot be rounded (smooth,
    ///    open, slit) are passed over. The overflow of the blend is the policy of [`FilletFeature::overflow`]
    ///    ([`Overflow::policy`]); keeping the edges is a wish, and a blend that fails with them is built again by
    ///    convexity. Measured on the library, whose programs ask to keep the edges: 5 of 10,000 parts build what their
    ///    references hold only so (the ball cannot roll along an edge of the same convexity there, or the sheet with
    ///    it cannot be sewn), and keeping the edges costs nothing where it builds. A face of the blend is named `Blend` after its edge, a corner `Corner` after its
    ///    vertex, both with the names in the world before the blend. Then the new faces are merged with their
    ///    neighbours on one surface ([`Regeneration::merge_blended`]), e.g. the two halves of a full round.
    /// 6. **Effect:** no face from all blends together is an error.
    ///
    /// # Errors
    /// [`ParameterError::LengthNotPositive`] for a radius; [`FeatureError::Reference`] for a target;
    /// [`ParameterError::EdgeInTwoSets`]; [`FeatureError::Operation`] with the error of a blend;
    /// [`ParameterError::NothingToBlend`].
    ///
    /// # Cost
    /// O(lanes of the faces hit + edges hit) to collect, a walk of four handles per edge to its body; the blends.
    pub fn regenerate(&self, ctx: &mut Regeneration<'_>) -> Result<(), FeatureError> {
        let not_positive = |radius: f64| {
            radius.is_nan()
                || compare_exact(
                    radius,
                    0.0,
                    "a radius as the user gave it, checked against the rule of the parameter: a radius of 0 rounds \
                     nothing",
                ) != Ordering::Greater
        };
        if let Some(set) = self.sets.iter().find(|s| not_positive(s.radius)) {
            return Err(FeatureError::Parameter(ParameterError::LengthNotPositive {
                length: set.radius,
            }));
        }
        let edges = self.collect(ctx)?;
        let world = ctx.input().world();
        let mut by_body: BTreeMap<BodyId, Vec<(Name, EdgeId, Chosen)>> = BTreeMap::new();
        for (edge, chosen) in edges {
            let body = world
                .edge(edge)
                .lanes()
                .next()
                .expect("an edge of a body has a lane")
                .face()
                .body()
                .id();
            let name = ctx.input().name_of(Located::Edge(edge));
            by_body.entry(body).or_default().push((name, edge, chosen));
        }
        let mut bodies: Vec<(Name, BodyId)> = by_body.keys().map(|&b| (world.body(b).name().clone(), b)).collect();
        bodies.sort();
        let options = BlendOptions {
            propagate: self.propagate,
            overflow: self.overflow.policy(),
            ..BlendOptions::default()
        };
        let feature = ctx.feature().clone();
        let mut faces = 0;
        for (_, body) in bodies {
            let mut edges = by_body.remove(&body).expect("every body of the list has edges");
            edges.sort_by(|a, b| a.0.cmp(&b.0));
            let chains: Vec<BlendChainSpec> = edges
                .iter()
                .map(|&(_, edge, chosen)| BlendChainSpec {
                    edges: vec![edge],
                    section: Arc::new(BlendSection::Circular(Law::Constant(chosen.radius))),
                    skip_unblendable: !chosen.explicit,
                })
                .collect();
            let name = |world: &World, cell: BlendCell| match cell {
                BlendCell::Blend(e) => world
                    .edge(e)
                    .name()
                    .map(|n| Name::created(feature.clone(), Token::Blend, vec![n.clone()])),
                BlendCell::Corner(v) => world
                    .vertex(v)
                    .name()
                    .map(|n| Name::created(feature.clone(), Token::Corner, vec![n.clone()])),
                BlendCell::End(e, v) => match (world.edge(e).name(), world.vertex(v).name()) {
                    (Some(edge), Some(vertex)) => Some(Name::created(
                        feature.clone(),
                        Token::End,
                        vec![edge.clone(), vertex.clone()],
                    )),
                    _ => None,
                },
            };
            // Keeping every edge is a wish: a blend the sheet cannot build with them overflows by convexity, the
            // defaults of the blend, and where the ball cannot roll along an edge of the opposite convexity either, it
            // runs on along its support and the face behind that edge grows up to it: the round of a block past the
            // foot of a round boss on its side, which grows down to the round. The copy of the world costs nothing, its
            // arenas are shared until written. A failure of all of them is reported as that by convexity, the defaults.
            //
            // Decision: the face grows only where the sewing of both tries found no closed faces, a statement about the
            // edges kept. Any other failure ends the tries: an intersection that did not converge says nothing about
            // the shape, so the ball may well roll along that edge, and the grown face would then be a different body,
            // not the same one built another way: the rim of a washer on a disc whose wall is lower than the radius
            // rolls along the foot of the wall, and growing the disc moves the foot by 0.05. A blend that consumes the
            // body is an answer of its own. Rejected: trying every policy on every failure, which replaces a failure by
            // a wrong body.
            //
            // Decision: an older round is rebuilt around the new one only after all of this failed (the option
            // `older_rounds`): where any overflow closes the body with the rounds as they are, that is the result,
            // and a body that is refused for the first of them must not become another one by a rebuild that comes
            // before the overflow that resolves it. Rejected: the rebuild inside every try, which changed the bodies
            // and doubled the work of rounds the second try closes.
            let result = ctx.operation(OperationKind::Blend, |world| {
                let before = world.clone();
                let plain = BlendOptions {
                    older_rounds: OlderRounds::Keep,
                    ..options.clone()
                };
                let tried = (|| {
                    let result = world.blend(body, &chains, plain.clone(), name);
                    let keeps = matches!(self.overflow, Overflow::KeepEdge | Overflow::KeepEdgeOrFallback);
                    if !keeps || result.is_ok() {
                        return result;
                    }
                    // A ball on an older round of the opposite convexity that does not close: the rim of that round
                    // kept as well, before the fillet fails.
                    if before.body(body).faces().any(|f| f.blend().is_some()) {
                        *world = before.clone();
                        let kept = BlendOptions {
                            overflow: OverflowPolicy {
                                keep_before_rounds: true,
                                ..plain.overflow
                            },
                            ..plain.clone()
                        };
                        let kept = world.blend(body, &chains, kept, name);
                        if kept.is_ok() {
                            return kept;
                        }
                    }
                    if self.overflow == Overflow::KeepEdge {
                        return result;
                    }
                    let with = |world: &mut World, overflow: Overflow| {
                        *world = before.clone();
                        let overflow = overflow.policy();
                        world.blend(
                            body,
                            &chains,
                            BlendOptions {
                                overflow,
                                ..plain.clone()
                            },
                            name,
                        )
                    };
                    let by_convexity = with(world, Overflow::ByConvexity);
                    if by_convexity.is_ok() {
                        return by_convexity;
                    }
                    let unsewn = |r: &Result<_, BlendError>| r.as_ref().err().is_some_and(BlendError::is_unsewn);
                    if !unsewn(&result) || !unsewn(&by_convexity) {
                        return by_convexity;
                    }
                    with(world, Overflow::KeepSurface).or(by_convexity)
                })();
                tried.or_else(|failure| {
                    if !failure.may_reach_an_older_round() {
                        return Err(failure);
                    }
                    *world = before.clone();
                    let rebuild = BlendOptions {
                        older_rounds: OlderRounds::Rebuild,
                        ..options.clone()
                    };
                    world.blend(body, &chains, rebuild, name).map_err(|_| failure)
                })
            });
            let new = result.map_err(|error| blend_failure(ctx.input().world(), error))?.faces;
            faces += new.len();
            ctx.merge_blended(&new);
        }
        if faces == 0 {
            return Err(FeatureError::Parameter(ParameterError::NothingToBlend));
        }
        Ok(())
    }

    /// Where the radii lie in `ctx`'s input ([`crate::Feature::parameter_locations`]): the radius of every set with a
    /// target as [`FeatureParameter::Radius`], on the line from the middle of the edge of the set's first target (the
    /// first hit; for a face the edge of its first lane) along the sum of the normals of its faces there, normalized:
    /// between the faces, away from the material, where the round lies seen from the edge, on a convex edge as on a
    /// concave one. Where the normals of the faces are opposite at the middle (within the angular resolution), the
    /// edge is the blade of a wedge of material without angle and the sum gives no direction; the line then leaves the
    /// blade against the directions into its faces, the limit of the sum of the normals as the wedge closes. The
    /// radius grows as the point moves away from the edge. A set without targets has no location, nor one where both
    /// sums cancel, which no valid body has.
    ///
    /// # Errors
    /// [`FeatureError::Reference`] for the first target of a set.
    ///
    /// # Cost
    /// Per set the resolution of its first target and one evaluation per lane of its edge.
    pub fn parameter_locations(&self, ctx: &mut Regeneration<'_>) -> Result<Vec<ParameterLocation>, FeatureError> {
        let mut locations = Vec::new();
        let mut index = 0;
        for (set, s) in self.sets.iter().enumerate() {
            if let Some(target) = s.targets.first() {
                let hits = resolve_target(ctx, index, target)?;
                if let Some(geometry) = radius_geometry(ctx.input().world(), hits[0]) {
                    locations.push(ParameterLocation {
                        parameter: FeatureParameter::Radius(set),
                        geometry,
                    });
                }
            }
            index += s.targets.len();
        }
        Ok(locations)
    }

    /// Steps 2 and 3: every edge with its radius and whether it was chosen explicitly, ascending by ID.
    ///
    /// # Errors
    /// [`FeatureError::Reference`]; [`ParameterError::EdgeInTwoSets`].
    fn collect(&self, ctx: &mut Regeneration<'_>) -> Result<BTreeMap<EdgeId, Chosen>, FeatureError> {
        let mut edges: BTreeMap<EdgeId, Chosen> = BTreeMap::new();
        let mut index = 0;
        for (set, s) in self.sets.iter().enumerate() {
            for target in &s.targets {
                let hits = resolve_target(ctx, index, target)?;
                index += 1;
                let world = ctx.input().world();
                let mut found: Vec<(EdgeId, bool)> = Vec::new();
                for hit in hits {
                    match hit {
                        Located::Edge(edge) => found.push((edge, true)),
                        Located::Face(face) => found.extend(world.face(face).lanes().map(|l| (l.edge().id(), false))),
                        other => panic!("a reference to an edge or a face hit {other:?}"),
                    }
                }
                for (edge, explicit) in found {
                    let chosen = Chosen {
                        radius: s.radius,
                        explicit,
                        set,
                    };
                    match edges.get_mut(&edge) {
                        None => {
                            edges.insert(edge, chosen);
                        }
                        Some(before)
                            if compare_exact(
                                before.radius,
                                chosen.radius,
                                "radii as the user gave them: an edge in two sets with the same number has one radius",
                            ) == Ordering::Equal =>
                        {
                            before.explicit |= explicit
                        }
                        Some(before) => {
                            return Err(FeatureError::Parameter(ParameterError::EdgeInTwoSets {
                                edge: ctx.input().name_of(Located::Edge(edge)),
                                sets: vec![before.set, set],
                            }));
                        }
                    }
                }
            }
        }
        Ok(edges)
    }
}

/// The hits of `target`, reference number `index` of the fillet, resolved with [`Need::Many`] (step 2 of
/// [`FilletFeature::regenerate`]).
///
/// # Errors
/// [`FeatureError::Reference`] with [`ReferenceError::WrongKind`] for a target that is neither an edge nor a face,
/// otherwise with the error of resolving it.
fn resolve_target(ctx: &mut Regeneration<'_>, index: usize, target: &Reference) -> Result<Vec<Located>, FeatureError> {
    let kind = target.kind();
    if kind != EntityKind::Edge && kind != EntityKind::Face {
        return Err(FeatureError::Reference(index, ReferenceError::WrongKind));
    }
    Ok(ctx.resolve(index, kind, Need::Many)?.hits)
}

/// The line of the radius at the hit of a target, as [`FilletFeature::parameter_locations`] describes it.
fn radius_geometry(world: &World, hit: Located) -> Option<ParameterGeometry> {
    let edge = match hit {
        Located::Edge(edge) => world.edge(edge),
        Located::Face(face) => world.face(face).lanes().next()?.edge(),
        other => panic!("a reference to an edge or a face hit {other:?}"),
    };
    let t = (edge.t0() + edge.t1()) / 2.0;
    let normals = edge.lanes().fold(Vec3::ZERO, |sum, lane| sum + lane.normal(t));
    // The normals of the faces cancel where they meet back to back: the faces fold onto each other at the blade of a
    // wedge without angle. As the wedge closes, the sum of the normals turns towards the tip of the wedge, out of the
    // material along the faces, which is against the directions into both faces.
    let direction = if normals.coincides(Vec3::ZERO, ANGULAR_RESOLUTION) {
        -edge.lanes().fold(Vec3::ZERO, |sum, lane| sum + lane.inward(t))
    } else {
        normals
    };
    // Both sums cancel only where faces with opposite normals continue each other across the edge, which no valid
    // body has: then there is no side to measure the radius on.
    if direction.coincides(Vec3::ZERO, ANGULAR_RESOLUTION) {
        return None;
    }
    Some(ParameterGeometry::linear(edge.point(t), direction.normalized()?, 1.0))
}

/// How an edge was chosen: its radius, whether explicitly, and the first set it came from.
#[derive(Clone, Copy, Debug)]
struct Chosen {
    radius: f64,
    explicit: bool,
    set: usize,
}

/// The failure of a blend as the error of the feature: the IDs it names become the names of the objects in `world`,
/// the world before the blend, where the IDs of the body are those of the error; a parameter on an edge becomes its
/// point.
fn blend_failure(world: &World, error: BlendError) -> FeatureError {
    let cell = |c| match c {
        BlendCell::Blend(e) => world.edge_name(e),
        BlendCell::Corner(v) | BlendCell::End(_, v) => world.vertex_name(v),
    };
    let (objects, position): (Vec<Option<Name>>, Option<Vec3>) = match &error {
        BlendError::LaminarEdge(e)
        | BlendError::SlitEdge(e)
        | BlendError::SmoothEdge(e)
        | BlendError::TooSmall(e)
        | BlendError::Consumed(e)
        | BlendError::ConsumesBody(e)
        | BlendError::SplitsBody(e) => (vec![world.edge_name(*e)], None),
        BlendError::ChainConflict(v) | BlendError::NoCap(v) | BlendError::CornerFailed(v) => {
            (vec![world.vertex_name(*v)], None)
        }
        BlendError::TooBig(e, t) | BlendError::CannotRunOut(e, t) => (
            vec![world.edge_name(*e)],
            world.edges().try_get(*e).map(|_| world.edge(*e).curve().eval(*t)),
        ),
        BlendError::IntersectionFailed(c, partner, why) => {
            let partner = match *partner {
                SewPartner::Face(f) => world.face_name(f),
                SewPartner::Edge(e) => world.edge_name(e),
                SewPartner::Sheet(other) => cell(other),
            };
            (vec![cell(*c), partner], Some(why.near()))
        }
        BlendError::Overflow(e, x) => (vec![world.edge_name(*e), world.edge_name(*x)], None),
        BlendError::CannotExtend(what, _) => (
            vec![match *what {
                ExtendTarget::Face(f) => world.face_name(f),
                ExtendTarget::Edge(e) => world.edge_name(e),
            }],
            None,
        ),
        BlendError::ToleranceExceeded(p, _) => (Vec::new(), Some(*p)),
        BlendError::BelowMinimumSize(a, b) => (vec![world.vertex_name(*a), world.vertex_name(*b)], None),
        BlendError::Unclosed(f) | BlendError::Breakthrough(f) => (vec![world.face_name(*f)], None),
        BlendError::NotManifold(at) => (Vec::new(), at.first().copied()),
        BlendError::Unsupported(reason) => match *reason {
            BlendUnsupported::RunOut(e)
            | BlendUnsupported::Surface(e)
            | BlendUnsupported::Ring(e)
            | BlendUnsupported::Fold(e) => (vec![world.edge_name(e)], None),
            BlendUnsupported::Overflow(e, x) | BlendUnsupported::Support(e, x) => {
                (vec![world.edge_name(e), world.edge_name(x)], None)
            }
            BlendUnsupported::Vertex(v) | BlendUnsupported::Crease(v) => (vec![world.vertex_name(v)], None),
            BlendUnsupported::Strip(f) => (vec![world.face_name(f)], None),
        },
    };
    FeatureError::Operation(OperationFailure {
        operation: OperationKind::Blend,
        error: OperationError::Blend(Box::new(error)),
        objects: objects.into_iter().flatten().collect(),
        position,
    })
}
