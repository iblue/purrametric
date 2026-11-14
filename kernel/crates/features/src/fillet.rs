//! The fillet feature: rounds edges of one or more bodies with a constant radius per set. The operation is the blend;
//! the feature collects the edges, splits them by body and gives the names.

use std::cmp::Ordering;
use std::sync::Arc;

use pm_geometry::{BlendSection, Law};
use pm_naming::{Name, Reference};
use pm_numerics::compare_exact;
use pm_operations::prelude::*;
use pm_operations::{BlendCell, BlendChainSpec, BlendFailure, BlendOptions, OlderRounds, OverflowPolicy};
use pm_topology::World;

use crate::blend_targets::{between_faces, blend_each_body, blend_failure, cell_name, collect, resolve_target};
use crate::error::{FeatureError, OperationKind, ParameterError};
use crate::feature::FeatureHeader;
use crate::parameter::{FeatureParameter, ParameterLocation};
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
    /// Decision: where no such cliff edge can be built the fillet fails with [`pm_operations::BlendError::Overflow`]
    /// naming the edge, and never notches over it: an option that asks to keep an edge and silently removes it builds
    /// geometry the user did not ask for. Rejected: falling back to the defaults of the blend, which made the choice
    /// look without effect (a round over a hole gave the same body with all three choices); a warning beside the
    /// fallback, which still leaves that body in the model.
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
    ///    ([`Overflow::policy`]), on the older rounds as they are. Where that fails, the other arrangements in turn,
    ///    each only where the failure says it can change the outcome ([`BlendFailure`]):
    ///    - where the edges are kept ([`Overflow::KeepEdge`], [`Overflow::KeepEdgeOrFallback`]) and the ball rolled on
    ///      onto an older round of the opposite convexity, that smooth edge kept as well;
    ///    - for [`Overflow::KeepEdgeOrFallback`], whose kept edges are a wish, the blend by convexity, and where the
    ///      sewing of the first blend and of that one found no closed faces, the notch ([`Overflow::KeepSurface`]);
    ///      [`Overflow::KeepEdge`] does not fall back. Measured on the library, whose programs ask to keep the edges:
    ///      5 of 10,000 parts build what their references hold only so (the ball cannot roll along an edge of the
    ///      same convexity there, or the sheet with it cannot be sewn), and keeping the edges costs nothing where it
    ///      builds;
    ///    - last, where the failure may come from an older round in the way, the blend with that round rebuilt
    ///      around the new one ([`OlderRounds::Rebuild`]).
    ///
    ///    A failure of all of them is reported as that of the blend by convexity for [`Overflow::KeepEdgeOrFallback`],
    ///    as that of the first blend otherwise. A face of the blend is named `Blend` after its edge, a corner `Corner`
    ///    after its vertex, both with the names in the world before the blend. Then the new faces are merged with
    ///    their neighbours on one surface ([`Regeneration::merge_blended`]), e.g. the two halves of a full round.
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
        let edges = collect(
            ctx,
            self.sets.iter().map(|s| (s.targets.as_slice(), s.radius)),
            |a, b| {
                compare_exact(
                    a,
                    b,
                    "radii as the user gave them: an edge in two sets with the same number has one radius",
                ) == Ordering::Equal
            },
        )?;
        let options = BlendOptions {
            propagate: self.propagate,
            overflow: self.overflow.policy(),
            ..BlendOptions::default()
        };
        let feature = ctx.feature().clone();
        blend_each_body(ctx, edges, |ctx, body, edges| {
            let chains: Vec<BlendChainSpec> = edges
                .iter()
                .map(|&(_, edge, chosen)| BlendChainSpec {
                    edges: vec![edge],
                    section: Arc::new(BlendSection::Circular(Law::Constant(chosen.measure))),
                    skip_unblendable: !chosen.explicit,
                })
                .collect();
            let name = |world: &World, cell: BlendCell| cell_name(&feature, world, cell);
            // For `KeepEdgeOrFallback` keeping every edge is a wish: a blend the sheet cannot build with them
            // overflows by convexity, the defaults of the blend, and where the ball cannot roll along an edge of the
            // opposite convexity either, it runs on along its support and the face behind that edge grows up to it:
            // the round of a block past the foot of a round boss on its side, which grows down to the round. The copy
            // of the world costs nothing, its arenas are shared until written. A failure of all of them is reported as
            // that by convexity, the defaults. `KeepEdge` falls back to none of them.
            //
            // Decision: the face grows only where the sewing of the first try and of the try by convexity found no
            // closed faces, a statement about the edges kept; the try that keeps the rim of an older round as well
            // keeps more edges and is not asked. Any other failure ends the tries: an intersection that did not
            // converge says nothing about the shape, so the ball may well roll along that edge, and the grown face
            // would then be a different body, not the same one built another way: the rim of a washer on a disc whose
            // wall is lower than the radius rolls along the foot of the wall, and growing the disc moves the foot by
            // 0.05. A blend that consumes the body is an answer of its own. Rejected: trying every policy on every
            // failure, which replaces a failure by a wrong body.
            //
            // Decision: an older round is rebuilt around the new one only after all of this failed (the option
            // `older_rounds`): where any overflow closes the body with the rounds as they are, that is the result,
            // and a body that is refused for the first of them must not become another one by a rebuild that comes
            // before the overflow that resolves it. Rejected: the rebuild inside every try, which changed the bodies
            // and doubled the work of rounds the second try closes.
            //
            // Decision: each later try runs only where the failure before says it can change the outcome
            // (`BlendFailure`), which the failed blend learned on its way: the rim of an older round is kept only
            // where phase B met one, since elsewhere that option is never read and the try repeats the first blend;
            // the rebuild only where an older round is in the way of a chain and the error may come from it, since
            // without one it fails at once. Measured on the 518 part tests and 76 bug reports: 4 of 5 tries keeping
            // the rim and 52 of 60 rebuilds ran for nothing, and no outcome depends on them. Rejected: asking the body
            // before each try, which repeats phase A of the blend that failed.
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
                    // Where the ball rolled on onto an older round of the opposite convexity, over a smooth edge it
                    // was to keep, and the blend did not close: that edge kept as well, the rim of that round, before
                    // the fillet fails. Only there is the option read; elsewhere the same blend with it runs exactly
                    // as the first and fails the same way (`BlendFailure::met_opposite_round`).
                    if result.as_ref().is_err_and(|failure| failure.met_opposite_round) {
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
                    let unsewn = |r: &Result<_, BlendFailure>| r.as_ref().is_err_and(|f| f.error.is_unsewn());
                    if !unsewn(&result) || !unsewn(&by_convexity) {
                        return by_convexity;
                    }
                    with(world, Overflow::KeepSurface).or(by_convexity)
                })();
                // An older round in the way of the ball, where the error may come from it: rebuilt around the new
                // round, with the policy of the feature. Without one the rebuild fails at once.
                tried.or_else(|failure| {
                    if !failure.may_come_from_an_older_round {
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
            Ok(result
                .map_err(|failure| blend_failure(ctx.input().world(), failure.error))?
                .faces)
        })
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
                if let Some(geometry) = between_faces(ctx.input().world(), hits[0]) {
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
}
