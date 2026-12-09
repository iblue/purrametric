//! The fillet feature: rounds edges of one or more bodies with a constant radius per set. The operation is the blend;
//! the feature collects the edges, splits them by body and gives the names.

use std::cmp::Ordering;
use std::sync::Arc;

use pm_expression::NumberKind;
use pm_geometry::{BlendSection, Law};
use pm_naming::{Name, Reference};
use pm_numerics::compare_exact;
use pm_operations::prelude::*;
use pm_operations::{BlendCell, BlendChainSpec, BlendFailure, BlendOptions, OlderRounds, OverflowPolicy, Propagation};
use pm_topology::World;

use crate::blend_targets::{between_faces, blend_each_body, blend_failure, cell_name, collect, resolve_target};
use crate::error::{FeatureError, OperationKind, ParameterError};
use crate::feature::FeatureHeader;
use crate::parameter::{FeatureParameter, NumberSlot, ParameterLocation};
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
/// Default, Keep edge and Keep surface).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Overflow {
    /// The defaults of the blend, by the convexity of the overflowed edge: a cliff edge over one of the opposite
    /// convexity in the middle of the chain, a notch otherwise; the default.
    #[default]
    ByConvexity,
    /// The ball rolls along every overflowed boundary edge, which stays (a cliff edge), whatever its convexity or
    /// earlier G1 status: also along the rim of a hole, from where its contact curve leaves the support to where it
    /// comes back. A smooth rim of an earlier blend remains a constraint and may become a crease. Where no such cliff
    /// edge can be built the fillet fails with [`pm_operations::BlendError::Overflow`] naming the edge; it never
    /// notches over it.
    KeepEdge,
    /// [`Overflow::KeepEdge`] as far as it can be built, and the notch or the defaults of the blend where not: what a
    /// program from another system means that asks to keep the edges, whose references hold the notch where the edge
    /// cannot stay (library parts 00736335, 00740638). For translated programs only: the user chooses between the other
    /// three, and a part that holds this one shows it without offering it.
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

/// The cross section of the rounds of a fillet, the same for all its sets.
///
/// Supplement to the fillet of the architecture, which rounds with the ball alone: systems on the market offer the
/// conic as well (e.g. Circular and Conic with a value rho).
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub enum FilletCrossSection {
    /// The arc of the rolling ball; the default.
    #[default]
    Circular,
    /// The conic arc between the contact points of the same ball, tangent to both supports there, its shoulder at the
    /// fraction `rho` from the middle of the contact points towards the apex where the tangents meet: an ellipse below
    /// 1/2, a parabola at 1/2, a hyperbola above ([`BlendSection::Conic`]).
    Conic {
        /// The place of the shoulder, strictly between 0 and 1; checked when the feature regenerates.
        rho: f64,
    },
}

impl FilletCrossSection {
    /// The cross section of the blend for a set of `radius`.
    ///
    /// # Errors
    /// [`ParameterError::ConicShapeOutOfRange`] for a conic whose `rho` lies outside (0, 1).
    ///
    /// # Examples
    /// ```
    /// use pm_features::FilletCrossSection;
    /// use pm_geometry::{BlendSection, Law};
    ///
    /// let conic = FilletCrossSection::Conic { rho: 0.5 }.section(2.0).expect("within (0, 1)");
    /// assert_eq!(conic, BlendSection::Conic { radius: Law::Constant(2.0), rho: 0.5 });
    /// assert!(FilletCrossSection::Conic { rho: 1.0 }.section(2.0).is_err());
    /// ```
    pub fn section(self, radius: f64) -> Result<BlendSection, ParameterError> {
        match self {
            FilletCrossSection::Circular => Ok(BlendSection::Circular(Law::Constant(radius))),
            FilletCrossSection::Conic { rho } => {
                let inside = !rho.is_nan()
                    && compare_exact(
                        rho,
                        0.0,
                        "the shape of a conic as the user gave it, checked against its rule",
                    ) == Ordering::Greater
                    && compare_exact(
                        rho,
                        1.0,
                        "the shape of a conic as the user gave it, checked against its rule",
                    ) == Ordering::Less;
                if !inside {
                    return Err(ParameterError::ConicShapeOutOfRange { rho });
                }
                Ok(BlendSection::Conic {
                    radius: Law::Constant(radius),
                    rho,
                })
            }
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
    propagation: Propagation,
    overflow: Overflow,
    cross_section: FilletCrossSection,
}

/// The propagation of a feature whose flag says whether its chains go on along tangential edges: along the body as
/// its rounds leave it, the choice of a fillet or chamfer made in the application, or none.
pub(crate) fn propagation_of(propagate: bool) -> Propagation {
    if propagate {
        Propagation::BodyAsRounded
    } else {
        Propagation::None
    }
}

impl FilletFeature {
    /// A fillet named `name` (e.g. Fillet 1), not suppressed, with `sets`; with `propagate`, edges that continue a
    /// chosen edge tangentially are rounded with it, on the body as the rounds of the fillet leave it
    /// ([`Propagation::BodyAsRounded`]; [`FilletFeature::with_propagation`] for another choice).
    ///
    /// # Preconditions
    /// At least one set.
    pub fn new(name: Name, sets: Vec<FilletSet>, propagate: bool) -> FilletFeature {
        assert!(!sets.is_empty(), "a fillet has at least one set");
        FilletFeature {
            header: FeatureHeader::new(name),
            sets,
            propagation: propagation_of(propagate),
            overflow: Overflow::default(),
            cross_section: FilletCrossSection::default(),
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

    /// The fillet with `cross_section` as the cross section of all its rounds; [`FilletCrossSection::Circular`] by
    /// default.
    #[must_use]
    pub fn with_cross_section(mut self, cross_section: FilletCrossSection) -> FilletFeature {
        self.cross_section = cross_section;
        self
    }

    /// The cross section of the rounds ([`FilletFeature::with_cross_section`]).
    pub fn cross_section(&self) -> FilletCrossSection {
        self.cross_section
    }

    /// The fillet with every set rounded with `radius` and everything else kept (its name, targets, propagation,
    /// overflow, cross section and whether it is suppressed), e.g. for a sweep of the radius. A given radius replaces
    /// an expression: the radii follow no driver afterwards, the other numbers keep theirs. Fills a gap: the
    /// architecture changes a radius only by editing the parameters of the feature.
    #[must_use]
    pub fn with_radius(&self, radius: f64) -> FilletFeature {
        let mut changed = self.clone();
        for set in &mut changed.sets {
            set.radius = radius;
        }
        let drivers = self
            .header
            .drivers()
            .iter()
            .filter(|(number, _)| !matches!(number, FeatureParameter::Radius(_)))
            .cloned()
            .collect();
        changed.header.set_drivers(drivers);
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

    /// The numbers the fillet has as it is, to read or write: the radius of every set by its index, then the place of
    /// the shoulder of a conic cross section, a share.
    pub(crate) fn numbers(&mut self) -> Vec<(FeatureParameter, NumberSlot<'_>)> {
        let mut numbers: Vec<(FeatureParameter, NumberSlot<'_>)> = self
            .sets
            .iter_mut()
            .enumerate()
            .map(|(set, s)| (FeatureParameter::Radius(set), NumberSlot::length(&mut s.radius)))
            .collect();
        if let FilletCrossSection::Conic { rho } = &mut self.cross_section {
            numbers.push((FeatureParameter::ConicShape, NumberSlot::Real(NumberKind::Percent, rho)));
        }
        numbers
    }

    /// The sets.
    pub fn sets(&self) -> &[FilletSet] {
        &self.sets
    }

    /// True if edges that continue a chosen edge tangentially are rounded with it.
    pub fn propagate(&self) -> bool {
        self.propagation.follows_tangents()
    }

    /// Along which tangential edges the rounds go on.
    pub fn propagation(&self) -> Propagation {
        self.propagation
    }

    /// The fillet with `propagation` as the tangential edges its rounds go on along:
    /// [`Propagation::BodyAsGiven`] for a program whose system reads them from the body before the fillet.
    #[must_use]
    pub fn with_propagation(mut self, propagation: Propagation) -> FilletFeature {
        self.propagation = propagation;
        self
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
    /// 1. **Radii and cross section:** a radius not above 0 in a set is an error, and so is the `rho` of a conic outside
    ///    (0, 1) ([`FilletCrossSection::section`]).
    /// 2. **Resolving** every reference with [`Need::Many`]: the hits of a reference to an edge are chosen edges
    ///    (explicit), the edges of all loops of the faces of a reference to a face are taken along. Any other kind is
    ///    [`ReferenceError::WrongKind`].
    /// 3. **Merging:** per edge its radius and whether it is explicit in one of the sets; the same edge in two sets
    ///    with different radii is an error, with the same radius it counts once.
    /// 4. **By body:** the body of every edge through one of its faces; bodies and the edges in each by the order of
    ///    their names, so that the order of the chains does not depend on IDs.
    /// 5. **Per body** one blend, a chain per edge with its radius in the cross section of the fillet; edges taken along
    ///    that cannot be rounded (smooth,
    ///    open, slit) are passed over. The overflow of the blend is the policy of [`FilletFeature::overflow`]
    ///    ([`Overflow::policy`]), on the older rounds as they are. Where that fails, the other arrangements in turn,
    ///    each only where the failure says it can change the outcome ([`BlendFailure`]):
    ///    - where the edges are kept ([`Overflow::KeepEdge`], [`Overflow::KeepEdgeOrFallback`]) and the ball rolled on
    ///      onto an older round of the opposite convexity, that smooth edge kept as well;
    ///    - for [`Overflow::KeepEdgeOrFallback`], whose kept edges are a wish, the blend by convexity, and where the
    ///      sewing of the first blend and of that one found no closed faces, the notch ([`Overflow::KeepSurface`]);
    ///      [`Overflow::KeepEdge`] does not fall back;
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
    /// [`ParameterError::LengthNotPositive`] for a radius; [`ParameterError::ConicShapeOutOfRange`];
    /// [`FeatureError::Reference`] for a target;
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
        for set in &self.sets {
            self.cross_section
                .section(set.radius)
                .map_err(FeatureError::Parameter)?;
        }
        let cross_section = self.cross_section;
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
            propagation: self.propagation,
            overflow: self.overflow.policy(),
            ..BlendOptions::default()
        };
        let creator = ctx.creator().clone();
        blend_each_body(ctx, edges, |ctx, body, edges| {
            let chains: Vec<BlendChainSpec> = edges
                .iter()
                .map(|&(_, edge, chosen)| BlendChainSpec {
                    edges: vec![edge],
                    section: Arc::new(
                        cross_section
                            .section(chosen.measure)
                            .expect("the cross section was checked for every radius of the sets"),
                    ),
                    skip_unblendable: !chosen.explicit,
                })
                .collect();
            let name = |world: &World, cell: BlendCell| cell_name(&creator, world, cell);
            // For `KeepEdgeOrFallback` keeping every edge is a wish: a blend the sheet cannot build with them
            // overflows by convexity, the defaults of the blend, and where the ball cannot roll along an edge of the
            // opposite convexity either, it runs on along its support and the face behind that edge grows up to it:
            // the round of a block past the foot of a round boss on its side, which grows down to the round. The copy
            // of the world costs nothing, its arenas are shared until written. A failure of all of them is reported as
            // that by convexity, the defaults. `KeepEdge` falls back to none of them.
            //
            // The face grows only where the sewing of the first try and of the try by convexity found no closed
            // faces; any other failure ends the tries. An older round is rebuilt around the new one (the option
            // `older_rounds`) only after all of this failed. Each later try runs only where the failure before says it
            // can change the outcome (`BlendFailure`): the rim of an older round is kept only where phase B met one,
            // the rebuild only where an older round is in the way of a chain.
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
