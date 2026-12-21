//! The chamfer feature: cuts edges of one or more bodies along a straight chord, with a measure per set. The operation
//! is the blend with the cross section [`BlendSection::Chamfer`]; the feature collects the edges as the fillet does,
//! turns its measures into the two offsets of that cross section, and gives the names.

use std::cmp::Ordering;
use std::f64::consts::FRAC_PI_2;
use std::sync::Arc;

use pm_face_algorithms::Convexity;
use pm_face_algorithms::prelude::*;
use pm_geometry::{BlendSection, Law};
use pm_naming::{Name, Reference};
use pm_numerics::{
    ANGULAR_RESOLUTION, Comparison, LINEAR_RESOLUTION, Vec3, classify, compare_exact, compare_with_tolerance, cos,
    larger_exact, part_bounds, sin,
};
use pm_operations::prelude::*;
use pm_operations::{
    BlendCell, BlendChainSpec, BlendOptions, CONVEXITY_SAMPLES, CornerStyle, Propagation, SectionCourses,
};
use pm_oriented_geometry::prelude::*;
use pm_topology::{EdgeId, EdgeRef, World};

use crate::blend_targets::{
    TargetEdge, between_faces, blend_each_body, blend_failure, cell_name, collect, resolve_target,
};
use crate::error::{FeatureError, OperationKind, ParameterError};
use crate::feature::FeatureHeader;
use crate::fillet::Overflow;
use crate::parameter::{FeatureParameter, NumberSlot, ParameterGeometry, ParameterLocation};
use crate::reference::Located;
use crate::regeneration::Regeneration;

/// How far a chamfer cuts: one offset, two lengths along the supports, or a length and an angle.
///
/// An offset is the distance of the centre of the cross section from a support ([`BlendSection::Chamfer`]). At an edge
/// whose normals enclose the angle a, the contact curves of [`ChamferMeasure::Equal`] lie at w · tan(a/2) from it, those
/// of the measures with a side at their lengths; [`ChamferMeasure::offsets`] converts. At a right-angled edge a length
/// along one support is the offset from the other.
///
/// `flip` swaps the two sides. Left and right are seen along the chain from outside the material: the chain that grows
/// from the first edge of a set, in the direction of that edge. On a concave edge as on a convex one. `flip` holds for
/// the whole set; chains that want different sides are different sets.
///
/// Invariant: none beyond its fields; [`ChamferMeasure::check`] says whether they are valid, and the feature asks when
/// it regenerates.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum ChamferMeasure {
    /// Both offsets are the same: the contact curves are those of a ball of the radius `width`.
    Equal {
        /// The offset from both supports, greater than 0.
        width: f64,
    },
    /// Two lengths along the supports, measured from the edge.
    TwoOffsets {
        /// The distance of the contact curve on the right support from the edge, greater than 0.
        first: f64,
        /// The distance of the contact curve on the left support from the edge, greater than 0.
        second: f64,
        /// Swaps the sides.
        flip: bool,
    },
    /// One length along a support and the angle of the chord against that support.
    OffsetAngle {
        /// The distance of the contact curve on the right support from the edge, greater than 0.
        width: f64,
        /// The angle in radians between the chord and the right support, inside the triangle of the chord and the two
        /// supports; in (0, π/2).
        angle: f64,
        /// Swaps the sides.
        flip: bool,
    },
}

impl ChamferMeasure {
    /// Whether the numbers of the measure are valid, whatever edge it is used on.
    ///
    /// # Returns
    /// Nothing; a measure that passes has positive lengths and an angle in (0, π/2).
    ///
    /// # Errors
    /// [`ParameterError::LengthNotPositive`] for each length not above 0 (the first of them);
    /// [`ParameterError::ChamferAngleOutOfRange`] for an angle outside (0, π/2), both ends excluded, where the chord
    /// would lie on a support or never meet it.
    ///
    /// # Examples
    /// ```
    /// use pm_features::{ChamferMeasure, ParameterError};
    ///
    /// assert_eq!(ChamferMeasure::Equal { width: 1.0 }.check(), Ok(()));
    /// assert_eq!(
    ///     ChamferMeasure::Equal { width: 0.0 }.check(),
    ///     Err(ParameterError::LengthNotPositive { length: 0.0 })
    /// );
    /// ```
    pub fn check(self) -> Result<(), ParameterError> {
        let length = |length: f64| {
            let positive = !length.is_nan()
                && compare_exact(
                    length,
                    0.0,
                    "an offset as the user gave it, checked against the rule of the parameter: an offset of 0 cuts \
                     nothing",
                ) == Ordering::Greater;
            if positive {
                Ok(())
            } else {
                Err(ParameterError::LengthNotPositive { length })
            }
        };
        match self {
            ChamferMeasure::Equal { width } => length(width),
            ChamferMeasure::TwoOffsets { first, second, .. } => length(first).and_then(|()| length(second)),
            ChamferMeasure::OffsetAngle { width, angle, .. } => {
                length(width)?;
                let inside = !angle.is_nan()
                    && compare_exact(
                        angle,
                        0.0,
                        "an angle as the user gave it, checked against the rule of the parameter: at 0 the chord lies \
                         on the support",
                    ) == Ordering::Greater
                    && compare_exact(
                        angle,
                        FRAC_PI_2,
                        "an angle as the user gave it, checked against the rule of the parameter: at a right angle \
                         the chord never meets the other support of a right-angled edge",
                    ) == Ordering::Less;
                if inside {
                    Ok(())
                } else {
                    Err(ParameterError::ChamferAngleOutOfRange { angle })
                }
            }
        }
    }

    /// The offsets [left, right] of the cross section at an edge of the given opening, with `flip` applied: the only
    /// conversion from the measure of a chamfer to the offsets of its cross section.
    ///
    /// A measure with a side is measured along the supports, and the angle a between their normals gives the offsets of
    /// the chord through those contact points ([`contact_offsets`]). [`ChamferMeasure::TwoOffsets`]: the contact curve
    /// on the right support at the distance `first` from the edge, on the left at `second`.
    /// [`ChamferMeasure::OffsetAngle`]: the contact on the right support at `width`, and the chord makes the angle α with
    /// the right support, so that in the triangle over the edge the contact on the left lies at
    /// `width` · sin α / sin(a − α). At a right-angled edge the distances are the offsets. Two equal lengths are
    /// lengths along the supports as well; only [`ChamferMeasure::Equal`] gives offsets ([`BlendSection::Chamfer`]).
    ///
    /// # Parameters
    /// - `opening`: the angle between the normals of the supports in radians, in (0, π); not used by an equal measure.
    ///
    /// # Returns
    /// The offsets [left, right], one of them below 0 where the centre lies beyond its support; empty for an angle at or
    /// above the opening, where the chord misses the left support.
    ///
    /// # Preconditions
    /// [`ChamferMeasure::check`] passed.
    ///
    /// # Cost
    /// O(1).
    ///
    /// # Examples
    /// ```
    /// use std::f64::consts::FRAC_PI_2;
    ///
    /// use pm_features::ChamferMeasure;
    ///
    /// let measure = ChamferMeasure::TwoOffsets { first: 1.0, second: 2.0, flip: true };
    /// let [left, right] = measure.offsets(FRAC_PI_2).expect("a right angle fits");
    /// assert!((left - 2.0).abs() < 1e-12 && (right - 1.0).abs() < 1e-12);
    /// ```
    pub fn offsets(self, opening: f64) -> Option<[f64; 2]> {
        let [first, second] = self.unflipped_offsets(opening)?;
        Some(if self.flip() { [second, first] } else { [first, second] })
    }

    /// The same measure with `flip`; an equal measure has no side.
    ///
    /// # Examples
    /// ```
    /// use pm_features::ChamferMeasure;
    ///
    /// let measure = ChamferMeasure::TwoOffsets { first: 1.0, second: 2.0, flip: false };
    /// assert_eq!(measure.with_flip(true), ChamferMeasure::TwoOffsets { first: 1.0, second: 2.0, flip: true });
    /// ```
    pub fn with_flip(self, flip: bool) -> ChamferMeasure {
        match self {
            ChamferMeasure::Equal { width } => ChamferMeasure::Equal { width },
            ChamferMeasure::TwoOffsets { first, second, .. } => ChamferMeasure::TwoOffsets { first, second, flip },
            ChamferMeasure::OffsetAngle { width, angle, .. } => ChamferMeasure::OffsetAngle { width, angle, flip },
        }
    }

    /// The same measure scaled so that its first length is `size`: an equal measure gets the width `size`, two offsets
    /// keep their ratio, an offset and an angle keep the angle. The one number of a chamfer that a sweep varies, as the
    /// radius of a fillet, e.g. for the stops of the documentation.
    ///
    /// Fills a gap: the architecture changes a measure only by editing the parameters of the feature.
    ///
    /// # Preconditions
    /// The first length of the measure is greater than 0 ([`ChamferMeasure::check`]); `size` is greater than 0.
    ///
    /// # Examples
    /// ```
    /// use pm_features::ChamferMeasure;
    ///
    /// assert_eq!(ChamferMeasure::Equal { width: 1.0 }.with_size(3.0), ChamferMeasure::Equal { width: 3.0 });
    /// let measure = ChamferMeasure::TwoOffsets { first: 1.0, second: 2.0, flip: true };
    /// assert_eq!(measure.with_size(3.0), ChamferMeasure::TwoOffsets { first: 3.0, second: 6.0, flip: true });
    /// ```
    #[must_use]
    pub fn with_size(self, size: f64) -> ChamferMeasure {
        match self {
            ChamferMeasure::Equal { .. } => ChamferMeasure::Equal { width: size },
            ChamferMeasure::TwoOffsets { first, second, flip } => ChamferMeasure::TwoOffsets {
                first: size,
                second: second * size / first,
                flip,
            },
            ChamferMeasure::OffsetAngle { angle, flip, .. } => ChamferMeasure::OffsetAngle {
                width: size,
                angle,
                flip,
            },
        }
    }

    /// Whether the two sides of the edge differ under this measure, so that [`ChamferMeasure::offsets`] depends on `flip`.
    ///
    /// # Examples
    /// ```
    /// use pm_features::ChamferMeasure;
    ///
    /// assert!(!ChamferMeasure::Equal { width: 1.0 }.has_side());
    /// assert!(!ChamferMeasure::TwoOffsets { first: 1.0, second: 1.0, flip: false }.has_side());
    /// assert!(ChamferMeasure::TwoOffsets { first: 1.0, second: 2.0, flip: false }.has_side());
    /// ```
    pub fn has_side(self) -> bool {
        match self {
            ChamferMeasure::Equal { .. } => false,
            ChamferMeasure::TwoOffsets { first, second, .. } => {
                match compare_with_tolerance(first, second, LINEAR_RESOLUTION) {
                    Comparison::Within => false,
                    Comparison::Less | Comparison::Greater => true,
                }
            }
            ChamferMeasure::OffsetAngle { .. } => true,
        }
    }

    /// The offsets of [`ChamferMeasure::offsets`] without `flip`.
    fn unflipped_offsets(self, opening: f64) -> Option<[f64; 2]> {
        match self {
            ChamferMeasure::Equal { width } => Some([width, width]),
            ChamferMeasure::TwoOffsets { first, second, .. } => Some(contact_offsets(first, second, opening)),
            ChamferMeasure::OffsetAngle { width, angle, .. } => {
                match compare_with_tolerance(angle, opening, ANGULAR_RESOLUTION) {
                    Comparison::Less => Some(contact_offsets(
                        width,
                        width * sin(angle) / sin(opening - angle),
                        opening,
                    )),
                    Comparison::Within | Comparison::Greater => None,
                }
            }
        }
    }

    /// Whether the measure swaps the sides.
    fn flip(self) -> bool {
        match self {
            ChamferMeasure::Equal { .. } => false,
            ChamferMeasure::TwoOffsets { flip, .. } | ChamferMeasure::OffsetAngle { flip, .. } => flip,
        }
    }

    /// The largest length of the measure, the lever of an error of the opening.
    fn lever(self) -> f64 {
        match self {
            ChamferMeasure::Equal { width } | ChamferMeasure::OffsetAngle { width, .. } => width,
            ChamferMeasure::TwoOffsets { first, second, .. } => larger_exact(
                first,
                second,
                "two lengths as the user gave them, of which the larger is the lever; a tie changes nothing",
            ),
        }
    }

    /// Whether the offsets depend on the opening of the edge.
    fn uses_opening(self) -> bool {
        !matches!(self, ChamferMeasure::Equal { .. })
    }

    /// Whether the measure has no meaning where the opening changes along the edge: an angle, whose chord would turn.
    /// Two lengths are taken at a right angle there: cross sections with a varying offset have no such measure yet, and
    /// the edge between a plane and a cylinder that meet at a changing angle built with them before.
    fn needs_steady_opening(self) -> bool {
        matches!(self, ChamferMeasure::OffsetAngle { .. })
    }
}

/// The offsets [left, right] of the chord through the contact points at `on_right` and `on_left` from an edge whose
/// supports have normals at the angle `opening`: with the wedge θ = π − a, the foot of a centre at the offsets l and r
/// lies on the right support at (l + r cos θ) / sin θ and on the left at (r + l cos θ) / sin θ. An offset below 0 is a
/// centre beyond that support, where the wedge is narrow and one length long ([`BlendSection::Chamfer`]).
///
/// # Preconditions
/// `opening` lies in (0, π), the lengths are positive.
fn contact_offsets(on_right: f64, on_left: f64, opening: f64) -> [f64; 2] {
    let (c, s) = (cos(opening), sin(opening));
    [(on_right + on_left * c) / s, (on_left + on_right * c) / s]
}

/// A set of edges cut with one measure.
///
/// Invariant: none beyond its fields; the measure is checked when the feature regenerates.
#[derive(Clone, Debug, PartialEq)]
pub struct ChamferSet {
    /// Edges, or faces whose edges are cut; each resolved with [`crate::Need::Many`]. The first edge of the set gives
    /// the direction in which the sides of its chain are seen.
    pub targets: Vec<Reference>,
    /// How far the chamfer cuts.
    pub measure: ChamferMeasure,
}

/// What a chamfer builds at a vertex where three of its chamfers of one convexity end and every sharp edge at it is cut:
/// a flat face, or the bands cut against each other. At every other vertex where chamfers end together they cut each
/// other pairwise, whatever the choice.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum ChamferCorner {
    /// A flat triangle through the three points where the contact curves of the chamfers meet pairwise on the faces at
    /// the vertex; each band loses the triangle of its mitre. A vertex of four or more such chamfers, through whose
    /// meetings no plane passes, is refused. The default, the corner of CADFS.
    #[default]
    Face,
    /// The chamfers cut each other pairwise, and the corner stays sharp: three chamfer planes meet in their common
    /// point, more meet in the edges of their cuts. The corner of the earlier application.
    Mitre,
}

impl ChamferCorner {
    /// The treatment of corners the blend operation is asked for.
    fn style(self) -> Option<CornerStyle> {
        match self {
            ChamferCorner::Face => None,
            ChamferCorner::Mitre => Some(CornerStyle::Mitre),
        }
    }
}

/// Edges cut along a straight chord, with a measure per set.
///
/// Invariant: at least one set. Established by [`ChamferFeature::new`].
#[derive(Clone, Debug, PartialEq)]
pub struct ChamferFeature {
    header: FeatureHeader,
    sets: Vec<ChamferSet>,
    propagation: Propagation,
    corner: ChamferCorner,
}

impl ChamferFeature {
    /// A chamfer named `name` (e.g. Chamfer 1), not suppressed, with `sets`.
    ///
    /// # Parameters
    /// - `name`: the name of the feature.
    /// - `sets`: the sets; at least one.
    /// - `propagate`: edges that continue a chosen edge tangentially are cut with it, on the body as the chamfers of
    ///   the feature leave it ([`Propagation::BodyAsRounded`]; [`ChamferFeature::with_propagation`] for another
    ///   choice).
    ///
    /// The corners are flat faces ([`ChamferCorner::Face`]; [`ChamferFeature::with_corner`] for the other choice).
    ///
    /// # Returns
    /// The feature.
    ///
    /// # Preconditions
    /// At least one set.
    pub fn new(name: Name, sets: Vec<ChamferSet>, propagate: bool) -> ChamferFeature {
        assert!(!sets.is_empty(), "a chamfer has at least one set");
        ChamferFeature {
            header: FeatureHeader::new(name),
            sets,
            propagation: crate::fillet::propagation_of(propagate),
            corner: ChamferCorner::default(),
        }
    }

    /// The chamfer with `propagation` as the tangential edges its chamfers go on along:
    /// [`Propagation::BodyAsGiven`] for a program whose system reads them from the body before the chamfer.
    #[must_use]
    pub fn with_propagation(mut self, propagation: Propagation) -> ChamferFeature {
        self.propagation = propagation;
        self
    }

    /// Along which tangential edges the chamfers go on.
    pub fn propagation(&self) -> Propagation {
        self.propagation
    }

    /// The chamfer with `corner` at the vertices where three of its chamfers close a corner.
    #[must_use]
    pub fn with_corner(mut self, corner: ChamferCorner) -> ChamferFeature {
        self.corner = corner;
        self
    }

    /// What the chamfer builds where three of its chamfers close a corner.
    pub fn corner(&self) -> ChamferCorner {
        self.corner
    }

    /// The name and whether the feature is suppressed.
    pub fn header(&self) -> &FeatureHeader {
        &self.header
    }

    /// The header, to suppress the feature or bring it back.
    pub(crate) fn header_mut(&mut self) -> &mut FeatureHeader {
        &mut self.header
    }

    /// The numbers the chamfer has as it is, to read or write, per set by its index: the width or the first offset
    /// ([`FeatureParameter::ChamferFirst`]), the second offset and the angle where its measure has them.
    pub(crate) fn numbers(&mut self) -> Vec<(FeatureParameter, NumberSlot<'_>)> {
        let mut numbers = Vec::new();
        for (set, s) in self.sets.iter_mut().enumerate() {
            match &mut s.measure {
                ChamferMeasure::Equal { width } => {
                    numbers.push((FeatureParameter::ChamferFirst(set), NumberSlot::length(width)));
                }
                ChamferMeasure::TwoOffsets { first, second, .. } => {
                    numbers.push((FeatureParameter::ChamferFirst(set), NumberSlot::length(first)));
                    numbers.push((FeatureParameter::ChamferSecond(set), NumberSlot::length(second)));
                }
                ChamferMeasure::OffsetAngle { width, angle, .. } => {
                    numbers.push((FeatureParameter::ChamferFirst(set), NumberSlot::length(width)));
                    numbers.push((FeatureParameter::ChamferAngle(set), NumberSlot::angle(angle)));
                }
            }
        }
        numbers
    }

    /// The sets.
    pub fn sets(&self) -> &[ChamferSet] {
        &self.sets
    }

    /// True if edges that continue a chosen edge tangentially are cut with it.
    pub fn propagate(&self) -> bool {
        self.propagation.follows_tangents()
    }

    /// The targets of all sets, set by set.
    pub fn references(&self) -> Vec<&Reference> {
        self.sets.iter().flat_map(|s| &s.targets).collect()
    }

    /// The chamfer with the measure of every set scaled to `size` ([`ChamferMeasure::with_size`]) and everything else
    /// kept (its name, targets, propagation and whether it is suppressed), e.g. for a sweep of the size, as
    /// [`crate::FilletFeature::with_radius`] for a fillet.
    ///
    /// Fills a gap: the architecture changes a measure only by editing the parameters of the feature.
    ///
    /// # Preconditions
    /// As for [`ChamferMeasure::with_size`], for every set.
    #[must_use]
    pub fn with_size(&self, size: f64) -> ChamferFeature {
        let mut changed = self.clone();
        for set in &mut changed.sets {
            set.measure = set.measure.with_size(size);
        }
        changed
    }

    /// Replaces the reference at `index` (in the order of [`ChamferFeature::references`]).
    ///
    /// # Preconditions
    /// `index` is below the number of references.
    pub(crate) fn set_reference(&mut self, index: usize, reference: Reference) {
        let slot = self
            .sets
            .iter_mut()
            .flat_map(|s| &mut s.targets)
            .nth(index)
            .unwrap_or_else(|| panic!("the chamfer has no reference at {index}"));
        *slot = reference;
    }

    /// Regenerates the chamfer:
    ///
    /// 1. **Measures:** [`ChamferMeasure::check`] for every set.
    /// 2. **Edges** as for a fillet: per edge its measure and whether it is explicit; the same edge in two sets with
    ///    different measures is an error, with the same measure it counts once. Edges by body.
    /// 3. **Sections:** per edge the offsets of its measure at its opening ([`ChamferMeasure::offsets`]). Edges whose
    ///    openings agree within the tolerance share one number, so that edges of one chain have one cross section, as
    ///    the blend asks; an opening that changes along an edge is an error.
    /// 4. **Per body** one blend, a chain per edge. The chains go in the order of the sets and their targets, so that
    ///    the first edge of a set comes first in its chain and gives the chain its direction, which the sides of the
    ///    cross section refer to. Faces are named as for a fillet; a flat corner `Corner` after its vertex.
    /// 5. **Effect:** no face from all blends together is an error.
    ///
    /// A chamfer overflows only by a notch ([`Overflow::KeepSurface`]). Its corners are those of
    /// [`ChamferFeature::corner`]. Older rounds in the way are left to the defaults of the blend, which rebuilds them
    /// where it fails on the body as it is.
    ///
    /// Limit: the opening of an edge that the blend adds by propagation is known only after the blend, which reports it
    /// through the names of its faces. A change of the opening along such an edge fails the feature afterwards, and in
    /// a body that also holds other sets also where the edge continues one of those: the blend does not say which chain
    /// an added edge joined. Openings of edges that continue each other agree at their joint, because their supports
    /// continue each other tangentially; so a chain whose edges each keep their opening has one opening.
    ///
    /// # Parameters
    /// - `ctx`: the regeneration, with the state before the chamfer.
    ///
    /// # Returns
    /// Nothing; the result is in the state of `ctx`.
    ///
    /// # Errors
    /// [`ParameterError::LengthNotPositive`]; [`ParameterError::ChamferAngleOutOfRange`];
    /// [`ParameterError::ChamferAngleMissesSupport`] for an angle that does not fit the opening of an edge;
    /// [`ParameterError::ChamferOpeningVaries`] for an angle on an edge whose opening changes along it;
    /// [`FeatureError::Reference`] for a target; [`ParameterError::EdgeInTwoSets`]; [`FeatureError::Operation`] with the
    /// error of a blend; [`ParameterError::NothingToBlend`].
    ///
    /// # Cost
    /// O(lanes of the faces hit + edges hit) to collect, a walk of four handles per edge to its body,
    /// [`CONVEXITY_SAMPLES`] openings per edge of a measure with an angle; the blends.
    pub fn regenerate(&self, ctx: &mut Regeneration<'_>) -> Result<(), FeatureError> {
        for set in &self.sets {
            set.measure.check().map_err(FeatureError::Parameter)?;
        }
        let edges = collect(
            ctx,
            self.sets.iter().map(|s| (s.targets.as_slice(), s.measure)),
            |a, b| a == b,
        )?;
        let options = BlendOptions {
            propagation: self.propagation,
            corner: self.corner.style(),
            overflow: Overflow::KeepSurface.policy(),
            ..BlendOptions::default()
        };
        let creator = ctx.creator().clone();
        blend_each_body(ctx, edges, |ctx, body, mut edges| {
            edges.sort_by_key(|(_, _, chosen)| (chosen.set, chosen.order));
            let chains = chains(ctx, &edges)?;
            let mut blended = Vec::new();
            let result = ctx.operation(OperationKind::Blend, |world| {
                world.blend(body, &chains, options.clone(), |world: &World, cell| {
                    if let BlendCell::Blend(edge) = cell {
                        blended.push(edge);
                    }
                    cell_name(&creator, world, cell)
                })
            });
            let new = result
                .map_err(|failure| blend_failure(ctx.input().world(), failure.error))?
                .faces;
            if edges.iter().any(|(_, _, chosen)| chosen.measure.needs_steady_opening()) {
                let world = ctx.input().world();
                let lever = edges.iter().map(|(_, _, c)| c.measure.lever()).fold(0.0, |a, b| {
                    larger_exact(
                        a,
                        b,
                        "lengths as the user gave them, of which the largest is the lever; a tie changes nothing",
                    )
                });
                for edge in blended {
                    if world.edges().try_get(edge).is_some() && opening(world.edge(edge), lever).is_err() {
                        return Err(FeatureError::Parameter(ParameterError::ChamferOpeningVaries {
                            edge: ctx.input().name_of(Located::Edge(edge)),
                        }));
                    }
                }
            }
            Ok(new)
        })
    }

    /// Where the numbers of the measures lie in `ctx`'s input ([`crate::Feature::parameter_locations`]), at the middle
    /// of the first edge of a set (the first hit of its first target; for a face the edge of its first lane), each with
    /// its set:
    ///
    /// - The width of an equal measure: the line between the faces, as the radius of a fillet.
    /// - A first and a second offset: the lines along the supports from the middle of the edge. The first offset lies
    ///   on the support it does not belong to, where the contact curve of a right-angled edge lies at that distance, so
    ///   the marks show the side: `flip` moves them. The width with an angle as the first offset.
    /// - The angle: the circle about the contact on the right support, from the edge towards the left support.
    ///
    /// None for a set without targets, for the sides of an edge without sides ([`sides`]), or for an angle that does not
    /// fit the opening.
    ///
    /// # Parameters
    /// - `ctx`: a regeneration of the feature, whose state is never written.
    ///
    /// # Returns
    /// The locations, set by set.
    ///
    /// # Errors
    /// [`FeatureError::Reference`] for the first target of a set.
    ///
    /// # Cost
    /// Per set the resolution of its first target and a few evaluations per lane of its edge.
    pub fn parameter_locations(&self, ctx: &mut Regeneration<'_>) -> Result<Vec<ParameterLocation>, FeatureError> {
        let mut locations = Vec::new();
        let mut index = 0;
        for (set, s) in self.sets.iter().enumerate() {
            if let Some(target) = s.targets.first() {
                let hits = resolve_target(ctx, index, target)?;
                locations.extend(measure_locations(ctx.input().world(), hits[0], set, s.measure));
            }
            index += s.targets.len();
        }
        Ok(locations)
    }
}

/// The chains of a blend of `edges`, in their order, one per edge. See step 3 of [`ChamferFeature::regenerate`].
///
/// # Errors
/// [`ParameterError::ChamferAngleMissesSupport`]; [`ParameterError::ChamferOpeningVaries`].
fn chains(ctx: &Regeneration<'_>, edges: &[TargetEdge<ChamferMeasure>]) -> Result<Vec<BlendChainSpec>, FeatureError> {
    let world = ctx.input().world();
    let mut openings: Vec<f64> = Vec::new();
    edges
        .iter()
        .map(|&(_, edge, chosen)| {
            let measure = chosen.measure;
            let name = || ctx.input().name_of(Located::Edge(edge));
            // An edge without an opening is refused by the blend or passed over, before any cross section counts:
            // its offsets are those of the limit of an equal measure at any opening.
            let [left, right] = match opening(world.edge(edge), measure.lever()) {
                Err(()) if measure.needs_steady_opening() => {
                    return Err(FeatureError::Parameter(ParameterError::ChamferOpeningVaries {
                        edge: name(),
                    }));
                }
                Ok(Some(at)) if measure.uses_opening() => {
                    let at = settled(&mut openings, at, measure.lever(), world.edge(edge).tolerance());
                    measure.offsets(at).ok_or_else(|| {
                        FeatureError::Parameter(ParameterError::ChamferAngleMissesSupport {
                            edge: name(),
                            opening: at,
                        })
                    })?
                }
                _ => measure
                    .offsets(FRAC_PI_2)
                    .expect("a right-angled edge fits every checked measure"),
            };
            Ok(BlendChainSpec {
                edges: vec![edge],
                section: Arc::new(BlendSection::Chamfer(Law::Constant(left), Law::Constant(right))),
                skip_unblendable: !chosen.explicit,
                courses: SectionCourses::default(),
            })
        })
        .collect()
}

/// The opening of an edge between its faces in radians, the same within its tolerance by the lever along the edge.
///
/// # Returns
/// The opening at the middle; empty for an edge without one, which is open, slit or somewhere smooth.
///
/// # Errors
/// `()` where the opening changes along the edge by more than its tolerance at the distance `lever`.
///
/// # Cost
/// [`CONVEXITY_SAMPLES`] openings.
fn opening(edge: EdgeRef<'_>, lever: f64) -> Result<Option<f64>, ()> {
    if edge.lanes().count() != 2 || edge.is_slit() {
        return Ok(None);
    }
    let angle = |t: f64| match edge.convexity(t) {
        Convexity::Convex(angle) | Convexity::Concave(angle) => Some(angle),
        Convexity::Smooth => None,
    };
    let Some(middle) = angle((edge.t0() + edge.t1()) / 2.0) else {
        return Ok(None);
    };
    for t in part_bounds(edge.t0(), edge.t1(), CONVEXITY_SAMPLES - 1) {
        let Some(at) = angle(t) else {
            return Ok(None);
        };
        match compare_with_tolerance(at * lever, middle * lever, edge.tolerance()) {
            Comparison::Within => {}
            Comparison::Less | Comparison::Greater => return Err(()),
        }
    }
    Ok(Some(middle))
}

/// The number of an opening: the first in `known` that agrees with it within `tolerance` at the distance `lever`, so
/// that the openings of edges of one chain give one cross section, not one per rounding error; else the opening itself,
/// which joins `known`.
fn settled(known: &mut Vec<f64>, opening: f64, lever: f64, tolerance: f64) -> f64 {
    for &number in known.iter() {
        match compare_with_tolerance(opening * lever, number * lever, tolerance) {
            Comparison::Within => return number,
            Comparison::Less | Comparison::Greater => {}
        }
    }
    known.push(opening);
    opening
}

/// Unit directions into the two supports at `t`, left and right when looking along the Edge from outside
/// the material. The inward vectors include the speed of the Edge parameterization. Without two regular
/// directions or a distinct side there is no frame for the parameter marks.
pub(crate) fn support_directions(edge: EdgeRef<'_>, t: f64) -> Option<[Vec3; 2]> {
    let mut lanes = edge.lanes();
    let (a, b) = (lanes.next()?, lanes.next()?);
    let outside = (a.normal(t) + b.normal(t)).normalized()?;
    let left = outside.cross(edge.tangent(t)).normalized()?;
    let (a, b) = (a.inward(t).normalized()?, b.inward(t).normalized()?);
    match classify(a.dot(left), ANGULAR_RESOLUTION) {
        Comparison::Greater => Some([a, b]),
        Comparison::Less => Some([b, a]),
        Comparison::Within => None,
    }
}

/// The locations of the numbers of `measure` in the set `set` whose first target hit `hit`.
fn measure_locations(world: &World, hit: Located, set: usize, measure: ChamferMeasure) -> Vec<ParameterLocation> {
    let edge = match hit {
        Located::Edge(edge) => Some(edge),
        Located::Face(face) => world.face(face).lanes().next().map(|l| l.edge().id()),
        other => panic!("a reference to an edge or a face hit {other:?}"),
    };
    let Some(edge): Option<EdgeId> = edge else {
        return Vec::new();
    };
    let edge = world.edge(edge);
    if let ChamferMeasure::Equal { .. } = measure {
        return between_faces(world, hit)
            .map(|geometry| ParameterLocation {
                parameter: FeatureParameter::ChamferFirst(set),
                geometry,
            })
            .into_iter()
            .collect();
    }
    let t = (edge.t0() + edge.t1()) / 2.0;
    let Some([left, right]) = support_directions(edge, t) else {
        return Vec::new();
    };
    let [near, far] = if measure.flip() { [right, left] } else { [left, right] };
    let at = edge.point(t);
    let mut locations = vec![ParameterLocation {
        parameter: FeatureParameter::ChamferFirst(set),
        geometry: ParameterGeometry::linear(at, far, 1.0),
    }];
    if let ChamferMeasure::TwoOffsets { .. } = measure {
        locations.push(ParameterLocation {
            parameter: FeatureParameter::ChamferSecond(set),
            geometry: ParameterGeometry::linear(at, near, 1.0),
        });
    }
    if let (ChamferMeasure::OffsetAngle { .. }, Ok(Some(opening))) = (measure, opening(edge, measure.lever()))
        && let Some(geometry) = angle_geometry(measure, opening, at, near, far)
    {
        locations.push(ParameterLocation {
            parameter: FeatureParameter::ChamferAngle(set),
            geometry,
        });
    }
    locations
}

/// The circle of the angle of `measure` at an edge at `at` with the given opening, whose supports leave it along
/// `near` and `far`: about the contact on the support along `far`, where the value 0 lies at the edge and the value
/// grows towards the other support. Empty if the angle does not fit the opening.
fn angle_geometry(measure: ChamferMeasure, opening: f64, at: Vec3, near: Vec3, far: Vec3) -> Option<ParameterGeometry> {
    let [offset_near, offset_far] = measure.unflipped_offsets(opening)?;
    let contact = (offset_near - offset_far * cos(opening)) / sin(opening);
    let center = at + far * contact;
    let axis = (-far).cross(near).normalized()?;
    ParameterGeometry::angular(center, axis, -far * contact, 1.0)
}
