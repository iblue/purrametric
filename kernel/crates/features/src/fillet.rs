//! The fillet feature: rounds edges of one or more bodies with a radius per set, constant or with courses of the cross
//! section between control places. The operation is the blend; the feature collects the edges, resolves the control
//! places, splits the edges by body and gives the names.

use std::cmp::Ordering;
use std::collections::BTreeMap;
use std::sync::Arc;

use pm_expression::NumberKind;
use pm_geometry::{BlendSection, Law};
use pm_naming::{EntityKind, Name, Reference};
use pm_numerics::{Vec3, compare_exact};
pub use pm_operations::Transition;
use pm_operations::prelude::*;
use pm_operations::{
    BlendCell, BlendChainSpec, BlendError, BlendFailure, BlendOptions, Control, ControlRef, CourseKind, OlderRounds,
    OverflowPolicy, Propagation, SectionCourses,
};
use pm_topology::{EdgeId, VertexId, World};

use crate::Located;
use crate::blend_targets::{
    Chosen, TargetEdge, between_faces, between_faces_at, blend_each_body, blend_failure, by_body, cell_name, collect,
    resolve_target,
};
use crate::error::{FeatureError, OperationKind, ParameterError};
use crate::feature::FeatureHeader;
use crate::parameter::{FeatureParameter, NumberSlot, ParameterLocation};
use crate::reference::{Need, ReferenceError};
use crate::regeneration::Regeneration;

/// A set of edges rounded with one radius, or with courses of its cross section between control places.
///
/// Invariant: none beyond its fields; the radius and the controls are checked when the feature regenerates.
#[derive(Clone, Debug, PartialEq)]
pub struct FilletSet {
    /// Edges, or faces whose edges are rounded; each resolved with [`Need::Many`].
    pub targets: Vec<Reference>,
    /// The radius, greater than 0: the value of a run of the set without a control place of the size.
    pub radius: f64,
    /// The control places of the courses of the set, in the order the user added them; empty for a constant set.
    pub controls: Vec<FilletControl>,
}

/// A control of the courses of a set: its place and the values of the cross section there.
///
/// Invariant: none beyond its fields; checked when the feature regenerates (at least one value, a size not below 0,
/// a rho in (0, 1), a fraction in (0, 1)).
#[derive(Clone, Debug, PartialEq)]
pub struct FilletControl {
    /// Where on the edges of the set.
    pub place: ControlPlace,
    /// The radius there, at least 0; none: the course of the radius has no control here.
    pub size: Option<f64>,
    /// The rho of a conic there, in (0, 1); none: the course of the rho has no control here. Kept and not read for a
    /// circular cross section.
    pub rho: Option<f64>,
}

/// A place on the edges of a set, or on an edge its run propagates to, that the courses take a value at.
#[derive(Clone, Debug, PartialEq)]
pub enum ControlPlace {
    /// A vertex of an edge of the run.
    Vertex(Reference),
    /// A place inside the edge `edge` as the user picked it: the share `fraction` of its arc length from the vertex
    /// `from`. Where an earlier feature split the edge, the share of all its pieces from `from`.
    Along {
        /// The edge, resolved with [`Need::Many`].
        edge: Reference,
        /// The vertex the share is measured from, an end of the edge; none on a ring edge, measured from the start of
        /// the range of its curve.
        from: Option<Reference>,
        /// The share of the arc length from `from`, in (0, 1).
        fraction: f64,
    },
}

/// The fraction of a new control place inside an edge: the middle of the edge.
pub const DEFAULT_CONTROL_FRACTION: f64 = 0.5;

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
    /// assert_eq!(conic, BlendSection::Conic { radius: Law::Constant(2.0), rho: Law::Constant(0.5) });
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
                    rho: Law::Constant(rho),
                })
            }
        }
    }
}

/// Edges rounded with a radius per set, constant or with courses between control places.
///
/// Invariant: at least one set. Established by [`FilletFeature::new`].
#[derive(Clone, Debug, PartialEq)]
pub struct FilletFeature {
    header: FeatureHeader,
    sets: Vec<FilletSet>,
    propagation: Propagation,
    overflow: Overflow,
    cross_section: FilletCrossSection,
    transition: Transition,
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
            transition: Transition::default(),
        }
    }

    /// The fillet with `transition` as the way every course goes between two control places;
    /// [`Transition::Straight`] by default.
    #[must_use]
    pub fn with_transition(mut self, transition: Transition) -> FilletFeature {
        self.transition = transition;
        self
    }

    /// How every course goes between two control places ([`FilletFeature::with_transition`]).
    pub fn transition(&self) -> Transition {
        self.transition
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

    /// The numbers the fillet has as it is, to read or write: the radius of every set by its index; per control,
    /// addressed by the index of its set and its own index, its radius where it gives one, its rho where it gives one
    /// on a conic cross section (a share) and the fraction of a place inside an edge (a share), each kind for all
    /// controls before the next; then the place of the shoulder of a conic cross section, a share.
    pub(crate) fn numbers(&mut self) -> Vec<(FeatureParameter, NumberSlot<'_>)> {
        let conic = matches!(self.cross_section, FilletCrossSection::Conic { .. });
        let mut radii = Vec::new();
        let (mut sizes, mut rhos, mut fractions) = (Vec::new(), Vec::new(), Vec::new());
        for (set, s) in self.sets.iter_mut().enumerate() {
            radii.push((FeatureParameter::Radius(set), NumberSlot::length(&mut s.radius)));
            for (c, control) in s.controls.iter_mut().enumerate() {
                if let Some(size) = control.size.as_mut() {
                    sizes.push((FeatureParameter::ControlSize(set, c), NumberSlot::length(size)));
                }
                if let Some(rho) = control.rho.as_mut().filter(|_| conic) {
                    rhos.push((
                        FeatureParameter::ControlRho(set, c),
                        NumberSlot::Real(NumberKind::Percent, rho),
                    ));
                }
                if let ControlPlace::Along { fraction, .. } = &mut control.place {
                    fractions.push((
                        FeatureParameter::ControlFraction(set, c),
                        NumberSlot::Real(NumberKind::Percent, fraction),
                    ));
                }
            }
        }
        let mut numbers: Vec<(FeatureParameter, NumberSlot<'_>)> =
            radii.into_iter().chain(sizes).chain(rhos).chain(fractions).collect();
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

    /// The targets of all sets, set by set, then the references of the control places, set by set and control by
    /// control: a vertex, or an edge and the vertex its fraction is measured from.
    pub fn references(&self) -> Vec<&Reference> {
        let targets = self.sets.iter().flat_map(|s| &s.targets);
        let places = self.sets.iter().flat_map(|s| &s.controls).flat_map(|c| match &c.place {
            ControlPlace::Vertex(v) => vec![v],
            ControlPlace::Along { edge, from, .. } => std::iter::once(edge).chain(from).collect(),
        });
        targets.chain(places).collect()
    }

    /// Replaces the reference at `index` (in the order of [`FilletFeature::references`]).
    ///
    /// # Preconditions
    /// `index` is below the number of references.
    pub(crate) fn set_reference(&mut self, index: usize, reference: Reference) {
        let (targets, controls): (Vec<_>, Vec<_>) =
            self.sets.iter_mut().map(|s| (&mut s.targets, &mut s.controls)).unzip();
        let places = controls.into_iter().flatten().flat_map(|c| match &mut c.place {
            ControlPlace::Vertex(v) => vec![v],
            ControlPlace::Along { edge, from, .. } => std::iter::once(edge).chain(from).collect(),
        });
        let slot = targets
            .into_iter()
            .flatten()
            .chain(places)
            .nth(index)
            .unwrap_or_else(|| panic!("the fillet has no reference at {index}"));
        *slot = reference;
    }

    /// The checks of the values of the controls (step 1 of [`FilletFeature::regenerate`]): at least one value per
    /// control, a size not below 0, the rho of a conic in (0, 1), a fraction in (0, 1), and no two controls of a set
    /// at one place.
    ///
    /// # Errors
    /// [`ParameterError::ControlWithoutValue`], [`ParameterError::LengthNegative`],
    /// [`ParameterError::ConicShapeOutOfRange`], [`ParameterError::ControlFractionOutOfRange`],
    /// [`ParameterError::ControlsCoincide`].
    ///
    /// # Cost
    /// O(controls²) per set.
    fn check_controls(&self) -> Result<(), ParameterError> {
        let conic = matches!(self.cross_section, FilletCrossSection::Conic { .. });
        let below = |value: f64, bound: f64| {
            value.is_nan()
                || compare_exact(value, bound, "a number as the user gave it, against its rule") == Ordering::Less
        };
        for (set, s) in self.sets.iter().enumerate() {
            for (index, control) in s.controls.iter().enumerate() {
                if control.size.is_none() && control.rho.is_none() {
                    return Err(ParameterError::ControlWithoutValue { set, control: index });
                }
                if let Some(size) = control.size.filter(|&size| below(size, 0.0)) {
                    return Err(ParameterError::LengthNegative { length: size });
                }
                if let Some(rho) = control.rho.filter(|_| conic) {
                    FilletCrossSection::Conic { rho }.section(s.radius)?;
                }
                if let ControlPlace::Along { fraction, .. } = control.place {
                    let inside = !below(fraction, 0.0)
                        && compare_exact(fraction, 0.0, "a fraction as the user gave it, against its rule")
                            == Ordering::Greater
                        && compare_exact(fraction, 1.0, "a fraction as the user gave it, against its rule")
                            == Ordering::Less;
                    if !inside {
                        return Err(ParameterError::ControlFractionOutOfRange { fraction });
                    }
                }
                if let Some(other) = s.controls[..index].iter().position(|c| c.place == control.place) {
                    return Err(ParameterError::ControlsCoincide {
                        set,
                        controls: vec![other, index],
                    });
                }
            }
        }
        Ok(())
    }

    /// The control places of every set resolved to the objects of `ctx`'s input (step 2 of
    /// [`FilletFeature::regenerate`]): a vertex control to its vertex, a control inside an edge to the edges the edge
    /// became, in order from the vertex its fraction is measured from, which is an end of the first of them.
    ///
    /// # Errors
    /// [`FeatureError::Reference`] for a reference that does not resolve, and with [`ReferenceError::Ambiguous`] for the
    /// edges of a control that form no path from its vertex.
    ///
    /// # Cost
    /// Per control the resolution of its references; O(edges²) of an edge split into pieces.
    fn resolve_controls(
        &self,
        ctx: &mut Regeneration<'_>,
    ) -> Result<Vec<Vec<pm_operations::ControlPlace>>, FeatureError> {
        let mut index: usize = self.sets.iter().map(|s| s.targets.len()).sum();
        let mut next = || {
            index += 1;
            index - 1
        };
        let mut sets = Vec::with_capacity(self.sets.len());
        for s in &self.sets {
            let mut places = Vec::with_capacity(s.controls.len());
            for control in &s.controls {
                let vertex = |ctx: &mut Regeneration<'_>, index: usize| -> Result<VertexId, FeatureError> {
                    match ctx.resolve(index, EntityKind::Vertex, Need::One)?.hits[..] {
                        [Located::Vertex(v)] => Ok(v),
                        _ => Err(FeatureError::Reference(index, ReferenceError::WrongKind)),
                    }
                };
                places.push(match &control.place {
                    ControlPlace::Vertex(_) => pm_operations::ControlPlace::Vertex(vertex(ctx, next())?),
                    ControlPlace::Along { from, fraction, .. } => {
                        let at = next();
                        let edges: Vec<EdgeId> = ctx
                            .resolve(at, EntityKind::Edge, Need::Many)?
                            .hits
                            .iter()
                            .filter_map(|hit| match *hit {
                                Located::Edge(e) => Some(e),
                                _ => None,
                            })
                            .collect();
                        let from = match from {
                            Some(_) => Some(vertex(ctx, next())?),
                            None => None,
                        };
                        let path = path_from(ctx.input().world(), edges, from)
                            .ok_or(FeatureError::Reference(at, ReferenceError::Ambiguous))?;
                        pm_operations::ControlPlace::Along {
                            path,
                            from,
                            fraction: *fraction,
                        }
                    }
                });
            }
            sets.push(places);
        }
        Ok(sets)
    }

    /// The courses of the set `set` for the blend, with its resolved control places `places`: the size where a
    /// control has one, the rho of a conic where it has one; with them, per entry of each course the index of its
    /// control in the set.
    fn courses_of(&self, set: usize, places: &[pm_operations::ControlPlace]) -> (SectionCourses, [Vec<usize>; 2]) {
        let conic = matches!(self.cross_section, FilletCrossSection::Conic { .. });
        let controls = &self.sets[set].controls;
        let course = |value: &dyn Fn(&FilletControl) -> Option<f64>| -> (Vec<Control>, Vec<usize>) {
            controls
                .iter()
                .zip(places)
                .enumerate()
                .filter_map(|(i, (c, place))| {
                    let value = value(c)?;
                    Some((
                        Control {
                            place: place.clone(),
                            value,
                        },
                        i,
                    ))
                })
                .unzip()
        };
        let (size, size_index) = course(&|c| c.size);
        let (rho, rho_index) = if conic {
            course(&|c| c.rho)
        } else {
            (Vec::new(), Vec::new())
        };
        (
            SectionCourses {
                size,
                rho,
                transition: self.transition,
            },
            [size_index, rho_index],
        )
    }

    /// Regenerates the fillet:
    ///
    /// 1. **Radii and cross section:** a radius not above 0 in a set is an error, and so is the `rho` of a conic outside
    ///    (0, 1) ([`FilletCrossSection::section`]); the values of the controls are checked
    ///    ([`FilletFeature::check_controls`]).
    /// 2. **Resolving** every reference with [`Need::Many`]: the hits of a reference to an edge are chosen edges
    ///    (explicit), the edges of all loops of the faces of a reference to a face are taken along. Any other kind is
    ///    [`ReferenceError::WrongKind`].
    /// 3. **Merging:** per edge its radius and whether it is explicit in one of the sets; the same edge in two sets
    ///    with different radii or controls is an error, with the same it counts once. The control places resolve to
    ///    vertices and paths of edges ([`FilletFeature::resolve_controls`]), and each set gives its courses
    ///    ([`SectionCourses`]): the sizes, the rhos of a conic and the transition of the feature.
    /// 4. **By body:** the body of every edge through one of its faces; bodies and the edges in each by the order of
    ///    their names, so that the order of the chains does not depend on IDs.
    /// 5. **Per body** one blend, a chain per edge with its radius in the cross section of the fillet and the courses of
    ///    its set; a failure that names a control names the vertex or the edges of its place; edges taken along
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
    /// [`ParameterError::LengthNotPositive`] for a radius; [`ParameterError::ConicShapeOutOfRange`]; those of
    /// [`FilletFeature::check_controls`]; [`FeatureError::Reference`] for a target or a control place;
    /// [`ParameterError::EdgeInTwoSets`]; [`FeatureError::Operation`] with the error of a blend;
    /// [`ParameterError::NothingToBlend`].
    ///
    /// # Cost
    /// O(lanes of the faces hit + edges hit) to collect, a walk of four handles per edge to its body; the blends.
    pub fn regenerate(&self, ctx: &mut Regeneration<'_>) -> Result<(), FeatureError> {
        let prepared = self.prepared(ctx)?;
        let options = self.options();
        let creator = ctx.creator().clone();
        let Prepared { edges, courses, .. } = &prepared;
        blend_each_body(ctx, edges.clone(), |ctx, body, edges| {
            let chains = self.chain_specs(&edges, courses);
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
                .map_err(|failure| prepared.failure(ctx.input().world(), &edges, failure.error))?
                .faces)
        })
    }

    /// Steps 1 to 3 of [`FilletFeature::regenerate`]: the values checked, the targets and control places resolved.
    ///
    /// # Errors
    /// Those of steps 1 to 3 of [`FilletFeature::regenerate`].
    fn prepared(&self, ctx: &mut Regeneration<'_>) -> Result<Prepared, FeatureError> {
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
        self.check_controls().map_err(FeatureError::Parameter)?;
        // The measure of an edge is the radius of its set and the set itself, whose controls it takes.
        let edges = collect(
            ctx,
            self.sets
                .iter()
                .enumerate()
                .map(|(i, s)| (s.targets.as_slice(), (s.radius, i))),
            |(a, i), (b, j)| {
                compare_exact(
                    a,
                    b,
                    "radii as the user gave them: an edge in two sets with the same number has one radius",
                ) == Ordering::Equal
                    && self.sets[i].controls == self.sets[j].controls
            },
        )?;
        let places = self.resolve_controls(ctx)?;
        let courses = (0..self.sets.len())
            .map(|set| self.courses_of(set, &places[set]))
            .collect();
        Ok(Prepared { edges, places, courses })
    }

    /// The options of every blend of the fillet: its propagation and the policy of its overflow.
    fn options(&self) -> BlendOptions {
        BlendOptions {
            propagation: self.propagation,
            overflow: self.overflow.policy(),
            ..BlendOptions::default()
        }
    }

    /// The chains of the blend of one body: one per edge of `edges`, with its radius in the cross section of the fillet
    /// and the courses of its set from `courses`, passing over an unblendable edge that is not explicit.
    fn chain_specs(
        &self,
        edges: &[TargetEdge<(f64, usize)>],
        courses: &[(SectionCourses, [Vec<usize>; 2])],
    ) -> Vec<BlendChainSpec> {
        edges
            .iter()
            .map(|&(_, edge, chosen)| BlendChainSpec {
                edges: vec![edge],
                section: Arc::new(
                    self.cross_section
                        .section(chosen.measure.0)
                        .expect("the cross section was checked for every radius of the sets"),
                ),
                skip_unblendable: !chosen.explicit,
                courses: courses[chosen.measure.1].0.clone(),
            })
            .collect()
    }

    /// The control places of the courses in `ctx`'s input, for an application to show and to let the user pick
    /// ([`crate::Feature::fillet_markers`]): every vertex of an edge with courses that the fillet would round, on its
    /// runs and at control places inside edges, with its set, the control there and the size there
    /// ([`OperationsWorld::course_markers`]); empty for a fillet without controls.
    ///
    /// # Errors
    /// Those of steps 1 to 3 of [`FilletFeature::regenerate`]; [`FeatureError::Operation`] with an error of phase A of a
    /// blend.
    ///
    /// # Cost
    /// Steps 1 to 3 of [`FilletFeature::regenerate`], and per body with courses phase A of its blend on a copy of the
    /// world.
    pub fn markers(&self, ctx: &mut Regeneration<'_>) -> Result<Vec<ControlMarker>, FeatureError> {
        if self.sets.iter().all(|s| s.controls.is_empty()) {
            return Ok(Vec::new());
        }
        let prepared = self.prepared(ctx)?;
        let options = self.options();
        let mut markers = Vec::new();
        for (body, edges) in by_body(ctx, prepared.edges.clone()) {
            let chains = self.chain_specs(&edges, &prepared.courses);
            if chains.iter().all(|c| c.courses.is_constant()) {
                continue;
            }
            let world = ctx.input().world();
            let found = world
                .course_markers(body, &chains, &options)
                .map_err(|error| prepared.failure(world, &edges, error))?;
            markers.extend(found.into_iter().map(|m| {
                let (set, control) = match m.controls.first() {
                    Some(&r) => prepared.control(&edges, r),
                    None => (edges[m.spec].2.measure.1, None),
                };
                ControlMarker {
                    set,
                    control,
                    point: m.point,
                    vertex: m.vertex.and_then(|v| world.vertex_name(v)),
                    size: m.size,
                }
            }));
        }
        Ok(markers)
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
    /// The size of every control with one as [`FeatureParameter::ControlSize`], on the same line at its place: inside
    /// an edge at its parameter there, at a vertex on the first edge of the set that ends there (none where only an edge
    /// that propagation adds ends there). Without valid controls, only the radii.
    ///
    /// # Errors
    /// [`FeatureError::Reference`] for the first target of a set.
    ///
    /// # Cost
    /// Per set the resolution of its first target and one evaluation per lane of its edge; with controls, steps 1 to 3
    /// of [`FilletFeature::regenerate`] and per control an evaluation per lane of its edge.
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
        if self.sets.iter().all(|s| s.controls.is_empty()) {
            return Ok(locations);
        }
        // A handle needs the controls placed; where they fail to, the feature fails as well and shows its error.
        let Ok(prepared) = self.prepared(ctx) else {
            return Ok(locations);
        };
        let world = ctx.input().world();
        for (set, s) in self.sets.iter().enumerate() {
            for (control, (c, place)) in s.controls.iter().zip(&prepared.places[set]).enumerate() {
                if c.size.is_none() {
                    continue;
                }
                let at = match place {
                    pm_operations::ControlPlace::Vertex(v) => prepared
                        .edges
                        .iter()
                        .filter(|(_, chosen)| chosen.measure.1 == set)
                        .find_map(|(&e, _)| {
                            let edge = world.edge(e);
                            [(edge.start(), edge.t0()), (edge.end(), edge.t1())]
                                .into_iter()
                                .find(|(end, _)| end.is_some_and(|end| end.id() == *v))
                                .map(|(_, t)| (e, t))
                        }),
                    along => along.inside_edge(world).ok().flatten(),
                };
                if let Some(geometry) = at.and_then(|(e, t)| between_faces_at(world, e, t)) {
                    locations.push(ParameterLocation {
                        parameter: FeatureParameter::ControlSize(set, control),
                        geometry,
                    });
                }
            }
        }
        Ok(locations)
    }
}

/// What steps 1 to 3 of [`FilletFeature::regenerate`] give: the edges with their radius and set, and per set its
/// control places and courses.
///
/// Invariant: `places` and `courses` have an entry per set; per set the indices of its courses are indices of its
/// controls and of `places`. Established by [`FilletFeature::prepared`].
struct Prepared {
    /// The edges with their measure: the radius and the index of the set.
    edges: BTreeMap<EdgeId, Chosen<(f64, usize)>>,
    /// Per set the places of its controls, resolved.
    places: Vec<Vec<pm_operations::ControlPlace>>,
    /// Per set its courses, and per course the index of the control of each of its entries.
    courses: Vec<(SectionCourses, [Vec<usize>; 2])>,
}

impl Prepared {
    /// The set and the index of the control in it of the control `r` of a blend whose specs are those of `edges`, an
    /// edge each.
    fn control(&self, edges: &[TargetEdge<(f64, usize)>], r: ControlRef) -> (usize, Option<usize>) {
        let set = edges[r.spec].2.measure.1;
        let course = match r.course {
            CourseKind::Size => 0,
            CourseKind::Rho => 1,
        };
        (set, Some(self.courses[set].1[course][r.index]))
    }

    /// The error of the fillet for the error `error` of a blend whose specs are those of `edges` ([`blend_failure`]),
    /// a control of a course named by the vertex or the edges of its place in `world`, the input of the blend.
    fn failure(&self, world: &World, edges: &[TargetEdge<(f64, usize)>], error: BlendError) -> FeatureError {
        let place = |r: ControlRef| match self.control(edges, r) {
            (set, Some(index)) => place_names(world, &self.places[set][index]),
            (_, None) => Vec::new(),
        };
        let named = match &error {
            BlendError::ControlOffRun(r) => Some(place(*r)),
            BlendError::ControlsCoincide(a, b) => Some([place(*a), place(*b)].concat()),
            _ => None,
        };
        let mut failure = blend_failure(world, error);
        if let (Some(objects), FeatureError::Operation(operation)) = (named, &mut failure) {
            operation.objects = objects;
        }
        failure
    }
}

/// A control place of a fillet as an application shows it ([`FilletFeature::markers`]).
///
/// Invariant: none beyond its fields.
#[derive(Clone, Debug, PartialEq)]
pub struct ControlMarker {
    /// The index of the set.
    pub set: usize,
    /// The index of the control in the set placed there; none for a vertex of a run without one.
    pub control: Option<usize>,
    /// The point of the place.
    pub point: Vec3,
    /// The name of the vertex there in the input of the fillet; none at a place inside an edge.
    pub vertex: Option<Name>,
    /// The size of the round there.
    pub size: f64,
}

/// The edges `edges` of a control inside an edge in order from the vertex `from`, each continuing the one before at a
/// common vertex, the first with `from` as an end; a single edge as it is where `from` is none. None where they form no
/// such path.
///
/// # Cost
/// O(edges²).
fn path_from(world: &World, mut edges: Vec<EdgeId>, from: Option<VertexId>) -> Option<Vec<EdgeId>> {
    let ends = |e: EdgeId| {
        let x = world.edge(e);
        [x.start().map(|v| v.id()), x.end().map(|v| v.id())]
    };
    let Some(mut at) = from else {
        return (edges.len() == 1).then_some(edges);
    };
    let mut path = Vec::with_capacity(edges.len());
    while !edges.is_empty() {
        let next = edges.iter().position(|&e| ends(e).contains(&Some(at)))?;
        let e = edges.remove(next);
        let [start, end] = ends(e);
        at = if start == Some(at) { end } else { start }?;
        path.push(e);
    }
    Some(path)
}

/// The names of the place of a control in `world`: its vertex, or the edges of its path.
fn place_names(world: &World, place: &pm_operations::ControlPlace) -> Vec<Name> {
    match place {
        pm_operations::ControlPlace::Vertex(v) => world.vertex_name(*v).into_iter().collect(),
        pm_operations::ControlPlace::Along { path, .. } => path.iter().filter_map(|&e| world.edge_name(e)).collect(),
    }
}
