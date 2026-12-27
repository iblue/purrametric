//! The fillet feature: rounds edges of one or more bodies with a size per set (a radius or a chord width), constant or
//! with courses of the cross section between control places, with a circular, conic or curvature-continuous cross
//! section. The operation is the blend; the feature collects the edges, resolves the control places, splits the edges
//! by body and gives the names.

use std::cell::Cell;
use std::cmp::Ordering;
use std::collections::BTreeMap;
use std::sync::Arc;

use pm_expression::NumberKind;
use pm_geometry::{BallCurve, BallSize, BlendSection, Law, curvature_spring_ratio};
use pm_naming::{EntityKind, Name, Reference};
use pm_numerics::{Vec3, compare_exact, larger_exact};
pub use pm_operations::Transition;
use pm_operations::prelude::*;
use pm_operations::{
    BlendCell, BlendChainSpec, BlendError, BlendFailure, BlendOptions, BlendResult, Control, ControlRef, CourseKind,
    OlderRounds, OverflowPolicy, Propagation, SectionCourses,
};
use pm_oriented_geometry::prelude::*;
use pm_topology::{BodyId, EdgeId, VertexId, World};

use crate::Located;
use crate::blend_targets::{
    Chosen, TargetEdge, between_faces, between_faces_at, blend_each_body, blend_failure, by_body, cell_name, collect,
    middle_of_hit, resolve_target,
};
use crate::error::{FeatureError, OperationKind, ParameterError};
use crate::feature::FeatureHeader;
use crate::held_references::{HoldsReferences, feature_accessors, holds_references};
use crate::parameter::{FeatureParameter, NumberSlot, ParameterLocation};
use crate::reference::{Need, ReferenceError};
use crate::regeneration::Regeneration;

/// A set of edges rounded with one size, or with courses of its cross section between control places.
///
/// Invariant: none beyond its fields; the size and the controls are checked when the feature regenerates.
#[derive(Clone, Debug, PartialEq)]
pub struct FilletSet {
    /// Edges, or faces whose edges are rounded; each resolved with [`Need::Many`].
    pub targets: Vec<Reference>,
    /// The size, greater than 0, as the fillet measures it ([`SizeKind`]): the radius or the chord width; the value of
    /// a run of the set without a control place of the size.
    pub size: f64,
    /// The control places of the courses of the set, in the order the user added them; empty for a constant set.
    pub controls: Vec<FilletControl>,
}

/// A control of the courses of a set: its place and the values of the cross section there.
///
/// Invariant: none beyond its fields; checked when the feature regenerates (at least one value, a size not below 0,
/// a rho in (0, 1), a fraction in (0, 1), on a ring edge in [0, 1)).
#[derive(Clone, Debug, PartialEq)]
pub struct FilletControl {
    /// Where on the edges of the set.
    pub place: ControlPlace,
    /// The size there (the radius or the chord width, as the fillet measures it), at least 0; none: the course of the
    /// size has no control here.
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
        /// The share of the arc length from `from`, in (0, 1); on a ring edge (without `from`) in [0, 1), 0 at the
        /// start of the range of its curve, a place inside the ring like any other.
        fraction: f64,
    },
}

holds_references!(ControlPlace:
    ControlPlace::Vertex(vertex) => [vertex],
    ControlPlace::Along { edge, from, .. } => [edge, from],
);
holds_references!(FilletControl { place });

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
    /// The defaults of the blend: in the middle of the chain a cliff edge over an overflowed edge of the opposite
    /// convexity, and over the edge of a support narrower than the reach of the ball along the whole piece where such
    /// a cliff edge can be built (the round of the edge of a block wider than the face beside it), a notch otherwise;
    /// the default.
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

/// The least share of the turn of a curvature-continuous cross section that its transitions take
/// ([`FilletCrossSection::Curvature`]): the lower end of the range of the earlier application, kept so that its files
/// keep their meaning. Below it each transition turns by less than a twentieth of the section.
pub const CURVATURE_SHAPE_MIN: f64 = 0.1;

/// The largest share of the turn of a curvature-continuous cross section that its transitions take: the whole turn,
/// where the middle arc has the length zero; beyond it the middle would turn backwards.
pub const CURVATURE_SHAPE_MAX: f64 = 1.0;

/// The share of the turn of a new curvature-continuous cross section that its transitions take: half of it, the default
/// of the earlier application.
pub const DEFAULT_CURVATURE_SHAPE: f64 = 0.5;

/// The cross section of the rounds of a fillet, the same for all its sets.
///
/// Supplement to the fillet of the architecture, which rounds with the ball alone: systems on the market offer the
/// conic and the curvature-continuous section as well (e.g. Circular, Conic with a value rho, Curvature continuous).
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub enum FilletCrossSection {
    /// The arc of the rolling ball; the default.
    #[default]
    Circular,
    /// The conic arc between the contact points of the same ball, tangent to both supports there, its shoulder at the
    /// fraction `rho` from the middle of the contact points towards the apex where the tangents meet: an ellipse below
    /// 1/2, a parabola at 1/2, a hyperbola above ([`pm_geometry::BallCurve::Conic`]).
    Conic {
        /// The place of the shoulder, strictly between 0 and 1; checked when the feature regenerates.
        rho: f64,
    },
    /// Two transitions and a middle arc between the springs, meeting the supports there without a jump in curvature
    /// ([`pm_geometry::BallCurve::Curvature`]). The radius of a set is that of the middle where the faces meet at a
    /// right angle; the springs are the contact points of the ball of that radius times q(shape)
    /// ([`curvature_spring_ratio`]), farther out than those of a circular round.
    Curvature {
        /// The share of the turn of the section that the transitions take, in [`CURVATURE_SHAPE_MIN`,
        /// `CURVATURE_SHAPE_MAX`]; checked when the feature regenerates.
        shape: f64,
        /// Whether the rate of the curvature is continuous too (G3).
        g3: bool,
    },
}

/// What the size of the sets of a fillet measures, the same for all its sets.
///
/// Supplement to the fillet of the architecture, which rounds with the radius alone: systems on the market offer the
/// chord width as well (e.g. a radius or a chord length).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum SizeKind {
    /// The radius of the rolling ball; the default.
    #[default]
    Radius,
    /// The distance between the contact lines of the band: the ball at a place is the one whose contact points lie that
    /// far apart ([`BallSize::Width`]).
    ChordWidth,
}

impl SizeKind {
    /// What fixes the ball of a set of the size `size`.
    ///
    /// # Cost
    /// O(1).
    ///
    /// # Examples
    /// ```
    /// use pm_features::SizeKind;
    /// use pm_geometry::{BallSize, Law};
    ///
    /// assert_eq!(SizeKind::ChordWidth.ball(2.0), BallSize::Width(Law::Constant(2.0)));
    /// ```
    pub fn ball(self, size: f64) -> BallSize {
        match self {
            SizeKind::Radius => BallSize::Radius(Law::Constant(size)),
            SizeKind::ChordWidth => BallSize::Width(Law::Constant(size)),
        }
    }
}

impl FilletCrossSection {
    /// The factor from a size of the fillet to the size of the ball of its section: for the curvature-continuous
    /// section measured by its radius, the radius of its middle at a right angle, q(shape), the spring ball
    /// ([`curvature_spring_ratio`]); 1 otherwise, where the size is that of the ball or its chord width fixes it. The
    /// one conversion of a size of the feature, of its sets and of its controls alike.
    ///
    /// # Preconditions
    /// The shape of a curvature-continuous section lies in its range.
    ///
    /// # Cost
    /// One layout of the section for the curvature-continuous section by its radius; O(1) otherwise.
    ///
    /// # Examples
    /// ```
    /// use pm_features::{FilletCrossSection, SizeKind};
    ///
    /// let curvature = FilletCrossSection::Curvature { shape: 0.5, g3: false };
    /// assert!((curvature.ball_scale(SizeKind::Radius) - 1.416).abs() < 1e-3);
    /// assert_eq!(curvature.ball_scale(SizeKind::ChordWidth), 1.0);
    /// ```
    pub fn ball_scale(self, kind: SizeKind) -> f64 {
        match (self, kind) {
            (FilletCrossSection::Curvature { shape, .. }, SizeKind::Radius) => curvature_spring_ratio(shape),
            (FilletCrossSection::Circular | FilletCrossSection::Conic { .. }, SizeKind::Radius)
            | (_, SizeKind::ChordWidth) => 1.0,
        }
    }

    /// The cross section of the blend for a set of the size `size` measured as `kind` says, its ball scaled by
    /// [`FilletCrossSection::ball_scale`].
    ///
    /// # Errors
    /// [`ParameterError::ConicShapeOutOfRange`] for a conic whose `rho` lies outside (0, 1);
    /// [`ParameterError::CurvatureShapeOutOfRange`] for a curvature-continuous section whose shape lies outside
    /// [[`CURVATURE_SHAPE_MIN`], [`CURVATURE_SHAPE_MAX`]].
    ///
    /// # Examples
    /// ```
    /// use pm_features::{FilletCrossSection, SizeKind};
    /// use pm_geometry::{BlendSection, Law};
    ///
    /// let conic = FilletCrossSection::Conic { rho: 0.5 }.section(SizeKind::Radius, 2.0).expect("within (0, 1)");
    /// assert_eq!(conic, BlendSection::conic(Law::Constant(2.0), Law::Constant(0.5)));
    /// assert!(FilletCrossSection::Conic { rho: 1.0 }.section(SizeKind::Radius, 2.0).is_err());
    /// ```
    pub fn section(self, kind: SizeKind, size: f64) -> Result<BlendSection, ParameterError> {
        let curve = match self {
            FilletCrossSection::Circular => BallCurve::Arc,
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
                BallCurve::Conic {
                    rho: Law::Constant(rho),
                }
            }
            FilletCrossSection::Curvature { shape, g3 } => {
                let inside = !shape.is_nan()
                    && compare_exact(
                        shape,
                        CURVATURE_SHAPE_MIN,
                        "the shape of a curvature-continuous section as the user gave it, checked against its range",
                    ) != Ordering::Less
                    && compare_exact(
                        shape,
                        CURVATURE_SHAPE_MAX,
                        "the shape of a curvature-continuous section as the user gave it, checked against its range",
                    ) != Ordering::Greater;
                if !inside {
                    return Err(ParameterError::CurvatureShapeOutOfRange { shape });
                }
                BallCurve::Curvature { shape, g3 }
            }
        };
        Ok(BlendSection::Ball {
            size: kind.ball(size * self.ball_scale(kind)),
            curve,
        })
    }
}

/// Edges rounded with a size per set, constant or with courses between control places.
///
/// Invariant: at least one set. Established by [`FilletFeature::new`].
#[derive(Clone, Debug, PartialEq)]
pub struct FilletFeature {
    header: FeatureHeader,
    sets: Vec<FilletSet>,
    propagation: Propagation,
    overflow: Overflow,
    size_kind: SizeKind,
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

impl HoldsReferences for FilletFeature {
    fn visit<'a, F: FnMut(&'a Reference)>(&'a self, visit: &mut F) {
        for set in &self.sets {
            set.targets.visit(visit);
        }
        for set in &self.sets {
            set.controls.visit(visit);
        }
    }

    fn replace(&mut self, index: usize, reference: Reference) -> Result<(), (usize, Reference)> {
        let mut rest = (index, reference);
        for set in &mut self.sets {
            rest = match set.targets.replace(rest.0, rest.1) {
                Ok(()) => return Ok(()),
                Err(rest) => rest,
            };
        }
        for set in &mut self.sets {
            rest = match set.controls.replace(rest.0, rest.1) {
                Ok(()) => return Ok(()),
                Err(rest) => rest,
            };
        }
        Err(rest)
    }
}

feature_accessors!(
    /// The targets of all sets, set by set, then the references of the control places, set by set and control by
    /// control: a vertex, or an edge and the vertex its fraction is measured from.
    FilletFeature
);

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
            size_kind: SizeKind::default(),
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

    /// The fillet with `kind` as what the size of every set measures; [`SizeKind::Radius`] by default.
    #[must_use]
    pub fn with_size_kind(mut self, kind: SizeKind) -> FilletFeature {
        self.size_kind = kind;
        self
    }

    /// What the size of every set measures ([`FilletFeature::with_size_kind`]).
    pub fn size_kind(&self) -> SizeKind {
        self.size_kind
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

    /// The fillet with every set rounded with the size `size` and everything else kept (its name, targets,
    /// propagation, overflow, what the size measures, the cross section and whether it is suppressed), e.g. for a sweep
    /// of the size. A given size replaces an expression: the sizes follow no driver afterwards, the other numbers keep
    /// theirs. Fills a gap: the architecture changes a size only by editing the parameters of the feature.
    #[must_use]
    pub fn with_size(&self, size: f64) -> FilletFeature {
        let mut changed = self.clone();
        for set in &mut changed.sets {
            set.size = size;
        }
        let drivers = self
            .header
            .drivers()
            .iter()
            .filter(|(number, _)| !matches!(number, FeatureParameter::Size(_)))
            .cloned()
            .collect();
        changed.header.set_drivers(drivers);
        changed
    }

    /// The numbers the fillet has as it is, to read or write: the size of every set by its index; per control,
    /// addressed by the index of its set and its own index, its size where it gives one, its rho where it gives one
    /// on a conic cross section (a share) and the fraction of a place inside an edge (a share), each kind for all
    /// controls before the next; then the place of the shoulder of a conic cross section, or the shape of a
    /// curvature-continuous one, a share.
    pub(crate) fn numbers(&mut self) -> Vec<(FeatureParameter, NumberSlot<'_>)> {
        let conic = matches!(self.cross_section, FilletCrossSection::Conic { .. });
        let mut set_sizes = Vec::new();
        let (mut sizes, mut rhos, mut fractions) = (Vec::new(), Vec::new(), Vec::new());
        for (set, s) in self.sets.iter_mut().enumerate() {
            set_sizes.push((FeatureParameter::Size(set), NumberSlot::length(&mut s.size)));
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
        let mut numbers: Vec<(FeatureParameter, NumberSlot<'_>)> = set_sizes
            .into_iter()
            .chain(sizes)
            .chain(rhos)
            .chain(fractions)
            .collect();
        match &mut self.cross_section {
            FilletCrossSection::Conic { rho } => {
                numbers.push((FeatureParameter::ConicShape, NumberSlot::Real(NumberKind::Percent, rho)));
            }
            FilletCrossSection::Curvature { shape, .. } => {
                numbers.push((
                    FeatureParameter::CurvatureShape,
                    NumberSlot::Real(NumberKind::Percent, shape),
                ));
            }
            FilletCrossSection::Circular => {}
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

    /// The checks of the values of the controls (step 1 of [`FilletFeature::regenerate`]): at least one value per
    /// control, a size not below 0, the rho of a conic in (0, 1), a fraction in (0, 1) (in [0, 1) without a vertex to
    /// measure from, on a ring edge), and no two controls of a set at one place.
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
                    FilletCrossSection::Conic { rho }.section(self.size_kind, s.size)?;
                }
                if let ControlPlace::Along { fraction, from, .. } = &control.place {
                    let fraction = *fraction;
                    // At 0 a place on an edge with vertices is its vertex; a ring has none, and the start of its range
                    // is a place inside it. A fraction that is no number is below every bound.
                    let inside = !below(fraction, 0.0)
                        && match compare_exact(fraction, 0.0, "a fraction as the user gave it, against its rule") {
                            Ordering::Greater => true,
                            Ordering::Equal => from.is_none(),
                            Ordering::Less => false,
                        }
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
        // The sizes of the controls are sizes of the feature, scaled to the ball as those of the sets.
        let scale = self.cross_section.ball_scale(self.size_kind);
        let (size, size_index) = course(&|c| c.size.map(|size| size * scale));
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
    /// 1. **Sizes and cross section:** a size not above 0 in a set is an error, and so is the `rho` of a conic outside
    ///    (0, 1) ([`FilletCrossSection::section`]); the values of the controls are checked
    ///    ([`FilletFeature::check_controls`]).
    /// 2. **Resolving** every reference with [`Need::Many`]: the hits of a reference to an edge are chosen edges
    ///    (explicit), the edges of all loops of the faces of a reference to a face are taken along. Any other kind is
    ///    [`ReferenceError::WrongKind`].
    /// 3. **Merging:** per edge its size and whether it is explicit in one of the sets; the same edge in two sets
    ///    with different sizes or controls is an error, with the same it counts once. The control places resolve to
    ///    vertices and paths of edges ([`FilletFeature::resolve_controls`]), and each set gives its courses
    ///    ([`SectionCourses`]): the sizes, the rhos of a conic and the transition of the feature.
    /// 4. **By body:** the body of every edge through one of its faces; bodies and the edges in each by the order of
    ///    their names, so that the order of the chains does not depend on IDs.
    /// 5. **Per body** one blend, a chain per edge with its size in the cross section of the fillet and the courses of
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
    ///    as that of the first blend otherwise. All of them close as the faces tell
    ///    ([`pm_operations::TangentEnds::Told`]). Where they fail and one of them met an end that the faces do not
    ///    tell, the same tries follow with the blend closed at such ends ([`BlendOptions::closing_where_told_fails`]).
    ///    So which of them builds the fillet follows from the parameters and the body alone, and a fillet that closes
    ///    as its faces tell never closes otherwise.
    ///
    ///    A face of the blend is named `Blend` after its edge, a corner `Corner` after its vertex, both with the names
    ///    in the world before the blend. Then the new faces are merged with their neighbours on one surface
    ///    ([`Regeneration::merge_blended`]), e.g. the two halves of a full round.
    /// 6. **Effect:** no face from all blends together is an error.
    ///
    /// # Errors
    /// [`ParameterError::LengthNotPositive`] for a size; [`ParameterError::ConicShapeOutOfRange`]; those of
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
            let result = ctx.operation(OperationKind::Blend, |world| {
                options.clone().closing_where_told_fails(world, |world, options| {
                    self.tries(world, (body, &chains), &options, name)
                })
            });
            Ok(result
                .map_err(|failure| prepared.failure(ctx.input().world(), &edges, failure))?
                .faces)
        })
    }

    /// The blend of `chains` on `body` with `options`, in the arrangements of step 5 of [`FilletFeature::regenerate`],
    /// each on the World as it was given.
    ///
    /// For [`Overflow::KeepEdgeOrFallback`] keeping every edge is a wish: a blend the sheet cannot build with them
    /// overflows by convexity, the defaults of the blend, and where the ball cannot roll along an edge of the opposite
    /// convexity either, it runs on along its support and the face behind that edge grows up to it: the round of a
    /// block past the foot of a round boss on its side, which grows down to the round. [`Overflow::KeepEdge`] falls
    /// back to none of them.
    ///
    /// The face grows only where the sewing of the first try and of the try by convexity found no closed faces; any
    /// other failure ends the tries. An older round is rebuilt around the new one only after all of this failed. Each
    /// later try runs only where the failure before says it can change the outcome ([`BlendFailure`]): the rim of an
    /// older round is kept only where phase B met one, the rebuild only where an older round is in the way of a chain.
    ///
    /// # Errors
    /// That of the first try, or of the one by convexity for [`Overflow::KeepEdgeOrFallback`], as a failure that met
    /// an end the faces do not tell where any of the tries did ([`BlendFailure::met_untold_end`]).
    ///
    /// # Cost
    /// A blend per try; a clone of the World, O(1).
    fn tries(
        &self,
        world: &mut World,
        (body, chains): (BodyId, &[BlendChainSpec]),
        options: &BlendOptions,
        name: impl Fn(&World, BlendCell) -> Option<Name> + Copy,
    ) -> Result<BlendResult, BlendFailure> {
        let before = world.clone();
        let met_untold_end = Cell::new(false);
        let blend = |world: &mut World, options: BlendOptions| {
            *world = before.clone();
            world.blend(body, chains, options, name).inspect_err(|failure| {
                if failure.met_untold_end {
                    met_untold_end.set(true);
                }
            })
        };
        let plain = BlendOptions {
            older_rounds: OlderRounds::Keep,
            ..options.clone()
        };
        let tried = (|| {
            let result = blend(world, plain.clone());
            let keeps = matches!(self.overflow, Overflow::KeepEdge | Overflow::KeepEdgeOrFallback);
            if !keeps || result.is_ok() {
                return result;
            }
            // Where the ball rolled on onto an older round of the opposite convexity, over a smooth edge it was to
            // keep, and the blend did not close: that edge kept as well, the rim of that round, before the fillet
            // fails. Only there is the option read; elsewhere the same blend with it runs exactly as the first and
            // fails the same way (`BlendFailure::met_opposite_round`).
            if result.as_ref().is_err_and(|failure| failure.met_opposite_round) {
                let kept = BlendOptions {
                    overflow: OverflowPolicy {
                        keep_before_rounds: true,
                        ..plain.overflow
                    },
                    ..plain.clone()
                };
                let kept = blend(world, kept);
                if kept.is_ok() {
                    return kept;
                }
            }
            if self.overflow == Overflow::KeepEdge {
                return result;
            }
            let with = |world: &mut World, overflow: Overflow| {
                let overflow = overflow.policy();
                blend(
                    world,
                    BlendOptions {
                        overflow,
                        ..plain.clone()
                    },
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
        // An older round in the way of the ball, where the error may come from it: rebuilt around the new round, with
        // the policy of the feature. Without one the rebuild fails at once.
        tried
            .or_else(|failure| {
                if !failure.may_come_from_an_older_round {
                    return Err(failure);
                }
                let rebuild = BlendOptions {
                    older_rounds: OlderRounds::Rebuild,
                    ..options.clone()
                };
                blend(world, rebuild).map_err(|_| failure)
            })
            .map_err(|failure| BlendFailure {
                met_untold_end: met_untold_end.get(),
                ..failure
            })
    }

    /// Steps 1 to 3 of [`FilletFeature::regenerate`]: the values checked, the targets and control places resolved.
    ///
    /// # Errors
    /// Those of steps 1 to 3 of [`FilletFeature::regenerate`].
    fn prepared(&self, ctx: &mut Regeneration<'_>) -> Result<Prepared, FeatureError> {
        let not_positive = |size: f64| {
            size.is_nan()
                || compare_exact(
                    size,
                    0.0,
                    "a size as the user gave it, checked against the rule of the parameter: a size of 0 rounds nothing",
                ) != Ordering::Greater
        };
        if let Some(set) = self.sets.iter().find(|s| not_positive(s.size)) {
            return Err(FeatureError::Parameter(ParameterError::LengthNotPositive {
                length: set.size,
            }));
        }
        for set in &self.sets {
            self.cross_section
                .section(self.size_kind, set.size)
                .map_err(FeatureError::Parameter)?;
        }
        self.check_controls().map_err(FeatureError::Parameter)?;
        // The measure of an edge is the size of its set and the set itself, whose controls it takes.
        let edges = collect(
            ctx,
            self.sets
                .iter()
                .enumerate()
                .map(|(i, s)| (s.targets.as_slice(), (s.size, i))),
            |(a, i), (b, j)| {
                compare_exact(
                    a,
                    b,
                    "sizes as the user gave them: an edge in two sets with the same number has one size",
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

    /// The chains of the blend of one body: one per edge of `edges`, with its size in the cross section of the fillet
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
                        .section(self.size_kind, chosen.measure.0)
                        .expect("the cross section was checked for every size of the sets"),
                ),
                skip_unblendable: !chosen.explicit,
                courses: courses[chosen.measure.1].0.clone(),
            })
            .collect()
    }

    /// The control places of the courses in `ctx`'s input, for an application to show and to let the user pick
    /// ([`crate::Feature::fillet_markers`]): every vertex of an edge with courses that the fillet would round, on its
    /// runs and at control places inside edges, with its set, the control there, the size there as the fillet measures
    /// it (the size of the ball of the blend over [`FilletCrossSection::ball_scale`]) and the rho of a conic there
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
        // The blend gives the size of its ball; the fillet shows its own ([`FilletCrossSection::ball_scale`]).
        let scale = self.cross_section.ball_scale(self.size_kind);
        let mut markers = Vec::new();
        for (body, edges) in by_body(ctx, prepared.edges.clone()) {
            let chains = self.chain_specs(&edges, &prepared.courses);
            if chains.iter().all(|c| c.courses.is_constant()) {
                continue;
            }
            let world = ctx.input().world();
            let found = world
                .course_markers(body, &chains, &options)
                .map_err(|error| prepared.failure(world, &edges, BlendFailure::unexplained(error)))?;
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
                    size: m.size / scale,
                    rho: m.rho,
                }
            }));
        }
        Ok(markers)
    }

    /// Where the springs of a curvature-continuous fillet measured by its radius lie in `ctx`'s input, set by set, for
    /// an application to show ([`crate::Feature::fillet_springs`]): at the middle of the edge of the set's first
    /// target (the first hit; for a face the edge of its first lane), the larger distance of the two contact points of
    /// the spring ball ([`FilletCrossSection::ball_scale`]) from the edge there ([`OperationsWorld::ball_contacts`]),
    /// and the angle between the faces there, that between the directions into them. Empty for the other cross
    /// sections, and for a chord width, which itself says how far apart the springs lie; no entry for a set without
    /// targets or with a size not above 0, nor where no such ball touches both faces there.
    ///
    /// # Errors
    /// [`FeatureError::Reference`] for the first target of a set.
    ///
    /// # Cost
    /// Per set the resolution of its first target, the layout of the section once, and a cross section of the ball.
    pub fn springs(&self, ctx: &mut Regeneration<'_>) -> Result<Vec<Springs>, FeatureError> {
        let (FilletCrossSection::Curvature { .. }, SizeKind::Radius) = (self.cross_section, self.size_kind) else {
            return Ok(Vec::new());
        };
        let scale = self.cross_section.ball_scale(self.size_kind);
        let mut springs = Vec::new();
        let mut index = 0;
        for (set, s) in self.sets.iter().enumerate() {
            let first = index;
            index += s.targets.len();
            let positive = compare_exact(
                s.size,
                0.0,
                "a size as the user gave it, checked against the rule of the parameter: a size of 0 rounds nothing",
            ) == Ordering::Greater;
            let Some(target) = s.targets.first().filter(|_| positive) else {
                continue;
            };
            let hits = resolve_target(ctx, first, target)?;
            let world = ctx.input().world();
            let Some((edge, t)) = middle_of_hit(world, hits[0]) else {
                continue;
            };
            let Some(contacts) = world.ball_contacts(edge, t, s.size * scale) else {
                continue;
            };
            let x = world.edge(edge);
            let point = x.point(t);
            let [a, b] = contacts.map(|c| (c - point).length());
            let mut inward = x.lanes().map(|lane| lane.inward(t));
            let (Some(left), Some(right)) = (inward.next(), inward.next()) else {
                continue;
            };
            springs.push(Springs {
                set,
                distance: larger_exact(a, b, "two distances of one measure, the larger of which is shown"),
                angle: left.angle(right),
            });
        }
        Ok(springs)
    }

    /// Where the sizes lie in `ctx`'s input ([`crate::Feature::parameter_locations`]): the size of every set with a
    /// target as [`FeatureParameter::Size`], on the line from the middle of the edge of the set's first target (the
    /// first hit; for a face the edge of its first lane) along the sum of the normals of its faces there, normalized:
    /// between the faces, away from the material, where the round lies seen from the edge, on a convex edge as on a
    /// concave one. Where the normals of the faces are opposite at the middle (within the angular resolution), the
    /// edge is the blade of a wedge of material without angle and the sum gives no direction; the line then leaves the
    /// blade against the directions into its faces, the limit of the sum of the normals as the wedge closes. The
    /// size grows as the point moves away from the edge. A set without targets has no location, nor one where both
    /// sums cancel, which no valid body has.
    ///
    /// The size of every control with one as [`FeatureParameter::ControlSize`], on the same line at its place: inside
    /// an edge at its parameter there, at a vertex on the first edge of the set that ends there (none where only an edge
    /// that propagation adds ends there). Without valid controls, only the sizes of the sets.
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
                        parameter: FeatureParameter::Size(set),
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

/// Where the springs of a set of a curvature-continuous fillet lie ([`FilletFeature::springs`]).
///
/// Invariant: none beyond its fields, which [`FilletFeature::springs`] measures.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Springs {
    /// The index of the set.
    pub set: usize,
    /// The distance of the springs from the edge at the middle of the set's first edge, the larger of the two sides.
    pub distance: f64,
    /// The angle between the faces there, in (0, π).
    pub angle: f64,
}

/// What steps 1 to 3 of [`FilletFeature::regenerate`] give: the edges with their size and set, and per set its
/// control places and courses.
///
/// Invariant: `places` and `courses` have an entry per set; per set the indices of its courses are indices of its
/// controls and of `places`. Established by [`FilletFeature::prepared`].
struct Prepared {
    /// The edges with their measure: the size and the index of the set.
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

    /// The error of the fillet for the failure `failure` of a blend whose specs are those of `edges` ([`blend_failure`]),
    /// a control of a course named by the vertex or the edges of its place in `world`, the input of the blend.
    fn failure(&self, world: &World, edges: &[TargetEdge<(f64, usize)>], failure: BlendFailure) -> FeatureError {
        let place = |r: ControlRef| match self.control(edges, r) {
            (set, Some(index)) => place_names(world, &self.places[set][index]),
            (_, None) => Vec::new(),
        };
        let named = match &failure.error {
            BlendError::ControlOffRun(r) => Some(place(*r)),
            BlendError::ControlsCoincide(a, b) => Some([place(*a), place(*b)].concat()),
            _ => None,
        };
        let mut error = blend_failure(world, failure);
        if let (Some(objects), FeatureError::Operation(operation)) = (named, &mut error) {
            operation.objects = objects;
        }
        error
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
    /// The size of the round there, as the fillet measures it ([`SizeKind`]).
    pub size: f64,
    /// The rho of a conic cross section there; none for the other cross sections.
    pub rho: Option<f64>,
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
