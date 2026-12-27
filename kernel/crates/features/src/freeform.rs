//! The Freeform feature, also Rebuild Face: chosen Faces rebuilt as B-spline nets of a chosen degree and number of
//! spans over their square maps, nearest to the Faces while every held Edge keeps its continuity, and the control
//! points of the net of one Face moved by entries ([`OperationsWorld::freeform`]). No object is created: every Face,
//! Edge and Vertex keeps its name. The same feature without entries is what the command Rebuild Face makes.
//!
//! Where a Face is cut into pieces with a net each, because no net follows its sides, the pieces share the name of the
//! Face and the parts of a divided Edge that of the Edge, as after a split line. The Edge of a cut is named after the
//! Face and the Vertices of the input from which it runs, so it keeps its name while they do.
//!
//! An entry names control points by their indices in the net it was made on, its space: while the net keeps that
//! space, it moves the same control points whatever happens to the Face upstream; in another space it is expressed in
//! the current one (exactly where that contains it, by least squares otherwise, with a warning).
//!
//! **Cost:** the operation dominates: per Face the base fit and the gaps and continuity of its held Edges. The report
//! the feature puts into its state adds the first derivatives of the base net at every control point, and the state
//! holds it (two nets and three directions per control point) as long as the part holds the state.

use std::cmp::Ordering;
use std::collections::BTreeMap;

use pm_expression::NumberKind;
use pm_geometric_algorithms::{EditEntry, EditFrame, Mirror, NetSpace, freeform_frames};
use pm_geometry::{Continuity, MAX_NURBS_DEGREE};
use pm_naming::{EntityKind, Name, Reference, Token};
use pm_numerics::{LINEAR_RESOLUTION, Vec3, compare_exact};
use pm_operations::prelude::*;
use pm_operations::{
    FREEFORM_MAX_SPANS, FREEFORM_ONE_SPAN_DEGREE, FreeformEdgeChoice, FreeformError, FreeformReport, FreeformSpace,
    FreeformSpec,
};
use pm_topology::EdgeId;

use crate::error::{FeatureError, FeatureWarning, OperationError, OperationFailure, OperationKind, ParameterError};
use crate::feature::FeatureHeader;
use crate::held_references::{feature_accessors, holds_references};
use crate::parameter::{Coordinate, FeatureParameter, NumberSlot};
use crate::plane_choice::PlaneChoice;
use crate::reference::{Located, Need};
use crate::regeneration::Regeneration;

/// The degree of a new net per direction, as the earlier application offered it.
pub const FREEFORM_DEFAULT_DEGREE: usize = 5;

/// The axes in which the offset of an entry is given.
#[derive(Clone, Debug, PartialEq)]
pub enum FreeformFrame {
    /// The axes of the world.
    World,
    /// At every control point the unit derivative of the base net along its first direction, the normal × it and
    /// the outward normal.
    Surface,
    /// The x axis, the y axis and the normal of a plane.
    Plane(PlaneChoice),
}

holds_references!(FreeformFrame:
    FreeformFrame::World | FreeformFrame::Surface => [],
    FreeformFrame::Plane(plane) => [plane],
);

/// An entry of a Freeform: control points of a net picked and moved together, with a falloff around them.
///
/// Invariant: none beyond its fields; the space, the points and the radius are checked when the feature regenerates,
/// so that a value out of range is a failure the user can repair.
///
/// # Cost
/// About 120 bytes and 16 per point.
#[derive(Clone, Debug, PartialEq)]
pub struct FreeformEntry {
    /// The space of the net the entry was made on.
    pub space: NetSpace,
    /// The picked control points (i, j) of that net, i along the first direction.
    pub points: Vec<[usize; 2]>,
    /// The axes of the offset.
    pub frame: FreeformFrame,
    /// The offset in the axes of the frame, in mm.
    pub offset: Vec3,
    /// The falloff, in control points: the control points within it move by a share that falls to 0 at radius + 1.
    pub radius: f64,
    /// The plane the entry is mirrored about; none for no mirror.
    pub symmetric: Option<PlaneChoice>,
    /// False to leave the entry out without deleting it.
    pub enabled: bool,
}

holds_references!(FreeformEntry { frame, symmetric });

/// The condition asked for the Edges a reference resolves to.
///
/// Invariant: none beyond its fields.
#[derive(Clone, Debug, PartialEq)]
pub struct FreeformCondition {
    /// The Edges.
    pub edge: Reference,
    /// The order of continuity they keep to what lies beside them; none for free (open Edges only).
    pub condition: Option<Continuity>,
}

holds_references!(FreeformCondition { edge });

/// Faces rebuilt as nets, their control points moved (see the module).
///
/// Invariant: at least one reference to a Face. Established by [`FreeformFeature::new`]. The space, the entries and
/// that entries need one Face are checked when it regenerates.
///
/// # Cost
/// The header, the space and the lists: about 120 bytes plus 8 per Face, 16 per condition and the entries.
#[derive(Clone, Debug, PartialEq)]
pub struct FreeformFeature {
    header: FeatureHeader,
    faces: Vec<Reference>,
    space: FreeformSpace,
    direction: Option<Reference>,
    edges: Vec<FreeformCondition>,
    edits: Vec<FreeformEntry>,
    split: bool,
}

/// What a regenerated Freeform reports for its page and its view: the report of the operation and, per Face, the
/// frame of its base net at every control point.
///
/// Invariant: one entry of `frames` per rebuilt Face of `report`, one frame per control point of its net. Established by
/// [`FreeformFeature::regenerate`], which puts it into the state it makes ([`crate::State::freeform`]).
#[derive(Clone, Debug)]
pub struct FreeformFeatureReport {
    /// What the operation did.
    pub report: FreeformReport,
    /// Per Face, row by row, the unit derivative of its base net along s, the outward normal × it and the outward
    /// normal.
    pub frames: Vec<Vec<[Vec3; 3]>>,
    /// Per entry of the feature its index among the entries the operation got; none for a disabled entry.
    pub entries: Vec<Option<usize>>,
    /// Per entry of the feature the axes of its frame where they are the same at every control point: x, y and z of
    /// the world, or the x axis, the y axis and the normal of its plane; none for the frame of the surface, which
    /// `frames` gives per control point, and for a disabled entry.
    pub axes: Vec<Option<[Vec3; 3]>>,
}

/// The parameters of a Freeform checked and its references resolved: the input of the operation.
struct Resolved {
    spec: FreeformSpec,
    /// Per entry of the operation the index of the entry of the feature.
    entries: Vec<usize>,
}

/// Checks the degree of a net or of an entry in both directions: from 1 to [`MAX_NURBS_DEGREE`].
fn check_degree(degree: [usize; 2]) -> Result<(), ParameterError> {
    match degree
        .into_iter()
        .find(|degree| !(1..=MAX_NURBS_DEGREE).contains(degree))
    {
        Some(value) => Err(ParameterError::DegreeOutOfRange { value }),
        None => Ok(()),
    }
}

/// Checks the tolerance of a net: finite and above the linear resolution, finer than which no distance is measured.
fn check_net_tolerance(tolerance: f64) -> Result<(), ParameterError> {
    ParameterError::check_length(tolerance)?;
    match compare_exact(
        tolerance,
        LINEAR_RESOLUTION,
        "a tolerance as given, checked against its range",
    ) {
        Ordering::Greater => Ok(()),
        Ordering::Less | Ordering::Equal => Err(ParameterError::NetToleranceTooFine { value: tolerance }),
    }
}

/// Checks the space of a net or of an entry: its degree ([`check_degree`]), spans from 1 to [`FREEFORM_MAX_SPANS`], one
/// span at a degree up to [`FREEFORM_ONE_SPAN_DEGREE`].
fn check_space(space: NetSpace) -> Result<(), ParameterError> {
    check_degree(space.degree)?;
    for (degree, spans) in space.degree.into_iter().zip(space.spans) {
        if !(1..=FREEFORM_MAX_SPANS).contains(&spans) {
            return Err(ParameterError::SpansOutOfRange { value: spans });
        }
        if degree <= FREEFORM_ONE_SPAN_DEGREE && spans > 1 {
            return Err(ParameterError::SpansBelowCubic { degree, spans });
        }
    }
    Ok(())
}

feature_accessors!(
    /// The references, in the order of the fields: the Faces, the direction (where there is one), the Edges of the
    /// conditions, then per entry the plane of its frame and the plane of its mirror (where they are references).
    FreeformFeature { faces, direction, edges, edits }
);

impl FreeformFeature {
    /// The kinds of the planes of the frames and mirrors of the entries.
    pub const PLANE_KINDS: [EntityKind; 2] = PlaneChoice::KINDS;

    /// The feature named `name` (e.g. Freeform 1, drawn with [`crate::Part::new_feature_name`]), not suppressed, that
    /// cuts no Face ([`FreeformFeature::with_split`]).
    ///
    /// # Parameters
    /// - `faces`: references to the Faces rebuilt, each on its own.
    /// - `space`: the degree of the nets per direction and their spans, or the tolerance that finds them.
    /// - `direction`: the Edge along which the first direction runs; none for the side along which the parameter u
    ///   of the Surface changes most.
    /// - `edges`: the conditions asked; the Edges not named keep their defaults (free where open, G1 where smooth,
    ///   G0 otherwise).
    /// - `edits`: the entries; only with one Face.
    ///
    /// # Returns
    /// The feature; nothing is resolved or checked before it regenerates.
    ///
    /// # Preconditions
    /// At least one reference to a Face.
    ///
    /// # Examples
    /// ```
    /// use pm_features::{FREEFORM_DEFAULT_DEGREE, FreeformFeature};
    /// use pm_geometric_algorithms::NetSpace;
    /// use pm_naming::{EntityKind, Name, Reference, Token};
    ///
    /// let name = Name::numbered(None, Token::Freeform, 1);
    /// let face = Reference::restore(EntityKind::Face, Name::numbered(None, Token::Face, 1));
    /// let space = NetSpace { degree: [FREEFORM_DEFAULT_DEGREE; 2], spans: [1, 1] }.into();
    /// let rebuild = FreeformFeature::new(name.clone(), vec![face.clone()], space, None, Vec::new(), Vec::new());
    /// assert_eq!(rebuild.header().name(), &name);
    /// assert_eq!((rebuild.faces(), rebuild.space()), (&[face][..], space));
    /// ```
    pub fn new(
        name: Name,
        faces: Vec<Reference>,
        space: FreeformSpace,
        direction: Option<Reference>,
        edges: Vec<FreeformCondition>,
        edits: Vec<FreeformEntry>,
    ) -> FreeformFeature {
        assert!(!faces.is_empty(), "a Freeform rebuilds at least one face");
        FreeformFeature {
            header: FeatureHeader::new(name),
            faces,
            space,
            direction,
            edges,
            edits,
            split: false,
        }
    }

    /// The feature with the choice whether a Face is cut into pieces where the curvature of its sides jumps so far that
    /// no net follows them.
    ///
    /// # Examples
    /// ```
    /// use pm_features::FreeformFeature;
    /// use pm_operations::FreeformSpace;
    /// use pm_naming::{EntityKind, Name, Reference, Token};
    ///
    /// let face = Reference::restore(EntityKind::Face, Name::numbered(None, Token::Face, 1));
    /// let space = FreeformSpace::Tolerance { degree: [5, 5], tolerance: 0.01 };
    /// let name = Name::numbered(None, Token::Freeform, 1);
    /// let rebuild = FreeformFeature::new(name, vec![face], space, None, Vec::new(), Vec::new());
    /// assert!(!rebuild.splits());
    /// assert!(rebuild.with_split(true).splits());
    /// ```
    pub fn with_split(mut self, split: bool) -> FreeformFeature {
        self.split = split;
        self
    }

    /// Whether a Face is cut where no net follows its sides ([`FreeformFeature::with_split`]).
    pub fn splits(&self) -> bool {
        self.split
    }

    /// The references to the Faces, each resolved with [`Need::Many`].
    pub fn faces(&self) -> &[Reference] {
        &self.faces
    }

    /// The space asked for the nets.
    pub fn space(&self) -> FreeformSpace {
        self.space
    }

    /// The reference to the Edge the first direction runs along, resolved with [`Need::One`]; none for the default.
    pub fn direction(&self) -> Option<&Reference> {
        self.direction.as_ref()
    }

    /// The conditions asked, each resolved with [`Need::Many`] to Edges.
    pub fn edges(&self) -> &[FreeformCondition] {
        &self.edges
    }

    /// The entries, in the order they apply.
    pub fn edits(&self) -> &[FreeformEntry] {
        &self.edits
    }

    /// The numbers of the feature, to read or write: the tolerance of the nets where they have one, then per entry the
    /// three coordinates of its offset and its falloff.
    pub(crate) fn numbers(&mut self) -> Vec<(FeatureParameter, NumberSlot<'_>)> {
        let mut numbers = Vec::with_capacity(1 + self.edits.len() * 4);
        if let FreeformSpace::Tolerance { tolerance, .. } = &mut self.space {
            numbers.push((FeatureParameter::Tolerance, NumberSlot::length(tolerance)));
        }
        for (k, entry) in self.edits.iter_mut().enumerate() {
            let offset = &mut entry.offset;
            numbers.push((
                FeatureParameter::MoveOffset(k, Coordinate::X),
                NumberSlot::length(&mut offset.x),
            ));
            numbers.push((
                FeatureParameter::MoveOffset(k, Coordinate::Y),
                NumberSlot::length(&mut offset.y),
            ));
            numbers.push((
                FeatureParameter::MoveOffset(k, Coordinate::Z),
                NumberSlot::length(&mut offset.z),
            ));
            numbers.push((
                FeatureParameter::MoveRadius(k),
                NumberSlot::Real(NumberKind::Plain, &mut entry.radius),
            ));
        }
        numbers
    }

    /// Regenerates the feature:
    ///
    /// 1. **Checking** the space of the net and of every entry ([`ParameterError::DegreeOutOfRange`],
    ///    [`ParameterError::SpansOutOfRange`], [`ParameterError::SpansBelowCubic`]) or its tolerance
    ///    ([`ParameterError::LengthNotPositive`], [`ParameterError::NetToleranceTooFine`]), the points of every entry (at
    ///    least one, [`ParameterError::EntryWithoutPoints`]; inside its space, [`ParameterError::EntryPointOutside`])
    ///    and its falloff (finite and not negative, [`ParameterError::RadiusOutOfRange`]).
    /// 2. **Resolving:** the Faces with [`Need::Many`], double hits removed; with entries exactly one Face
    ///    ([`ParameterError::EditsNeedOneFace`]). The direction with [`Need::One`]; the Edges of the conditions with
    ///    [`Need::Many`], a later condition on the same Edge replacing an earlier one; the planes of the entries as
    ///    [`PlaneChoice`] resolves them.
    /// 3. **Rebuilding** ([`OperationsWorld::freeform`]) with the enabled entries in their order. With a tolerance the
    ///    net takes the fewest spans that meet it, until there is an entry: from then on it keeps the spans of the net
    ///    the first entry was made on, enabled or not ([`FreeformSpace::kept_by`]). With
    ///    [`FreeformFeature::with_split`] a Face whose sides no net follows is cut, and the Edges of the cuts get their
    ///    names; an entry on such a Face is refused ([`FreeformError::EditsOnPieces`]).
    /// 4. **Warning** for a condition on an Edge of no chosen Face ([`FeatureWarning::ConditionUnused`]), an entry
    ///    expressed by least squares ([`FeatureWarning::EditsReplaced`]), an entry all of whose control points the
    ///    held Edges bind ([`FeatureWarning::EditsBound`]) and a net without a control point that they leave free
    ///    ([`FeatureWarning::NetBound`]).
    /// 5. **Reporting** into the state it makes ([`crate::State::freeform`], [`FreeformFeatureReport`]): per Face the
    ///    base net, the bound control points, the new net, the conditions of its Edges, what each entry moved and the
    ///    frames of the base net at its control points; per entry its index among those in use and the axes of its
    ///    frame where they are the same at every control point.
    ///
    /// # Errors
    /// The parameter errors above; [`FeatureError::Reference`] for a reference that does not resolve;
    /// [`FeatureError::Operation`] with [`OperationError::Freeform`] and the Face or Edge it names, its entry the index
    /// of the entry of the feature.
    ///
    /// # Cost
    /// See the module.
    pub fn regenerate(&self, ctx: &mut Regeneration<'_>) -> Result<(), FeatureError> {
        let (report, resolved) = self.rebuilt(ctx)?;
        let frames = report
            .faces
            .iter()
            .map(|face| freeform_frames(&face.base, &[face.base.u_knots().clone(), face.base.v_knots().clone()]))
            .collect();
        let mut entries = vec![None; self.edits.len()];
        let mut axes = vec![None; self.edits.len()];
        for (k, &entry) in resolved.entries.iter().enumerate() {
            entries[entry] = Some(k);
            axes[entry] = match resolved.spec.edits[k].frame {
                EditFrame::World => Some([Vec3::X, Vec3::Y, Vec3::Z]),
                EditFrame::Plane { x, y, normal } => Some([x, y, normal]),
                EditFrame::Surface => None,
            };
        }
        ctx.state_mut().set_freeform(FreeformFeatureReport {
            report,
            frames,
            entries,
            axes,
        });
        Ok(())
    }

    /// The checks, the resolution and the operation of [`FreeformFeature::regenerate`].
    fn rebuilt(&self, ctx: &mut Regeneration<'_>) -> Result<(FreeformReport, Resolved), FeatureError> {
        self.check().map_err(FeatureError::Parameter)?;
        let resolved = self.resolved(ctx)?;
        let spec = &resolved.spec;
        let creator = ctx.creator().clone();
        let input = ctx.input();
        let report = ctx
            .operation(OperationKind::Freeform, |world| {
                let report = world.freeform(spec)?;
                for cut in &report.cuts {
                    let named = |name: Option<Name>| name.expect("the Faces and Vertices of the input have names");
                    let mut after = vec![named(input.world().face_name(cut.face))];
                    after.extend(cut.jumps.iter().map(|&vertex| named(input.world().vertex_name(vertex))));
                    let name = creator.created(Token::SplitLine, after);
                    world.edge_mut(cut.edge).set_name(name);
                }
                Ok(report)
            })
            .map_err(|error: FreeformError| self.failure(ctx, &resolved, error))?;
        let world = ctx.state().world();
        let unused: Vec<Name> = report.unused.iter().filter_map(|&edge| world.edge_name(edge)).collect();
        let bound = report.faces.iter().filter(|face| face.bound.iter().all(|&bound| bound));
        let bound: Vec<Name> = bound.filter_map(|face| world.face_name(face.face)).collect();
        for edge in unused {
            ctx.warn(FeatureWarning::ConditionUnused { edge });
        }
        for face in bound {
            ctx.warn(FeatureWarning::NetBound { face });
        }
        if let Some(face) = report.faces.first() {
            for (k, entry) in face.entries.iter().enumerate() {
                let index = resolved.entries[k];
                if entry.replaced {
                    ctx.warn(FeatureWarning::EditsReplaced { entry: index });
                }
                if !entry.moved.is_empty() && entry.moved.iter().all(|&point| face.bound[point]) {
                    ctx.warn(FeatureWarning::EditsBound { entry: index });
                }
            }
        }
        Ok((report, resolved))
    }

    /// The Edges of the Faces of the feature with their conditions ([`OperationsWorld::freeform_edges`]) and names,
    /// before anything is rebuilt: also where the rebuild fails. What does not resolve is left out: an Edge has no
    /// condition of a reference that is lost, and the net no direction.
    ///
    /// # Cost
    /// That of [`OperationsWorld::freeform_edges`].
    pub(crate) fn edge_choices(&self, ctx: &mut Regeneration<'_>) -> Vec<(FreeformEdgeChoice, Option<Name>)> {
        let mut faces = Vec::new();
        for index in 0..self.faces.len() {
            for face in ctx.resolve_faces(index..index + 1).unwrap_or_default() {
                if !faces.contains(&face) {
                    faces.push(face);
                }
            }
        }
        let first = self.faces.len();
        let direction = self.direction.as_ref().and_then(|_| {
            let hits = ctx.resolve(first, EntityKind::Edge, Need::One).ok()?.hits;
            hits.into_iter().find_map(|hit| match hit {
                Located::Edge(edge) => Some(edge),
                _ => None,
            })
        });
        let first = first + usize::from(self.direction.is_some());
        let mut conditions = BTreeMap::new();
        for (k, condition) in self.edges.iter().enumerate() {
            let edges = ctx.resolve_edges(first + k..first + k + 1).unwrap_or_default();
            conditions.extend(edges.into_iter().map(|edge| (edge, condition.condition)));
        }
        let spec = FreeformSpec {
            faces,
            space: self.space,
            direction,
            conditions,
            edits: Vec::new(),
            split: self.split,
        };
        let world = ctx.state().world();
        let choices = world.freeform_edges(&spec).into_iter();
        choices.map(|choice| (choice, world.edge_name(choice.edge))).collect()
    }

    /// The checks of the parameters (step 1 of [`FreeformFeature::regenerate`]).
    fn check(&self) -> Result<(), ParameterError> {
        match self.space {
            FreeformSpace::Fixed(space) => check_space(space)?,
            FreeformSpace::Tolerance { degree, tolerance } => {
                check_degree(degree)?;
                check_net_tolerance(tolerance)?;
            }
        }
        for (entry, e) in self.edits.iter().enumerate() {
            check_space(e.space)?;
            if e.points.is_empty() {
                return Err(ParameterError::EntryWithoutPoints { entry });
            }
            let counts = e.space.counts();
            if let Some(&point) = e.points.iter().find(|p| p[0] >= counts[0] || p[1] >= counts[1]) {
                return Err(ParameterError::EntryPointOutside { entry, point });
            }
            let radius = e.radius;
            let in_range = radius.is_finite()
                && compare_exact(radius, 0.0, "a falloff as given, checked against its range") != Ordering::Less;
            if !in_range {
                return Err(ParameterError::RadiusOutOfRange { entry, value: radius });
            }
        }
        Ok(())
    }

    /// The resolution of the references into the input of the operation (step 2 of [`FreeformFeature::regenerate`]).
    fn resolved(&self, ctx: &mut Regeneration<'_>) -> Result<Resolved, FeatureError> {
        let faces = ctx.resolve_faces(0..self.faces.len())?;
        if !self.edits.is_empty() && faces.len() != 1 {
            return Err(FeatureError::Parameter(ParameterError::EditsNeedOneFace {
                count: faces.len(),
            }));
        }
        let mut index = self.faces.len();
        let edge_of = |ctx: &mut Regeneration<'_>, index: usize, need: Need| -> Result<Vec<EdgeId>, FeatureError> {
            Ok(ctx
                .resolve(index, EntityKind::Edge, need)?
                .hits
                .into_iter()
                .map(|hit| match hit {
                    Located::Edge(edge) => edge,
                    other => panic!("a reference to an edge resolves to edges, not {other:?}"),
                })
                .collect())
        };
        let direction = match &self.direction {
            Some(_) => {
                let edges = edge_of(ctx, index, Need::One)?;
                index += 1;
                Some(edges[0])
            }
            None => None,
        };
        let mut conditions = BTreeMap::new();
        for condition in &self.edges {
            for edge in edge_of(ctx, index, Need::Many)? {
                conditions.insert(edge, condition.condition);
            }
            index += 1;
        }
        let mut edits = Vec::new();
        let mut entries = Vec::new();
        for (k, entry) in self.edits.iter().enumerate() {
            let mut plane = |ctx: &mut Regeneration<'_>, choice: &PlaneChoice| {
                let at = index;
                index += usize::from(choice.reference().is_some());
                let input = ctx.input();
                choice
                    .chosen(input, |_| ctx.resolve_among(at, &PlaneChoice::KINDS, Need::One))
                    .map(|chosen| chosen.frame(false))
            };
            let frame = match &entry.frame {
                FreeformFrame::World => EditFrame::World,
                FreeformFrame::Surface => EditFrame::Surface,
                FreeformFrame::Plane(choice) => {
                    let frame = plane(ctx, choice)?;
                    EditFrame::Plane {
                        x: frame.x(),
                        y: frame.y(),
                        normal: frame.z(),
                    }
                }
            };
            let mirror = match &entry.symmetric {
                Some(choice) => {
                    let frame = plane(ctx, choice)?;
                    Some(Mirror {
                        origin: frame.origin(),
                        normal: frame.z(),
                    })
                }
                None => None,
            };
            if entry.enabled {
                entries.push(k);
                edits.push(EditEntry {
                    space: entry.space,
                    nodes: entry.points.clone(),
                    frame,
                    offset: entry.offset,
                    radius: entry.radius,
                    mirror,
                });
            }
        }
        Ok(Resolved {
            spec: FreeformSpec {
                faces,
                space: self
                    .edits
                    .first()
                    .map_or(self.space, |entry| self.space.kept_by(entry.space)),
                direction,
                conditions,
                edits,
                split: self.split,
            },
            entries,
        })
    }

    /// The failure of the feature for an error of the operation: the Face or the Edge it names, its entry the index
    /// of the entry of the feature.
    fn failure(&self, ctx: &Regeneration<'_>, resolved: &Resolved, error: FreeformError) -> FeatureError {
        let world = ctx.state().world();
        let entry_of = |entry: usize| resolved.entries[entry];
        let (error, object) = match error {
            FreeformError::NoChart { face, .. }
            | FreeformError::DirectionAmbiguous { face }
            | FreeformError::EditsOnPieces { face } => (error, world.face_name(face)),
            FreeformError::NotConverged { face }
            | FreeformError::ToleranceNotReached { face, .. }
            | FreeformError::NetNotOrdered { face, .. }
            | FreeformError::SidesNotOrdered { face } => (error, world.face_name(face)),
            FreeformError::Crosses { face, .. } => (error, world.face_name(face)),
            FreeformError::Folds { face, entry } => (
                FreeformError::Folds {
                    face,
                    entry: entry.map(entry_of),
                },
                world.face_name(face),
            ),
            FreeformError::NotSymmetric { entry } => (
                FreeformError::NotSymmetric { entry: entry_of(entry) },
                resolved.spec.faces.first().and_then(|&face| world.face_name(face)),
            ),
            FreeformError::DirectionNotOnFace { edge }
            | FreeformError::FreeOnSharedEdge { edge }
            | FreeformError::NoCommonTangentPlane { edge }
            | FreeformError::NoTarget { edge }
            | FreeformError::EdgeOff { edge, .. }
            | FreeformError::EdgeOffBothWays { edge, .. }
            | FreeformError::ContinuityMissed { edge, .. }
            | FreeformError::CornerOffTangent { edge, .. } => (error, world.edge_name(edge)),
        };
        let other = match error {
            FreeformError::Crosses { other, .. } => world.face_name(other),
            _ => None,
        };
        FeatureError::Operation(OperationFailure {
            operation: OperationKind::Freeform,
            error: OperationError::Freeform(error),
            objects: object.into_iter().chain(other).collect(),
            position: None,
        })
    }
}
