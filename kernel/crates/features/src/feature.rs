//! The features of a part: a closed enum of the kinds that exist.

use std::cell::Cell;
use std::sync::Arc;

use pm_expression::{Expression, Number, NumberKind};
use pm_geometry::Frame;
use pm_naming::{EntityKind, Name, Reference, Token};
use pm_numerics::{Transform, Vec3};
use pm_sketch::Sketch;

use crate::boolean_feature::BooleanFeature;
use crate::chamfer::ChamferFeature;
use crate::cut_with_surface::CutWithSurfaceFeature;
use crate::delete_body::DeleteBodyFeature;
use crate::delete_face::DeleteFaceFeature;
use crate::draft::DraftFeature;
use crate::edit_curve::EditCurveFeature;
use crate::error::FeatureError;
use crate::extend_surface::ExtendSurfaceFeature;
use crate::extrude::ExtrudeFeature;
use crate::fillet::{ControlMarker, FilletFeature, Springs};
use crate::freeform::FreeformFeature;
use crate::helix_feature::HelixFeature;
use crate::hole::HoleFeature;
use crate::hollow::HollowFeature;
use crate::import::ImportFeature;
use crate::knit::KnitFeature;
use crate::lip::LipFeature;
use crate::loft_feature::{LoftConnectors, LoftFeature};
use crate::meownurbs::MeowNurbsFeature;
use crate::mirror::MirrorFeature;
use crate::move_face::MoveFaceFeature;
use crate::offset_surface::OffsetSurfaceFeature;
use crate::parameter::{FeatureParameter, NumberSlot, ParameterLocation};
use crate::pattern::{InstanceMarker, PatternFeature};
use crate::pipe_cut::PipeCutFeature;
use crate::planar_surface::PlanarSurfaceFeature;
use crate::plane_feature::PlaneFeature;
use crate::point_feature::PointFeature;
use crate::project_curve::ProjectCurveFeature;
use crate::regeneration::Regeneration;
use crate::revolve::RevolveFeature;
use crate::rib::RibFeature;
use crate::seed::Seed;
use crate::sketch_feature::{SketchFeature, SketchPlacement};
use crate::split_line::SplitLineFeature;
use crate::state::State;
use crate::subd::SubdFeature;
use crate::surface_placement::SurfacePlacement;
use crate::sweep_feature::SweepFeature;
use crate::thicken::ThickenFeature;
use crate::tool::{ProfileResult, ToolOperation};
use crate::transform::TransformFeature;
use crate::transform_sketch::TransformSketchFeature;
use crate::trim_surface::TrimSurfaceFeature;

/// What every feature has apart from its parameters: its name, whether it is suppressed, and the drivers of its
/// numbers.
///
/// Invariant: the drivers are sorted by their number, each number once. Established by [`Feature::set_drivers`]. Not
/// suppressed and without drivers when a feature is created.
///
/// # Cost
/// The name, a flag and a vector of drivers, each a number and a pointer to its expression (24 bytes).
#[derive(Clone, Debug, PartialEq)]
pub struct FeatureHeader {
    name: Name,
    suppressed: bool,
    drivers: Vec<(FeatureParameter, Expression)>,
}

impl FeatureHeader {
    /// The header of a new feature named `name`, not suppressed and without drivers.
    pub(crate) fn new(name: Name) -> FeatureHeader {
        FeatureHeader {
            name,
            suppressed: false,
            drivers: Vec::new(),
        }
    }

    /// Per driven number the expression of variables of the part whose value it holds, sorted by the number. The same
    /// as [`Feature::drivers`] of its feature.
    ///
    /// # Examples
    /// ```
    /// use pm_expression::{Expression, Number, Variable, VariableTable};
    /// use pm_features::{EndCondition, ExtrudeExtent, ExtrudeFeature, Feature, FeatureParameter, ProfileResult,
    ///     ToolOperation};
    /// use pm_naming::{EntityKind, Name, Reference, Token};
    ///
    /// # let region = Reference::restore(EntityKind::Region, Name::numbered(None, Token::Region, 1));
    /// # let blind = ExtrudeExtent::OneSide(EndCondition::Blind(5.0));
    /// # let result = ProfileResult::Solid(ToolOperation::NewBody);
    /// # let name = Name::numbered(None, Token::Extrude, 1);
    /// let mut extrusion = Feature::Extrude(ExtrudeFeature::new(name, vec![region], blind, false, result));
    /// let depth = Expression::parse("=h + 1").expect("an expression");
    /// extrusion.set_drivers(vec![(FeatureParameter::Extent, depth.clone())]);
    /// let Feature::Extrude(e) = &extrusion else { unreachable!() };
    /// assert_eq!(e.header().drivers(), extrusion.drivers());
    /// ```
    pub fn drivers(&self) -> &[(FeatureParameter, Expression)] {
        &self.drivers
    }

    /// Replaces the drivers.
    ///
    /// # Preconditions
    /// Sorted by the number, each number once.
    pub(crate) fn set_drivers(&mut self, drivers: Vec<(FeatureParameter, Expression)>) {
        self.drivers = drivers;
    }

    /// The name, e.g. Extrude 1.
    pub fn name(&self) -> &Name {
        &self.name
    }

    /// True if the feature is suppressed: it acts like a feature that does nothing.
    pub fn is_suppressed(&self) -> bool {
        self.suppressed
    }

    /// Suppresses the feature or brings it back.
    pub(crate) fn set_suppressed(&mut self, suppressed: bool) {
        self.suppressed = suppressed;
    }
}

/// A feature: a description (parameters and references, no geometry) that translates itself into calls of
/// operations when it regenerates. Every feature has a name of kind and number, e.g. Extrude 1, drawn once with
/// [`crate::Part::new_feature_name`] and never changed.
///
/// A closed enum, not a trait object: the features are part of the kernel and their set is known, so every place that
/// handles them (regeneration, the mapping to the protocol, saving and opening a file) matches exhaustively and is
/// reported by the compiler when a feature joins; serialization in the layer above maps every variant without a
/// registry or downcasting; cloning and comparing are derived; dispatch is a `match`, no vtable.
#[derive(Clone, Debug)]
pub enum Feature {
    /// A sketch in a plane.
    Sketch(SketchFeature),
    /// A sketch moved, copied or linked by a rigid motion.
    TransformSketch(TransformSketchFeature),
    /// The profile of a sketch extruded, into solids or sheets.
    Extrude(ExtrudeFeature),
    /// The profile of a sketch turned about an axis, into solids or sheets.
    Revolve(RevolveFeature),
    /// The profile of a sketch swept along a path, into solids or sheets.
    Sweep(SweepFeature),
    /// Regions of sketches lofted through their sections.
    Loft(LoftFeature),
    /// Bodies united, subtracted or intersected.
    Boolean(BooleanFeature),
    /// Edges rounded.
    Fillet(FilletFeature),
    /// Edges cut along a straight chord.
    Chamfer(ChamferFeature),
    /// Holes at points of sketches.
    Hole(HoleFeature),
    /// A construction plane.
    Plane(PlaneFeature),
    /// A construction point.
    Point(PointFeature),
    /// A helix, a construction curve.
    Helix(HelixFeature),
    /// A curve of a sketch or a curve feature projected along a direction onto Faces.
    ProjectCurve(ProjectCurveFeature),
    /// Curves rebuilt as one clean B-spline and shaped by moves of its control points.
    EditCurve(EditCurveFeature),
    /// Bodies mirrored in a plane.
    Mirror(MirrorFeature),
    /// Bodies copied along one or two directions or about an axis.
    Pattern(PatternFeature),
    /// Faces removed from their bodies, which leaves sheets.
    DeleteFace(DeleteFaceFeature),
    /// Bodies removed from the part.
    DeleteBody(DeleteBodyFeature),
    /// Sheets trimmed at a tool, a body or a plane.
    TrimSurface(TrimSurfaceFeature),
    /// Solids cut at a tool, a sheet or a plane.
    CutWithSurface(CutWithSurfaceFeature),
    /// Boundary edges of sheets moved outward by a distance.
    ExtendSurface(ExtendSurfaceFeature),
    /// Faces offset by a distance as a new sheet.
    OffsetSurface(OffsetSurfaceFeature),
    /// Planar faces bounded by curves that close in one plane.
    PlanarSurface(PlanarSurfaceFeature),
    /// A sheet of one face on the fairest NURBS surface through a closed boundary of edges and curves.
    MeowNurbs(MeowNurbsFeature),
    /// Faces rebuilt as nets, their control points moved.
    Freeform(FreeformFeature),
    /// Sheets knit along their common boundary edges into one sheet or a solid.
    Knit(KnitFeature),
    /// Sheets thickened into solids.
    Thicken(ThickenFeature),
    /// Bodies moved by a rigid motion, in place or as copies.
    Transform(TransformFeature),
    /// Solids hollowed into walls of a thickness, open at the faces chosen.
    Hollow(HollowFeature),
    /// Material grown from chains of a sketch in its plane up to the bodies, added to them.
    Rib(RibFeature),
    /// Faces of solids moved along their normals by a distance, the faces around them following.
    MoveFace(MoveFaceFeature),
    /// A band of rim Faces of solids along a chain of their Edges raised (a lip) or sunk (a groove).
    Lip(LipFeature),
    /// Everything of the Faces of Bodies within a radius of chosen Edges removed, the rest kept as sheets.
    PipeCut(PipeCutFeature),
    /// Faces of solids tilted to a draft angle about a neutral plane, the faces around them following.
    Draft(DraftFeature),
    /// The Faces of a Surface Sketch split along its curves.
    SplitLine(SplitLineFeature),
    /// The bodies of the surface of a control cage.
    Subd(SubdFeature),
    /// The solids and sheets of a STEP file.
    Import(ImportFeature),
}

impl Feature {
    /// The name and whether the feature is suppressed.
    pub fn header(&self) -> &FeatureHeader {
        match self {
            Feature::Sketch(f) => f.header(),
            Feature::TransformSketch(f) => f.header(),
            Feature::Extrude(f) => f.header(),
            Feature::Revolve(f) => f.header(),
            Feature::Sweep(f) => f.header(),
            Feature::Loft(f) => f.header(),
            Feature::Boolean(f) => f.header(),
            Feature::Fillet(f) => f.header(),
            Feature::Chamfer(f) => f.header(),
            Feature::Hole(f) => f.header(),
            Feature::Plane(f) => f.header(),
            Feature::Point(f) => f.header(),
            Feature::Helix(f) => f.header(),
            Feature::ProjectCurve(f) => f.header(),
            Feature::EditCurve(f) => f.header(),
            Feature::Mirror(f) => f.header(),
            Feature::Pattern(f) => f.header(),
            Feature::DeleteFace(f) => f.header(),
            Feature::DeleteBody(f) => f.header(),
            Feature::TrimSurface(f) => f.header(),
            Feature::CutWithSurface(f) => f.header(),
            Feature::ExtendSurface(f) => f.header(),
            Feature::OffsetSurface(f) => f.header(),
            Feature::PlanarSurface(f) => f.header(),
            Feature::MeowNurbs(f) => f.header(),
            Feature::Freeform(f) => f.header(),
            Feature::Knit(f) => f.header(),
            Feature::Thicken(f) => f.header(),
            Feature::Transform(f) => f.header(),
            Feature::Hollow(f) => f.header(),
            Feature::Rib(f) => f.header(),
            Feature::MoveFace(f) => f.header(),
            Feature::Lip(f) => f.header(),
            Feature::PipeCut(f) => f.header(),
            Feature::Draft(f) => f.header(),
            Feature::SplitLine(f) => f.header(),
            Feature::Subd(f) => f.header(),
            Feature::Import(f) => f.header(),
        }
    }

    /// The name, e.g. Extrude 1.
    pub fn name(&self) -> &Name {
        self.header().name()
    }

    /// The kind of feature, the token of its name.
    pub fn kind(&self) -> Token {
        match self {
            Feature::TransformSketch(_) => Token::TransformSketch,
            Feature::Sketch(f) => match f.placement() {
                SketchPlacement::Plane { .. } => Token::Sketch,
                SketchPlacement::Space => Token::SpatialSketch,
                SketchPlacement::Faces { .. } => Token::SurfaceSketch,
            },
            Feature::Extrude(_) => Token::Extrude,
            Feature::Revolve(_) => Token::Revolve,
            Feature::Sweep(_) => Token::Sweep,
            Feature::Loft(_) => Token::Loft,
            Feature::Boolean(_) => Token::Boolean,
            Feature::Fillet(_) => Token::Fillet,
            Feature::Chamfer(_) => Token::Chamfer,
            Feature::Hole(_) => Token::Hole,
            Feature::Plane(_) => Token::Plane,
            Feature::Point(_) => Token::ConstructionPoint,
            Feature::Helix(_) => Token::Helix,
            Feature::ProjectCurve(_) => Token::ProjectCurve,
            Feature::EditCurve(_) => Token::EditCurve,
            Feature::Mirror(_) => Token::Mirror,
            Feature::Pattern(f) => f.layout().kind(),
            Feature::DeleteFace(_) => Token::DeleteFace,
            Feature::DeleteBody(_) => Token::DeleteBody,
            Feature::TrimSurface(_) => Token::TrimSurface,
            Feature::CutWithSurface(_) => Token::CutWithSurface,
            Feature::ExtendSurface(_) => Token::ExtendSurface,
            Feature::OffsetSurface(_) => Token::OffsetSurface,
            Feature::PlanarSurface(_) => Token::PlanarSurface,
            Feature::MeowNurbs(_) => Token::MeowNurbs,
            Feature::Freeform(_) => Token::Freeform,
            Feature::Knit(_) => Token::Knit,
            Feature::Thicken(_) => Token::Thicken,
            Feature::Transform(_) => Token::Transform,
            Feature::Hollow(_) => Token::Hollow,
            Feature::Rib(_) => Token::Rib,
            Feature::MoveFace(_) => Token::MoveFace,
            Feature::Lip(_) => Token::Lip,
            Feature::PipeCut(_) => Token::PipeCut,
            Feature::Draft(_) => Token::Draft,
            Feature::SplitLine(_) => Token::SplitLine,
            Feature::Subd(_) => Token::Subd,
            Feature::Import(_) => Token::Import,
        }
    }

    /// True if the feature is suppressed: it acts like a feature that does nothing.
    pub fn is_suppressed(&self) -> bool {
        self.header().is_suppressed()
    }

    /// Suppresses the feature or brings it back.
    pub fn set_suppressed(&mut self, suppressed: bool) {
        self.header_mut().set_suppressed(suppressed);
    }

    /// The header to write.
    pub(crate) fn header_mut(&mut self) -> &mut FeatureHeader {
        match self {
            Feature::Sketch(f) => f.header_mut(),
            Feature::TransformSketch(f) => f.header_mut(),
            Feature::Extrude(f) => f.header_mut(),
            Feature::Revolve(f) => f.header_mut(),
            Feature::Sweep(f) => f.header_mut(),
            Feature::Loft(f) => f.header_mut(),
            Feature::Boolean(f) => f.header_mut(),
            Feature::Fillet(f) => f.header_mut(),
            Feature::Chamfer(f) => f.header_mut(),
            Feature::Hole(f) => f.header_mut(),
            Feature::Plane(f) => f.header_mut(),
            Feature::Point(f) => f.header_mut(),
            Feature::Helix(f) => f.header_mut(),
            Feature::ProjectCurve(f) => f.header_mut(),
            Feature::EditCurve(f) => f.header_mut(),
            Feature::Mirror(f) => f.header_mut(),
            Feature::Pattern(f) => f.header_mut(),
            Feature::DeleteFace(f) => f.header_mut(),
            Feature::DeleteBody(f) => f.header_mut(),
            Feature::TrimSurface(f) => f.header_mut(),
            Feature::CutWithSurface(f) => f.header_mut(),
            Feature::ExtendSurface(f) => f.header_mut(),
            Feature::OffsetSurface(f) => f.header_mut(),
            Feature::PlanarSurface(f) => f.header_mut(),
            Feature::MeowNurbs(f) => f.header_mut(),
            Feature::Freeform(f) => f.header_mut(),
            Feature::Knit(f) => f.header_mut(),
            Feature::Thicken(f) => f.header_mut(),
            Feature::Transform(f) => f.header_mut(),
            Feature::Hollow(f) => f.header_mut(),
            Feature::Rib(f) => f.header_mut(),
            Feature::MoveFace(f) => f.header_mut(),
            Feature::Lip(f) => f.header_mut(),
            Feature::PipeCut(f) => f.header_mut(),
            Feature::Draft(f) => f.header_mut(),
            Feature::SplitLine(f) => f.header_mut(),
            Feature::Subd(f) => f.header_mut(),
            Feature::Import(f) => f.header_mut(),
        }
    }

    /// True if the feature builds construction geometry and changes no body: a sketch, a construction plane, point or
    /// curve.
    pub fn is_construction(&self) -> bool {
        matches!(
            self,
            Feature::Sketch(_)
                | Feature::TransformSketch(_)
                | Feature::Plane(_)
                | Feature::Point(_)
                | Feature::Helix(_)
                | Feature::ProjectCurve(_)
                | Feature::EditCurve(_)
        )
    }

    /// True if the feature shows an object of its own the user can hide in the views: every construction feature
    /// ([`Feature::is_construction`]) but a Transform Sketch that moves a sketch, which shows nothing of its own.
    /// Hiding changes no state.
    pub fn is_hideable(&self) -> bool {
        match self {
            // A move shows nothing of its own: the moved sketch is its source's.
            Feature::TransformSketch(f) => f.makes_sketch(),
            _ => self.is_construction(),
        }
    }

    /// True if the feature is hidden: its sketch, its plane, its point or its curve is left out of the views. False for
    /// a feature that cannot be hidden ([`Feature::is_hideable`]).
    pub fn is_hidden(&self) -> bool {
        match self {
            Feature::Sketch(f) => f.is_hidden(),
            Feature::TransformSketch(f) => f.is_hidden(),
            Feature::Plane(f) => f.is_hidden(),
            Feature::Point(f) => f.is_hidden(),
            Feature::Helix(f) => f.is_hidden(),
            Feature::ProjectCurve(f) => f.is_hidden(),
            Feature::EditCurve(f) => f.is_hidden(),
            Feature::Extrude(_)
            | Feature::Revolve(_)
            | Feature::Sweep(_)
            | Feature::Loft(_)
            | Feature::Boolean(_)
            | Feature::Fillet(_)
            | Feature::Chamfer(_)
            | Feature::Hole(_)
            | Feature::Mirror(_)
            | Feature::Pattern(_)
            | Feature::DeleteFace(_)
            | Feature::DeleteBody(_)
            | Feature::TrimSurface(_)
            | Feature::CutWithSurface(_)
            | Feature::ExtendSurface(_)
            | Feature::OffsetSurface(_)
            | Feature::PlanarSurface(_)
            | Feature::MeowNurbs(_)
            | Feature::Freeform(_)
            | Feature::Thicken(_)
            | Feature::Transform(_)
            | Feature::Hollow(_)
            | Feature::Rib(_)
            | Feature::MoveFace(_)
            | Feature::Lip(_)
            | Feature::PipeCut(_)
            | Feature::Draft(_)
            | Feature::SplitLine(_)
            | Feature::Subd(_)
            | Feature::Import(_)
            | Feature::Knit(_) => false,
        }
    }

    /// Hides the sketch, the plane, the point or the curve of the feature, or shows it again.
    ///
    /// # Preconditions
    /// The feature can be hidden ([`Feature::is_hideable`]).
    pub fn set_hidden(&mut self, hidden: bool) {
        match self {
            Feature::Sketch(f) => f.set_hidden(hidden),
            Feature::TransformSketch(f) => f.set_hidden(hidden),
            Feature::Plane(f) => f.set_hidden(hidden),
            Feature::Point(f) => f.set_hidden(hidden),
            Feature::Helix(f) => f.set_hidden(hidden),
            Feature::ProjectCurve(f) => f.set_hidden(hidden),
            Feature::EditCurve(f) => f.set_hidden(hidden),
            other => panic!(
                "{} is a sketch, a plane, a point or a helix feature, which can be hidden",
                other.name().to_text()
            ),
        }
    }

    /// Takes over what the user set on `old` apart from its parameters: whether it is suppressed and, between two
    /// features that can be hidden, whether it is hidden. Fills a gap: a feature built anew from changed parameters
    /// (or an edited sketch) keeps these settings of the feature it replaces.
    pub fn adopt_settings(&mut self, old: &Feature) {
        self.set_suppressed(old.is_suppressed());
        if self.is_hideable() && old.is_hideable() {
            self.set_hidden(old.is_hidden());
        }
    }

    /// The stored sketch of the feature that the sketcher edits: that of a sketch feature, the copy of a Transform
    /// Sketch; none for every other feature (a move or a linked copy of a sketch has none of its own).
    pub fn edited_sketch(&self) -> Option<&Sketch> {
        match self {
            Feature::Sketch(f) => Some(f.sketch()),
            Feature::TransformSketch(f) => f.copy().map(|sketch| &**sketch),
            _ => None,
        }
    }

    /// Replaces the stored sketch the sketcher edits ([`Feature::edited_sketch`]), e.g. by the sketch as it is edited
    /// or by one with the values of its driven dimensions; nothing else of the feature changes.
    ///
    /// # Preconditions
    /// The feature has an edited sketch; `sketch` has its name and its space.
    pub fn set_edited_sketch(&mut self, sketch: Arc<Sketch>) {
        match self {
            Feature::Sketch(f) => f.set_sketch(sketch),
            Feature::TransformSketch(f) => f.set_copy(sketch),
            other => panic!("{} edits no sketch", other.name().to_text()),
        }
    }

    /// The sketch the sketcher edits ([`Feature::edited_sketch`]) placed where the feature places it on `input`, the
    /// state before the feature, not solved, with the Faces laid flat that place it (none in a plane and in space):
    /// what the sketcher opens when the feature was not computed, so that the user can repair it. The references
    /// resolve as in [`Feature::regenerate`].
    ///
    /// # Preconditions
    /// The feature has an edited sketch.
    ///
    /// # Errors
    /// Those of placing the sketch: [`SketchFeature::placed_on`], or the steps of a Transform Sketch before its result
    /// ([`TransformSketchFeature::regenerate`]).
    ///
    /// # Cost
    /// That of placing the sketch and a clone of it with its points carried to where it lies.
    pub fn edited_sketch_placed(&self, input: &State) -> Result<(Sketch, Option<Arc<SurfacePlacement>>), FeatureError> {
        match self {
            Feature::Sketch(f) => {
                let (frame, faces) = f.placed_on(input)?;
                Ok((f.sketch_placed(frame, faces.as_ref()), faces))
            }
            Feature::TransformSketch(f) => {
                let operation = Cell::new(None);
                let mut ctx = Regeneration::new(self, input, &[], &[], &operation);
                f.copy_placed(&mut ctx)
            }
            other => panic!("{} edits no sketch", other.name().to_text()),
        }
    }

    /// Every reference of the feature, in a fixed order, for reordering and refreshing.
    ///
    /// # Cost
    /// One allocation of a pointer per reference.
    pub fn references(&self) -> Vec<&Reference> {
        match self {
            Feature::Sketch(f) => f.references(),
            Feature::TransformSketch(f) => f.references(),
            Feature::Extrude(f) => f.references(),
            Feature::Revolve(f) => f.references(),
            Feature::Sweep(f) => f.references(),
            Feature::Loft(f) => f.references(),
            Feature::Boolean(f) => f.references(),
            Feature::Fillet(f) => f.references(),
            Feature::Chamfer(f) => f.references(),
            Feature::Hole(f) => f.references(),
            Feature::Plane(f) => f.references(),
            Feature::Point(f) => f.references(),
            Feature::Helix(f) => f.references(),
            Feature::ProjectCurve(f) => f.references(),
            Feature::EditCurve(f) => f.references(),
            Feature::Mirror(f) => f.references(),
            Feature::Pattern(f) => f.references(),
            Feature::DeleteFace(f) => f.references(),
            Feature::DeleteBody(f) => f.references(),
            Feature::TrimSurface(f) => f.references(),
            Feature::CutWithSurface(f) => f.references(),
            Feature::ExtendSurface(f) => f.references(),
            Feature::OffsetSurface(f) => f.references(),
            Feature::PlanarSurface(f) => f.references(),
            Feature::MeowNurbs(f) => f.references(),
            Feature::Freeform(f) => f.references(),
            Feature::Knit(f) => f.references(),
            Feature::Thicken(f) => f.references(),
            Feature::Transform(f) => f.references(),
            Feature::Hollow(f) => f.references(),
            Feature::Rib(f) => f.references(),
            Feature::MoveFace(f) => f.references(),
            Feature::Lip(f) => f.references(),
            Feature::PipeCut(f) => f.references(),
            Feature::Draft(f) => f.references(),
            Feature::SplitLine(f) => f.references(),
            Feature::Subd(f) => f.references(),
            Feature::Import(_) => Vec::new(),
        }
    }

    /// Replaces reference number `index` in the order of [`Feature::references`], when it is refreshed. Fills a gap:
    /// the references of a sketch feature lie partly in its sketch, which hands out no writable borrows of them.
    ///
    /// # Preconditions
    /// `index` is below the number of references.
    pub fn set_reference(&mut self, index: usize, reference: Reference) {
        match self {
            Feature::Sketch(f) => f.set_reference(index, reference),
            Feature::TransformSketch(f) => f.set_reference(index, reference),
            Feature::Extrude(f) => f.set_reference(index, reference),
            Feature::Revolve(f) => f.set_reference(index, reference),
            Feature::Sweep(f) => f.set_reference(index, reference),
            Feature::Loft(f) => f.set_reference(index, reference),
            Feature::Boolean(f) => f.set_reference(index, reference),
            Feature::Fillet(f) => f.set_reference(index, reference),
            Feature::Chamfer(f) => f.set_reference(index, reference),
            Feature::Hole(f) => f.set_reference(index, reference),
            Feature::Plane(f) => f.set_reference(index, reference),
            Feature::Point(f) => f.set_reference(index, reference),
            Feature::Helix(f) => f.set_reference(index, reference),
            Feature::ProjectCurve(f) => f.set_reference(index, reference),
            Feature::EditCurve(f) => f.set_reference(index, reference),
            Feature::Mirror(f) => f.set_reference(index, reference),
            Feature::Pattern(f) => f.set_reference(index, reference),
            Feature::DeleteFace(f) => f.set_reference(index, reference),
            Feature::DeleteBody(f) => f.set_reference(index, reference),
            Feature::TrimSurface(f) => f.set_reference(index, reference),
            Feature::CutWithSurface(f) => f.set_reference(index, reference),
            Feature::ExtendSurface(f) => f.set_reference(index, reference),
            Feature::OffsetSurface(f) => f.set_reference(index, reference),
            Feature::PlanarSurface(f) => f.set_reference(index, reference),
            Feature::MeowNurbs(f) => f.set_reference(index, reference),
            Feature::Freeform(f) => f.set_reference(index, reference),
            Feature::Knit(f) => f.set_reference(index, reference),
            Feature::Thicken(f) => f.set_reference(index, reference),
            Feature::Transform(f) => f.set_reference(index, reference),
            Feature::Hollow(f) => f.set_reference(index, reference),
            Feature::Rib(f) => f.set_reference(index, reference),
            Feature::MoveFace(f) => f.set_reference(index, reference),
            Feature::Lip(f) => f.set_reference(index, reference),
            Feature::PipeCut(f) => f.set_reference(index, reference),
            Feature::Draft(f) => f.set_reference(index, reference),
            Feature::SplitLine(f) => f.set_reference(index, reference),
            Feature::Subd(f) => f.set_reference(index, reference),
            Feature::Import(f) => panic!("{} has no references, none at {index}", f.header().name().to_text()),
        }
    }

    /// The feature with every reference whose name `mapped` changes naming that name instead, of the same kind; the
    /// others as they are. E.g. a seed feature of a copy, whose references to objects of earlier seed features name
    /// their copies ([`crate::CopyOf::mapped`]).
    ///
    /// # Cost
    /// A clone of the feature and a call of `mapped` per reference.
    pub(crate) fn with_references_mapped(&self, mapped: impl Fn(&Name) -> Name) -> Feature {
        let mut feature = self.clone();
        for (index, reference) in self.references().iter().enumerate() {
            let name = mapped(reference.name());
            if !name.same_node(reference.name()) {
                feature.set_reference(index, Reference::restore(reference.kind(), name));
            }
        }
        feature
    }

    /// The numbers the feature has as it is ([`FeatureParameter`]), with their kinds and values, in a fixed order: the
    /// order each kind of feature lists its numbers in (e.g. the extent or its sides, the offset of the start and the
    /// drafts of an extrusion; the sets of a fillet or a chamfer by their index). E.g. for an application that lets
    /// the user pick a number of a seed feature to vary in a pattern, or for the drivers of the numbers.
    ///
    /// # Returns
    /// Per number its kind and its value: a real value in mm, rad, a share or plain as its kind says, or a count.
    ///
    /// # Cost
    /// A clone of the feature and one allocation.
    ///
    /// # Examples
    /// ```
    /// use pm_expression::{Number, NumberKind};
    /// use pm_features::{EndCondition, ExtrudeExtent, ExtrudeFeature, Feature, FeatureParameter, ProfileResult,
    ///     ToolOperation};
    /// use pm_naming::{EntityKind, Name, Reference, Token};
    ///
    /// let region = Reference::restore(EntityKind::Region, Name::numbered(None, Token::Region, 1));
    /// let blind = ExtrudeExtent::OneSide(EndCondition::Blind(5.0));
    /// let result = ProfileResult::Solid(ToolOperation::NewBody);
    /// let name = Name::numbered(None, Token::Extrude, 1);
    /// let extrusion = Feature::Extrude(ExtrudeFeature::new(name, vec![region], blind, false, result));
    /// assert_eq!(extrusion.parameters(), [(FeatureParameter::Extent, NumberKind::Length, Number::Real(5.0))]);
    /// ```
    pub fn parameters(&self) -> Vec<(FeatureParameter, NumberKind, Number)> {
        self.clone()
            .numbers_mut()
            .into_iter()
            .map(|(parameter, slot)| (parameter, slot.kind(), slot.get()))
            .collect()
    }

    /// The number `parameter` of the feature; none where it has none as it is.
    ///
    /// # Parameters
    /// - `parameter`: which number.
    ///
    /// # Returns
    /// Its value, as [`Feature::parameters`] gives it.
    ///
    /// # Cost
    /// As [`Feature::parameters`].
    ///
    /// # Examples
    /// ```
    /// use pm_expression::Number;
    /// use pm_features::{EndCondition, ExtrudeExtent, ExtrudeFeature, Feature, FeatureParameter, ProfileResult,
    ///     ToolOperation};
    /// use pm_naming::{EntityKind, Name, Reference, Token};
    ///
    /// let region = Reference::restore(EntityKind::Region, Name::numbered(None, Token::Region, 1));
    /// let blind = ExtrudeExtent::OneSide(EndCondition::Blind(5.0));
    /// let result = ProfileResult::Solid(ToolOperation::NewBody);
    /// let name = Name::numbered(None, Token::Extrude, 1);
    /// let extrusion = Feature::Extrude(ExtrudeFeature::new(name, vec![region], blind, false, result));
    /// assert_eq!(extrusion.number(FeatureParameter::Extent), Some(Number::Real(5.0)));
    /// // A one-sided extrusion has no second side.
    /// assert_eq!(extrusion.number(FeatureParameter::Second), None);
    /// ```
    pub fn number(&self, parameter: FeatureParameter) -> Option<Number> {
        self.clone()
            .numbers_mut()
            .into_iter()
            .find(|(p, _)| *p == parameter)
            .map(|(_, slot)| slot.get())
    }

    /// The feature with the number `parameter` set to `number`, everything else as it is; e.g. for an instance of a
    /// pattern that varies it, or the value of its driver.
    ///
    /// # Parameters
    /// - `parameter`: which number.
    /// - `number`: its new value, in the unit of its kind.
    ///
    /// # Returns
    /// The changed feature.
    ///
    /// # Preconditions
    /// The feature has the number as it is ([`Feature::parameters`]); `number` is a count for a count and a real value
    /// for every other kind.
    ///
    /// # Cost
    /// A clone of the feature.
    ///
    /// # Examples
    /// ```
    /// use pm_expression::Number;
    /// use pm_features::{EndCondition, ExtrudeExtent, ExtrudeFeature, Feature, FeatureParameter, ProfileResult,
    ///     ToolOperation};
    /// use pm_naming::{EntityKind, Name, Reference, Token};
    ///
    /// let region = Reference::restore(EntityKind::Region, Name::numbered(None, Token::Region, 1));
    /// let blind = ExtrudeExtent::OneSide(EndCondition::Blind(5.0));
    /// let result = ProfileResult::Solid(ToolOperation::NewBody);
    /// let name = Name::numbered(None, Token::Extrude, 1);
    /// let extrusion = Feature::Extrude(ExtrudeFeature::new(name, vec![region], blind, false, result));
    /// let longer = extrusion.with_number(FeatureParameter::Extent, Number::Real(8.0));
    /// assert_eq!(longer.number(FeatureParameter::Extent), Some(Number::Real(8.0)));
    /// ```
    pub fn with_number(&self, parameter: FeatureParameter, number: Number) -> Feature {
        let mut feature = self.clone();
        let slot = feature
            .numbers_mut()
            .into_iter()
            .find(|(p, _)| *p == parameter)
            .map(|(_, slot)| slot);
        match slot {
            Some(slot) => slot.set(number),
            None => panic!("{} has the number {parameter:?}", self.name().to_text()),
        }
        feature
    }

    /// The numbers of the feature as it is, to read or write, in the order of [`Feature::parameters`].
    fn numbers_mut(&mut self) -> Vec<(FeatureParameter, NumberSlot<'_>)> {
        match self {
            Feature::Extrude(f) => f.numbers(),
            Feature::Revolve(f) => f.numbers(),
            Feature::Sweep(f) => f.numbers(),
            Feature::Fillet(f) => f.numbers(),
            Feature::Chamfer(f) => f.numbers(),
            Feature::Plane(f) => f.numbers(),
            Feature::Point(f) => f.numbers(),
            Feature::Helix(f) => f.numbers(),
            Feature::ProjectCurve(f) => f.numbers(),
            Feature::EditCurve(f) => f.numbers(),
            Feature::Hole(f) => f.numbers(),
            Feature::Pattern(f) => f.numbers(),
            Feature::ExtendSurface(f) => f.numbers(),
            Feature::Knit(f) => f.numbers(),
            Feature::OffsetSurface(f) => f.numbers(),
            Feature::MeowNurbs(f) => f.numbers(),
            Feature::Freeform(f) => f.numbers(),
            Feature::Thicken(f) => f.numbers(),
            Feature::Transform(f) => f.numbers(),
            Feature::Hollow(f) => f.numbers(),
            Feature::Rib(f) => f.numbers(),
            Feature::MoveFace(f) => f.numbers(),
            Feature::Lip(f) => f.numbers(),
            Feature::Draft(f) => f.numbers(),
            Feature::TransformSketch(f) => f.numbers(),
            Feature::Sketch(_)
            | Feature::Loft(_)
            | Feature::Boolean(_)
            | Feature::Mirror(_)
            | Feature::DeleteFace(_)
            | Feature::DeleteBody(_)
            | Feature::TrimSurface(_)
            | Feature::CutWithSurface(_)
            | Feature::PlanarSurface(_)
            | Feature::SplitLine(_)
            | Feature::PipeCut(_)
            | Feature::Subd(_)
            | Feature::Import(_) => Vec::new(),
        }
    }

    /// Takes the feature into a mirror image, for its copy under a reflection: a sketch moves into the mirror image
    /// with the opposite normal ([`State::move_sketch`]), so every input given relative to the normal of a sketch or
    /// as the sense of a turn is reversed (the side of an extrusion and of a hole, the turn of a revolution, the twist
    /// of a sweep). An input given relative to a face or an edge, whose normal the reflection takes along, or as an
    /// amount stays.
    pub(crate) fn reflect(&mut self, state: &State) {
        match self {
            Feature::Extrude(f) => f.reflect(state),
            Feature::Revolve(f) => f.reflect(),
            Feature::Sweep(f) => f.reflect(),
            Feature::Hole(f) => f.reflect(),
            Feature::Transform(f) => f.reflect(),
            Feature::Rib(f) => f.reflect(),
            Feature::Sketch(_)
            | Feature::TransformSketch(_)
            | Feature::Loft(_)
            | Feature::Boolean(_)
            | Feature::Fillet(_)
            | Feature::Chamfer(_)
            | Feature::Plane(_)
            | Feature::Point(_)
            | Feature::Helix(_)
            | Feature::ProjectCurve(_)
            | Feature::EditCurve(_)
            | Feature::Mirror(_)
            | Feature::Pattern(_)
            | Feature::DeleteFace(_)
            | Feature::DeleteBody(_)
            | Feature::TrimSurface(_)
            | Feature::CutWithSurface(_)
            | Feature::ExtendSurface(_)
            | Feature::OffsetSurface(_)
            | Feature::PlanarSurface(_)
            | Feature::MeowNurbs(_)
            | Feature::Freeform(_)
            | Feature::Knit(_)
            | Feature::Thicken(_)
            | Feature::Hollow(_)
            | Feature::MoveFace(_)
            | Feature::Lip(_)
            | Feature::PipeCut(_)
            | Feature::Draft(_)
            | Feature::SplitLine(_)
            | Feature::Subd(_)
            | Feature::Import(_) => {}
        }
    }

    /// Whether the feature holds content in space itself, which its copy carries ([`Feature::carry`]): the cage of a
    /// Subd feature and the bodies of an import.
    pub(crate) fn holds_content_in_space(&self) -> bool {
        matches!(self, Feature::Subd(_) | Feature::Import(_))
    }

    /// What the feature does with the tools it builds, and the index of the first reference of its scope among
    /// [`Feature::references`]: the operation of an Extrude, a Revolve, a Sweep or a Loft with a solid or a thin result,
    /// the removal of a Hole, the addition of a Rib. None for every other feature, which builds no tools: a surface
    /// result makes sheets, and the others change the bodies they are given. A Geometry pattern copies these tools
    /// ([`crate::Seed::Geometry`]).
    pub(crate) fn tool_operation(&self) -> Option<(ToolOperation, usize)> {
        let of_profile = |result: &ProfileResult, first: usize| result.operation().map(|op| (op.clone(), first));
        match self {
            Feature::Extrude(f) => of_profile(f.result(), f.first_scope()),
            Feature::Revolve(f) => of_profile(f.result(), f.first_scope()),
            Feature::Sweep(f) => of_profile(f.result(), f.first_scope()),
            Feature::Loft(f) => of_profile(f.result(), f.first_scope()),
            Feature::Hole(f) => Some(f.tool_operation()),
            Feature::Rib(f) => Some(f.tool_operation()),
            Feature::Sketch(_)
            | Feature::TransformSketch(_)
            | Feature::Boolean(_)
            | Feature::Fillet(_)
            | Feature::Chamfer(_)
            | Feature::Plane(_)
            | Feature::Point(_)
            | Feature::Helix(_)
            | Feature::ProjectCurve(_)
            | Feature::EditCurve(_)
            | Feature::Mirror(_)
            | Feature::Pattern(_)
            | Feature::DeleteFace(_)
            | Feature::DeleteBody(_)
            | Feature::TrimSurface(_)
            | Feature::CutWithSurface(_)
            | Feature::ExtendSurface(_)
            | Feature::OffsetSurface(_)
            | Feature::PlanarSurface(_)
            | Feature::MeowNurbs(_)
            | Feature::Freeform(_)
            | Feature::Knit(_)
            | Feature::Thicken(_)
            | Feature::Transform(_)
            | Feature::Hollow(_)
            | Feature::MoveFace(_)
            | Feature::Lip(_)
            | Feature::PipeCut(_)
            | Feature::Draft(_)
            | Feature::SplitLine(_)
            | Feature::Subd(_)
            | Feature::Import(_) => None,
        }
    }

    /// The seed of the feature if it is a pattern or a mirror; none for every other feature.
    pub(crate) fn seed(&self) -> Option<&Seed> {
        match self {
            Feature::Pattern(f) => Some(f.seed()),
            Feature::Mirror(f) => Some(f.seed()),
            _ => None,
        }
    }

    /// Carries what the feature holds in space by `motion`, a rigid motion or a reflection, for its copy: the cage of a
    /// Subd feature moves ([`SubdFeature::moved`]), the bodies of an import are moved after it reads them
    /// ([`ImportFeature::moved`]). Every other feature places what it builds by a sketch, a face, an edge or a body,
    /// which move with the state of the copy, so it holds nothing to carry.
    pub(crate) fn carry(&mut self, motion: &Transform) {
        match self {
            Feature::Subd(f) => f.moved(motion),
            Feature::Import(f) => f.moved(motion),
            Feature::Sketch(_)
            | Feature::TransformSketch(_)
            | Feature::Extrude(_)
            | Feature::Revolve(_)
            | Feature::Sweep(_)
            | Feature::Loft(_)
            | Feature::Boolean(_)
            | Feature::Fillet(_)
            | Feature::Chamfer(_)
            | Feature::Hole(_)
            | Feature::Plane(_)
            | Feature::Point(_)
            | Feature::Helix(_)
            | Feature::ProjectCurve(_)
            | Feature::EditCurve(_)
            | Feature::Mirror(_)
            | Feature::Pattern(_)
            | Feature::DeleteFace(_)
            | Feature::DeleteBody(_)
            | Feature::TrimSurface(_)
            | Feature::CutWithSurface(_)
            | Feature::ExtendSurface(_)
            | Feature::OffsetSurface(_)
            | Feature::PlanarSurface(_)
            | Feature::MeowNurbs(_)
            | Feature::Freeform(_)
            | Feature::Knit(_)
            | Feature::Thicken(_)
            | Feature::Transform(_)
            | Feature::Hollow(_)
            | Feature::Rib(_)
            | Feature::MoveFace(_)
            | Feature::Lip(_)
            | Feature::PipeCut(_)
            | Feature::Draft(_)
            | Feature::SplitLine(_) => {}
        }
    }

    /// The names a feature holds besides its references, of objects it finds by name: the seed features of a pattern or
    /// a mirror ([`crate::Seed::Features`], [`crate::Seed::Geometry`]), the dimensions a pattern runs along and the
    /// numbers it varies; none for the other kinds.
    pub fn named(&self) -> Vec<Name> {
        match self {
            Feature::Mirror(f) => f.seed().features().to_vec(),
            Feature::Pattern(f) => f.named(),
            Feature::Sketch(_)
            | Feature::TransformSketch(_)
            | Feature::Extrude(_)
            | Feature::Revolve(_)
            | Feature::Sweep(_)
            | Feature::Loft(_)
            | Feature::Boolean(_)
            | Feature::Fillet(_)
            | Feature::Chamfer(_)
            | Feature::Hole(_)
            | Feature::Plane(_)
            | Feature::Point(_)
            | Feature::Helix(_)
            | Feature::ProjectCurve(_)
            | Feature::EditCurve(_)
            | Feature::DeleteFace(_)
            | Feature::DeleteBody(_)
            | Feature::TrimSurface(_)
            | Feature::CutWithSurface(_)
            | Feature::ExtendSurface(_)
            | Feature::OffsetSurface(_)
            | Feature::PlanarSurface(_)
            | Feature::MeowNurbs(_)
            | Feature::Freeform(_)
            | Feature::Knit(_)
            | Feature::Thicken(_)
            | Feature::Transform(_)
            | Feature::Hollow(_)
            | Feature::Rib(_)
            | Feature::MoveFace(_)
            | Feature::Lip(_)
            | Feature::PipeCut(_)
            | Feature::Draft(_)
            | Feature::SplitLine(_)
            | Feature::Subd(_)
            | Feature::Import(_) => Vec::new(),
        }
    }

    /// The names of the features the references of this feature and the names it holds ([`Feature::named`]) name,
    /// sorted, without duplicates: the features it must stay behind.
    ///
    /// # Cost
    /// O(nodes of the names of the references).
    pub fn depends_on(&self) -> Vec<Name> {
        let mut features: Vec<Name> = self
            .references()
            .iter()
            .flat_map(|r| r.name().features())
            .chain(self.named().iter().flat_map(Name::features))
            .collect();
        features.sort();
        features.dedup();
        features
    }

    /// The names of the construction features consumed, sorted, without duplicates: the
    /// features that are its input and nothing beside it, which an application shows inside the feature and hides
    /// once the feature uses them.
    ///
    /// - A sketch consumes the construction plane it lies on.
    /// - An extrusion and a revolution consume the sketches of their profile, its regions and the curves of a surface.
    /// - A revolution also consumes the sketch of a drawn axis. An axis along an Edge leaves its Body independent.
    /// - A sweep consumes its profile sketches and the sketches or construction Curves of its path.
    /// - A loft consumes the sketches of its sections and of the guides drawn in sketches.
    /// - A hole consumes the sketches of its points.
    /// - A planar surface consumes the sketches of the regions and curves of its boundary.
    /// - A rib consumes the sketches of its curves.
    /// - A meowNURBS fill consumes the sketches of the curves of its boundary and of its guides.
    /// - A projection of curves consumes the sketches of its source; a construction curve of its source stays shown.
    ///
    /// Nothing else consumes: a reference that says where or how far (the end of an
    /// extrusion, the plane of a mirror, the base of a construction plane, the source of a derivation) leaves its
    /// object a feature of its own, which other features go on using as the user sees it.
    ///
    /// The answer comes from the names of the references, not from what they resolve to: a region, an entity, a piece
    /// and a point name their sketch ([`Name::owning_feature`]), and a construction plane is named as its feature. It holds
    /// for a feature that failed or lies behind the rollback marker as well.
    ///
    /// # Returns
    /// The names of the features consumed; empty for a kind that consumes nothing.
    ///
    /// # Cost
    /// O(nodes of the chains of the names of the references), one allocation per name.
    ///
    /// # Examples
    /// ```
    /// use pm_features::{EndCondition, ExtrudeExtent, ExtrudeFeature, Feature, ProfileResult, ToolOperation};
    /// use pm_naming::{EntityKind, Name, Reference, Token};
    ///
    /// let sketch = Name::numbered(None, Token::Sketch, 1);
    /// let region = Reference::restore(EntityKind::Region, Name::created(sketch.clone(), Token::Region, vec![]));
    /// let extrusion = Feature::Extrude(ExtrudeFeature::new(
    ///     Name::numbered(None, Token::Extrude, 1),
    ///     vec![region],
    ///     ExtrudeExtent::OneSide(EndCondition::Blind(5.0)),
    ///     false,
    ///     ProfileResult::Solid(ToolOperation::NewBody),
    /// ));
    /// // The region lies in Sketch 1, so the extrusion consumes it.
    /// assert_eq!(extrusion.consumes(), vec![sketch]);
    /// ```
    pub fn consumes(&self) -> Vec<Name> {
        let objects: Vec<&Reference> = match self {
            Feature::TransformSketch(f) => return f.consumed_plane(),
            Feature::Sketch(f) => {
                // A construction plane is named as its feature; a face or a base plane is no feature to consume.
                return f
                    .placement()
                    .references()
                    .into_iter()
                    .filter(|r| r.kind() == EntityKind::Plane)
                    .map(|r| r.name().clone())
                    .collect();
            }
            Feature::Extrude(f) => f.profile().iter().collect(),
            Feature::Revolve(f) => f.profile().iter().chain([f.axis()]).collect(),
            Feature::Sweep(f) => f.profile().iter().chain(f.path()).collect(),
            Feature::Loft(f) => f.profile().iter().chain(f.guides()).collect(),
            Feature::ProjectCurve(f) => f.source().iter().collect(),
            Feature::EditCurve(f) => f.inputs().iter().collect(),
            Feature::Hole(f) => f.locations().iter().collect(),
            Feature::PlanarSurface(f) => f.boundary().iter().collect(),
            Feature::Rib(f) => f.profile().iter().collect(),
            Feature::MeowNurbs(f) => f.references(),
            Feature::SplitLine(f) => f.references(),
            Feature::Subd(_)
            | Feature::Import(_)
            | Feature::Boolean(_)
            | Feature::Fillet(_)
            | Feature::Chamfer(_)
            | Feature::Plane(_)
            | Feature::Point(_)
            | Feature::Helix(_)
            | Feature::Mirror(_)
            | Feature::Pattern(_)
            | Feature::DeleteFace(_)
            | Feature::DeleteBody(_)
            | Feature::TrimSurface(_)
            | Feature::CutWithSurface(_)
            | Feature::ExtendSurface(_)
            | Feature::Freeform(_)
            | Feature::OffsetSurface(_)
            | Feature::Thicken(_)
            | Feature::Transform(_)
            | Feature::Hollow(_)
            | Feature::MoveFace(_)
            | Feature::Lip(_)
            | Feature::PipeCut(_)
            | Feature::Draft(_)
            | Feature::Knit(_) => Vec::new(),
        };
        let mut inputs: Vec<Name> = objects
            .into_iter()
            .filter(|r| {
                matches!(
                    r.kind(),
                    EntityKind::Sketch
                        | EntityKind::SketchEntity
                        | EntityKind::SketchPoint
                        | EntityKind::Region
                        | EntityKind::SketchPiece
                ) || (matches!(self, Feature::Sweep(_)) && r.kind() == EntityKind::Curve)
            })
            .filter_map(|r| r.name().owning_feature())
            .collect();
        inputs.sort();
        inputs.dedup();
        inputs
    }

    /// Resolves the references through `ctx`, calls operations and enters the result into the state of `ctx`; every
    /// new face gets its name from the feature.
    ///
    /// # Errors
    /// The failure of the feature, see the variants.
    pub fn regenerate(&self, ctx: &mut Regeneration<'_>) -> Result<(), FeatureError> {
        match self {
            Feature::Sketch(f) => f.regenerate(ctx),
            Feature::TransformSketch(f) => f.regenerate(ctx),
            Feature::Extrude(f) => f.regenerate(ctx),
            Feature::Revolve(f) => f.regenerate(ctx),
            Feature::Sweep(f) => f.regenerate(ctx),
            Feature::Loft(f) => f.regenerate(ctx),
            Feature::Boolean(f) => f.regenerate(ctx),
            Feature::Fillet(f) => f.regenerate(ctx),
            Feature::Chamfer(f) => f.regenerate(ctx),
            Feature::Hole(f) => f.regenerate(ctx),
            Feature::Plane(f) => f.regenerate(ctx),
            Feature::Point(f) => f.regenerate(ctx),
            Feature::Helix(f) => f.regenerate(ctx),
            Feature::ProjectCurve(f) => f.regenerate(ctx),
            Feature::EditCurve(f) => f.regenerate(ctx),
            Feature::Mirror(f) => f.regenerate(ctx),
            Feature::Pattern(f) => f.regenerate(ctx),
            Feature::DeleteFace(f) => f.regenerate(ctx),
            Feature::DeleteBody(f) => f.regenerate(ctx),
            Feature::TrimSurface(f) => f.regenerate(ctx),
            Feature::CutWithSurface(f) => f.regenerate(ctx),
            Feature::ExtendSurface(f) => f.regenerate(ctx),
            Feature::OffsetSurface(f) => f.regenerate(ctx),
            Feature::PlanarSurface(f) => f.regenerate(ctx),
            Feature::MeowNurbs(f) => f.regenerate(ctx),
            Feature::Freeform(f) => f.regenerate(ctx),
            Feature::Knit(f) => f.regenerate(ctx),
            Feature::Thicken(f) => f.regenerate(ctx),
            Feature::Transform(f) => f.regenerate(ctx),
            Feature::Hollow(f) => f.regenerate(ctx),
            Feature::Rib(f) => f.regenerate(ctx),
            Feature::MoveFace(f) => f.regenerate(ctx),
            Feature::Lip(f) => f.regenerate(ctx),
            Feature::PipeCut(f) => f.regenerate(ctx),
            Feature::Draft(f) => f.regenerate(ctx),
            Feature::SplitLine(f) => f.regenerate(ctx),
            Feature::Subd(f) => f.regenerate(ctx),
            Feature::Import(f) => f.regenerate(ctx),
        }
    }

    /// Where an application draws a mark for each length and angle of the parameters in `input`, the state before the
    /// feature: where the number lies ([`Feature::parameter_locations`]), except where a parallel line shows it nearer
    /// to the objects of the feature (the distance of a construction plane, [`PlaneFeature::parameter_marks`]). A value
    /// lies equally far along both.
    ///
    /// # Errors
    /// Those of [`Feature::parameter_locations`].
    ///
    /// # Cost
    /// That of [`Feature::parameter_locations`].
    pub fn parameter_marks(&self, input: &State) -> Result<Vec<ParameterLocation>, FeatureError> {
        let Feature::Plane(plane) = self else {
            return self.parameter_locations(input);
        };
        let operation = Cell::new(None);
        plane.parameter_marks(&mut Regeneration::new(self, input, &[], &[], &operation))
    }

    /// Where the lengths and angles of the parameters lie in `input`, the state before the feature, so that an
    /// application can draw a mark for each and let the user drag it: the lengths of an extrusion
    /// ([`ExtrudeFeature::parameter_locations`]), the angles of a revolution
    /// ([`RevolveFeature::parameter_locations`]), the radii of a fillet ([`FilletFeature::parameter_locations`]), the
    /// measures of a chamfer ([`ChamferFeature::parameter_locations`]), the distance of a construction plane ([`PlaneFeature::parameter_locations`]), the twist of a sweep
    /// ([`SweepFeature::parameter_locations`]), the measures of a hole ([`HoleFeature::parameter_locations`]), the
    /// distance of a move of faces ([`MoveFaceFeature::parameter_locations`]); none for the kinds without such a
    /// number. The references resolve as in [`Feature::regenerate`], through a context of
    /// the feature on `input` whose state is never written; the feature's result does not count, so a feature that
    /// fails (e.g. a radius too large) still tells where its numbers lie.
    ///
    /// # Errors
    /// Those of resolving the references the locations need, as for [`Feature::regenerate`].
    ///
    /// # Cost
    /// The resolution of those references and a few evaluations per number; the context clones `input` in O(1).
    pub fn parameter_locations(&self, input: &State) -> Result<Vec<ParameterLocation>, FeatureError> {
        let operation = Cell::new(None);
        let mut ctx = Regeneration::new(self, input, &[], &[], &operation);
        match self {
            Feature::Extrude(f) => f.parameter_locations(&mut ctx),
            Feature::Revolve(f) => f.parameter_locations(&mut ctx),
            Feature::Fillet(f) => f.parameter_locations(&mut ctx),
            Feature::Chamfer(f) => f.parameter_locations(&mut ctx),
            Feature::Hole(f) => f.parameter_locations(&mut ctx),
            Feature::Plane(f) => f.parameter_locations(&mut ctx),
            Feature::Sweep(f) => f.parameter_locations(&mut ctx),
            Feature::MoveFace(f) => f.parameter_locations(&mut ctx),
            Feature::Sketch(_)
            | Feature::TransformSketch(_)
            | Feature::Point(_)
            | Feature::Helix(_)
            | Feature::ProjectCurve(_)
            | Feature::EditCurve(_)
            | Feature::Loft(_)
            | Feature::Boolean(_)
            | Feature::Mirror(_)
            | Feature::Pattern(_)
            | Feature::DeleteFace(_)
            | Feature::DeleteBody(_)
            | Feature::TrimSurface(_)
            | Feature::CutWithSurface(_)
            | Feature::ExtendSurface(_)
            | Feature::OffsetSurface(_)
            | Feature::PlanarSurface(_)
            | Feature::MeowNurbs(_)
            | Feature::Freeform(_)
            | Feature::Thicken(_)
            | Feature::Transform(_)
            | Feature::Hollow(_)
            | Feature::Rib(_)
            | Feature::Lip(_)
            | Feature::PipeCut(_)
            | Feature::Draft(_)
            | Feature::SplitLine(_)
            | Feature::Subd(_)
            | Feature::Import(_)
            | Feature::Knit(_) => Ok(Vec::new()),
        }
    }

    /// Where a manipulator of the motion of the feature stands in `input`, the state before the feature, so that an
    /// application can draw its handles and let the user drag them: the frame of the motion of a move of faces
    /// ([`MoveFaceFeature::manipulator`]) or of a Transform Sketch ([`TransformSketchFeature::manipulator`]); none for
    /// the other kinds. The references resolve as in [`Feature::regenerate`], through a context of the feature on
    /// `input` whose state is dropped afterwards; the feature's result does not count, so a feature that fails still
    /// tells where its manipulator stands.
    ///
    /// # Errors
    /// Those of [`MoveFaceFeature::manipulator`] and [`TransformSketchFeature::manipulator`].
    ///
    /// # Cost
    /// That of the manipulator of the feature; the context clones `input` in O(1).
    pub fn manipulator(&self, input: &State) -> Result<Option<Frame>, FeatureError> {
        let operation = Cell::new(None);
        let mut ctx = Regeneration::new(self, input, &[], &[], &operation);
        match self {
            Feature::MoveFace(f) => f.manipulator(&mut ctx).map(Some),
            Feature::TransformSketch(f) => f.manipulator(&mut ctx),
            _ => Ok(None),
        }
    }

    /// The connectors of a loft and the outlines of its sections in `input`, the state before the feature, sampled at
    /// the chord `chord` and the angle `angle`, so that an application can draw them and let the user drag them
    /// ([`LoftFeature::connectors`]); none for the other kinds. The references resolve as in [`Feature::regenerate`],
    /// through a context of the feature on `input` whose state is dropped afterwards.
    ///
    /// # Errors
    /// Those of [`LoftFeature::connectors`].
    ///
    /// # Cost
    /// That of [`LoftFeature::connectors`]; the context clones `input` in O(1).
    pub fn loft_connectors(
        &self,
        input: &State,
        chord: f64,
        angle: f64,
    ) -> Result<Option<LoftConnectors>, FeatureError> {
        let Feature::Loft(f) = self else {
            return Ok(None);
        };
        let operation = Cell::new(None);
        let mut ctx = Regeneration::new(self, input, &[], &[], &operation);
        f.connectors(&mut ctx, chord, angle).map(Some)
    }

    /// The markers of the instances of a pattern in `input`, the state before the feature, after the features
    /// `earlier` (whose seed features it finds there), so that an application can show them and let the user pick the
    /// instances to skip ([`PatternFeature::markers`]); none for the other kinds.
    /// The references resolve as in [`Feature::regenerate`], through a context of the feature on `input` whose state is
    /// dropped afterwards.
    ///
    /// # Errors
    /// Those of [`PatternFeature::markers`].
    ///
    /// # Cost
    /// That of [`PatternFeature::markers`]; the context clones `input` in O(1).
    pub fn pattern_markers(
        &self,
        input: &State,
        earlier: &[Feature],
    ) -> Result<Option<Vec<InstanceMarker>>, FeatureError> {
        let Feature::Pattern(f) = self else {
            return Ok(None);
        };
        let operation = Cell::new(None);
        let mut ctx = Regeneration::new(self, input, earlier, &[], &operation);
        f.markers(&mut ctx).map(Some)
    }

    /// The control places of the courses of a fillet in `input`, the state before the feature, after the features
    /// `earlier`, so that an application can show them with their sizes ([`FilletFeature::markers`]); none for the other
    /// kinds. The references resolve as in [`Feature::regenerate`], through a context of the feature on `input` whose
    /// state is dropped afterwards.
    ///
    /// # Errors
    /// Those of [`FilletFeature::markers`].
    ///
    /// # Cost
    /// That of [`FilletFeature::markers`]; the context clones `input` in O(1).
    pub fn fillet_markers(
        &self,
        input: &State,
        earlier: &[Feature],
    ) -> Result<Option<Vec<ControlMarker>>, FeatureError> {
        let Feature::Fillet(f) = self else {
            return Ok(None);
        };
        let operation = Cell::new(None);
        let mut ctx = Regeneration::new(self, input, earlier, &[], &operation);
        f.markers(&mut ctx).map(Some)
    }

    /// The direction of a projection of curves in `input`, the state before the feature, after the features
    /// `earlier`, and a place on its source to show it at ([`ProjectCurveFeature::direction`]); none for the other
    /// kinds and where the source or the plane does not resolve. The references resolve as in [`Feature::regenerate`].
    ///
    /// # Cost
    /// That of [`ProjectCurveFeature::direction`]; the context clones `input` in O(1).
    pub fn projection_direction(&self, input: &State, earlier: &[Feature]) -> Option<(Vec3, Vec3)> {
        let Feature::ProjectCurve(f) = self else {
            return None;
        };
        let operation = Cell::new(None);
        let mut ctx = Regeneration::new(self, input, earlier, &[], &operation);
        f.direction(&mut ctx)
    }

    /// Where the springs of a curvature-continuous fillet lie in `input`, the state before the feature, after the
    /// features `earlier`, so that an application can show them ([`FilletFeature::springs`]); none for the other
    /// kinds. The references resolve as in [`Feature::regenerate`], through a context of the feature on `input` whose
    /// state is dropped afterwards.
    ///
    /// # Errors
    /// Those of [`FilletFeature::springs`].
    ///
    /// # Cost
    /// That of [`FilletFeature::springs`]; the context clones `input` in O(1).
    pub fn fillet_springs(&self, input: &State, earlier: &[Feature]) -> Result<Option<Vec<Springs>>, FeatureError> {
        let Feature::Fillet(f) = self else {
            return Ok(None);
        };
        let operation = Cell::new(None);
        let mut ctx = Regeneration::new(self, input, earlier, &[], &operation);
        f.springs(&mut ctx).map(Some)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_new_header_is_not_suppressed_until_set() {
        let mut header = FeatureHeader::new(Name::numbered(None, Token::Extrude, 1));
        assert_eq!(header.name(), &Name::numbered(None, Token::Extrude, 1));
        assert!(!header.is_suppressed());
        header.set_suppressed(true);
        assert!(header.is_suppressed());
        header.set_suppressed(false);
        assert!(!header.is_suppressed());
    }
}
