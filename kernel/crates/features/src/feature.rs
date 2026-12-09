//! The features of a part: a closed enum of the kinds that exist.

use std::cell::Cell;

use pm_naming::{EntityKind, Name, Reference, Token};
use pm_numerics::Transform;

use crate::boolean_feature::BooleanFeature;
use crate::chamfer::ChamferFeature;
use crate::delete_body::DeleteBodyFeature;
use crate::delete_face::DeleteFaceFeature;
use crate::draft::DraftFeature;
use crate::error::FeatureError;
use crate::extend_surface::ExtendSurfaceFeature;
use crate::extrude::ExtrudeFeature;
use crate::fillet::FilletFeature;
use crate::helix_feature::HelixFeature;
use crate::hole::HoleFeature;
use crate::hollow::HollowFeature;
use crate::knit::KnitFeature;
use crate::loft_feature::{LoftConnectors, LoftFeature};
use crate::meownurbs::MeowNurbsFeature;
use crate::mirror::MirrorFeature;
use crate::move_face::MoveFaceFeature;
use crate::offset_surface::OffsetSurfaceFeature;
use crate::parameter::{FeatureParameter, ParameterLocation};
use crate::pattern::{InstanceMarker, PatternFeature};
use crate::planar_surface::PlanarSurfaceFeature;
use crate::plane_feature::PlaneFeature;
use crate::point_feature::PointFeature;
use crate::regeneration::Regeneration;
use crate::revolve::RevolveFeature;
use crate::sketch_feature::{SketchFeature, SketchPlacement};
use crate::split_line::SplitLineFeature;
use crate::state::State;
use crate::subd::SubdFeature;
use crate::sweep_feature::SweepFeature;
use crate::thicken::ThickenFeature;
use crate::transform::TransformFeature;
use crate::trim_surface::TrimSurfaceFeature;

/// What every feature has apart from its parameters: its name and whether it is suppressed.
///
/// Invariant: none beyond its fields. Not suppressed when a feature is created.
#[derive(Clone, Debug, PartialEq)]
pub struct FeatureHeader {
    name: Name,
    suppressed: bool,
}

impl FeatureHeader {
    /// The header of a new feature named `name`, not suppressed.
    pub(crate) fn new(name: Name) -> FeatureHeader {
        FeatureHeader {
            name,
            suppressed: false,
        }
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
    /// Boundary edges of sheets moved outward by a distance.
    ExtendSurface(ExtendSurfaceFeature),
    /// Faces offset by a distance as a new sheet.
    OffsetSurface(OffsetSurfaceFeature),
    /// Planar faces bounded by curves that close in one plane.
    PlanarSurface(PlanarSurfaceFeature),
    /// A sheet of one face on the fairest NURBS surface through a closed boundary of edges and curves.
    MeowNurbs(MeowNurbsFeature),
    /// Sheets knit along their common boundary edges into one sheet or a solid.
    Knit(KnitFeature),
    /// Sheets thickened into solids.
    Thicken(ThickenFeature),
    /// Bodies moved by a rigid motion, in place or as copies.
    Transform(TransformFeature),
    /// Solids hollowed into walls of a thickness, open at the faces chosen.
    Hollow(HollowFeature),
    /// Faces of solids moved along their normals by a distance, the faces around them following.
    MoveFace(MoveFaceFeature),
    /// Faces of solids tilted to a draft angle about a neutral plane, the faces around them following.
    Draft(DraftFeature),
    /// The Faces of a Surface Sketch split along its curves.
    SplitLine(SplitLineFeature),
    /// The bodies of the surface of a control cage.
    Subd(SubdFeature),
}

impl Feature {
    /// The name and whether the feature is suppressed.
    pub fn header(&self) -> &FeatureHeader {
        match self {
            Feature::Sketch(f) => f.header(),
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
            Feature::Mirror(f) => f.header(),
            Feature::Pattern(f) => f.header(),
            Feature::DeleteFace(f) => f.header(),
            Feature::DeleteBody(f) => f.header(),
            Feature::TrimSurface(f) => f.header(),
            Feature::ExtendSurface(f) => f.header(),
            Feature::OffsetSurface(f) => f.header(),
            Feature::PlanarSurface(f) => f.header(),
            Feature::MeowNurbs(f) => f.header(),
            Feature::Knit(f) => f.header(),
            Feature::Thicken(f) => f.header(),
            Feature::Transform(f) => f.header(),
            Feature::Hollow(f) => f.header(),
            Feature::MoveFace(f) => f.header(),
            Feature::Draft(f) => f.header(),
            Feature::SplitLine(f) => f.header(),
            Feature::Subd(f) => f.header(),
        }
    }

    /// The name, e.g. Extrude 1.
    pub fn name(&self) -> &Name {
        self.header().name()
    }

    /// The kind of feature, the token of its name.
    pub fn kind(&self) -> Token {
        match self {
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
            Feature::Mirror(_) => Token::Mirror,
            Feature::Pattern(f) => f.layout().kind(),
            Feature::DeleteFace(_) => Token::DeleteFace,
            Feature::DeleteBody(_) => Token::DeleteBody,
            Feature::TrimSurface(_) => Token::TrimSurface,
            Feature::ExtendSurface(_) => Token::ExtendSurface,
            Feature::OffsetSurface(_) => Token::OffsetSurface,
            Feature::PlanarSurface(_) => Token::PlanarSurface,
            Feature::MeowNurbs(_) => Token::MeowNurbs,
            Feature::Knit(_) => Token::Knit,
            Feature::Thicken(_) => Token::Thicken,
            Feature::Transform(_) => Token::Transform,
            Feature::Hollow(_) => Token::Hollow,
            Feature::MoveFace(_) => Token::MoveFace,
            Feature::Draft(_) => Token::Draft,
            Feature::SplitLine(_) => Token::SplitLine,
            Feature::Subd(_) => Token::Subd,
        }
    }

    /// True if the feature is suppressed: it acts like a feature that does nothing.
    pub fn is_suppressed(&self) -> bool {
        self.header().is_suppressed()
    }

    /// Suppresses the feature or brings it back.
    pub fn set_suppressed(&mut self, suppressed: bool) {
        let header = match self {
            Feature::Sketch(f) => f.header_mut(),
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
            Feature::Mirror(f) => f.header_mut(),
            Feature::Pattern(f) => f.header_mut(),
            Feature::DeleteFace(f) => f.header_mut(),
            Feature::DeleteBody(f) => f.header_mut(),
            Feature::TrimSurface(f) => f.header_mut(),
            Feature::ExtendSurface(f) => f.header_mut(),
            Feature::OffsetSurface(f) => f.header_mut(),
            Feature::PlanarSurface(f) => f.header_mut(),
            Feature::MeowNurbs(f) => f.header_mut(),
            Feature::Knit(f) => f.header_mut(),
            Feature::Thicken(f) => f.header_mut(),
            Feature::Transform(f) => f.header_mut(),
            Feature::Hollow(f) => f.header_mut(),
            Feature::MoveFace(f) => f.header_mut(),
            Feature::Draft(f) => f.header_mut(),
            Feature::SplitLine(f) => f.header_mut(),
            Feature::Subd(f) => f.header_mut(),
        };
        header.set_suppressed(suppressed);
    }

    /// True if the feature shows an object of its own the user can hide in the views: a sketch, a construction plane,
    /// point or curve. Hiding changes no state.
    pub fn is_hideable(&self) -> bool {
        matches!(
            self,
            Feature::Sketch(_) | Feature::Plane(_) | Feature::Point(_) | Feature::Helix(_)
        )
    }

    /// True if the feature is hidden: its sketch, its plane, its point or its curve is left out of the views. False for
    /// a feature that cannot be hidden ([`Feature::is_hideable`]).
    pub fn is_hidden(&self) -> bool {
        match self {
            Feature::Sketch(f) => f.is_hidden(),
            Feature::Plane(f) => f.is_hidden(),
            Feature::Point(f) => f.is_hidden(),
            Feature::Helix(f) => f.is_hidden(),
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
            | Feature::ExtendSurface(_)
            | Feature::OffsetSurface(_)
            | Feature::PlanarSurface(_)
            | Feature::MeowNurbs(_)
            | Feature::Thicken(_)
            | Feature::Transform(_)
            | Feature::Hollow(_)
            | Feature::MoveFace(_)
            | Feature::Draft(_)
            | Feature::SplitLine(_)
            | Feature::Subd(_)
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
            Feature::Plane(f) => f.set_hidden(hidden),
            Feature::Point(f) => f.set_hidden(hidden),
            Feature::Helix(f) => f.set_hidden(hidden),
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

    /// Every reference of the feature, in a fixed order, for reordering and refreshing.
    ///
    /// # Cost
    /// One allocation of a pointer per reference.
    pub fn references(&self) -> Vec<&Reference> {
        match self {
            Feature::Sketch(f) => f.references(),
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
            Feature::Mirror(f) => f.references(),
            Feature::Pattern(f) => f.references(),
            Feature::DeleteFace(f) => f.references(),
            Feature::DeleteBody(f) => f.references(),
            Feature::TrimSurface(f) => f.references(),
            Feature::ExtendSurface(f) => f.references(),
            Feature::OffsetSurface(f) => f.references(),
            Feature::PlanarSurface(f) => f.references(),
            Feature::MeowNurbs(f) => f.references(),
            Feature::Knit(f) => f.references(),
            Feature::Thicken(f) => f.references(),
            Feature::Transform(f) => f.references(),
            Feature::Hollow(f) => f.references(),
            Feature::MoveFace(f) => f.references(),
            Feature::Draft(f) => f.references(),
            Feature::SplitLine(f) => f.references(),
            Feature::Subd(f) => f.references(),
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
            Feature::Mirror(f) => f.set_reference(index, reference),
            Feature::Pattern(f) => f.set_reference(index, reference),
            Feature::DeleteFace(f) => f.set_reference(index, reference),
            Feature::DeleteBody(f) => f.set_reference(index, reference),
            Feature::TrimSurface(f) => f.set_reference(index, reference),
            Feature::ExtendSurface(f) => f.set_reference(index, reference),
            Feature::OffsetSurface(f) => f.set_reference(index, reference),
            Feature::PlanarSurface(f) => f.set_reference(index, reference),
            Feature::MeowNurbs(f) => f.set_reference(index, reference),
            Feature::Knit(f) => f.set_reference(index, reference),
            Feature::Thicken(f) => f.set_reference(index, reference),
            Feature::Transform(f) => f.set_reference(index, reference),
            Feature::Hollow(f) => f.set_reference(index, reference),
            Feature::MoveFace(f) => f.set_reference(index, reference),
            Feature::Draft(f) => f.set_reference(index, reference),
            Feature::SplitLine(f) => f.set_reference(index, reference),
            Feature::Subd(f) => f.set_reference(index, reference),
        }
    }

    /// The numbers of the parameters the feature has as it is, with their values and whether they are angles (else
    /// lengths), in a fixed order: the extent or its sides, the sets of a fillet or a chamfer by their index, the
    /// distance or angle of a plane, the twist of a sweep, the measures of a hole. E.g. for an application that lets
    /// the user pick a number of a seed feature to vary in a pattern.
    ///
    /// # Cost
    /// A clone of the feature per candidate number.
    pub fn parameters(&self) -> Vec<(FeatureParameter, f64, bool)> {
        let fixed = [
            FeatureParameter::Extent,
            FeatureParameter::First,
            FeatureParameter::Second,
            FeatureParameter::Distance,
            FeatureParameter::Angle,
            FeatureParameter::Twist,
            FeatureParameter::HoleDiameter,
            FeatureParameter::HoleDepth,
            FeatureParameter::HeadDiameter,
            FeatureParameter::HeadDepth,
        ];
        let sets: Vec<FeatureParameter> = match self {
            Feature::Fillet(f) => (0..f.sets().len()).map(FeatureParameter::Radius).collect(),
            Feature::Chamfer(f) => (0..f.sets().len())
                .flat_map(|set| {
                    [
                        FeatureParameter::ChamferFirst(set),
                        FeatureParameter::ChamferSecond(set),
                        FeatureParameter::ChamferAngle(set),
                    ]
                })
                .collect(),
            _ => Vec::new(),
        };
        fixed
            .into_iter()
            .chain(sets)
            .filter_map(|parameter| {
                let value = self.parameter(parameter)?;
                let angle = matches!(self, Feature::Revolve(_))
                    || matches!(
                        parameter,
                        FeatureParameter::Angle | FeatureParameter::Twist | FeatureParameter::ChamferAngle(_)
                    );
                Some((parameter, value, angle))
            })
            .collect()
    }

    /// The number of the parameter `parameter` ([`Feature::parameter_mut`]); none where it has none.
    ///
    /// # Cost
    /// A clone of the feature.
    pub(crate) fn parameter(&self, parameter: FeatureParameter) -> Option<f64> {
        self.clone().parameter_mut(parameter).copied()
    }

    /// The number of the parameter `parameter` to write ([`FeatureParameter`], as the marks of
    /// [`Feature::parameter_locations`] name it), e.g. for an instance of a pattern that varies it; none for a
    /// parameter the feature does not have as it is, and for the kinds without such numbers.
    pub(crate) fn parameter_mut(&mut self, parameter: FeatureParameter) -> Option<&mut f64> {
        match self {
            Feature::Extrude(f) => f.parameter_mut(parameter),
            Feature::Revolve(f) => f.parameter_mut(parameter),
            Feature::Sweep(f) => f.parameter_mut(parameter),
            Feature::Fillet(f) => f.parameter_mut(parameter),
            Feature::Chamfer(f) => f.parameter_mut(parameter),
            Feature::Plane(f) => f.parameter_mut(parameter),
            Feature::Hole(f) => f.parameter_mut(parameter),
            Feature::Transform(f) => f.parameter_mut(parameter),
            Feature::Sketch(_)
            | Feature::Point(_)
            | Feature::Helix(_)
            | Feature::Loft(_)
            | Feature::Boolean(_)
            | Feature::Mirror(_)
            | Feature::Pattern(_)
            | Feature::DeleteFace(_)
            | Feature::DeleteBody(_)
            | Feature::TrimSurface(_)
            | Feature::ExtendSurface(_)
            | Feature::OffsetSurface(_)
            | Feature::PlanarSurface(_)
            | Feature::MeowNurbs(_)
            | Feature::Knit(_)
            | Feature::Thicken(_)
            | Feature::Hollow(_)
            | Feature::MoveFace(_)
            | Feature::Draft(_)
            | Feature::SplitLine(_)
            | Feature::Subd(_) => None,
        }
    }

    /// Takes the feature into a mirror image, for its copy under a reflection: a sketch moves into the mirror image
    /// with the opposite normal ([`State::move_sketch`]), so every input given relative to the normal of a sketch or
    /// as the sense of a turn is reversed (the side of an extrusion and of a hole, the turn of a revolution, the twist
    /// of a sweep). An input given relative to a face or an edge, whose normal the reflection takes along, or as an
    /// amount stays.
    pub(crate) fn reflect(&mut self) {
        match self {
            Feature::Extrude(f) => f.reflect(),
            Feature::Revolve(f) => f.reflect(),
            Feature::Sweep(f) => f.reflect(),
            Feature::Hole(f) => f.reflect(),
            Feature::Transform(f) => f.reflect(),
            Feature::Sketch(_)
            | Feature::Loft(_)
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
            | Feature::ExtendSurface(_)
            | Feature::OffsetSurface(_)
            | Feature::PlanarSurface(_)
            | Feature::MeowNurbs(_)
            | Feature::Knit(_)
            | Feature::Thicken(_)
            | Feature::Hollow(_)
            | Feature::MoveFace(_)
            | Feature::Draft(_)
            | Feature::SplitLine(_)
            | Feature::Subd(_) => {}
        }
    }

    /// Carries what the feature holds in space by `motion`, a rigid motion or a reflection, for its copy: the cage of a
    /// Subd feature moves ([`SubdFeature::moved`]). Every other feature places what it builds by a sketch, a face, an
    /// edge or a body, which move with the state of the copy, so it holds nothing to carry.
    pub(crate) fn carry(&mut self, motion: &Transform) {
        match self {
            Feature::Subd(f) => f.moved(motion),
            Feature::Sketch(_)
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
            | Feature::Mirror(_)
            | Feature::Pattern(_)
            | Feature::DeleteFace(_)
            | Feature::DeleteBody(_)
            | Feature::TrimSurface(_)
            | Feature::ExtendSurface(_)
            | Feature::OffsetSurface(_)
            | Feature::PlanarSurface(_)
            | Feature::MeowNurbs(_)
            | Feature::Knit(_)
            | Feature::Thicken(_)
            | Feature::Transform(_)
            | Feature::Hollow(_)
            | Feature::MoveFace(_)
            | Feature::Draft(_)
            | Feature::SplitLine(_) => {}
        }
    }

    /// The names a feature holds besides its references, of objects it finds by name: the seed features of a pattern or
    /// a mirror ([`crate::Seed::Features`]), the dimensions a pattern runs along and the numbers it varies; none for the
    /// other kinds.
    pub fn named(&self) -> Vec<Name> {
        match self {
            Feature::Mirror(f) => f.seed().features().to_vec(),
            Feature::Pattern(f) => f.named(),
            Feature::Sketch(_)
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
            | Feature::DeleteFace(_)
            | Feature::DeleteBody(_)
            | Feature::TrimSurface(_)
            | Feature::ExtendSurface(_)
            | Feature::OffsetSurface(_)
            | Feature::PlanarSurface(_)
            | Feature::MeowNurbs(_)
            | Feature::Knit(_)
            | Feature::Thicken(_)
            | Feature::Transform(_)
            | Feature::Hollow(_)
            | Feature::MoveFace(_)
            | Feature::Draft(_)
            | Feature::SplitLine(_)
            | Feature::Subd(_) => Vec::new(),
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

    /// The names of the sketches and construction planes the feature consumes, sorted, without duplicates: the
    /// features that are its input and nothing beside it, which an application shows inside the feature and hides
    /// once the feature uses them.
    ///
    /// - A sketch consumes the construction plane it lies on.
    /// - An extrusion and a revolution consume the sketches of their profile, its regions and the curves of a surface.
    /// - A sweep consumes the sketches of its profile and of its path.
    /// - A loft consumes the sketches of its sections and of the guides drawn in sketches.
    /// - A hole consumes the sketches of its points.
    /// - A planar surface consumes the sketches of the regions and curves of its boundary.
    /// - A meowNURBS fill consumes the sketches of the curves of its boundary and of its guides.
    ///
    /// Nothing else consumes: a reference that says where or how far (the axis of a revolution, the end of an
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
            Feature::Revolve(f) => f.profile().iter().collect(),
            Feature::Sweep(f) => f.profile().iter().chain(f.path()).collect(),
            Feature::Loft(f) => f.profile().iter().chain(f.guides()).collect(),
            Feature::Hole(f) => f.locations().iter().collect(),
            Feature::PlanarSurface(f) => f.boundary().iter().collect(),
            Feature::MeowNurbs(f) => f.references(),
            Feature::SplitLine(f) => f.references(),
            Feature::Subd(_)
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
            | Feature::ExtendSurface(_)
            | Feature::OffsetSurface(_)
            | Feature::Thicken(_)
            | Feature::Transform(_)
            | Feature::Hollow(_)
            | Feature::MoveFace(_)
            | Feature::Draft(_)
            | Feature::Knit(_) => Vec::new(),
        };
        let mut sketches: Vec<Name> = objects
            .into_iter()
            .filter(|r| {
                matches!(
                    r.kind(),
                    EntityKind::Sketch
                        | EntityKind::SketchEntity
                        | EntityKind::SketchPoint
                        | EntityKind::Region
                        | EntityKind::SketchPiece
                )
            })
            .filter_map(|r| r.name().owning_feature())
            .collect();
        sketches.sort();
        sketches.dedup();
        sketches
    }

    /// Resolves the references through `ctx`, calls operations and enters the result into the state of `ctx`; every
    /// new face gets its name from the feature.
    ///
    /// # Errors
    /// The failure of the feature, see the variants.
    pub fn regenerate(&self, ctx: &mut Regeneration<'_>) -> Result<(), FeatureError> {
        match self {
            Feature::Sketch(f) => f.regenerate(ctx),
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
            Feature::Mirror(f) => f.regenerate(ctx),
            Feature::Pattern(f) => f.regenerate(ctx),
            Feature::DeleteFace(f) => f.regenerate(ctx),
            Feature::DeleteBody(f) => f.regenerate(ctx),
            Feature::TrimSurface(f) => f.regenerate(ctx),
            Feature::ExtendSurface(f) => f.regenerate(ctx),
            Feature::OffsetSurface(f) => f.regenerate(ctx),
            Feature::PlanarSurface(f) => f.regenerate(ctx),
            Feature::MeowNurbs(f) => f.regenerate(ctx),
            Feature::Knit(f) => f.regenerate(ctx),
            Feature::Thicken(f) => f.regenerate(ctx),
            Feature::Transform(f) => f.regenerate(ctx),
            Feature::Hollow(f) => f.regenerate(ctx),
            Feature::MoveFace(f) => f.regenerate(ctx),
            Feature::Draft(f) => f.regenerate(ctx),
            Feature::SplitLine(f) => f.regenerate(ctx),
            Feature::Subd(f) => f.regenerate(ctx),
        }
    }

    /// Where the lengths and angles of the parameters lie in `input`, the state before the feature, so that an
    /// application can draw a mark for each and let the user drag it: the lengths of an extrusion
    /// ([`ExtrudeFeature::parameter_locations`]), the angles of a revolution
    /// ([`RevolveFeature::parameter_locations`]), the radii of a fillet ([`FilletFeature::parameter_locations`]), the
    /// measures of a chamfer ([`ChamferFeature::parameter_locations`]), the distance of a construction plane ([`PlaneFeature::parameter_locations`]), the twist of a sweep
    /// ([`SweepFeature::parameter_locations`]), the measures of a hole ([`HoleFeature::parameter_locations`]); none for the kinds without such a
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
        let mut ctx = Regeneration::new(self, input, &[], &operation);
        match self {
            Feature::Extrude(f) => f.parameter_locations(&mut ctx),
            Feature::Revolve(f) => f.parameter_locations(&mut ctx),
            Feature::Fillet(f) => f.parameter_locations(&mut ctx),
            Feature::Chamfer(f) => f.parameter_locations(&mut ctx),
            Feature::Hole(f) => f.parameter_locations(&mut ctx),
            Feature::Plane(f) => f.parameter_locations(&mut ctx),
            Feature::Sweep(f) => f.parameter_locations(&mut ctx),
            Feature::Sketch(_)
            | Feature::Point(_)
            | Feature::Helix(_)
            | Feature::Loft(_)
            | Feature::Boolean(_)
            | Feature::Mirror(_)
            | Feature::Pattern(_)
            | Feature::DeleteFace(_)
            | Feature::DeleteBody(_)
            | Feature::TrimSurface(_)
            | Feature::ExtendSurface(_)
            | Feature::OffsetSurface(_)
            | Feature::PlanarSurface(_)
            | Feature::MeowNurbs(_)
            | Feature::Thicken(_)
            | Feature::Transform(_)
            | Feature::Hollow(_)
            | Feature::MoveFace(_)
            | Feature::Draft(_)
            | Feature::SplitLine(_)
            | Feature::Subd(_)
            | Feature::Knit(_) => Ok(Vec::new()),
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
        let mut ctx = Regeneration::new(self, input, &[], &operation);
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
        let mut ctx = Regeneration::new(self, input, earlier, &operation);
        f.markers(&mut ctx).map(Some)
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
