//! The cut with surface feature: solids of the part cut at a tool, a sheet or a plane, of which the part on one side of
//! the tool remains, closed by the pieces of the tool inside it. It is cut by the steps by which Trim Surface trims
//! sheets ([`crate::trim_surface`]); the tool stays as it is.

use pm_naming::{Name, Reference};
use pm_topology::BodyKind;

use crate::error::FeatureError;
use crate::feature::FeatureHeader;
use crate::regeneration::Regeneration;
use crate::trim_surface::{AtTool, TrimKeep, TrimTool};

/// Solids of the part cut at a tool.
///
/// Invariant: none beyond its fields; that there is a solid to cut and a tool that cuts it is checked when it
/// regenerates.
///
/// # Cost
/// The header, the tool, a flag and a pointer per solid: about 80 bytes plus 8 per body.
#[derive(Clone, Debug, PartialEq)]
pub struct CutWithSurfaceFeature {
    header: FeatureHeader,
    cut: AtTool,
}

impl CutWithSurfaceFeature {
    /// The feature named `name` (e.g. CutWithSurface 1, drawn with [`crate::Part::new_feature_name`]), not suppressed.
    ///
    /// # Parameters
    /// - `name`: the name of the feature.
    /// - `targets`: references to the solids to cut.
    /// - `tool`: what they are cut at, a sheet or a plane (a solid tool is taken too: its outside is in front).
    /// - `keep`: which part of them remains.
    ///
    /// # Returns
    /// The feature; nothing is resolved or checked before it regenerates.
    ///
    /// # Examples
    /// ```
    /// use pm_features::{BasePlane, CutWithSurfaceFeature, PlaneChoice, TrimKeep, TrimTool};
    /// use pm_naming::{Name, Token};
    ///
    /// let name = Name::numbered(None, Token::CutWithSurface, 1);
    /// let tool = TrimTool::Plane(PlaneChoice::Base(BasePlane::Right));
    /// let cut = CutWithSurfaceFeature::new(name.clone(), Vec::new(), tool.clone(), TrimKeep::Behind);
    /// assert_eq!(cut.header().name(), &name);
    /// assert_eq!((cut.tool(), cut.keep()), (&tool, TrimKeep::Behind));
    /// assert!(cut.targets().is_empty());
    /// ```
    pub fn new(name: Name, targets: Vec<Reference>, tool: TrimTool, keep: TrimKeep) -> CutWithSurfaceFeature {
        CutWithSurfaceFeature {
            header: FeatureHeader::new(name),
            cut: AtTool::new(targets, tool, keep),
        }
    }

    /// The name and whether the feature is suppressed.
    pub fn header(&self) -> &FeatureHeader {
        &self.header
    }

    /// The writing access to the header.
    pub(crate) fn header_mut(&mut self) -> &mut FeatureHeader {
        &mut self.header
    }

    /// The solids to cut.
    pub fn targets(&self) -> &[Reference] {
        self.cut.targets()
    }

    /// What they are cut at.
    pub fn tool(&self) -> &TrimTool {
        self.cut.tool()
    }

    /// Which part of them remains.
    pub fn keep(&self) -> TrimKeep {
        self.cut.keep()
    }

    /// The references: those of the tool (its bodies, or the face or construction plane of
    /// [`crate::PlaneChoice::On`]), then the solids to cut.
    pub fn references(&self) -> Vec<&Reference> {
        self.cut.references()
    }

    /// Replaces reference number `index` in the order of [`CutWithSurfaceFeature::references`], when it is refreshed.
    ///
    /// # Preconditions
    /// `index` is below the number of references.
    pub(crate) fn set_reference(&mut self, index: usize, reference: Reference) {
        self.cut.set_reference(index, reference);
    }

    /// Regenerates the cut by the steps of a trim at a tool, of solids: every solid keeps what lies in front of or
    /// behind a tool sheet or plane, outside or inside a tool solid, closed by the pieces of the faces of the tool
    /// inside it, which carry their names until the end of the feature tells them apart from those of the tool.
    ///
    /// # Errors
    /// Those of a trim at a tool: [`FeatureError::Reference`]; [`crate::ParameterError::NotPlanarFace`];
    /// [`crate::ParameterError::TooFewBodies`]; [`crate::ParameterError::NotSolid`] for a sheet to cut;
    /// [`crate::ParameterError::BodyInBothRoles`]; [`crate::ParameterError::NothingTrimmed`] with the solids no tool
    /// cuts, which would stay whole or go whole; [`FeatureError::Operation`] with the error of a boolean, e.g.
    /// [`pm_operations::BooleanError::NotDividing`] for a tool sheet that ends in a solid.
    ///
    /// # Cost
    /// The resolutions; per solid a copy of every body of the tool, or a sheet of one face, a boolean per tool and a
    /// pass over its faces before and after it.
    pub fn regenerate(&self, ctx: &mut Regeneration<'_>) -> Result<(), FeatureError> {
        self.cut.regenerate(ctx, BodyKind::Solid)
    }
}
