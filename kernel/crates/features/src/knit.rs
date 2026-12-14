//! The knit feature: sheets joined along the boundary edges they share into one sheet, or into a solid where the
//! result is closed ([`OperationsWorld::knit`]). No face is created; faces that lie side by side on one surface across
//! a joined edge become one, as a union merges them ([`knit_merged`]). The result is the body of the first chosen
//! sheet, and the other bodies go.

use pm_naming::{Name, Reference};
use pm_numerics::Vec3;
use pm_operations::prelude::*;
use pm_operations::{KnitError, Knitted};
use pm_topology::{BodyId, BodyKind, World};

use crate::error::{FeatureError, OperationError, OperationFailure, OperationKind, ParameterError};
use crate::feature::FeatureHeader;
use crate::parameter::{FeatureParameter, NumberSlot};
use crate::regeneration::Regeneration;

/// What a knit feature makes of its sheets.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum KnitResult {
    /// One sheet: the sheets joined along their common boundary edges, whether the result is closed or not.
    Sheet,
    /// A solid: the sheets joined, and the closed result turned so that it faces outward. A result that is not
    /// closed fails.
    Solid,
}

/// Sheets of the part knit into one body.
///
/// Invariant: at least one reference. Established by [`KnitFeature::new`]. That a tolerance of its own lies in (0,
/// [`pm_operations::MAX_KNIT_TOLERANCE`]] is checked when it regenerates.
///
/// # Cost
/// The header, the result, the tolerance and a pointer per sheet: about 70 bytes plus 8 per sheet.
#[derive(Clone, Debug, PartialEq)]
pub struct KnitFeature {
    header: FeatureHeader,
    sheets: Vec<Reference>,
    result: KnitResult,
    tolerance: Option<f64>,
}

impl KnitFeature {
    /// The feature named `name` (e.g. Knit 1, drawn with [`crate::Part::new_feature_name`]), not suppressed.
    ///
    /// # Parameters
    /// - `name`: the name of the feature.
    /// - `sheets`: references to the sheets, in the order they were chosen: the first gives the result its body and
    ///   its name.
    /// - `result`: whether the result is a sheet or a solid.
    ///
    /// # Returns
    /// The feature without a tolerance of its own ([`KnitFeature::with_tolerance`]); nothing is resolved or checked
    /// before it regenerates.
    ///
    /// # Preconditions
    /// At least one reference.
    ///
    /// # Examples
    /// ```
    /// use pm_features::{KnitFeature, KnitResult};
    /// use pm_naming::{EntityKind, Name, Reference, Token};
    ///
    /// let name = Name::numbered(None, Token::Knit, 1);
    /// let sheet = Reference::restore(EntityKind::Body, Name::numbered(None, Token::Body, 1));
    /// let knit = KnitFeature::new(name.clone(), vec![sheet.clone()], KnitResult::Solid);
    /// assert_eq!(knit.header().name(), &name);
    /// assert_eq!((knit.sheets(), knit.result()), (&[sheet][..], KnitResult::Solid));
    /// ```
    pub fn new(name: Name, sheets: Vec<Reference>, result: KnitResult) -> KnitFeature {
        assert!(!sheets.is_empty(), "a knit feature joins at least one sheet");
        KnitFeature {
            header: FeatureHeader::new(name),
            sheets,
            result,
            tolerance: None,
        }
    }

    /// The feature with the tolerance of its own `tolerance`, its gap control: boundaries of the sheets that lie within
    /// it of each other are joined ([`OperationsWorld::knit`]); none joins them within their own tolerances.
    ///
    /// # Examples
    /// ```
    /// use pm_features::{KnitFeature, KnitResult};
    /// use pm_naming::{EntityKind, Name, Reference, Token};
    ///
    /// let sheet = Reference::restore(EntityKind::Body, Name::numbered(None, Token::Body, 1));
    /// let knit = KnitFeature::new(Name::numbered(None, Token::Knit, 1), vec![sheet], KnitResult::Sheet);
    /// assert_eq!(knit.tolerance(), None);
    /// assert_eq!(knit.with_tolerance(Some(4e-4)).tolerance(), Some(4e-4));
    /// ```
    pub fn with_tolerance(mut self, tolerance: Option<f64>) -> KnitFeature {
        self.tolerance = tolerance;
        self
    }

    /// The name and whether the feature is suppressed.
    pub fn header(&self) -> &FeatureHeader {
        &self.header
    }

    /// The writing access to the header.
    pub(crate) fn header_mut(&mut self) -> &mut FeatureHeader {
        &mut self.header
    }

    /// The references to the sheets, each resolved with [`crate::Need::Many`] to bodies.
    pub fn sheets(&self) -> &[Reference] {
        &self.sheets
    }

    /// Whether the result is a sheet or a solid.
    pub fn result(&self) -> KnitResult {
        self.result
    }

    /// The tolerance of its own, in mm; none for the tolerances of the sheets.
    pub fn tolerance(&self) -> Option<f64> {
        self.tolerance
    }

    /// The numbers the feature has, to read or write: its tolerance of its own, where it has one.
    pub(crate) fn numbers(&mut self) -> Vec<(FeatureParameter, NumberSlot<'_>)> {
        match &mut self.tolerance {
            Some(tolerance) => vec![(FeatureParameter::Tolerance, NumberSlot::length(tolerance))],
            None => Vec::new(),
        }
    }

    /// The references: the sheets.
    pub fn references(&self) -> Vec<&Reference> {
        self.sheets.iter().collect()
    }

    /// Replaces reference number `index` in the order of [`KnitFeature::references`], when it is refreshed.
    ///
    /// # Preconditions
    /// `index` is below the number of references.
    pub(crate) fn set_reference(&mut self, index: usize, reference: Reference) {
        *self
            .sheets
            .get_mut(index)
            .unwrap_or_else(|| panic!("the knit feature has no reference at {index}")) = reference;
    }

    /// Regenerates the feature:
    ///
    /// 1. **Checking** a tolerance of its own: above 0 and at most [`pm_operations::MAX_KNIT_TOLERANCE`], within the bound of a stored
    ///    tolerance.
    /// 2. **Resolving:** every reference with [`crate::Need::Many`] to bodies, double hits removed; each is a sheet.
    /// 3. **Knitting** ([`OperationsWorld::knit`]): the sheets are joined along the boundary edges they share, within
    ///    the tolerance of its own where it has one; sheets
    ///    chosen later are reversed where they face the other way; all faces go into the body of the first sheet,
    ///    which keeps its name, and the other bodies go. For [`KnitResult::Solid`] the closed result becomes a solid
    ///    that faces outward.
    /// 4. **Merging** ([`knit_merged`]): faces that lie side by side on one surface across a joined edge become one.
    /// 5. **Naming** at the end of the feature, as for every feature. Every face keeps its name, a merged face the
    ///    names of its parts, and a joined edge the name of the edge of the sheet chosen earlier.
    ///
    /// # Errors
    /// [`ParameterError::LengthNotPositive`] for a tolerance not above 0; [`ParameterError::ToleranceAboveBound`] for
    /// one above the bound; [`FeatureError::Reference`] for a sheet that does not resolve; [`ParameterError::NotSheet`]
    /// for a body that is
    /// a solid; [`FeatureError::Operation`] with the error of the operation and what it names: a sheet that shares
    /// no boundary edge with the others, faces that cross, edges that would get more than two faces, a band that
    /// cannot be oriented, the boundary edges left of a result that is to be a solid, and the failures of the
    /// arrangement of the sheets.
    ///
    /// # Cost
    /// The resolutions, and the operation: the arrangement of the sheets.
    pub fn regenerate(&self, ctx: &mut Regeneration<'_>) -> Result<(), FeatureError> {
        if let Some(tolerance) = self.tolerance {
            ParameterError::check_tolerance(tolerance).map_err(FeatureError::Parameter)?;
        }
        let mut sheets: Vec<(Name, BodyId)> = Vec::new();
        for hit in ctx.resolve_bodies(0..self.sheets.len())? {
            if !sheets.iter().any(|(_, body)| *body == hit.1) {
                sheets.push(hit);
            }
        }
        let world = ctx.input().world();
        if let Some((name, _)) = sheets
            .iter()
            .find(|(_, body)| world.body(*body).kind() != BodyKind::Sheet)
        {
            return Err(FeatureError::Parameter(ParameterError::NotSheet { body: name.clone() }));
        }
        let bodies: Vec<BodyId> = sheets.iter().map(|&(_, body)| body).collect();
        let solid = self.result == KnitResult::Solid;
        let tolerance = self.tolerance;
        let knitted = ctx.operation(OperationKind::Knit, |world| {
            knit_merged(world, &bodies, solid, tolerance)
        });
        knitted
            .map(|_| ())
            .map_err(|error| knit_failure(ctx.state().world(), &sheets, error))
    }
}

/// The sheets `bodies` knit into the body of the first ([`OperationsWorld::knit`], a solid where `solid`, within the
/// tolerance `tolerance` where it is given), and the faces that lie side by side on one surface across a joined edge
/// merged into one ([`OperationsWorld::merge_faces_along`]), as a union merges the faces of its operands.
///
/// # Errors
/// The errors of knitting ([`KnitError`]); nothing is merged then.
///
/// # Cost
/// The arrangement of the sheets, and the merge along the joined edges: proportional to the faces across them.
pub(crate) fn knit_merged(
    world: &mut World,
    bodies: &[BodyId],
    solid: bool,
    tolerance: Option<f64>,
) -> Result<Knitted, KnitError> {
    world
        .knit(bodies, solid, tolerance)
        .inspect(|knitted| world.merge_faces_along(&knitted.joined))
}

/// The failure of a feature for the failure `error` of knitting the sheets `sheets` (each with the name it was chosen
/// by), with what the error names: a sheet that lies apart by the name it was chosen by (its body may be gone from the
/// world of the failure), the faces, edges and vertices by their names, a failed intersection or a tolerance by its
/// place.
pub(crate) fn knit_failure(world: &World, sheets: &[(Name, BodyId)], error: KnitError) -> FeatureError {
    let edges = |edges: &[pm_topology::EdgeId]| edges.iter().map(|&e| world.edge_name(e)).collect();
    let (objects, position): (Vec<Option<Name>>, Option<Vec3>) = match &error {
        KnitError::Apart(body) => (
            sheets
                .iter()
                .filter(|(_, b)| b == body)
                .map(|(name, _)| Some(name.clone()))
                .collect(),
            None,
        ),
        KnitError::Crosses(a, b) => (vec![world.face_name(*a), world.face_name(*b)], None),
        KnitError::NonManifold(joined) | KnitError::NotClosed(joined) => (edges(joined), None),
        KnitError::NotOrientable(edge) | KnitError::SeamedRing(edge) => (vec![world.edge_name(*edge)], None),
        KnitError::IntersectionFailed(pair, why) => (pair.names(world), Some(why.near())),
        KnitError::ToleranceExceeded(at, _) => (Vec::new(), Some(*at)),
        KnitError::BelowMinimumSize(a, b) => (vec![world.vertex_name(*a), world.vertex_name(*b)], None),
    };
    FeatureError::Operation(OperationFailure {
        operation: OperationKind::Knit,
        error: OperationError::Knit(Box::new(error)),
        objects: objects.into_iter().flatten().collect(),
        position,
    })
}
