//! The extend surface feature: boundary edges of sheets moved outward across the surfaces of their faces by a distance
//! ([`OperationsWorld::extend_edges`]). No face is created: the faces grow, and every face keeps its name.

use std::cmp::Ordering;

use pm_naming::{EntityKind, Name, Reference};
use pm_numerics::compare_exact;
use pm_operations::ExtendError;
use pm_operations::prelude::*;
use pm_topology::EdgeId;

use crate::error::{FeatureError, OperationError, OperationFailure, OperationKind, ParameterError};
use crate::feature::FeatureHeader;
use crate::parameter::{FeatureParameter, NumberSlot};
use crate::reference::{Located, Need};
use crate::regeneration::Regeneration;

/// Boundary edges of sheets moved outward by a distance.
///
/// Invariant: at least one reference. Established by [`ExtendSurfaceFeature::new`]. That the distance is positive is
/// checked when it regenerates.
///
/// # Cost
/// The header, the distance and a pointer per edge: about 60 bytes plus 8 per edge.
#[derive(Clone, Debug, PartialEq)]
pub struct ExtendSurfaceFeature {
    header: FeatureHeader,
    edges: Vec<Reference>,
    distance: f64,
}

impl ExtendSurfaceFeature {
    /// The feature named `name` (e.g. ExtendSurface 1, drawn with [`crate::Part::new_feature_name`]), not suppressed.
    ///
    /// # Parameters
    /// - `name`: the name of the feature.
    /// - `edges`: references to the boundary edges to move.
    /// - `distance`: how far they move, in mm, measured along the surface.
    ///
    /// # Returns
    /// The feature; nothing is resolved or checked before it regenerates.
    ///
    /// # Preconditions
    /// At least one reference.
    ///
    /// # Examples
    /// ```
    /// use pm_features::ExtendSurfaceFeature;
    /// use pm_naming::{EntityKind, Name, Reference, Token};
    ///
    /// let name = Name::numbered(None, Token::ExtendSurface, 1);
    /// let edge = Reference::restore(EntityKind::Edge, Name::numbered(None, Token::Line, 1));
    /// let extend = ExtendSurfaceFeature::new(name.clone(), vec![edge.clone()], 5.0);
    /// assert_eq!(extend.header().name(), &name);
    /// assert_eq!((extend.edges(), extend.distance()), (&[edge][..], 5.0));
    /// ```
    pub fn new(name: Name, edges: Vec<Reference>, distance: f64) -> ExtendSurfaceFeature {
        assert!(!edges.is_empty(), "an extend surface feature moves at least one edge");
        ExtendSurfaceFeature {
            header: FeatureHeader::new(name),
            edges,
            distance,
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

    /// The numbers the feature has, to read or write: the distance the boundary moves.
    pub(crate) fn numbers(&mut self) -> Vec<(FeatureParameter, NumberSlot<'_>)> {
        vec![(FeatureParameter::Distance, NumberSlot::length(&mut self.distance))]
    }

    /// The references to the edges to move, each resolved with [`Need::Many`].
    pub fn edges(&self) -> &[Reference] {
        &self.edges
    }

    /// How far the edges move, in mm.
    pub fn distance(&self) -> f64 {
        self.distance
    }

    /// The references: the edges.
    pub fn references(&self) -> Vec<&Reference> {
        self.edges.iter().collect()
    }

    /// Replaces reference number `index` in the order of [`ExtendSurfaceFeature::references`], when it is refreshed.
    ///
    /// # Preconditions
    /// `index` is below the number of references.
    pub(crate) fn set_reference(&mut self, index: usize, reference: Reference) {
        *self
            .edges
            .get_mut(index)
            .unwrap_or_else(|| panic!("the extend surface feature has no reference at {index}")) = reference;
    }

    /// Regenerates the feature:
    ///
    /// 1. **Checking** the distance: above 0 and finite.
    /// 2. **Resolving:** every reference with [`Need::Many`] to edges, double hits removed.
    /// 3. **Extending** ([`OperationsWorld::extend_edges`]): every edge moves outward across the surface of its face
    ///    by the distance, every edge that ends at it grows along its own curve, and the faces grow. Then the new
    ///    edges that continue another on one curve are merged with it ([`OperationsWorld::merge_faces_along`] along
    ///    the new boundaries): an edge between two faces that both grew is one edge again.
    /// 4. **Naming** at the end of the feature, as for every feature: a moved edge and a side that runs on keep their
    ///    names, as does a vertex that moves; the new edges at vertices that stay, and their ends, are named there.
    ///
    /// # Errors
    /// [`ParameterError::LengthNotPositive`] for a distance not above 0; [`FeatureError::Reference`] for an edge that
    /// does not resolve; [`FeatureError::Operation`] with the error of the operation and the edge or the face it
    /// names: an edge that is no boundary, an edge that would have to grow beyond the end of its curve, a surface that
    /// ends before the distance, sides that do not reach the moved edge, a moved edge that would cross itself or
    /// could not be fitted.
    ///
    /// # Cost
    /// The resolutions, and the operation: per edge its offset and a search per end of it.
    pub fn regenerate(&self, ctx: &mut Regeneration<'_>) -> Result<(), FeatureError> {
        let positive =
            compare_exact(self.distance, 0.0, "a distance as given, checked against zero") == Ordering::Greater;
        if !positive || !self.distance.is_finite() {
            return Err(FeatureError::Parameter(ParameterError::LengthNotPositive {
                length: self.distance,
            }));
        }
        let mut edges: Vec<EdgeId> = Vec::new();
        for index in 0..self.edges.len() {
            for hit in ctx.resolve(index, EntityKind::Edge, Need::Many)?.hits {
                let Located::Edge(edge) = hit else {
                    panic!("a reference to an edge resolves to edges");
                };
                if !edges.contains(&edge) {
                    edges.push(edge);
                }
            }
        }
        let distance = self.distance;
        let extended = ctx.operation(OperationKind::ExtendEdges, |world| world.extend_edges(&edges, distance));
        if let Ok(done) = &extended {
            ctx.operation(OperationKind::MergeFaces, |world| world.merge_faces_along(&done.edges));
        }
        extended.map(|_| ()).map_err(|error| {
            let world = ctx.state().world();
            let object = match error {
                ExtendError::NotBoundary(edge) | ExtendError::EdgeEnds(edge) | ExtendError::SidesDoNotMeet(edge) => {
                    world.edge_name(edge)
                }
                ExtendError::SurfaceEnds(face, _)
                | ExtendError::CrossesItself(face)
                | ExtendError::NotConverged(face) => world.face_name(face),
            };
            FeatureError::Operation(OperationFailure {
                operation: OperationKind::ExtendEdges,
                error: OperationError::Extend(error),
                objects: object.into_iter().collect(),
                position: None,
            })
        })
    }
}
