//! The extend surface feature: boundary edges of sheets extended outward, by the shape the sheet runs on in and up to
//! where it ends. With the shape Same surface the faces grow on their surfaces and the edges move by a distance
//! ([`OperationsWorld::extend_edges`]): no face is created, every face keeps its name. With the shapes Linear and Soft
//! every edge stays and gets a new face beside it ([`OperationsWorld::extend_beside`]), by a distance or up to a plane.

use std::collections::BTreeMap;

use pm_geometry::Plane;
use pm_naming::{Name, Reference, Token};
use pm_operations::prelude::*;
use pm_operations::{BesideShape, ExtendError, SectionLength};
use pm_topology::EdgeId;

use crate::error::{FeatureError, OperationError, OperationFailure, OperationKind, ParameterError};
use crate::feature::FeatureHeader;
use crate::parameter::{FeatureParameter, NumberSlot};
use crate::plane_choice::PlaneChoice;
use crate::reference::Need;
use crate::regeneration::Regeneration;

/// How a sheet runs on beyond an edge that Extend Surface extends.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum ExtendShape {
    /// The face grows on its own surface: no face is created.
    SameSurface,
    /// A new face beside the edge, straight on along the tangent of the face across the edge (G1).
    Linear,
    /// A new face beside the edge that leaves it with the curvature of the face across the edge and runs out straight
    /// (G2).
    Soft,
}

/// Where an extension ends.
#[derive(Clone, Debug, PartialEq)]
pub enum ExtendEnd {
    /// At this distance from the edge, in mm: along the surface for [`ExtendShape::SameSurface`], along each section
    /// for the others. Above 0, checked when the feature regenerates.
    Distance(f64),
    /// Where each section of a new face first reaches this plane ahead of the edge: a base plane, a planar face or a
    /// construction plane. Only for [`ExtendShape::Linear`] and [`ExtendShape::Soft`].
    UpToSurface(PlaneChoice),
}

/// Boundary edges of sheets extended outward.
///
/// Invariant: at least one reference to an edge. Established by [`ExtendSurfaceFeature::new`]. That the distance is
/// positive and the end fits the shape is checked when it regenerates.
///
/// # Cost
/// The header, the shape, the end and a pointer per edge: about 80 bytes plus 8 per edge.
#[derive(Clone, Debug, PartialEq)]
pub struct ExtendSurfaceFeature {
    header: FeatureHeader,
    edges: Vec<Reference>,
    shape: ExtendShape,
    end: ExtendEnd,
}

impl ExtendSurfaceFeature {
    /// The feature named `name` (e.g. ExtendSurface 1, drawn with [`crate::Part::new_feature_name`]), not suppressed.
    ///
    /// # Parameters
    /// - `name`: the name of the feature.
    /// - `edges`: references to the boundary edges to extend.
    /// - `shape`: how the sheet runs on beyond them.
    /// - `end`: where the extension ends.
    ///
    /// # Returns
    /// The feature; nothing is resolved or checked before it regenerates.
    ///
    /// # Preconditions
    /// At least one reference.
    ///
    /// # Examples
    /// ```
    /// use pm_features::{ExtendEnd, ExtendShape, ExtendSurfaceFeature};
    /// use pm_naming::{EntityKind, Name, Reference, Token};
    ///
    /// let name = Name::numbered(None, Token::ExtendSurface, 1);
    /// let edge = Reference::restore(EntityKind::Edge, Name::numbered(None, Token::Line, 1));
    /// let extend = ExtendSurfaceFeature::new(name.clone(), vec![edge.clone()], ExtendShape::Soft, ExtendEnd::Distance(5.0));
    /// assert_eq!(extend.header().name(), &name);
    /// assert_eq!((extend.edges(), extend.shape(), extend.end()), (&[edge][..], ExtendShape::Soft, &ExtendEnd::Distance(5.0)));
    /// ```
    pub fn new(name: Name, edges: Vec<Reference>, shape: ExtendShape, end: ExtendEnd) -> ExtendSurfaceFeature {
        assert!(!edges.is_empty(), "an extend surface feature extends at least one edge");
        ExtendSurfaceFeature {
            header: FeatureHeader::new(name),
            edges,
            shape,
            end,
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

    /// The numbers the feature has, to read or write: the distance of an end at a distance.
    pub(crate) fn numbers(&mut self) -> Vec<(FeatureParameter, NumberSlot<'_>)> {
        match &mut self.end {
            ExtendEnd::Distance(distance) => vec![(FeatureParameter::Distance, NumberSlot::length(distance))],
            ExtendEnd::UpToSurface(_) => Vec::new(),
        }
    }

    /// The references to the edges to extend, each resolved with [`crate::Need::Many`].
    pub fn edges(&self) -> &[Reference] {
        &self.edges
    }

    /// How the sheet runs on beyond the edges.
    pub fn shape(&self) -> ExtendShape {
        self.shape
    }

    /// Where the extension ends.
    pub fn end(&self) -> &ExtendEnd {
        &self.end
    }

    /// The references: the edges, then the face or construction plane of an end up to one ([`PlaneChoice::On`]).
    pub fn references(&self) -> Vec<&Reference> {
        let target = match &self.end {
            ExtendEnd::UpToSurface(plane) => plane.reference(),
            ExtendEnd::Distance(_) => None,
        };
        self.edges.iter().chain(target).collect()
    }

    /// Replaces reference number `index` in the order of [`ExtendSurfaceFeature::references`], when it is refreshed.
    ///
    /// # Preconditions
    /// `index` is below the number of references.
    pub(crate) fn set_reference(&mut self, index: usize, reference: Reference) {
        let edges = self.edges.len();
        let slot = if index < edges {
            self.edges.get_mut(index)
        } else {
            match &mut self.end {
                ExtendEnd::UpToSurface(plane) if index == edges => plane.reference_mut(),
                ExtendEnd::UpToSurface(_) | ExtendEnd::Distance(_) => None,
            }
        };
        *slot.unwrap_or_else(|| panic!("the extend surface feature has no reference at {index}")) = reference;
    }

    /// Regenerates the feature:
    ///
    /// 1. **Checking** the end against the shape: a distance above 0 and finite; up to a surface only with the shapes
    ///    Linear and Soft.
    /// 2. **Resolving:** every reference to edges with [`crate::Need::Many`], double hits removed; the plane of an end
    ///    up to one ([`PlaneChoice`]).
    /// 3. **Extending.** Same surface ([`OperationsWorld::extend_edges`]): every edge moves outward across the surface
    ///    of its face by the distance, every edge that ends at it grows along its own curve, and the faces grow; then
    ///    the new edges that continue another on one curve are merged with it ([`OperationsWorld::merge_faces_along`]
    ///    along the new boundaries). Linear and Soft ([`OperationsWorld::extend_beside`]): every edge gets a new face
    ///    beside it, named `Side(edge)`, swept by the section of the shape along it, by the distance or up to the
    ///    plane.
    /// 4. **Naming** at the end of the feature, as for every feature: a moved edge and a side that runs on keep their
    ///    names, as does a vertex that moves; the new edges and vertices are named there.
    ///
    /// # Errors
    /// [`ParameterError::LengthNotPositive`] for a distance not above 0; [`ParameterError::EndNotForShape`] for an end
    /// up to a surface with the shape Same surface; [`FeatureError::Reference`] for an edge or a plane that does not
    /// resolve; [`ParameterError::NotPlanarFace`] for a curved face as the plane; [`FeatureError::Operation`] with the
    /// error of the operation and the edge, the face or the vertex it names: an edge that is no boundary, an edge
    /// that would have to grow beyond the end of its curve, a surface that ends before the distance, sides that do not
    /// reach the moved edge, a face that would cross itself or could not be fitted, a section that does not reach the
    /// plane, a corner between two new faces.
    ///
    /// # Cost
    /// The resolutions, and the operation: per edge its offset and a search per end of it, or the fit of the surface
    /// of its sections.
    pub fn regenerate(&self, ctx: &mut Regeneration<'_>) -> Result<(), FeatureError> {
        let beside = match self.shape {
            ExtendShape::SameSurface => None,
            ExtendShape::Linear => Some(BesideShape::Linear),
            ExtendShape::Soft => Some(BesideShape::Soft),
        };
        let edges_end = self.edges.len();
        let length = match (&self.end, beside) {
            (ExtendEnd::Distance(distance), _) => {
                ParameterError::check_length(*distance).map_err(FeatureError::Parameter)?;
                SectionLength::Distance(*distance)
            }
            (ExtendEnd::UpToSurface(_), None) => {
                return Err(FeatureError::Parameter(ParameterError::EndNotForShape));
            }
            (ExtendEnd::UpToSurface(choice), Some(_)) => {
                let chosen = choice.chosen(ctx.input(), |_| {
                    ctx.resolve_among(edges_end, &PlaneChoice::KINDS, Need::One)
                })?;
                SectionLength::UpToPlane(Plane::new(chosen.frame(false)))
            }
        };
        let edges = ctx.resolve_edges(0..edges_end)?;
        let extended = match (beside, length) {
            (None, SectionLength::Distance(distance)) => {
                let extended = ctx.operation(OperationKind::ExtendEdges, |world| world.extend_edges(&edges, distance));
                if let Ok(done) = &extended {
                    ctx.operation(OperationKind::MergeFaces, |world| world.merge_faces_along(&done.edges));
                }
                extended.map(|_| ())
            }
            (None, SectionLength::UpToPlane(_)) => unreachable!("an end up to a plane was refused for Same surface"),
            (Some(shape), length) => {
                let creator = ctx.creator().clone();
                let world = ctx.state().world();
                let names: BTreeMap<EdgeId, Name> = edges
                    .iter()
                    .map(|&edge| {
                        (
                            edge,
                            creator.created(Token::Side, world.edge_name(edge).into_iter().collect()),
                        )
                    })
                    .collect();
                let named = |edge: EdgeId| names[&edge].clone();
                ctx.operation(OperationKind::ExtendEdges, |world| {
                    world.extend_beside(&edges, shape, &length, named)
                })
                .map(|_| ())
            }
        };
        extended.map_err(|error| {
            let world = ctx.state().world();
            let object = match error {
                ExtendError::NotBoundary(edge)
                | ExtendError::EdgeEnds(edge)
                | ExtendError::SidesDoNotMeet(edge)
                | ExtendError::TargetNotReached(edge) => world.edge_name(edge),
                ExtendError::SurfaceEnds(face, _)
                | ExtendError::CrossesItself(face)
                | ExtendError::NotConverged(face) => world.face_name(face),
                ExtendError::CornerNotBuilt(vertex) => world.vertex_name(vertex),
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
