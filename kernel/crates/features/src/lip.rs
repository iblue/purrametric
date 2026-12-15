//! The lip feature: a band of rim faces of solids along a chain of their edges raised by a height (a lip) or sunk by
//! it (a groove). The band is split off the rim faces at the width from the chain
//! ([`OperationsWorld::split_band`]), and then moved along its normal on steps with every other face at rest
//! ([`OperationsWorld::local_operation`], [`FaceImage::on_steps`]): the band extruded along its normal is added to the
//! solid for a lip and taken away for a groove. A step face along the normal stands on an edge of the band where it
//! bounds the result; elsewhere the face beside the band grows or is cut until it meets the top of the lip or the
//! floor of the groove. A blend beside the band is taken out and built again on it. Lip and groove differ only by the
//! sign of the move.

use pm_naming::{Name, Reference, Token};
use pm_operations::prelude::*;
use pm_operations::{Band, BandEdge, BandError, FaceImage, SkinCell};
use pm_topology::{BodyId, EdgeId, FaceId, World};

use crate::error::{FeatureError, OperationError, OperationFailure, OperationKind, ParameterError};
use crate::feature::FeatureHeader;
use crate::local_face::{local_failure, solids_of};
use crate::parameter::{FeatureParameter, NumberSlot};
use crate::regeneration::Regeneration;

/// Whether the band of a lip feature rises or sinks.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum LipKind {
    /// The band rises out of the material by the height: a lip.
    Lip,
    /// The band sinks into the material by the height: a groove.
    Groove,
}

/// A band of rim faces of solids along a chain of their edges, raised or sunk.
///
/// Invariant: none beyond its fields; that there are edges and rim faces, and that the width and the height are
/// positive, is checked when it regenerates, so that a feature read from a file without them fails with its error.
///
/// # Cost
/// The header, the two numbers, the kind, the flag and a pointer per reference: about 70 bytes plus 8 per reference.
#[derive(Clone, Debug, PartialEq)]
pub struct LipFeature {
    header: FeatureHeader,
    kind: LipKind,
    rim: Vec<Reference>,
    edges: Vec<Reference>,
    width: f64,
    height: f64,
    propagate: bool,
}

impl LipFeature {
    /// The feature named `name` (e.g. Lip 1, drawn with [`crate::Part::new_feature_name`] for [`Token::Lip`], one
    /// token for both kinds), not suppressed.
    ///
    /// # Parameters
    /// - `name`: the name of the feature.
    /// - `kind`: whether the band rises or sinks.
    /// - `rim`: references to the faces the band lies on, of solids.
    /// - `edges`: references to the edges of the chain, each an edge of exactly one rim face.
    /// - `width`: the width of the band across the rim from the chain, in mm.
    /// - `height`: the height of the lip or the depth of the groove, in mm.
    /// - `propagate`: whether each edge continues along the boundary of its rim through every vertex where the next
    ///   edge continues it smoothly.
    ///
    /// # Returns
    /// The feature; nothing is resolved or checked before it regenerates.
    ///
    /// # Examples
    /// ```
    /// use pm_features::{LipFeature, LipKind};
    /// use pm_naming::{EntityKind, Name, Reference, Token};
    ///
    /// let name = Name::numbered(None, Token::Lip, 1);
    /// let rim = Reference::restore(EntityKind::Face, Name::numbered(None, Token::Face, 1));
    /// let edge = Reference::restore(EntityKind::Edge, Name::numbered(None, Token::Face, 2));
    /// let lip = LipFeature::new(name.clone(), LipKind::Groove, vec![rim.clone()], vec![edge.clone()], 1.0, 2.0, true);
    /// assert_eq!(lip.header().name(), &name);
    /// assert_eq!((lip.kind(), lip.rim(), lip.edges()), (LipKind::Groove, &[rim][..], &[edge][..]));
    /// assert_eq!((lip.width(), lip.height(), lip.propagate()), (1.0, 2.0, true));
    /// ```
    pub fn new(
        name: Name,
        kind: LipKind,
        rim: Vec<Reference>,
        edges: Vec<Reference>,
        width: f64,
        height: f64,
        propagate: bool,
    ) -> LipFeature {
        LipFeature {
            header: FeatureHeader::new(name),
            kind,
            rim,
            edges,
            width,
            height,
            propagate,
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

    /// The numbers the feature has, to read or write, in the order of their variants: the height, then the width.
    pub(crate) fn numbers(&mut self) -> Vec<(FeatureParameter, NumberSlot<'_>)> {
        vec![
            (FeatureParameter::Height, NumberSlot::length(&mut self.height)),
            (FeatureParameter::Width, NumberSlot::length(&mut self.width)),
        ]
    }

    /// Whether the band rises or sinks.
    pub fn kind(&self) -> LipKind {
        self.kind
    }

    /// The references to the rim faces, each resolved with [`crate::Need::Many`].
    pub fn rim(&self) -> &[Reference] {
        &self.rim
    }

    /// The references to the edges of the chain, each resolved with [`crate::Need::Many`].
    pub fn edges(&self) -> &[Reference] {
        &self.edges
    }

    /// The width of the band, in mm.
    pub fn width(&self) -> f64 {
        self.width
    }

    /// The height of the lip or the depth of the groove, in mm.
    pub fn height(&self) -> f64 {
        self.height
    }

    /// Whether the chain propagates through smooth vertices of the boundary of its rim.
    pub fn propagate(&self) -> bool {
        self.propagate
    }

    /// The references: the rim faces, then the edges.
    pub fn references(&self) -> Vec<&Reference> {
        self.rim.iter().chain(&self.edges).collect()
    }

    /// Replaces reference number `index` in the order of [`LipFeature::references`], when it is refreshed.
    ///
    /// # Preconditions
    /// `index` is below the number of references.
    pub(crate) fn set_reference(&mut self, index: usize, reference: Reference) {
        let slot = match index.checked_sub(self.rim.len()) {
            None => self.rim.get_mut(index),
            Some(edge) => self.edges.get_mut(edge),
        };
        *slot.unwrap_or_else(|| panic!("the lip feature has no reference at {index}")) = reference;
    }

    /// Regenerates the feature:
    ///
    /// 1. **Checking:** at least one edge and one rim face; the width and the height above 0 and finite.
    /// 2. **Resolving** every rim face and every edge with [`crate::Need::Many`], double hits removed, and grouping
    ///    them by their solids, in the order of the names of the solids; each has to be a solid. A solid with rim faces
    ///    but no edge of the chain has no band and stays as it is.
    /// 3. **The bands** ([`OperationsWorld::split_band`]): per solid its rim faces split at the width from its chains.
    ///    Every band is split before the first solid moves.
    /// 4. **The move** on each solid ([`OperationsWorld::local_operation`]): the faces of the band offset on steps
    ///    ([`FaceImage::on_steps`]) by the height along the normal they face for a lip, against it for a groove,
    ///    every other face at rest, and the blends beside what changes built again on the result. A face of the
    ///    band is named `Offset(rim face)`; a step face on an edge of the chain `Inner(edge)`, on the offset of a
    ///    chain edge `Side(chain edge)`, on an end of the band inside the rim `End(edge not chosen)`, on any other
    ///    edge `Side(edge)`; a step in the plane of a face beside it is one face with it, named `Merged` of both;
    ///    every other face keeps its name, and every solid of the result has the name of the solid. Once every solid
    ///    has its result, each replaces its solid.
    /// 5. **Naming** at the end of the feature, as for every feature: the new edges and vertices.
    ///
    /// # Errors
    /// [`ParameterError::NoEdges`] without an edge; [`ParameterError::NoRimFaces`] without a rim face;
    /// [`ParameterError::LengthNotPositive`] for a width or a height not above 0 or not finite;
    /// [`FeatureError::Reference`] for a reference that does not resolve; [`ParameterError::NotSolid`] for a face or an
    /// edge of a sheet; [`FeatureError::Operation`] with [`OperationKind::SplitBand`] and the error of the band with
    /// the edges it names; with [`OperationKind::OffsetSolid`] the errors of the move as for Move Face;
    /// [`ParameterError::NothingLeft`] for a solid of which nothing is left.
    ///
    /// # Cost
    /// The resolutions, and per solid the band (per chain edge its offset and the intersections of the new curves
    /// with the edges of the rim faces) and the local operation, about the objects of the solid.
    pub fn regenerate(&self, ctx: &mut Regeneration<'_>) -> Result<(), FeatureError> {
        if self.edges.is_empty() {
            return Err(FeatureError::Parameter(ParameterError::NoEdges));
        }
        if self.rim.is_empty() {
            return Err(FeatureError::Parameter(ParameterError::NoRimFaces));
        }
        ParameterError::check_length(self.width).map_err(FeatureError::Parameter)?;
        ParameterError::check_length(self.height).map_err(FeatureError::Parameter)?;
        let rim = ctx.resolve_faces(0..self.rim.len())?;
        let edges = ctx.resolve_edges(self.rim.len()..self.rim.len() + self.edges.len())?;
        let input = ctx.input().world();
        // An edge counts for the solid of a face it bounds; an edge of no face bounds none of the rim faces, which the
        // band reports.
        let edge_faces: Vec<FaceId> = edges
            .iter()
            .filter_map(|&edge| input.edge(edge).faces().next().map(|face| face.id()))
            .collect();
        let solids = solids_of(input, solids_of(input, Vec::new(), &rim)?, &edge_faces)?;
        let body_of_edge = |edge: EdgeId| input.edge(edge).faces().next().map(|face| face.body().id());
        // The band extruded along its normal, added for a lip and taken away for a groove.
        let image = match self.kind {
            LipKind::Lip => FaceImage::offset(self.height),
            LipKind::Groove => FaceImage::offset(-self.height),
        }
        .on_steps();
        let (width, propagate) = (self.width, self.propagate);
        let mut bands: Vec<(Name, BodyId, Band)> = Vec::with_capacity(solids.len());
        for (body_name, solid) in solids {
            let faces: Vec<FaceId> = rim
                .iter()
                .copied()
                .filter(|&face| input.face(face).body().id() == solid)
                .collect();
            let chosen: Vec<EdgeId> = edges
                .iter()
                .copied()
                .filter(|&edge| body_of_edge(edge) == Some(solid))
                .collect();
            if chosen.is_empty() {
                continue;
            }
            let band = ctx
                .operation(OperationKind::SplitBand, |world| {
                    world.split_band(&faces, &chosen, propagate, width)
                })
                .map_err(|error| band_failure(ctx.state().world(), error))?;
            bands.push((body_name, solid, band));
        }
        let creator = ctx.creator().clone();
        let mut replaced: Vec<BodyId> = Vec::with_capacity(bands.len());
        for (body_name, solid, band) in bands {
            let edge_name = |edge: EdgeId| -> Vec<Name> { input.edge_name(edge).into_iter().collect() };
            let name = |cell: SkinCell<'_>| match cell {
                SkinCell::Body => body_name.clone(),
                SkinCell::Face(face, source) if band.faces.binary_search(&face).is_ok() => {
                    creator.created(Token::Offset, vec![source.clone()])
                }
                SkinCell::Face(_, source) => source.clone(),
                SkinCell::Step(edge, _) if band.chain.binary_search(&edge).is_ok() => {
                    creator.created(Token::Inner, edge_name(edge))
                }
                SkinCell::Step(edge, source) => match band.sources.binary_search_by_key(&edge, |&(e, _)| e) {
                    Ok(at) => match band.sources[at].1 {
                        BandEdge::Offset(chain) => creator.created(Token::Side, edge_name(chain)),
                        BandEdge::End(neighbour) => creator.created(Token::End, edge_name(neighbour)),
                    },
                    Err(_) => creator.created(Token::Side, source.into_iter().cloned().collect()),
                },
            };
            let result = ctx
                .operation(OperationKind::OffsetSolid, |world| {
                    world.local_operation(solid, &band.faces, |_| image.clone(), name)
                })
                .map_err(|error| local_failure(ctx.state().world(), error, &band.faces))?;
            if result.is_empty() {
                return Err(FeatureError::Parameter(ParameterError::NothingLeft { body: body_name }));
            }
            replaced.push(solid);
        }
        let world = ctx.state_mut().world_mut();
        for solid in replaced {
            world.remove_body(solid);
        }
        Ok(())
    }
}

/// The failure of a feature whose band fails with `error` ([`OperationKind::SplitBand`]), in `world`, which the
/// failure left unchanged: the names of the edges it names.
fn band_failure(world: &World, error: BandError) -> FeatureError {
    let edges: Vec<EdgeId> = match error {
        BandError::EdgeNotOnFaces(edge)
        | BandError::LeavesSurface(edge)
        | BandError::EndNotFound(edge)
        | BandError::OffsetFailed(edge)
        | BandError::TooWide(edge, None) => vec![edge],
        BandError::TooWide(edge, Some(other)) => vec![edge, other],
    };
    FeatureError::Operation(OperationFailure {
        operation: OperationKind::SplitBand,
        error: OperationError::Band(error),
        objects: edges.into_iter().filter_map(|edge| world.edge_name(edge)).collect(),
        position: None,
    })
}
