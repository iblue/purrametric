//! The pipe cut feature: everything of the Faces of Bodies nearer than a radius to chosen Edges is removed, and the
//! rest stays as sheets ([`OperationsWorld::pipe_cut`]). It prepares a fill or a knit: a strip cut along a rim or a
//! seam, which a following feature closes again.

use pm_naming::{Name, Reference, Token};
use pm_numerics::Vec3;
use pm_operations::prelude::*;
use pm_operations::{PipeCutError, PipeCutRim, PipeCutSource};
use pm_topology::World;

use crate::error::{FeatureError, OperationError, OperationFailure, OperationKind, ParameterError};
use crate::feature::FeatureHeader;
use crate::regeneration::Regeneration;

/// The Faces of Bodies within a radius of chosen Edges, and of the Edges of chosen Faces, removed.
///
/// Invariant: none beyond its fields; that there are Edges and that the radius is positive is checked when it
/// regenerates, so that a feature read from a file without them fails with its error.
///
/// # Cost
/// The header, the radius and a pointer per reference: about 60 bytes plus 8 per reference.
#[derive(Clone, Debug, PartialEq)]
pub struct PipeCutFeature {
    header: FeatureHeader,
    edges: Vec<Reference>,
    faces: Vec<Reference>,
    radius: f64,
}

impl PipeCutFeature {
    /// The feature named `name` (e.g. Pipe Cut 1, drawn with [`crate::Part::new_feature_name`] for
    /// [`Token::PipeCut`]), not suppressed.
    ///
    /// # Parameters
    /// - `name`: the name of the feature.
    /// - `edges`: references to the Edges whose zone is removed.
    /// - `faces`: references to Faces every Edge of which is in the zone's Edges.
    /// - `radius`: the radius of the zone, in mm.
    ///
    /// # Returns
    /// The feature; nothing is resolved or checked before it regenerates.
    ///
    /// # Examples
    /// ```
    /// use pm_features::PipeCutFeature;
    /// use pm_naming::{EntityKind, Name, Reference, Token};
    ///
    /// let name = Name::numbered(None, Token::PipeCut, 1);
    /// let edge = Reference::restore(EntityKind::Edge, Name::numbered(None, Token::Face, 2));
    /// let face = Reference::restore(EntityKind::Face, Name::numbered(None, Token::Face, 1));
    /// let cut = PipeCutFeature::new(name.clone(), vec![edge.clone()], vec![face.clone()], 2.0);
    /// assert_eq!(cut.header().name(), &name);
    /// assert_eq!((cut.edges(), cut.faces(), cut.radius()), (&[edge][..], &[face][..], 2.0));
    /// ```
    pub fn new(name: Name, edges: Vec<Reference>, faces: Vec<Reference>, radius: f64) -> PipeCutFeature {
        PipeCutFeature {
            header: FeatureHeader::new(name),
            edges,
            faces,
            radius,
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

    /// The references to the Edges, each resolved with [`crate::Need::Many`].
    pub fn edges(&self) -> &[Reference] {
        &self.edges
    }

    /// The references to the Faces whose Edges are cut along, each resolved with [`crate::Need::Many`].
    pub fn faces(&self) -> &[Reference] {
        &self.faces
    }

    /// The radius of the zone, in mm.
    pub fn radius(&self) -> f64 {
        self.radius
    }

    /// The references: the Edges, then the Faces.
    pub fn references(&self) -> Vec<&Reference> {
        self.edges.iter().chain(&self.faces).collect()
    }

    /// Replaces reference number `index` in the order of [`PipeCutFeature::references`], when it is refreshed.
    ///
    /// # Preconditions
    /// `index` is below the number of references.
    pub(crate) fn set_reference(&mut self, index: usize, reference: Reference) {
        let slot = match index.checked_sub(self.edges.len()) {
            None => self.edges.get_mut(index),
            Some(face) => self.faces.get_mut(face),
        };
        *slot.unwrap_or_else(|| panic!("the pipe cut feature has no reference at {index}")) = reference;
    }

    /// Regenerates the feature:
    ///
    /// 1. **Resolving** every Edge and every Face with [`crate::Need::Many`]; the Edges of the zone are the Edges
    ///    resolved and every Edge of the Loops of the Faces resolved, sorted, each once.
    /// 2. **Checking:** at least one Edge, the radius above 0 and finite.
    /// 3. **The cut** ([`OperationsWorld::pipe_cut`]): every Body with one of the Edges loses what lies within the
    ///    radius of them and becomes sheets, the first under its name. A new rim Edge is named
    ///    `Boundary(Face, source)`: the Face it bounds and the Edge or Vertex whose part of the zone it lies on.
    /// 4. **Naming** at the end of the feature, as for every feature: the further sheets as pieces of their Body, the
    ///    pieces of a Face and the new Edges and Vertices.
    ///
    /// # Errors
    /// [`FeatureError::Reference`] for a reference that does not resolve; [`ParameterError::NoEdges`] without an Edge;
    /// [`ParameterError::LengthNotPositive`] for a radius not above 0 or not finite; [`FeatureError::Operation`] with
    /// [`OperationKind::PipeCut`] and the error of the cut with the objects it names; [`ParameterError::NothingLeft`]
    /// where nothing of any Body remains, naming the first.
    ///
    /// # Cost
    /// The resolutions and the cut: per Edge a tube, per Body the arrangement of its Faces with the zone.
    pub fn regenerate(&self, ctx: &mut Regeneration<'_>) -> Result<(), FeatureError> {
        let mut edges = ctx.resolve_edges(0..self.edges.len())?;
        let faces = ctx.resolve_faces(self.edges.len()..self.edges.len() + self.faces.len())?;
        let input = ctx.input().world();
        for &face in &faces {
            edges.extend(input.face(face).lanes().map(|lane| lane.edge().id()));
        }
        edges.sort_unstable();
        edges.dedup();
        if edges.is_empty() {
            return Err(FeatureError::Parameter(ParameterError::NoEdges));
        }
        ParameterError::check_length(self.radius).map_err(FeatureError::Parameter)?;
        let creator = ctx.creator().clone();
        let name = |world: &World, rim: PipeCutRim| {
            let source = match rim.source {
                PipeCutSource::Edge(edge) => input.edge_name(edge),
                PipeCutSource::Vertex(vertex) => input.vertex_name(vertex),
            };
            let mut sources = vec![world.face(rim.face).name().clone()];
            sources.extend(source);
            creator.created(Token::Boundary, sources)
        };
        let radius = self.radius;
        let result = ctx
            .operation(OperationKind::PipeCut, |world| world.pipe_cut(&edges, radius, name))
            .map_err(|error| failure(input, error))?;
        if result.iter().all(|(_, sheets)| sheets.is_empty()) {
            let body = result[0].0;
            return Err(FeatureError::Parameter(ParameterError::NothingLeft {
                body: input.body(body).name().clone(),
            }));
        }
        Ok(())
    }
}

/// The failure of a feature whose cut fails with `error`, with the names of the objects it names in `input`, the
/// World before the feature, where the Edges and Vertices of the zone were what they name; an object the operation
/// created (a Face or an Edge of the zone, a piece the arrangement cut) is named by nothing there and left out, and a
/// failed intersection is told by its place.
fn failure(input: &World, error: PipeCutError) -> FeatureError {
    let (objects, position): (Vec<Option<Name>>, Option<Vec3>) = match &error {
        PipeCutError::Folds(e, _) | PipeCutError::UnsupportedEdge(e) | PipeCutError::SeamedRing(e) => {
            (vec![input.edge_name(*e)], None)
        }
        PipeCutError::Cusp(v) => (vec![input.vertex_name(*v)], None),
        PipeCutError::BelowMinimumSize(a, b) => (vec![input.vertex_name(*a), input.vertex_name(*b)], None),
        PipeCutError::ToleranceExceeded(p, _) => (Vec::new(), Some(*p)),
        PipeCutError::NoRing(f) => (vec![input.face_name(*f)], None),
        PipeCutError::IntersectionFailed(pair, why) => (pair.names(input), Some(why.near())),
    };
    let objects = objects.into_iter().flatten().collect();
    FeatureError::Operation(OperationFailure {
        operation: OperationKind::PipeCut,
        error: OperationError::PipeCut(Box::new(error)),
        objects,
        position,
    })
}
