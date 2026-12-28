//! Loft sections from planar Faces and the regions of Sketches, one per Face or Sketch, and for a surface chains of
//! curves of Sketches and of Edges of bodies, one section per chain, lofted through the sections in the order they were
//! chosen. As a solid, the regions of the sections give one tool body, which becomes a body of its own or is united
//! with, subtracted from or intersected with the bodies of a scope ([`crate::ToolOperation`]); as a surface, the
//! contours of the sections give sheets ([`ProfileResult`]). With connections the user sets to match points of the
//! sections, the connectors an application shows to let the user set them ([`LoftFeature::connectors`]), guides,
//! curves of sketches or edges of bodies the side of the loft follows, and points it begins or ends in, before its
//! first section and after its last ([`LoftPoints`]).

use std::collections::BTreeMap;
use std::sync::Arc;

use pm_geometric_algorithms::prelude::*;
use pm_geometry::{Curve, CurveEval, Plane, representative_from};
use pm_naming::{EntityKind, Name, Reference, Token};
use pm_numerics::Transform;
use pm_numerics::{LINEAR_RESOLUTION, Placement, Range, Vec3, largest_tolerance};
use pm_operations::prelude::*;
use pm_operations::{
    GuideInfluence, LoftAlignment, LoftCell, LoftEnds, LoftError, LoftPoint, LoftProfile, LoftRail, SectionPoint,
    SheetConnection, SheetGuide, SweepEnd,
};
use pm_oriented_geometry::prelude::*;
use pm_sketch::SketchSpace;
use pm_sketch::{EntityId, EntityPiece, SketchContour, SketchError, SketchLoop, SketchProfile};
use pm_topology::{BodyId, Direction, EdgeChain, EdgeId, FaceId, VertexId, World};

use crate::copies::Creator;
use crate::error::{FeatureError, FeatureWarning, OperationError, OperationFailure, OperationKind, ParameterError};
use crate::feature::FeatureHeader;
use crate::held_references::{feature_accessors, holds_references};
use crate::plane_choice::PointChoice;
use crate::reference::{Located, Need, ReferenceError};
use crate::regeneration::{Regeneration, impossible};
use crate::state::SketchEntry;
use crate::tool::{
    EdgeNames, OnFaces, ProfileNames, ProfileResult, Tool, marker, profile_contours, profile_sheet, resolve_profiles,
};

/// The smallest number of sections of a loft: a first and a last, a point among them.
const MIN_SECTIONS: usize = 2;

/// The points a loft begins or ends in: a section whose curve has shrunk to one point, before its first section of
/// regions or curves, after its last, or both; the loft closes there in an apex, without a cap. Each the origin, a
/// vertex or a point of a sketch ([`PointChoice`]).
///
/// Invariant: none beyond its fields.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct LoftPoints {
    /// The point before the first section.
    pub first: Option<PointChoice>,
    /// The point after the last section.
    pub last: Option<PointChoice>,
}

holds_references!(LoftPoints { first, last });

impl LoftPoints {
    /// No point at either end.
    pub const NONE: LoftPoints = LoftPoints {
        first: None,
        last: None,
    };

    /// The points, the first before the last, each where there is one.
    fn chosen(&self) -> impl Iterator<Item = &PointChoice> {
        self.first.iter().chain(&self.last)
    }

    /// The number of points.
    fn count(&self) -> usize {
        self.chosen().count()
    }
}

/// A point on the profile of a section of a loft: on the entity `entity` of the sketch of the section, or on an edge of
/// a section of edges, at the fraction `at` of the parameter range of its curve or of the edge
/// ([`Range::at_fraction`]): 0 at its start, 1 at its end, on a circle or a ring edge once around from where its range
/// begins (beyond 1 the same points once more).
#[derive(Clone, Debug, PartialEq)]
pub struct ProfilePoint {
    /// The entity or the edge, resolved with [`Need::One`].
    pub entity: Reference,
    /// The fraction of the range of its curve or of the edge.
    pub at: f64,
}

holds_references!(ProfilePoint { entity });

/// A connection of a loft: per section, in the order of the sections, a point on the outer loop of its profile, through
/// all of which the loft runs a side edge, whatever the matching would match them to ([`SheetConnection`]).
///
/// Invariant: none; a connection with another number of points than the loft has sections fails when the feature
/// regenerates ([`ParameterError::ConnectionNotOnSection`]), so that a loft whose sections the user changes keeps its
/// connections until the user sets them again.
#[derive(Clone, Debug, PartialEq)]
pub struct LoftConnection {
    /// Per section its point.
    pub points: Vec<ProfilePoint>,
}

holds_references!(LoftConnection { points });

/// A place on the contour of a section of a loft, for an application: the entity or the edge and the fraction of its
/// range as a connection names it ([`ProfilePoint`]), and the point in space.
#[derive(Clone, Debug, PartialEq)]
pub struct OutlinePoint {
    /// The name of the entity or of the edge.
    pub entity: Name,
    /// The fraction of the range of its curve.
    pub at: f64,
    /// The point in space.
    pub position: Vec3,
}

/// A connector of a loft: where a side edge runs through the sections as the loft matches them, for an application to
/// draw and to let the user drag; a ring against a ring has one, where both begin, without a side edge. The two side
/// edges at the ends of open sections are fixed connectors.
///
/// Invariant: one point per section, in the order of the sections. Established by [`LoftFeature::connectors`].
#[derive(Clone, Debug, PartialEq)]
pub struct LoftConnector {
    /// Per section its point.
    pub points: Vec<OutlinePoint>,
    /// The index of the connection of the feature it runs through; empty where the matching put it.
    pub connection: Option<usize>,
    /// The side edge runs through the ends of open sections: an application draws it and lets nothing drag it.
    pub fixed: bool,
    /// The section whose corner anchors a radial connector. Only the circular end slides.
    pub anchor: Option<usize>,
}

/// The connectors of a loft and the outlines they slide along ([`LoftFeature::connectors`]).
///
/// Invariant: `outlines` has one entry per section, in the order of the sections; every connector one point per
/// section. Established by [`LoftFeature::connectors`].
#[derive(Clone, Debug, PartialEq)]
pub struct LoftConnectors {
    /// Per section its contour as a polyline in its direction: the outer loop of its profile once around, its last
    /// point the first again, or its open chain from end to end. Per segment its samples from its start to its end
    /// (two at every corner, one for each side), whose fractions grow or fall monotonically, so that an application
    /// may interpolate the fraction between two neighbours of one entity.
    pub outlines: Vec<Vec<OutlinePoint>>,
    /// The contours of the sections are loops; open chains otherwise, whose outlines end where the chains end.
    pub closed: bool,
    /// The connectors, around the loft from where its matching begins, or along it from the start of open sections.
    pub connectors: Vec<LoftConnector>,
}

/// A Loft through planar Faces and Sketch profiles, and for a surface also through chains of Edges.
///
/// A Face supplies a complete section with its holes. The regions of a Sketch must form one connected
/// profile. For a surface, every chain of Sketch curves joined at the points they share ([`pm_sketch::Sketch::paths`])
/// forms a section, however many chains one Sketch gives, as does every chain of model Edges joined at their vertices
/// ([`World::edge_chains`]), in a plane or not. Entities and edges, or curves that only cross or coincide in space,
/// are not joined. All chains are closed, each read as the loop of the area it bounds, or all are open, and the
/// loft runs from their ends to their ends. The sections follow the order in which the profile first names their Faces,
/// regions and chains. A section of edges is read over the plane it lies in or fits best, a straight one over the plane
/// its course leaves most steeply ([`OperationsWorld::loft_surface`]); its edges stay as they are. So is a chain of a spatial Sketch, and an open chain of a planar Sketch that gives several: the course from one
/// chain to the next runs along the plane of that Sketch, so two straight chains of it still loft into a planar sheet,
/// and curved ones fail.
///
/// A loft may begin or end in a point ([`LoftPoints`]): the side of the loft runs from every piece of the section
/// beside it into the point, as from a section whose curve has shrunk to it.
///
/// The start only says where the matching of the sections begins; without it the matching begins at the
/// lexicographically smallest corner. Connections ([`LoftConnection`]) join chosen points of the sections; without
/// them the rules of the matching decide, and with them the start has no effect. A guide is a chain of the chosen
/// curves, entities of a sketch or edges, joined where they share a point of their sketch or a vertex, or a
/// construction curve; the side of the loft runs along it, and it connects the points where it meets the sections as a
/// connection does. Entities of different sketches, entities and edges, or a construction curve and anything else, are
/// not joined into one guide where they only coincide in space. How far the move of a guide reaches across the sections,
/// to the next sharp side edge (the default) or to the next guide, is its influence ([`GuideInfluence`]).
///
/// Invariant: at least one reference of the profile. Established by [`LoftFeature::new`]. That they give two sections
/// at least, or one beside a point, is checked when the feature regenerates
/// ([`ParameterError::TooFewSections`]), so that a feature the user is still choosing for fails there and not where it
/// is built.
#[derive(Clone, Debug, PartialEq)]
pub struct LoftFeature {
    header: FeatureHeader,
    profile: Vec<Reference>,
    start: Option<Reference>,
    connections: Vec<LoftConnection>,
    guides: Vec<Reference>,
    influence: GuideInfluence,
    radial: bool,
    points: LoftPoints,
    result: ProfileResult,
}

feature_accessors!(
    /// The references in this order: the profile, the start if there is one, the entities of the points of the
    /// connections (connection by connection, section by section), the guides, the points the loft begins and ends in
    /// that are no origin, then the scope of a solid.
    LoftFeature { profile, start, connections, guides, points, result }
);

impl LoftFeature {
    /// The kinds a reference of a guide resolves to: an entity of a sketch, an edge, a construction curve.
    pub const GUIDE_KINDS: [EntityKind; 3] = [EntityKind::SketchEntity, EntityKind::Edge, EntityKind::Curve];

    /// A loft named `name` (e.g. Loft 1), not suppressed, through the profile `profile`, grouped into sections
    /// in the order they are first hit ([`LoftFeature::regenerate`]), its matching begun at `start` or run through
    /// `connections`.
    ///
    /// # Parameters
    /// - `name`: the name of the feature.
    /// - `profile`: the references to the regions and, for a surface, to the curves and the edges of the sections, in
    ///   the order the user chose them ([`ProfileResult`]).
    /// - `start`: a reference to a point of a sketch of a section at a corner of the outer loop of its profile, or to a
    ///   vertex at a corner of a section of edges, where the matching of the sections begins; empty for the default of
    ///   the loft.
    /// - `connections`: the points of the sections the loft connects by side edges ([`LoftConnection`]); empty for
    ///   none.
    /// - `guides`: the references to the curves of the guides, each an entity of a sketch, an edge or a construction
    ///   curve ([`LoftFeature::GUIDE_KINDS`]), those that share a point of their sketch or a vertex one guide; empty
    ///   for none.
    /// - `points`: the points the loft begins or ends in ([`LoftPoints`]); [`LoftPoints::NONE`] for none.
    /// - `result`: what the loft builds: a solid and what happens to it, or sheets.
    ///
    /// # Returns
    /// The feature.
    ///
    /// # Preconditions
    /// At least one reference of the profile.
    pub fn new(
        name: Name,
        profile: Vec<Reference>,
        start: Option<Reference>,
        connections: Vec<LoftConnection>,
        guides: Vec<Reference>,
        points: LoftPoints,
        result: ProfileResult,
    ) -> LoftFeature {
        assert!(!profile.is_empty(), "a loft lofts at least one region or curve");
        LoftFeature {
            header: FeatureHeader::new(name),
            profile,
            start,
            connections,
            guides,
            influence: GuideInfluence::default(),
            radial: true,
            points,
            result,
        }
    }

    /// Enable or disable radial alignment of a circle to the corners of a second section.
    /// Enabled on new Lofts. An explicit start or guides take precedence.
    ///
    /// # Preconditions
    /// None.
    pub fn with_radial_alignment(mut self, radial: bool) -> Self {
        self.radial = radial;
        self
    }

    /// Whether to try radial alignment when matching a circle to a second section.
    pub fn radial_alignment(&self) -> bool {
        self.radial
    }

    /// The alignment for both the displayed connectors and the Loft itself.
    fn alignment(&self, start: Option<VertexId>) -> LoftAlignment {
        match (self.radial, start) {
            (true, None) => LoftAlignment::Radial,
            _ => LoftAlignment::Uniform(start),
        }
    }

    /// The same loft with the influence of its guides `influence`: how far the move of a guide reaches across the
    /// sections and how the side between the guides follows them ([`GuideInfluence`]); without guides it has no effect.
    ///
    /// # Returns
    /// The feature.
    pub fn with_influence(mut self, influence: GuideInfluence) -> LoftFeature {
        self.influence = influence;
        self
    }

    /// The references of the profile, each resolved with [`Need::Many`], in the order the user chose them: to
    /// regions, and for a surface also to curves, entities of a sketch, and to edges.
    pub fn profile(&self) -> &[Reference] {
        &self.profile
    }

    /// The reference to the point of a sketch or the vertex where the matching begins, resolved with [`Need::One`];
    /// empty for the default.
    pub fn start(&self) -> Option<&Reference> {
        self.start.as_ref()
    }

    /// The connections, each point's entity or edge resolved with [`Need::One`].
    pub fn connections(&self) -> &[LoftConnection] {
        &self.connections
    }

    /// The references to the curves of the guides, each resolved with [`Need::One`] to an entity of a sketch or an edge;
    /// those that share a point of their sketch or a vertex form one guide.
    pub fn guides(&self) -> &[Reference] {
        &self.guides
    }

    /// How far the move of a guide reaches across the sections ([`GuideInfluence`]); the default, to the next sharp side
    /// edge, unless set with [`LoftFeature::with_influence`].
    pub fn influence(&self) -> GuideInfluence {
        self.influence
    }

    /// The points the loft begins or ends in, each a reference resolved with [`Need::One`] to a vertex or a point of a
    /// sketch ([`PointChoice::KINDS`]), or the origin.
    pub fn points(&self) -> &LoftPoints {
        &self.points
    }

    /// What the loft builds: a solid and what happens to it, or sheets.
    pub fn result(&self) -> &ProfileResult {
        &self.result
    }

    /// Regenerates the loft:
    ///
    /// 1. **Sections:** resolve the references with [`Need::Many`]. Each planar Face, the regions of each Sketch, each
    ///    chain of curves of a Sketch and each chain of model Edges ([`World::edge_chains`]), chains for a surface only,
    ///    give one section in order of first selection. A Face must have disjoint simple Loops. A branch in a chain of
    ///    Edges or a Face boundary gives [`ParameterError::SectionBranches`], three curves of a Sketch at one point
    ///    [`SketchError::NotAChain`]. Fewer than two sections including the points ([`LoftPoints`]) gives
    ///    [`ParameterError::TooFewSections`].
    /// 2. **Scope** of a solid: as for the extrusion ([`crate::ToolOperation`]).
    /// 3. **Profiles:** per section the profile of its regions ([`pm_sketch::Sketch::profiles`]), or for a surface
    ///    without regions there every chain of its curves ([`pm_sketch::Sketch::contours`]): a closed chain of a planar
    ///    sketch as a profile of that one loop, which runs counterclockwise as the loop of the region it bounds, any
    ///    other as it is. More than one profile, which would lie in one plane, or regions and curves of one sketch:
    ///    [`ParameterError::SectionNotConnected`]; a chain of edges is one section as it is. Open chains beside closed
    ///    sections: [`ParameterError::SectionsOpenAndClosed`]. What start, connections and connectors address of a
    ///    section is its contour in space: the outer loop of its profile, its chain of curves, or its chain of edges.
    /// 4. **Start:** the point of a sketch or the vertex resolved with [`Need::One`]; a point must belong to the sketch
    ///    of a section and lie at a corner of its contour, within the linear resolution, the accuracy to which sketches
    ///    are solved; the first such section where the sketch gives several; a vertex must be one at a
    ///    corner of the section boundary; otherwise [`ParameterError::StartNotOnSection`]. Its corner becomes a vertex of
    ///    the section in the world, where the matching begins.
    /// 5. **Connections:** every point resolved with [`Need::One`] to an entity of the sketch of its section or to an
    ///    edge of its chain (point k to section k); the parameter at its fraction of the range of the curve of the
    ///    entity or of the edge ([`Range::at_fraction`]; on a circle or a ring edge moved by whole periods) must lie on
    ///    a piece of that entity or edge in the contour, within the parameter resolution; a connection with another
    ///    number of points than sections, or a point elsewhere: [`ParameterError::ConnectionNotOnSection`]. The point
    ///    becomes the parameter on the edge of the section in the world of that piece, which carries its curve.
    /// 6. **Guides:** every reference of a guide resolved with [`Need::One`] to an entity of a sketch, to an edge of
    ///    the state or to a construction curve; a point of a sketch as a guide: [`ParameterError::GuideNotCurve`]. An
    ///    edge that a blend has taken whole is left out where an edge of that blend is chosen beside it
    ///    ([`Name::borders_blend_of`]), which runs along where it was: [`FeatureWarning::GuideEdgeTaken`]. The
    ///    entities of each sketch joined into chains at the points they share ([`pm_sketch::Sketch::paths`]) and
    ///    carried into space by the frame of their sketch, of the tolerance of the linear resolution, the accuracy to
    ///    which sketches are solved; the edges joined into chains at their vertices ([`World::edge_chains`]), of the
    ///    tolerance of their edges; three or more at one point: [`ParameterError::GuidesBranch`]; a construction curve
    ///    its own chain, of the largest tolerance of its points. Each chain is one guide ([`SheetGuide`]), the guides
    ///    in the order of their first reference. **Points:** every point the loft begins or ends in at its place
    ///    ([`PointChoice`], the reference resolved with [`Need::One`]), with the tolerance of a vertex or the linear
    ///    resolution of a point of a sketch or the origin ([`LoftEnds`]). Points beside guides:
    ///    [`ParameterError::PointWithGuides`]; beside open chains: [`ParameterError::PointBesideOpenSections`].
    /// 7. **Sections in the world:** per profile of a sketch a planar sheet in the plane of its sketch, per chain of a
    ///    sketch its curves as a profile of curves, on that plane or with the plane read from them, per chain of edges
    ///    copies of its edges as a profile of curves ([`OperationsWorld::edge_profile`]), so that the loft
    ///    splits the copies, not the edges.
    /// 8. **Loft** through the sections, the connections and the guides under the influence of the feature
    ///    ([`GuideInfluence`]): a solid ([`OperationsWorld::loft`]), or for a
    ///    surface the side faces alone ([`OperationsWorld::loft_surface`]), a sheet for the outer contours and one per
    ///    chain of holes, each a new body. The faces are named `Side(entities)` after the entities or edges of the
    ///    pieces the side face runs through, one per section (a source set: a circle split into four arcs against a
    ///    square gives four faces `Side(circle, line)`, told apart by their lines), the caps of a solid `Start(regions
    ///    of the first section)` and `End(regions of the last section)`; the edges of a surface at the first and the
    ///    last section `StartEdge(entity)` and `EndEdge(entity)`; the other edges and the vertices stay implicit. An end
    ///    with a point has no cap and no copies: the side edges end in its apex. A failure names a section by its
    ///    sketch, by its first chosen curve where the sketch gives several, by its Face or by the first reference of its
    ///    edges, a cap by its section, a point by the section beside it.
    /// 9. **Tool:** side faces on one surface merged ([`Regeneration::merge_swept`]), e.g. the pieces of a cone between
    ///    two circles; the sections in the world removed.
    /// 10. **Result** of a solid by the operation ([`crate::ToolOperation`]). The tool stands for the regions of all
    ///     sections.
    ///
    /// A matched piece of a failure ([`LoftError::Folds`], [`LoftError::NotConverged`]) is named by its number in the
    /// matching of the loft alone, not by the names of its entities.
    ///
    /// # Errors
    /// [`ParameterError::ThinLoft`] for a wall, before anything is resolved; [`FeatureError::Reference`] for a
    /// reference of the profile (a curve or an edge in the profile of a solid is of the wrong kind), the start, an
    /// entity or an edge of a connection, a guide or a body of the scope;
    /// [`ParameterError::SectionBranches`]; [`ParameterError::TooFewSections`]; [`ParameterError::SectionNotConnected`];
    /// [`ParameterError::NotPlanarFace`]; [`ParameterError::SectionsOpenAndClosed`];
    /// [`ParameterError::StartNotOnSection`]; [`ParameterError::ConnectionNotOnSection`];
    /// [`ParameterError::GuideNotCurve`]; [`ParameterError::GuidesBranch`]; [`ParameterError::PointWithGuides`];
    /// [`ParameterError::PointBesideOpenSections`]; [`FeatureError::Sketch`] if no profile can be formed or an entity of a
    /// connection or a guide gives no valid curve; [`FeatureError::Operation`] with every
    /// [`LoftError`], which a valid feature can cause; those of the operation of a solid.
    ///
    /// # Cost
    /// The profiles of the sketches, per section a sheet of O(segments), the loft (O(pieces × sections) objects), then
    /// the booleans as for the extrusion.
    pub fn regenerate(&self, ctx: &mut Regeneration<'_>) -> Result<(), FeatureError> {
        if let ProfileResult::Thin { .. } = self.result {
            return Err(FeatureError::Parameter(ParameterError::ThinLoft));
        }
        let sections = self.sections(ctx)?;
        let targets = self.result.resolve_scope(ctx, self.first_scope())?;
        let start = self.resolve_start(ctx, &sections)?;
        let connections = self.resolve_connections(ctx, &sections)?;
        let guides = self.resolve_guides(ctx)?;
        let ends = self.resolve_points(ctx, &guides, &sections)?;
        let sheet_guides: Vec<SheetGuide> = guides.iter().map(|g| g.sheet.clone()).collect();
        let mut placed = Placed::of(ctx, &sections);
        let world = ctx.state().world();
        let start = self.alignment(start.map(|(section, corner)| placed.corner(world, section, corner)));
        let connections = placed.connections(world, &connections);
        let (first, last) = sections.cap_regions();
        let creator = ctx.creator().clone();
        let body = ctx.created(Token::Body, Vec::new());
        let guide_names: Vec<&[Name]> = guides.iter().map(|g| g.names.as_slice()).collect();
        let surface = matches!(self.result, ProfileResult::Surface);
        let edge_names: Vec<EdgeNames> = sections.list.iter().map(|s| s.kind.edge_names()).collect();
        let name = |world: &World, cell: LoftCell<'_>| {
            cell_name(&creator, (first, last), &guide_names, surface, &edge_names, world, cell)
        };
        let lofted = ctx.operation(OperationKind::Loft, |world| match &self.result {
            ProfileResult::Solid(_) => world
                .loft(
                    &placed.sheets(),
                    ends,
                    start,
                    &connections,
                    &sheet_guides,
                    self.influence,
                    body,
                    name,
                )
                .map(|solid| vec![solid]),
            ProfileResult::Surface => world.loft_surface(
                &mut placed.profiles,
                ends,
                start,
                &connections,
                &sheet_guides,
                self.influence,
                body,
                name,
            ),
            ProfileResult::Thin { .. } => panic!("a thin loft fails before it lofts"),
        });
        let bodies = match lofted {
            Ok(bodies) => bodies,
            Err(error) => {
                let failure = loft_failure(&sections, &guides, error);
                placed.remove(ctx);
                return Err(failure);
            }
        };
        for &body in &bodies {
            ctx.merge_swept(body);
        }
        let operation = match &self.result {
            ProfileResult::Solid(operation) => operation,
            ProfileResult::Surface => {
                placed.remove(ctx);
                return Ok(());
            }
            ProfileResult::Thin { .. } => panic!("a thin loft fails before it lofts"),
        };
        let solid = bodies[0];
        let marker = marker(ctx, solid, first);
        placed.remove(ctx);
        let tool = Tool {
            body: solid,
            marker,
            regions: sections.regions(),
        };
        operation.apply(ctx, &targets, &[tool])
    }

    /// The connectors of the loft and the outlines of its sections in `ctx`, the state before the feature, so that an
    /// application can draw them and let the user drag them: the side edges of the contours as the loft would match
    /// the sections now ([`OperationsWorld::loft_rails`]), each point on the contour of its section as an entity or an
    /// edge and a fraction of its range ([`OutlinePoint`]); the contour of each section sampled at the chord `chord`
    /// and the angle `angle` ([`GeometricAlgorithmsCurve::sample`]). Steps 1 and 3 to 7 of [`LoftFeature::regenerate`], then the matching
    /// alone; the sheets and curves of the sections are removed again, the state of `ctx` is the caller's to drop. A
    /// side edge along a guide is no connector: the guide holds it, and dragging it would move nothing. The side edges
    /// through the ends of open sections are fixed connectors ([`LoftConnector::fixed`]).
    ///
    /// # Errors
    /// Those of steps 1 and 3 to 6 of [`LoftFeature::regenerate`]; [`FeatureError::Operation`] with the
    /// [`LoftError`] of the matching. A loft that fails after the matching (e.g. a side face that folds) still has its
    /// connectors.
    ///
    /// # Cost
    /// The profiles and sheets of the sections, the matching of the loft without the splits, and O(samples) for the
    /// outlines.
    pub fn connectors(
        &self,
        ctx: &mut Regeneration<'_>,
        chord: f64,
        angle: f64,
    ) -> Result<LoftConnectors, FeatureError> {
        let sections = self.sections(ctx)?;
        let start = self.resolve_start(ctx, &sections)?;
        let connections = self.resolve_connections(ctx, &sections)?;
        let guides = self.resolve_guides(ctx)?;
        let ends = self.resolve_points(ctx, &guides, &sections)?;
        let sheet_guides: Vec<SheetGuide> = guides.iter().map(|g| g.sheet.clone()).collect();
        let placed = Placed::of(ctx, &sections);
        let world = ctx.state().world();
        let start = self.alignment(start.map(|(section, corner)| placed.corner(world, section, corner)));
        let connections = placed.connections(world, &connections);
        let rails = match world.loft_rails(&placed.profiles, ends, start, &connections, &sheet_guides) {
            Ok(rails) => rails,
            Err(error) => {
                let failure = loft_failure(&sections, &guides, error);
                placed.remove(ctx);
                return Err(failure);
            }
        };
        let world = ctx.state().world();
        let connectors = rails
            .iter()
            .filter(|rail| rail.guide.is_none())
            .map(|rail| connector(world, &placed, &sections, rail))
            .collect();
        let outlines = sections
            .list
            .iter()
            .map(|s| outline(&s.contour, chord, angle))
            .collect();
        placed.remove(ctx);
        Ok(LoftConnectors {
            outlines,
            closed: sections.closed,
            connectors,
        })
    }

    /// The index of the first reference of the scope in the order of [`LoftFeature::references`].
    pub(crate) fn first_scope(&self) -> usize {
        self.first_point() + self.points.chosen().filter(|p| p.reference().is_some()).count()
    }

    /// The index of the first reference of the points in the order of [`LoftFeature::references`].
    fn first_point(&self) -> usize {
        self.first_guide() + self.guides.len()
    }

    /// The points the loft begins or ends in (step 6 of [`LoftFeature::regenerate`]) at their places, with their
    /// tolerances: of a vertex its own, of a point of a sketch and of the origin the linear resolution.
    ///
    /// # Errors
    /// [`FeatureError::Reference`] for a point; [`ParameterError::PointWithGuides`] for points beside `guides`;
    /// [`ParameterError::PointBesideOpenSections`] for points beside open `sections`.
    ///
    /// # Cost
    /// The resolution of every point.
    fn resolve_points(
        &self,
        ctx: &mut Regeneration<'_>,
        guides: &[ResolvedGuide],
        sections: &Sections,
    ) -> Result<LoftEnds, FeatureError> {
        if self.points.count() == 0 {
            return Ok(LoftEnds::NONE);
        }
        if !guides.is_empty() {
            return Err(FeatureError::Parameter(ParameterError::PointWithGuides));
        }
        if !sections.closed {
            return Err(FeatureError::Parameter(ParameterError::PointBesideOpenSections));
        }
        let mut index = self.first_point();
        let mut place = |ctx: &mut Regeneration<'_>, choice: &PointChoice| -> Result<LoftPoint, FeatureError> {
            let input = ctx.input();
            let mut tol = None;
            let point = choice.chosen(input, |_| {
                let resolution = ctx.resolve_among(index, &PointChoice::KINDS, Need::One)?;
                if let [Located::Vertex(v)] = resolution.hits[..] {
                    tol = input.world().vertex(v).tol();
                }
                Ok(resolution)
            })?;
            index += usize::from(choice.reference().is_some());
            Ok(LoftPoint { point, tol })
        };
        let start = self.points.first.as_ref().map(|c| place(ctx, c)).transpose()?;
        let end = self.points.last.as_ref().map(|c| place(ctx, c)).transpose()?;
        Ok(LoftEnds { start, end })
    }

    /// Whether guide `g`, an edge that no longer exists, was taken whole by a blend one of whose edges is another guide.
    ///
    /// A blend that stops short of an end of its edge leaves a piece of the edge there, and a guide along both is
    /// chosen as the piece and the edge of the blend. Where the blend later reaches that end, the piece is gone and the
    /// edge of the blend goes on in its place: the chain is whole without the piece. The other guide has to resolve on
    /// its own, and the loft checks that every chain meets every section.
    fn is_taken_by_a_blend(&self, g: usize) -> bool {
        self.guides[g].kind() == EntityKind::Edge
            && self
                .guides
                .iter()
                .any(|other| other.name().borders_blend_of(self.guides[g].name()))
    }

    /// The index of the first reference of the guides in the order of [`LoftFeature::references`].
    fn first_guide(&self) -> usize {
        self.profile.len()
            + usize::from(self.start.is_some())
            + self.connections.iter().map(|c| c.points.len()).sum::<usize>()
    }

    /// The guides (step 6 of [`LoftFeature::regenerate`]): the chosen curves joined into chains, entities of a sketch at
    /// the points they share and put into space where their sketch lies ([`crate::SketchPlace::path_in_space`]: by its
    /// frame, or as their images on the Faces of a Surface Sketch), edges of the state at their vertices; each chain one
    /// guide, in the order of its first reference.
    ///
    /// # Errors
    /// [`FeatureError::Reference`] for a guide that does not resolve, but not for an edge a blend has taken whole beside
    /// a chosen edge of that blend; [`ParameterError::GuideNotCurve`] for a point of a sketch; [`FeatureError::Sketch`] with [`SketchError::LeavesFaces`] for an entity of a Surface Sketch whose image
    /// leaves its Faces;
    /// [`ParameterError::GuidesBranch`] for three or more curves at one point; [`FeatureError::Sketch`] if an entity
    /// gives no valid curve.
    ///
    /// # Cost
    /// Per guide the resolution of its reference; per sketch and for the edges the chains, O(c log c) for c curves, and
    /// a curve transformed per entity.
    fn resolve_guides(&self, ctx: &mut Regeneration<'_>) -> Result<Vec<ResolvedGuide>, FeatureError> {
        let first = self.first_guide();
        let mut entities: BTreeMap<u32, Vec<(EntityId, usize)>> = BTreeMap::new();
        let mut edges: Vec<(EdgeId, usize)> = Vec::new();
        let mut curves: Vec<(u32, usize)> = Vec::new();
        for g in 0..self.guides.len() {
            let resolution = match ctx.resolve_among(first + g, &Self::GUIDE_KINDS, Need::One) {
                Err(FeatureError::Reference(_, ReferenceError::Lost)) if self.is_taken_by_a_blend(g) => {
                    ctx.warn(FeatureWarning::GuideEdgeTaken {
                        edge: self.guides[g].name().clone(),
                    });
                    continue;
                }
                resolution => resolution?,
            };
            match resolution.hits[..] {
                [Located::Curve(c)] => {
                    if !curves.iter().any(|&(other, _)| other == c) {
                        curves.push((c, g));
                    }
                }
                [Located::SketchEntity(sketch, entity)] => {
                    let entry = &ctx.input().sketch_at(sketch).sketch;
                    if entry.entity_curve(entity).map_err(FeatureError::Sketch)?.is_none() {
                        return Err(FeatureError::Parameter(ParameterError::GuideNotCurve {
                            guide: entry.entity(entity).name.clone(),
                        }));
                    }
                    entities.entry(sketch).or_default().push((entity, g));
                }
                [Located::Edge(edge)] => {
                    if !edges.iter().any(|&(e, _)| e == edge) {
                        edges.push((edge, g));
                    }
                }
                _ => panic!("a reference of a guide resolves with Need::One to one object of its kinds"),
            }
        }
        let names =
            |references: &[usize]| -> Vec<Name> { references.iter().map(|&g| self.guides[g].name().clone()).collect() };
        let mut guides: Vec<(usize, ResolvedGuide)> = Vec::new();
        for (&sketch, chosen) in &entities {
            let place = ctx.input().sketch_at(sketch).place();
            let entry = &ctx.input().sketch_at(sketch).sketch;
            let reference_of = |entity: &Name| {
                chosen
                    .iter()
                    .find(|&&(e, _)| &entry.entity(e).name == entity)
                    .map(|&(_, g)| g)
                    .expect("an entity of a path is one of those chosen")
            };
            let ids: Vec<EntityId> = chosen.iter().map(|&(e, _)| e).collect();
            let paths = entry.paths(&ids).map_err(|error| match error {
                SketchError::NotAChain(at) => {
                    let references: Vec<usize> = at.iter().map(reference_of).collect();
                    FeatureError::Parameter(ParameterError::GuidesBranch(names(&references)))
                }
                other => FeatureError::Sketch(other),
            })?;
            for path in paths {
                let references: Vec<usize> = path.entities.iter().map(reference_of).collect();
                let sheet = SheetGuide {
                    chain: place.path_in_space(&path, entry)?.chain,
                    tol: LINEAR_RESOLUTION,
                };
                guides.push(first_of(&references, sheet, names(&references)));
            }
        }
        if !edges.is_empty() {
            let ids: Vec<EdgeId> = edges.iter().map(|&(e, _)| e).collect();
            let chains = ctx.state().world().edge_chains(&ids).map_err(|branch| {
                let references: Vec<usize> = branch.items.iter().map(|&i| edges[i].1).collect();
                FeatureError::Parameter(ParameterError::GuidesBranch(names(&references)))
            })?;
            for chain in chains {
                let references: Vec<usize> = chain
                    .edges
                    .iter()
                    .map(|e| {
                        edges
                            .iter()
                            .find(|(edge, _)| edge == e)
                            .map(|&(_, g)| g)
                            .expect("an edge of a chain is one of those chosen")
                    })
                    .collect();
                let sheet = SheetGuide {
                    chain: chain.chain,
                    tol: chain.tol,
                };
                guides.push(first_of(&references, sheet, names(&references)));
            }
        }
        for &(c, g) in &curves {
            let entry = ctx.input().curve_at(c);
            let tol = largest_tolerance((0..entry.point_names().len()).map(|k| entry.tolerance(k)));
            let sheet = SheetGuide {
                chain: entry.chain().clone(),
                tol,
            };
            guides.push(first_of(&[g], sheet, names(&[g])));
        }
        guides.sort_by_key(|&(first, _)| first);
        Ok(guides.into_iter().map(|(_, guide)| guide).collect())
    }

    /// The sections (steps 1 and 3 of [`LoftFeature::regenerate`]): per Face hit, per profile or chain of the sketches
    /// hit and per chain of the edges hit one section, in the order of their first references, each with its contour in
    /// space.
    ///
    /// # Errors
    /// [`FeatureError::Reference`] for a reference of the profile; [`ParameterError::SectionBranches`];
    /// [`ParameterError::TooFewSections`]; [`ParameterError::SectionNotConnected`];
    /// [`ParameterError::NotPlanarFace`]; [`ParameterError::SectionsOpenAndClosed`];
    /// [`FeatureError::Sketch`] if no profile or chain can be formed.
    ///
    /// # Cost
    /// The resolution of the profile, the profiles of the sketches and the chains of the edges.
    fn sections(&self, ctx: &mut Regeneration<'_>) -> Result<Sections, FeatureError> {
        let mut kinds = self.result.section_kinds().to_vec();
        kinds.push(EntityKind::Face);
        let chosen = resolve_profiles(ctx, 0..self.profile.len(), &kinds, OnFaces::Refused)?;
        let names = |references: &[usize]| -> Vec<Name> {
            references.iter().map(|&r| self.profile[r].name().clone()).collect()
        };
        let ids: Vec<EdgeId> = chosen.edges.iter().map(|&(e, _)| e).collect();
        let chains = ctx.state().world().edge_chains(&ids).map_err(|branch| {
            let references: Vec<usize> = branch.items.iter().map(|&i| chosen.edges[i].1).collect();
            FeatureError::Parameter(ParameterError::SectionBranches(names(&references)))
        })?;
        let mut of_sketches: Vec<(usize, Section)> = Vec::new();
        for group in &chosen.sketches {
            of_sketches.extend(sketch_sections(group)?);
        }
        let count = of_sketches.len() + chains.len() + chosen.faces.len();
        if count + self.points.count() < MIN_SECTIONS || count == 0 {
            return Err(FeatureError::Parameter(ParameterError::TooFewSections));
        }
        let mut list: Vec<(usize, Section)> = Vec::with_capacity(count);
        for (face, first) in chosen.faces {
            list.push((first, Section::on_face(ctx.state().world(), face)?));
        }
        list.extend(of_sketches);
        for chain in chains {
            let reference_of = |edge: &EdgeId| {
                chosen
                    .edges
                    .iter()
                    .find(|(e, _)| e == edge)
                    .map(|&(_, r)| r)
                    .expect("an edge of a chain is one of those chosen")
            };
            let first = chain.edges.iter().map(reference_of).min().expect("a chain has an edge");
            let edges = chain
                .edges
                .iter()
                .zip(chain.chain.pieces())
                .map(|(&edge, piece)| (edge, piece.reversed));
            let contour = edge_contour(ctx.state().world(), edges, chain.chain.is_closed());
            let name = self.profile[first].name().clone();
            list.push((
                first,
                Section {
                    kind: SectionKind::Edges { chain },
                    contour,
                    name,
                },
            ));
        }
        list.sort_by_key(|&(first, _)| first);
        let list: Vec<Section> = list.into_iter().map(|(_, section)| section).collect();
        let closed = list[0].closed();
        if list.iter().any(|s| s.closed() != closed) {
            return Err(FeatureError::Parameter(ParameterError::SectionsOpenAndClosed));
        }
        Ok(Sections { list, closed })
    }

    /// Where the points of the connections lie (step 5 of [`LoftFeature::regenerate`]): per connection, per section,
    /// the index of the piece of its contour and the parameter on its curve, in the range of the piece.
    ///
    /// # Errors
    /// [`FeatureError::Reference`] for an entity or an edge; [`ParameterError::ConnectionNotOnSection`].
    ///
    /// # Cost
    /// Per point the resolution of its entity or edge and O(pieces of the contour) comparisons.
    fn resolve_connections(
        &self,
        ctx: &mut Regeneration<'_>,
        sections: &Sections,
    ) -> Result<Vec<Vec<(usize, f64)>>, FeatureError> {
        let mut index = self.profile.len() + usize::from(self.start.is_some());
        let mut resolved = Vec::with_capacity(self.connections.len());
        for (c, connection) in self.connections.iter().enumerate() {
            let not_on_section = || {
                FeatureError::Parameter(ParameterError::ConnectionNotOnSection {
                    connection: u32::try_from(c).expect("a loft has fewer than 2³² connections"),
                })
            };
            if connection.points.len() != sections.list.len() {
                return Err(not_on_section());
            }
            let mut points = Vec::with_capacity(sections.list.len());
            for (k, point) in connection.points.iter().enumerate() {
                let kinds = [EntityKind::SketchEntity, EntityKind::Edge];
                let resolution = ctx.resolve_among(index, &kinds, Need::One)?;
                index += 1;
                let section = &sections.list[k];
                let on = match resolution.hits[..] {
                    [Located::SketchEntity(sketch, entity)] => {
                        if section.kind.sketch() != Some(sketch) {
                            return Err(not_on_section());
                        }
                        PieceOn::Entity(ctx.input().sketch_at(sketch).sketch.entity(entity).name.clone())
                    }
                    [Located::Edge(edge)] => PieceOn::Edge(edge),
                    _ => panic!("a reference to an entity or an edge resolves with Need::One to one of them"),
                };
                points.push(section.contour.place(&on, point.at).ok_or_else(not_on_section)?);
            }
            resolved.push(points);
        }
        Ok(resolved)
    }

    /// Where the matching begins (step 4 of [`LoftFeature::regenerate`]): the index of the section and of the corner
    /// of its contour at the start; none without a start, and for open sections, which begin at their ends whatever
    /// the start, which must be a corner of one all the same.
    ///
    /// # Errors
    /// [`FeatureError::Reference`] for the start; [`ParameterError::StartNotOnSection`].
    ///
    /// # Cost
    /// The resolution of the start and O(corners of the contour) comparisons.
    fn resolve_start(
        &self,
        ctx: &mut Regeneration<'_>,
        sections: &Sections,
    ) -> Result<Option<(usize, usize)>, FeatureError> {
        if self.start.is_none() {
            return Ok(None);
        }
        let kinds = [EntityKind::SketchPoint, EntityKind::Vertex];
        let resolution = ctx.resolve_among(self.profile.len(), &kinds, Need::One)?;
        let not_on_section = || FeatureError::Parameter(ParameterError::StartNotOnSection);
        let (section, corner) = match resolution.hits[..] {
            [Located::SketchPoint(sketch, point)] => {
                let entry = &ctx.input().sketch_at(sketch).sketch;
                let position = entry.frame().to_world().apply_point(entry.point(point).position);
                // The corners of a loop lie further apart than the minimum size, so at most one lies at the point,
                // within the accuracy to which sketches are solved.
                let corner_of = |s: &Section| {
                    let corners = &s.contour.corners;
                    corners.iter().position(|&c| c.coincides(position, LINEAR_RESOLUTION))
                };
                sections
                    .list
                    .iter()
                    .enumerate()
                    .filter(|(_, s)| s.kind.sketch() == Some(sketch))
                    .find_map(|(k, s)| corner_of(s).map(|corner| (k, corner)))
                    .ok_or_else(not_on_section)?
            }
            [Located::Vertex(vertex)] => {
                let world = ctx.state().world();
                sections
                    .list
                    .iter()
                    .enumerate()
                    .find_map(|(k, s)| s.corner_at(world, vertex).map(|corner| (k, corner)))
                    .ok_or_else(not_on_section)?
            }
            _ => panic!("a reference to a point of a sketch or a vertex resolves with Need::One to one of them"),
        };
        Ok(sections.closed.then_some((section, corner)))
    }
}

/// The sections of a loft as the feature reads them (steps 1 and 3 of [`LoftFeature::regenerate`]).
///
/// Invariant: at least one section, at least two with the points at the ends; all closed or all open (`closed`).
/// Established by [`LoftFeature::sections`].
struct Sections {
    /// The sections in the order of the loft.
    list: Vec<Section>,
    /// The contours of the sections are loops.
    closed: bool,
}

impl Sections {
    /// The regions of the first and of the last section, after which the caps of a solid are named; none for
    /// sections of curves or edges, which have no caps.
    fn cap_regions(&self) -> (&[Name], &[Name]) {
        (
            self.list[0].kind.regions(),
            self.list[self.list.len() - 1].kind.regions(),
        )
    }

    /// The regions of all sections, sorted, each once: what the tool of a solid stands for.
    fn regions(&self) -> Vec<Name> {
        let mut regions: Vec<Name> = self
            .list
            .iter()
            .flat_map(|s| s.kind.regions().iter().cloned())
            .collect();
        regions.sort();
        regions.dedup();
        regions
    }
}

/// A section of a loft as the feature reads it: what it is and its contour in space.
///
/// Invariant: `contour` is the contour of `kind`. Established by [`LoftFeature::sections`].
struct Section {
    /// What the section is.
    kind: SectionKind,
    /// Its contour, which start, connections and connectors address.
    contour: Contour,
    /// The name by which a failure refers to the section: of its Face or of its Sketch, of its first chosen curve where
    /// the Sketch gives several sections, of the first reference that chose one of its Edges.
    name: Name,
}

impl Section {
    /// The complete planar Face as a section, with only its outside Loop exposed to connectors.
    /// A slit or a repeated Vertex would give the cap a branched boundary.
    fn on_face(world: &World, id: FaceId) -> Result<Self, FeatureError> {
        let face = world.face(id);
        let name = face.name().clone();
        if !matches!(face.surface(), pm_geometry::Surface::Plane(_)) {
            return Err(FeatureError::Parameter(ParameterError::NotPlanarFace { face: name }));
        }
        if !face.has_simple_boundary() {
            return Err(FeatureError::Parameter(ParameterError::SectionBranches(vec![name])));
        }
        let outer = face.outer_loop().expect("a bounded planar Face has an outer Loop");
        let edges = face
            .loop_at(outer)
            .lanes()
            .map(|lane| (lane.edge().id(), lane.direction() == Direction::Against));
        let contour = edge_contour(world, edges, true);
        Ok(Self {
            kind: SectionKind::Face {
                id,
                name: name.clone(),
                outer,
            },
            contour,
            name,
        })
    }

    /// The index of the corner at the Vertex of a model Edge, in contour order.
    fn corner_at(&self, world: &World, vertex: VertexId) -> Option<usize> {
        self.contour.pieces.iter().position(|piece| {
            let Some(edge) = piece.edge else {
                return false;
            };
            let edge = world.edge(edge);
            let start = if piece.reversed { edge.end() } else { edge.start() };
            start.is_some_and(|v| v.id() == vertex)
        })
    }

    /// Whether the contour of the section is a loop.
    fn closed(&self) -> bool {
        match &self.kind {
            SectionKind::Profile { .. } | SectionKind::Face { .. } => true,
            SectionKind::Chain { chain, .. } => chain.ends.is_none(),
            SectionKind::Edges { chain } => chain.chain.is_closed(),
        }
    }
}

/// What a section of a loft is: a Face, the profile of the regions of a sketch, or one chain of the chosen curves, of
/// one sketch joined at the points they share or of edges joined at their vertices.
enum SectionKind {
    /// A planar Face of the model, including its holes.
    Face {
        /// The Face in the input World.
        id: FaceId,
        /// The name of the Face, also the source of a cap.
        name: Name,
        /// The index of the outside Loop to which a connector refers.
        outer: usize,
    },
    /// The profile of the regions chosen in a sketch, or a closed chain of curves of a planar one as a profile of that
    /// one loop without regions, which runs counterclockwise as the loop of the region it bounds.
    Profile {
        /// The index of the sketch in the state.
        sketch: u32,
        /// The sketch the profile is formed in ([`ProfileNames::entry`]).
        entry: Arc<SketchEntry>,
        /// The profile.
        profile: SketchProfile,
    },
    /// A chain of curves chosen in a sketch: an open one, or a closed one of a spatial sketch, which bounds no area of
    /// a plane of the sketch.
    Chain {
        /// The index of the sketch in the state.
        sketch: u32,
        /// The sketch the chain is formed in ([`ProfileNames::entry`]).
        entry: Arc<SketchEntry>,
        /// The chain.
        chain: SketchContour,
        /// The plane the loft reads the chain over comes from its curves, not from the sketch: of a chain of a spatial
        /// sketch, and of one of several chains of a planar sketch.
        plane_of_curves: bool,
    },
    /// A chain of chosen edges of the state, open or closed, in a plane or not.
    Edges {
        /// The chain.
        chain: EdgeChain,
    },
}

impl SectionKind {
    /// The index of the sketch of the section in the state; none for a section of edges.
    fn sketch(&self) -> Option<u32> {
        match self {
            SectionKind::Profile { sketch, .. } | SectionKind::Chain { sketch, .. } => Some(*sketch),
            SectionKind::Edges { .. } | SectionKind::Face { .. } => None,
        }
    }

    /// What the names of the edges of the section are: of the pieces of entities of a sketch, or of edges.
    fn edge_names(&self) -> EdgeNames {
        match self {
            SectionKind::Profile { .. } | SectionKind::Chain { .. } => EdgeNames::Entities,
            SectionKind::Edges { .. } | SectionKind::Face { .. } => EdgeNames::Edges,
        }
    }

    /// The source Face or Sketch regions of the section, empty for chains.
    fn regions(&self) -> &[Name] {
        match self {
            SectionKind::Profile { profile, .. } => &profile.sources,
            SectionKind::Face { name, .. } => std::slice::from_ref(name),
            SectionKind::Chain { .. } | SectionKind::Edges { .. } => &[],
        }
    }
}

/// The contour of a section of a loft in space, which start, connections and connectors address: the outer loop of
/// the profile of a sketch, its open chain, or the chain of edges.
///
/// Invariant: `corners[i]` is the point at the start of `pieces[i]`, and of an open contour the last corner its end;
/// `corners` is empty exactly for a loop of one piece on a closed curve. Established by [`sketch_contour`] and
/// [`edge_contour`].
struct Contour {
    /// The pieces in the direction of the contour.
    pieces: Vec<ContourPiece>,
    /// The points where the pieces begin, and the end of an open contour.
    corners: Vec<Vec3>,
}

impl Contour {
    /// The piece of the contour on the entity or the edge `on` whose range along it holds the parameter at the
    /// fraction `at` of the range of that entity or edge ([`Range::at_fraction`]), within the parameter resolution; on
    /// a closed curve the parameter moved by whole periods into the range of the piece first. A piece several entities
    /// share is a piece of each, whichever is its own: on another entity the point at that parameter is taken onto
    /// the piece's own curve. Its index and the parameter in its range; the first such piece where the point lies at
    /// the end of one and the start of the next.
    ///
    /// # Cost
    /// O(pieces); a projection onto the piece's curve where `on` is another entity of it.
    fn place(&self, on: &PieceOn, at: f64) -> Option<(usize, f64)> {
        self.pieces.iter().enumerate().find_map(|(i, piece)| {
            let own = match on {
                PieceOn::Entity(entity) => piece.edge.is_none() && piece.name == *entity,
                PieceOn::Edge(edge) => piece.edge == Some(*edge),
            };
            if own {
                let t = piece.within_period(piece.whole.at_fraction(at));
                return match Range::new(piece.t0, piece.t1).holds(t) {
                    Placement::Within => Some((i, t)),
                    Placement::Before | Placement::Beyond => None,
                };
            }
            let PieceOn::Entity(entity) = on else {
                return None;
            };
            piece
                .others
                .iter()
                .filter(|other| other.name == *entity)
                .find_map(|other| {
                    let t = other.within_period(other.whole.at_fraction(at));
                    match Range::new(other.t0, other.t1).holds(t) {
                        Placement::Within => Some((i, piece.curve.project(other.curve.eval(t), piece.t0, piece.t1).0)),
                        Placement::Before | Placement::Beyond => None,
                    }
                })
        })
    }
}

/// What a point of a connection lies on: an entity of the sketch of its section by its name, or an edge of the state.
enum PieceOn {
    /// The entity of this name.
    Entity(Name),
    /// The edge.
    Edge(EdgeId),
}

/// A piece of the contour of a section of a loft ([`Contour`]): part of a curve of an entity of a sketch, or an edge,
/// in space; a piece of a stretch several entities share also part of each other one.
///
/// Invariant: t0 < t1 within `whole`, moved by whole periods on a closed curve; `curve` is the curve of the entity
/// carried into space, which keeps its parameters, or that of the edge; `others` hold the same of the other entities
/// lying on the piece, none for an edge. Established by [`sketch_contour`] and [`edge_contour`].
///
/// # Cost
/// Its curve, ranges and name; without an allocation where the piece lies on one entity, otherwise one allocation for
/// the pieces of the others and per other a copy of its curve.
struct ContourPiece {
    /// The edge of the state it is; none for a piece of an entity.
    edge: Option<EdgeId>,
    /// The name of its entity or edge, by which connectors name a new place on it.
    name: Name,
    /// The curve in space.
    curve: Curve,
    /// The start of the range of the piece on the curve.
    t0: f64,
    /// The end of the range of the piece on the curve.
    t1: f64,
    /// The contour runs through the curve from t1 to t0.
    reversed: bool,
    /// The range of the curve of the entity or of the edge, over which a point on it is named by a fraction.
    whole: Range,
    /// The curve is closed and `whole` its period: a circle, a ring edge.
    closed: bool,
    /// The pieces of the other entities lying on it, by which a stored place on any of them is found
    /// ([`Contour::place`]); their own `others` empty.
    others: Vec<ContourPiece>,
}

impl ContourPiece {
    /// The parameter `t` of the curve, on a closed curve moved by whole periods into the period from the start of the
    /// piece.
    fn within_period(&self, t: f64) -> f64 {
        match self.closed {
            true => representative_from(t, self.t0, self.whole.hi() - self.whole.lo()),
            false => t,
        }
    }
}

/// The sections of the regions or curves `group` of one sketch hit by the profile (step 3 of
/// [`LoftFeature::regenerate`]), each with the index of its first reference:
///
/// | Chosen in the sketch | Sections |
/// |---|---|
/// | regions that form one profile | that profile |
/// | regions that form several profiles, which lie in one plane | none, a failure |
/// | regions of several planes of a spatial sketch | a group per plane ([`resolve_profiles`]), each as above |
/// | regions and curves | none, a failure |
/// | curves of a planar sketch | per chain one, in the order of their first references: a closed chain as the profile of that one loop, an open one as its curves, on the plane of the sketch where it is the only chain, otherwise with the plane read from its curves |
/// | curves of a spatial sketch | per chain one, in the same order, as its curves, with the plane read from them |
///
/// Curves join at the points they share alone; two that cross elsewhere are two chains.
///
/// # Errors
/// [`ParameterError::SectionNotConnected`] for more than one profile, or regions and curves; [`FeatureError::Sketch`]
/// if no profile or chain can be formed.
///
/// # Cost
/// The profile or the chains of the sketch, and O(chosen curves²) name comparisons to order the chains.
fn sketch_sections(group: &ProfileNames) -> Result<Vec<(usize, Section)>, FeatureError> {
    let entry = &group.entry;
    let sketch = group.sketch;
    let not_connected = || {
        FeatureError::Parameter(ParameterError::SectionNotConnected {
            sketch: entry.name.clone(),
        })
    };
    let section = |kind: SectionKind, name: Name| -> Result<Section, FeatureError> {
        let contour = sketch_contour(&kind)?;
        Ok(Section { kind, contour, name })
    };
    if !group.regions.is_empty() {
        if !group.entities.is_empty() {
            return Err(not_connected());
        }
        let mut found = entry.sketch.profiles(&group.regions).map_err(FeatureError::Sketch)?;
        if found.len() != 1 {
            return Err(not_connected());
        }
        let profile = found.remove(0);
        let kind = SectionKind::Profile {
            sketch,
            entry: Arc::clone(entry),
            profile,
        };
        return Ok(vec![(group.first, section(kind, entry.name.clone())?)]);
    }
    let mut chains: Vec<(usize, SketchContour)> = entry
        .sketch
        .contours(&[], &group.entities)
        .map_err(FeatureError::Sketch)?
        .into_iter()
        .map(|chain| {
            let first = group.curves.iter().position(|curve| chain.sources.contains(curve));
            (first.expect("a chain consists of chosen curves"), chain)
        })
        .collect();
    chains.sort_by_key(|&(first, _)| first);
    let several = chains.len() > 1;
    let spatial = entry.sketch.space() == SketchSpace::Spatial;
    chains
        .into_iter()
        .map(|(first, chain)| {
            let name = if several { &group.curves[first] } else { &entry.name };
            let kind = if chain.ends.is_none() && !spatial {
                SectionKind::Profile {
                    sketch,
                    entry: Arc::clone(entry),
                    profile: SketchProfile {
                        loops: vec![SketchLoop {
                            segments: chain.segments,
                            corners: chain.corners,
                        }],
                        sources: Vec::new(),
                    },
                }
            } else {
                SectionKind::Chain {
                    sketch,
                    entry: Arc::clone(entry),
                    chain,
                    plane_of_curves: spatial || several,
                }
            };
            Ok((group.curve_references[first], section(kind, name.clone())?))
        })
        .collect()
}

/// The contour of the section `kind` of a sketch in space: the segments of the outer loop of its profile or of its
/// chain, carried from the sketch by its frame, each with the range of the curve of its entity (or of its stroke of a
/// text).
///
/// # Preconditions
/// `kind` is a section of a sketch.
///
/// # Errors
/// [`FeatureError::Sketch`] if an entity gives no valid curve, which an entity of a profile always gives.
///
/// # Cost
/// O(segments), a curve transformed per segment.
fn sketch_contour(kind: &SectionKind) -> Result<Contour, FeatureError> {
    let (entry, segments, corners) = match kind {
        SectionKind::Profile { entry, profile, .. } => (entry, &profile.loops[0].segments, &profile.loops[0].corners),
        SectionKind::Chain { entry, chain, .. } => (entry, &chain.segments, &chain.corners),
        SectionKind::Edges { .. } | SectionKind::Face { .. } => {
            panic!("the contour of a sketch is asked for a section of a sketch")
        }
    };
    let entry = &entry.sketch;
    let to_world = entry.frame().to_world();
    // The piece of the entity `piece.entity` over its range, carried into space; the curve that of `own` where given,
    // the segment's own curve, otherwise that of the entity.
    let piece_of = |piece: EntityPiece, own: Option<&Curve>| -> Result<ContourPiece, FeatureError> {
        let named = entry.named_curve(&piece.entity).map_err(FeatureError::Sketch)?;
        let named = named.expect("a segment of a profile lies on curves of its sketch: entities or strokes of a text");
        Ok(ContourPiece {
            edge: None,
            name: piece.entity,
            curve: own.unwrap_or(&named.curve).transformed(&to_world),
            t0: piece.t0,
            t1: piece.t1,
            reversed: piece.reversed,
            whole: Range::new(named.t0, named.t1),
            closed: named.closed,
            others: Vec::new(),
        })
    };
    let pieces = segments
        .iter()
        .map(|s| {
            let mut pieces = s.pieces();
            let own = pieces.next().expect("a segment is a piece of its own entity");
            Ok(ContourPiece {
                others: pieces
                    .map(|other| piece_of(other, None))
                    .collect::<Result<_, FeatureError>>()?,
                ..piece_of(own, Some(&s.curve))?
            })
        })
        .collect::<Result<_, FeatureError>>()?;
    let corners = corners.iter().map(|&c| to_world.apply_point(c)).collect();
    Ok(Contour { pieces, corners })
}

/// The contour of the given Edges and reversal flags in traversal order. Each piece carries the Edge name and range.
/// Corners lie at piece starts and the end of an open chain. A ring Edge has none.
///
/// # Cost
/// O(edges), a clone of every curve.
fn edge_contour(world: &World, edges: impl Iterator<Item = (EdgeId, bool)>, closed: bool) -> Contour {
    let pieces: Vec<ContourPiece> = edges
        .map(|(edge, reversed)| {
            let e = world.edge(edge);
            ContourPiece {
                edge: Some(edge),
                name: e.name().expect("the edges of the state are named").clone(),
                curve: e.curve().clone(),
                t0: e.t0(),
                t1: e.t1(),
                reversed,
                whole: Range::new(e.t0(), e.t1()),
                closed: e.is_ring(),
                others: Vec::new(),
            }
        })
        .collect();
    let mut corners = Vec::new();
    if !matches!(pieces.as_slice(), [piece] if piece.closed) {
        corners.extend(
            pieces
                .iter()
                .map(|piece| piece.curve.eval(if piece.reversed { piece.t1 } else { piece.t0 })),
        );
        if !closed {
            let last = pieces.last().expect("a chain has a piece");
            corners.push(last.curve.eval(if last.reversed { last.t0 } else { last.t1 }));
        }
    }
    Contour { pieces, corners }
}

/// The sections of a loft in the world (step 7 of [`LoftFeature::regenerate`]): intermediate objects the feature
/// removes after the loft ([`Placed::remove`]).
///
/// Invariant: one entry per section; a sheet has a lane per piece of the contour of its section in order, each from
/// the corner at its start, and a profile of curves an edge per piece in order, until a loft splits them. Established
/// by [`Placed::of`].
struct Placed {
    /// One temporary profile for each section, in selection order.
    profiles: Vec<LoftProfile>,
    /// Index of the outside Loop of each sheet, zero for profiles of curves.
    outer: Vec<usize>,
}

impl Placed {
    /// Copies each planar Face into its own sheet. Places Sketch profiles in their planes and the curves
    /// of a chain of a sketch as a profile of curves, on that plane or with a plane the loft reads from them, the copies of a chain of edges as a profile
    /// of curves whose plane the loft reads from them ([`OperationsWorld::edge_profile`]).
    ///
    /// # Cost
    /// Per section O(pieces) objects.
    fn of(ctx: &mut Regeneration<'_>, sections: &Sections) -> Placed {
        let mut placed = Vec::with_capacity(sections.list.len());
        for section in &sections.list {
            placed.push(match &section.kind {
                SectionKind::Face { id, .. } => {
                    let body = ctx.created(Token::Body, Vec::new());
                    LoftProfile::Sheet(
                        ctx.operation(OperationKind::PlanarSheet, |world| world.copy_face_sheet(*id, body)),
                    )
                }
                SectionKind::Profile { entry, profile, .. } => {
                    let frame = *entry.sketch.frame();
                    LoftProfile::Sheet(profile_sheet(ctx, profile, &frame.to_world(), Plane::new(frame)))
                }
                SectionKind::Chain {
                    entry,
                    chain,
                    plane_of_curves,
                    ..
                } => {
                    let frame = *entry.sketch.frame();
                    let contours = profile_contours(std::slice::from_ref(chain), &frame.to_world());
                    let profile = ctx
                        .operation(OperationKind::CurveProfile, |world| {
                            world.curve_profile(Plane::new(frame), &contours)
                        })
                        .unwrap_or_else(|e| impossible(OperationError::Profile(e)));
                    LoftProfile::Curves(if *plane_of_curves { profile.of_curves() } else { profile })
                }
                SectionKind::Edges { chain } => {
                    LoftProfile::Curves(ctx.operation(OperationKind::CurveProfile, |world| {
                        world.edge_profile(std::slice::from_ref(chain), &Transform::IDENTITY)
                    }))
                }
            });
        }
        let outer = sections
            .list
            .iter()
            .map(|section| match section.kind {
                SectionKind::Face { outer, .. } => outer,
                _ => 0,
            })
            .collect();
        Placed {
            profiles: placed,
            outer,
        }
    }

    /// The sheets of the sections of a solid.
    ///
    /// # Preconditions
    /// Each section of a solid supplies a sheet, from a Face or Sketch regions.
    fn sheets(&self) -> Vec<BodyId> {
        self.profiles
            .iter()
            .map(|section| match section {
                LoftProfile::Sheet(body) => *body,
                LoftProfile::Curves(_) => panic!("the sections of a solid loft are sheets of regions"),
            })
            .collect()
    }

    /// The vertex of section `section` at corner `corner` of its contour, where the matching of loops begins.
    ///
    /// # Preconditions
    /// The section is closed and its contour has a corner at index `corner`.
    fn corner(&self, world: &World, section: usize, corner: usize) -> VertexId {
        let vertex = match &self.profiles[section] {
            LoftProfile::Sheet(sheet) => {
                let face = world.body(*sheet).faces().next().expect("a planar sheet has one face");
                face.loop_at(self.outer[section])
                    .lanes()
                    .nth(corner)
                    .and_then(|lane| lane.start_vertex())
                    .map(|vertex| vertex.id())
            }
            LoftProfile::Curves(profile) => profile.step_start(world, 0, corner),
        };
        vertex.expect("the contour of a section has a vertex at every corner")
    }

    /// The edges of the contour of section `section`, in the order of its pieces: each with the curve and the range
    /// of its piece.
    fn edges<'a>(&'a self, world: &'a World, section: usize) -> Box<dyn Iterator<Item = EdgeId> + 'a> {
        match &self.profiles[section] {
            LoftProfile::Sheet(sheet) => {
                let face = world.body(*sheet).faces().next().expect("a planar sheet has one face");
                Box::new(face.loop_at(self.outer[section]).lanes().map(|lane| lane.edge().id()))
            }
            LoftProfile::Curves(profile) => Box::new(profile.edges()),
        }
    }

    /// The connections on the sections: per connection, per section, the point on the edge of the piece where
    /// [`LoftFeature::resolve_connections`] found it, at its parameter, which the edge shares with its piece.
    ///
    /// # Cost
    /// O(points · pieces) for the edges.
    fn connections(&self, world: &World, connections: &[Vec<(usize, f64)>]) -> Vec<SheetConnection> {
        connections
            .iter()
            .map(|points| SheetConnection {
                points: points
                    .iter()
                    .enumerate()
                    .map(|(k, &(piece, t))| SectionPoint {
                        edge: self
                            .edges(world, k)
                            .nth(piece)
                            .expect("the contour of a section has an edge per piece"),
                        t,
                    })
                    .collect(),
            })
            .collect()
    }

    /// Removes the sections from the world.
    fn remove(self, ctx: &mut Regeneration<'_>) {
        for section in self.profiles {
            match section {
                LoftProfile::Sheet(sheet) => ctx.state_mut().world_mut().remove_body(sheet),
                LoftProfile::Curves(profile) => {
                    ctx.operation(OperationKind::CurveProfile, |world| world.remove_curve_profile(profile));
                }
            }
        }
    }
}

/// The connector of the side edge `rail`: per section its point on the contour, from the edge of the section it lies
/// on (the edge of a piece of the contour, [`Placed::edges`]) and its parameter there, on a closed curve moved by
/// whole periods into the range of the piece.
///
/// # Preconditions
/// `rail` has a point per section on an edge of its contour.
///
/// # Cost
/// O(sections · pieces).
fn connector(world: &World, placed: &Placed, sections: &Sections, rail: &LoftRail) -> LoftConnector {
    let points = rail
        .points
        .iter()
        .enumerate()
        .map(|(k, p)| {
            let at = placed
                .edges(world, k)
                .position(|edge| edge == p.edge)
                .expect("a side edge runs through an edge of the contour of each section");
            let piece = &sections.list[k].contour.pieces[at];
            OutlinePoint {
                entity: piece.name.clone(),
                at: piece.whole.fraction_of(piece.within_period(p.t)),
                position: world.edge(p.edge).curve().eval(p.t),
            }
        })
        .collect();
    LoftConnector {
        points,
        connection: rail.connection,
        fixed: rail.fixed,
        anchor: rail.anchor,
    }
}

/// The contour `contour` of a section as a polyline: per piece, in the direction of the contour, the samples of its
/// curve at the chord `chord` and the angle `angle` from its start to its end, each with its entity or edge and the
/// fraction of its range; the end of one piece and the start of the next at one corner, so that the fraction can be
/// interpolated up to the corner on either side, and around a loop the end of the last piece the start of the first.
///
/// # Cost
/// O(samples).
fn outline(contour: &Contour, chord: f64, angle: f64) -> Vec<OutlinePoint> {
    let mut points = Vec::new();
    for piece in &contour.pieces {
        let mut samples = piece.curve.sample(piece.t0, piece.t1, chord, Some(angle));
        if piece.reversed {
            samples.reverse();
        }
        points.extend(samples.into_iter().map(|t| OutlinePoint {
            entity: piece.name.clone(),
            at: piece.whole.fraction_of(t),
            position: piece.curve.eval(t),
        }));
    }
    points
}

/// The name of a cell of the loft of the feature `feature` whose first section has the regions `first` and whose last
/// has the regions `last`, along guides whose pieces have the names `guides`:
///
/// | Cell | Name |
/// |---|---|
/// | side face | `Side(entities)` after the entities or edges of its edges, one per section (the edges of the sections carry the names of their entities or of the edges they copy, also the pieces of a split edge) and, where the joints of its guides cut it into parts, the pieces of the guides its part follows, as a sweep names a side face after the segment of its path; where the edge of a section of a sketch lies on a stretch several entities share, one such name per choice of one entity per section, merged ([`Creator::created_for_each`]) |
/// | cap of a solid | `Start(regions)`, `End(regions)` after the regions of its section |
/// | copy of an edge of the first or the last section of a surface (`surface`) | `StartEdge(entity)`, `EndEdge(entity)`, merged per entity as the side face: the boundary of the sheet, where a solid has its caps |
/// | side edge through vertices that all carry a name, the ends of open sections | `SideEdge(points)` after the points of the sketches or the vertices there, one per section, and the pieces of the guides as for the side face beside it: the boundary of the sheet beside the contours |
/// | every other edge and every vertex, the apex of a point among them | implicit |
///
/// `edges` says per section what the names of its edges are.
fn cell_name(
    creator: &Creator,
    (first, last): (&[Name], &[Name]),
    guides: &[&[Name]],
    surface: bool,
    edges: &[EdgeNames],
    world: &World,
    cell: LoftCell<'_>,
) -> Option<Name> {
    let created = |role, sources| Some(creator.created(role, sources));
    // The sources the edge `edge` of the section `section` gives a cell: each entity it lies on, or the edge.
    let sources = |section: usize, edge: EdgeId| {
        let name = world.edge(edge).name();
        edges[section].sources(name.expect("the edges of a section carry the names of their entities"))
    };
    let followed = |pieces: &[(u32, u32)]| -> Vec<Name> {
        let name = |&(guide, piece): &(u32, u32)| guides[guide as usize][piece as usize].clone();
        pieces.iter().map(name).collect()
    };
    match cell {
        LoftCell::Side(of_sections, pieces) => {
            let guided = followed(pieces);
            let places: Vec<&[Name]> = of_sections
                .iter()
                .enumerate()
                .map(|(k, &e)| sources(k, e))
                .chain(guided.iter().map(std::slice::from_ref))
                .collect();
            Some(creator.created_for_each(Token::Side, Name::one_of_each(&places)))
        }
        LoftCell::Cap(_, SweepEnd::Start) => created(Token::Start, first.to_vec()),
        LoftCell::Cap(_, SweepEnd::End) => created(Token::End, last.to_vec()),
        LoftCell::EdgeCopy(edge, SweepEnd::Start) if surface => {
            Some(creator.created_for_each(Token::StartEdge, Name::one_of_each(&[sources(0, edge)])))
        }
        LoftCell::EdgeCopy(edge, SweepEnd::End) if surface => {
            let last = edges.len() - 1;
            Some(creator.created_for_each(Token::EndEdge, Name::one_of_each(&[sources(last, edge)])))
        }
        LoftCell::Rail(vertices, _, pieces) => {
            let points: Option<Vec<Name>> = vertices.iter().map(|&v| world.vertex(v).name().cloned()).collect();
            let mut sources = points?;
            sources.extend(followed(pieces));
            created(Token::SideEdge, sources)
        }
        LoftCell::JointVertex(..)
        | LoftCell::Joint(..)
        | LoftCell::EdgeCopy(..)
        | LoftCell::VertexCopy(..)
        | LoftCell::Apex(_) => None,
    }
}

/// The failure of the feature from the failed loft through the sections `sections` along the guides `guides`: a
/// section by its name ([`Section::name`]), a cap by that of its section, a guide by
/// the names its curves are referred to by in the order of its chain (after the section it misses or meets out of the
/// order), a corner of a
/// guide by the names of the two curves that meet there, a matched piece and a crossing by nothing. Where the failure
/// has a place, the position marks it: connections that cross where they share a point or where the first is out of
/// order, a corner of a guide at its joint, a section where a guide meets it out of the order or where the side leaves
/// it to the other side, a guide where the loft turns back along it, and a side face where it folds.
fn loft_failure(sections: &Sections, guides: &[ResolvedGuide], error: LoftError) -> FeatureError {
    let section = |k: u32| sections.list[k as usize].name.clone();
    let last = u32::try_from(sections.list.len() - 1).expect("a loft has fewer than 2³² sections");
    let guide = |g: u32| guides[g as usize].names.clone();
    let (objects, position) = match error {
        LoftError::SectionAlongLoft(k)
        | LoftError::LoopCountMismatch(k)
        | LoftError::HolesAmbiguous(k)
        | LoftError::TooShort(k)
        | LoftError::PieceTooShort(k)
        | LoftError::EndsAmbiguous(k)
        | LoftError::SectionFolds(k) => (vec![section(k)], None),
        LoftError::ConnectionsCross { section: k, at } => (vec![section(k)], Some(at)),
        LoftError::GuideMissesSection { guide: g, section: k }
        | LoftError::GuideMeetsSectionTwice { guide: g, section: k } => {
            (std::iter::once(section(k)).chain(guide(g)).collect(), None)
        }
        LoftError::GuideReverses {
            guide: g,
            section: k,
            at,
        } => (std::iter::once(section(k)).chain(guide(g)).collect(), Some(at)),
        LoftError::GuideTurnsBack { guide: g, at } => (guide(g), Some(at)),
        LoftError::GuideCorner { guide: g, joint } => {
            let names = guide(g);
            let (n, j) = (names.len(), joint as usize);
            let at = guides[g as usize].sheet.chain.pieces()[j].start();
            (vec![names[(j + n - 1) % n].clone(), names[j].clone()], Some(at))
        }
        LoftError::Reverses {
            end: SweepEnd::Start,
            at,
        } => (vec![section(0)], Some(at)),
        LoftError::Reverses { end: SweepEnd::End, at } => (vec![section(last)], Some(at)),
        LoftError::PointTooNear(SweepEnd::Start) | LoftError::HolesToPoint(SweepEnd::Start) => (vec![section(0)], None),
        LoftError::PointTooNear(SweepEnd::End) | LoftError::HolesToPoint(SweepEnd::End) => (vec![section(last)], None),
        LoftError::Folds { at, .. } => (Vec::new(), Some(at)),
        LoftError::NotConverged(_) | LoftError::CrossesItself => (Vec::new(), None),
    };
    FeatureError::Operation(OperationFailure {
        operation: OperationKind::Loft,
        error: OperationError::Loft(Box::new(error)),
        objects,
        position,
    })
}

/// A guide of the loft as resolved (step 6 of [`LoftFeature::regenerate`]): its chain in space, and per piece of the
/// chain the name of the reference that chose its entity or edge, by which a failure names it.
///
/// Invariant: one name per piece of the chain, in its order. Established by [`LoftFeature::resolve_guides`].
struct ResolvedGuide {
    /// The guide as the loft takes it.
    sheet: SheetGuide,
    /// Per piece the name of its reference.
    names: Vec<Name>,
}

/// The guide `sheet` with the names `names` of its pieces, keyed by the first of the places `references` of their
/// references among the guides of the feature, which orders the guides.
fn first_of(references: &[usize], sheet: SheetGuide, names: Vec<Name>) -> (usize, ResolvedGuide) {
    let first = references.iter().copied().min().expect("a chain has a piece");
    (first, ResolvedGuide { sheet, names })
}
