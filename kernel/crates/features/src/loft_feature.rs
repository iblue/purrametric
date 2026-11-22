//! The loft feature: the profiles of planar sketches, one section per sketch, lofted through the sections in the order
//! they were chosen. As a solid, the regions of the sections give one tool body, which becomes a body of its own or is
//! united with, subtracted from or intersected with the bodies of a scope ([`crate::ToolOperation`]); as a surface,
//! the contours of the sections give sheets ([`ProfileResult`]). With connections the user sets to match points of the
//! sections, the connectors an application shows to let the user set them ([`LoftFeature::connectors`]), guides,
//! curves of sketches or edges of bodies the side of the loft follows, and points it begins or ends in, before its
//! first section and after its last ([`LoftPoints`]).

use std::collections::BTreeMap;

use pm_geometric_algorithms::prelude::*;
use pm_geometry::{CurveEval, Plane, representative_from};
use pm_naming::{EntityKind, Name, Reference, Token};
use pm_numerics::{LINEAR_RESOLUTION, Placement, Range, Transform, Vec3};
use pm_operations::prelude::*;
use pm_operations::{
    CurveProfile, LoftCell, LoftEnds, LoftError, LoftPoint, LoftRail, SectionPoint, SheetConnection, SheetGuide,
    SweepEnd,
};
use pm_sketch::{EntityCurve, EntityId, SketchContour, SketchError, SketchLoop, SketchProfile, SketchSegment};
use pm_topology::{BodyId, EdgeId, VertexId, World};

use crate::copies::Creator;
use crate::error::{FeatureError, OperationError, OperationFailure, OperationKind, ParameterError};
use crate::feature::FeatureHeader;
use crate::plane_choice::PointChoice;
use crate::reference::{Located, Need};
use crate::regeneration::{Regeneration, impossible};
use crate::tool::{ProfileResult, Tool, marker, profile_contours, profile_sheet, resolve_profiles};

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

/// A point on the profile of a section of a loft: on the entity `entity` of the sketch of the section, at the fraction
/// `at` of the parameter range of its curve ([`EntityCurve::parameter_at`]): 0 at its start, 1 at its end, on a circle
/// once around from where its curve begins (beyond 1 the same points once more).
#[derive(Clone, Debug, PartialEq)]
pub struct ProfilePoint {
    /// The entity, resolved with [`Need::One`].
    pub entity: Reference,
    /// The fraction of the range of its curve.
    pub at: f64,
}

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

/// A place on the outer loop of the profile of a section of a loft, for an application: the entity and the fraction of
/// its range as a connection names it ([`ProfilePoint`]), and the point in space.
#[derive(Clone, Debug, PartialEq)]
pub struct OutlinePoint {
    /// The name of the entity.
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

/// The profiles of planar sketches lofted through their sections, one section per sketch.
///
/// A section is what the profile holds of one sketch: its regions, which form one profile with its holes, or for a
/// surface its curves, which form one chain. All chains are closed, each read as the loop of the region it bounds, or
/// all are open, and the loft runs from their ends to their ends. The sections follow the order in which the profile
/// first names their sketches.
///
/// A loft may begin or end in a point ([`LoftPoints`]): the side of the loft runs from every piece of the section
/// beside it into the point, as from a section whose curve has shrunk to it.
///
/// The start only says where the matching of the sections begins; without it the matching begins at the
/// lexicographically smallest corner. Connections ([`LoftConnection`]) join chosen points of the sections; without
/// them the rules of the matching decide, and with them the start has no effect. A guide is a chain of the chosen
/// curves, entities of a sketch or edges, joined where they share a point of their sketch or a vertex; the side of the
/// loft runs along it, and it connects the points where it meets the sections as a connection does. Entities of
/// different sketches, or entities and edges, are not joined into one guide where they only coincide in space.
///
/// Invariant: at least one reference of the profile. Established by [`LoftFeature::new`]. That they lie in two
/// sketches at least, or one beside a point, is checked when the feature regenerates
/// ([`ParameterError::TooFewSections`]), so that a feature the user is still choosing for fails there and not where it
/// is built.
#[derive(Clone, Debug, PartialEq)]
pub struct LoftFeature {
    header: FeatureHeader,
    profile: Vec<Reference>,
    start: Option<Reference>,
    connections: Vec<LoftConnection>,
    guides: Vec<Reference>,
    points: LoftPoints,
    result: ProfileResult,
}

impl LoftFeature {
    /// A loft named `name` (e.g. Loft 1), not suppressed, through the profile `profile`, grouped by sketch into
    /// sections in the order the sketches are first hit, its matching begun at `start` or run through `connections`.
    ///
    /// # Parameters
    /// - `name`: the name of the feature.
    /// - `profile`: the references to the regions and, for a surface, to the curves of the sections, in the order the
    ///   user chose them ([`ProfileResult`]).
    /// - `start`: a reference to a point of a sketch of a section at a corner of the outer loop of its profile, where
    ///   the matching of the sections begins; empty for the default of the loft.
    /// - `connections`: the points of the sections the loft connects by side edges ([`LoftConnection`]); empty for
    ///   none.
    /// - `guides`: the references to the curves of the guides, each an entity of a sketch or an edge, those that share a
    ///   point of their sketch or a vertex one guide; empty for none.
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
            points,
            result,
        }
    }

    /// The name and whether the feature is suppressed.
    pub fn header(&self) -> &FeatureHeader {
        &self.header
    }

    /// The header, to suppress the feature or bring it back.
    pub(crate) fn header_mut(&mut self) -> &mut FeatureHeader {
        &mut self.header
    }

    /// The references of the profile, each resolved with [`Need::Many`], in the order the user chose them: to
    /// regions, and for a surface also to curves, entities of a sketch.
    pub fn profile(&self) -> &[Reference] {
        &self.profile
    }

    /// The reference to the point where the matching begins, resolved with [`Need::One`]; empty for the default.
    pub fn start(&self) -> Option<&Reference> {
        self.start.as_ref()
    }

    /// The connections, each point's entity resolved with [`Need::One`].
    pub fn connections(&self) -> &[LoftConnection] {
        &self.connections
    }

    /// The references to the curves of the guides, each resolved with [`Need::One`] to an entity of a sketch or an edge;
    /// those that share a point of their sketch or a vertex form one guide.
    pub fn guides(&self) -> &[Reference] {
        &self.guides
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

    /// The references in this order: the profile, the start if there is one, the entities of the points of the
    /// connections (connection by connection, section by section), the guides, the points the loft begins and ends in
    /// that are no origin, then the scope of a solid.
    pub fn references(&self) -> Vec<&Reference> {
        self.profile
            .iter()
            .chain(&self.start)
            .chain(self.connections.iter().flat_map(|c| c.points.iter().map(|p| &p.entity)))
            .chain(&self.guides)
            .chain(self.points.chosen().filter_map(PointChoice::reference))
            .chain(self.result.scope())
            .collect()
    }

    /// Replaces reference number `index` in the order of [`LoftFeature::references`], when it is refreshed.
    ///
    /// # Preconditions
    /// `index` is below the number of references.
    pub fn set_reference(&mut self, index: usize, reference: Reference) {
        let references: Vec<&mut Reference> = self
            .profile
            .iter_mut()
            .chain(&mut self.start)
            .chain(
                self.connections
                    .iter_mut()
                    .flat_map(|c| c.points.iter_mut().map(|p| &mut p.entity)),
            )
            .chain(&mut self.guides)
            .chain(
                self.points
                    .first
                    .iter_mut()
                    .chain(&mut self.points.last)
                    .filter_map(PointChoice::reference_mut),
            )
            .chain(self.result.scope_mut())
            .collect();
        *references
            .into_iter()
            .nth(index)
            .expect("the index of a reference is below their number") = reference;
    }

    /// Regenerates the loft:
    ///
    /// 1. **Sections:** every reference of the profile resolved with [`Need::Many`] to regions or, for a surface, to
    ///    regions or curves; the hits grouped by sketch, in the order the sketches are first hit. Each sketch is a
    ///    section, and the order of the sections is the order of the choice. Fewer than two sections with the points
    ///    ([`LoftPoints`]): [`ParameterError::TooFewSections`].
    /// 2. **Scope** of a solid: as for the extrusion ([`crate::ToolOperation`]).
    /// 3. **Profiles:** per section the profile of its regions ([`pm_sketch::Sketch::profiles`]), or for a surface
    ///    without regions there the chain of its curves ([`pm_sketch::Sketch::contours`]): a closed chain as a profile
    ///    of that one loop, which runs counterclockwise as the loop of the region it bounds, an open one as it is.
    ///    More than one profile or chain, or regions and curves in one section:
    ///    [`ParameterError::SectionNotConnected`]; open chains beside closed sections:
    ///    [`ParameterError::SectionsOpenAndClosed`]. What start, connections and connectors address of a section is
    ///    its contour: the outer loop of its profile, or its open chain.
    /// 4. **Start:** the point of a sketch resolved with [`Need::One`]; it must belong to the sketch of a section and
    ///    lie at a corner of the outer loop of its profile, within the linear resolution, the accuracy to which
    ///    sketches are solved, otherwise [`ParameterError::StartNotOnSection`]. Its corner becomes a vertex of the
    ///    sheet of the section, where the matching begins.
    /// 5. **Connections:** every point resolved with [`Need::One`] to an entity of the sketch of its section (point k
    ///    to section k); the parameter of its curve at its fraction ([`EntityCurve::parameter_at`]; on a circle moved
    ///    by whole periods) must lie on a segment of that entity in the outer loop of the profile, within the parameter
    ///    resolution; a connection with another number of points than sections, or a point elsewhere:
    ///    [`ParameterError::ConnectionNotOnSection`]. The point becomes the parameter on the edge of the sheet of that
    ///    segment, which carries its curve.
    /// 6. **Guides:** every reference of a guide resolved with [`Need::One`] to an entity of a sketch or to an edge of
    ///    the state; a point of a sketch as a guide: [`ParameterError::GuideNotCurve`]. The entities of each sketch
    ///    joined into chains at the points they share ([`pm_sketch::Sketch::paths`]) and carried into space by the
    ///    frame of their sketch, of the tolerance of the linear resolution, the accuracy to which sketches are solved;
    ///    the edges joined into chains at their vertices ([`World::edge_chains`]), of the tolerance of their edges; three
    ///    or more at one point: [`ParameterError::GuidesBranch`]. Each chain is one guide ([`SheetGuide`]), the guides
    ///    in the order of their first reference. **Points:** every point the loft begins or ends in at its place
    ///    ([`PointChoice`], the reference resolved with [`Need::One`]), with the tolerance of a vertex or the linear
    ///    resolution of a point of a sketch or the origin ([`LoftEnds`]). Points beside guides:
    ///    [`ParameterError::PointWithGuides`]; beside open chains: [`ParameterError::PointBesideOpenSections`].
    /// 7. **Sheets:** per section a planar sheet of its profile in the plane of its sketch.
    /// 8. **Loft** through the sheets, the connections and the guides: a solid ([`OperationsWorld::loft`]), or for a
    ///    surface the side faces alone ([`OperationsWorld::loft_sheets`]), a sheet for the outer contours and one per
    ///    chain of holes, each a new body. The faces are named `Side(entities)` after the entities of the pieces the
    ///    side face runs through, one per section (a source set: a circle split into four arcs against a square gives
    ///    four faces `Side(circle, line)`, told apart by their lines), the caps of a solid `Start(regions of the first
    ///    section)` and `End(regions of the last section)`; the edges of a surface at the first and the last section
    ///    `StartEdge(entity)` and `EndEdge(entity)`; the other edges and the vertices stay implicit. An end with a point
    ///    has no cap and no copies: the side edges end in its apex. A failure names a section by its sketch and a cap
    ///    by the sketch of its section, a point by the sketch of the section beside it.
    /// 9. **Tool:** side faces on one surface merged ([`Regeneration::merge_swept`]), e.g. the pieces of a cone between
    ///    two circles; the sheets of the sections removed.
    /// 10. **Result** of a solid by the operation ([`crate::ToolOperation`]). The tool stands for the regions of all
    ///     sections.
    ///
    /// A matched piece of a failure ([`LoftError::Folds`], [`LoftError::NotConverged`]) is named by its number in the
    /// matching of the loft alone, not by the names of its entities.
    ///
    /// # Errors
    /// [`FeatureError::Reference`] for a reference of the profile (a curve in the profile of a solid is of the wrong
    /// kind), the start, an entity of a connection, a guide or a body of the scope;
    /// [`ParameterError::TooFewSections`]; [`ParameterError::SectionNotConnected`];
    /// [`ParameterError::SectionsOpenAndClosed`];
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
        let (sketches, sections) = self.sections(ctx)?;
        let targets = self.result.resolve_scope(ctx, self.first_scope())?;
        let start = self.resolve_start(ctx, &sketches, &sections)?;
        let connections = self.resolve_connections(ctx, &sketches, &sections)?;
        let guides = self.resolve_guides(ctx)?;
        let ends = self.resolve_points(ctx, &guides, &sections)?;
        let sheet_guides: Vec<SheetGuide> = guides.iter().map(|g| g.sheet.clone()).collect();
        let mut placed = Placed::of(ctx, &sketches, &sections);
        let world = ctx.state().world();
        let start = start.and_then(|(section, corner)| placed.corner(world, section, corner));
        let connections = placed.connections(world, &connections);
        let (first, last) = sections.cap_regions();
        let creator = ctx.creator().clone();
        let body = ctx.created(Token::Body, Vec::new());
        let guide_names: Vec<&[Name]> = guides.iter().map(|g| g.names.as_slice()).collect();
        let surface = matches!(self.result, ProfileResult::Surface);
        let name =
            |world: &World, cell: LoftCell<'_>| cell_name(&creator, (first, last), &guide_names, surface, world, cell);
        let lofted = ctx.operation(OperationKind::Loft, |world| match (&self.result, &mut placed) {
            (ProfileResult::Solid(_), Placed::Sheets(sheets)) => world
                .loft(sheets, ends, start, &connections, &sheet_guides, body, name)
                .map(|solid| vec![solid]),
            (ProfileResult::Surface, Placed::Sheets(sheets)) => {
                world.loft_sheets(sheets, ends, start, &connections, &sheet_guides, body, name)
            }
            (ProfileResult::Surface, Placed::Curves(profiles)) => world
                .loft_curves(profiles, &connections, &sheet_guides, body, name)
                .map(|sheet| vec![sheet]),
            (ProfileResult::Solid(_), Placed::Curves(_)) => {
                unreachable!("the profile of a solid resolves to regions, which form no open section")
            }
        });
        let bodies = match lofted {
            Ok(bodies) => bodies,
            Err(error) => {
                let failure = loft_failure(ctx, &sketches, &guides, error);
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
    /// the sections now ([`OperationsWorld::loft_rails`], for open sections [`OperationsWorld::loft_curve_rails`]),
    /// each point on the contour of its section as an entity and a fraction of its range ([`OutlinePoint`]); the
    /// contour of each section sampled at the chord `chord` and the angle `angle`
    /// ([`GeometricAlgorithmsCurve::sample`]). Steps 1 and 3 to 7 of [`LoftFeature::regenerate`], then the matching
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
        let (sketches, sections) = self.sections(ctx)?;
        let start = self.resolve_start(ctx, &sketches, &sections)?;
        let connections = self.resolve_connections(ctx, &sketches, &sections)?;
        let guides = self.resolve_guides(ctx)?;
        let ends = self.resolve_points(ctx, &guides, &sections)?;
        let sheet_guides: Vec<SheetGuide> = guides.iter().map(|g| g.sheet.clone()).collect();
        let placed = Placed::of(ctx, &sketches, &sections);
        let world = ctx.state().world();
        let start = start.and_then(|(section, corner)| placed.corner(world, section, corner));
        let connections = placed.connections(world, &connections);
        let rails = match &placed {
            Placed::Sheets(sheets) => world.loft_rails(sheets, ends, start, &connections, &sheet_guides),
            Placed::Curves(profiles) => world.loft_curve_rails(profiles, &connections, &sheet_guides),
        };
        let rails = match rails {
            Ok(rails) => rails,
            Err(error) => {
                let failure = loft_failure(ctx, &sketches, &guides, error);
                placed.remove(ctx);
                return Err(failure);
            }
        };
        let curves: Vec<Vec<EntityCurve>> = (0..sketches.len())
            .map(|k| contour_curves(ctx, sketches[k], sections.contour(k).0))
            .collect::<Result<_, _>>()?;
        let places: Vec<Transform> = sketches
            .iter()
            .map(|&sketch| ctx.input().sketch_at(sketch).sketch.frame().to_world())
            .collect();
        let world = ctx.state().world();
        let connectors = rails
            .iter()
            .filter(|rail| rail.guide.is_none())
            .map(|rail| connector(world, &placed, &sections, &curves, rail))
            .collect();
        let outlines = (0..sketches.len())
            .map(|k| outline(sections.contour(k).0, &curves[k], &places[k], chord, angle))
            .collect();
        placed.remove(ctx);
        Ok(LoftConnectors {
            outlines,
            closed: matches!(sections, LoftSections::Closed(_)),
            connectors,
        })
    }

    /// The index of the first reference of the scope in the order of [`LoftFeature::references`].
    fn first_scope(&self) -> usize {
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
        sections: &LoftSections,
    ) -> Result<LoftEnds, FeatureError> {
        if self.points.count() == 0 {
            return Ok(LoftEnds::NONE);
        }
        if !guides.is_empty() {
            return Err(FeatureError::Parameter(ParameterError::PointWithGuides));
        }
        if matches!(sections, LoftSections::Open(_)) {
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

    /// The index of the first reference of the guides in the order of [`LoftFeature::references`].
    fn first_guide(&self) -> usize {
        self.profile.len()
            + usize::from(self.start.is_some())
            + self.connections.iter().map(|c| c.points.len()).sum::<usize>()
    }

    /// The guides (step 6 of [`LoftFeature::regenerate`]): the chosen curves joined into chains, entities of a sketch at
    /// the points they share and carried into space by the frame of their sketch, edges of the state at their vertices;
    /// each chain one guide, in the order of its first reference.
    ///
    /// # Errors
    /// [`FeatureError::Reference`] for a guide; [`ParameterError::GuideNotCurve`] for a point of a sketch;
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
        for g in 0..self.guides.len() {
            let kinds = [EntityKind::SketchEntity, EntityKind::Edge];
            let resolution = ctx.resolve_among(first + g, &kinds, Need::One)?;
            match resolution.hits[..] {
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
                _ => panic!("a reference to an entity or an edge resolves with Need::One to one of them"),
            }
        }
        let names =
            |references: &[usize]| -> Vec<Name> { references.iter().map(|&g| self.guides[g].name().clone()).collect() };
        let mut guides: Vec<(usize, ResolvedGuide)> = Vec::new();
        for (&sketch, chosen) in &entities {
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
            let to_world = entry.frame().to_world();
            for path in paths {
                let references: Vec<usize> = path.entities.iter().map(reference_of).collect();
                let sheet = SheetGuide {
                    chain: path.chain.transformed(&to_world),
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
        guides.sort_by_key(|&(first, _)| first);
        Ok(guides.into_iter().map(|(_, guide)| guide).collect())
    }

    /// The sections (steps 1 and 3 of [`LoftFeature::regenerate`]): per section the index of its sketch, and what the
    /// sections are, profiles or open chains.
    ///
    /// # Errors
    /// [`FeatureError::Reference`] for a reference of the profile; [`ParameterError::TooFewSections`];
    /// [`ParameterError::SectionNotConnected`]; [`ParameterError::SectionsOpenAndClosed`]; [`FeatureError::Sketch`] if
    /// no profile or chain can be formed.
    ///
    /// # Cost
    /// The resolution of the profile and the profiles of the sketches.
    fn sections(&self, ctx: &mut Regeneration<'_>) -> Result<(Vec<u32>, LoftSections), FeatureError> {
        let chosen = resolve_profiles(ctx, 0..self.profile.len(), &self.result)?;
        if chosen.is_empty() || chosen.len() + self.points.count() < MIN_SECTIONS {
            return Err(FeatureError::Parameter(ParameterError::TooFewSections));
        }
        let (mut profiles, mut chains) = (Vec::new(), Vec::new());
        for section in &chosen {
            let entry = ctx.input().sketch_at(section.sketch);
            let not_connected = || {
                FeatureError::Parameter(ParameterError::SectionNotConnected {
                    sketch: entry.name.clone(),
                })
            };
            if !section.regions.is_empty() && !section.entities.is_empty() {
                return Err(not_connected());
            }
            if section.entities.is_empty() {
                let mut found = entry.sketch.profiles(&section.regions).map_err(FeatureError::Sketch)?;
                if found.len() != 1 {
                    return Err(not_connected());
                }
                profiles.push(found.remove(0));
                continue;
            }
            let mut found = entry
                .sketch
                .contours(&[], &section.entities)
                .map_err(FeatureError::Sketch)?;
            if found.len() != 1 {
                return Err(not_connected());
            }
            let chain = found.remove(0);
            if chain.ends.is_some() {
                chains.push(chain);
            } else {
                profiles.push(SketchProfile {
                    loops: vec![SketchLoop {
                        segments: chain.segments,
                        corners: chain.corners,
                    }],
                    regions: Vec::new(),
                });
            }
        }
        let sketches = chosen.iter().map(|section| section.sketch).collect();
        match (profiles.is_empty(), chains.is_empty()) {
            (false, true) => Ok((sketches, LoftSections::Closed(profiles))),
            (true, false) => Ok((sketches, LoftSections::Open(chains))),
            (false, false) => Err(FeatureError::Parameter(ParameterError::SectionsOpenAndClosed)),
            (true, true) => unreachable!("a loft has at least one section that is a profile or a chain"),
        }
    }

    /// Where the points of the connections lie (step 5 of [`LoftFeature::regenerate`]): per connection, per section,
    /// the index of the segment of its contour and the parameter on its curve, in the range of the segment.
    ///
    /// # Errors
    /// [`FeatureError::Reference`] for an entity; [`ParameterError::ConnectionNotOnSection`];
    /// [`FeatureError::Sketch`] if an entity gives no valid curve.
    ///
    /// # Cost
    /// Per point the resolution of its entity and O(segments of the contour) comparisons.
    fn resolve_connections(
        &self,
        ctx: &mut Regeneration<'_>,
        sketches: &[u32],
        sections: &LoftSections,
    ) -> Result<Vec<Vec<(usize, f64)>>, FeatureError> {
        let mut index = self.profile.len() + usize::from(self.start.is_some());
        let mut resolved = Vec::with_capacity(self.connections.len());
        for (c, connection) in self.connections.iter().enumerate() {
            let not_on_section = || {
                FeatureError::Parameter(ParameterError::ConnectionNotOnSection {
                    connection: u32::try_from(c).expect("a loft has fewer than 2³² connections"),
                })
            };
            if connection.points.len() != sketches.len() {
                return Err(not_on_section());
            }
            let mut points = Vec::with_capacity(sketches.len());
            for (k, point) in connection.points.iter().enumerate() {
                let resolution = ctx.resolve(index, EntityKind::SketchEntity, Need::One)?;
                index += 1;
                let [Located::SketchEntity(sketch, entity)] = resolution.hits[..] else {
                    panic!("a reference to an entity of a sketch resolves with Need::One to one entity of a sketch");
                };
                if sketch != sketches[k] {
                    return Err(not_on_section());
                }
                let sketch = &ctx.input().sketch_at(sketch).sketch;
                let curve = sketch
                    .entity_curve(entity)
                    .map_err(FeatureError::Sketch)?
                    .ok_or_else(not_on_section)?;
                let name = &sketch.entity(entity).name;
                let place = segment_at(sections.contour(k).0, name, &curve, curve.parameter_at(point.at))
                    .ok_or_else(not_on_section)?;
                points.push(place);
            }
            resolved.push(points);
        }
        Ok(resolved)
    }

    /// Where the matching begins (step 4 of [`LoftFeature::regenerate`]): the index of the section and of the corner
    /// of its contour at the start; none without a start. Open sections begin at their ends whatever the start, which
    /// must be a corner of one all the same.
    ///
    /// # Errors
    /// [`FeatureError::Reference`] for the start; [`ParameterError::StartNotOnSection`].
    ///
    /// # Cost
    /// The resolution of the start and O(corners of the contour) comparisons.
    fn resolve_start(
        &self,
        ctx: &mut Regeneration<'_>,
        sketches: &[u32],
        sections: &LoftSections,
    ) -> Result<Option<(usize, usize)>, FeatureError> {
        if self.start.is_none() {
            return Ok(None);
        }
        let resolution = ctx.resolve(self.profile.len(), EntityKind::SketchPoint, Need::One)?;
        let [Located::SketchPoint(sketch, point)] = resolution.hits[..] else {
            panic!("a reference to a point of a sketch resolves with Need::One to one point of a sketch");
        };
        let not_on_section = || FeatureError::Parameter(ParameterError::StartNotOnSection);
        let section = sketches.iter().position(|&s| s == sketch).ok_or_else(not_on_section)?;
        let position = ctx.input().sketch_at(sketch).sketch.point(point).position;
        // The corners of a loop lie further apart than the minimum size, so at most one lies at the point.
        let corner = sections
            .contour(section)
            .1
            .iter()
            .position(|&c| c.coincides(position, LINEAR_RESOLUTION))
            .ok_or_else(not_on_section)?;
        Ok(Some((section, corner)))
    }
}

/// The sections of a loft as its sketches give them (step 3 of [`LoftFeature::regenerate`]).
///
/// Invariant: at least two sections; a profile of a closed chain of curves has that one loop and no regions; every
/// chain is open. Established by [`LoftFeature::sections`].
enum LoftSections {
    /// Per section its profile: the regions of its sketch, or a closed chain of its curves as their loop.
    Closed(Vec<SketchProfile>),
    /// Per section the open chain of the curves of its sketch.
    Open(Vec<SketchContour>),
}

impl LoftSections {
    /// The contour of section `k`, which start, connections and connectors address: the segments and the corners of
    /// the outer loop of its profile, or of its open chain.
    fn contour(&self, k: usize) -> (&[SketchSegment], &[Vec3]) {
        match self {
            LoftSections::Closed(profiles) => (&profiles[k].loops[0].segments, &profiles[k].loops[0].corners),
            LoftSections::Open(chains) => (&chains[k].segments, &chains[k].corners),
        }
    }

    /// The regions of the first and of the last section, after which the caps of a solid are named; none for
    /// sections of curves, which have no caps.
    fn cap_regions(&self) -> (&[Name], &[Name]) {
        match self {
            LoftSections::Closed(profiles) => (&profiles[0].regions, &profiles[profiles.len() - 1].regions),
            LoftSections::Open(_) => (&[], &[]),
        }
    }

    /// The regions of all sections, sorted, each once: what the tool of a solid stands for.
    fn regions(&self) -> Vec<Name> {
        let mut regions: Vec<Name> = match self {
            LoftSections::Closed(profiles) => profiles.iter().flat_map(|p| p.regions.iter().cloned()).collect(),
            LoftSections::Open(_) => Vec::new(),
        };
        regions.sort();
        regions.dedup();
        regions
    }
}

/// The sections of a loft in the world (step 6 of [`LoftFeature::regenerate`]): intermediate objects the feature
/// removes after the loft ([`Placed::remove`]).
///
/// Invariant: one entry per section; a sheet has a lane per segment of the outer loop of its profile in order, each
/// from the corner at its start, and a profile of curves an edge per segment of its chain in order, until a loft
/// splits them. Established by [`Placed::of`].
enum Placed {
    /// Per section the planar sheet of its profile.
    Sheets(Vec<BodyId>),
    /// Per section the curves of its open chain.
    Curves(Vec<CurveProfile>),
}

impl Placed {
    /// Puts the sections into the world, each in the plane of its sketch: a planar sheet per profile, or the curves
    /// of an open chain as a profile of curves.
    ///
    /// # Cost
    /// Per section O(segments) objects.
    fn of(ctx: &mut Regeneration<'_>, sketches: &[u32], sections: &LoftSections) -> Placed {
        let frame = |ctx: &Regeneration<'_>, k: usize| *ctx.input().sketch_at(sketches[k]).sketch.frame();
        match sections {
            LoftSections::Closed(profiles) => {
                let mut sheets = Vec::with_capacity(profiles.len());
                for (k, profile) in profiles.iter().enumerate() {
                    let frame = frame(ctx, k);
                    sheets.push(profile_sheet(ctx, profile, &frame.to_world(), Plane::new(frame)));
                }
                Placed::Sheets(sheets)
            }
            LoftSections::Open(chains) => {
                let mut curves = Vec::with_capacity(chains.len());
                for (k, chain) in chains.iter().enumerate() {
                    let frame = frame(ctx, k);
                    let contours = profile_contours(std::slice::from_ref(chain), &frame.to_world());
                    let profile = ctx
                        .operation(OperationKind::CurveProfile, |world| {
                            world.curve_profile(Plane::new(frame), &contours)
                        })
                        .unwrap_or_else(|e| impossible(OperationError::Profile(e)));
                    curves.push(profile);
                }
                Placed::Curves(curves)
            }
        }
    }

    /// The vertex of section `section` at corner `corner` of the outer loop of its sheet, where the matching of loops
    /// begins; none for open sections, which begin at their ends.
    ///
    /// # Preconditions
    /// The outer loop has a corner at index `corner`.
    fn corner(&self, world: &World, section: usize, corner: usize) -> Option<VertexId> {
        let Placed::Sheets(sheets) = self else {
            return None;
        };
        let face = world
            .body(sheets[section])
            .faces()
            .next()
            .expect("a planar sheet has one face");
        let vertex = face
            .loop_at(0)
            .lanes()
            .nth(corner)
            .and_then(|lane| lane.start_vertex())
            .map(|vertex| vertex.id());
        Some(vertex.expect("the outer loop of a sheet has a lane from every corner"))
    }

    /// The edges of the contour of section `section`, in the order of its segments: each with the curve and the range
    /// of its segment.
    fn edges<'a>(&'a self, world: &'a World, section: usize) -> Box<dyn Iterator<Item = EdgeId> + 'a> {
        match self {
            Placed::Sheets(sheets) => {
                let face = world
                    .body(sheets[section])
                    .faces()
                    .next()
                    .expect("a planar sheet has one face");
                Box::new(face.loop_at(0).lanes().map(|lane| lane.edge().id()))
            }
            Placed::Curves(profiles) => Box::new(profiles[section].edges()),
        }
    }

    /// The connections on the sections: per connection, per section, the point on the edge of the segment where
    /// [`LoftFeature::resolve_connections`] found it, at its parameter, which the edge shares with its segment.
    ///
    /// # Cost
    /// O(points · segments) for the edges.
    fn connections(&self, world: &World, connections: &[Vec<(usize, f64)>]) -> Vec<SheetConnection> {
        connections
            .iter()
            .map(|points| SheetConnection {
                points: points
                    .iter()
                    .enumerate()
                    .map(|(k, &(segment, t))| SectionPoint {
                        edge: self
                            .edges(world, k)
                            .nth(segment)
                            .expect("the contour of a section has an edge per segment"),
                        t,
                    })
                    .collect(),
            })
            .collect()
    }

    /// Removes the sections from the world.
    fn remove(self, ctx: &mut Regeneration<'_>) {
        match self {
            Placed::Sheets(sheets) => {
                for sheet in sheets {
                    ctx.state_mut().world_mut().remove_body(sheet);
                }
            }
            Placed::Curves(profiles) => {
                for profile in profiles {
                    ctx.operation(OperationKind::CurveProfile, |world| world.remove_curve_profile(profile));
                }
            }
        }
    }
}

/// The segment of `segments` of the entity named `entity` (with the curve `curve`) whose range holds the parameter `t`
/// of that curve, within the parameter resolution; on a closed curve `t` moved by whole periods into the range of the
/// segment first. Its index and the parameter in its range; the first such segment where the point lies at the end of
/// one and the start of the next.
///
/// # Cost
/// O(segments).
fn segment_at(segments: &[SketchSegment], entity: &Name, curve: &EntityCurve, t: f64) -> Option<(usize, f64)> {
    segments.iter().enumerate().find_map(|(i, s)| {
        if s.entity != *entity {
            return None;
        }
        let t = if curve.closed {
            representative_from(t, s.t0, curve.t1 - curve.t0)
        } else {
            t
        };
        match Range::new(s.t0, s.t1).holds(t) {
            Placement::Within => Some((i, t)),
            Placement::Before | Placement::Beyond => None,
        }
    })
}

/// Per segment of the contour `segments` of a section (of the sketch with index `sketch`) the curve of its entity, or
/// of its stroke of a text.
///
/// # Errors
/// [`FeatureError::Sketch`] if an entity gives no valid curve, which an entity of a profile always gives.
///
/// # Cost
/// O(segments).
fn contour_curves(
    ctx: &Regeneration<'_>,
    sketch: u32,
    segments: &[SketchSegment],
) -> Result<Vec<EntityCurve>, FeatureError> {
    let sketch = &ctx.input().sketch_at(sketch).sketch;
    segments
        .iter()
        .map(|s| {
            let curve = sketch.named_curve(&s.entity).map_err(FeatureError::Sketch)?;
            Ok(curve.expect("a segment of a profile lies on a curve of its sketch: an entity or a stroke of a text"))
        })
        .collect()
}

/// The connector of the side edge `rail`: per section its point on the contour, from the edge of the section it lies
/// on (the edge of a segment of the contour, [`Placed::edges`]) and its parameter there, on a closed curve moved by
/// whole periods into the range of the segment.
///
/// # Preconditions
/// `rail` has a point per section on an edge of its contour; `curves` holds per section the curves of the segments of
/// that contour.
///
/// # Cost
/// O(sections · segments).
fn connector(
    world: &World,
    placed: &Placed,
    sections: &LoftSections,
    curves: &[Vec<EntityCurve>],
    rail: &LoftRail,
) -> LoftConnector {
    let points = rail
        .points
        .iter()
        .enumerate()
        .map(|(k, p)| {
            let segment = placed
                .edges(world, k)
                .position(|edge| edge == p.edge)
                .expect("a side edge runs through an edge of the contour of each section");
            let (s, curve) = (&sections.contour(k).0[segment], &curves[k][segment]);
            let t = if curve.closed {
                representative_from(p.t, s.t0, curve.t1 - curve.t0)
            } else {
                p.t
            };
            OutlinePoint {
                entity: s.entity.clone(),
                at: curve.fraction_at(t),
                position: world.edge(p.edge).curve().eval(p.t),
            }
        })
        .collect();
    LoftConnector {
        points,
        connection: rail.connection,
        fixed: rail.fixed,
    }
}

/// The contour `segments` of a section as a polyline in space (carried there by `place`): per segment, in the
/// direction of the contour, the samples of its curve at the chord `chord` and the angle `angle` from its start to its
/// end, each with its entity and the fraction of its range; the end of one segment and the start of the next at one
/// corner, so that the fraction can be interpolated up to the corner on either side, and around a loop the end of the
/// last segment the start of the first.
///
/// # Preconditions
/// `curves` holds the curves of the entities of the segments, in their order.
///
/// # Cost
/// O(samples).
fn outline(
    segments: &[SketchSegment],
    curves: &[EntityCurve],
    place: &Transform,
    chord: f64,
    angle: f64,
) -> Vec<OutlinePoint> {
    let mut points = Vec::new();
    for (s, curve) in segments.iter().zip(curves) {
        let mut samples = s.curve.sample(s.t0, s.t1, chord, Some(angle));
        if s.reversed {
            samples.reverse();
        }
        points.extend(samples.into_iter().map(|t| OutlinePoint {
            entity: s.entity.clone(),
            at: curve.fraction_at(t),
            position: place.apply_point(s.curve.eval(t)),
        }));
    }
    points
}

/// The name of a cell of the loft of the feature `feature` whose first section has the regions `first` and whose last
/// has the regions `last`, along guides whose pieces have the names `guides`:
///
/// | Cell | Name |
/// |---|---|
/// | side face | `Side(entities)` after the entities of its edges, one per section (the edges of the sections carry the names of their entities, also the pieces of a split edge) and, where the joints of its guides cut it into parts, the pieces of the guides its part follows, as a sweep names a side face after the segment of its path |
/// | cap of a solid | `Start(regions)`, `End(regions)` after the regions of its section |
/// | copy of an edge of the first or the last section of a surface (`surface`) | `StartEdge(entity)`, `EndEdge(entity)`: the boundary of the sheet, where a solid has its caps |
/// | side edge through vertices that all carry a name, the ends of open sections | `SideEdge(points)` after the points of the sketches there, one per section, and the pieces of the guides as for the side face beside it: the boundary of the sheet beside the contours |
/// | every other edge and every vertex, the apex of a point among them | implicit |
fn cell_name(
    creator: &Creator,
    (first, last): (&[Name], &[Name]),
    guides: &[&[Name]],
    surface: bool,
    world: &World,
    cell: LoftCell<'_>,
) -> Option<Name> {
    let created = |role, sources| Some(creator.created(role, sources));
    let entity = |edge: EdgeId| {
        let name = world.edge(edge).name();
        name.expect("the edges of a section carry the names of their entities")
            .clone()
    };
    let followed = |pieces: &[(u32, u32)]| -> Vec<Name> {
        let name = |&(guide, piece): &(u32, u32)| guides[guide as usize][piece as usize].clone();
        pieces.iter().map(name).collect()
    };
    match cell {
        LoftCell::Side(edges, pieces) => {
            let mut sources: Vec<Name> = edges.iter().map(|&e| entity(e)).collect();
            sources.extend(followed(pieces));
            created(Token::Side, sources)
        }
        LoftCell::Cap(_, SweepEnd::Start) => created(Token::Start, first.to_vec()),
        LoftCell::Cap(_, SweepEnd::End) => created(Token::End, last.to_vec()),
        LoftCell::EdgeCopy(edge, SweepEnd::Start) if surface => created(Token::StartEdge, vec![entity(edge)]),
        LoftCell::EdgeCopy(edge, SweepEnd::End) if surface => created(Token::EndEdge, vec![entity(edge)]),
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
/// section by the name of its sketch, a cap by that of the sketch of its section, a guide by the names its curves are
/// referred to by in the order of its chain (after the sketch of the section it misses), a corner of a guide by the
/// names of the two curves that meet there, a matched piece and a crossing by nothing (see the deviation at
/// [`LoftFeature::regenerate`]). Where the failure has a place, the position marks it: connections that cross where
/// they share a point or where the first is out of order, a corner of a guide at its joint.
fn loft_failure(ctx: &Regeneration<'_>, sections: &[u32], guides: &[ResolvedGuide], error: LoftError) -> FeatureError {
    let sketch = |k: u32| ctx.input().sketch_at(sections[k as usize]).name.clone();
    let guide = |g: u32| guides[g as usize].names.clone();
    let (objects, position) = match error {
        LoftError::SectionAlongLoft(k)
        | LoftError::LoopCountMismatch(k)
        | LoftError::HolesAmbiguous(k)
        | LoftError::TooShort(k)
        | LoftError::PieceTooShort(k)
        | LoftError::EndsAmbiguous(k) => (vec![sketch(k)], None),
        LoftError::ConnectionsCross { section, at } => (vec![sketch(section)], Some(at)),
        LoftError::GuideMissesSection { guide: g, section: k }
        | LoftError::GuideMeetsSectionTwice { guide: g, section: k } => {
            (std::iter::once(sketch(k)).chain(guide(g)).collect(), None)
        }
        LoftError::GuideReverses(g) => (guide(g), None),
        LoftError::GuideCorner { guide: g, joint } => {
            let names = guide(g);
            let (n, j) = (names.len(), joint as usize);
            let at = guides[g as usize].sheet.chain.pieces()[j].start();
            (vec![names[(j + n - 1) % n].clone(), names[j].clone()], Some(at))
        }
        LoftError::Reverses(SweepEnd::Start)
        | LoftError::PointTooNear(SweepEnd::Start)
        | LoftError::HolesToPoint(SweepEnd::Start) => (vec![sketch(0)], None),
        LoftError::Reverses(SweepEnd::End)
        | LoftError::PointTooNear(SweepEnd::End)
        | LoftError::HolesToPoint(SweepEnd::End) => (vec![sketch(index_of_last(sections))], None),
        LoftError::Folds(_) | LoftError::NotConverged(_) | LoftError::CrossesItself => (Vec::new(), None),
    };
    FeatureError::Operation(OperationFailure {
        operation: OperationKind::Loft,
        error: OperationError::Loft(error),
        objects,
        position,
    })
}

/// The index of the last of the sections `sections`.
fn index_of_last(sections: &[u32]) -> u32 {
    u32::try_from(sections.len() - 1).expect("a loft has fewer than 2³² sections")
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
