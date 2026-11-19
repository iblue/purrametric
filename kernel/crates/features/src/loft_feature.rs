//! The loft feature: the profiles of planar sketches, one section per sketch, lofted through the sections in the order
//! they were chosen. As a solid, the regions of the sections give one tool body, which becomes a body of its own or is
//! united with, subtracted from or intersected with the bodies of a scope ([`crate::ToolOperation`]); as a surface,
//! the contours of the sections give sheets ([`ProfileResult`]). With connections the user sets to match points of the
//! sections, the connectors an application shows to let the user set them ([`LoftFeature::connectors`]), and guides,
//! curves of sketches or edges of bodies the side of the loft follows.

use std::collections::BTreeMap;

use pm_geometric_algorithms::prelude::*;
use pm_geometry::{CurveEval, Plane, representative_from};
use pm_naming::{EntityKind, Name, Reference, Token};
use pm_numerics::{LINEAR_RESOLUTION, Placement, Range, Transform, Vec3};
use pm_operations::prelude::*;
use pm_operations::{LoftCell, LoftError, LoftRail, SectionPoint, SheetConnection, SheetGuide, SweepEnd};
use pm_sketch::{EntityCurve, EntityId, SketchError, SketchLoop, SketchObject, SketchProfile, SketchSegment};
use pm_topology::{BodyId, EdgeId, VertexId, World};

use crate::error::{FeatureError, OperationError, OperationFailure, OperationKind, ParameterError};
use crate::feature::FeatureHeader;
use crate::reference::{Located, Need};
use crate::regeneration::Regeneration;
use crate::tool::{ProfileResult, Tool, marker, profile_sheet, resolve_profiles};

/// The smallest number of sections of a loft: a first and a last.
const MIN_SECTIONS: usize = 2;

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
/// draw and to let the user drag; a ring against a ring has one, where both begin, without a side edge.
///
/// Invariant: one point per section, in the order of the sections. Established by [`LoftFeature::connectors`].
#[derive(Clone, Debug, PartialEq)]
pub struct LoftConnector {
    /// Per section its point.
    pub points: Vec<OutlinePoint>,
    /// The index of the connection of the feature it runs through; empty where the matching put it.
    pub connection: Option<usize>,
}

/// The connectors of a loft and the outlines they slide along ([`LoftFeature::connectors`]).
///
/// Invariant: `outlines` has one entry per section, in the order of the sections; every connector one point per
/// section. Established by [`LoftFeature::connectors`].
#[derive(Clone, Debug, PartialEq)]
pub struct LoftConnectors {
    /// Per section the outer loop of its profile as a polyline once around in the direction of the loop, its last
    /// point the first again: per segment of the loop its samples from its start to its end (two at every corner, one
    /// for each side), whose fractions grow or fall monotonically, so that an application may interpolate the fraction
    /// between two neighbours of one entity.
    pub outlines: Vec<Vec<OutlinePoint>>,
    /// The connectors, around the loft from where its matching begins.
    pub connectors: Vec<LoftConnector>,
}

/// The profiles of planar sketches lofted through their sections, one section per sketch.
///
/// A section is what the profile holds of one sketch: its regions, which form one profile with its holes, or for a
/// surface its curves, which form one closed chain. The sections follow the order in which the profile first names
/// their sketches.
///
/// The start only says where the matching of the sections begins; without it the matching begins at the
/// lexicographically smallest corner. Connections ([`LoftConnection`]) join chosen points of the sections; without
/// them the rules of the matching decide, and with them the start has no effect. A guide is a chain of the chosen
/// curves, entities of a sketch or edges, joined where they share a point of their sketch or a vertex; the side of the
/// loft runs along it, and it connects the points where it meets the sections as a connection does. Entities of
/// different sketches, or entities and edges, are not joined into one guide where they only coincide in space.
///
/// Invariant: at least one reference of the profile. Established by [`LoftFeature::new`]. That they lie in two
/// sketches at least is checked when the feature regenerates ([`ParameterError::TooFewSections`]), so that a feature
/// the user is still choosing for fails there and not where it is built.
#[derive(Clone, Debug, PartialEq)]
pub struct LoftFeature {
    header: FeatureHeader,
    profile: Vec<Reference>,
    start: Option<Reference>,
    connections: Vec<LoftConnection>,
    guides: Vec<Reference>,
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
        result: ProfileResult,
    ) -> LoftFeature {
        assert!(!profile.is_empty(), "a loft lofts at least one region or curve");
        LoftFeature {
            header: FeatureHeader::new(name),
            profile,
            start,
            connections,
            guides,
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

    /// What the loft builds: a solid and what happens to it, or sheets.
    pub fn result(&self) -> &ProfileResult {
        &self.result
    }

    /// The references in this order: the profile, the start if there is one, the entities of the points of the
    /// connections (connection by connection, section by section), the guides, then the scope of a solid.
    pub fn references(&self) -> Vec<&Reference> {
        self.profile
            .iter()
            .chain(&self.start)
            .chain(self.connections.iter().flat_map(|c| c.points.iter().map(|p| &p.entity)))
            .chain(&self.guides)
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
    ///    section, and the order of the sections is the order of the choice. Fewer than two sketches:
    ///    [`ParameterError::TooFewSections`].
    /// 2. **Scope** of a solid: as for the extrusion ([`crate::ToolOperation`]).
    /// 3. **Profiles:** per section the profile of its regions ([`pm_sketch::Sketch::profiles`]), or for a surface
    ///    without regions there the closed chain of its curves ([`pm_sketch::Sketch::contours`]) as a profile of that
    ///    one loop, which runs counterclockwise as the loop of the region it bounds. More than one profile or chain,
    ///    or regions and curves in one section: [`ParameterError::SectionNotConnected`]; an open chain:
    ///    [`ParameterError::SectionOpen`].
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
    ///    in the order of their first reference.
    /// 7. **Sheets:** per section a planar sheet of its profile in the plane of its sketch.
    /// 8. **Loft** through the sheets, the connections and the guides: a solid ([`OperationsWorld::loft`]), or for a
    ///    surface the side faces alone ([`OperationsWorld::loft_sheets`]), a sheet for the outer contours and one per
    ///    chain of holes, each a new body. The faces are named `Side(entities)` after the entities of the pieces the
    ///    side face runs through, one per section (a source set: a circle split into four arcs against a square gives
    ///    four faces `Side(circle, line)`, told apart by their lines), the caps of a solid `Start(regions of the first
    ///    section)` and `End(regions of the last section)`; the edges of a surface at the first and the last section
    ///    `StartEdge(entity)` and `EndEdge(entity)`; the other edges and the vertices stay implicit. A failure names a
    ///    section by its sketch and a cap by the sketch of its section.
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
    /// [`ParameterError::TooFewSections`]; [`ParameterError::SectionNotConnected`]; [`ParameterError::SectionOpen`];
    /// [`ParameterError::StartNotOnSection`]; [`ParameterError::ConnectionNotOnSection`];
    /// [`ParameterError::GuideNotCurve`]; [`ParameterError::GuidesBranch`]; [`FeatureError::Sketch`] if no profile can be formed or an entity of a
    /// connection or a guide gives no valid curve; [`FeatureError::Operation`] with every
    /// [`LoftError`], which a valid feature can cause; those of the operation of a solid.
    ///
    /// # Cost
    /// The profiles of the sketches, per section a sheet of O(segments), the loft (O(pieces × sections) objects), then
    /// the booleans as for the extrusion.
    pub fn regenerate(&self, ctx: &mut Regeneration<'_>) -> Result<(), FeatureError> {
        let (sections, profiles) = self.sections(ctx)?;
        let targets = self.result.resolve_scope(ctx, self.first_scope())?;
        let start = self.resolve_start(ctx, &sections, &profiles)?;
        let connections = self.resolve_connections(ctx, &sections, &profiles)?;
        let guides = self.resolve_guides(ctx)?;
        let sheet_guides: Vec<SheetGuide> = guides.iter().map(|g| g.sheet.clone()).collect();
        let sheets = section_sheets(ctx, &sections, &profiles);
        let start = start.map(|(section, corner)| outer_corner(ctx.state().world(), sheets[section], corner));
        let connections = sheet_connections(ctx.state().world(), &sheets, &connections);
        let first = &profiles[0].regions;
        let last = &profiles[profiles.len() - 1].regions;
        let feature = ctx.feature().clone();
        let body = ctx.created(Token::Body, Vec::new());
        let guide_names: Vec<&[Name]> = guides.iter().map(|g| g.names.as_slice()).collect();
        let surface = matches!(self.result, ProfileResult::Surface);
        let name =
            |world: &World, cell: LoftCell<'_>| cell_name(&feature, (first, last), &guide_names, surface, world, cell);
        let lofted = ctx.operation(OperationKind::Loft, |world| match &self.result {
            ProfileResult::Solid(_) => world
                .loft(&sheets, start, &connections, &sheet_guides, body, name)
                .map(|solid| vec![solid]),
            ProfileResult::Surface => world.loft_sheets(&sheets, start, &connections, &sheet_guides, body, name),
        });
        let bodies = match lofted {
            Ok(bodies) => bodies,
            Err(error) => {
                let failure = loft_failure(ctx, &sections, &guides, error);
                remove_sheets(ctx, &sheets);
                return Err(failure);
            }
        };
        for &body in &bodies {
            ctx.merge_swept(body);
        }
        let operation = match &self.result {
            ProfileResult::Solid(operation) => operation,
            ProfileResult::Surface => {
                remove_sheets(ctx, &sheets);
                return Ok(());
            }
        };
        let solid = bodies[0];
        let marker = marker(ctx, solid, first);
        remove_sheets(ctx, &sheets);
        let mut regions: Vec<Name> = profiles.iter().flat_map(|p| p.regions.iter().cloned()).collect();
        regions.sort();
        regions.dedup();
        let tool = Tool {
            body: solid,
            marker,
            regions,
        };
        operation.apply(ctx, &targets, &[tool])
    }

    /// The connectors of the loft and the outlines of its sections in `ctx`, the state before the feature, so that an
    /// application can draw them and let the user drag them: the side edges of the outer loops as the loft would match
    /// the sections now ([`OperationsWorld::loft_rails`]), each point on the profile of its section as an entity and a
    /// fraction of its range ([`OutlinePoint`]); the outer loop of each profile sampled at the chord `chord` and the
    /// angle `angle` ([`GeometricAlgorithmsCurve::sample`]). Steps 1 and 3 to 7 of [`LoftFeature::regenerate`], then
    /// the matching alone; the sheets are removed again, the state of `ctx` is the caller's to drop. A side edge along a
    /// guide is no connector: the guide holds it, and dragging it would move nothing.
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
        let (sections, profiles) = self.sections(ctx)?;
        let start = self.resolve_start(ctx, &sections, &profiles)?;
        let connections = self.resolve_connections(ctx, &sections, &profiles)?;
        let guides = self.resolve_guides(ctx)?;
        let sheet_guides: Vec<SheetGuide> = guides.iter().map(|g| g.sheet.clone()).collect();
        let sheets = section_sheets(ctx, &sections, &profiles);
        let world = ctx.state().world();
        let start = start.map(|(section, corner)| outer_corner(world, sheets[section], corner));
        let rails = world.loft_rails(
            &sheets,
            start,
            &sheet_connections(world, &sheets, &connections),
            &sheet_guides,
        );
        let rails = match rails {
            Ok(rails) => rails,
            Err(error) => {
                let failure = loft_failure(ctx, &sections, &guides, error);
                remove_sheets(ctx, &sheets);
                return Err(failure);
            }
        };
        let curves: Vec<Vec<EntityCurve>> = sections
            .iter()
            .zip(&profiles)
            .map(|(&sketch, profile)| outer_curves(ctx, sketch, profile))
            .collect::<Result<_, _>>()?;
        let places: Vec<Transform> = sections
            .iter()
            .map(|&sketch| ctx.input().sketch_at(sketch).sketch.frame().to_world())
            .collect();
        let world = ctx.state().world();
        let connectors = rails
            .iter()
            .filter(|rail| rail.guide.is_none())
            .map(|rail| connector(world, &sheets, &profiles, &curves, rail))
            .collect();
        let outlines = profiles
            .iter()
            .zip(&curves)
            .zip(&places)
            .map(|((profile, curves), place)| outline(profile, curves, place, chord, angle))
            .collect();
        remove_sheets(ctx, &sheets);
        Ok(LoftConnectors { outlines, connectors })
    }

    /// The index of the first reference of the scope in the order of [`LoftFeature::references`].
    fn first_scope(&self) -> usize {
        self.first_guide() + self.guides.len()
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

    /// The sections and their profiles (steps 1 and 3 of [`LoftFeature::regenerate`]): per section the index of its
    /// sketch and its one profile.
    ///
    /// # Errors
    /// [`FeatureError::Reference`] for a reference of the profile; [`ParameterError::TooFewSections`];
    /// [`ParameterError::SectionNotConnected`]; [`ParameterError::SectionOpen`]; [`FeatureError::Sketch`] if no profile
    /// or chain can be formed.
    ///
    /// # Cost
    /// The resolution of the profile and the profiles of the sketches.
    fn sections(&self, ctx: &mut Regeneration<'_>) -> Result<(Vec<u32>, Vec<SketchProfile>), FeatureError> {
        let chosen = resolve_profiles(ctx, 0..self.profile.len(), &self.result)?;
        if chosen.len() < MIN_SECTIONS {
            return Err(FeatureError::Parameter(ParameterError::TooFewSections));
        }
        let mut profiles = Vec::with_capacity(chosen.len());
        for section in &chosen {
            let entry = ctx.input().sketch_at(section.sketch);
            let sketch = || entry.name.clone();
            let not_connected = || FeatureError::Parameter(ParameterError::SectionNotConnected { sketch: sketch() });
            if !section.regions.is_empty() && !section.entities.is_empty() {
                return Err(not_connected());
            }
            let profile = if section.entities.is_empty() {
                let mut found = entry.sketch.profiles(&section.regions).map_err(FeatureError::Sketch)?;
                if found.len() != 1 {
                    return Err(not_connected());
                }
                found.remove(0)
            } else {
                let mut chains = entry
                    .sketch
                    .contours(&[], &section.entities)
                    .map_err(FeatureError::Sketch)?;
                if chains.len() != 1 {
                    return Err(not_connected());
                }
                let chain = chains.remove(0);
                if chain.ends.is_some() {
                    return Err(FeatureError::Parameter(ParameterError::SectionOpen {
                        sketch: sketch(),
                    }));
                }
                SketchProfile {
                    loops: vec![SketchLoop {
                        segments: chain.segments,
                        corners: chain.corners,
                    }],
                    regions: Vec::new(),
                }
            };
            profiles.push(profile);
        }
        Ok((chosen.iter().map(|section| section.sketch).collect(), profiles))
    }

    /// Where the points of the connections lie (step 5 of [`LoftFeature::regenerate`]): per connection, per section,
    /// the index of the segment of the outer loop of its profile and the parameter on its curve, in the range of the
    /// segment.
    ///
    /// # Errors
    /// [`FeatureError::Reference`] for an entity; [`ParameterError::ConnectionNotOnSection`];
    /// [`FeatureError::Sketch`] if an entity gives no valid curve.
    ///
    /// # Cost
    /// Per point the resolution of its entity and O(segments of the outer loop) comparisons.
    fn resolve_connections(
        &self,
        ctx: &mut Regeneration<'_>,
        sections: &[u32],
        profiles: &[SketchProfile],
    ) -> Result<Vec<Vec<(usize, f64)>>, FeatureError> {
        let mut index = self.profile.len() + usize::from(self.start.is_some());
        let mut resolved = Vec::with_capacity(self.connections.len());
        for (c, connection) in self.connections.iter().enumerate() {
            let not_on_section = || {
                FeatureError::Parameter(ParameterError::ConnectionNotOnSection {
                    connection: u32::try_from(c).expect("a loft has fewer than 2³² connections"),
                })
            };
            if connection.points.len() != sections.len() {
                return Err(not_on_section());
            }
            let mut points = Vec::with_capacity(sections.len());
            for (k, point) in connection.points.iter().enumerate() {
                let resolution = ctx.resolve(index, EntityKind::SketchEntity, Need::One)?;
                index += 1;
                let [Located::SketchEntity(sketch, entity)] = resolution.hits[..] else {
                    panic!("a reference to an entity of a sketch resolves with Need::One to one entity of a sketch");
                };
                if sketch != sections[k] {
                    return Err(not_on_section());
                }
                let sketch = &ctx.input().sketch_at(sketch).sketch;
                let curve = sketch
                    .entity_curve(entity)
                    .map_err(FeatureError::Sketch)?
                    .ok_or_else(not_on_section)?;
                let name = &sketch.entity(entity).name;
                let place = segment_at(
                    &profiles[k].loops[0].segments,
                    name,
                    &curve,
                    curve.parameter_at(point.at),
                )
                .ok_or_else(not_on_section)?;
                points.push(place);
            }
            resolved.push(points);
        }
        Ok(resolved)
    }

    /// Where the matching begins (step 4 of [`LoftFeature::regenerate`]): the index of the section and of the corner
    /// of the outer loop of its profile at the start; none without a start.
    ///
    /// # Errors
    /// [`FeatureError::Reference`] for the start; [`ParameterError::StartNotOnSection`].
    ///
    /// # Cost
    /// The resolution of the start and O(corners of the outer loop) comparisons.
    fn resolve_start(
        &self,
        ctx: &mut Regeneration<'_>,
        sections: &[u32],
        profiles: &[SketchProfile],
    ) -> Result<Option<(usize, usize)>, FeatureError> {
        if self.start.is_none() {
            return Ok(None);
        }
        let resolution = ctx.resolve(self.profile.len(), EntityKind::SketchPoint, Need::One)?;
        let [Located::SketchPoint(sketch, point)] = resolution.hits[..] else {
            panic!("a reference to a point of a sketch resolves with Need::One to one point of a sketch");
        };
        let not_on_section = || FeatureError::Parameter(ParameterError::StartNotOnSection);
        let section = sections.iter().position(|&s| s == sketch).ok_or_else(not_on_section)?;
        let position = ctx.input().sketch_at(sketch).sketch.point(point).position;
        // The corners of a loop lie further apart than the minimum size, so at most one lies at the point.
        let corner = profiles[section].loops[0]
            .corners
            .iter()
            .position(|&c| c.coincides(position, LINEAR_RESOLUTION))
            .ok_or_else(not_on_section)?;
        Ok(Some((section, corner)))
    }
}

/// The vertex of the sheet `sheet` at corner `corner` of its outer loop: the start of its lane there, since the sheet
/// has a lane per segment of its profile in order, each from the corner at its start.
///
/// # Preconditions
/// `sheet` is a planar sheet of a profile whose outer loop has a corner at index `corner`.
fn outer_corner(world: &World, sheet: BodyId, corner: usize) -> VertexId {
    let face = world.body(sheet).faces().next().expect("a planar sheet has one face");
    face.loop_at(0)
        .lanes()
        .nth(corner)
        .and_then(|lane| lane.start_vertex())
        .map(|vertex| vertex.id())
        .expect("the outer loop of a sheet has a lane from every corner")
}

/// The edge of the sheet `sheet` of segment `segment` of the outer loop of its profile: the edge of its lane there,
/// since the sheet has a lane per segment of its profile in order, each with the curve and the range of its segment.
///
/// # Preconditions
/// `sheet` is a planar sheet of a profile whose outer loop has a segment at index `segment`.
fn outer_edge(world: &World, sheet: BodyId, segment: usize) -> EdgeId {
    let face = world.body(sheet).faces().next().expect("a planar sheet has one face");
    face.loop_at(0)
        .lanes()
        .nth(segment)
        .map(|lane| lane.edge().id())
        .expect("the outer loop of a sheet has a lane per segment")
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

/// The sheets of the sections (step 6 of [`LoftFeature::regenerate`]): per section a planar sheet of its profile in
/// the plane of its sketch.
///
/// # Cost
/// Per section a sheet of O(segments).
fn section_sheets(ctx: &mut Regeneration<'_>, sections: &[u32], profiles: &[SketchProfile]) -> Vec<BodyId> {
    let mut sheets = Vec::with_capacity(sections.len());
    for (&sketch, profile) in sections.iter().zip(profiles) {
        let frame = *ctx.input().sketch_at(sketch).sketch.frame();
        sheets.push(profile_sheet(ctx, profile, &frame.to_world(), Plane::new(frame)));
    }
    sheets
}

/// The connections on the sheets `sheets`: per connection, per section, the point on the edge of the segment where
/// [`LoftFeature::resolve_connections`] found it, at its parameter, which the edge shares with its segment.
///
/// # Cost
/// O(points · segments) for the edges.
fn sheet_connections(world: &World, sheets: &[BodyId], connections: &[Vec<(usize, f64)>]) -> Vec<SheetConnection> {
    connections
        .iter()
        .map(|points| SheetConnection {
            points: points
                .iter()
                .zip(sheets)
                .map(|(&(segment, t), &sheet)| SectionPoint {
                    edge: outer_edge(world, sheet, segment),
                    t,
                })
                .collect(),
        })
        .collect()
}

/// Per segment of the outer loop of `profile` (of the sketch with index `sketch`) the curve of its entity.
///
/// # Errors
/// [`FeatureError::Sketch`] if an entity gives no valid curve, which an entity of a profile always gives.
///
/// # Cost
/// O(segments).
fn outer_curves(
    ctx: &Regeneration<'_>,
    sketch: u32,
    profile: &SketchProfile,
) -> Result<Vec<EntityCurve>, FeatureError> {
    let sketch = &ctx.input().sketch_at(sketch).sketch;
    profile.loops[0]
        .segments
        .iter()
        .map(|s| {
            let Ok(SketchObject::Entity(entity)) = sketch.object(&s.entity) else {
                panic!("a segment of a profile comes from an entity of its sketch");
            };
            let curve = sketch.entity_curve(entity).map_err(FeatureError::Sketch)?;
            Ok(curve.expect("an entity of a profile is a curve"))
        })
        .collect()
}

/// The connector of the side edge `rail`: per section its point on the profile, from the edge of the sheet it lies on
/// (the edge of a segment of the outer loop, [`outer_edge`]) and its parameter there, on a closed curve moved by whole
/// periods into the range of the segment.
///
/// # Preconditions
/// `rail` has a point per section on an edge of the outer loop of its sheet; `curves` holds per section the curves of
/// the segments of that loop.
///
/// # Cost
/// O(sections · segments).
fn connector(
    world: &World,
    sheets: &[BodyId],
    profiles: &[SketchProfile],
    curves: &[Vec<EntityCurve>],
    rail: &LoftRail,
) -> LoftConnector {
    let points = rail
        .points
        .iter()
        .enumerate()
        .map(|(k, p)| {
            let face = world
                .body(sheets[k])
                .faces()
                .next()
                .expect("a planar sheet has one face");
            let segment = face
                .loop_at(0)
                .lanes()
                .position(|lane| lane.edge().id() == p.edge)
                .expect("a side edge runs through an edge of the outer loop of each sheet");
            let (s, curve) = (&profiles[k].loops[0].segments[segment], &curves[k][segment]);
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
    }
}

/// The outer loop of `profile` as a polyline once around in space (carried there by `place`): per segment, in the
/// direction of the loop, the samples of its curve at the chord `chord` and the angle `angle` from its start to its
/// end, each with its entity and the fraction of its range; the end of one segment and the start of the next at one
/// corner, so that the fraction can be interpolated up to the corner on either side, and the end of the last segment
/// the start of the first.
///
/// # Preconditions
/// `curves` holds the curves of the entities of the segments of the outer loop, in their order.
///
/// # Cost
/// O(samples).
fn outline(
    profile: &SketchProfile,
    curves: &[EntityCurve],
    place: &Transform,
    chord: f64,
    angle: f64,
) -> Vec<OutlinePoint> {
    let mut points = Vec::new();
    for (s, curve) in profile.loops[0].segments.iter().zip(curves) {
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
/// has the regions `last`, along guides whose pieces have the names `guides`: a side face after the entities of its
/// edges (the edges of the sheets carry the names of their entities, also the pieces of a split edge) and, where the
/// joints of its guides cut it into parts, the names of the pieces of the guides its part follows, as a sweep names a
/// side face after the segment of its path; the caps after the regions of their sections. Of a surface (`surface`),
/// which has no caps, the copies of the edges of the first and the last section are the boundary: `StartEdge(entity)`
/// and `EndEdge(entity)`. Every other edge and every vertex stays implicit.
fn cell_name(
    feature: &Name,
    (first, last): (&[Name], &[Name]),
    guides: &[&[Name]],
    surface: bool,
    world: &World,
    cell: LoftCell<'_>,
) -> Option<Name> {
    let created = |role, sources| Some(Name::created(feature.clone(), role, sources));
    let entity = |edge: EdgeId| {
        let name = world.edge(edge).name();
        name.expect("the edges of a sheet carry the names of their entities")
            .clone()
    };
    match cell {
        LoftCell::Side(edges, pieces) => {
            let mut entities: Vec<Name> = edges.iter().map(|&e| entity(e)).collect();
            entities.extend(
                pieces
                    .iter()
                    .map(|&(guide, piece)| guides[guide as usize][piece as usize].clone()),
            );
            created(Token::Side, entities)
        }
        LoftCell::Cap(_, SweepEnd::Start) => created(Token::Start, first.to_vec()),
        LoftCell::Cap(_, SweepEnd::End) => created(Token::End, last.to_vec()),
        LoftCell::EdgeCopy(edge, SweepEnd::Start) if surface => created(Token::StartEdge, vec![entity(edge)]),
        LoftCell::EdgeCopy(edge, SweepEnd::End) if surface => created(Token::EndEdge, vec![entity(edge)]),
        LoftCell::Rail(..)
        | LoftCell::JointVertex(..)
        | LoftCell::Joint(..)
        | LoftCell::EdgeCopy(..)
        | LoftCell::VertexCopy(..) => None,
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
        | LoftError::PieceTooShort(k) => (vec![sketch(k)], None),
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
        LoftError::Reverses(SweepEnd::Start) => (vec![sketch(0)], None),
        LoftError::Reverses(SweepEnd::End) => (vec![sketch(index_of_last(sections))], None),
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

/// Removes the sheets of the sections, intermediate results of the feature.
fn remove_sheets(ctx: &mut Regeneration<'_>, sheets: &[BodyId]) {
    for &sheet in sheets {
        ctx.state_mut().world_mut().remove_body(sheet);
    }
}
