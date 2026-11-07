//! The loft feature: chosen regions of planar sketches, one section per sketch, lofted into one tool body through the
//! sections in the order they were chosen, which becomes a body of its own or is united with, subtracted from or
//! intersected with the bodies of a scope ([`ToolOperation`]).

use pm_geometry::Plane;
use pm_naming::{EntityKind, Name, Reference, Token};
use pm_numerics::LINEAR_RESOLUTION;
use pm_operations::prelude::*;
use pm_operations::{LoftCell, LoftError, SweepEnd};
use pm_sketch::SketchProfile;
use pm_topology::{BodyId, VertexId, World};

use crate::error::{FeatureError, OperationError, OperationFailure, OperationKind, ParameterError};
use crate::feature::FeatureHeader;
use crate::reference::{Located, Need};
use crate::regeneration::Regeneration;
use crate::tool::{Tool, ToolOperation, marker, profile_sheet, resolve_in_sketches};

/// The smallest number of sections of a loft: a first and a last.
const MIN_SECTIONS: usize = 2;

/// Regions of planar sketches lofted through their sections, one section per sketch.
///
/// Decision: the start is a parameter of its own and no connection of points between the sections. It only says
/// where the matching of the sections begins; everything else follows from the geometry. A ring against a loop with
/// corners takes its shape from it (a circle against a rectangle that is no square), and that choice is no geometric
/// rule another system could be matched by, so it has to be given. Rejected: the start of the first entity drawn in
/// the sketch, which would make the shape depend on the order in which the user drew; the lexicographically smallest
/// corner stays the default without a start.
///
/// Invariant: at least one region reference. Established by [`LoftFeature::new`]. That they lie in two sketches at
/// least is checked when the feature regenerates ([`ParameterError::TooFewSections`]), so that a feature the user is
/// still choosing for fails there and not where it is built.
#[derive(Clone, Debug, PartialEq)]
pub struct LoftFeature {
    header: FeatureHeader,
    regions: Vec<Reference>,
    start: Option<Reference>,
    operation: ToolOperation,
}

impl LoftFeature {
    /// A loft named `name` (e.g. Loft 1), not suppressed, through the regions `regions`, grouped by sketch into
    /// sections in the order the sketches are first hit, its matching begun at `start`.
    ///
    /// # Parameters
    /// - `name`: the name of the feature.
    /// - `regions`: the references to the regions of the sections, in the order the user chose them.
    /// - `start`: a reference to a point of a sketch of a section at a corner of the outer loop of its profile, where
    ///   the matching of the sections begins; empty for the default of the loft.
    /// - `operation`: what happens to the tool body.
    ///
    /// # Returns
    /// The feature.
    ///
    /// # Preconditions
    /// At least one region.
    pub fn new(name: Name, regions: Vec<Reference>, start: Option<Reference>, operation: ToolOperation) -> LoftFeature {
        assert!(!regions.is_empty(), "a loft lofts at least one region");
        LoftFeature {
            header: FeatureHeader::new(name),
            regions,
            start,
            operation,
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

    /// The references to the regions, each resolved with [`Need::Many`], in the order the user chose them.
    pub fn regions(&self) -> &[Reference] {
        &self.regions
    }

    /// The reference to the point where the matching begins, resolved with [`Need::One`]; empty for the default.
    pub fn start(&self) -> Option<&Reference> {
        self.start.as_ref()
    }

    /// What happens to the tool body.
    pub fn operation(&self) -> &ToolOperation {
        &self.operation
    }

    /// The references in this order: the regions, the start if there is one, then the scope of the operation.
    pub fn references(&self) -> Vec<&Reference> {
        self.regions
            .iter()
            .chain(&self.start)
            .chain(self.operation.scope())
            .collect()
    }

    /// Replaces reference number `index` in the order of [`LoftFeature::references`], when it is refreshed.
    ///
    /// # Preconditions
    /// `index` is below the number of references.
    pub fn set_reference(&mut self, index: usize, reference: Reference) {
        let references: Vec<&mut Reference> = self
            .regions
            .iter_mut()
            .chain(&mut self.start)
            .chain(self.operation.scope_mut())
            .collect();
        *references
            .into_iter()
            .nth(index)
            .expect("the index of a reference is below their number") = reference;
    }

    /// Regenerates the loft:
    ///
    /// 1. **Sections:** every region reference resolved with [`Need::Many`]; the hits grouped by sketch, in the order
    ///    the sketches are first hit. Each sketch is a section, and the order of the sections is the order of the
    ///    choice. Fewer than two sketches: [`ParameterError::TooFewSections`].
    /// 2. **Scope:** as for the extrusion ([`ToolOperation::resolve_scope`]).
    /// 3. **Profiles:** per section the profile of its regions ([`pm_sketch::Sketch::profiles`]); more than one:
    ///    [`ParameterError::SectionNotConnected`].
    /// 4. **Start:** the point of a sketch resolved with [`Need::One`]; it must belong to the sketch of a section and
    ///    lie at a corner of the outer loop of its profile, within the linear resolution, the accuracy to which
    ///    sketches are solved, otherwise [`ParameterError::StartNotOnSection`]. Its corner becomes a vertex of the
    ///    sheet of the section, where the matching begins.
    /// 5. **Sheets:** per section a planar sheet of its profile in the plane of its sketch.
    /// 6. **Loft** through the sheets ([`OperationsWorld::loft`]). The faces are named `Side(entities)` after the
    ///    entities of the pieces the side face runs through, one per section (a source set: a circle split into four
    ///    arcs against a square gives four faces `Side(circle, line)`, told apart by their lines), `Start(regions of
    ///    the first section)` and `End(regions of the last section)`; edges and vertices stay implicit. A failure names
    ///    a section by its sketch and a cap by the sketch of its section.
    /// 7. **Tool:** side faces on one surface merged ([`Regeneration::merge_swept`]), e.g. the pieces of a cone between
    ///    two circles; the sheets removed.
    /// 8. **Result** by the operation ([`ToolOperation::apply`]). The tool stands for the regions of all sections.
    ///
    /// Deviation: a matched piece of a failure ([`LoftError::Folds`], [`LoftError::NotConverged`]) is named by its
    /// number alone, not by the names of its entities. The loft numbers its pieces by its own matching, which it does
    /// not hand out; reading them back from the split sheets would match the sections a second time.
    ///
    /// # Errors
    /// [`FeatureError::Reference`] for a region, the start or a body of the scope; [`ParameterError::TooFewSections`];
    /// [`ParameterError::SectionNotConnected`]; [`ParameterError::StartNotOnSection`]; [`FeatureError::Sketch`] if
    /// no profile can be formed; [`FeatureError::Operation`] with every [`LoftError`], which a valid feature can
    /// cause; those of [`ToolOperation::apply`].
    ///
    /// # Cost
    /// The profiles of the sketches, per section a sheet of O(segments), the loft (O(pieces × sections) objects), then
    /// the booleans as for the extrusion.
    pub fn regenerate(&self, ctx: &mut Regeneration<'_>) -> Result<(), FeatureError> {
        let sections = resolve_in_sketches(ctx, 0..self.regions.len(), EntityKind::Region)?;
        if sections.len() < MIN_SECTIONS {
            return Err(FeatureError::Parameter(ParameterError::TooFewSections));
        }
        let first_scope = self.regions.len() + usize::from(self.start.is_some());
        let targets = self.operation.resolve_scope(ctx, first_scope)?;
        let mut profiles = Vec::with_capacity(sections.len());
        for (sketch, regions) in &sections {
            let entry = ctx.input().sketch_at(*sketch);
            let mut found = entry.sketch.profiles(regions).map_err(FeatureError::Sketch)?;
            if found.len() != 1 {
                return Err(FeatureError::Parameter(ParameterError::SectionNotConnected {
                    sketch: entry.name.clone(),
                }));
            }
            profiles.push(found.remove(0));
        }
        let start = self.resolve_start(ctx, &sections, &profiles)?;
        let mut sheets = Vec::with_capacity(sections.len());
        for ((sketch, _), profile) in sections.iter().zip(&profiles) {
            let frame = *ctx.input().sketch_at(*sketch).sketch.frame();
            sheets.push(profile_sheet(ctx, profile, &frame.to_world(), Plane::new(frame)));
        }
        let start = start.map(|(section, corner)| outer_corner(ctx.state().world(), sheets[section], corner));
        let first = &profiles[0].regions;
        let last = &profiles[profiles.len() - 1].regions;
        let feature = ctx.feature().clone();
        let body = ctx.created(Token::Body, Vec::new());
        let name = |world: &World, cell: LoftCell<'_>| cell_name(&feature, first, last, world, cell);
        let lofted = ctx.operation(OperationKind::Loft, |world| world.loft(&sheets, start, body, name));
        let solid = match lofted {
            Ok(solid) => solid,
            Err(error) => {
                let failure = loft_failure(ctx, &sections, error);
                remove_sheets(ctx, &sheets);
                return Err(failure);
            }
        };
        ctx.merge_swept(solid);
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
        self.operation.apply(ctx, &targets, &[tool])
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
        sections: &[(u32, Vec<Name>)],
        profiles: &[SketchProfile],
    ) -> Result<Option<(usize, usize)>, FeatureError> {
        if self.start.is_none() {
            return Ok(None);
        }
        let resolution = ctx.resolve(self.regions.len(), EntityKind::SketchPoint, Need::One)?;
        let [Located::SketchPoint(sketch, point)] = resolution.hits[..] else {
            panic!("a reference to a point of a sketch resolves with Need::One to one point of a sketch");
        };
        let not_on_section = || FeatureError::Parameter(ParameterError::StartNotOnSection);
        let section = sections
            .iter()
            .position(|(s, _)| *s == sketch)
            .ok_or_else(not_on_section)?;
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

/// The name of a cell of the loft of the feature `feature` whose first section has the regions `first` and whose last
/// has the regions `last`: a side face after the entities of its edges (the edges of the sheets carry the names of
/// their entities, also the pieces of a split edge), the caps after the regions of their sections; edges and vertices
/// stay implicit.
fn cell_name(feature: &Name, first: &[Name], last: &[Name], world: &World, cell: LoftCell<'_>) -> Option<Name> {
    let created = |role, sources| Some(Name::created(feature.clone(), role, sources));
    match cell {
        LoftCell::Side(edges) => {
            let entities = edges
                .iter()
                .map(|&e| {
                    world
                        .edge(e)
                        .name()
                        .expect("the edges of a sheet carry the names of their entities")
                        .clone()
                })
                .collect();
            created(Token::Side, entities)
        }
        LoftCell::Cap(_, SweepEnd::Start) => created(Token::Start, first.to_vec()),
        LoftCell::Cap(_, SweepEnd::End) => created(Token::End, last.to_vec()),
        LoftCell::Rail(_) | LoftCell::EdgeCopy(..) | LoftCell::VertexCopy(..) => None,
    }
}

/// The failure of the feature from the failed loft through the sections `sections`: a section by the name of its
/// sketch, a cap by that of the sketch of its section, a matched piece and a crossing by nothing (see the deviation at
/// [`LoftFeature::regenerate`]).
fn loft_failure(ctx: &Regeneration<'_>, sections: &[(u32, Vec<Name>)], error: LoftError) -> FeatureError {
    let sketch = |k: usize| ctx.input().sketch_at(sections[k].0).name.clone();
    let objects = match error {
        LoftError::SectionAlongLoft(k)
        | LoftError::LoopCountMismatch(k)
        | LoftError::HolesAmbiguous(k)
        | LoftError::TooShort(k)
        | LoftError::PieceTooShort(k)
        | LoftError::MatchAmbiguous(k) => vec![sketch(k as usize)],
        LoftError::Reverses(SweepEnd::Start) => vec![sketch(0)],
        LoftError::Reverses(SweepEnd::End) => vec![sketch(sections.len() - 1)],
        LoftError::Folds(_) | LoftError::NotConverged(_) | LoftError::CrossesItself => Vec::new(),
    };
    FeatureError::Operation(OperationFailure {
        operation: OperationKind::Loft,
        error: OperationError::Loft(error),
        objects,
        position: None,
    })
}

/// Removes the sheets of the sections, intermediate results of the feature.
fn remove_sheets(ctx: &mut Regeneration<'_>, sheets: &[BodyId]) {
    for &sheet in sheets {
        ctx.state_mut().world_mut().remove_body(sheet);
    }
}
