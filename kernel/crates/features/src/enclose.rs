//! The enclose feature: solids from the regions that sheets enclose together ([`OperationsWorld::enclosed_regions`]).
//! The sheets need no trimming before: they cut each other, what hangs over is left out, and every region they enclose
//! becomes a solid, of which the user keeps some or drops some. The sheets are used up; solids may take part with their
//! faces and stay as they are.
//!
//! **Names.** The solid of a region is named after the feature with a link `Twin` whose key is [`Evidence::Bounded`] of
//! the faces around the region, each with the side the region lies on ([`crate::piece_picks`]), as the regions of a
//! sketch are named after its curves. A pick refers to that name, so it holds while the sheets move, bend and grow. The
//! faces keep the names of the faces they are copies or pieces of; where the regions on both sides of a face are
//! enclosed, each has a copy of it, told apart by a link `Twin` with the side, whichever of the regions stay. What a
//! region has from a solid carries a link `Twin` of its own, since the solid stays with its names.

use std::collections::{BTreeMap, BTreeSet};
use std::sync::Arc;

use pm_analysis::prelude::*;
use pm_face_algorithms::Passage;
use pm_face_algorithms::prelude::*;
use pm_geometry::{CurveEval, Line};
use pm_naming::{Evidence, Key, Link, LinkKind, NO_RANK, Name, Reference, SplitGroup, Token};
use pm_numerics::{LINEAR_RESOLUTION, Range, Transform, Vec3};
use pm_operations::prelude::*;
use pm_operations::{EnclosedRegion, KnitError};
use pm_oriented_geometry::prelude::*;
use pm_topology::{BodyId, BodyRef, FaceId, World};

use crate::error::{FeatureError, OperationKind, ParameterError};
use crate::feature::FeatureHeader;
use crate::held_references::feature_accessors;
use crate::knit::knit_failure;
use crate::piece_picks::{PiecePick, TrimPiece, bounded_by, cutting_bodies, resolve_picks};
use crate::reference::Located;
use crate::regeneration::Regeneration;

/// Sheets whose enclosed regions become solids.
///
/// Invariant: none beyond its fields; that there are sheets that enclose a region, and regions that stay, is checked
/// when it regenerates.
///
/// # Cost
/// The header, a flag and a pointer per sheet, solid and picked region: about 80 bytes plus 8 per reference.
#[derive(Clone, Debug, PartialEq)]
pub struct EncloseFeature {
    header: FeatureHeader,
    sheets: Vec<Reference>,
    solids: Vec<Reference>,
    picks: Vec<Reference>,
    meaning: PiecePick,
}

feature_accessors!(
    /// The references: the sheets, the solids whose faces take part, then the picked regions, which no state before the
    /// feature holds: they resolve while the feature regenerates (see the module).
    EncloseFeature { sheets, solids, picks }
);

impl EncloseFeature {
    /// The feature named `name` (e.g. Enclose 1, drawn with [`crate::Part::new_feature_name`]), not suppressed, with no
    /// region picked: every region becomes a solid.
    ///
    /// # Parameters
    /// - `name`: the name of the feature.
    /// - `sheets`: references to the sheets.
    /// - `solids`: references to the solids whose faces take part.
    ///
    /// # Returns
    /// The feature; nothing is resolved or checked before it regenerates.
    ///
    /// # Examples
    /// ```
    /// use pm_features::{EncloseFeature, PiecePick};
    /// use pm_naming::{EntityKind, Name, Reference, Token};
    ///
    /// let body = |n| Reference::restore(EntityKind::Body, Name::numbered(None, Token::Body, n));
    /// let name = Name::numbered(None, Token::Enclose, 1);
    /// let enclose = EncloseFeature::new(name.clone(), vec![body(1), body(2)], vec![body(3)]);
    /// assert_eq!(enclose.header().name(), &name);
    /// assert_eq!((enclose.sheets().len(), enclose.solids().len()), (2, 1));
    /// assert_eq!((enclose.picks(), enclose.meaning()), (&[][..], PiecePick::Drop));
    /// ```
    pub fn new(name: Name, sheets: Vec<Reference>, solids: Vec<Reference>) -> EncloseFeature {
        EncloseFeature {
            header: FeatureHeader::new(name),
            sheets,
            solids,
            picks: Vec::new(),
            meaning: PiecePick::Drop,
        }
    }

    /// The feature with the regions `picks` picked, references to names of [`TrimPiece`], and what picking them means.
    ///
    /// # Examples
    /// ```
    /// use pm_features::{EncloseFeature, PiecePick};
    /// use pm_naming::{EntityKind, Name, Reference, Token};
    ///
    /// let body = |n| Reference::restore(EntityKind::Body, Name::numbered(None, Token::Body, n));
    /// let enclose = EncloseFeature::new(Name::numbered(None, Token::Enclose, 1), vec![body(1)], Vec::new())
    ///     .with_picks(vec![body(2)], PiecePick::Keep);
    /// assert_eq!((enclose.picks(), enclose.meaning()), (&[body(2)][..], PiecePick::Keep));
    /// ```
    pub fn with_picks(mut self, picks: Vec<Reference>, meaning: PiecePick) -> EncloseFeature {
        (self.picks, self.meaning) = (picks, meaning);
        self
    }

    /// The sheets, each resolved with [`crate::Need::Many`] to bodies.
    pub fn sheets(&self) -> &[Reference] {
        &self.sheets
    }

    /// The solids whose faces take part.
    pub fn solids(&self) -> &[Reference] {
        &self.solids
    }

    /// The picked regions.
    pub fn picks(&self) -> &[Reference] {
        &self.picks
    }

    /// What picking a region means.
    pub fn meaning(&self) -> PiecePick {
        self.meaning
    }

    /// Regenerates the feature:
    ///
    /// 1. **Resolving** the sheets and the solids by the common rules ([`Regeneration::resolve_bodies`]).
    /// 2. **Finding** the regions, each as a solid ([`OperationsWorld::enclosed_regions`]), and naming them and the
    ///    faces two of them share (see the module).
    /// 3. **Choosing:** the picks resolved among the regions; the solids of those that go are removed.
    /// 4. **Merging** faces that lie side by side on one surface where a sheet that hung over was left out
    ///    ([`OperationsWorld::merge_faces_along`]).
    /// 5. **Naming** at the end of the feature, as for every feature.
    ///
    /// # Errors
    /// [`FeatureError::Reference`] for a body or a picked region that does not resolve; [`ParameterError::NotSheet`],
    /// [`ParameterError::NotSolid`]; [`ParameterError::TooFewBodies`] without a sheet;
    /// [`ParameterError::NothingEnclosed`] with the sheets where they leave every region open;
    /// [`ParameterError::NothingLeft`] with the first sheet where no region stays; [`FeatureError::Operation`] with the
    /// errors of the operation.
    ///
    /// # Cost
    /// The resolutions, and the operation; a clone of the state, O(bodies), to resolve the picks.
    pub fn regenerate(&self, ctx: &mut Regeneration<'_>) -> Result<(), FeatureError> {
        let Enclosed { sheets, regions } = self.enclosed(ctx)?;
        let mut picked = vec![false; regions.len()];
        for found in self.resolve_picks(ctx, &regions) {
            for region in found? {
                picked[region] = true;
            }
        }
        let (stay, go): (Vec<_>, Vec<_>) = regions
            .iter()
            .zip(picked)
            .partition(|&(_, picked)| self.meaning.stays(picked));
        if stay.is_empty() {
            let body = sheets[0].0.clone();
            return Err(FeatureError::Parameter(ParameterError::NothingLeft { body }));
        }
        let world = ctx.state_mut().world_mut();
        for (region, _) in go {
            world.remove_body(region.body);
        }
        ctx.operation(OperationKind::MergeFaces, |world| {
            for (region, _) in stay {
                world.merge_faces_along(&region.edges);
            }
        });
        Ok(())
    }

    /// The regions with where they lie and which are picked, for an application that shows them. A pick that does not
    /// resolve picks none here; the regeneration tells why.
    ///
    /// # Errors
    /// Those of steps 1 and 2 of [`EncloseFeature::regenerate`].
    ///
    /// # Cost
    /// Those steps, and a line through every region.
    pub(crate) fn pieces(&self, ctx: &mut Regeneration<'_>) -> Result<Vec<TrimPiece>, FeatureError> {
        let Enclosed { regions, .. } = self.enclosed(ctx)?;
        let picked: Vec<usize> = self
            .resolve_picks(ctx, &regions)
            .into_iter()
            .flatten()
            .flatten()
            .collect();
        let world = ctx.state().world();
        Ok(regions
            .iter()
            .enumerate()
            .map(|(k, region)| {
                let body = world.body(region.body);
                TrimPiece {
                    name: body.name().clone(),
                    sheet: None,
                    position: point_inside(body),
                    picked: picked.contains(&k),
                }
            })
            .collect())
    }

    /// Steps 1 and 2 of [`EncloseFeature::regenerate`].
    fn enclosed(&self, ctx: &mut Regeneration<'_>) -> Result<Enclosed, FeatureError> {
        let of_sheets = self.sheets.len();
        let (sheets, solids) = cutting_bodies(ctx, 0..of_sheets, of_sheets..of_sheets + self.solids.len())?;
        if sheets.is_empty() {
            return Err(FeatureError::Parameter(ParameterError::TooFewBodies { count: 0 }));
        }
        let ids = |bodies: &[(Name, BodyId)]| bodies.iter().map(|&(_, body)| body).collect::<Vec<_>>();
        let regions = ctx
            .operation(OperationKind::Enclose, |world| {
                world.enclosed_regions(&ids(&sheets), &ids(&solids))
            })
            .map_err(|error| self.failure(ctx, &sheets, error))?;
        if regions.is_empty() {
            let names = sheets.into_iter().map(|(name, _)| name).collect();
            return Err(FeatureError::Parameter(ParameterError::NothingEnclosed(names)));
        }
        name_regions(ctx, &regions, &ids(&solids));
        Ok(Enclosed { sheets, regions })
    }

    /// Per pick the regions it picks, as their places in `regions` ([`resolve_picks`]).
    ///
    /// # Cost
    /// A clone of the state and a resolution per pick; nothing without picks.
    fn resolve_picks(
        &self,
        ctx: &mut Regeneration<'_>,
        regions: &[EnclosedRegion],
    ) -> Vec<Result<Vec<usize>, FeatureError>> {
        let bodies: Vec<BodyId> = regions.iter().map(|region| region.body).collect();
        let neighbours: Vec<_> = regions.iter().map(|region| &region.neighbours[..]).collect();
        if self.picks.is_empty() {
            return Vec::new();
        }
        let mut state = ctx.state().clone();
        state.set_bodies(bodies.clone());
        let first = self.sheets.len() + self.solids.len();
        resolve_picks(ctx, &self.picks, first, (state, bodies), &neighbours)
    }

    /// The failure of the feature of `ctx` for the failure `error` of the operation on `sheets`.
    fn failure(&self, ctx: &Regeneration<'_>, sheets: &[(Name, BodyId)], error: KnitError) -> FeatureError {
        knit_failure(OperationKind::Enclose, ctx.state().world(), sheets, error)
    }
}

/// The sheets an enclose resolved, in the order of their names, and the regions they enclose, named, in the world of
/// the state.
struct Enclosed {
    sheets: Vec<(Name, BodyId)>,
    regions: Vec<EnclosedRegion>,
}

/// Names the solids of `regions`, the copies of the faces that two of them share, and what they have from `solids` (see
/// the module).
///
/// # Cost
/// A box per region, a split group of the regions, and one per shared face; O(log) per object of the regions where a
/// solid takes part.
fn name_regions(ctx: &mut Regeneration<'_>, regions: &[EnclosedRegion], solids: &[BodyId]) {
    let feature = ctx.feature().clone();
    let base = Name::created(feature.clone(), Token::Body, Vec::new());
    let evidence = regions
        .iter()
        .map(|region| bounded_by(ctx.input(), &region.walls))
        .collect();
    let frame = ctx.input().frame_of(&base);
    let world = ctx.state().world();
    let boxes = regions
        .iter()
        .map(|region| world.body(region.body).bounding_box(&frame));
    let group = Arc::new(SplitGroup::ranked(evidence, boxes.collect()));
    let twin = |base: &Name, group: &Arc<SplitGroup>, member: usize| {
        let key = group.keys()[member].clone();
        let link = Link::new(LinkKind::Twin, feature.clone(), key, Some(Arc::clone(group)));
        Name::linked(base.clone(), link)
    };
    // Per piece of a face that bounds a region on either side its two copies.
    let mut shared: BTreeMap<usize, Vec<FaceId>> = BTreeMap::new();
    for region in regions {
        for &(face, piece) in &region.shared {
            shared.entry(piece).or_default().push(face);
        }
    }
    let mut names: Vec<(FaceId, Name)> = Vec::new();
    for copies in shared.values() {
        let of_copy = |&copy: &FaceId| {
            let &(before, side) = regions
                .iter()
                .find_map(|region| region.faces.get(&copy))
                .expect("a copy is a face of its region");
            bounded_by(ctx.input(), &[(before, side)])
        };
        let evidence: Vec<Evidence> = copies.iter().map(of_copy).collect();
        let boxes = copies
            .iter()
            .map(|&copy| world.face(copy).bounding_box(&frame))
            .collect();
        let sides = Arc::new(SplitGroup::ranked(evidence, boxes));
        for (member, &copy) in copies.iter().enumerate() {
            names.push((copy, twin(world.face(copy).name(), &sides, member)));
        }
    }
    link_copies(ctx, regions, solids);
    let world = ctx.state_mut().world_mut();
    for (member, region) in regions.iter().enumerate() {
        world.body_mut(region.body).set_name(twin(&base, &group, member));
    }
    for (copy, name) in names {
        world.face_mut(copy).set_name(name);
    }
}

/// Links the names that `regions` share with `solids`, which stay with theirs: a `Twin` whose evidence is the feature.
///
/// # Cost
/// O(log objects of the solids) per object of the regions; nothing without a solid.
fn link_copies(ctx: &mut Regeneration<'_>, regions: &[EnclosedRegion], solids: &[BodyId]) {
    if solids.is_empty() {
        return;
    }
    let feature = ctx.feature().clone();
    let key = Key {
        evidence: Evidence::around(vec![feature.clone()]),
        rank: NO_RANK,
        ambiguous: false,
    };
    let names_of = |world: &World, body: BodyId| {
        let body = world.body(body);
        let faces = body
            .faces()
            .map(|face| (Located::Face(face.id()), Some(face.name().clone())));
        let edges = body
            .edges()
            .map(|edge| (Located::Edge(edge.id()), edge.name().cloned()));
        let vertices = body
            .vertices()
            .map(|vertex| (Located::Vertex(vertex.id()), vertex.name().cloned()));
        let all = faces.chain(edges).chain(vertices);
        all.filter_map(|(object, name)| Some((object, name?)))
            .collect::<Vec<_>>()
    };
    let input = ctx.input().world();
    let of_solids: BTreeSet<Name> = solids
        .iter()
        .flat_map(|&solid| names_of(input, solid))
        .map(|(_, name)| name)
        .collect();
    let world = ctx.state().world();
    let shared: Vec<(Located, Name)> = regions
        .iter()
        .flat_map(|region| names_of(world, region.body))
        .filter(|(_, name)| of_solids.contains(name))
        .collect();
    let world = ctx.state_mut().world_mut();
    for (object, name) in shared {
        let name = Name::linked(name, Link::new(LinkKind::Twin, feature.clone(), key.clone(), None));
        match object {
            Located::Face(face) => world.face_mut(face).set_name(name),
            Located::Edge(edge) => world.edge_mut(edge).set_name(name),
            Located::Vertex(vertex) => world.vertex_mut(vertex).set_name(name),
            other => panic!("only faces, edges and vertices are listed, got {other:?}"),
        }
    }
}

/// A point inside the solid `body`, for a mark that stands for it: the middle of the first stretch in its material of a
/// line into it from an inner point of its first face; that inner point where the line cannot be followed.
///
/// # Cost
/// The crossings of a line with the solid.
fn point_inside(body: BodyRef<'_>) -> Vec3 {
    let face = body.faces().next().expect("a solid has faces");
    let uv = face.inner_point();
    let start = face.point(uv);
    let line = Line::new(start, -face.normal(uv));
    // The line starts in the boundary, so the first way out is where it leaves the material again.
    let reach = body.bounding_box(&Transform::IDENTITY).diagonal() + LINEAR_RESOLUTION;
    let crossings = body
        .line_crossings(&line, Range::new(0.0, reach), None)
        .unwrap_or_default();
    let out = crossings.iter().find(|crossing| crossing.passage == Passage::Leave);
    out.map_or(start, |crossing| line.eval(crossing.t / 2.0))
}
