//! The mutual trim feature: sheets that cut each other along their intersections, and a solid that may cut them too,
//! of whose pieces the user keeps some, joined into one sheet where they meet ([`OperationsWorld::divide_sheets`],
//! [`OperationsWorld::keep_pieces`]). It creates no faces, only pieces of existing ones, which keep their names; the
//! solid stays as it is.
//!
//! **Names of the pieces.** The user picks pieces of the sheets as they lie between the two operations, of which the
//! result holds only some. So the feature names them there: a piece carries the name of its sheet with a link `Piece`
//! in this feature whose key is [`pm_naming::Evidence::Bounded`] of the faces that cut it from the rest, each with the
//! side the piece lies on ([`crate::piece_picks`]). Pieces with the same bounds, e.g. the crests of a wave above a
//! plane, are told apart by their place, as the members of every split group. A sheet that nothing divides is one piece
//! under its own name.

use std::sync::Arc;

use pm_analysis::prelude::*;
use pm_face_algorithms::prelude::*;
use pm_naming::{Link, LinkKind, Name, Reference, SplitGroup};
use pm_numerics::Box3;
use pm_operations::prelude::*;
use pm_operations::{KnitError, SheetDivision, SheetPiece};
use pm_oriented_geometry::prelude::*;
use pm_topology::{BodyId, BodyKind};

use crate::error::{FeatureError, OperationKind, ParameterError};
use crate::feature::FeatureHeader;
use crate::held_references::feature_accessors;
use crate::knit::knit_failure;
use crate::piece_picks::{PiecePick, TrimPiece, bounded_by, cutting_bodies, resolve_picks};
use crate::regeneration::Regeneration;
use crate::state::State;

/// Sheets that trim each other, and the pieces that stay.
///
/// Invariant: none beyond its fields; that there are bodies that cut each other and pieces that stay is checked when it
/// regenerates.
///
/// # Cost
/// The header, two flags and a pointer per sheet and per picked piece: about 80 bytes plus 8 per reference.
#[derive(Clone, Debug, PartialEq)]
pub struct MutualTrimFeature {
    header: FeatureHeader,
    sheets: Vec<Reference>,
    solid: Option<Reference>,
    picks: Vec<Reference>,
    meaning: PiecePick,
    join: bool,
}

feature_accessors!(
    /// The references: the sheets, the solid that cuts them, then the picked pieces, which no state holds: they
    /// resolve while the feature regenerates (see the module).
    MutualTrimFeature { sheets, solid, picks }
);

impl MutualTrimFeature {
    /// The feature named `name` (e.g. MutualTrim 1, drawn with [`crate::Part::new_feature_name`]), not suppressed, with
    /// no piece picked: every piece stays, and pieces that meet are joined.
    ///
    /// # Parameters
    /// - `name`: the name of the feature.
    /// - `sheets`: references to the sheets that cut each other.
    /// - `solid`: a reference to a solid that cuts them too.
    ///
    /// # Returns
    /// The feature; nothing is resolved or checked before it regenerates.
    ///
    /// # Examples
    /// ```
    /// use pm_features::{MutualTrimFeature, PiecePick};
    /// use pm_naming::{EntityKind, Name, Reference, Token};
    ///
    /// let body = |n| Reference::restore(EntityKind::Body, Name::numbered(None, Token::Body, n));
    /// let name = Name::numbered(None, Token::MutualTrim, 1);
    /// let trim = MutualTrimFeature::new(name.clone(), vec![body(1), body(2)], None);
    /// assert_eq!(trim.header().name(), &name);
    /// assert_eq!((trim.sheets().len(), trim.solid()), (2, None));
    /// assert_eq!((trim.picks(), trim.meaning(), trim.join()), (&[][..], PiecePick::Drop, true));
    /// ```
    pub fn new(name: Name, sheets: Vec<Reference>, solid: Option<Reference>) -> MutualTrimFeature {
        MutualTrimFeature {
            header: FeatureHeader::new(name),
            sheets,
            solid,
            picks: Vec::new(),
            meaning: PiecePick::Drop,
            join: true,
        }
    }

    /// The feature with the pieces `picks` picked, references to names of [`TrimPiece`], and what picking them means.
    ///
    /// # Examples
    /// ```
    /// use pm_features::{MutualTrimFeature, PiecePick};
    /// use pm_naming::{EntityKind, Name, Reference, Token};
    ///
    /// let body = |n| Reference::restore(EntityKind::Body, Name::numbered(None, Token::Body, n));
    /// let trim = MutualTrimFeature::new(Name::numbered(None, Token::MutualTrim, 1), vec![body(1), body(2)], None)
    ///     .with_picks(vec![body(2)], PiecePick::Keep);
    /// assert_eq!((trim.picks(), trim.meaning()), (&[body(2)][..], PiecePick::Keep));
    /// ```
    pub fn with_picks(mut self, picks: Vec<Reference>, meaning: PiecePick) -> MutualTrimFeature {
        (self.picks, self.meaning) = (picks, meaning);
        self
    }

    /// The feature that joins the pieces that stay where they meet if `join`, else leaves every sheet its own.
    ///
    /// # Examples
    /// ```
    /// use pm_features::MutualTrimFeature;
    /// use pm_naming::{Name, Token};
    ///
    /// let trim = MutualTrimFeature::new(Name::numbered(None, Token::MutualTrim, 1), Vec::new(), None);
    /// assert!(!trim.with_join(false).join());
    /// ```
    pub fn with_join(mut self, join: bool) -> MutualTrimFeature {
        self.join = join;
        self
    }

    /// The sheets that cut each other, each resolved with [`Need::Many`] to bodies.
    pub fn sheets(&self) -> &[Reference] {
        &self.sheets
    }

    /// The solid that cuts them too.
    pub fn solid(&self) -> Option<&Reference> {
        self.solid.as_ref()
    }

    /// The picked pieces.
    pub fn picks(&self) -> &[Reference] {
        &self.picks
    }

    /// What picking a piece means.
    pub fn meaning(&self) -> PiecePick {
        self.meaning
    }

    /// Whether the pieces that stay are joined where they meet.
    pub fn join(&self) -> bool {
        self.join
    }

    /// Regenerates the feature:
    ///
    /// 1. **Resolving** the sheets and the solid by the common rules ([`Regeneration::resolve_bodies`]).
    /// 2. **Dividing** the sheets by each other and by the solid ([`OperationsWorld::divide_sheets`]).
    /// 3. **Choosing:** the pieces named (see the module), and the picks resolved among them.
    /// 4. **Keeping** the pieces that stay ([`OperationsWorld::keep_pieces`]), joined where asked, and faces that lie
    ///    side by side on one surface across a cut merged into one ([`OperationsWorld::merge_faces_along`]).
    /// 5. **Naming** at the end of the feature, as for every feature: the pieces keep the names of their faces, a
    ///    joined sheet that of the first sheet it holds pieces of, in the order of the names of the sheets.
    ///
    /// # Errors
    /// [`FeatureError::Reference`] for a body or a picked piece that does not resolve; [`ParameterError::NotSheet`],
    /// [`ParameterError::NotSolid`]; [`ParameterError::TooFewBodies`] without a sheet, or with one and no solid;
    /// [`ParameterError::NothingDivided`] with the sheets where none is divided; [`ParameterError::NothingLeft`] with
    /// the first sheet where no piece stays; [`ParameterError::PiecesCrowded`] where more than two
    /// pieces that stay meet at a cut and are to be joined; [`FeatureError::Operation`] with the other errors of the
    /// operations.
    ///
    /// # Cost
    /// The resolutions, and the two operations; a clone of the state, O(bodies), to resolve the picks.
    pub fn regenerate(&self, ctx: &mut Regeneration<'_>) -> Result<(), FeatureError> {
        let Divided {
            sheets,
            division,
            names,
        } = self.divided(ctx)?;
        if !division.divides() {
            let names = sheets.into_iter().map(|(name, _)| name).collect();
            return Err(FeatureError::Parameter(ParameterError::NothingDivided(names)));
        }
        let mut picked = vec![false; names.len()];
        for pieces in self.resolve_picks(ctx, &division, &names) {
            for piece in pieces? {
                picked[piece] = true;
            }
        }
        let keep: Vec<bool> = picked.into_iter().map(|picked| self.meaning.stays(picked)).collect();
        if !keep.contains(&true) {
            let body = sheets[0].0.clone();
            return Err(FeatureError::Parameter(ParameterError::NothingLeft { body }));
        }
        let join = self.join;
        let kept = ctx
            .operation(OperationKind::MutualTrim, |world| {
                world.keep_pieces(&division, &keep, join)
            })
            .map_err(|error| failure(ctx, &sheets, error))?;
        ctx.operation(OperationKind::MergeFaces, |world| world.merge_faces_along(&kept.edges));
        Ok(())
    }

    /// The pieces of the sheets with where they lie and which are picked, for an application that shows them. A pick
    /// that does not resolve picks none here; the regeneration tells why.
    ///
    /// # Errors
    /// Those of steps 1 and 2 of [`MutualTrimFeature::regenerate`].
    ///
    /// # Cost
    /// Those steps, and an inner point per piece.
    pub(crate) fn pieces(&self, ctx: &mut Regeneration<'_>) -> Result<Vec<TrimPiece>, FeatureError> {
        let Divided {
            sheets,
            division,
            names,
        } = self.divided(ctx)?;
        let picks = self.resolve_picks(ctx, &division, &names);
        let picked: Vec<usize> = picks.into_iter().flatten().flatten().collect();
        let world = ctx.state().world();
        Ok(division
            .pieces()
            .iter()
            .zip(names)
            .enumerate()
            .map(|(k, (piece, name))| {
                let face = world.face(piece.faces[0]);
                TrimPiece {
                    name,
                    sheet: Some(sheet_name(&sheets, piece.sheet).clone()),
                    position: face.point(face.inner_point()),
                    picked: picked.contains(&k),
                }
            })
            .collect())
    }

    /// Steps 1 and 2 of [`MutualTrimFeature::regenerate`], and the names of the pieces.
    fn divided(&self, ctx: &mut Regeneration<'_>) -> Result<Divided, FeatureError> {
        let of_sheets = self.sheets.len();
        let (sheets, solids) = cutting_bodies(ctx, 0..of_sheets, of_sheets..of_sheets + self.solid.iter().len())?;
        let count = sheets.len() + solids.len();
        if sheets.is_empty() || count < 2 {
            return Err(FeatureError::Parameter(ParameterError::TooFewBodies { count }));
        }
        let bodies: Vec<BodyId> = sheets.iter().map(|&(_, body)| body).collect();
        // One reference to a solid may resolve to the pieces it was cut into: each cuts.
        let cutters: Vec<BodyId> = solids.iter().map(|&(_, body)| body).collect();
        let division = ctx
            .operation(OperationKind::MutualTrim, |world| {
                world.divide_sheets(&bodies, &cutters)
            })
            .map_err(|error| failure(ctx, &sheets, error))?;
        let names = piece_names(ctx, &sheets, &division);
        Ok(Divided {
            sheets,
            division,
            names,
        })
    }

    /// Per pick the pieces of `division`, named `names`, that it picks, as their places ([`resolve_picks`]).
    fn resolve_picks(
        &self,
        ctx: &mut Regeneration<'_>,
        division: &SheetDivision,
        names: &[Name],
    ) -> Vec<Result<Vec<usize>, FeatureError>> {
        if self.picks.is_empty() {
            return Vec::new();
        }
        let pieces = state_of_pieces(ctx.state(), division, names);
        let neighbours: Vec<_> = division.pieces().iter().map(|piece| &piece.neighbours[..]).collect();
        let first = self.sheets.len() + self.solid.iter().len();
        resolve_picks(ctx, &self.picks, first, pieces, &neighbours)
    }
}

/// The sheets of a mutual trim divided in the world of the state, and the names of their pieces.
struct Divided {
    sheets: Vec<(Name, BodyId)>,
    division: SheetDivision,
    /// Per piece of `division` its name.
    names: Vec<Name>,
}

/// The name of the sheet `sheet` of `sheets`.
///
/// # Preconditions
/// `sheet` is one of them.
fn sheet_name(sheets: &[(Name, BodyId)], sheet: BodyId) -> &Name {
    let found = sheets.iter().find(|(_, body)| *body == sheet);
    let (name, _) = found.expect("a piece belongs to a sheet that was divided");
    name
}

/// The names of the pieces of `division`, the sheets `sheets` divided by the feature of `ctx` (see the module).
///
/// # Cost
/// A box per face, and a split group per divided sheet.
fn piece_names(ctx: &Regeneration<'_>, sheets: &[(Name, BodyId)], division: &SheetDivision) -> Vec<Name> {
    let world = ctx.state().world();
    let mut names = Vec::with_capacity(division.pieces().len());
    for pieces in division.pieces().chunk_by(|a, b| a.sheet == b.sheet) {
        let base = sheet_name(sheets, pieces[0].sheet);
        if pieces.len() == 1 {
            names.push(base.clone());
            continue;
        }
        let evidence = |piece: &SheetPiece| bounded_by(ctx.input(), &piece.bounds);
        let frame = ctx.input().frame_of(base);
        let extent = |piece: &SheetPiece| {
            let boxes = piece.faces.iter().map(|&face| world.face(face).bounding_box(&frame));
            boxes.fold(Box3::empty(), |all, one| all.union(&one))
        };
        let group = Arc::new(SplitGroup::ranked(
            pieces.iter().map(evidence).collect(),
            pieces.iter().map(extent).collect(),
        ));
        names.extend(group.keys().iter().map(|key| {
            let link = Link::new(
                LinkKind::Piece,
                ctx.feature().clone(),
                key.clone(),
                Some(Arc::clone(&group)),
            );
            Name::linked(base.clone(), link)
        }));
    }
    names
}

/// The state in which every piece of `division` is a body of its own under its name in `names`, for resolving the picks,
/// and those bodies, in the order of the pieces. The pieces still share the edges along the cuts, and the index of
/// `state` knows nothing of them: only their bodies are asked for.
///
/// # Cost
/// A clone of `state`, O(its bodies), a body and a shell per piece and a write per face of the sheets.
fn state_of_pieces(state: &State, division: &SheetDivision, names: &[Name]) -> (State, Vec<BodyId>) {
    let mut state = state.clone();
    let world = state.world_mut();
    let mut bodies = Vec::with_capacity(names.len());
    for (piece, name) in division.pieces().iter().zip(names) {
        let body = world.add_body(BodyKind::Sheet, name.clone());
        let shell = world.add_shell(body);
        for &face in &piece.faces {
            world.move_face(face, shell);
        }
        bodies.push(body);
    }
    state.set_bodies(bodies.clone());
    (state, bodies)
}

/// The failure of the feature of `ctx` for the failure `error` of its operations on `sheets`.
fn failure(ctx: &Regeneration<'_>, sheets: &[(Name, BodyId)], error: KnitError) -> FeatureError {
    let world = ctx.state().world();
    match error {
        // The edges of the cuts have no names yet; the faces that meet there have.
        KnitError::NonManifold(edges) => {
            let faces = edges.iter().flat_map(|&edge| world.edge(edge).faces());
            let mut names: Vec<Name> = faces.map(|face| face.name().clone()).collect();
            names.sort();
            names.dedup();
            FeatureError::Parameter(ParameterError::PiecesCrowded(names))
        }
        other => knit_failure(OperationKind::MutualTrim, world, sheets, other),
    }
}
