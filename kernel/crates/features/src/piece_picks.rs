//! Picking pieces that exist only while a feature regenerates: the pieces of the sheets of a mutual trim and the
//! regions of an enclose. The feature names each by the faces around it ([`bounded_by`]), reports them ([`TrimPiece`]),
//! and resolves the picks, references to those names, against the pieces of the regeneration ([`resolve_picks`]).
//!
//! | A picked piece | Counts as |
//! |---|---|
//! | is there | itself |
//! | was cut further since | all pieces cut from it, also those that no longer border on what bounded it ([`cut_from`]) |
//! | is part of a larger piece now, because a cut is gone or no longer goes through | lost: the larger piece holds more than was picked |
//! | cannot be told from another one | unclear |

use std::ops::Range;

use pm_naming::{Bound, EntityKind, Evidence, Name, Reference, RegionSide, Relation};
use pm_numerics::Vec3;
use pm_operations::FaceSide;
use pm_topology::{BodyId, BodyKind, FaceId};

use crate::error::{FeatureError, ParameterError};
use crate::reference::{Located, Need, ReferenceError};
use crate::regeneration::Regeneration;
use crate::state::State;

/// What picking a piece of a mutual trim or a region of an enclose means.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum PiecePick {
    /// The picked pieces stay, all others go.
    Keep,
    /// The picked pieces go, all others stay.
    Drop,
}

impl PiecePick {
    /// Whether a piece stays that is `picked` or not.
    pub(crate) fn stays(self, picked: bool) -> bool {
        match self {
            PiecePick::Keep => picked,
            PiecePick::Drop => !picked,
        }
    }
}

/// A piece of the sheets of a mutual trim, or a region of an enclose, for an application that shows the pieces and lets
/// the user pick them ([`crate::Feature::trim_pieces`]).
#[derive(Clone, Debug, PartialEq)]
pub struct TrimPiece {
    /// The name a pick of it refers to.
    pub name: Name,
    /// The name of the sheet it is a piece of; none for a region.
    pub sheet: Option<Name>,
    /// A point inside it, in world coordinates.
    pub position: Vec3,
    /// Whether it is picked.
    pub picked: bool,
}

/// Bodies a feature resolved, each with its name, in the order of the names.
pub(crate) type NamedBodies = Vec<(Name, BodyId)>;

/// The sheets the references at `sheets` resolve to and the solids those at `solids` do
/// ([`Regeneration::resolve_bodies`]), for a feature in which sheets cut each other and solids take part.
///
/// # Errors
/// [`FeatureError::Reference`]; [`ParameterError::NotSheet`], [`ParameterError::NotSolid`] with the first body of the
/// other kind.
pub(crate) fn cutting_bodies(
    ctx: &mut Regeneration<'_>,
    sheets: Range<usize>,
    solids: Range<usize>,
) -> Result<(NamedBodies, NamedBodies), FeatureError> {
    let sheets = ctx.resolve_bodies(sheets)?;
    let solids = ctx.resolve_bodies(solids)?;
    let world = ctx.input().world();
    let other_than = |bodies: &[(Name, BodyId)], kind: BodyKind| {
        let other = bodies.iter().find(|(_, body)| world.body(*body).kind() != kind);
        other.map(|(name, _)| name.clone())
    };
    if let Some(body) = other_than(&sheets, BodyKind::Sheet) {
        return Err(FeatureError::Parameter(ParameterError::NotSheet { body }));
    }
    // One reference to a solid may resolve to the pieces it was cut into: each takes part.
    if let Some(body) = other_than(&solids, BodyKind::Solid) {
        return Err(FeatureError::Parameter(ParameterError::NotSolid { body }));
    }
    Ok((sheets, solids))
}

/// What tells a piece bounded by `bounds` from others: the names of those faces in `input`, each with the side the
/// piece lies on, [`RegionSide::Left`] in front of the face and [`RegionSide::Right`] behind it. A face without a
/// reliable name tells nothing.
pub(crate) fn bounded_by(input: &State, bounds: &[(FaceId, FaceSide)]) -> Evidence {
    let bounds = bounds.iter().map(|&(face, side)| Bound {
        entity: input.name_of(Located::Face(face)),
        side: match side {
            FaceSide::Front => RegionSide::Left,
            FaceSide::Behind => RegionSide::Right,
        },
    });
    Evidence::bounded(bounds.filter(|bound| !bound.entity.is_ambiguous()).collect())
}

/// Per pick of `picks` the pieces it picks, as their places (see the module).
///
/// # Parameters
/// - `ctx`: the feature, `picks` its references from `first` on.
/// - `pieces`: a state in which every piece is a body under its name, and those bodies.
/// - `neighbours`: per piece the ones right across the faces that bound it, each with that face as it is in the input.
///
/// # Cost
/// A resolution per pick, and the pieces reached from its hits ([`cut_from`]).
pub(crate) fn resolve_picks(
    ctx: &mut Regeneration<'_>,
    picks: &[Reference],
    first: usize,
    (state, bodies): (State, Vec<BodyId>),
    neighbours: &[&[(usize, FaceId)]],
) -> Vec<Result<Vec<usize>, FeatureError>> {
    picks
        .iter()
        .enumerate()
        .map(|(place, pick)| {
            let index = first + place;
            let resolution = ctx.resolve_in(index, &[EntityKind::Body], &state, Need::Many)?;
            let lost = || FeatureError::Reference(index, ReferenceError::Lost);
            let whole = |relation: &Relation| matches!(relation, Relation::Contains | Relation::Overlaps);
            if resolution.relations.iter().any(whole) {
                return Err(lost());
            }
            let place = |hit: &Located| bodies.iter().position(|&body| *hit == Located::Body(body));
            let hits: Vec<usize> = resolution.hits.iter().filter_map(place).collect();
            // Another body of the state under a name the pick stands for is no piece: the pick is no pick of one.
            if hits.is_empty() {
                return Err(lost());
            }
            if !resolution.relations.contains(&Relation::Inside) {
                return Ok(hits);
            }
            cut_from(ctx.input(), neighbours, pick.name(), hits).ok_or_else(lost)
        })
        .collect()
}

/// All pieces cut from the piece `pick` names, of which `hits` are those that still border on what bounded it, by the
/// pieces next to each piece, `neighbours`: the ones reached from them across cuts that faces of
/// other names than those bounds made since. None if they reach around one of the bounds, so that it bounds no longer
/// and the pick is part of a larger piece.
///
/// # Cost
/// O(cuts of the pieces reached · bounds), a comparison of names each.
fn cut_from(input: &State, neighbours: &[&[(usize, FaceId)]], pick: &Name, hits: Vec<usize>) -> Option<Vec<usize>> {
    let links = pick.links();
    let bounds: Vec<Name> = match links.last().map(|link| &link.key().evidence) {
        Some(Evidence::Bounded(bounds)) => bounds.iter().map(|bound| bound.entity.root()).collect(),
        // Something whole: every piece of it is a hit.
        _ => return Some(hits),
    };
    let bounded = |face| bounds.contains(&input.name_of(Located::Face(face)).root());
    let mut reached = hits;
    let mut next = 0;
    while next < reached.len() {
        for &(piece, face) in neighbours[reached[next]] {
            if !bounded(face) && !reached.contains(&piece) {
                reached.push(piece);
            }
        }
        next += 1;
    }
    let around = |&piece: &usize| {
        neighbours[piece]
            .iter()
            .any(|&(other, face)| bounded(face) && reached.contains(&other))
    };
    if reached.iter().any(around) {
        return None;
    }
    reached.sort_unstable();
    Some(reached)
}
