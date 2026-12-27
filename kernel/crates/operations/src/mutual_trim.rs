//! Mutual trimming: sheets that cut each other along their intersections, and solids that cut them, divided into
//! pieces at once ([`crate::OperationsWorld::divide_sheets`]), of which the caller chooses those that stay and has them
//! joined where they meet ([`crate::OperationsWorld::keep_pieces`]).
//!
//! | Step | What |
//! |---|---|
//! | 1 Meeting | where the sheets meet each other and the solids: the table of the arrangement, one participant per body |
//! | 2 Dividing | every sheet imprinted with the cuts, the solids left as they are (stamping) |
//! | 3 Pieces | the faces of a sheet that hang together across edges that are no cuts, with what bounds them |
//! | 4 Choosing | by the caller, between the two operations |
//! | 5 Dropping | the faces of the pieces that go |
//! | 6 Joining | the pieces that stay turned to face the same way, and joined along the cuts, as knitting does |
//! | 7 Bodies | per set of faces that hang together a sheet |
//!
//! Steps 1 and 2 are the arrangement (module `arrangement`) as the boolean runs it, with all sheets at once, so that
//! three sheets that meet in a point have one vertex there; step 6 is that of knitting ([`crate::knit`]).
//!
//! **What divides a sheet.** Only cuts from boundary to boundary, or closed ones. A cut that ends inside a face, because
//! the other sheet ends there, separates nothing: both of its sides are one piece, and it is removed at the end. A
//! sheet that no other body divides is one piece.
//!
//! | The pieces that stay | Joined | Not joined |
//! |---|---|---|
//! | one of either sheet at a cut | one sheet across it | two sheets that share no edge |
//! | both of one sheet at a cut and none of the other | the sheet runs on across it | alike |
//! | both of one sheet and one of the other, or four | [`KnitError::NonManifold`] with the edges there | sheets that touch |
//! | pieces that meet no other piece that stays | a sheet of their own | alike |
//! | pieces that face against each other | the sheets chosen later turned | as they were |
//! | pieces that cannot face the same way (a Möbius band) | [`KnitError::NotOrientable`] | as they were |

use std::collections::BTreeMap;

use pm_topology::{BodyCopy, BodyId, BodyKind, EdgeId, FaceId, World};

use crate::arrangement::join::{remove_slits, seal_tolerances};
use crate::arrangement::stamp::{Against, Stamped, Stamping, pieces_between};
use crate::arrangement::table::{Neighbours, Table};
use crate::arrangement::{ArrangementError, Imprint, ParticipantId, ParticipantSpec, Participants};
use crate::boolean::regions::{Class, at_seam};
use crate::knit::{KnitError, turn_and_join};
use crate::product::{arrange_sheets, give_bodies, separate_pinches};

/// The side of a face a piece lies on at the cut along it.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub enum FaceSide {
    /// The side its normal points to; outside a solid.
    Front,
    /// The side its normal points away from; inside a solid.
    Behind,
}

/// A piece of a divided sheet ([`SheetDivision`]).
///
/// Invariant: `faces` are ascending, at least one, and hang together across edges that are no cuts; `bounds` and
/// `neighbours` are ascending, each once. Established by [`crate::OperationsWorld::divide_sheets`].
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct SheetPiece {
    /// The sheet it is a piece of.
    pub sheet: BodyId,
    /// Its faces in the divided world.
    pub faces: Vec<FaceId>,
    /// The faces of the other bodies that cut it from the rest of its sheet, as they were before the division, each
    /// with the side the piece lies on there. A face along whose cut the piece runs on in its tangent plane has no
    /// side and is none of them; one that lies on both sides at two cuts is in it twice.
    pub bounds: Vec<(FaceId, FaceSide)>,
    /// The other pieces of its sheet right across its cuts, by their places in [`SheetDivision::pieces`], each with the
    /// face of another body that cuts them apart, as it was before the division; also where that face has no side.
    pub neighbours: Vec<(usize, FaceId)>,
}

/// Sheets divided by each other, between [`crate::OperationsWorld::divide_sheets`] and
/// [`crate::OperationsWorld::keep_pieces`].
///
/// Invariant: `pieces` hold every face of the sheets, each once, in the order of `sheets`; `stamped` is what stamping
/// them left. It holds for the world it was made in, until that world is changed. Established by [`divide_sheets`].
#[derive(Clone, Debug)]
pub struct SheetDivision {
    sheets: Vec<BodyId>,
    pieces: Vec<SheetPiece>,
    stamped: Stamped,
    /// The place in `sheets` of the sheet every face belongs to.
    sheet_of: BTreeMap<FaceId, usize>,
}

impl SheetDivision {
    /// The pieces, those of a sheet one after the other in the order of the sheets given.
    ///
    /// # Cost
    /// None.
    ///
    /// # Examples
    /// ```
    /// use pm_operations::SheetDivision;
    ///
    /// /// How many pieces each sheet was cut into.
    /// fn counts(division: &SheetDivision) -> Vec<usize> {
    ///     division.pieces().chunk_by(|a, b| a.sheet == b.sheet).map(|pieces| pieces.len()).collect()
    /// }
    /// ```
    pub fn pieces(&self) -> &[SheetPiece] {
        &self.pieces
    }

    /// Whether a sheet was cut into more than one piece.
    ///
    /// # Cost
    /// O(pieces).
    ///
    /// # Examples
    /// ```
    /// use pm_operations::SheetDivision;
    ///
    /// /// A division that leaves nothing to choose.
    /// fn idle(division: &SheetDivision) -> bool {
    ///     !division.divides() && division.pieces().iter().all(|piece| piece.bounds.is_empty())
    /// }
    /// ```
    pub fn divides(&self) -> bool {
        self.pieces.len() > self.sheets.len()
    }
}

/// What keeping some pieces of a division leaves ([`crate::OperationsWorld::keep_pieces`]).
///
/// Invariant: the bodies and the edges are alive. Established by [`keep_pieces`].
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct KeptPieces {
    /// The sheets that remain.
    pub bodies: Vec<BodyId>,
    /// The edges the cuts created or changed, ascending: across them faces may lie side by side on one surface, for
    /// [`crate::OperationsWorld::merge_faces_along`].
    pub edges: Vec<EdgeId>,
}

/// See [`crate::OperationsWorld::divide_sheets`].
pub(crate) fn divide_sheets(
    world: &mut World,
    sheets: &[BodyId],
    solids: &[BodyId],
) -> Result<SheetDivision, KnitError> {
    assert!(
        !sheets.is_empty() && sheets.len() + solids.len() >= 2,
        "a sheet is cut by another sheet or a solid"
    );
    for (k, &sheet) in sheets.iter().enumerate() {
        assert!(
            world.body(sheet).kind() == BodyKind::Sheet && !sheets[..k].contains(&sheet),
            "the bodies that cut each other are sheets, each named once"
        );
    }
    // The arrangement splits the edges of a solid where the sheets cut them, so a copy cuts in its place.
    let mut cutters: Vec<BodyCopy> = Vec::with_capacity(solids.len());
    for (k, &solid) in solids.iter().enumerate() {
        assert!(
            world.body(solid).kind() == BodyKind::Solid && !solids[..k].contains(&solid),
            "the cutting bodies are solids, each named once"
        );
        cutters.push(world.copy_body_mapped(solid));
    }
    let (faces_of, mut stamped) = cut_apart(world, sheets, &cutters)?;
    let original: BTreeMap<FaceId, FaceId> = cutters
        .iter()
        .flat_map(|cutter| cutter.faces.iter().map(|&(face, copy)| (copy, face)))
        .collect();
    let seams = stamped.seams();
    let mut pieces = Vec::new();
    let mut sheet_of = BTreeMap::new();
    for (k, (&sheet, faces)) in sheets.iter().zip(faces_of).enumerate() {
        sheet_of.extend(faces.iter().map(|&face| (face, k)));
        let of_sheet = pieces_between(world, &faces, |edge| seams.contains_key(&edge));
        let first = pieces.len();
        let piece_of: BTreeMap<FaceId, usize> = of_sheet
            .iter()
            .enumerate()
            .flat_map(|(place, faces)| faces.iter().map(move |&face| (face, first + place)))
            .collect();
        for faces in of_sheet {
            let (bounds, neighbours) = around(world, &faces, &seams, &piece_of, |face| {
                let before = stamped.root[&face];
                original.get(&before).copied().unwrap_or(before)
            });
            pieces.push(SheetPiece {
                sheet,
                faces,
                bounds,
                neighbours,
            });
        }
    }
    for cutter in cutters {
        world.remove_body(cutter.body);
        for (_, copy) in cutter.faces {
            stamped.root.remove(&copy);
        }
    }
    Ok(SheetDivision {
        sheets: sheets.to_vec(),
        pieces,
        stamped,
        sheet_of,
    })
}

/// The sheets `sheets` divided by each other and by `cutters`, copies of solids, which only cut: the faces of every
/// sheet after it, ascending, and what stamping them left. A sheet alone is cut by nothing.
///
/// # Errors
/// Those of the arrangement.
///
/// # Cost
/// The arrangement of the bodies: the pairs of faces whose boxes meet, and the split of every face a cut runs through.
pub(crate) fn cut_apart(
    world: &mut World,
    sheets: &[BodyId],
    cutters: &[BodyCopy],
) -> Result<(Vec<Vec<FaceId>>, Stamped), KnitError> {
    let of_sheet = |sheet: &BodyId| ParticipantSpec {
        faces: world.body(*sheet).faces().map(|f| f.id()).collect(),
        imprint: Imprint::Faces,
        embedded: true,
    };
    let mut specs: Vec<ParticipantSpec> = sheets.iter().map(of_sheet).collect();
    specs.extend(cutters.iter().map(|cutter| ParticipantSpec {
        faces: cutter.faces.iter().map(|&(_, copy)| copy).collect(),
        imprint: Imprint::EdgesOnly,
        embedded: true,
    }));
    if let [alone] = &specs[..] {
        let mut faces = alone.faces.clone();
        faces.sort_unstable();
        return Ok((vec![faces.clone()], Stamped::untouched(faces)));
    }
    let participants = Participants::new(world, specs);
    let table = Table::build(world, &participants, Neighbours::Intersected)?;
    let stamped = Stamping::plan(world, &participants, &table)?.imprint(world)?;
    let faces = (0..sheets.len()).map(|k| stamped.faces_of(&participants, ParticipantId(k)));
    Ok((faces.collect(), stamped))
}

/// What lies around the piece `faces` at the cuts `seams`: [`SheetPiece::bounds`] and [`SheetPiece::neighbours`],
/// `piece_of` giving the piece of every face of the sheet and `before` the face another one came from. A cut with the
/// piece on both sides bounds nothing.
///
/// # Cost
/// Per lane of the piece on a cut a reading of the faces there.
#[allow(clippy::type_complexity, reason = "the two lists of a piece")]
fn around(
    world: &World,
    faces: &[FaceId],
    seams: &BTreeMap<EdgeId, Vec<Against>>,
    piece_of: &BTreeMap<FaceId, usize>,
    before: impl Fn(FaceId) -> FaceId,
) -> (Vec<(FaceId, FaceSide)>, Vec<(usize, FaceId)>) {
    let piece = piece_of[&faces[0]];
    let mut bounds = Vec::new();
    let mut neighbours = Vec::new();
    for lane in faces.iter().flat_map(|&face| world.face(face).lanes()) {
        let across = lane.partner().map(|partner| piece_of[&partner.face().id()]);
        if across == Some(piece) {
            continue;
        }
        for against in seams.get(&lane.edge().id()).map_or(&[][..], |all| all) {
            let cutting: Vec<FaceId> = match against {
                Against::Face { face, .. } => vec![before(*face)],
                Against::Edge(edge) => world.edge(*edge).faces().map(|face| before(face.id())).collect(),
            };
            neighbours.extend(
                across
                    .into_iter()
                    .flat_map(|at| cutting.iter().map(move |&face| (at, face))),
            );
            let side = match at_seam(world, lane, against) {
                Some(Class::Outside) => FaceSide::Front,
                Some(Class::Inside) => FaceSide::Behind,
                Some(Class::On(_)) | None => continue,
            };
            bounds.extend(cutting.into_iter().map(|face| (face, side)));
        }
    }
    bounds.sort_unstable();
    bounds.dedup();
    neighbours.sort_unstable();
    neighbours.dedup();
    (bounds, neighbours)
}

/// See [`crate::OperationsWorld::keep_pieces`].
pub(crate) fn keep_pieces(
    world: &mut World,
    division: &SheetDivision,
    keep: &[bool],
    join: bool,
) -> Result<KeptPieces, KnitError> {
    let SheetDivision {
        sheets,
        pieces,
        stamped,
        sheet_of,
    } = division;
    assert_eq!(keep.len(), pieces.len(), "every piece of a division stays or goes");
    assert!(keep.contains(&true), "at least one piece stays");
    for (piece, _) in pieces.iter().zip(keep).filter(|&(_, &stays)| !stays) {
        for &face in &piece.faces {
            world.remove_face(face);
        }
    }
    let bodies = if join {
        let (left, gone): (Vec<BodyId>, Vec<BodyId>) = sheets
            .iter()
            .partition(|&&sheet| world.body(sheet).faces().next().is_some());
        for sheet in gone {
            world.remove_body(sheet);
        }
        // What stays of a sheet turns piece by piece, each a shell meanwhile.
        for &sheet in &left {
            world.regroup_shells(sheet);
        }
        turn_and_join(world, &left, stamped)?;
        let shells = world.gather_shells(&left);
        separate_pinches(world, left[0]);
        let whole = shells.into_iter().map(|shell| (shell, Vec::new())).collect();
        let place = |face: FaceId| {
            let sheet = sheets[sheet_of[&face]];
            left.iter()
                .position(|&body| body == sheet)
                .expect("a face that stays keeps its sheet")
        };
        let bodies = give_bodies(world, &left, BodyKind::Sheet, whole, place);
        remove_slits(world, stamped);
        bodies
    } else {
        remove_slits(world, stamped);
        arrange_sheets(world, sheets)
    };
    let mut edges = stamped.touched(world);
    edges.sort_unstable();
    edges.dedup();
    seal_tolerances(world, &edges).map_err(ArrangementError::from)?;
    Ok(KeptPieces { bodies, edges })
}
