//! The local operation on a solid ([`crate::OperationsWorld::local_operation`]): the faces chosen get an image other
//! than the identity (moved along their normals, drafted), every other face keeps its place, and the result is the
//! regularized raw image of the solid, each piece of it moved by its own faces alone
//! ([`crate::solid_offset::image_of_solid`]), with one rule for the rounds and chamfers of the solid: a blend is no
//! face with a shape of its own but the blend of the sharp edge between its two supports, as the solid records it
//! ([`BlendKind`]). The operation acts on the solid without the blends that touch what it changes and builds them again
//! on the result:
//!
//! 1. **The blends taken out** ([`taken_out`]) are the smallest set T of blend faces with: every blend one of whose
//!    supports is chosen, as its face records them ([`pm_topology::BlendSide`]); every blend that is chosen itself
//!    (it gets no image, it has no shape to move); every blend that shares an edge with a blend of T. Every other
//!    blend stays a face of the solid while the solid with it takes its image: the skin grows or cuts a blend that
//!    only ends at a chosen face, and leaves one away from them as it is. Where the solid has no image so, or a blend
//!    left in it does not stay the blend of its edge (it has come to lie beside a face that was not beside it,
//!    [`BlendsLeft::hold`], or what bounds it has changed and it no longer reads as the blend of an edge,
//!    [`BlendsLeft::read`]), the operation acts on the solid without more of its blends: without those that meet a
//!    chosen face, at an edge or at a vertex ([`Touched::Meeting`]), and where that gives no result either, on the
//!    sharp solid without any blend ([`Touched::All`]): a loop along a blend has smooth edges, on which nothing is
//!    told to stand ([`crate::OperationsWorld::offset_solid`], the solid taken by its features).
//! 2. **The layers** ([`layers`]): a blend of T may stand on another blend of T, one of its supports. A blend is taken
//!    out before the blends it stands on, so T falls into layers: layer 0 the blends that stand on none of T, layer
//!    k + 1 those that stand on one of layer k and on none above it. Faces joined at an edge that is an end of both (a
//!    cross curve of one chain, a mitre, an edge of a corner face or an end face) are taken out together and lie in one
//!    layer.
//! 3. **Taken out** ([`take_out`]), layer by layer from the highest down, each on the solid the layers above have
//!    left: the sharp edges under them come back, on a working copy of the world. The faces of one chain are bands
//!    read in the direction of the chain, those that follow each other on one pair of supports one band
//!    ([`crate::blend::BandChain`]). A layer is taken out by the growth of the two supports of each band to one sharp
//!    vertex per end ([`crate::blend::unblend`]), which keeps the body, or, where the faces around an end do not meet
//!    in one point (a band whose end ran over a corner of its support, a face that stands on a band), by the faces
//!    around the blends, each grown on its surface until it meets the others ([`crate::blend::unblend_beside`]): a
//!    new body, which the operation reads by what its objects were in the solid given ([`Place`]). Both give the same
//!    solid where both have a result.
//! 4. **The offset of the solid** without them, the faces under their images.
//! 5. **Built again** ([`built_again`]), call by call: the blends record which of them one call of the blend built,
//!    with its corners, its policy of overflows and its order ([`pm_topology::BlendCall`]), and the same calls are made
//!    again ([`crate::blend::blend_again`]) in their order ([`crate::blend::calls`]), each on the result of the one
//!    before. A band is the blend of the edges between its two supports, so in the result it is the
//!    blend of the edges between the faces that descend from its supports by their names ([`Descent`],
//!    [`is_support`]), which every face keeps under the operation and every blend built again keeps, and a face the
//!    regularization merged with a face beside it holds with the name of that face, whatever the operation made of
//!    those edges: a band that is of the
//!    blend of all its supports share ([`leads`]) is built on all of them in every solid of the result, and is gone
//!    where there is none; a chain with a band beside an edge its supports share and that was left sharp, with one of
//!    two different blends between the same faces or with a course is told apart by its one path ([`chain_path`]),
//!    from an end of the chain, per band its edges walked with the left support of the chain on its left, and among
//!    several such paths the one between the faces the two ends of the chain lay on ([`chain_ends`]). Each blend
//!    is built with its cross section and its name, with the corners and ends its call makes: a
//!    corner face or an end face in the place of one taken out keeps its name ([`joint_names`]), and a face of a band
//!    the name of the face of the band as it was at its place.
//!
//! | Situation | Result |
//! |---|---|
//! | no blend touches what the operation changes | the offset of the solid as it is |
//! | every face chosen is a blend | [`LocalOperationError::OnlyBlends`] |
//! | a blend of T stands on another blend of T | taken out before it, built again after it |
//! | blends of T that stand on each other in a ring | [`RebuildError::InTheWay`] |
//! | a blend of T built for an edge that this stage cannot take out | [`RebuildError::InTheWay`] |
//! | a reading the operation fails at | read as an ordinary face, and the operation runs again |
//! | a reading chosen | it moves as the face it is |
//! | a blend no support of which is chosen, the solid with it has an image | stays a face, grown or cut by its skin |
//! | such blends, the solid with them has no image | those at chosen faces taken out, then all, and built again |
//! | such a blend, a face of another name beside it in the result | that result dropped, more blends taken out |
//! | such a blend that met a moved face or lost a face beside it, no blend of an edge in the result but one before | the same |
//! | such a blend, no blend of an edge before either (a rib notches it), within the data of its surface | stays a face, cut by its skin |
//! | such a blend, no blend of an edge before either, beyond the data of its surface | that result dropped, more blends taken out |
//! | the supports of a band share no edge in the result | the blend is gone |
//! | a band of all its supports share, its edge opened, closed, split or in two solids | built on every edge of them |
//! | a chain with a band told apart by its path, with one path in the result | built on that path |
//! | such a chain with several paths, one of them between the faces at its ends | built on that path |
//! | such a chain without a path in the result or with several its ends do not tell apart, a band told apart by it with edges | [`RebuildError::InTheWay`] |
//! | the blend does not fit its edges in the result | [`RebuildError::Fails`] |
//!
//! **Readings.** A blend whose face records the faces of the edge it was built for binds the operation, as do a
//! corner face and an end face: the operation is refused rather than built against the old blend surface. A blend
//! without that record is a reading of its face ([`is_reading`]), as the recognition of the blends of a body read
//! from a file writes it, and binds nothing: a face chosen that records one is the face it is, and where the
//! operation fails with the readings of the solid it reads as ordinary faces those its failure names, or all of them
//! where it names none, and runs again ([`local_operation`]).
//!
//! **Stage.** Taken out are bands between two supports (a ball with any curve between its contacts: the arc, a conic,
//! the curvature-continuous section; or a chamfer) that end at vertices, where they meet other bands in mitres, the
//! next band of their chain on other supports, or faces that cap them, or that are rings: of a constant cross section,
//! the faces of one chain on one pair of supports one band,
//! or with a course along an open run, whose faces are one band from end to end of the run and are built again by the
//! control places of the course at the same shares of the length of the run in the result, or around a closed run,
//! whose faces are one ring and whose closed sharp edge carries the place where the run closes as a vertex, from which
//! the control places are taken at the same shares in the result. With them go the corner faces where they meet and the
//! end faces that close them: the bands a corner face joins end at the point of their supports, and those of an end
//! face at the vertex where its chain ended. Every other blend in T is in the way: a run of a course whose supports
//! change, a band whose sides its face does not record, an end of bands with fewer than three supports and no edge that
//! arrives, a closed run whose edge in the result is no closed edge with that vertex. A round of a chord width is built again with its width, its ball solved anew on its new edge.

mod cavity;

use std::collections::{BTreeMap, BTreeSet};

use pm_geometry::{BlendSection, SurfaceEval};
use pm_naming::Name;
use pm_oriented_geometry::prelude::*;
use pm_topology::{BlendKind, BlendSide, BodyId, BodyKind, EdgeId, FaceId, FaceRef, LaneRef, VertexId, World};

use crate::blend::{
    BandChain, BlendError, Joint, JointNames, LeftLane, Spine, Unblended, blend_again, calls, left_lanes, paths_of,
    unblend, unblend_beside,
};
use crate::patch::Patched;
use crate::skin::{FaceImage, SkinCell, SkinError, SkinFace};
use crate::solid_offset::{self, SolidOffsetError};

/// Why a local operation on a solid has no result.
#[derive(Clone, Debug, PartialEq)]
pub enum LocalOperationError {
    /// Every face chosen is a blend: a blend has no shape of its own to move, so nothing changes. The size of a blend
    /// is changed in the feature that made it.
    OnlyBlends,
    /// The offset of the solid without the blends taken out fails. Its objects are those of the solid given.
    Offset(SolidOffsetError),
    /// The offset of the solid without the blends taken out fails at an object the solid given does not hold: a sharp
    /// edge under a blend taken out, or a vertex at which such edges end. The blend faces of the solid given that the
    /// object lies under ([`blends_over`]), and the failure: its objects are those of a working copy that is dropped,
    /// so it tells the kind of the failure and the blends tell where.
    OffsetUnderBlends(Vec<FaceId>, SolidOffsetError),
    /// A blend taken out is not built again.
    Rebuild(RebuildError),
}

/// Why a blend that a local operation takes out is not built again. Each names the blend faces of the solid given.
#[derive(Clone, Debug, PartialEq)]
pub enum RebuildError {
    /// The blend cannot be taken out at this stage (a course on a closed run that has lost the place where it closes, a
    /// band whose sides its face does not record), its sharp edge or the sharp vertex at an end cannot be brought back,
    /// its supports share another edge besides it, or its chain of several bands has no one path in the result: the
    /// operation is refused rather than built against the old blend surface.
    InTheWay(FaceId),
    /// The blends built again on one solid of the result fail with this error of the blend. Its objects are those of
    /// a working copy that is dropped: it tells the kind of the failure, not where.
    Fails(Vec<FaceId>, Box<BlendError>),
}

/// Whether the blend the face `face` records binds an operation: a round or chamfer with the record of the faces of
/// the edge it was built for ([`pm_topology::BlendEdge`]), a corner face or an end face, as the blend writes them. A
/// record without its edge is a reading of the face ([`is_reading`]) and binds nothing; a face without a blend has
/// none.
///
/// # Cost
/// O(1).
pub(crate) fn binds(face: FaceRef<'_>) -> bool {
    face.blend().is_some() && !is_reading(face)
}

/// Whether the blend the face `face` records is a reading of the face: a round or chamfer without the record of the
/// faces of an edge it was built for, as the recognition of the blends of a body writes it. Nothing but the shape of
/// the face says that it is to follow an edge.
///
/// # Cost
/// O(1).
pub(crate) fn is_reading(face: FaceRef<'_>) -> bool {
    matches!(face.blend(), Some(BlendKind::Section(_, None)))
}

/// What a face recorded of a reading before it was read as an ordinary face ([`read_as_faces`]): the face, its
/// record and the sides of its lanes in the order of its loops.
type Forgotten = (FaceId, BlendKind, Vec<Option<BlendSide>>);

/// Reads the faces among `faces` that record a reading ([`is_reading`]) as the ordinary faces they are: the record of
/// each and the sides its lanes record are forgotten. The edges stay smooth where they are: the faces still touch.
///
/// # Returns
/// What each of those faces recorded, for [`remember`].
///
/// # Cost
/// O(lanes of the faces).
fn read_as_faces(world: &mut World, faces: &[FaceId]) -> Vec<Forgotten> {
    let mut forgotten = Vec::new();
    for &face in faces {
        let recorded = world.face(face);
        if !is_reading(recorded) {
            continue;
        }
        let Some(kind) = recorded.blend().cloned() else {
            continue;
        };
        let sides: Vec<Option<BlendSide>> = recorded.lanes().map(|lane| lane.blend_side()).collect();
        world.face_mut(face).set_blend(None);
        world.face_mut(face).set_blend_sides(&vec![None; sides.len()]);
        forgotten.push((face, kind, sides));
    }
    forgotten
}

/// Records on the faces of `forgotten` again what [`read_as_faces`] forgot of them.
///
/// # Preconditions
/// The faces exist in `world` with the lanes they had.
///
/// # Cost
/// O(lanes of the faces).
fn remember(world: &mut World, forgotten: Vec<Forgotten>) {
    for (face, kind, sides) in forgotten {
        world.face_mut(face).set_blend(Some(kind));
        world.face_mut(face).set_blend_sides(&sides);
    }
}

/// The blend faces of the solid given that the failure `failure` of a local operation names: the blend in the way,
/// the blends that are not built again, the blends over the object the offset fails at.
fn blends_of(failure: &LocalOperationError) -> &[FaceId] {
    match failure {
        LocalOperationError::Rebuild(RebuildError::InTheWay(face)) => std::slice::from_ref(face),
        LocalOperationError::Rebuild(RebuildError::Fails(blends, _))
        | LocalOperationError::OffsetUnderBlends(blends, _) => blends,
        LocalOperationError::OnlyBlends | LocalOperationError::Offset(_) => &[],
    }
}

/// See [`crate::OperationsWorld::local_operation`].
pub(crate) fn local_operation(
    world: &mut World,
    body: BodyId,
    chosen: &[FaceId],
    image: impl Fn(FaceId) -> FaceImage,
    name: impl Fn(SkinCell<'_>) -> Name,
) -> Result<Vec<BodyId>, LocalOperationError> {
    assert!(
        world.body(body).kind() == BodyKind::Solid,
        "a local operation acts on a solid"
    );
    assert!(
        !chosen.is_empty() && chosen.iter().all(|&f| world.face(f).body().id() == body),
        "a local operation changes faces of its solid"
    );
    // A reading binds nothing. A face chosen that records one is the face whoever chose it means; and where the
    // operation fails with the readings of the solid, it reads as ordinary faces those the failure names (they cannot
    // be taken out, the solid has no image under them, they are not built again), or every one where it names none,
    // and runs again: its result is then that of the solid without them. The solid given keeps its records, and a
    // failure is the first, that of the operation with the blends as the solid records them.
    let mut work = world.clone();
    let mut forgotten = read_as_faces(&mut work, chosen);
    let images: BTreeMap<FaceId, FaceImage> = chosen
        .iter()
        .filter(|&&f| work.face(f).blend().is_none())
        .map(|&f| (f, image(f)))
        .collect();
    if images.is_empty() {
        return Err(LocalOperationError::OnlyBlends);
    }
    assert!(
        images.values().all(|i| !i.is_identity()),
        "the image of a face chosen is not the identity"
    );
    let mut first: Option<LocalOperationError> = None;
    loop {
        let failure = match as_recorded(&mut work, body, chosen, &images, &name) {
            Ok(result) => {
                remember(&mut work, forgotten);
                *world = work;
                return Ok(result);
            }
            Err(failure) => failure,
        };
        let readings_among = |faces: &mut dyn Iterator<Item = FaceId>| -> Vec<FaceId> {
            faces.filter(|&face| is_reading(work.face(face))).collect()
        };
        let named = readings_among(&mut blends_of(&failure).iter().copied());
        let read = if named.is_empty() {
            readings_among(&mut work.body(body).faces().map(|face| face.id()))
        } else {
            named
        };
        if read.is_empty() {
            return Err(first.unwrap_or(failure));
        }
        forgotten.extend(read_as_faces(&mut work, &read));
        first.get_or_insert(failure);
    }
}

/// The local operation on the solid `body` with every blend as the solid records it
/// ([`crate::OperationsWorld::local_operation`]), the faces `chosen` under their images `images`: the blends that
/// touch what it changes are taken out and built again, whoever recorded them.
///
/// # Preconditions
/// As for [`crate::OperationsWorld::local_operation`]; `images` holds the image of every face chosen that is no
/// blend, at least one, none of them the identity.
///
/// # Errors
/// As for [`crate::OperationsWorld::local_operation`] but [`LocalOperationError::OnlyBlends`]; the world is as it was
/// then.
///
/// # Cost
/// That of [`crate::OperationsWorld::local_operation`] with the blends as recorded, without its runs again.
fn as_recorded(
    world: &mut World,
    body: BodyId,
    chosen: &[FaceId],
    images: &BTreeMap<FaceId, FaceImage>,
    name: &impl Fn(SkinCell<'_>) -> Name,
) -> Result<Vec<BodyId>, LocalOperationError> {
    let image_of = |f: FaceId| images.get(&f).cloned().unwrap_or_else(FaceImage::identity);
    let is_chosen = |f: FaceId| chosen.contains(&f);
    let mut tried: Option<Vec<FaceId>> = None;
    let mut first: Option<(Stage, LocalOperationError)> = None;
    for reach in [Touched::Standing, Touched::Meeting, Touched::All] {
        let taken = taken_out(world, body, &is_chosen, reach);
        if tried.as_ref() == Some(&taken) {
            continue;
        }
        let result = layers(world, &taken).map_err(in_the_way).and_then(|levels| {
            if reach == Touched::Standing
                && let Some(top) = above_stationary_supports(world, &levels, chosen)
                && let Ok(Some(result)) = without_blends(world, body, top, &image_of, name)
            {
                return Ok(Some(result));
            }
            without_blends(world, body, &levels, &image_of, name)
        });
        match result {
            Ok(Some(result)) => return Ok(result),
            // A blend left in the solid is no longer the blend of its edge: more blends are taken out.
            Ok(None) => {}
            Err(failure) => {
                // The solid with the blends left in it has no image: more of them are taken out.
                let widens = failure.0 == Stage::Image
                    && matches!(
                        failure.1,
                        LocalOperationError::Offset(SolidOffsetError::Skin(_))
                            | LocalOperationError::OffsetUnderBlends(_, SolidOffsetError::Skin(_))
                    );
                // The failure of the reach that got furthest says why, and of two that got equally far the narrower.
                if first.as_ref().is_none_or(|(stage, _)| failure.0 > *stage) {
                    first = Some(failure);
                }
                if !widens {
                    break;
                }
            }
        }
        tried = Some(taken);
    }
    let (_, failure) = first.expect(
        "a result that does not hold has a blend left in it, which the widest reach takes out, and that run ends with \
         its result, which holds, or with its failure",
    );
    if let [floor] = chosen
        && let Some(result) = cavity::edited(world, *floor, &image_of(*floor), name)
    {
        return Ok(vec![result]);
    }
    Err(failure)
}

/// Advance the end of one component along its straight walls, on the solid without the
/// rounds standing on it. Rebuild the rounds and reconsider only the inferred blends cut
/// by the new boundary. The original solid and its records are unchanged.
///
/// # Preconditions
/// The named solid owns the one chosen Face. The ordinary local edit failed.
///
/// # Errors
/// Returns None unless the end bounds a prism and the resulting solid admits the rebuild.
///
/// # Cost
/// One working copy. One layer removal, prism, union, merge, crossing check and rebuild
/// per attempt. Each retry discards a distinct inferred blend in the working copy.
pub(crate) fn advance_end(
    world: &mut World,
    body: BodyId,
    end: FaceId,
    image: &FaceImage,
    name: &impl Fn(SkinCell<'_>) -> Name,
) -> Option<BodyId> {
    if !matches!(world.face(end).surface(), pm_geometry::Surface::Plane(_)) || image.is_on_steps() {
        return None;
    }
    let image_of = |face| {
        if face == end {
            image.clone()
        } else {
            FaceImage::identity()
        }
    };
    let grow = |work: &mut World, place: &Place| {
        let at = place.now(end);
        let mut scratch = World::new();
        let copy = scratch.copy_body_from(work, place.body);
        let Some(&(_, cap)) = copy.faces.iter().find(|&&(old, _)| old == at) else {
            return Ok(None);
        };
        solid_offset::name_copy(&mut scratch, &copy, &|cell| name(place.given_cell(cell)));
        Ok(crate::sides::grow_end(&mut scratch, cap, image).map(|body| vec![work.copy_body_from(&scratch, body).body]))
    };
    let mut work = world.clone();
    read_as_faces(&mut work, &[end]);
    loop {
        let standing = taken_out(&work, body, &|f| f == end, Touched::Standing);
        let levels = layers(&work, &standing).ok()?;
        match on_sharp(&mut work, body, &levels, &image_of, name, grow) {
            Ok(Some(result)) => {
                let [one] = result[..] else {
                    return None;
                };
                return Some(world.copy_body_from(&work, one).body);
            }
            Err((Stage::Image, LocalOperationError::Rebuild(RebuildError::InTheWay(face))))
                if is_reading(work.face(face)) =>
            {
                read_as_faces(&mut work, &[face]);
            }
            Ok(None) | Err(_) => return None,
        }
    }
}

/// What the blends left in the solid of a local operation have around them before it ([`blends_left`]): what its
/// result is held against, since a blend left in the solid is a face like any other for the skin and stays the blend
/// of its edge only while what bounds it stays what it was.
struct BlendsLeft {
    /// For each surviving blend name, the neighbours expected along its Edges, including their descendants
    /// when a step merges with a wall.
    beside: BTreeMap<Name, Vec<Descent>>,
    /// The names of blends for which the move changes an incident Edge or Vertex.
    met: Vec<Name>,
    /// A removed blend met a retained blend. Unblending changes the latter's neighbours.
    beside_removed: bool,
}

/// What the blend faces of `body` outside `taken` have around them ([`BlendsLeft`]), by the names the faces have in
/// a result of the operation (`name`). A step at a cap keeps the end of the stationary blend. There the
/// expected neighbour is the step itself and the moved cap no longer bounds the blend. At a Vertex
/// every incident Lane of a moved Face must leave its Edge in place to keep the same bound.
///
/// # Preconditions
/// Each layer in `taken` is sorted by Face ID as returned by [`layers`].
///
/// # Cost
/// O(Edges and Vertices of the blend Faces left · Lanes at each), and a comparison of names per name found.
/// For n incident Lanes moved on steps, O(n) storage and O(log n) per visit, measuring each Lane once.
/// For each Face and incident Lane, one binary search in each layer until the Face is found.
/// One pass over the Faces to find prior merges, then one pass over those merges per neighbour.
fn blends_left(
    world: &World,
    body: BodyId,
    taken: &[Vec<FaceId>],
    image: &impl Fn(FaceId) -> FaceImage,
    name: &impl Fn(SkinCell<'_>) -> Name,
) -> BlendsLeft {
    let named = |face: FaceRef<'_>| name(SkinCell::Face(face.id(), face.name()));
    let merged: Vec<_> = world
        .body(body)
        .faces()
        .filter(|f| f.name().parts().len() > 1)
        .collect();
    let removed = |id| taken.iter().any(|layer| layer.binary_search(&id).is_ok());
    let mut left = BlendsLeft {
        beside_removed: false,
        beside: BTreeMap::new(),
        met: Vec::new(),
    };
    let mut steps = BTreeMap::new();
    let mut stands = |lane: LaneRef<'_>, moved: &FaceImage| {
        moved.is_on_steps()
            && *steps.entry(lane.id()).or_insert_with(|| {
                lane.partner().is_some_and(|p| {
                    p.blend_side().is_none() && image(p.face().id()).is_identity() && moved.leaves_edge(lane)
                })
            })
    };
    for face in world.body(body).faces() {
        if face.blend().is_none() || removed(face.id()) {
            continue;
        }
        let own = named(face);
        let neighbours = left.beside.entry(own.clone()).or_default();
        for lane in face.lanes() {
            for other in lane.edge().lanes() {
                left.beside_removed |= removed(other.face().id());
                let neighbour = if stands(other, &image(other.face().id())) {
                    Descent {
                        name: name(SkinCell::Step(lane.edge().id(), lane.edge().name())),
                        apart: Vec::new(),
                    }
                } else {
                    Descent::among(other.face(), merged.iter().copied(), |id| named(world.face(id)))
                };
                if !neighbours.contains(&neighbour) {
                    neighbours.push(neighbour);
                }
            }
        }
        let changes = |lane: LaneRef<'_>| {
            let moved = image(lane.face().id());
            !moved.is_identity() && !stands(lane, &moved)
        };
        if meets(face, changes) && !left.met.contains(&own) {
            left.met.push(own);
        }
    }
    left
}

/// Whether any Lane at a Vertex or an Edge of the blend satisfies `chosen`. Each Vertex starts a Lane
/// of the blend. A closed Edge without a Vertex is visited directly.
///
/// # Cost
/// O(Edges and Vertices of the Face · Lanes at each), without allocation.
fn meets(face: FaceRef<'_>, chosen: impl FnMut(LaneRef<'_>) -> bool) -> bool {
    let incident = face.lanes().filter_map(|l| l.start_vertex()).flat_map(|v| v.edges());
    incident
        .chain(face.edges().filter(|e| e.start().is_none()))
        .flat_map(|e| e.lanes())
        .any(chosen)
}

impl BlendsLeft {
    /// Whether the blends left in the solid have beside them, in the `result` of the operation, only descendants
    /// of their expected neighbours. A step merging with an adjacent wall retains the identity of both.
    /// A face that comes to lie beside a blend (a ball
    /// grown into the round of a rim) has cut its edge as well, and the blend of what is left of that edge is built
    /// anew.
    ///
    /// # Cost
    /// One lookup per Face among the original blend names. For each match, check its neighbours
    /// along each Edge against the expected names.
    fn hold(&self, world: &World, result: &[BodyId]) -> bool {
        // A cap can cut a section free of a support. Its Face still has the original name even
        // after losing the blend record. A new neighbour there still calls for rebuilding.
        self.cut(world, result).is_none()
    }

    /// The name of a surviving blend that has acquired a new neighbour.
    fn cut<'a>(&'a self, world: &World, result: &[BodyId]) -> Option<&'a Name> {
        if self.beside.is_empty() {
            return None;
        }
        result
            .iter()
            .flat_map(|&body| world.body(body).faces())
            .filter_map(|face| {
                let (own, before) = self.beside.get_key_value(face.name())?;
                face.edges()
                    .any(|e| {
                        e.faces()
                            .any(|other| !before.iter().any(|source| source.held_by(other.name())))
                    })
                    .then_some(own)
            })
            .min()
    }

    /// A newly adjacent Face requires a wider reach. For an inferred blend identify the
    /// reading that reached the obstruction, so a failed wider rebuild can reconsider that
    /// reading before unrelated ones. IDs in the error belong to the original solid.
    fn image_holds(
        &self,
        world: &World,
        result: &[BodyId],
        original: &World,
        body: BodyId,
        name: &impl Fn(SkinCell<'_>) -> Name,
    ) -> Result<bool, (Stage, LocalOperationError)> {
        let Some(own) = self.cut(world, result) else {
            return Ok(self.read(world, result) || self.keeps_its_faces((world, result), (original, body), name));
        };
        let reading = original
            .body(body)
            .faces()
            .filter(|&f| is_reading(f) && name(SkinCell::Face(f.id(), f.name())) == *own)
            .map(|f| f.id())
            .min();
        if let Some(face) = reading {
            return Err((Stage::Image, LocalOperationError::Rebuild(RebuildError::InTheWay(face))));
        }
        Ok(false)
    }

    /// Whether the blends left in the solid whose bounds the operation changed are, in its `result`, blends of
    /// edges of the result: those that met a face the operation moved, and those that have lost a name that was
    /// beside them (the face that cut them has left). Each of them is read from the result as a blend is read to be
    /// taken out, with the blends it shares an edge with and those that stand on them ([`taken_out`], [`layers`],
    /// [`unblend`] on a copy of the world): a band between its two supports whose ends have their sharp vertices and
    /// whose sharp edge runs between them. A band that a moved face cuts beyond the end of its edge, or that ends at
    /// an edge between its own supports where a face has left, is none, and neither is a blend this stage does not
    /// read ([`can_be_taken_out`]).
    ///
    /// # Cost
    /// Nothing where no blend left met a moved face or lost a name. Otherwise one working copy for
    /// the check through the band ends. If that is inconclusive, another copy for complete removal.
    fn read(&self, world: &World, result: &[BodyId]) -> bool {
        let changed = self.changed(world, result);
        result
            .iter()
            .all(|&body| are_blends_of_edges(world, body, &blends_named(world, body, |name| changed.contains(&name))))
    }

    /// Whether each blend left in the solid whose bounds the operation changed ([`BlendsLeft::changed`]) is, in the
    /// `result` of `world`, the blend of an edge ([`are_blends_of_edges`]), or was none in the solid given either,
    /// `body` of `original`, and lies within the data its Surface had there. E.g. a round that a rib notches: with
    /// the rib across one of its contact curves it has no sharp edge that could be read, and is an ordinary Face that
    /// the flank of the rib cuts elsewhere as the rib leans. A blend that the operation makes unreadable is none of
    /// these, and neither is one that grew beyond its data.
    ///
    /// # Cost
    /// Per changed blend that of [`are_blends_of_edges`] on every solid of the result and, where it is none, on the
    /// solid given.
    fn keeps_its_faces(
        &self,
        (world, result): (&World, &[BodyId]),
        (original, body): (&World, BodyId),
        name: &impl Fn(SkinCell<'_>) -> Name,
    ) -> bool {
        self.changed(world, result).into_iter().all(|own| {
            let now: Vec<(BodyId, Vec<FaceId>)> = result
                .iter()
                .map(|&body| (body, blends_named(world, body, |name| name == own)))
                .collect();
            if now.iter().all(|(body, faces)| are_blends_of_edges(world, *body, faces)) {
                return true;
            }
            let given: Vec<FaceId> = original
                .body(body)
                .faces()
                .filter(|face| face.blend().is_some() && name(SkinCell::Face(face.id(), face.name())) == *own)
                .map(|face| face.id())
                .collect();
            let within = |face: FaceId| {
                let window = world.face(face).uv_box();
                given.iter().any(|&g| {
                    let limits = original.face(g).surface().domain(window).limits;
                    limits.iter().all(|limit| limit.is_none())
                })
            };
            !are_blends_of_edges(original, body, &given) && now.iter().flat_map(|(_, faces)| faces).all(|&f| within(f))
        })
    }

    /// The names of the blends left in the solid whose bounds the operation changed, in its `result`: those that met a
    /// Face it moved, and those that have lost a name that was beside them.
    ///
    /// # Cost
    /// Per blend the names beside its Faces in the result.
    fn changed(&self, world: &World, result: &[BodyId]) -> Vec<&Name> {
        let blends = |body: BodyId| world.body(body).faces().filter(|face| face.blend().is_some());
        // A name beside the blend of a name is lost where no face of that name in the result has it beside it.
        let lost = |own: &Name, before: &[Descent]| {
            let now: Vec<&Name> = result
                .iter()
                .flat_map(|&body| blends(body))
                .filter(|face| face.name() == own)
                .flat_map(|face| {
                    face.edges()
                        .flat_map(|e| e.faces().collect::<Vec<_>>())
                        .collect::<Vec<_>>()
                })
                .map(|other| other.name())
                .collect();
            before.iter().any(|source| !now.iter().any(|name| source.held_by(name)))
        };
        self.beside
            .iter()
            .filter(|(own, before)| self.met.contains(own) || lost(own, before))
            .map(|(own, _)| own)
            .collect()
    }
}

/// The blend Faces of `body` whose names `chosen` holds.
///
/// # Cost
/// One pass over the Faces.
fn blends_named(world: &World, body: BodyId, chosen: impl Fn(&Name) -> bool) -> Vec<FaceId> {
    world
        .body(body)
        .faces()
        .filter(|face| face.blend().is_some() && chosen(face.name()))
        .map(|face| face.id())
        .collect()
}

/// Whether the blend Faces `faces` of `body` are the blends of edges: they are read as blends are to be taken out, with
/// the blends they share an edge with and those that stand on them ([`taken_out`], [`layers`], [`take_out`] on a copy
/// of the world). No Faces are.
///
/// # Cost
/// Nothing without Faces. Otherwise one working copy for the check through the band ends, and where that is
/// inconclusive another one for the complete removal.
fn are_blends_of_edges(world: &World, body: BodyId, faces: &[FaceId]) -> bool {
    if faces.is_empty() {
        return true;
    }
    let taken = taken_out(world, body, &|f| faces.contains(&f), Touched::Standing);
    if taken.iter().any(|&f| !can_be_taken_out(world.face(f))) {
        return false;
    }
    let Ok(layers) = layers(world, &taken) else {
        return false;
    };
    if crate::blend::readable_at_ends(world, &layers) {
        return true;
    }
    let mut copy = world.clone();
    let mut place = Place::of(body);
    layers
        .iter()
        .rev()
        .all(|layer| take_out(&mut copy, &mut place, layer).is_ok())
}

/// How far a local operation got with one set of blends taken out ([`without_blends`]), in the order of its steps.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
enum Stage {
    /// The blends are taken out of the solid.
    TakenOut,
    /// The solid without them takes its image.
    Image,
    /// The blends are built again on the image.
    BuiltAgain,
}

/// The blends taken out (`unblended`, by their faces in the solid given) that the objects of `error` lie under which
/// only the working copy `work` holds, not `world`, the world given: a sharp edge lies under its blend, a vertex or
/// another edge under the blends whose sharp edges end at it or share a vertex with it. An object of the working copy
/// that lies under none of them in particular was still made by taking the blends out, and stands for all of them.
/// Empty where `world` holds every object `error` names, and for a failure that names none (a boolean between pieces).
/// Ascending, each once.
///
/// The layers of `unblended` were taken out one after the other, and a layer taken out replaces edges the layers
/// before it left: a sharp edge of an earlier layer that `work` no longer holds ends at no vertex of it and is found
/// at none.
///
/// An object of the working copy is one of the world given where `place` gives it there ([`Place::given_edge`] and
/// those beside it).
///
/// # Preconditions
/// `work` is a version of `world` in which the blends of `unblended` are taken out, as the failed offset left it:
/// unchanged; `place` is where the solid stands in it.
///
/// # Cost
/// O(sharp edges of `unblended`) per object the failure names, of which there are at most two.
fn blends_over(
    world: &World,
    work: &World,
    place: &Place,
    unblended: &[&Unblended],
    error: &SolidOffsetError,
) -> Vec<FaceId> {
    let SolidOffsetError::Skin(skin) = error else {
        return Vec::new();
    };
    let step = |face: &SkinFace| match *face {
        SkinFace::Step(edge) => Some(edge),
        SkinFace::Image(_) => None,
    };
    let image = |face: &SkinFace| match *face {
        SkinFace::Image(face) => Some(face),
        SkinFace::Step(_) => None,
    };
    let (faces, edges, vertices): (Vec<FaceId>, Vec<EdgeId>, Vec<VertexId>) = match skin {
        SkinError::SurfaceEnds(face) | SkinError::LoopsPass(face) | SkinError::Unclosed(face) => {
            (vec![*face], Vec::new(), Vec::new())
        }
        SkinError::Collapses(edge) | SkinError::EdgeLost(edge) | SkinError::Steps(edge) => {
            (Vec::new(), vec![*edge], Vec::new())
        }
        SkinError::VertexSplits(vertex) | SkinError::VertexEnds { vertex, .. } | SkinError::OverlapsAtRim(vertex) => {
            (Vec::new(), Vec::new(), vec![*vertex])
        }
        SkinError::Crosses(a, b) => (
            [a, b].into_iter().filter_map(image).collect(),
            [a, b].into_iter().filter_map(step).collect(),
            Vec::new(),
        ),
    };
    let spines = || unblended.iter().flat_map(|unblended| &unblended.spines);
    let ends = |edge: EdgeId| -> [Option<VertexId>; 2] {
        if work.edges().try_get(edge).is_none() {
            return [None, None];
        }
        work.edge(edge).ends()
    };
    // The blends whose sharp edges end at one of `at`.
    let ending_at = |at: &[VertexId]| -> Vec<FaceId> {
        spines()
            .filter(|spine| {
                spine
                    .edges
                    .iter()
                    .any(|&sharp| ends(sharp).iter().flatten().any(|end| at.contains(end)))
            })
            .map(|spine| spine.round)
            .collect()
    };
    let mut over: BTreeSet<FaceId> = BTreeSet::new();
    let mut under_none = false;
    for &edge in edges.iter().filter(|&&edge| place.given_edge(world, edge).is_none()) {
        let mut found: Vec<FaceId> = spines()
            .filter(|spine| spine.edges.contains(&edge))
            .map(|spine| spine.round)
            .collect();
        if found.is_empty() {
            found = ending_at(&ends(edge).into_iter().flatten().collect::<Vec<_>>());
        }
        under_none |= found.is_empty();
        over.extend(found);
    }
    for &vertex in vertices
        .iter()
        .filter(|&&vertex| place.given_vertex(world, vertex).is_none())
    {
        let found = ending_at(&[vertex]);
        under_none |= found.is_empty();
        over.extend(found);
    }
    under_none |= faces.iter().any(|&face| place.given_face_in(world, face).is_none());
    if under_none {
        over.extend(spines().map(|spine| spine.round));
    }
    over.into_iter().collect()
}

/// Report a blend that cannot be separated from its supports.
fn in_the_way(face: FaceId) -> (Stage, LocalOperationError) {
    (
        Stage::TakenOut,
        LocalOperationError::Rebuild(RebuildError::InTheWay(face)),
    )
}

/// The outermost layer alone for a single Face clear of every lower layer.
/// A recorded support can still own the blend even where its contact was trimmed away.
///
/// # Preconditions
/// `levels` comes from [`layers`] for the blends standing on the chosen Faces.
///
/// # Cost
/// One index of the Faces by name and a pass over the supports and incident Lanes of the lower layers.
fn above_stationary_supports<'a>(
    world: &World,
    levels: &'a [Vec<FaceId>],
    chosen: &[FaceId],
) -> Option<&'a [Vec<FaceId>]> {
    let &[moved] = chosen else {
        return None;
    };
    let (top, lower) = levels.split_last()?;
    let &f = lower.first()?.first()?;
    let named = world.face(f).shell().body().faces_by_name();
    for &id in lower.iter().flatten() {
        let face = world.face(id);
        if id == moved || meets(face, |lane| lane.face().id() == moved) || supports(face, &named).contains(&moved) {
            return None;
        }
    }
    Some(std::slice::from_ref(top))
}

/// The local operation on `body` with the given layers taken out and built again ([`local_operation`]): the faces of
/// the solid without them under their images (`image_of`), named by `name`.
///
/// # Returns
/// The solids of the result; none where a blend left in the solid has a face beside it that was not beside it
/// ([`BlendsLeft::hold`]) or is no longer the blend of an edge ([`BlendsLeft::read`]), in the image of the solid or
/// once the blends are built again on it: the operation with
/// these blends taken out is not that of the solid without its blends. The world is as it was then.
///
/// # Preconditions
/// `layers` holds the layers of [`taken_out`] in support order, or just the top one where
/// [`above_stationary_supports`] permits it. `image_of` gives an image other
/// than the identity for a face that is no blend.
///
/// # Errors
/// Those of [`crate::OperationsWorld::local_operation`] but [`LocalOperationError::OnlyBlends`], each with the step
/// that failed. The world is as it was then.
///
/// # Cost
/// That of [`crate::OperationsWorld::local_operation`].
fn without_blends(
    world: &mut World,
    body: BodyId,
    layers: &[Vec<FaceId>],
    image_of: &impl Fn(FaceId) -> FaceImage,
    name: &impl Fn(SkinCell<'_>) -> Name,
) -> Result<Option<Vec<BodyId>>, (Stage, LocalOperationError)> {
    let image = |world: &mut World, place: &Place| {
        solid_offset::image_of_solid(
            world,
            place.body,
            |f| image_of(place.given_face(f)),
            |cell| name(place.given_cell(cell)),
        )
        .map(Some)
    };
    // The ordinary construction can take out a wider set of blends. Any new neighbor
    // calls for that wider reach, whether or not its blend was inferred.
    match on_sharp(world, body, layers, image_of, name, image) {
        Err((Stage::Image, LocalOperationError::Rebuild(RebuildError::InTheWay(_)))) => Ok(None),
        result => result,
    }
}

/// Take out the given layers, apply the construction on their sharp solid and rebuild
/// the layers. A missing image or changed neighbors leave this construction inapplicable.
/// The original Body is retained. Only the result of a successful rebuild is copied out.
fn on_sharp(
    world: &mut World,
    body: BodyId,
    layers: &[Vec<FaceId>],
    image_of: &impl Fn(FaceId) -> FaceImage,
    name: &impl Fn(SkinCell<'_>) -> Name,
    image: impl FnOnce(&mut World, &Place) -> Result<Option<Vec<BodyId>>, SolidOffsetError>,
) -> Result<Option<Vec<BodyId>>, (Stage, LocalOperationError)> {
    let left = blends_left(world, body, layers, image_of, name);
    if layers.is_empty() {
        let Some(result) =
            image(world, &Place::of(body)).map_err(|error| (Stage::Image, LocalOperationError::Offset(error)))?
        else {
            return Ok(None);
        };
        let holds = left.image_holds(world, &result, world, body, name);
        if matches!(holds, Ok(true)) {
            return Ok(Some(result));
        }
        for &made in &result {
            world.remove_body(made);
        }
        return holds.map(|_| None);
    }
    if let Some(&blocked) = layers
        .iter()
        .flatten()
        .filter(|&&f| !can_be_taken_out(world.face(f)))
        .min()
    {
        return Err(in_the_way(blocked));
    }
    // Everything happens in a working copy of the world, so that the IDs of the solid given stay those of the errors,
    // and only the solids of the result are taken over. The layers are taken out from the highest down, each on the
    // solid the layers above it have left, with the names of the supports of each blend in the result.
    let mut work = world.clone();
    let mut place = Place::of(body);
    let mut out: Vec<(Unblended, Bands)> = Vec::with_capacity(layers.len());
    for layer in layers.iter().rev() {
        let unblended = take_out(&mut work, &mut place, layer).map_err(in_the_way)?;
        let body = place.body;
        let mut bands = Bands {
            lead: leads(&work, body, &unblended.spines),
            ..Bands::default()
        };
        for chain in &unblended.chains {
            let spines = spines_of(&unblended, chain);
            // The faces by their names in the solid without the blends, and in the result as the operation names them.
            let as_named = |f: FaceId| work.face(f).name().clone();
            let in_result = |f: FaceId| name(SkinCell::Face(place.given_face(f), work.face(f).name()));
            let pairs: Vec<[Descent; 2]> = spines
                .iter()
                .map(|s| s.supports.map(|f| Descent::of(&work, body, f, as_named)))
                .collect();
            // A band that is not of the blend of all its supports share is found by the path of its chain: its sharp
            // edges are that path by the names of its supports and, among several such paths, by the faces at its
            // two ends. Where that is not this path, the edges of the chain in the result could not be told apart
            // either.
            let sharp: Vec<Vec<EdgeId>> = spines.iter().map(|s| s.edges.clone()).collect();
            let ends = match chain.closed {
                true => None,
                false => chain_ends(&work, &pairs, &sharp),
            };
            let here = ends
                .as_ref()
                .map(|ends| ends.each_ref().map(|faces| Descent::all(&work, body, faces, as_named)));
            if !spines.iter().all(|spine| bands.is_of_all_edges(spine))
                && chain_path(&work, body, &pairs, chain.closed, here.as_ref()) != Some(sharp)
            {
                return Err(in_the_way(chain.rounds[0]));
            }
            if let Some(ends) = ends {
                let named = ends.map(|faces| Descent::all(&work, body, &faces, in_result));
                bands.ends.insert(chain.rounds[0], named);
            }
            for spine in &spines {
                let named = spine.supports.map(|f| Descent::of(&work, body, f, in_result));
                bands.supports.insert(spine.round, named);
                let given = spine.supports.map(|f| place.given_face(f));
                let taken = given.into_iter().filter(|f| layers.iter().any(|l| l.contains(f)));
                bands.stands_on.insert(spine.round, taken.collect());
            }
        }
        out.push((unblended, bands));
    }
    // On a stationary support of a removed blend the sharp Edge and the other support are temporary neighbours.
    let before_image = left.beside_removed.then(|| {
        blends_left(&work, place.body, &[], &|f| image_of(place.given_face(f)), &|cell| {
            name(place.given_cell(cell))
        })
    });
    // A failure names objects of the solid given: for one that only the working copy holds, the blends it lies under.
    let offset = match image(&mut work, &place) {
        Ok(Some(offset)) => offset,
        Ok(None) => return Ok(None),
        Err(error) => {
            let unblended: Vec<&Unblended> = out.iter().map(|(unblended, _)| unblended).collect();
            let blends = blends_over(world, &work, &place, &unblended, &error);
            let failure = match blends.is_empty() {
                true => LocalOperationError::Offset(place.given_error(world, error)),
                false => LocalOperationError::OffsetUnderBlends(blends, error),
            };
            return Err((Stage::Image, failure));
        }
    };
    // What has come to lie beside a blend left in the solid has cut the edge of that blend, and the blends built
    // again would end at a blend that is not what it was; nor at one that is no longer the blend of an edge.
    let before = before_image.as_ref().unwrap_or(&left);
    if !before.image_holds(&work, &offset, world, body, name)? {
        for &made in &offset {
            work.remove_body(made);
        }
        return Ok(None);
    }
    built_again(world, &mut work, &offset, &out, name).map_err(|error| (Stage::BuiltAgain, error))?;
    if !left.hold(&work, &offset)
        || (left.beside_removed
            && !left.read(&work, &offset)
            && !left.keeps_its_faces((&work, &offset), (world, body), name))
    {
        return Ok(None);
    }
    Ok(Some(
        offset
            .into_iter()
            .map(|b| world.copy_body_from(&work, b).body)
            .collect(),
    ))
}

/// Where the solid of a local operation stands in the working copy of its world while its blends are taken out: its
/// body there, and what the objects of that body are in the solid given.
///
/// Invariant: `sources` is none while the body is the solid given under its own IDs. Otherwise the body was built
/// anew by a patch ([`unblend_beside`]): every face of it is a key of `faces`, with the face of the solid given it
/// comes from, of which `now` is the reverse; an edge or a vertex of it that is the image of one of the solid given
/// is a key of `edges` or `vertices`. Established by [`Place::of`] and [`Place::moved`].
struct Place {
    body: BodyId,
    sources: Option<Sources>,
}

/// What the objects of a body built anew are in the solid given ([`Place`]).
struct Sources {
    faces: BTreeMap<FaceId, FaceId>,
    now: BTreeMap<FaceId, FaceId>,
    edges: BTreeMap<EdgeId, EdgeId>,
    vertices: BTreeMap<VertexId, VertexId>,
}

impl Place {
    /// The solid given as it stands in a copy of its world: `body` under its own IDs.
    fn of(body: BodyId) -> Place {
        Place { body, sources: None }
    }

    /// The face of the solid given that the face `face` of the body is; a face the body does not hold as itself.
    ///
    /// # Cost
    /// O(log faces).
    fn given_face(&self, face: FaceId) -> FaceId {
        match &self.sources {
            Some(sources) => sources.faces.get(&face).copied().unwrap_or(face),
            None => face,
        }
    }

    /// The face of the body that the face `face` of the solid given is now; a face it no longer holds as itself.
    ///
    /// # Cost
    /// O(log faces).
    fn now(&self, face: FaceId) -> FaceId {
        match &self.sources {
            Some(sources) => sources.now.get(&face).copied().unwrap_or(face),
            None => face,
        }
    }

    /// The face of `world`, the world given, that the face `face` of the working copy is; none for a face only the
    /// working copy holds.
    fn given_face_in(&self, world: &World, face: FaceId) -> Option<FaceId> {
        let given = match &self.sources {
            Some(sources) => sources.faces.get(&face).copied()?,
            None => face,
        };
        world.faces().try_get(given).map(|_| given)
    }

    /// The edge of `world`, the world given, that the edge `edge` of the working copy is the image of; none for an
    /// edge only the working copy holds: a sharp edge under a blend taken out, an edge where faces meet anew.
    fn given_edge(&self, world: &World, edge: EdgeId) -> Option<EdgeId> {
        let given = match &self.sources {
            Some(sources) => sources.edges.get(&edge).copied()?,
            None => edge,
        };
        world.edges().try_get(given).map(|_| given)
    }

    /// The vertex of `world`, the world given, that the vertex `vertex` of the working copy is the image of; none for
    /// a vertex only the working copy holds.
    fn given_vertex(&self, world: &World, vertex: VertexId) -> Option<VertexId> {
        let given = match &self.sources {
            Some(sources) => sources.vertices.get(&vertex).copied()?,
            None => vertex,
        };
        world.vertices().try_get(given).map(|_| given)
    }

    /// The cell `cell` of a skin of the body as the cell of the solid given it stands for: a face as the face it
    /// comes from, a step edge as the edge it is the image of, or as itself where it is the image of none.
    fn given_cell<'a>(&self, cell: SkinCell<'a>) -> SkinCell<'a> {
        match (cell, &self.sources) {
            (SkinCell::Face(face, name), _) => SkinCell::Face(self.given_face(face), name),
            (SkinCell::Step(edge, name), Some(sources)) => {
                SkinCell::Step(sources.edges.get(&edge).copied().unwrap_or(edge), name)
            }
            (cell, _) => cell,
        }
    }

    /// The failure `error` of the image of the body with every object it names as the object of `world`, the world
    /// given, that it is; an object only the working copy holds stays as it is named.
    ///
    /// # Cost
    /// O(log objects) per object named, of which there are at most two.
    fn given_error(&self, world: &World, error: SolidOffsetError) -> SolidOffsetError {
        let SolidOffsetError::Skin(skin) = error else {
            return error;
        };
        let face = |f: FaceId| self.given_face_in(world, f).unwrap_or(f);
        let edge = |e: EdgeId| self.given_edge(world, e).unwrap_or(e);
        let of = |cell: SkinFace| match cell {
            SkinFace::Image(f) => SkinFace::Image(face(f)),
            SkinFace::Step(e) => SkinFace::Step(edge(e)),
        };
        SolidOffsetError::Skin(match skin {
            SkinError::SurfaceEnds(f) => SkinError::SurfaceEnds(face(f)),
            SkinError::LoopsPass(f) => SkinError::LoopsPass(face(f)),
            SkinError::Unclosed(f) => SkinError::Unclosed(face(f)),
            SkinError::Collapses(e) => SkinError::Collapses(edge(e)),
            SkinError::EdgeLost(e) => SkinError::EdgeLost(edge(e)),
            SkinError::Steps(e) => SkinError::Steps(edge(e)),
            SkinError::VertexSplits(v) => SkinError::VertexSplits(self.given_vertex(world, v).unwrap_or(v)),
            SkinError::VertexEnds { vertex, at } => SkinError::VertexEnds {
                vertex: self.given_vertex(world, vertex).unwrap_or(vertex),
                at,
            },
            SkinError::OverlapsAtRim(v) => SkinError::OverlapsAtRim(self.given_vertex(world, v).unwrap_or(v)),
            SkinError::Crosses(a, b) => SkinError::Crosses(of(a), of(b)),
        })
    }

    /// Moves the place to the body `patched` built anew from its body: what the objects of the new body are in the
    /// solid given, through what those of the body before were.
    ///
    /// # Preconditions
    /// `patched` was built from the body of the place.
    ///
    /// # Cost
    /// O(objects of the new body · log objects).
    fn moved(&mut self, patched: &Patched) {
        let before = self.sources.take();
        let through = |old: FaceId| match &before {
            Some(sources) => sources.faces.get(&old).copied().unwrap_or(old),
            None => old,
        };
        let faces: BTreeMap<FaceId, FaceId> = patched.faces.iter().map(|(&new, &old)| (new, through(old))).collect();
        let edges = patched
            .edges
            .iter()
            .filter_map(|(&new, old)| match &before {
                Some(sources) => Some((new, *sources.edges.get(old)?)),
                None => Some((new, *old)),
            })
            .collect();
        let vertices = patched
            .vertices
            .iter()
            .filter_map(|(&new, old)| match &before {
                Some(sources) => Some((new, *sources.vertices.get(old)?)),
                None => Some((new, *old)),
            })
            .collect();
        self.body = patched.body;
        self.sources = Some(Sources {
            now: faces.iter().map(|(&new, &given)| (given, new)).collect(),
            faces,
            edges,
            vertices,
        });
    }
}

/// Takes the blends `layer`, faces of the solid given, out of the solid as it stands at `place` in the working copy
/// `work`. The two supports of each band grow to its sharp edge with one sharp vertex per end ([`unblend`]), which
/// leaves the body its IDs; where the blends have no such edge (an end the faces around close in several points, a
/// face that stands on a band), the faces around them close the gap they leave ([`unblend_beside`]), and the solid
/// stands in a new body from then on. The two give the same solid where both give one.
///
/// # Returns
/// What was taken out, the faces of the blends named as the solid given names them ([`Unblended::with_faces_as`]);
/// the sharp edges and the supports are those of the body at `place`, which is moved where the body is new.
///
/// # Errors
/// The face of the solid given that the growth of the supports fails at, where the faces around the blends do not
/// close the gap either. The working copy and the place are as they were then.
///
/// # Cost
/// A copy of the world and that of [`unblend`]; where that fails, that of [`unblend_beside`].
fn take_out(work: &mut World, place: &mut Place, layer: &[FaceId]) -> Result<Unblended, FaceId> {
    let here: Vec<FaceId> = layer.iter().map(|&f| place.now(f)).collect();
    let mut grown = work.clone();
    let failed = match unblend(&mut grown, &here) {
        Ok(unblended) => {
            *work = grown;
            return Ok(unblended.with_faces_as(|f| place.given_face(f)));
        }
        Err(face) => place.given_face(face),
    };
    let (unblended, patched) = unblend_beside(work, &here).map_err(|_| failed)?;
    let unblended = unblended.with_faces_as(|f| place.given_face(f));
    work.remove_body(place.body);
    place.moved(&patched);
    Ok(unblended)
}

/// What a local operation knows of the bands of one layer it took out, per band by its face ([`Spine::round`]).
#[derive(Clone, Debug, Default)]
struct Bands {
    /// The two supports of the band as their descendants are found in the result by the names the operation gives
    /// ([`Descent`]), the left one first.
    supports: BTreeMap<FaceId, [Descent; 2]>,
    /// The bands that are the blend of all their supports share ([`leads`]), each with the band that stands for it
    /// and for those like it on the same supports.
    lead: BTreeMap<FaceId, FaceId>,
    /// The supports of the band among the faces taken out, as the solid given has them.
    stands_on: BTreeMap<FaceId, Vec<FaceId>>,
    /// Per chain that does not close, by its first band, the faces its two ends lay on ([`chain_ends`]) as their
    /// descendants are found in the result ([`Descent`]), the start first: what tells its path from another with the
    /// names of its supports.
    ends: BTreeMap<FaceId, [Vec<Descent>; 2]>,
}

impl Bands {
    /// Whether the band `spine` is of the blend of whatever edges its supports share, so that the names of its
    /// supports alone say where that blend lies in a result ([`leads`]).
    ///
    /// # Cost
    /// O(log bands).
    fn is_of_all_edges(&self, spine: &Spine) -> bool {
        self.lead.contains_key(&spine.round)
    }

    /// Whether the band `spine` stands for the blend of all its supports share: it takes the edges between them, and
    /// the bands like it on the same supports take none.
    ///
    /// # Cost
    /// O(log bands).
    fn leads(&self, spine: &Spine) -> bool {
        self.lead.get(&spine.round) == Some(&spine.round)
    }
}

/// The bands among `spines`, the sharp edges of one layer just taken out of `body`, that are of the blend of all
/// their supports share, each with the band that stands for it. The supports of a band are what their names say, as
/// a face of a result is found by its name: two faces of one name (the two pieces of the side of a column through a
/// ball) are one support. Bands are alike where they have the same supports on the same sides and the same cross
/// section, or the supports exchanged and the cross section with its sides exchanged (the same blend read against
/// its edge: the rounds of the inner and the outer rim of a ring on a plane, whose edges run opposite ways), without
/// a course: they are pieces of one blend between two faces (a round that runs over the mitre with another round
/// twice, a round on each of the two rings between a ball and the column through it), and which of them lies on
/// which edge says nothing but which of their names a face built again keeps. The bands that are alike
/// are of all their supports share where together they lie under every edge between the two faces and no other band
/// of the layer lies between them; the lowest of them stands for them. Any other band is told apart from what else
/// lies between its supports by the path of its chain: one beside an edge that was left sharp, one of two blends of
/// different sections between the same faces, one with a course, whose control places are placed along the one run
/// of its chain.
///
/// # Cost
/// O(bands²) comparisons of supports and sections, and per band of a group the descent of its two supports
/// ([`Descent::of`], O(faces)) and the search of the edges of the body for them, O(edges).
fn leads(world: &World, body: BodyId, spines: &[Spine]) -> BTreeMap<FaceId, FaceId> {
    // A face of the result is found by its name, so the supports of a band are what their names say.
    let named = |spine: &Spine| spine.supports.map(|f| world.face(f).name());
    let same_pair = |a: &Spine, b: &Spine| {
        let ([a0, a1], [b0, b1]) = (named(a), named(b));
        (a0 == b0 && a1 == b1) || (a0 == b1 && a1 == b0)
    };
    // The same blend between the same two faces, whichever way its edge reads it: read the other way, a band has its
    // supports exchanged and with them the sides of its cross section.
    let alike = |a: &Spine, b: &Spine| {
        let ([a0, a1], [b0, b1]) = (named(a), named(b));
        let as_read = a0 == b0 && a1 == b1 && a.section == b.section;
        let against = a0 == b1 && a1 == b0 && a.section == BlendSection::swapped(&b.section);
        !b.has_courses() && (as_read || against)
    };
    let mut lead = BTreeMap::new();
    for spine in spines {
        let group = || spines.iter().filter(|other| same_pair(spine, other));
        if spine.has_courses() || !group().all(|other| alike(spine, other)) {
            continue;
        }
        let mut under: Vec<EdgeId> = group().flat_map(|other| other.edges.iter().copied()).collect();
        under.sort_unstable();
        let pair = spine
            .supports
            .map(|f| Descent::of(world, body, f, |g| world.face(g).name().clone()));
        if under == edges_between(world, body, [&pair[0], &pair[1]]) {
            let first = group()
                .map(|other| other.round)
                .min()
                .expect("a band is of its own group");
            lead.insert(spine.round, first);
        }
    }
    lead
}

/// Builds the blends of T again, taken out of the solid given in `world` layer by layer (`out`, the highest first), on
/// the results `offset` of the operation in `work`: the calls that built them, one after the other, each as it was
/// ([`crate::blend::calls`], [`blend_again`]). The layers say what had to be taken out before what; what was built
/// together is built together again, whichever layers its faces fell into, so that a call decides on the sharp solid
/// how its blends meet, as it did when it was new.
///
/// The edges of a band are those between the faces that descend from its supports (`bands`, by the names the operation
/// gives; [`is_support`]) ([`placed`]): all of them in every result for a band that is the blend of all its supports
/// share, but for those another band of the call is told to lie on, and those on the one path of its chain otherwise. A
/// band whose supports share no edge is gone with its edge. A band that stands on another one of its call has no edge
/// yet when the call begins: the blend beside it goes on there by itself, along the edge the call creates. Each blend
/// is built on its edges with its cross section, its name and the names of its corner faces and end faces (`name` gives
/// the name of a face of the result after the face taken out and its name), and goes on from them along the tangential
/// edges that the calls before it created on its result.
///
/// # Errors
/// [`RebuildError::InTheWay`] with the first band of a chain that has no one path in a result while a band of it that
/// is told apart by that path has edges, with a band whose edges another band of its call, not alike with it, is told
/// to lie on too, or with a band whose edges of a course are no run, and [`RebuildError::Fails`] with the error of the
/// blend on a result.
///
/// # Cost
/// Per chain, call of it and result the search of the edges of the result for the names of its supports, O(edges) per
/// band, and the walk of its path. One blend per call and result with a blend of the call.
fn built_again(
    world: &World,
    work: &mut World,
    offset: &[BodyId],
    out: &[(Unblended, Bands)],
    name: &impl Fn(SkinCell<'_>) -> Name,
) -> Result<(), LocalOperationError> {
    let in_the_way = |f: FaceId| LocalOperationError::Rebuild(RebuildError::InTheWay(f));
    let taken: Vec<&Spine> = out.iter().rev().flat_map(|(unblended, _)| &unblended.spines).collect();
    let stands_on = |spine: &Spine| -> Vec<FaceId> {
        let of_layer = out.iter().find_map(|(_, bands)| bands.stands_on.get(&spine.round));
        of_layer.cloned().unwrap_or_default()
    };
    // Per result the edges of the faces built so far.
    let mut created: BTreeMap<BodyId, BTreeSet<EdgeId>> = BTreeMap::new();
    for call in calls(&taken, stands_on) {
        let of_call = |face: FaceId| call.iter().any(|spine| spine.faces.contains(&face));
        let goes_on_by_itself = |spine: &Spine| stands_on(spine).into_iter().any(of_call);
        let mut found: Vec<Placed<'_>> = Vec::new();
        for (unblended, bands) in out.iter().rev() {
            for chain in &unblended.chains {
                let whole = spines_of(unblended, chain);
                let spines: Vec<&Spine> = whole
                    .iter()
                    .copied()
                    .filter(|spine| of_call(spine.round) && !goes_on_by_itself(spine))
                    .collect();
                if spines.is_empty() {
                    continue;
                }
                let run = Run {
                    closed: chain.closed && whole.iter().all(|spine| of_call(spine.round)),
                    // The faces at the ends of the chain say nothing about a run that ends elsewhere on it.
                    ends: bands.ends.get(&chain.rounds[0]).filter(|_| {
                        let ends = |run: &[&Spine]| [run[0].round, run[run.len() - 1].round];
                        ends(&spines) == ends(&whole)
                    }),
                };
                found.extend(placed(work, offset, bands, run, &spines).ok_or_else(|| in_the_way(chain.rounds[0]))?);
            }
        }
        // The bands told apart by their paths first; those of all edges their supports share take the others.
        found.sort_by_key(|band| !band.told_apart);
        // Per edge taken the band that stands for those alike with the one on it.
        let mut on_edge: BTreeMap<EdgeId, Option<FaceId>> = BTreeMap::new();
        let mut rebuilt: BTreeMap<BodyId, Vec<Spine>> = BTreeMap::new();
        for Placed {
            result,
            spine,
            supports: [a, b],
            mut edges,
            lead,
            told_apart,
        } in found
        {
            // Bands alike that came to lie on one edge are one blend, and the first stands for them.
            let of_another = |e: &EdgeId| on_edge.get(e).is_some_and(|on| on.is_none() || *on != lead);
            if told_apart && edges.iter().any(of_another) {
                return Err(in_the_way(spine.round));
            }
            edges.retain(|e| !on_edge.contains_key(e));
            on_edge.extend(edges.iter().map(|&e| (e, lead)));
            let Some(&first) = edges.first() else { continue };
            let named = |side: usize| {
                work.edge(first)
                    .faces()
                    .find(|f| is_support(f.name(), [&a, &b], side))
                    .expect("the edges between two supports lie between faces that are those supports")
                    .id()
            };
            let blend_name = world.face(spine.round).name().clone();
            let mut spine = Spine {
                supports: [named(0), named(1)],
                name: Some(name(SkinCell::Face(spine.round, &blend_name))),
                edges,
                parts: spine
                    .parts
                    .iter()
                    .map(|(part, face, old)| (*part, *face, old.as_ref().map(|n| name(SkinCell::Face(*face, n)))))
                    .collect(),
                ..spine.clone()
            };
            // A course is placed by the shares of the length of its run: its edges in the order of the run.
            if spine.has_courses() {
                spine.edges = spine.in_run_order(work).ok_or_else(|| in_the_way(spine.round))?;
            }
            rebuilt.entry(result).or_default().push(spine);
        }
        for (&result, spines) in &rebuilt {
            let joints = joint_names(work, spines, out.iter().flat_map(|(u, _)| &u.joints), |face, old| {
                name(SkinCell::Face(face, old))
            });
            let before = created.entry(result).or_default();
            let built = blend_again(work, result, spines, &joints, before).map_err(|error| {
                LocalOperationError::Rebuild(RebuildError::Fails(
                    spines.iter().map(|s| s.round).collect(),
                    Box::new(error),
                ))
            })?;
            crate::merge::merge_blended(work, &built.faces);
            let whole = built.faces.iter().filter(|&&f| work.faces().try_get(f).is_some());
            before.extend(whole.flat_map(|&face| work.face(face).edges().map(|e| e.id()).collect::<Vec<_>>()));
        }
    }
    Ok(())
}

/// The run of the bands of one call on a chain, as it is looked for in a result ([`placed`]).
struct Run<'b> {
    /// Whether it closes: the chain does, and all of its bands are of the call.
    closed: bool,
    /// The faces the two ends of the run lay on, as their descendants are found by name ([`Bands::ends`]); none where
    /// they are not known.
    ends: Option<&'b [Vec<Descent>; 2]>,
}

/// A band at its place in a result of an operation ([`placed`]).
struct Placed<'u> {
    /// The result.
    result: BodyId,
    /// The spine of the band.
    spine: &'u Spine,
    /// Its supports as their descendants are found by name, the left one first.
    supports: [Descent; 2],
    /// Its edges in the result.
    edges: Vec<EdgeId>,
    /// The band that stands for those alike with it ([`leads`]); none for a band not of all edges its supports share.
    lead: Option<FaceId>,
    /// Whether they are told by the path of its chain, not only by what its supports share.
    told_apart: bool,
}

/// The edges of the bands `spines`, those of one call on a chain of a layer taken out, in the results `offset` of an
/// operation: the edges between the faces that are the supports of each band by their names ([`is_support`]).
///
/// - Where the run has one path in one result ([`chain_path`]: by the names of its supports and, among several
///   paths with them, by the faces its two ends lay on) that holds every edge its bands could take, each band lies on
///   its edges of that path: the bands are told apart, and each keeps its own name.
/// - Otherwise a band that is of the blend of all its supports share ([`leads`]) takes every edge between them, in
///   every result: whether the operation left their run as it was, opened or closed it, split it in several or put
///   its pieces in two solids, and whether the band before or after it in the chain is still there. Of the bands
///   alike on the same supports the one that stands for them takes the edges.
/// - A band that is not of such a blend is told apart from what else lies between its supports by the path alone.
/// - A band whose supports share no edge in any result is gone, whichever it is.
///
/// # Returns
/// The bands with edges, each per result; empty where no band of the run has an edge between its supports in any
/// result, so that the blend is gone. None where a band that is told apart by the path of its chain alone has edges
/// between its supports and the run has no one path.
///
/// # Cost
/// Per band and result the search of the edges of the result for the names of its supports, O(edges), and the walk
/// of the path.
fn placed<'u>(
    work: &World,
    offset: &[BodyId],
    bands: &Bands,
    run: Run<'_>,
    spines: &[&'u Spine],
) -> Option<Vec<Placed<'u>>> {
    let pairs: Vec<[Descent; 2]> = spines.iter().map(|s| bands.supports[&s.round].clone()).collect();
    let between = |pair: &[Descent; 2], result: BodyId| edges_between(work, result, [&pair[0], &pair[1]]);
    let path = offset
        .iter()
        .find_map(|&result| Some((result, chain_path(work, result, &pairs, run.closed, run.ends)?)));
    if let Some((result, path)) = path {
        // The path holds every edge of a blend of all its supports share where the bands of that blend in this chain
        // have as many edges on it as the supports share in all results.
        let complete = spines.iter().zip(&pairs).all(|(spine, pair)| {
            let Some(lead) = bands.lead.get(&spine.round) else {
                return true;
            };
            let on_path: usize = spines
                .iter()
                .zip(&path)
                .filter(|(other, _)| bands.lead.get(&other.round) == Some(lead))
                .map(|(_, edges)| edges.len())
                .sum();
            let shared: usize = offset.iter().map(|&other| between(pair, other).len()).sum();
            on_path == shared
        });
        if complete {
            let on_path = spines.iter().zip(pairs).zip(path);
            return Some(
                on_path
                    .map(|((&spine, supports), edges)| Placed {
                        result,
                        spine,
                        supports,
                        edges,
                        lead: bands.lead.get(&spine.round).copied(),
                        told_apart: true,
                    })
                    .collect(),
            );
        }
    }
    let mut found = Vec::new();
    for (&spine, supports) in spines.iter().zip(&pairs) {
        for &result in offset {
            let edges = between(supports, result);
            if edges.is_empty() {
                continue;
            }
            if !bands.is_of_all_edges(spine) {
                return None;
            }
            if bands.leads(spine) {
                found.push(Placed {
                    result,
                    spine,
                    supports: supports.clone(),
                    edges,
                    lead: Some(spine.round),
                    told_apart: false,
                });
            }
        }
    }
    Some(found)
}

/// The spines of the bands of `chain`, a chain of `unblended`, in its order.
fn spines_of<'u>(unblended: &'u Unblended, chain: &BandChain) -> Vec<&'u Spine> {
    chain
        .rounds
        .iter()
        .map(|&round| {
            unblended
                .spines
                .iter()
                .find(|s| s.round == round)
                .expect("every band of a chain has its spine")
        })
        .collect()
}

/// The path of a chain of blends through the body `body`: `pairs` holds per band of the chain, in its order, its
/// supports as their descendants are found by name ([`Descent`]), the left one first. The lanes of a band are those of the face that is its left support
/// ([`is_support`]) on the edges between its supports ([`edges_between`]), and a path is a run of them through every
/// band ([`paths_of`]). Where several paths go through every band, the path of the chain is the one that starts on a
/// face that descends from one of `ends[0]` and ends on a face that descends from one of `ends[1]`: the faces the two
/// ends of the chain lay on ([`chain_ends`]). An end with no name says nothing; without `ends` (a chain that closes)
/// the names of the supports alone tell the path.
///
/// | Paths by the names of the supports | Among them between the faces at the ends | The path |
/// |---|---|---|
/// | none | | none |
/// | one | not asked | that path |
/// | several | one | that path |
/// | several | none or several | none |
///
/// # Returns
/// Per band its edges, in the order of the chain; none where the chain has no one path through the body.
///
/// # Cost
/// Per band O(edges of the body) to find the edges between its names; the walks of [`paths_of`]; per path among
/// several the faces at two vertices.
fn chain_path(
    world: &World,
    body: BodyId,
    pairs: &[[Descent; 2]],
    closed: bool,
    ends: Option<&[Vec<Descent>; 2]>,
) -> Option<Vec<Vec<EdgeId>>> {
    let lanes: Vec<Vec<LeftLane>> = pairs
        .iter()
        .map(|[a, b]| {
            let edges = edges_between(world, body, [a, b]);
            left_lanes(world, &edges, |f| is_support(world.face(f).name(), [a, b], 0))
        })
        .collect::<Option<_>>()?;
    let mut paths = paths_of(&lanes, closed);
    if let (true, Some(ends)) = (paths.len() > 1, ends) {
        // Whether a face among `found` at an end of a path descends from a face the end of the chain lay on.
        let holds = |found: &[FaceId], at_end: &[Descent]| {
            at_end.is_empty()
                || found
                    .iter()
                    .any(|&face| at_end.iter().any(|end| end.held_by(world.face(face).name())))
        };
        paths.retain(|path| {
            chain_ends(world, pairs, path).is_some_and(|[start, end]| holds(&start, &ends[0]) && holds(&end, &ends[1]))
        });
    }
    let [path] = <[Vec<Vec<EdgeId>>; 1]>::try_from(paths).ok()?;
    Some(path)
}

/// The faces at the two ends of the path `path` of a chain of blends, per band its edges in the order of the chain,
/// with the supports `pairs` of each band by name ([`Descent`]), the left one first: at the vertex where the lane of the left
/// support on the first edge starts and at the vertex where that on the last edge ends, the faces that are neither
/// support of the band there ([`is_support`]), ascending. They name the path among the edges between its supports as
/// the faces at its ends name an edge among those between two faces. None where an end is no vertex (a ring), the
/// path has no edge, or an edge has no lane in the face that is the left support.
///
/// # Preconditions
/// `path` and `pairs` have one entry per band.
///
/// # Cost
/// The lanes of two edges and the faces at two vertices.
fn chain_ends(world: &World, pairs: &[[Descent; 2]], path: &[Vec<EdgeId>]) -> Option<[Vec<FaceId>; 2]> {
    assert!(
        path.len() == pairs.len(),
        "a path has the edges of every band of its chain"
    );
    let left_lane = |edge: EdgeId, [a, b]: &[Descent; 2]| {
        world
            .edge(edge)
            .lanes()
            .find(|lane| is_support(lane.face().name(), [a, b], 0))
    };
    let beside = |vertex: pm_topology::VertexRef<'_>, [a, b]: &[Descent; 2]| -> Vec<FaceId> {
        let mut faces: Vec<FaceId> = vertex
            .faces()
            .filter(|face| !is_support(face.name(), [a, b], 0) && !is_support(face.name(), [a, b], 1))
            .map(|face| face.id())
            .collect();
        faces.sort_unstable();
        faces.dedup();
        faces
    };
    let (first, last) = (pairs.first()?, pairs.last()?);
    let start = left_lane(*path.first()?.first()?, first)?.start_vertex()?;
    let end = left_lane(*path.last()?.last()?, last)?.end_vertex()?;
    Some([beside(start, first), beside(end, last)])
}

/// A face of the solid before a local operation as the faces that descend from it are found in a result by their
/// names: those whose names hold its name ([`Name::holds`]: a face the regularization merged with a face beside it
/// holds the names of both) and none of `apart`, the other names of faces of the solid before that held its name (a
/// piece of the face merged with another face before the operation), since a face that holds one of those descends
/// from that face. Without merges it is the face of its name.
///
/// Invariant: every name of `apart` is the name of a face of the solid before whose name there held the name of this
/// face and was another; `apart` is ascending and holds each name once. Established by [`Descent::of`].
#[derive(Clone, Debug, PartialEq, Eq, PartialOrd, Ord)]
struct Descent {
    name: Name,
    apart: Vec<Name>,
}

impl Descent {
    /// The face `face` of the body `body` of `world` as its descendants are found, every face under the name `named`
    /// gives it: in the solid itself its own name, in a result the name the operation gives it.
    ///
    /// # Cost
    /// Per face of the body a lookup of the parts of one name among those of another; `named` per face found.
    fn of(world: &World, body: BodyId, face: FaceId, named: impl Fn(FaceId) -> Name) -> Descent {
        Self::among(world.face(face), world.body(body).faces(), named)
    }

    /// As in [`Descent::of`], given every earlier merge in the Body. Only a merged name can hold a
    /// different name, so unmerged Faces may be omitted from `candidates`.
    fn among<'w>(
        face: FaceRef<'w>,
        candidates: impl Iterator<Item = FaceRef<'w>>,
        named: impl Fn(FaceId) -> Name,
    ) -> Descent {
        let own = face.name();
        let mut apart: Vec<Name> = candidates
            .filter(|other| other.name() != own && other.name().holds(own))
            .map(|other| named(other.id()))
            .collect();
        apart.sort();
        apart.dedup();
        Descent {
            name: named(face.id()),
            apart,
        }
    }

    /// The faces `faces` of the body `body` as their descendants are found ([`Descent::of`]), ascending, each once.
    ///
    /// # Cost
    /// [`Descent::of`] per face.
    fn all(world: &World, body: BodyId, faces: &[FaceId], named: impl Fn(FaceId) -> Name) -> Vec<Descent> {
        let mut found: Vec<Descent> = faces
            .iter()
            .map(|&face| Descent::of(world, body, face, &named))
            .collect();
        found.sort();
        found.dedup();
        found
    }

    /// Whether a face named `name` descends from this face: its name holds this name and none of `apart`.
    ///
    /// # Cost
    /// A lookup of the parts of one name among those of another per name of `apart` and one more.
    fn held_by(&self, name: &Name) -> bool {
        name.holds(&self.name) && !self.apart.iter().any(|other| name.holds(other))
    }
}

/// The layers of the blends `taken` of `world` that a local operation takes out (T), the lowest first, each ascending.
/// The faces of T are taken out in units: faces joined by an edge that is an end of both, along which neither records
/// a side ([`BlendSide`]: a cross curve between two faces of one chain, a mitre, an edge of a corner face or an end
/// face), are taken out together, since their ends there stand on one sharp vertex. A unit stands on another where a
/// face of it has a support in that one ([`supports`]). A unit that stands on no other is in layer 0, and one that
/// stands on others one layer above the highest of them: it is taken out before them and built again after them.
///
/// # Errors
/// A face with a support in its own unit, the first of `taken`; otherwise the lowest face of the units that have no
/// layer: units that stand on each other in a ring and the units that stand on those.
///
/// # Cost
/// O(lanes of the faces of T) for the units and what they stand on, with the faces of the body by name
/// ([`pm_topology::BodyRef::faces_by_name`]); O(units²) to order them.
fn layers(world: &World, taken: &[FaceId]) -> Result<Vec<Vec<FaceId>>, FaceId> {
    let Some(&first) = taken.first() else {
        return Ok(Vec::new());
    };
    let named = world.face(first).shell().body().faces_by_name();
    let index: BTreeMap<FaceId, usize> = taken.iter().enumerate().map(|(i, &f)| (f, i)).collect();
    // The units, as the lowest index of the faces joined to each.
    let mut unit: Vec<usize> = (0..taken.len()).collect();
    let root = |unit: &[usize], mut i: usize| {
        while unit[i] != i {
            i = unit[i];
        }
        i
    };
    for (i, &f) in taken.iter().enumerate() {
        for lane in world.face(f).lanes().filter(|l| l.blend_side().is_none()) {
            let Some(across) = lane.partner().filter(|p| p.blend_side().is_none()) else {
                continue;
            };
            if let Some(&j) = index.get(&across.face().id()) {
                let (a, b) = (root(&unit, i), root(&unit, j));
                let (low, high) = if a < b { (a, b) } else { (b, a) };
                unit[high] = low;
            }
        }
    }
    let units: Vec<usize> = (0..taken.len()).map(|i| root(&unit, i)).collect();
    let mut stands_on: BTreeMap<usize, BTreeSet<usize>> = units.iter().map(|&u| (u, BTreeSet::new())).collect();
    for (i, &f) in taken.iter().enumerate() {
        for support in supports(world.face(f), &named) {
            let Some(&j) = index.get(&support) else { continue };
            if units[j] == units[i] {
                return Err(f);
            }
            stands_on.entry(units[i]).or_default().insert(units[j]);
        }
    }
    // Each unit one layer above the highest it stands on, in the order the layers below are known.
    let mut layer: BTreeMap<usize, usize> = BTreeMap::new();
    while layer.len() < stands_on.len() {
        let ready: Vec<(usize, usize)> = stands_on
            .iter()
            .filter(|(u, _)| !layer.contains_key(u))
            .filter_map(|(&u, below)| {
                let known: Option<Vec<usize>> = below.iter().map(|b| layer.get(b).copied()).collect();
                known.map(|known| (u, known.into_iter().max().map_or(0, |highest| highest + 1)))
            })
            .collect();
        if ready.is_empty() {
            let lowest = (0..taken.len())
                .filter(|&i| !layer.contains_key(&units[i]))
                .map(|i| taken[i])
                .min()
                .expect("a unit without a layer");
            return Err(lowest);
        }
        layer.extend(ready);
    }
    let mut layers: Vec<Vec<FaceId>> = vec![Vec::new(); layer.values().max().map_or(0, |&highest| highest + 1)];
    for (i, &f) in taken.iter().enumerate() {
        layers[layer[&units[i]]].push(f);
    }
    for faces in &mut layers {
        faces.sort_unstable();
    }
    Ok(layers)
}

/// Which blends a chosen face brings into the set a local operation takes out ([`taken_out`]).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Touched {
    /// Those that stand on it: it is one of their supports.
    Standing,
    /// Those that meet it, at an edge or at a vertex: those that stand on it, those that only end at it, which it
    /// caps, and those that end at a vertex of it (the corner face where a round of a rim ends at a ball).
    Meeting,
    /// Every blend of the solid.
    All,
}

/// The blend faces of `body` a local operation takes out, ascending (T): every blend one of whose supports is chosen
/// ([`supports`]) or, with [`Touched::Meeting`], that meets a chosen face at an edge or a vertex ([`meets`]); every
/// blend that is chosen itself; and every blend that shares an edge with one of those, over and over. With
/// [`Touched::All`], every blend of the solid. `chosen` says whether a face is one the operation changes.
///
/// # Cost
/// O(lanes of the blend faces of the body), with [`Touched::Meeting`] times the faces at the vertices of each, and the
/// faces of the body by name ([`pm_topology::BodyRef::faces_by_name`]); no geometry.
pub(crate) fn taken_out(
    world: &World,
    body: BodyId,
    chosen: &impl Fn(FaceId) -> bool,
    touched: Touched,
) -> Vec<FaceId> {
    let mut taken: BTreeSet<FaceId> = BTreeSet::new();
    let named = world.body(body).faces_by_name();
    for face in world.body(body).faces().filter(|f| f.blend().is_some()) {
        let reached = match touched {
            Touched::Standing => false,
            Touched::Meeting => meets(face, |l| chosen(l.face().id())),
            Touched::All => true,
        };
        if reached || chosen(face.id()) || supports(face, &named).into_iter().any(chosen) {
            taken.insert(face.id());
        }
    }
    let mut stack: Vec<FaceId> = taken.iter().copied().collect();
    while let Some(f) = stack.pop() {
        for edge in world.face(f).edges() {
            for g in edge.faces() {
                if g.blend().is_some() && taken.insert(g.id()) {
                    stack.push(g.id());
                }
            }
        }
    }
    taken.into_iter().collect()
}

/// The supports of the blend face `face`, the faces it stands on, as its face records them: the two faces of the edge
/// it was built for, by their names ([`pm_topology::BlendEdge`], every face of the body `named` gives for each), and
/// the faces its ball touches, across its lanes along contact curves ([`pm_topology::BlendSide`]); a face that caps
/// it, a mitre and the next blend of its chain are none. A face without the record of its edge that records no side on
/// the left or none on the right does not say what it was built between, and every face across any of its edges
/// stands for its supports, so that it is in T wherever a support could move. A corner face and an end face stand on
/// blends, not on supports: they come into T with their blends.
///
/// # Returns
/// The supports, a face once per lane across from it and once per record that names it; none for a face that is no
/// blend.
///
/// # Cost
/// O(lanes of the face) and two lookups in `named`.
fn supports(face: FaceRef<'_>, named: &pm_topology::FacesByName<'_>) -> Vec<FaceId> {
    let Some(BlendKind::Section(_, record)) = face.blend() else {
        return Vec::new();
    };
    let recorded = |side| face.lanes().any(|l| l.blend_side() == Some(side));
    let known = record.is_some() || (recorded(BlendSide::Left) && recorded(BlendSide::Right));
    let of_edge: Vec<FaceId> = record
        .iter()
        .flat_map(|edge| [BlendSide::Left, BlendSide::Right].map(|side| edge.face(side)))
        .flat_map(|name| named.named(name).iter().copied())
        .collect();
    let touched = face
        .lanes()
        .filter(|l| !known || l.blend_side().is_some())
        .filter_map(|l| l.partner())
        .map(|p| p.face().id());
    of_edge.into_iter().chain(touched).filter(|&g| g != face.id()).collect()
}

/// Whether this stage takes the blend face `face` out: a band whose every course is constant or a part of the course of
/// a run, as the blend records it ([`pm_geometry::Law::of_run`]), or a corner face or an end face, which goes with the
/// bands it joins. Whether it is a band between two supports, as its face records them, the faces of its run one band,
/// and whether the ends of the bands a corner or end face joins have a sharp vertex, is found by taking it out.
fn can_be_taken_out(face: FaceRef<'_>) -> bool {
    match face.blend() {
        Some(BlendKind::Section(section, _)) => section
            .laws()
            .into_iter()
            .flatten()
            .all(|law| law.is_constant() || law.of_run().is_some()),
        Some(BlendKind::Corner | BlendKind::End) => true,
        None => false,
    }
}

/// The names of the corner faces and end faces taken out (`joints`) at their places in the result, where the blends
/// `spines` are built again ([`JointNames`]): a corner face at the one vertex the edges of all its blends share, an end
/// face at the vertex at the same end of the run of its blend, the start or the end of the path the lanes of the
/// support on its left take ([`Spine::in_run_order`]). Each name is the one the operation gives that face (`name`). A
/// face whose blends are not all among `spines`, or whose place is no one vertex, has none: the blend names what it
/// makes there after its blend. `name` takes the face taken out and its name.
///
/// # Cost
/// Per corner face the vertices of the edges of its spines; per end face the order of the edges of its spine.
fn joint_names<'a>(
    world: &World,
    spines: &[Spine],
    joints: impl IntoIterator<Item = &'a Joint>,
    name: impl Fn(FaceId, &Name) -> Name,
) -> JointNames {
    let mut names = JointNames::default();
    for joint in joints {
        let Some(old) = &joint.name else { continue };
        let found: Option<Vec<&Spine>> = joint
            .ends
            .iter()
            .map(|&(round, _)| spines.iter().find(|s| s.round == round))
            .collect();
        let Some(found) = found else { continue };
        if joint.corner {
            let vertices = |spine: &Spine| -> BTreeSet<VertexId> {
                spine
                    .edges
                    .iter()
                    .flat_map(|&e| world.edge(e).vertices().map(|v| v.id()))
                    .collect()
            };
            let mut common = vertices(found[0]);
            for spine in &found[1..] {
                common = common.intersection(&vertices(spine)).copied().collect();
            }
            if let [vertex] = common.into_iter().collect::<Vec<_>>()[..] {
                names.corners.insert(vertex, name(joint.face, old));
            }
            continue;
        }
        for (spine, &(round, end)) in found.iter().zip(&joint.ends) {
            let Some(order) = spine.in_run_order(world) else {
                continue;
            };
            let lane = |e: EdgeId| world.edge(e).lane_in(spine.supports[0]);
            let vertex = match end {
                0 => lane(order[0]).and_then(|l| l.start_vertex()),
                _ => lane(order[order.len() - 1]).and_then(|l| l.end_vertex()),
            };
            if let Some(vertex) = vertex {
                names.ends.insert((vertex.id(), round), name(joint.face, old));
            }
        }
    }
    names
}

/// Whether a face named `face` is the support `pair[side]` of a band whose supports are `pair`: it descends from that
/// support ([`Descent::held_by`]) and not from the other, as a face merged from both supports would.
///
/// # Cost
/// That of [`Descent::held_by`], twice.
fn is_support(face: &Name, pair: [&Descent; 2], side: usize) -> bool {
    pair[side].held_by(face) && !pair[1 - side].held_by(face)
}

/// The edges of `body` between the faces that are the supports `names` ([`is_support`]), ascending.
///
/// # Cost
/// O(edges of the body), [`is_support`] per face of an edge, and a sort of the edges found.
fn edges_between(world: &World, body: BodyId, names: [&Descent; 2]) -> Vec<EdgeId> {
    let mut found: Vec<EdgeId> = world
        .body(body)
        .edges()
        .filter(|e| {
            let mut faces = e.faces().map(|f| f.name());
            match (faces.next(), faces.next(), faces.next()) {
                (Some(p), Some(q), None) => {
                    (is_support(p, names, 0) && is_support(q, names, 1))
                        || (is_support(p, names, 1) && is_support(q, names, 0))
                }
                _ => false,
            }
        })
        .map(|e| e.id())
        .collect();
    found.sort_unstable();
    found
}

#[cfg(test)]
pub(crate) mod tests {
    use std::f64::consts::PI;
    use std::sync::Arc;

    use pm_analysis::prelude::*;
    use pm_face_algorithms::prelude::*;
    use pm_geometry::{Curve, CurveEval, Law};
    use pm_naming::Token;
    use pm_numerics::{Vec3, asin, cos, sin, sqrt};
    use pm_topology::BlendCall;

    use super::*;
    use crate::blend_tests::{D_HALF_ANGLE, D_RADIUS, d_prism, spandrel, spandrel_centroid};
    use crate::boolean_tests::{block, column, name_all};
    use crate::local_sweep_tests::{
        Assembled, Case, Layout, Outcome, Part, ROUND_RADIUS, layouts, round_sets, rounded, run,
    };
    use crate::prelude::*;
    use crate::{BlendCell, BlendChainSpec, BlendOptions, BoolOp, SectionCourses};

    #[test]
    fn a_face_is_a_support_where_it_descends_from_that_support_and_not_from_the_other() {
        let [a, b, step] = [1, 2, 3].map(|k| Name::numbered(None, Token::Face, k));
        let alone = |name: &Name| Descent {
            name: name.clone(),
            apart: Vec::new(),
        };
        let (da, db) = (alone(&a), alone(&b));
        let pair = [&da, &db];
        // The general case: a face of the name of a support is that support.
        assert!(is_support(&a, pair, 0) && !is_support(&a, pair, 1) && is_support(&b, pair, 1));
        // Merged with a face beside it, it holds the name still and is the support.
        let merged = Name::merged(vec![a.clone(), step.clone()]);
        assert!(is_support(&merged, pair, 0) && !is_support(&merged, pair, 1));
        // Merged from both supports it is neither, and so is a face of another name.
        let both = Name::merged(vec![a.clone(), b.clone()]);
        assert!(!is_support(&both, pair, 0) && !is_support(&both, pair, 1));
        assert!(!is_support(&step, pair, 0) && !is_support(&step, pair, 1));
    }

    #[test]
    fn a_face_descends_from_the_face_whose_name_it_holds_and_not_from_one_merged_from_a_piece_of_it_before() {
        // Three sides of a block named a, b and c, a fourth merged from a piece of a and from d before the operation.
        let mut world = World::new();
        let body = block(&mut world, 1, Vec3::ZERO, Vec3::new(10.0, 10.0, 10.0));
        let [a, b, c, d, step] = [1, 2, 3, 4, 5].map(|k| Name::numbered(None, Token::Face, k));
        let piece = Name::merged(vec![a.clone(), d.clone()]);
        let faces: Vec<FaceId> = world.body(body).faces().map(|f| f.id()).collect();
        for (&face, name) in faces.iter().zip([&a, &b, &c, &piece]) {
            world.face_mut(face).set_name(name.clone());
        }
        let as_named = |f: FaceId| world.face(f).name().clone();
        let of_a = Descent::of(&world, body, faces[0], as_named);
        assert_eq!(
            of_a.apart,
            vec![piece.clone()],
            "the name of the face merged from a piece of a"
        );
        // The general case: a face of its name, merged with a face beside it or not.
        assert!(of_a.held_by(&a) && of_a.held_by(&Name::merged(vec![a.clone(), step.clone()])));
        // The face merged from a piece of it before, merged again or not, descends from that face.
        assert!(!of_a.held_by(&piece) && !of_a.held_by(&Name::merged(vec![a.clone(), d.clone(), step.clone()])));
        // That face is found by its own name, which no other name held: without merges, the face of its name.
        let of_piece = Descent::of(&world, body, faces[3], as_named);
        assert!(of_piece.apart.is_empty() && of_piece.held_by(&piece) && !of_piece.held_by(&a));
        let of_b = Descent::of(&world, body, faces[1], as_named);
        assert!(of_b.apart.is_empty() && of_b.held_by(&b) && !of_b.held_by(&c));
        // The faces at an end, ascending, each once.
        let ends = Descent::all(&world, body, &[faces[1], faces[0], faces[1]], as_named);
        assert_eq!(ends, vec![of_a, of_b]);
    }

    fn named(token: Token, n: u32) -> Name {
        Name::numbered(None, token, n)
    }

    /// The layout of the reports of the sweep: a ball of radius 30 about (−30, 0, 0) and a column of radius 18 from
    /// (3, 0, 0) along −y, 60 long, its start in the plane through the centre of the ball.
    fn ball_and_column() -> Layout {
        layouts()
            .into_iter()
            .find(|(name, _)| *name == "report")
            .expect("the layout of the reports")
            .1
    }

    /// Runs the local operation that moves `part` of [`ball_and_column`] by `distance`, with the edges between the
    /// faces of each pair of `rounds` rounded, against the general case: the ball and the column built with the face
    /// moved, united and rounded alike on the edges that were there before.
    fn assert_as_built_anew(rounds: &[[Part; 2]], part: Part, distance: f64) {
        assert_layout_as_built_anew(ball_and_column(), rounds, part, distance);
    }

    /// [`assert_as_built_anew`] for the ball and the column of `layout`.
    fn assert_layout_as_built_anew(layout: Layout, rounds: &[[Part; 2]], part: Part, distance: f64) {
        let case = Case {
            layout,
            rounds: rounds.to_vec(),
            radius: ROUND_RADIUS,
            part,
            distance,
        };
        let outcome = run(&case);
        assert!(
            matches!(outcome, Outcome::Same),
            "{rounds:?} {part:?} {distance}: {} {}",
            outcome.kind(),
            outcome.detail()
        );
    }

    #[test]
    fn a_round_whose_edge_is_gone_is_gone_with_it() {
        // The ball shrunk off the column leaves two solids and no edge between the sphere and the side.
        assert_as_built_anew(&[[Part::Sphere, Part::Side]], Part::Sphere, -23.0);
        // The ball grown over the whole start of the column leaves no edge between the sphere and the start.
        assert_as_built_anew(&[[Part::Sphere, Part::Start]], Part::Sphere, 31.0);
        // The start moved out of the ball: the round of the loop of the sphere runs over the round of the rim of the
        // start twice, as two bands alike, and those and the band between the sphere and the start are gone; the
        // band between the sphere and the side closes to a ring, and the round of the rim to another.
        let all = [
            [Part::Sphere, Part::Side],
            [Part::Sphere, Part::Start],
            [Part::Side, Part::Start],
            [Part::Side, Part::End],
        ];
        assert_as_built_anew(&all, Part::Start, 31.0);
    }

    #[test]
    fn a_round_is_built_again_on_what_its_edge_has_become() {
        // The ring around the end of the column, which the end moved into the ball opens to an arc.
        assert_as_built_anew(&[[Part::Side, Part::End]], Part::End, -42.0);
        // The edge between the sphere and the side, from the start to the start, which closes to a ring once the
        // ball has grown over the start.
        assert_as_built_anew(&[[Part::Sphere, Part::Side]], Part::Sphere, 50.0);
    }

    #[test]
    fn a_blend_left_in_the_solid_is_taken_out_where_the_solid_with_it_has_no_image() {
        // The round between the sphere and the side ends at the start. The start moved out leaves the ball, which
        // the skin cannot build and the features can only on the sharp solid: the round is taken out with the
        // blends that share an edge with a chosen face.
        assert_as_built_anew(&[[Part::Sphere, Part::Side]], Part::Start, 8.0);
        // The end shares no edge with that round. Moved into the ball it gets an edge with the sphere, which again
        // only the features build: every blend is taken out.
        assert_as_built_anew(&[[Part::Sphere, Part::Side]], Part::End, -31.0);
    }

    #[test]
    fn a_blend_cut_far_along_its_run_lies_between_its_contacts() {
        // The round between the sphere and the side ends at the start, which moves into the column by 19 and by 17:
        // the plane cuts the tube of the round in a closed curve, of which the end of the round is the arc between
        // its two contact curves. The image of the middle of the old end, found beside it, lies on the other arc.
        for distance in [-19.0, -17.0] {
            assert_as_built_anew(&[[Part::Sphere, Part::Side]], Part::Start, distance);
        }
    }

    #[test]
    fn two_rounds_between_faces_of_one_name_are_one_blend() {
        // A column through the ball: its side is two faces of one name, and the round between the sphere and the
        // side two rings, each a chain of its own. The names of their supports do not tell them apart, and need
        // not: the round is that of every edge between the two names.
        let through = layouts()
            .into_iter()
            .find(|(name, _)| *name == "through")
            .expect("the layout of a column through the ball")
            .1;
        for (part, distance) in [(Part::Sphere, 4.0), (Part::Side, -1.0), (Part::Start, 8.0)] {
            assert_layout_as_built_anew(through, &[[Part::Sphere, Part::Side]], part, distance);
        }
    }

    #[test]
    fn the_blends_taken_out_grow_with_their_reach_from_the_chosen_faces() {
        let layout = ball_and_column();
        let mut world = World::new();
        let bodies = layout.united(&mut world).expect("the union");
        let body = bodies[0];
        assert!(rounded(&mut world, layout, &bodies, &[[Part::Sphere, Part::Side]], ROUND_RADIUS).expect("the round"));
        let round: Vec<FaceId> = world
            .body(body)
            .faces()
            .filter(|f| f.blend().is_some())
            .map(|f| f.id())
            .collect();
        assert_eq!(round.len(), 1);
        let of = |part: Part| layout.faces(&world, body, part)[0];
        let (sphere, start, end) = (of(Part::Sphere), of(Part::Start), of(Part::End));
        // The sphere is a support of the round.
        assert_eq!(taken_out(&world, body, &|f| f == sphere, Touched::Standing), round);
        // The start caps it: no support, but an edge with it.
        assert_eq!(taken_out(&world, body, &|f| f == start, Touched::Standing), vec![]);
        assert_eq!(taken_out(&world, body, &|f| f == start, Touched::Meeting), round);
        // The end lies away from it.
        assert_eq!(taken_out(&world, body, &|f| f == end, Touched::Meeting), vec![]);
        assert_eq!(taken_out(&world, body, &|f| f == end, Touched::All), round);
    }

    #[test]
    fn a_blend_left_in_the_solid_holds_while_the_faces_beside_it_are_those_that_were() {
        // A ball on the side of the column, the rim of the end of the column rounded, the ball grown by 23 until it
        // reaches that round. The sphere is no support of the round and does not meet it: the round is left in the
        // solid.
        let layout = layouts()
            .into_iter()
            .find(|(name, _)| *name == "ball-on-side")
            .expect("the layout of a ball on the side of the column")
            .1;
        let mut world = World::new();
        let bodies = layout.united(&mut world).expect("the union");
        let body = bodies[0];
        assert!(rounded(&mut world, layout, &bodies, &[[Part::Side, Part::End]], ROUND_RADIUS).expect("the round"));
        let sphere = layout.faces(&world, body, Part::Sphere)[0];
        let round = world
            .body(body)
            .faces()
            .find(|f| f.blend().is_some())
            .expect("the round")
            .name()
            .clone();
        assert_eq!(taken_out(&world, body, &|f| f == sphere, Touched::Meeting), vec![]);
        let name_of = |world: &World, part: Part| world.face(layout.faces(world, body, part)[0]).name().clone();
        let left = blends_left(
            &world,
            body,
            &[],
            &|f| FaceImage::offset(if f == sphere { 1.0 } else { 0.0 }),
            &keep,
        );
        assert_eq!(left.beside.len(), 1);
        let others = &left.beside[&round];
        let mut expected = vec![round.clone(), name_of(&world, Part::Side), name_of(&world, Part::End)];
        expected.sort();
        let mut others: Vec<_> = others.iter().map(|d| d.name.clone()).collect();
        others.sort();
        assert_eq!(others, expected);
        // The solid as it is holds; with the end left out of what was beside the round, it does not.
        assert!(left.hold(&world, &[body]));
        assert!(left.met.is_empty(), "the round is away from the ball");
        let mut fewer = BlendsLeft {
            beside_removed: left.beside_removed,
            beside: left.beside.clone(),
            met: Vec::new(),
        };
        fewer
            .beside
            .get_mut(&round)
            .expect("one round")
            .retain(|d| d.name != name_of(&world, Part::End));
        assert!(!fewer.hold(&world, &[body]));
        // With nothing taken out, the grown ball cuts the round, which has the sphere beside it then.
        let image_of = |f: FaceId| {
            if f == sphere {
                FaceImage::offset(23.0)
            } else {
                FaceImage::identity()
            }
        };
        let cut = solid_offset::image_of_solid(&mut world, body, image_of, keep)
            .expect("the solid with the round has an image");
        let beside_the_round: Vec<Name> = world
            .body(cut[0])
            .faces()
            .filter(|f| *f.name() == round)
            .flat_map(|f| {
                f.edges()
                    .flat_map(|e| e.faces().collect::<Vec<_>>())
                    .collect::<Vec<_>>()
            })
            .map(|f| f.name().clone())
            .collect();
        assert!(beside_the_round.contains(&name_of(&world, Part::Sphere)));
        assert!(!left.hold(&world, &cut));
        // The same cut on a recognized round identifies the reading on the original solid.
        let mut recognized = world.clone();
        let id = recognized
            .body(body)
            .faces()
            .find(|f| *f.name() == round)
            .expect("the round")
            .id();
        let Some(BlendKind::Section(section, _)) = recognized.face(id).blend().cloned() else {
            panic!("a round section")
        };
        recognized
            .face_mut(id)
            .set_blend(Some(BlendKind::Section(section, None)));
        assert_eq!(
            left.image_holds(&world, &cut, &recognized, body, &keep),
            Err((Stage::Image, LocalOperationError::Rebuild(RebuildError::InTheWay(id))))
        );
        // The run with the round left in gives no result, and leaves the world as it was.
        let bodies = world.bodies().iter().count();
        assert_eq!(without_blends(&mut world, body, &[], &image_of, &keep), Ok(None));
        assert_eq!(world.bodies().iter().count(), bodies);
        // The operation takes the round out and builds it again on what the ball has left of the rim.
        assert_layout_as_built_anew(layout, &[[Part::Side, Part::End]], Part::Sphere, 23.0);
        // The ball grown by 12 does not reach the round, which stays as it is.
        let near = |f: FaceId| {
            if f == sphere {
                FaceImage::offset(12.0)
            } else {
                FaceImage::identity()
            }
        };
        let kept = without_blends(&mut world, body, &[], &near, &keep)
            .expect("the solid with the round has an image")
            .expect("the round is as it was");
        assert!(left.hold(&world, &kept) && left.read(&world, &kept));
        assert_layout_as_built_anew(layout, &[[Part::Side, Part::End]], Part::Sphere, 12.0);
    }

    #[test]
    fn a_round_built_again_runs_along_its_own_edges_only() {
        // A ball on the side of the column, every edge rounded, the end moved into the ball: the new edge between
        // the ball and the end goes on tangentially from the fillet of the ball over the round of the rim, and
        // stays sharp.
        let layout = layouts()
            .into_iter()
            .find(|(name, _)| *name == "ball-on-side")
            .expect("the layout of a ball on the side of the column")
            .1;
        let all = [
            [Part::Sphere, Part::Side],
            [Part::Side, Part::Start],
            [Part::Side, Part::End],
        ];
        assert_layout_as_built_anew(layout, &all, Part::End, -31.0);
    }

    #[test]
    fn a_round_with_free_sections_after_the_start_moves_matches_a_fresh_build() {
        let layout = layouts()
            .into_iter()
            .find(|(name, _)| *name == "wide")
            .expect("the layout of a wide column")
            .1;
        assert_layout_as_built_anew(layout, &[[Part::Sphere, Part::Side]], Part::Start, -19.0);
    }

    #[test]
    fn a_failure_is_that_of_the_reach_that_got_furthest() {
        // A round twice the usual radius reaches the cap of the wide column when its end
        // moves in by 42. The skin fails with the round in place. The sharp solid takes
        // its image, but the round finds no cap there. The latter failure takes precedence.
        const DISTANCE: f64 = -42.0;
        const RADIUS: f64 = 2.0 * ROUND_RADIUS;
        let layout = layouts()
            .into_iter()
            .find(|(name, _)| *name == "wide")
            .expect("the layout of a wide column")
            .1;
        let mut world = World::new();
        let bodies = layout.united(&mut world).expect("the union");
        let body = bodies[0];
        assert!(rounded(&mut world, layout, &bodies, &[[Part::Sphere, Part::Side]], RADIUS).expect("the round"));
        let end = layout.faces(&world, body, Part::End);
        let image_of = |f: FaceId| {
            if end.contains(&f) {
                FaceImage::offset(DISTANCE)
            } else {
                FaceImage::identity()
            }
        };
        let left_in = without_blends(&mut world, body, &[], &image_of, &keep);
        assert!(
            matches!(
                left_in,
                Err((Stage::Image, LocalOperationError::Offset(SolidOffsetError::Skin(_))))
            ),
            "{left_in:?}"
        );
        let error = world
            .local_operation(body, &end, |_| FaceImage::offset(DISTANCE), keep)
            .expect_err("the round does not fit");
        assert!(
            matches!(error, LocalOperationError::Rebuild(RebuildError::Fails(..))),
            "{error:?}"
        );
    }

    #[test]
    fn a_failure_at_a_sharp_edge_under_a_blend_names_the_blend() {
        // The column that starts inside the ball, the edge between the sphere and the side rounded, the ball shrunk
        // by 23 past the hidden start of the column. With the round left in, the solid has no image; with it taken
        // out, the sharp ring where the side enters the sphere is lost. The solid given has no such ring: the failure
        // names the round the ring lies under. With the sharp solid the ring is its own edge, and the failure names
        // it.
        let layout = layouts()
            .into_iter()
            .find(|(name, _)| *name == "start-inside")
            .expect("the layout of a column that starts inside the ball")
            .1;
        let mut world = World::new();
        let bodies = layout.united(&mut world).expect("the union");
        let body = bodies[0];
        let sphere = layout.faces(&world, body, Part::Sphere);
        let ring = layout.edges_between(&world, body, [Part::Sphere, Part::Side]);
        let sharp = world
            .local_operation(body, &sphere, |_| FaceImage::offset(-23.0), keep)
            .expect_err("the ring is lost");
        let LocalOperationError::Offset(SolidOffsetError::Skin(SkinError::EdgeLost(lost))) = sharp else {
            panic!("{sharp:?}");
        };
        assert_eq!(vec![lost], ring);
        assert!(rounded(&mut world, layout, &bodies, &[[Part::Sphere, Part::Side]], ROUND_RADIUS).expect("the round"));
        let rounds: Vec<FaceId> = world
            .body(body)
            .faces()
            .filter(|face| matches!(face.blend(), Some(BlendKind::Section(_, _))))
            .map(|face| face.id())
            .collect();
        assert_eq!(rounds.len(), 1, "one round");
        let sphere = layout.faces(&world, body, Part::Sphere);
        let error = world
            .local_operation(body, &sphere, |_| FaceImage::offset(-23.0), keep)
            .expect_err("the ring under the round is lost");
        let LocalOperationError::OffsetUnderBlends(blends, SolidOffsetError::Skin(SkinError::EdgeLost(lost))) = error
        else {
            panic!("{error:?}");
        };
        assert_eq!(blends, rounds);
        assert!(world.edges().try_get(lost).is_none(), "an edge of the working copy");
    }

    #[test]
    fn a_ball_shrunk_away_from_a_column_with_a_rounded_end_leaves_the_column_with_its_round() {
        // A thin column with a ball on its side and a round of 3 on the rim of its end, far from the ball. The round
        // lies on a torus whose tube is wider than its ring (the column has a radius of 5). The ball shrunk by more
        // than its radius is gone; the column stays, with its round. The segment that asks which way the shell of the
        // solid points ran along the round and touched it, and the solid was taken for turned inside out, of which
        // nothing is left.
        let layout = Layout {
            centre: Vec3::new(15.71119735351328, 36.812956667914435, -4.124194488172531),
            radius: 12.825148708154295,
            start: Vec3::new(5.161569545693851, -2.44776153174465, -14.529617623178272),
            along: Vec3::new(0.006288373832423724, 0.9966801477234011, 0.08117351469908664),
            seam: Vec3::new(-0.018057330485768113, -0.08104870507459282, 0.9965465569763712),
            width: 5.032750590910562,
            length: 81.84541700279817,
        };
        let mut world = World::new();
        let bodies = layout.united(&mut world).expect("the union");
        assert!(rounded(&mut world, layout, &bodies, &[[Part::Side, Part::End]], ROUND_RADIUS).expect("the round"));
        let shell = world.body(bodies[0]).outer_shell().expect("a shell");
        assert!(shell.points_outward(None), "the shell of a solid points out of it");
        let outcome = run(&Case {
            layout,
            rounds: vec![[Part::Side, Part::End]],
            radius: ROUND_RADIUS,
            part: Part::Sphere,
            distance: -29.742646817581818,
        });
        assert!(
            matches!(outcome, Outcome::Same),
            "{} {}",
            outcome.kind(),
            outcome.detail()
        );
    }

    #[test]
    fn a_round_left_that_a_moved_face_cuts_beyond_the_end_of_its_edge_is_taken_out() {
        // A column that starts in a ball, beside the ring where its side leaves the sphere: the start cuts that ring,
        // and the round between the sphere and the side ends at the start. The start moved in by 6.3 lies beyond the
        // ball: the column is cut off from it, and the image of the solid with the round left in keeps the round,
        // which runs on over its tube beyond the end of its edge and joins the two solids.
        let layout = Layout {
            centre: Vec3::new(6.761671898441753, -21.772832103514094, 15.607375642142998),
            radius: 13.300238251398504,
            start: Vec3::new(18.834329335894793, -11.17744924639318, 15.996645778662533),
            along: Vec3::new(-0.28138001301313026, 0.7001987543704482, -0.6561607978649769),
            seam: Vec3::new(-0.3882324990427917, -0.7083936349404483, -0.5894522751358651),
            width: 4.938081839860912,
            length: 34.61253910249587,
        };
        let rounds = [[Part::Sphere, Part::Side]];
        let distance = -6.327;
        let mut world = World::new();
        let bodies = layout.united(&mut world).expect("the union");
        let body = bodies[0];
        assert!(rounded(&mut world, layout, &bodies, &rounds, ROUND_RADIUS).expect("the round"));
        let start = layout.faces(&world, body, Part::Start)[0];
        // The round does not stand on the start, it ends there.
        assert_eq!(taken_out(&world, body, &|f| f == start, Touched::Standing), vec![]);
        let left = blends_left(
            &world,
            body,
            &[],
            &|f| FaceImage::offset(if f == start { 1.0 } else { 0.0 }),
            &keep,
        );
        let round = world
            .body(body)
            .faces()
            .find(|f| f.blend().is_some())
            .expect("the round")
            .name()
            .clone();
        assert_eq!(left.met, vec![round]);
        let image_of = |f: FaceId| {
            if f == start {
                FaceImage::offset(distance)
            } else {
                FaceImage::identity()
            }
        };
        let cut = solid_offset::image_of_solid(&mut world, body, image_of, keep)
            .expect("the solid with the round has an image");
        // One solid where the general case has two. Beside the round are the faces that were beside it, and it is
        // no blend of an edge.
        assert_eq!(cut.len(), 1);
        assert!(left.hold(&world, &cut));
        let (faces, edges) = (world.faces().iter().count(), world.edges().iter().count());
        assert!(!left.read(&world, &cut));
        assert_eq!(
            (world.faces().iter().count(), world.edges().iter().count()),
            (faces, edges),
            "the reading leaves the world as it is"
        );
        // The run with the round left in gives no result; the operation takes it out and gives the general case.
        assert_eq!(without_blends(&mut world, body, &[], &image_of, &keep), Ok(None));
        assert_layout_as_built_anew(layout, &rounds, Part::Start, distance);
    }

    #[test]
    fn a_round_in_faces_of_one_name_keeps_what_was_beside_it_by_all_of_them() {
        // A thick column that starts in a ball, its rim there rounded: the ball cuts the round, which is two faces of
        // one name, one beside the sphere and one not. The end moved leaves both as they are: what was beside the
        // round is beside the faces of its name together, and it is not asked to be read.
        let layout = Layout {
            centre: Vec3::new(-12.257249524046792, -6.889809595421278, -10.286420433994042),
            radius: 11.709725425031017,
            start: Vec3::new(-8.876020026836295, -12.895419998376436, -12.746293044833719),
            along: Vec3::new(-0.8525280950084042, 0.13640359830971902, -0.5045690295583967),
            seam: Vec3::new(-0.3115551124675466, -0.9077238701121637, 0.2810174149833605),
            width: 18.99525013150057,
            length: 72.78782332545296,
        };
        let rounds = [[Part::Side, Part::Start]];
        let distance = -9.044587639864893;
        let mut world = World::new();
        let bodies = layout.united(&mut world).expect("the union");
        let body = bodies[0];
        assert!(rounded(&mut world, layout, &bodies, &rounds, ROUND_RADIUS).expect("the round"));
        let named: Vec<FaceId> = world
            .body(body)
            .faces()
            .filter(|f| f.blend().is_some())
            .map(|f| f.id())
            .collect();
        assert_eq!(named.len(), 2, "the round is two faces");
        assert_eq!(world.face(named[0]).name(), world.face(named[1]).name());
        let sphere = layout.faces(&world, body, Part::Sphere)[0];
        let beside_the_sphere = |f: FaceId| world.face(f).edges().any(|e| e.faces().any(|g| g.id() == sphere));
        assert_ne!(beside_the_sphere(named[0]), beside_the_sphere(named[1]));
        let end = layout.faces(&world, body, Part::End)[0];
        let left = blends_left(
            &world,
            body,
            &[],
            &|f| FaceImage::offset(if f == end { 1.0 } else { 0.0 }),
            &keep,
        );
        assert_eq!(left.beside.len(), 1);
        assert!(left.met.is_empty(), "the round is away from the end");
        let image_of = |f: FaceId| {
            if f == end {
                FaceImage::offset(distance)
            } else {
                FaceImage::identity()
            }
        };
        let moved = without_blends(&mut world, body, &[], &image_of, &keep)
            .expect("the solid with the round has an image")
            .expect("the round is as it was");
        assert!(left.hold(&world, &moved) && left.read(&world, &moved));
        assert_layout_as_built_anew(layout, &rounds, Part::End, distance);
    }

    #[test]
    fn a_blend_that_meets_a_chosen_face_at_a_vertex_only_is_reached_by_meeting() {
        // A thick column whose start a ball cuts, the rim of the start rounded: where the round ends at the ball, the
        // blend has made corner faces, which touch the sphere in one point each. The ball shrunk away leaves the rim
        // whole, and its round runs all around it: the corner faces are gone.
        let layout = Layout {
            centre: Vec3::new(-32.0205913514396, 33.62859099851763, 18.671078045689566),
            radius: 29.12450909126094,
            start: Vec3::new(-8.782550832609516, -4.426348413607002, -1.8216833641859154),
            along: Vec3::new(-0.07989630192640003, -0.8180513090542948, 0.5695688164682476),
            seam: Vec3::new(-0.9691119649687707, -0.06999860872285393, -0.23647873927952395),
            width: 22.895753591739975,
            length: 63.570740198164,
        };
        let rounds = [[Part::Side, Part::Start]];
        let mut world = World::new();
        let bodies = layout.united(&mut world).expect("the union");
        let body = bodies[0];
        assert!(rounded(&mut world, layout, &bodies, &rounds, ROUND_RADIUS).expect("the round"));
        let sphere = layout.faces(&world, body, Part::Sphere)[0];
        let end = layout.faces(&world, body, Part::End)[0];
        let at_an_edge = |face: FaceRef<'_>, of: FaceId| face.edges().any(|e| e.faces().any(|g| g.id() == of));
        let blends = || world.body(body).faces().filter(|f| f.blend().is_some());
        assert!(
            blends().any(|f| meets(f, |l| l.face().id() == sphere) && !at_an_edge(f, sphere)),
            "a blend face touches the sphere at a vertex only"
        );
        assert!(blends().all(|f| meets(f, |l| l.face().id() == sphere) || !at_an_edge(f, sphere)));
        assert!(
            blends().all(|f| !meets(f, |l| l.face().id() == end)),
            "the round is away from the end"
        );
        // No blend stands on the sphere; those that meet it are taken out with the blends they share an edge with.
        assert_eq!(taken_out(&world, body, &|f| f == sphere, Touched::Standing), vec![]);
        let meeting = taken_out(&world, body, &|f| f == sphere, Touched::Meeting);
        assert_eq!(meeting, blends().map(|f| f.id()).collect::<Vec<_>>());
        assert_eq!(taken_out(&world, body, &|f| f == end, Touched::Meeting), vec![]);
        let left = blends_left(
            &world,
            body,
            &[],
            &|f| FaceImage::offset(if f == sphere { 1.0 } else { 0.0 }),
            &keep,
        );
        assert!(!left.met.is_empty());
        for distance in [-38.53615796656338, -10.829625084814197] {
            assert_layout_as_built_anew(layout, &rounds, Part::Sphere, distance);
        }
    }

    #[test]
    fn a_stub_whose_start_moves_across_the_ring_of_its_foot_is_not_gone() {
        // A column that ends in a ball; its start, outside, moved in by 8.9 comes to cross the ring in which its side
        // leaves the sphere: a sliver of the column stays outside the ball. At the start and the middle of each of
        // the two rings of the side, each has passed the other, and the side was judged gone and the ball returned
        // alone. The rings cross: the side keeps a region its loops do not bound as they are, and the operation gives
        // the solid of the general case or fails with the side, never the ball alone.
        let case = Case {
            layout: Layout {
                centre: Vec3::new(-30.005712506690696, 2.784724052018274, -17.047600975033525),
                radius: 20.640564414630738,
                start: Vec3::new(-16.060520018669706, 18.762325177571647, -5.68631451810516),
                along: Vec3::new(-0.5444316597398184, -0.6550089155614172, -0.5239823359694514),
                seam: Vec3::new(-0.4256901061802832, 0.7540111203760922, -0.5002550987740249),
                width: 12.6724914821717,
                length: 37.787781652332,
            },
            rounds: Vec::new(),
            radius: ROUND_RADIUS,
            part: Part::Start,
            distance: -8.936750840527914,
        };
        let outcome = run(&case);
        assert!(
            matches!(outcome, Outcome::Same) || outcome.detail().starts_with("Offset(Skin(LoopsPass("),
            "{} {}",
            outcome.kind(),
            outcome.detail()
        );
        // Moved in a little further the start lies in the ball, and the ball alone is the solid.
        let within = Case {
            distance: -12.0,
            ..case
        };
        let outcome = run(&within);
        assert!(
            matches!(outcome, Outcome::Same),
            "{} {}",
            outcome.kind(),
            outcome.detail()
        );
    }

    #[test]
    fn a_failure_under_layers_of_blends_is_found_at_the_sharp_edges_the_working_copy_holds() {
        // A ball and a column that lies obliquely through it, every edge rounded: the fillets of the sphere lie a
        // layer above the rounds of the rims and are taken out first; taking the rounds of the rims out then replaces
        // sharp edges under the fillets. A failure at a vertex only the working copy holds is looked up at the sharp
        // edges the copy still holds; the edges replaced end nowhere.
        let layout = Layout {
            centre: Vec3::new(-14.73542318139684, 0.44516262353885594, -22.986543100850685),
            radius: 26.054215051321282,
            start: Vec3::new(13.473082597980593, 12.56637381817356, 5.120193821091867),
            along: Vec3::new(-0.608381870759101, -0.5444398375979104, -0.5774571521489862),
            seam: Vec3::new(-0.7684155362744559, 0.22208509217075903, 0.6001797859371355),
            width: 12.416567851983075,
            length: 57.84143768843175,
        };
        let all = round_sets()
            .into_iter()
            .find(|(name, _)| *name == "all")
            .expect("the set of every edge")
            .1;
        let mut world = World::new();
        let bodies = layout.united(&mut world).expect("the union");
        let body = bodies[0];
        assert!(rounded(&mut world, layout, &bodies, &all, ROUND_RADIUS).expect("the rounds"));
        let taken: Vec<FaceId> = world
            .body(body)
            .faces()
            .filter(|face| face.blend().is_some())
            .map(|face| face.id())
            .collect();
        let layers = layers(&world, &taken).expect("the layers");
        assert!(layers.len() > 1, "blends in layers");
        let mut work = world.clone();
        let out: Vec<Unblended> = layers
            .iter()
            .rev()
            .map(|layer| unblend(&mut work, layer).expect("taken out"))
            .collect();
        let unblended: Vec<&Unblended> = out.iter().collect();
        let sharp = || {
            unblended
                .iter()
                .flat_map(|layer| &layer.spines)
                .flat_map(|spine| &spine.edges)
        };
        assert!(
            sharp().any(|&edge| work.edges().try_get(edge).is_none()),
            "a sharp edge of the layer taken out first is replaced by the next"
        );
        // A vertex of the working copy at the end of a sharp edge it holds: under the blends of the edges that end
        // there.
        let (vertex, expected) = sharp()
            .filter(|&&edge| work.edges().try_get(edge).is_some())
            .filter_map(|&edge| work.edge(edge).start().map(|vertex| vertex.id()))
            .find(|&vertex| world.vertices().try_get(vertex).is_none())
            .map(|vertex| {
                let rounds: BTreeSet<FaceId> = unblended
                    .iter()
                    .flat_map(|layer| &layer.spines)
                    .filter(|spine| {
                        spine.edges.iter().any(|&edge| {
                            work.edges().try_get(edge).is_some() && {
                                let edge = work.edge(edge);
                                [edge.start(), edge.end()]
                                    .iter()
                                    .flatten()
                                    .any(|end| end.id() == vertex)
                            }
                        })
                    })
                    .map(|spine| spine.round)
                    .collect();
                (vertex, rounds.into_iter().collect::<Vec<_>>())
            })
            .expect("a sharp vertex the solid given does not hold");
        assert!(!expected.is_empty());
        let error = SolidOffsetError::Skin(SkinError::VertexSplits(vertex));
        let place = Place::of(body);
        assert_eq!(blends_over(&world, &work, &place, &unblended, &error), expected);
        // An edge neither world holds stands for every blend taken out.
        let replaced = *sharp()
            .find(|&&edge| work.edges().try_get(edge).is_none() && world.edges().try_get(edge).is_none())
            .expect("a sharp edge replaced");
        let every: BTreeSet<FaceId> = unblended
            .iter()
            .flat_map(|layer| &layer.spines)
            .map(|spine| spine.round)
            .collect();
        let error = SolidOffsetError::Skin(SkinError::EdgeLost(replaced));
        let found = blends_over(&world, &work, &place, &unblended, &error);
        assert!(!found.is_empty() && found.iter().all(|round| every.contains(round)));
    }

    #[test]
    fn the_layers_built_again_are_the_rounds_of_one_blend() {
        // Every edge of the ball and the column rounded, the end moved into the ball by 42. The fillets of the
        // sphere lie a layer above the rounds of the rims, since at the start they run over the round of its rim.
        // The end brings the fillet between sphere and side to the round of the rim of the end, where it runs on
        // as it does built in one blend.
        let all = [
            [Part::Sphere, Part::Side],
            [Part::Sphere, Part::Start],
            [Part::Side, Part::Start],
            [Part::Side, Part::End],
        ];
        let case = Case {
            layout: ball_and_column(),
            rounds: all.to_vec(),
            radius: ROUND_RADIUS,
            part: Part::End,
            distance: -42.0,
        };
        let outcome = run(&case);
        assert!(
            matches!(outcome, Outcome::Same | Outcome::OtherCounts(..)),
            "{} {}",
            outcome.kind(),
            outcome.detail()
        );
        // The ball grown by 42 reaches the round of the rim of the end, which no support of it is: left in the
        // solid, the round would stand in the way of the fillet built again. It is taken out before that.
        let case = Case {
            part: Part::Sphere,
            distance: 42.0,
            ..case
        };
        let outcome = run(&case);
        assert!(
            matches!(outcome, Outcome::Same),
            "{} {}",
            outcome.kind(),
            outcome.detail()
        );
    }

    #[test]
    fn a_blend_built_again_goes_on_along_the_edges_the_blends_before_it_created() {
        // The sharp ball and column with the end of the column moved into the ball by 42: the rim of the end is an
        // arc from the sphere to the sphere. Its round is built first; the fillet between the sphere and the side
        // ends where the side ends at that round.
        let layout = ball_and_column().moved(Part::End, -42.0);
        let mut world = World::new();
        let body = layout.united(&mut world).expect("the union")[0];
        name_all(&mut world);
        let spine = |world: &World, pair: [Part; 2], n: u32| Spine {
            round: layout.faces(world, body, pair[0])[0],
            faces: vec![layout.faces(world, body, pair[0])[0]],
            call: BlendCall::UNKNOWN,
            edges: layout.edges_between(world, body, pair),
            section: Arc::new(BlendSection::circular(Law::Constant(ROUND_RADIUS))),
            supports: pair.map(|part| layout.faces(world, body, part)[0]),
            name: Some(named(Token::Fillet, n)),
            courses: [None, None],
            parts: Vec::new(),
        };
        let none = BTreeSet::new();
        let rim = spine(&world, [Part::Side, Part::End], 1);
        let built = blend_again(&mut world, body, &[rim], &JointNames::default(), &none).expect("the round of the rim");
        let created: BTreeSet<EdgeId> = built
            .faces
            .iter()
            .flat_map(|&f| world.face(f).edges().map(|e| e.id()).collect::<Vec<_>>())
            .collect();
        let fillet = spine(&world, [Part::Sphere, Part::Side], 2);
        // With only its own Edges the Fillet stops at free sections through their end Vertices.
        let mut stopped = world.clone();
        blend_again(
            &mut stopped,
            body,
            std::slice::from_ref(&fillet),
            &JointNames::default(),
            &none,
        )
        .expect("free sections through the two terminal Vertices");
        name_all(&mut stopped);
        let found = stopped.deep_check(Some(body));
        assert!(found.is_empty(), "{found:?}");
        assert!(stopped.body(body).crossing_faces().is_none());
        // With the edges the round created, it runs on between the sphere and that round, under its own name.
        let fillet_name = fillet.name.clone().expect("named above");
        let sphere = fillet.supports[0];
        blend_again(&mut world, body, &[fillet], &JointNames::default(), &created).expect("the fillet runs on");
        let round_of_the_rim = named(Token::Fillet, 1);
        let beside = |face: FaceRef<'_>, name: &Name| face.edges().any(|e| e.faces().any(|g| g.name() == name));
        let sphere_name = world.face(sphere).name().clone();
        assert!(
            world
                .body(body)
                .faces()
                .any(|f| *f.name() == fillet_name && beside(f, &round_of_the_rim) && beside(f, &sphere_name)),
            "a face of the fillet between the sphere and the round of the rim"
        );
        name_all(&mut world);
        let found = world.deep_check(Some(body));
        assert!(found.is_empty(), "{found:?}");
    }

    /// The name of every new solid and face of a local operation, as Move Face names them: a face keeps the name of
    /// the face it comes from.
    pub(crate) fn keep(cell: SkinCell<'_>) -> Name {
        match cell {
            SkinCell::Body => named(Token::Body, 1),
            SkinCell::Face(_, source) => source.clone(),
            SkinCell::Step(_, source) => Name::created(
                named(Token::MoveFace, 1),
                Token::Side,
                source.into_iter().cloned().collect(),
            ),
        }
    }

    /// The face of `body` whose normal at its inner point is `normal`.
    fn facing(world: &World, body: BodyId, normal: Vec3) -> FaceId {
        world
            .body(body)
            .faces()
            .find(|f| f.normal(f.inner_point()).coincides(normal, 1e-9))
            .expect("a face of that normal")
            .id()
    }

    /// The edge of `body` between two points, by its vertices.
    pub(crate) fn edge(world: &World, body: BodyId, a: Vec3, b: Vec3) -> EdgeId {
        let at = |v: Option<pm_topology::VertexRef<'_>>, q: Vec3| v.is_some_and(|v| v.point().coincides(q, 1e-9));
        world
            .body(body)
            .edges()
            .find(|e| (at(e.start(), a) && at(e.end(), b)) || (at(e.start(), b) && at(e.end(), a)))
            .map(|e| e.id())
            .expect("an edge between the two points")
    }

    /// Blends `edges` of `body` with `section` in one call, as a fillet feature names its faces; the new faces.
    pub(crate) fn blended(world: &mut World, body: BodyId, edges: &[EdgeId], section: BlendSection) -> Vec<FaceId> {
        blended_with(world, body, edges, section, &SectionCourses::default())
    }

    /// Blends `edges` of `body` with `section` and the courses `courses` along them in one call, as a fillet feature
    /// names its faces; the new faces.
    pub(crate) fn blended_with(
        world: &mut World,
        body: BodyId,
        edges: &[EdgeId],
        section: BlendSection,
        courses: &SectionCourses,
    ) -> Vec<FaceId> {
        name_all(world);
        let section = Arc::new(section);
        let specs: Vec<BlendChainSpec> = edges
            .iter()
            .map(|&e| BlendChainSpec {
                edges: vec![e],
                section: section.clone(),
                skip_unblendable: false,
                courses: courses.clone(),
            })
            .collect();
        let feature = named(Token::Fillet, 1);
        let name = |w: &World, cell: BlendCell| match cell {
            BlendCell::Blend(e) => Some(Name::created(feature.clone(), Token::Blend, vec![w.edge_name(e)?])),
            BlendCell::Corner(v) | BlendCell::End(_, v) => {
                Some(Name::created(feature.clone(), Token::Corner, vec![w.vertex_name(v)?]))
            }
        };
        let faces = world
            .blend(body, &specs, BlendOptions::default(), name)
            .expect("the blend")
            .faces;
        name_all(world);
        faces
    }

    /// The faces `chosen` of `body` moved by `distance`, every other face at rest.
    fn moved(
        world: &mut World,
        body: BodyId,
        chosen: &[FaceId],
        distance: f64,
    ) -> Result<Vec<BodyId>, LocalOperationError> {
        world.local_operation(body, chosen, |_| FaceImage::offset(distance), keep)
    }

    /// The volume of the one solid of `bodies`, which passes the full check once its edges and vertices are named, as
    /// the end of a feature names them.
    fn volume_of_one(world: &mut World, bodies: &[BodyId]) -> f64 {
        let [one] = bodies else {
            panic!("one solid, got {bodies:?}");
        };
        name_all(world);
        assert_eq!(world.deep_check(Some(*one)), vec![], "the full check");
        world.body(*one).mass_properties(1e-9).expect("converges").volume
    }

    /// The block 40 × 40 × 20 with its vertical edge at (40, 40) rounded by 5: the block, the round, the side y = 40.
    pub(crate) fn rounded_block(world: &mut World) -> (BodyId, FaceId, FaceId) {
        let body = block(world, 1, Vec3::ZERO, Vec3::new(40.0, 40.0, 20.0));
        let vertical = edge(world, body, Vec3::new(40.0, 40.0, 0.0), Vec3::new(40.0, 40.0, 20.0));
        let round = blended(world, body, &[vertical], BlendSection::circular(Law::Constant(5.0)))[0];
        let side = facing(world, body, Vec3::Y);
        (body, round, side)
    }

    /// The volume of the block `x` × `y` × `h` less a vertical round of radius `r`, by hand.
    fn block_less_round(x: f64, y: f64, h: f64, r: f64) -> f64 {
        x * y * h - (1.0 - PI / 4.0) * r * r * h
    }

    #[test]
    fn a_side_beside_a_round_moves_and_the_round_follows_with_its_radius_and_name() {
        // The side y = 40 moved out by 1: the block is 40 × 41 × 20, the round of 5 stands on the edge at (40, 41),
        // under its name and as a blend; the given solid is unchanged. The same as the sharp block with the side moved
        // and then rounded.
        let mut world = World::new();
        let (body, round, side) = rounded_block(&mut world);
        let before = world.body(body).mass_properties(1e-9).expect("converges").volume;
        let result = moved(&mut world, body, &[side], 1.0).expect("the round is built again");
        let volume = volume_of_one(&mut world, &result);
        assert!(
            (volume - block_less_round(40.0, 41.0, 20.0, 5.0)).abs() < 1e-6,
            "{volume}"
        );
        let again = world
            .body(result[0])
            .faces()
            .find(|f| f.name() == world.face(round).name())
            .expect("the round, by its name");
        assert_eq!(again.blend().map(either_way), world.face(round).blend().map(either_way));
        assert_eq!(world.body(result[0]).faces().count(), 7, "no step face");
        let unchanged = world.body(body).mass_properties(1e-9).expect("converges").volume;
        assert!((unchanged - before).abs() < 1e-9, "the given solid stays");

        let mut general = World::new();
        let sharp = block(&mut general, 1, Vec3::ZERO, Vec3::new(40.0, 40.0, 20.0));
        let side = facing(&general, sharp, Vec3::Y);
        name_all(&mut general);
        let image = |face| {
            if face == side {
                FaceImage::offset(1.0)
            } else {
                FaceImage::identity()
            }
        };
        let grown = general.offset_solid(sharp, image, keep).expect("the side moves")[0];
        let vertical = edge(&general, grown, Vec3::new(40.0, 41.0, 0.0), Vec3::new(40.0, 41.0, 20.0));
        blended(
            &mut general,
            grown,
            &[vertical],
            BlendSection::circular(Law::Constant(5.0)),
        );
        let expected = general.body(grown).mass_properties(1e-9).expect("converges").volume;
        assert!((volume - expected).abs() < 1e-6, "{volume} against {expected}");
    }

    #[test]
    fn a_chosen_round_keeps_its_radius_and_a_round_alone_changes_nothing() {
        // The round and both its sides moved out by 1: the sides move, the round is built again with its radius 5 on
        // the edge at (41, 41); its own offset is not applied. The round alone is refused.
        let mut world = World::new();
        let (body, round, side) = rounded_block(&mut world);
        let other = facing(&world, body, Vec3::X);
        let result = moved(&mut world, body, &[side, round, other], 1.0).expect("the round is built again");
        let volume = volume_of_one(&mut world, &result);
        assert!(
            (volume - block_less_round(41.0, 41.0, 20.0, 5.0)).abs() < 1e-6,
            "{volume}"
        );
        assert_eq!(
            moved(&mut world, body, &[round], 1.0),
            Err(LocalOperationError::OnlyBlends)
        );
    }

    #[test]
    fn a_band_stands_on_the_faces_of_its_edge_and_on_those_its_ball_touches() {
        // The round of one top edge of a block, with both sides recorded: it stands on the two faces of its edge, which
        // its ball touches, with the record of its edge and without it. With the sides of its right contact curve
        // cleared, as where a ball rolls along an edge, it still stands on the two faces of its edge where it records
        // them, and on every face around it where it does not: the caps as well.
        let mut world = World::new();
        let body = block(&mut world, 1, Vec3::ZERO, Vec3::new(40.0, 20.0, 10.0));
        let e = edge(&world, body, Vec3::new(0.0, 0.0, 10.0), Vec3::new(40.0, 0.0, 10.0));
        let [face] = blended(&mut world, body, &[e], BlendSection::circular(Law::Constant(2.0)))[..] else {
            panic!("one round");
        };
        let read = |world: &World| {
            let mut faces = supports(world.face(face), &world.body(body).faces_by_name());
            faces.sort_unstable();
            faces.dedup();
            faces
        };
        let mut touched: Vec<FaceId> = world
            .face(face)
            .lanes()
            .filter(|l| l.blend_side().is_some())
            .filter_map(|l| Some(l.partner()?.face().id()))
            .collect();
        touched.sort_unstable();
        touched.dedup();
        assert_eq!(touched.len(), 2, "the top and the side");
        assert_eq!(read(&world), touched);
        let Some(BlendKind::Section(section, Some(_))) = world.face(face).blend().cloned() else {
            panic!("the round records the faces of its edge");
        };
        let without_record = |world: &World| {
            let mut copy = world.clone();
            copy.face_mut(face)
                .set_blend(Some(BlendKind::Section(section.clone(), None)));
            read(&copy)
        };
        assert_eq!(without_record(&world), touched);
        let left_only: Vec<Option<BlendSide>> = world
            .face(face)
            .lanes()
            .map(|l| l.blend_side().filter(|&s| s == BlendSide::Left))
            .collect();
        world.face_mut(face).set_blend_sides(&left_only);
        assert_eq!(read(&world), touched);
        let mut around: Vec<FaceId> = world
            .face(face)
            .edges()
            .flat_map(|e| e.faces().map(|f| f.id()))
            .collect();
        around.retain(|&f| f != face);
        around.sort_unstable();
        around.dedup();
        assert_eq!(around.len(), 4, "the top, the side and the two caps");
        assert_eq!(without_record(&world), around);
    }

    #[test]
    fn rounds_that_meet_one_taken_out_are_taken_out_with_it_and_the_others_stay() {
        // The plate 40 × 20 × 10 with the four edges of its top rounded by 2, which meet each other at the corners,
        // and a bottom edge rounded by 1. The side x = 40 moves out by 3: the round on its top edge is taken out
        // (rule 1), the two it meets (rule 3) and the one opposite, which they meet; the bottom round on the other
        // side stays, with the identity as its image. The same as the sharp plate with the side moved and then
        // rounded.
        let mut world = World::new();
        let body = block(&mut world, 1, Vec3::ZERO, Vec3::new(40.0, 20.0, 10.0));
        let top = |x: f64, y: f64| Vec3::new(x, y, 10.0);
        let rim = |world: &World, body, w: f64| {
            [
                edge(world, body, top(0.0, 0.0), top(w, 0.0)),
                edge(world, body, top(w, 0.0), top(w, 20.0)),
                edge(world, body, top(w, 20.0), top(0.0, 20.0)),
                edge(world, body, top(0.0, 20.0), top(0.0, 0.0)),
            ]
        };
        let bottom = |world: &World, body| edge(world, body, Vec3::ZERO, Vec3::new(0.0, 20.0, 0.0));
        let edges = rim(&world, body, 40.0);
        let rounds = blended(&mut world, body, &edges, BlendSection::circular(Law::Constant(2.0)));
        let edges = [bottom(&world, body)];
        let below = blended(&mut world, body, &edges, BlendSection::circular(Law::Constant(1.0)));
        let side = facing(&world, body, Vec3::X);
        let mut expected_taken = rounds.clone();
        expected_taken.sort_unstable();
        assert_eq!(
            taken_out(&world, body, &|f| f == side, Touched::Standing),
            expected_taken
        );
        let result = moved(&mut world, body, &[side], 3.0).expect("the rounds are built again");
        let volume = volume_of_one(&mut world, &result);
        let kept = world
            .body(result[0])
            .faces()
            .find(|f| f.name() == world.face(below[0]).name())
            .expect("the bottom round");
        assert_eq!(kept.blend(), world.face(below[0]).blend(), "kept as a blend");

        let mut general = World::new();
        let sharp = block(&mut general, 1, Vec3::ZERO, Vec3::new(40.0, 20.0, 10.0));
        let side = facing(&general, sharp, Vec3::X);
        name_all(&mut general);
        let image = |face| {
            if face == side {
                FaceImage::offset(3.0)
            } else {
                FaceImage::identity()
            }
        };
        let grown = general.offset_solid(sharp, image, keep).expect("the side moves")[0];
        let edges = rim(&general, grown, 43.0);
        blended(&mut general, grown, &edges, BlendSection::circular(Law::Constant(2.0)));
        let edges = [bottom(&general, grown)];
        blended(&mut general, grown, &edges, BlendSection::circular(Law::Constant(1.0)));
        let expected = general.body(grown).mass_properties(1e-9).expect("converges").volume;
        assert!((volume - expected).abs() < 1e-6, "{volume} against {expected}");
    }

    #[test]
    fn without_a_blend_touched_it_is_the_offset_of_the_solid() {
        // The block with its round, the side y = 0 moved out by 2, away from the round: nothing is taken out, and the
        // result is that of the offset of the solid, the round at rest still a blend.
        let mut world = World::new();
        let (body, round, _) = rounded_block(&mut world);
        let side = facing(&world, body, -Vec3::Y);
        assert_eq!(taken_out(&world, body, &|f| f == side, Touched::Standing), vec![]);
        let result = moved(&mut world, body, &[side], 2.0).expect("the side moves");
        let volume = volume_of_one(&mut world, &result);
        let image = |face| {
            if face == side {
                FaceImage::offset(2.0)
            } else {
                FaceImage::identity()
            }
        };
        let offset = world.offset_solid(body, image, keep).expect("the side moves");
        assert!((volume - volume_of_one(&mut world, &offset)).abs() < 1e-9);
        assert!(
            (volume - block_less_round(40.0, 42.0, 20.0, 5.0)).abs() < 1e-6,
            "{volume}"
        );
        let kept = world
            .body(result[0])
            .faces()
            .find(|f| f.name() == world.face(round).name())
            .expect("the round");
        assert_eq!(kept.blend(), world.face(round).blend());
    }

    /// The area of the face of `body` named like `face` of the world before.
    fn area_named(world: &World, body: BodyId, face: FaceId) -> f64 {
        let name = world.face(face).name();
        let found = world
            .body(body)
            .faces()
            .find(|f| f.name() == name)
            .expect("the face, by its name");
        found.area().expect("converges")
    }

    /// The offset of the chamfer face `face` at its support named `support`, as the face records it: the offset of its
    /// section on the side whose lanes have that support across.
    fn offset_at(world: &World, face: FaceId, support: &Name) -> f64 {
        let Some(BlendKind::Section(section, _)) = world.face(face).blend() else {
            panic!("a blend of a cross section");
        };
        let [left, right] = section.constant_offsets().expect("constant offsets");
        let sides: Vec<BlendSide> = world
            .face(face)
            .lanes()
            .filter(|l| l.partner().is_some_and(|p| p.face().name() == support))
            .filter_map(|l| l.blend_side())
            .collect();
        match sides[..] {
            [BlendSide::Left, ..] if sides.iter().all(|&s| s == BlendSide::Left) => left,
            [BlendSide::Right, ..] if sides.iter().all(|&s| s == BlendSide::Right) => right,
            _ => panic!("one side at the support, got {sides:?}"),
        }
    }

    #[test]
    fn a_chamfer_on_a_moved_face_follows_it_with_each_offset_on_its_support() {
        // The chamfer of offsets 1 and 2 on the top edge y = 0 of the block 40 × 40 × 20, its top moved into the
        // material by 2: the chamfer stands on the top and the side y = 0, as its face records them, and is built
        // again on the edge at z = 18 with each offset at its support. At the right angle the offset at a support is
        // the strip the chamfer takes of the other one: the top is 40 wide less its strip, the side 20 and then 18 high
        // less its strip, both 40 long. The volume is 40 · 40 · 18 less the prism 1/2 · 1 · 2 · 40 = 40.
        let mut world = World::new();
        let body = block(&mut world, 1, Vec3::ZERO, Vec3::new(40.0, 40.0, 20.0));
        let top_edge = edge(&world, body, Vec3::new(0.0, 0.0, 20.0), Vec3::new(40.0, 0.0, 20.0));
        let section = BlendSection::Chamfer(Law::Constant(1.0), Law::Constant(2.0));
        let chamfer = blended(&mut world, body, &[top_edge], section)[0];
        let (top, side) = (facing(&world, body, Vec3::Z), facing(&world, body, -Vec3::Y));
        let names = [world.face(top).name().clone(), world.face(side).name().clone()];
        let strip_of = |area: f64, width: f64| width - area / 40.0;
        let at = |world: &World, face| names.clone().map(|n| offset_at(world, face, &n));
        let [at_top, at_side] = at(&world, chamfer);
        assert!(
            (at_top * at_side - 2.0).abs() < 1e-12 && (at_top + at_side - 3.0).abs() < 1e-12,
            "1 and 2"
        );
        assert!((strip_of(world.face(top).area().expect("converges"), 40.0) - at_side).abs() < 1e-9);
        assert!((strip_of(world.face(side).area().expect("converges"), 20.0) - at_top).abs() < 1e-9);

        let result = moved(&mut world, body, &[top], -2.0).expect("the chamfer is built again");
        let volume = volume_of_one(&mut world, &result);
        assert!((volume - (28800.0 - 40.0)).abs() < 1e-6, "{volume}");
        assert!((strip_of(area_named(&world, result[0], top), 40.0) - at_side).abs() < 1e-9);
        assert!((strip_of(area_named(&world, result[0], side), 18.0) - at_top).abs() < 1e-9);
        let again = world
            .body(result[0])
            .faces()
            .find(|f| f.name() == world.face(chamfer).name())
            .expect("the chamfer, by its name")
            .id();
        assert_eq!(
            at(&world, again),
            [at_top, at_side],
            "each offset at the support it was at"
        );
    }

    #[test]
    fn a_face_that_caps_a_chamfer_is_no_support_and_the_chamfer_stays() {
        // The chamfer of 1 on the top edge y = 0 of the block; the side x = 40, which caps it, moved out by 3: the
        // chamfer is no blend of that side and stays as it is, grown up to the side with its surface. The block
        // 43 × 40 × 20 less the prism 1/2 · 1 · 1 · 43.
        let mut world = World::new();
        let body = block(&mut world, 1, Vec3::ZERO, Vec3::new(40.0, 40.0, 20.0));
        let top_edge = edge(&world, body, Vec3::new(0.0, 0.0, 20.0), Vec3::new(40.0, 0.0, 20.0));
        let one = Law::Constant(1.0);
        blended(&mut world, body, &[top_edge], BlendSection::Chamfer(one.clone(), one));
        let cap = facing(&world, body, Vec3::X);
        assert_eq!(taken_out(&world, body, &|f| f == cap, Touched::Standing), vec![]);
        let result = moved(&mut world, body, &[cap], 3.0).expect("the side moves");
        let volume = volume_of_one(&mut world, &result);
        assert!((volume - (43.0 * 800.0 - 21.5)).abs() < 1e-6, "{volume}");
    }

    #[test]
    fn a_ring_round_on_a_moved_end_is_built_again_around_it() {
        // The cylinder of radius 10 from z = 0 to 20, the rim of its top rounded by 2: a ring between the top and the
        // mantle. The top moved out by 5: the ring is taken out, the closed sharp edge comes back, and the ring is built
        // again around the rim at z = 25. The cylinder of height 25 less the ring 2π · (10 − c) · (1 − π/4) · 4, with c
        // the distance of the centroid of the region cut off at a right corner of a round of 2 from the corner side,
        // 2 · (10 − 3π) / (12 − 3π); the same as the sharp cylinder of height 25 rounded.
        let top_rim = |world: &World, body: BodyId| -> EdgeId {
            let top = facing(world, body, Vec3::Z);
            world.face(top).edges().next().expect("the rim of the top").id()
        };
        let mut world = World::new();
        let body = column(&mut world, 1, 0.0, 0.0, 10.0, 0.0, 20.0);
        let rim = top_rim(&world, body);
        let ring = blended(&mut world, body, &[rim], BlendSection::circular(Law::Constant(2.0)))[0];
        assert_eq!(world.face(ring).loops().count(), 2, "a ring band");
        let top = facing(&world, body, Vec3::Z);
        let result = moved(&mut world, body, &[top], 5.0).expect("the ring is built again");
        let volume = volume_of_one(&mut world, &result);
        let c = 2.0 * (10.0 - 3.0 * PI) / (12.0 - 3.0 * PI);
        let by_hand = PI * 100.0 * 25.0 - 2.0 * PI * (10.0 - c) * (1.0 - PI / 4.0) * 4.0;
        assert!((volume - by_hand).abs() < 1e-6, "{volume} against {by_hand}");

        let mut general = World::new();
        let sharp = column(&mut general, 1, 0.0, 0.0, 10.0, 0.0, 25.0);
        let rim = top_rim(&general, sharp);
        blended(&mut general, sharp, &[rim], BlendSection::circular(Law::Constant(2.0)));
        let expected = general.body(sharp).mass_properties(1e-9).expect("converges").volume;
        assert!((volume - expected).abs() < 1e-6, "{volume} against {expected}");
    }

    #[test]
    fn a_conic_round_follows_a_moved_face_with_its_section() {
        // The vertical edge of the block rounded with a conic of radius 5 and rho 0.3, the side y = 40 moved out by 1:
        // the conic is built again on the edge at (40, 41) with its section. The same as the sharp block with the side
        // moved and then rounded.
        let section = || BlendSection::conic(Law::Constant(5.0), Law::Constant(0.3));
        let mut world = World::new();
        let body = block(&mut world, 1, Vec3::ZERO, Vec3::new(40.0, 40.0, 20.0));
        let vertical = edge(&world, body, Vec3::new(40.0, 40.0, 0.0), Vec3::new(40.0, 40.0, 20.0));
        let conic = blended(&mut world, body, &[vertical], section())[0];
        let side = facing(&world, body, Vec3::Y);
        let result = moved(&mut world, body, &[side], 1.0).expect("the conic is built again");
        let volume = volume_of_one(&mut world, &result);
        let again = world
            .body(result[0])
            .faces()
            .find(|f| f.name() == world.face(conic).name())
            .expect("the conic, by its name");
        assert_eq!(again.blend().map(either_way), world.face(conic).blend().map(either_way));

        let mut general = World::new();
        let sharp = block(&mut general, 1, Vec3::ZERO, Vec3::new(40.0, 41.0, 20.0));
        let vertical = edge(&general, sharp, Vec3::new(40.0, 41.0, 0.0), Vec3::new(40.0, 41.0, 20.0));
        blended(&mut general, sharp, &[vertical], section());
        let expected = general.body(sharp).mass_properties(1e-9).expect("converges").volume;
        assert!((volume - expected).abs() < 1e-6, "{volume} against {expected}");
    }

    /// The courses of a round of the vertical edge of a block at (x, y) from z = 0 to z = 20: the radius 2 at the
    /// bottom, 4 at the middle, 3 at the top, smooth between them.
    fn varying(world: &World, body: BodyId, (x, y): (f64, f64)) -> (EdgeId, SectionCourses) {
        let vertical = edge(world, body, Vec3::new(x, y, 0.0), Vec3::new(x, y, 20.0));
        let at = |z: f64| {
            world
                .edge(vertical)
                .vertices()
                .find(|v| v.point().coincides(Vec3::new(x, y, z), 1e-9))
                .expect("an end of the edge")
                .id()
        };
        let control = |place, value| crate::Control { place, value };
        let courses = SectionCourses {
            size: vec![
                control(crate::ControlPlace::Vertex(at(0.0)), 2.0),
                control(
                    crate::ControlPlace::Along {
                        path: vec![vertical],
                        from: Some(at(0.0)),
                        fraction: 0.5,
                    },
                    4.0,
                ),
                control(crate::ControlPlace::Vertex(at(20.0)), 3.0),
            ],
            rho: Vec::new(),
            transition: crate::Transition::Smooth,
        };
        (vertical, courses)
    }

    #[test]
    fn a_round_with_a_course_follows_a_moved_face_at_the_same_shares_of_its_run() {
        // The vertical edge at (40, 40) rounded from 2 at the bottom to 4 at the middle and 3 at the top, which splits
        // the round in two faces at the middle; the side y = 40 moved out by 1. The two faces are one band, the sharp
        // edge under them one edge, and the round is built again on the edge at (40, 41) with the same course: the same
        // as the sharp block with the side moved and then rounded. Each face keeps its name, the lower one and the
        // upper one, by its part of the run.
        let section = || BlendSection::circular(Law::Constant(4.0));
        let mut world = World::new();
        let body = block(&mut world, 1, Vec3::ZERO, Vec3::new(40.0, 40.0, 20.0));
        let (vertical, courses) = varying(&world, body, (40.0, 40.0));
        let faces = blended_with(&mut world, body, &[vertical], section(), &courses);
        assert_eq!(faces.len(), 2, "the round is split at the middle control");
        let recorded = |world: &World, face: FaceId| -> Vec<(f64, f64)> {
            let Some(BlendKind::Section(section, _)) = world.face(face).blend() else {
                panic!("a round");
            };
            let [Some(size), None] = section.laws() else {
                panic!("a circle");
            };
            let (course, ..) = size.of_run().expect("the course of its run");
            course.samples().iter().map(|s| (s.at, s.value)).collect()
        };
        assert_eq!(recorded(&world, faces[0]), vec![(0.0, 2.0), (0.5, 4.0), (1.0, 3.0)]);
        // A name of its own for each face, as the namer of a feature tells them apart.
        let lower = |world: &World, face: FaceId| world.face(face).space_box().max.z < 10.0 + 1e-9;
        let rank = |world: &World, face: FaceId| named(Token::Fillet, if lower(world, face) { 11 } else { 12 });
        for &face in &faces {
            let name = rank(&world, face);
            world.face_mut(face).set_name(name);
        }
        let side = facing(&world, body, Vec3::Y);
        let result = moved(&mut world, body, &[side], 1.0).expect("the round is built again");
        let volume = volume_of_one(&mut world, &result);
        let again: Vec<FaceId> = world
            .body(result[0])
            .faces()
            .filter(|f| f.blend().is_some())
            .map(|f| f.id())
            .collect();
        assert_eq!(again.len(), 2);
        for &face in &again {
            assert_eq!(*world.face(face).name(), rank(&world, face));
        }
        // The new faces record the course of the new run, which may read from the other end: the same places.
        let given = [(0.0, 2.0), (0.5, 4.0), (1.0, 3.0)];
        for face in again {
            let mut course = recorded(&world, face);
            if course[0].1 != given[0].1 {
                course = course
                    .into_iter()
                    .rev()
                    .map(|(share, value)| (1.0 - share, value))
                    .collect();
            }
            assert_eq!(course.len(), given.len());
            for ((share, value), (place, expected)) in course.into_iter().zip(given) {
                assert!((share - place).abs() < 1e-12 && value == expected, "{share} {value}");
            }
        }

        let mut general = World::new();
        let sharp = block(&mut general, 1, Vec3::ZERO, Vec3::new(40.0, 41.0, 20.0));
        let (vertical, courses) = varying(&general, sharp, (40.0, 41.0));
        blended_with(&mut general, sharp, &[vertical], section(), &courses);
        let expected = general.body(sharp).mass_properties(1e-9).expect("converges").volume;
        assert!((volume - expected).abs() < 1e-6, "{volume} against {expected}");
    }

    /// The block 40 × `depth` × 20 from y = 40 − `depth` with a groove across its top from x = 15 to 25, which splits
    /// the top into two pieces of one name, each with an edge to the front; the front edge of the first piece rounded
    /// by 2. The body and the round.
    fn grooved_block_with_one_rim_rounded(world: &mut World, depth: f64) -> (BodyId, FaceId) {
        let front = 40.0 - depth;
        let body = block(world, 1, Vec3::new(0.0, front, 0.0), Vec3::new(40.0, 40.0, 20.0));
        let groove = block(
            world,
            2,
            Vec3::new(15.0, front - 1.0, 15.0),
            Vec3::new(25.0, 41.0, 21.0),
        );
        world.boolean(body, &[groove], BoolOp::Subtract).expect("the groove");
        let rim = edge(world, body, Vec3::new(0.0, front, 20.0), Vec3::new(15.0, front, 20.0));
        let round = blended(world, body, &[rim], BlendSection::circular(Law::Constant(2.0)))[0];
        (body, round)
    }

    #[test]
    fn a_round_on_one_of_two_edges_between_its_supports_is_told_by_the_faces_at_its_ends() {
        // The top and the front share two edges, one on each side of the groove, and the round lies on the first: by
        // the names of its supports its path is one of two. The first runs from the side x = 0 to a wall of the
        // groove, the second from the other wall to the side x = 40: the faces at its ends tell the path. The front
        // moved out by 1 is the block one deeper with the same edge rounded.
        let mut world = World::new();
        let (body, round) = grooved_block_with_one_rim_rounded(&mut world, 40.0);
        assert!(
            unblend(&mut world.clone(), &[round]).is_ok(),
            "the round itself can be taken out"
        );
        let front = facing(&world, body, -Vec3::Y);
        let made = moved(&mut world, body, &[front], 1.0).expect("the round is found again");
        let got = volume_of_one(&mut world, &made);
        let counts = |world: &World, body: BodyId| {
            let solid = world.body(body);
            (solid.faces().count(), solid.edges().count(), solid.vertices().count())
        };
        let mut anew = World::new();
        let (general, _) = grooved_block_with_one_rim_rounded(&mut anew, 41.0);
        assert_eq!(counts(&world, made[0]), counts(&anew, general));
        let expected = volume_of_one(&mut anew, &[general]);
        assert!((got - expected).abs() < 1e-6, "{got} against {expected}");
        // One round, on the first piece, as before: the second edge stays sharp.
        let rounds: Vec<Vec3> = world
            .body(made[0])
            .faces()
            .filter(|f| f.blend().is_some())
            .map(|f| f.point(f.inner_point()))
            .collect();
        assert_eq!(rounds.len(), 1);
        assert!(rounds[0].x < 15.0 && rounds[0].y < 0.0, "{rounds:?}");
    }

    #[test]
    fn a_round_on_one_of_two_edges_between_the_same_faces_at_both_ends_is_in_the_way() {
        // The same block with the two sides and the two walls of the groove under one name: both edges between the
        // top and the front run from a face of that name to a face of that name, and nothing tells the round on one
        // of them from the other in the result.
        let mut world = World::new();
        let (body, round) = grooved_block_with_one_rim_rounded(&mut world, 40.0);
        let one_name = world.face(facing(&world, body, Vec3::X)).name().clone();
        for normal in [-Vec3::X, Vec3::X] {
            let beside: Vec<FaceId> = world
                .body(body)
                .faces()
                .filter(|f| f.blend().is_none() && f.normal(f.inner_point()).coincides(normal, 1e-9))
                .map(|f| f.id())
                .collect();
            assert_eq!(beside.len(), 2, "a side and a wall of the groove");
            for face in beside {
                world.face_mut(face).set_name(one_name.clone());
            }
        }
        let front = facing(&world, body, -Vec3::Y);
        assert_eq!(
            moved(&mut world, body, &[front], 1.0),
            Err(LocalOperationError::Rebuild(RebuildError::InTheWay(round)))
        );
    }

    #[test]
    fn bands_between_the_same_faces_are_alike_whichever_way_their_edges_read_them() {
        // Both front edges of the grooved top chamfered by 1 on the top and 2 on the front: two bands of one blend,
        // under every edge between the top and the front, each standing for itself or the lowest for both. Read
        // against its edge, a band has its supports exchanged and its offsets with them, and is the same blend still;
        // with the supports exchanged and the offsets kept it is another chamfer, and neither is of all the edges.
        let mut world = World::new();
        let body = block(&mut world, 1, Vec3::ZERO, Vec3::new(40.0, 40.0, 20.0));
        let groove = block(&mut world, 2, Vec3::new(15.0, -1.0, 15.0), Vec3::new(25.0, 41.0, 21.0));
        world.boolean(body, &[groove], BoolOp::Subtract).expect("the groove");
        let rims = [
            edge(&world, body, Vec3::new(0.0, 0.0, 20.0), Vec3::new(15.0, 0.0, 20.0)),
            edge(&world, body, Vec3::new(25.0, 0.0, 20.0), Vec3::new(40.0, 0.0, 20.0)),
        ];
        let chamfer = BlendSection::Chamfer(Law::Constant(1.0), Law::Constant(2.0));
        let faces = blended(&mut world, body, &rims, chamfer);
        assert_eq!(faces.len(), 2);
        let unblended = unblend(&mut world, &faces).expect("both taken out");
        let [first, second] = &unblended.spines[..] else {
            panic!("two bands: {:?}", unblended.spines);
        };
        let lowest = first.round.min(second.round);
        let both = BTreeMap::from([(first.round, lowest), (second.round, lowest)]);
        assert_eq!(leads(&world, body, &unblended.spines), both);
        let against = Spine {
            supports: [second.supports[1], second.supports[0]],
            section: BlendSection::swapped(&second.section),
            ..second.clone()
        };
        assert_eq!(leads(&world, body, &[first.clone(), against.clone()]), both);
        let another = Spine {
            section: second.section.clone(),
            ..against
        };
        assert_eq!(leads(&world, body, &[first.clone(), another]), BTreeMap::new());
    }

    #[test]
    fn the_uniform_offset_of_a_rounded_solid_is_the_general_case_with_the_radius_grown() {
        // The offset of every face of the rounded block by 1, as Hollow offsets its walls: the round of 5 becomes the
        // round of 6 between the offset sides. The general case: the round taken out, the sharp block offset, and the
        // round of 6 built on the edge between its supports.
        let mut world = World::new();
        let (body, _, _) = rounded_block(&mut world);
        let special = world
            .offset_solid(body, |_| FaceImage::offset(1.0), keep)
            .expect("the offset");
        let volume = volume_of_one(&mut world, &special);
        assert!(
            (volume - block_less_round(42.0, 42.0, 22.0, 6.0)).abs() < 1e-6,
            "{volume}"
        );

        let rounds = taken_out(&world, body, &|_| true, Touched::Standing);
        let mut work = world.clone();
        let unblended = unblend(&mut work, &rounds).expect("the round is taken out");
        let sharp = solid_offset::offset_solid(&mut work, body, |_| FaceImage::offset(1.0), keep).expect("the offset");
        let spines: Vec<Spine> = unblended
            .spines
            .iter()
            .map(|spine| {
                let names = spine
                    .supports
                    .map(|s| Descent::of(&world, body, s, |f| world.face(f).name().clone()));
                let edges = edges_between(&work, sharp[0], [&names[0], &names[1]]);
                let named = |n: &Descent| {
                    work.edge(edges[0])
                        .faces()
                        .find(|f| n.held_by(f.name()))
                        .expect("a support")
                        .id()
                };
                Spine {
                    supports: [named(&names[0]), named(&names[1])],
                    section: Arc::new(BlendSection::circular(Law::Constant(6.0))),
                    edges,
                    ..spine.clone()
                }
            })
            .collect();
        blend_again(&mut work, sharp[0], &spines, &JointNames::default(), &BTreeSet::new()).expect("the round of 6");
        let general = work.body(sharp[0]).mass_properties(1e-9).expect("converges").volume;
        assert!((volume - general).abs() < 1e-6, "{volume} against {general}");
        assert_eq!(blend_names(&world, special[0]), blend_names(&work, sharp[0]));
    }

    #[test]
    fn a_rounded_floor_rising_through_the_rim_leaves_only_the_exposed_sections() {
        // A 10 by 10 pocket in a block 20 by 20 by 10, made with a rounded cutter.
        // The cross section at height z above its floor is a square of side 6 expanded by
        // a disc of radius sqrt(4 - (2 - z)^2) to z = 2 and of radius 2 above that.
        let mut world = World::new();
        let body = block(&mut world, 1, Vec3::ZERO, Vec3::new(20.0, 20.0, 10.0));
        let tool = block(&mut world, 2, Vec3::new(5.0, 5.0, 2.0), Vec3::new(15.0, 15.0, 12.0));
        let edges: Vec<_> = world
            .body(tool)
            .edges()
            .filter(|e| e.vertices().any(|v| v.point().z == 2.0))
            .map(|e| e.id())
            .collect();
        blended(&mut world, tool, &edges, BlendSection::circular(Law::Constant(2.0)));
        world.boolean(body, &[tool], BoolOp::Subtract).expect("a pocket");
        let floor = world
            .body(body)
            .faces()
            .find(|f| f.edges().flat_map(|e| e.vertices()).all(|v| v.point().z == 2.0))
            .expect("the bottom")
            .id();
        let original = blend_names(&world, body);
        for depth in [5.0_f64, 2.0, 1.5] {
            let image = FaceImage::offset(8.0 - depth);
            let result = cavity::edited(&mut world, floor, &image, &keep).expect("the rim trims the round");
            let volume = volume_of_one(&mut world, &[result]);
            let x = (2.0 - depth).max(0.0);
            let extra = (depth - 2.0).max(0.0);
            let radius_integral =
                PI - x * pm_numerics::sqrt(4.0 - x * x) / 2.0 - 2.0 * pm_numerics::asin(x / 2.0) + 2.0 * extra;
            let squared_integral = 16.0 / 3.0 - 4.0 * x + x * x * x / 3.0 + 4.0 * extra;
            let expected = 4000.0 - 36.0 * depth - 24.0 * radius_integral - PI * squared_integral;
            assert!((volume - expected).abs() < 1e-6, "{depth}: {volume} against {expected}");
            let blends = blend_names(&world, result);
            assert_eq!(blends.len(), if depth > 2.0 { 12 } else { 8 });
            assert!(blends.iter().all(|record| original.contains(record)));
            if depth > 2.0 {
                let ordinary = moved(&mut world, body, &[floor], 8.0 - depth).expect("the rounds fit");
                assert!((volume_of_one(&mut world, &ordinary) - volume).abs() < 1e-6);
                assert_eq!(blend_names(&world, ordinary[0]), blends);
            }
        }
    }

    #[test]
    fn a_step_at_a_cap_keeps_the_end_of_the_round_only_where_it_stands() {
        let mut world = World::new();
        let (body, round, _) = rounded_block(&mut world);
        let top = facing(&world, body, Vec3::Z);
        let edge = world
            .face(round)
            .edges()
            .find(|e| e.faces().any(|f| f.id() == top))
            .expect("the cap");
        let step = keep(SkinCell::Step(edge.id(), edge.name()));
        for (distance, stands) in [(1.0, true), (-1.0, false)] {
            let image = |id| {
                if id == top {
                    FaceImage::offset(distance).on_steps()
                } else {
                    FaceImage::identity()
                }
            };
            let left = blends_left(&world, body, &[], &image, &keep);
            assert_eq!(left.met.is_empty(), stands);
            assert_eq!(
                left.beside[world.face(round).name()].iter().any(|d| d.name == step),
                stands
            );
            assert_ne!(
                left.beside[world.face(round).name()]
                    .iter()
                    .any(|d| &d.name == world.face(top).name()),
                stands
            );
        }
    }

    #[test]
    fn a_band_touching_a_round_at_one_vertex_can_raise_a_step_that_merges_with_the_wall() {
        let mut world = World::new();
        let (body, round, side) = rounded_block(&mut world);
        let top = facing(&world, body, Vec3::Z);
        let rim = edge(&world, body, Vec3::new(0.0, 40.0, 20.0), Vec3::new(35.0, 40.0, 20.0));
        let band = world.split_band(&[top], &[rim], false, 1.0).expect("a straight strip");
        let [strip] = band.faces[..] else { panic!("one strip") };
        let touches = |l: LaneRef<'_>| l.face().id() == strip;
        assert!(meets(world.face(round), touches));
        assert!(!world.face(round).edges().flat_map(|e| e.lanes()).any(touches));
        for (height, fixed) in [(1.0, true), (-1.0, false)] {
            let image = |id| {
                if id == strip {
                    FaceImage::offset(height).on_steps()
                } else {
                    FaceImage::identity()
                }
            };
            let left = blends_left(&world, body, &[], &image, &keep);
            assert_eq!(left.met.is_empty(), fixed);
            if fixed {
                let result = world.offset_solid(body, image, keep).expect("raise the strip");
                let wall = world.face(side).name();
                assert!(
                    world
                        .body(result[0])
                        .faces()
                        .any(|f| f.name() != wall && f.name().holds(wall))
                );
                assert!(left.hold(&world, &result) && left.read(&world, &result));
            }
        }
    }

    #[test]
    fn a_round_of_the_inset_tracks_its_renamed_supports_and_its_new_radius() {
        let mut world = World::new();
        let (body, _, _) = rounded_block(&mut world);
        let bottom = facing(&world, body, -Vec3::Z);
        let inset = world
            .offset_solid(
                body,
                |f| FaceImage::offset(if f == bottom { 0.0 } else { -1.0 }),
                |cell| match cell {
                    SkinCell::Face(_, source) => {
                        Name::created(named(Token::Hollow, 1), Token::Offset, vec![source.clone()])
                    }
                    other => keep(other),
                },
            )
            .expect("the inset")[0];
        let side = facing(&world, inset, Vec3::Y);
        let rounds = taken_out(&world, inset, &|f| f == side, Touched::Standing);
        let [round] = rounds[..] else { panic!("one round") };
        let Some(BlendKind::Section(section, Some(edge))) = world.face(round).blend() else {
            panic!("a round with its two supports");
        };
        assert_eq!(section.ball_radius(), Some(&Law::Constant(4.0)));
        for lane in world.face(round).lanes() {
            if let Some(side) = lane.blend_side() {
                assert_eq!(edge.face(side), lane.partner().expect("a support").face().name());
            }
        }
        let result = moved(&mut world, inset, &[side], 1.0).expect("the round follows the wall");
        assert!((volume_of_one(&mut world, &result) - block_less_round(38.0, 39.0, 19.0, 4.0)).abs() < 1e-6);
        assert_eq!(blend_names(&world, result[0]), blend_names(&world, inset));
    }

    #[test]
    fn a_step_in_place_of_a_contact_ends_the_round_record() {
        let mut world = World::new();
        let (body, _, side) = rounded_block(&mut world);
        let inset = world
            .offset_solid(body, |f| FaceImage::offset(if f == side { 0.0 } else { -1.0 }), keep)
            .expect("the inset with a step")[0];
        assert_eq!(world.body(inset).faces().count(), 8);
        assert!(blend_names(&world, inset).is_empty());
        assert!(
            world
                .body(inset)
                .faces()
                .flat_map(|f| f.lanes())
                .all(|l| l.blend_side().is_none())
        );
    }

    /// The block 40 × 40 × 20 with the three edges at its corner (40, 40, 20) rounded by 5, which meet in a corner
    /// face; with that face.
    fn cornered_block(world: &mut World) -> (BodyId, FaceId) {
        let body = block(world, 1, Vec3::ZERO, Vec3::new(40.0, 40.0, 20.0));
        let corner = Vec3::new(40.0, 40.0, 20.0);
        let edges = [
            Vec3::new(0.0, 40.0, 20.0),
            Vec3::new(40.0, 0.0, 20.0),
            Vec3::new(40.0, 40.0, 0.0),
        ]
        .map(|other| edge(world, body, corner, other));
        blended(world, body, &edges, BlendSection::circular(Law::Constant(5.0)));
        let face = world
            .body(body)
            .faces()
            .find(|f| f.blend() == Some(&BlendKind::Corner))
            .expect("the corner face")
            .id();
        (body, face)
    }

    #[test]
    fn rounds_that_meet_in_a_corner_face_are_built_again_with_it_at_the_point_of_their_supports() {
        // The side y = 40 of the block with the rounded corner moved out by 1: the three rounds and the corner face
        // are taken out, the sharp corner comes back at the point of the top and the two sides, (40, 41, 20), and
        // the blend makes the corner again, under its name. The same as the sharp block with the side moved and then
        // rounded at the same three edges.
        let mut world = World::new();
        let (body, corner) = cornered_block(&mut world);
        let faces = world.body(body).faces().count();
        let side = facing(&world, body, Vec3::Y);
        let result = moved(&mut world, body, &[side], 1.0).expect("the corner is built again");
        let volume = volume_of_one(&mut world, &result);
        let made = world.body(result[0]);
        assert_eq!(
            made.faces().count(),
            faces,
            "the rounds and the corner again, no step face"
        );
        let again = made
            .faces()
            .find(|f| f.name() == world.face(corner).name())
            .expect("the corner, by its name");
        assert_eq!(again.blend(), Some(&BlendKind::Corner));

        let mut general = World::new();
        let sharp = block(&mut general, 1, Vec3::ZERO, Vec3::new(40.0, 41.0, 20.0));
        let at = Vec3::new(40.0, 41.0, 20.0);
        let edges = [
            Vec3::new(0.0, 41.0, 20.0),
            Vec3::new(40.0, 0.0, 20.0),
            Vec3::new(40.0, 41.0, 0.0),
        ]
        .map(|other| edge(&general, sharp, at, other));
        blended(&mut general, sharp, &edges, BlendSection::circular(Law::Constant(5.0)));
        let expected = general.body(sharp).mass_properties(1e-9).expect("converges").volume;
        assert!((volume - expected).abs() < 1e-6, "{volume} against {expected}");
    }

    /// The volume of the block `a` × `b` × `c` with every edge rounded by `r`: the box of the centres of the balls
    /// grown by r, its slabs on the faces, quarter cylinders along the edges and eighth balls at the corners.
    fn rounded_box(a: f64, b: f64, c: f64, r: f64) -> f64 {
        let [x, y, z] = [a, b, c].map(|l| l - 2.0 * r);
        x * y * z + 2.0 * r * (x * y + y * z + z * x) + PI * r * r * (x + y + z) + 4.0 / 3.0 * PI * r * r * r
    }

    #[test]
    fn a_block_rounded_on_every_edge_follows_its_moved_top_with_every_corner() {
        // The block 40 × 40 × 20 with all twelve edges rounded by 2, its top moved out by 3: the four top rounds are
        // taken out (rule 1), and over the corners every round and corner face (rule 3). The block 40 × 40 × 23
        // rounded on every edge, with 26 faces as before and every corner by its name.
        let mut world = World::new();
        let body = block(&mut world, 1, Vec3::ZERO, Vec3::new(40.0, 40.0, 20.0));
        let edges: Vec<EdgeId> = world.body(body).edges().map(|e| e.id()).collect();
        blended(&mut world, body, &edges, BlendSection::circular(Law::Constant(2.0)));
        let corners: Vec<Name> = world
            .body(body)
            .faces()
            .filter(|f| f.blend() == Some(&BlendKind::Corner))
            .map(|f| f.name().clone())
            .collect();
        assert_eq!((world.body(body).faces().count(), corners.len()), (26, 8));
        let top = facing(&world, body, Vec3::Z);
        let result = moved(&mut world, body, &[top], 3.0).expect("every round and corner is built again");
        let volume = volume_of_one(&mut world, &result);
        let expected = rounded_box(40.0, 40.0, 23.0, 2.0);
        assert!((volume - expected).abs() < 1e-6, "{volume} against {expected}");
        let made = world.body(result[0]);
        assert_eq!(made.faces().count(), 26);
        for name in &corners {
            let again = made.faces().find(|f| f.name() == name).expect("a corner, by its name");
            assert_eq!(again.blend(), Some(&BlendKind::Corner));
        }
    }

    #[test]
    fn a_chamfer_built_again_keeps_its_two_offsets_where_its_contact_moves_over_a_smooth_edge() {
        // A block of 40 × 40 whose side x = 0 goes on in a round of 2 below, with a chamfer of 0.5 and 0.3 above. The top
        // comes down until 0.3 of the side is left, then 0.1: the chamfer stands on the round with the offsets it had.
        // Seen along y, its centre lies `down` below the top and `across` inside the round about (2, 2).
        const BELOW: f64 = 2.0;
        let expected = |side: f64, down: f64, across: f64| {
            let (inner, drop) = (BELOW - across, down - side);
            let from_axis = sqrt(inner * inner - drop * drop);
            let top = BELOW - from_axis;
            let share = BELOW / inner;
            let (x, z) = (BELOW - from_axis * share, -side - drop * share);
            // The triangles (0, 0), (0, −side), (x, z) and (0, 0), (x, z), (top, 0) from the corner, and the segment
            // between the round and the chord.
            let corner = (side * x - z * top) / 2.0;
            let turned = asin(drop / inner);
            let segment = BELOW * BELOW * (turned - sin(turned)) / 2.0;
            40.0 * (40.0 * (side + BELOW) - (1.0 - PI / 4.0) * BELOW * BELOW - corner - segment)
        };
        for side in [0.3, 0.1] {
            let mut world = World::new();
            let body = block(&mut world, 1, Vec3::ZERO, Vec3::new(40.0, 40.0, 20.0));
            let lower = edge(&world, body, Vec3::ZERO, Vec3::new(0.0, 40.0, 0.0));
            blended(&mut world, body, &[lower], BlendSection::circular(Law::Constant(BELOW)));
            name_all(&mut world);
            let upper = edge(&world, body, Vec3::new(0.0, 0.0, 20.0), Vec3::new(0.0, 40.0, 20.0));
            blended(
                &mut world,
                body,
                &[upper],
                BlendSection::Chamfer(Law::Constant(0.5), Law::Constant(0.3)),
            );
            name_all(&mut world);
            let top = facing(&world, body, Vec3::Z);
            let result = moved(&mut world, body, &[top], side + BELOW - 20.0).expect("the chamfer is built again");
            let volume = volume_of_one(&mut world, &result);
            // The direction of the edge decides which of the two offsets is that from the top.
            let expected = [expected(side, 0.5, 0.3), expected(side, 0.3, 0.5)];
            assert!(
                expected.iter().any(|v| (volume - v).abs() < 1e-6),
                "{side}: {volume} against {expected:?}"
            );
        }
    }

    #[test]
    fn a_new_call_takes_the_number_after_the_highest_and_a_call_made_again_keeps_its_own() {
        let mut world = World::new();
        let body = block(&mut world, 1, Vec3::ZERO, Vec3::new(40.0, 40.0, 20.0));
        let mut number = |(x, y): (f64, f64), call: u32| {
            let spec = BlendChainSpec {
                edges: vec![edge(&world, body, Vec3::new(x, y, 0.0), Vec3::new(x, y, 20.0))],
                section: Arc::new(BlendSection::circular(Law::Constant(3.0))),
                skip_unblendable: false,
                courses: SectionCourses::default(),
            };
            let options = BlendOptions {
                call,
                ..BlendOptions::default()
            };
            name_all(&mut world);
            let name = |w: &World, cell: BlendCell| match cell {
                BlendCell::Blend(e) => Some(Name::created(
                    named(Token::Fillet, 1),
                    Token::Blend,
                    vec![w.edge_name(e)?],
                )),
                BlendCell::Corner(_) | BlendCell::End(..) => None,
            };
            let built = world.blend(body, &[spec], options, name).expect("a round").faces;
            let call = world.face(built[0]).blend().and_then(|blend| blend.call());
            call.expect("the call of a new round").number
        };
        assert_eq!(number((0.0, 0.0), 0), 1);
        assert_eq!(number((40.0, 0.0), 5), 5);
        assert_eq!(number((0.0, 40.0), 3), 3);
        assert_eq!(number((40.0, 40.0), 0), 6);
    }

    #[test]
    fn a_blend_built_again_records_the_call_that_built_it() {
        // Three calls on a block of 40 × 40 × 20: a round of the upright edge, chamfers with mitres and with another
        // policy of overflows on the other side, and a round again. Each blend of the result records what it recorded.
        use crate::blend::{CornerStyle, OverflowPolicy, Propagation};
        let mut world = World::new();
        let body = block(&mut world, 1, Vec3::ZERO, Vec3::new(40.0, 40.0, 20.0));
        let upright = |world: &World, x: f64, y: f64| edge(world, body, Vec3::new(x, y, 0.0), Vec3::new(x, y, 20.0));
        let round = || BlendSection::circular(Law::Constant(3.0));
        let first = upright(&world, 40.0, 40.0);
        blended(&mut world, body, &[first], round());
        let at = Vec3::new(0.0, 0.0, 20.0);
        let corner = [Vec3::ZERO, Vec3::new(40.0, 0.0, 20.0), Vec3::new(0.0, 40.0, 20.0)];
        let options = BlendOptions {
            propagation: Propagation::None,
            corner: Some(CornerStyle::Mitre),
            overflow: OverflowPolicy {
                keep: true,
                ..OverflowPolicy::BOTH
            },
            ..BlendOptions::default()
        };
        let spec = BlendChainSpec {
            edges: corner.map(|other| edge(&world, body, at, other)).to_vec(),
            section: Arc::new(BlendSection::Chamfer(Law::Constant(2.0), Law::Constant(2.0))),
            skip_unblendable: false,
            courses: SectionCourses::default(),
        };
        name_all(&mut world);
        let name = |w: &World, cell: BlendCell| match cell {
            BlendCell::Blend(e) => Some(Name::created(
                named(Token::Chamfer, 1),
                Token::Blend,
                vec![w.edge_name(e)?],
            )),
            BlendCell::Corner(_) | BlendCell::End(..) => None,
        };
        world.blend(body, &[spec], options, name).expect("three mitres");
        name_all(&mut world);
        // The chamfer of the lid has cut its end back by 2.
        let last = edge(&world, body, Vec3::new(40.0, 0.0, 0.0), Vec3::new(40.0, 0.0, 18.0));
        blended(&mut world, body, &[last], round());
        let calls = |world: &World, body: BodyId| {
            let faces = world.body(body).faces();
            let mut calls: Vec<(Name, BlendCall)> = faces
                .filter_map(|f| Some((f.name().clone(), f.blend()?.call()?)))
                .collect();
            calls.sort();
            calls
        };
        let given = calls(&world, body);
        let mut numbers: Vec<u32> = given.iter().map(|(_, call)| call.number).collect();
        numbers.sort_unstable();
        assert_eq!(numbers, [1, 2, 2, 2, 3]);
        let mitred = given
            .iter()
            .filter(|(_, call)| call.corner == Some(CornerStyle::Mitre) && call.overflow.keep);
        assert_eq!(mitred.count(), 3);
        let top = facing(&world, body, Vec3::Z);
        let result = moved(&mut world, body, &[top], 1.0).expect("every blend is built again");
        assert_eq!(calls(&world, result[0]), given);
    }

    #[test]
    fn three_chamfers_that_meet_in_a_flat_corner_are_built_again_with_it() {
        // The three edges at the corner (40, 40, 20) of the block 40 × 40 × 20 chamfered by 2 × 2, which meet in the
        // flat corner, the triangle of the three points 2 from the corner on its edges. The top moved out by 3: the
        // block 40 × 40 × 23 less the three prisms of the chamfers and the corner, as the block of that height
        // chamfered at the same three edges.
        let mut world = World::new();
        let body = block(&mut world, 1, Vec3::ZERO, Vec3::new(40.0, 40.0, 20.0));
        let at = Vec3::new(40.0, 40.0, 20.0);
        let edges = [
            Vec3::new(0.0, 40.0, 20.0),
            Vec3::new(40.0, 0.0, 20.0),
            Vec3::new(40.0, 40.0, 0.0),
        ]
        .map(|other| edge(&world, body, at, other));
        let section = || BlendSection::Chamfer(Law::Constant(2.0), Law::Constant(2.0));
        blended(&mut world, body, &edges, section());
        let corner = world
            .body(body)
            .faces()
            .find(|f| f.blend() == Some(&BlendKind::Corner))
            .expect("the flat corner")
            .id();
        let top = facing(&world, body, Vec3::Z);
        let result = moved(&mut world, body, &[top], 3.0).expect("the chamfers and the corner are built again");
        let volume = volume_of_one(&mut world, &result);
        let again = world
            .body(result[0])
            .faces()
            .find(|f| f.name() == world.face(corner).name())
            .expect("the corner, by its name");
        assert_eq!(again.blend(), Some(&BlendKind::Corner));

        let mut general = World::new();
        let sharp = block(&mut general, 1, Vec3::ZERO, Vec3::new(40.0, 40.0, 23.0));
        let at = Vec3::new(40.0, 40.0, 23.0);
        let edges = [
            Vec3::new(0.0, 40.0, 23.0),
            Vec3::new(40.0, 0.0, 23.0),
            Vec3::new(40.0, 40.0, 0.0),
        ]
        .map(|other| edge(&general, sharp, at, other));
        blended(&mut general, sharp, &edges, section());
        let expected = general.body(sharp).mass_properties(1e-9).expect("converges").volume;
        assert!((volume - expected).abs() < 1e-6, "{volume} against {expected}");
    }

    #[test]
    fn a_round_with_end_faces_follows_its_moved_top_and_ends_again_with_them() {
        // The top edge of the arc of the D-shaped prism rounded by 1: its contact curve on the top turns away from the
        // lines of the D, and the round ends at its cross sections through the vertical edges at the corners, each
        // closed by an end face. The top moved out by 1: the round and its end faces are taken out, the sharp edge
        // comes back up to the vertices at the corners, which stay, and the round is built again with its end faces
        // under their names. The D of height 11 less the spandrel turned by 2π/3 about the axis at the radius of its
        // centroid (Pappus).
        let mut world = World::new();
        let body = d_prism(&mut world);
        let arc = world
            .body(body)
            .edges()
            .find(|e| matches!(e.curve(), Curve::Circle(_)) && (e.curve().eval(e.t0()).z - 10.0).abs() < 1e-9)
            .map(|e| e.id())
            .expect("the top edge of the arc");
        blended(&mut world, body, &[arc], BlendSection::circular(Law::Constant(1.0)));
        let ends: Vec<Name> = world
            .body(body)
            .faces()
            .filter(|f| f.blend() == Some(&BlendKind::End))
            .map(|f| f.name().clone())
            .collect();
        assert_eq!(ends.len(), 2);
        let top = facing(&world, body, Vec3::Z);
        let result = moved(&mut world, body, &[top], 1.0).expect("the round and its end faces are built again");
        let volume = volume_of_one(&mut world, &result);
        let (s, c) = (sin(D_HALF_ANGLE) * D_RADIUS, cos(D_HALF_ANGLE) * D_RADIUS);
        let area = 2.0 * s * (c + D_RADIUS) + (D_HALF_ANGLE - sin(2.0 * D_HALF_ANGLE) / 2.0) * D_RADIUS * D_RADIUS;
        let removed = spandrel(1.0) * (D_RADIUS - 1.0 + spandrel_centroid(1.0)) * 2.0 * D_HALF_ANGLE;
        let expected = area * 11.0 - removed;
        assert!((volume - expected).abs() < 1e-6, "{volume} against {expected}");
        let made = world.body(result[0]);
        assert_eq!(made.faces().count(), 9);
        for name in &ends {
            let again = made
                .faces()
                .find(|f| f.name() == name)
                .expect("an end face, by its name");
            assert_eq!(again.blend(), Some(&BlendKind::End));
        }
    }

    /// The rim of `body` where its mantle meets the face of the normal `normal`, a ring, and the angle about the z axis
    /// of the start of its range.
    fn ring_at(world: &World, body: BodyId, normal: Vec3) -> (EdgeId, f64) {
        let face = facing(world, body, normal);
        let rim = world.face(face).edges().next().expect("the rim of the face");
        let start = rim.curve().eval(rim.t0());
        (rim.id(), pm_numerics::atan2(start.y, start.x))
    }

    /// The shares of the ring at which the course of [`around`] has its control places.
    const AROUND: [f64; 2] = [0.1, 0.35];

    /// The courses of a round around the ring `rim`: from 1 at the share 0.1 of its range to 3 at 0.35 and back over
    /// the place where its run closes, straight.
    fn around(rim: EdgeId) -> SectionCourses {
        let control = |fraction, value| crate::Control {
            place: crate::ControlPlace::Along {
                path: vec![rim],
                from: None,
                fraction,
            },
            value,
        };
        SectionCourses {
            size: vec![control(AROUND[0], 1.0), control(AROUND[1], 3.0)],
            rho: Vec::new(),
            transition: crate::Transition::Straight,
        }
    }

    /// Where the blend face `face` of a column about the z axis lies: on its rim above the height `middle` or below it,
    /// and between the two control places of [`around`] or on the rest of the run, by a point inside it at its share
    /// of the turn from the angle `starts[0]` of the top rim or `starts[1]` of the bottom one.
    fn place_of(world: &World, face: FaceId, middle: f64, starts: [f64; 2]) -> (bool, bool) {
        let f = world.face(face);
        let uv = f.inner_point();
        let p = pm_geometry::SurfaceEval::eval(f.surface(), uv.x, uv.y);
        let top = p.z > middle;
        let start = if top { starts[0] } else { starts[1] };
        let share = ((pm_numerics::atan2(p.y, p.x) - start) / (2.0 * PI)).rem_euclid(1.0);
        (top, AROUND[0] < share && share < AROUND[1])
    }

    #[test]
    fn a_round_with_a_course_around_a_rim_follows_its_moved_face_at_the_same_shares_of_its_run() {
        // The column of radius 10 from z = 0 to 20, its top rim and its bottom rim each rounded around from 1 at the
        // share 0.1 of the range of its ring to 3 at 0.35, straight, and back over the place where its run closes: two
        // faces each. The top moved out by 5, then the bottom: each band is taken out as one closed sharp edge with a
        // vertex where its run closed and built again from there at the same shares. The same body as the sharp column
        // from z = −5 to 25 rounded alike, by its volume and its centroid, which tells the places of a course apart
        // around the axis; each face keeps the name of the face at its place.
        let section = || BlendSection::circular(Law::Constant(3.0));
        let mut world = World::new();
        let body = column(&mut world, 1, 0.0, 0.0, 10.0, 0.0, 20.0);
        name_all(&mut world);
        let (top, top_start) = ring_at(&world, body, Vec3::Z);
        let mut faces = blended_with(&mut world, body, &[top], section(), &around(top));
        let (bottom, bottom_start) = ring_at(&world, body, -Vec3::Z);
        faces.extend(blended_with(&mut world, body, &[bottom], section(), &around(bottom)));
        assert_eq!(faces.len(), 4, "two faces per rim");
        let starts = [top_start, bottom_start];
        let mut names: Vec<((bool, bool), Name)> = Vec::new();
        for (k, &face) in faces.iter().enumerate() {
            let name = named(Token::Fillet, 11 + k as u32);
            world.face_mut(face).set_name(name.clone());
            names.push((place_of(&world, face, 10.0, starts), name));
        }
        let up = facing(&world, body, Vec3::Z);
        let [once] = moved(&mut world, body, &[up], 5.0).expect("the top round is built again")[..] else {
            panic!("one solid");
        };
        let down = facing(&world, once, -Vec3::Z);
        let result = moved(&mut world, once, &[down], 5.0).expect("the bottom round is built again");
        let volume = volume_of_one(&mut world, &result);
        let mass = world.body(result[0]).mass_properties(1e-9).expect("converges");
        let again: Vec<FaceId> = world
            .body(result[0])
            .faces()
            .filter(|f| f.blend().is_some())
            .map(|f| f.id())
            .collect();
        assert_eq!(again.len(), 4);
        for face in again {
            let at = place_of(&world, face, 10.0, starts);
            let (_, name) = names
                .iter()
                .find(|(place, _)| *place == at)
                .expect("an old face at that place");
            assert_eq!(world.face(face).name(), name, "{at:?}");
        }

        let mut general = World::new();
        let sharp = column(&mut general, 1, 0.0, 0.0, 10.0, -5.0, 30.0);
        name_all(&mut general);
        let (top, _) = ring_at(&general, sharp, Vec3::Z);
        blended_with(&mut general, sharp, &[top], section(), &around(top));
        let (bottom, _) = ring_at(&general, sharp, -Vec3::Z);
        blended_with(&mut general, sharp, &[bottom], section(), &around(bottom));
        let expected = general.body(sharp).mass_properties(1e-9).expect("converges");
        assert!(
            (volume - expected.volume).abs() < 1e-6,
            "{volume} against {}",
            expected.volume
        );
        let moment = (mass.centroid - expected.centroid).length() * volume;
        assert!(moment < 1e-6, "{:?} against {:?}", mass.centroid, expected.centroid);
    }

    /// The block 40 × 40 × 20 widened to `width` along x, its vertical edge at (`width`, 40) rounded by 5, and the
    /// sharp edge where that round meets the top rounded by 2, which goes on along the tangent edges of the top on both
    /// sides of it: a round that stands on the round of 5 between them and on the top and a side beside them. The
    /// body, the round of 5 and the faces of the round of 2.
    pub(crate) fn rounded_twice(world: &mut World, width: f64) -> (BodyId, FaceId, Vec<FaceId>) {
        let body = block(world, 1, Vec3::ZERO, Vec3::new(width, 40.0, 20.0));
        let vertical = edge(world, body, Vec3::new(width, 40.0, 0.0), Vec3::new(width, 40.0, 20.0));
        let lower = blended(world, body, &[vertical], BlendSection::circular(Law::Constant(5.0)))[0];
        let arc = world
            .face(lower)
            .edges()
            .find(|e| !e.is_smooth() && e.vertices().all(|v| (v.point().z - 20.0).abs() < 1e-9))
            .expect("the edge of the round on the top")
            .id();
        let name = world.face(lower).name().clone();
        let upper = blended(world, body, &[arc], BlendSection::circular(Law::Constant(2.0)));
        // The round of 2 cut the round of 5 back: a new face of its name.
        let lower = world
            .body(body)
            .faces()
            .find(|f| f.blend().is_some() && *f.name() == name)
            .expect("the round of 5, by its name")
            .id();
        (body, lower, upper)
    }

    /// The record `blend` read the way in which the face of its edge on its left has the lower name: a blend reads
    /// along its edge, which a build again may run the other way, and read the other way its section and the faces of
    /// its edge exchange their sides ([`BlendKind::swapped`]); two records of one blend are then equal.
    pub(crate) fn either_way(blend: &BlendKind) -> BlendKind {
        match blend {
            BlendKind::Section(_, Some(edge))
                if edge.face(pm_topology::BlendSide::Left) > edge.face(pm_topology::BlendSide::Right) =>
            {
                blend.swapped()
            }
            other => other.clone(),
        }
    }

    /// The names and kinds of the blend faces of `body`, ascending, each record read one way ([`either_way`]).
    pub(crate) fn blend_names(world: &World, body: BodyId) -> Vec<(Name, BlendKind)> {
        let mut names: Vec<(Name, BlendKind)> = world
            .body(body)
            .faces()
            .filter_map(|f| Some((f.name().clone(), either_way(f.blend()?))))
            .collect();
        names.sort_by(|a, b| a.0.cmp(&b.0));
        names
    }

    #[test]
    fn moving_the_top_preserves_the_vertical_round_beneath_its_rim() {
        let mut world = World::new();
        let (body, lower, mut upper) = rounded_twice(&mut world, 40.0);
        let top = facing(&world, body, Vec3::Z);
        let only_top = |f| f == top;

        let connected = taken_out(&world, body, &only_top, Touched::Standing);
        upper.sort_unstable();
        let levels = layers(&world, &connected).unwrap();
        let direct = above_stationary_supports(&world, &levels, &[top]).unwrap();
        assert!(above_stationary_supports(&world, &levels, &[top, lower]).is_none());
        assert!(above_stationary_supports(&world, &levels, &[lower]).is_none());
        assert_eq!(direct, [upper]);
        assert!(connected.contains(&lower));
        let shift = |f| {
            if only_top(f) {
                FaceImage::offset(1.0)
            } else {
                FaceImage::identity()
            }
        };
        let build = |taken: &[Vec<FaceId>]| {
            let mut work = world.clone();
            let result = without_blends(&mut work, body, taken, &shift, &keep)
                .expect("the top moves along the sides")
                .expect("the rebuilt rim has the same neighbours");
            let volume = volume_of_one(&mut work, &result);
            (volume, blend_names(&work, result[0]))
        };
        let (volume, names) = build(direct);
        let (expected, all) = build(&levels);
        assert_eq!(names, all);
        assert!((volume - expected).abs() < 1e-6);
    }

    #[test]
    fn a_round_on_a_round_is_taken_out_before_it_and_built_again_after_it() {
        // The round of 2 stands on the round of 5 at the corner (40, 40) of the block, and on the top and both sides
        // beside it; the side x = 40, a support of both, moved out by 1. Both are taken out, the upper one first, and
        // built again on the moved block, the lower one first: the same body as the sharp block with the side moved and
        // then rounded twice in that order, with every blend face under its name.
        let mut world = World::new();
        let (body, lower, upper) = rounded_twice(&mut world, 40.0);
        assert_eq!(
            upper.len(),
            3,
            "the top and a side, the round of 5, the top and the other side"
        );
        let side = facing(&world, body, Vec3::X);
        let taken = taken_out(&world, body, &|f| f == side, Touched::Standing);
        let mut expected_layers = vec![vec![lower], upper.clone()];
        expected_layers[1].sort_unstable();
        assert_eq!(layers(&world, &taken), Ok(expected_layers));
        let names = blend_names(&world, body);
        let faces = world.body(body).faces().count();
        let result = moved(&mut world, body, &[side], 1.0).expect("both rounds are built again");
        let volume = volume_of_one(&mut world, &result);
        assert_eq!(world.body(result[0]).faces().count(), faces);
        assert_eq!(blend_names(&world, result[0]), names, "every blend face under its name");

        let mut general = World::new();
        let (sharp, ..) = rounded_twice(&mut general, 41.0);
        let expected = general.body(sharp).mass_properties(1e-9).expect("converges").volume;
        assert!((volume - expected).abs() < 1e-6, "{volume} against {expected}");
    }

    #[test]
    fn blends_that_stand_on_each_other_in_a_ring_are_in_the_way() {
        // The round of 5 under the round of 2 with no side recorded on its lanes and no record of the faces of its
        // edge: what it stands on is not known, and every face around it stands for its supports, the round of 2 that
        // stands on it among them. The two stand on each other in a ring and have no layer; the side moved beside them
        // is refused.
        let mut world = World::new();
        let (body, lower, upper) = rounded_twice(&mut world, 40.0);
        let lanes: Vec<_> = world.face(lower).lanes().map(|l| l.id()).collect();
        for lane in lanes {
            world.lane_mut(lane).set_blend_side(None);
        }
        let Some(BlendKind::Section(section, Some(_))) = world.face(lower).blend().cloned() else {
            panic!("the round of 5 records the faces of its edge");
        };
        world.face_mut(lower).set_blend(Some(BlendKind::Section(section, None)));
        let side = facing(&world, body, Vec3::X);
        let taken = taken_out(&world, body, &|f| f == side, Touched::Standing);
        let lowest = *upper.iter().min().expect("the round of 2");
        assert!(lowest < lower, "the faces of the round of 2 come first");
        assert_eq!(layers(&world, &taken), Err(lowest));
        assert_eq!(
            moved(&mut world, body, &[side], 1.0),
            Err(LocalOperationError::Rebuild(RebuildError::InTheWay(lowest)))
        );
    }
}

#[cfg(test)]
mod end_tests;

#[cfg(test)]
mod chain_tests {
    use pm_analysis::prelude::*;
    use pm_face_algorithms::prelude::*;
    use pm_geometry::{BlendSection, Frame, Law, Surface};
    use pm_numerics::Vec3;
    use pm_topology::{VertexId, World};

    use super::tests::blended;
    use super::*;
    use crate::prelude::*;

    /// The ball and the column of [`crate::blend_tests::ball_and_column_from`] with the top of the column at y = `top`,
    /// its two concave edges where the side and the top enter the ball rounded by 6, which meet in a mitre at each end
    /// of the rim of the top, and one of those mitres rounded by 10, which goes on over the side, the rim and the side
    /// to the other mitre. The body, the faces of the rounds of 6 and those of the round of 10.
    fn rounded_foot(world: &mut World, top: f64) -> (BodyId, Vec<FaceId>, Vec<FaceId>) {
        let (body, side_ball) = crate::blend_tests::ball_and_column_from(world, top);
        let start = face_where(world, body, |f| {
            matches!(f.surface(), Surface::Plane(_)) && f.normal(f.inner_point()).y > 0.5
        });
        let ball = face_where(world, body, |f| matches!(f.surface(), Surface::Sphere(_)));
        let start_ball = world
            .body(body)
            .edges()
            .find(|e| e.faces().any(|f| f.id() == start) && e.faces().any(|f| f.id() == ball))
            .expect("the edge where the top enters the ball")
            .id();
        let lower = blended(
            world,
            body,
            &[side_ball, start_ball],
            BlendSection::circular(Law::Constant(6.0)),
        );
        let mitres: Vec<EdgeId> = world
            .body(body)
            .edges()
            .filter(|e| e.faces().all(|f| lower.contains(&f.id())) && !e.is_smooth())
            .map(|e| e.id())
            .collect();
        assert_eq!(mitres.len(), 2, "a mitre at each end of the rim");
        let upper = blended(world, body, &mitres[..1], BlendSection::circular(Law::Constant(10.0)));
        // The round of 10 cut the rounds of 6 back: new faces of their names.
        let mut lower: Vec<FaceId> = world
            .body(body)
            .faces()
            .filter(|f| f.blend().is_some() && !upper.contains(&f.id()))
            .map(|f| f.id())
            .collect();
        lower.sort_unstable();
        (body, lower, upper)
    }

    /// The face of `body` that `which` accepts.
    fn face_where(world: &World, body: BodyId, which: impl Fn(pm_topology::FaceRef<'_>) -> bool) -> FaceId {
        world.body(body).faces().find(|&f| which(f)).expect("the face").id()
    }

    /// The volume of `body`, to the target the procedural surfaces of the rounds converge to.
    fn volume(world: &World, body: BodyId) -> f64 {
        world.body(body).mass_properties(1e-6).expect("converges").volume
    }

    /// Asserts that `got`, the volume of `one` in `world`, is that of the general case, `expected`: the operation and
    /// the general case each trace the sharp edges under the rounds anew, so their boundaries agree within the linear
    /// resolution, and the volumes within the area of `one` times it.
    fn assert_same_volume(world: &World, one: BodyId, got: f64, expected: f64, what: &str) {
        let area = world.body(one).area(1e-6).expect("converges");
        assert!(
            (got - expected).abs() < area * pm_numerics::LINEAR_RESOLUTION,
            "{what}: {got} against {expected}, area {area}"
        );
    }

    #[test]
    fn a_chain_that_reads_the_same_from_both_ends_follows_its_path() {
        // The round of 10 runs from the mitre between the rounds of 6 over the side, the rim between the side and the
        // top of the column, the side again, to the other mitre: the same pairs of names read from both ends, and two
        // of its faces on each mitre and on each piece of the side where the round ran out or was split. The top of
        // the column, a support of a round of 6 and of the round of 10, moved out by 4. The rounds of 6 are layer 0,
        // the round of 10 is layer 1, taken out as one chain of five bands read from one end; in the result its edges
        // are the one path from a mitre, over the side and the rim, to the other mitre. The same body as the ball
        // and the longer column rounded in the same order, every blend face under its name.
        let mut world = World::new();
        let (body, lower, mut upper) = rounded_foot(&mut world, 0.0);
        upper.sort_unstable();
        let start = face_where(&world, body, |f| {
            matches!(f.surface(), Surface::Plane(_)) && f.normal(f.inner_point()).y > 0.5
        });
        let taken = taken_out(&world, body, &|f| f == start, Touched::Standing);
        assert_eq!(layers(&world, &taken), Ok(vec![lower, upper.clone()]));
        let mut sharp = world.clone();
        let unblended = unblend(&mut sharp, &upper).expect("the round of 10 alone");
        assert_one_path(&sharp, body, &unblended, (5, false));
        let names = super::tests::blend_names(&world, body);
        let faces = world.body(body).faces().count();
        let result = world
            .local_operation(body, &[start], |_| FaceImage::offset(4.0), super::tests::keep)
            .expect("both layers are built again");
        let [one] = result[..] else {
            panic!("one solid");
        };
        crate::boolean_tests::name_all(&mut world);
        assert_eq!(world.deep_check(Some(one)), vec![], "the full check");
        assert_eq!(world.body(one).faces().count(), faces);
        assert_eq!(
            super::tests::blend_names(&world, one),
            names,
            "every blend face under its name"
        );

        let mut general = World::new();
        let (sharp, ..) = rounded_foot(&mut general, 4.0);
        let (got, expected) = (volume(&world, one), volume(&general, sharp));
        assert_same_volume(&world, one, got, expected, "the general case");
    }

    /// Asserts that `unblended`, taken out of `body` in `world`, is one chain of `bands` bands that closes or not, read
    /// in one direction: the sharp edge of each band starts where that of the band before ends, as the lanes of the
    /// left supports run, and these sharp edges are the one path of the chain by the names of its supports.
    fn assert_one_path(world: &World, body: BodyId, unblended: &Unblended, (bands, closed): (usize, bool)) {
        let [chain] = &unblended.chains[..] else {
            panic!("one chain: {:?}", unblended.chains);
        };
        assert_eq!((chain.rounds.len(), chain.closed), (bands, closed));
        let spines = spines_of(unblended, chain);
        let ends: Vec<(VertexId, VertexId)> = spines
            .iter()
            .map(|s| {
                let lane = world
                    .edge(s.edges[0])
                    .lane_in(s.supports[0])
                    .expect("a lane of the left support");
                let at = |v: Option<pm_topology::VertexRef<'_>>| v.expect("a band with ends").id();
                (at(lane.start_vertex()), at(lane.end_vertex()))
            })
            .collect();
        for k in 1..ends.len() {
            assert_eq!(ends[k].0, ends[k - 1].1, "band {k} starts where band {} ends", k - 1);
        }
        if closed {
            assert_eq!(ends[0].0, ends[ends.len() - 1].1, "the chain closes");
        }
        let pairs: Vec<[Descent; 2]> = spines
            .iter()
            .map(|s| {
                s.supports
                    .map(|f| Descent::of(world, body, f, |g| world.face(g).name().clone()))
            })
            .collect();
        let sharp: Vec<Vec<EdgeId>> = spines.iter().map(|s| s.edges.clone()).collect();
        assert_eq!(chain_path(world, body, &pairs, closed, None), Some(sharp));
    }

    #[test]
    fn a_chain_that_closes_over_several_pairs_of_supports_follows_its_path_around() {
        // The rim of the top of the stadium rounded by 1, along its two lines and its two half circles: one chain of
        // four bands on four pairs of supports, the top and each side, that closes. The top moved out by 2: the chain
        // is taken out as one closed path of four sharp edges and built again around the new rim. The same body as the
        // stadium of height 12 rounded alike, every blend face under its name.
        let rounded = |world: &mut World, height: f64| {
            let body = crate::blend_tests::stadium_of(world, height);
            let top = face_where(world, body, |f| f.normal(f.inner_point()).z > 0.5);
            let rim = world.face(top).edges().next().expect("the rim of the top").id();
            let faces = blended(world, body, &[rim], BlendSection::circular(Law::Constant(1.0)));
            (body, faces)
        };
        let mut world = World::new();
        let (body, faces) = rounded(&mut world, 10.0);
        assert_eq!(faces.len(), 4, "a band on each line and each half circle");
        let mut sharp = world.clone();
        let unblended = unblend(&mut sharp, &faces).expect("the round of the rim");
        assert_one_path(&sharp, body, &unblended, (4, true));
        let names = super::tests::blend_names(&world, body);
        let count = world.body(body).faces().count();
        let top = face_where(&world, body, |f| {
            f.blend().is_none() && f.normal(f.inner_point()).z > 0.5
        });
        let result = world
            .local_operation(body, &[top], |_| FaceImage::offset(2.0), super::tests::keep)
            .expect("the rim round is built again");
        let [one] = result[..] else {
            panic!("one solid");
        };
        crate::boolean_tests::name_all(&mut world);
        assert_eq!(world.deep_check(Some(one)), vec![], "the full check");
        assert_eq!(world.body(one).faces().count(), count);
        assert_eq!(
            super::tests::blend_names(&world, one),
            names,
            "every blend face under its name"
        );

        let mut general = World::new();
        let (sharp, _) = rounded(&mut general, 12.0);
        let (got, expected) = (volume(&world, one), volume(&general, sharp));
        assert_same_volume(&world, one, got, expected, "the general case");
    }

    /// The ball of radius `radius` about (−30, 0, 0) united with a column of radius 56 about the axis through (3, 0, 0)
    /// along −`axis`, 60 long, which starts in the plane through the centre of the ball: the column is wider than the
    /// ball and the ball pokes out of its side, so the edge where the start of the column meets the ball is the larger
    /// part of a great circle, from one point of the rim of the column round to the other. The poles of the sphere lie
    /// on the z axis through its centre: with the column along y the great circle passes both poles, with the column
    /// along z it is the equator and crosses the seam. The body, the sphere, the start and that edge, one of its pieces.
    fn ball_on_a_wide_column(world: &mut World, radius: f64, axis: Vec3) -> (BodyId, FaceId, FaceId, EdgeId) {
        let body = crate::boolean_tests::ball(world, 1, Vec3::new(-30.0, 0.0, 0.0), radius);
        let frame = Frame::new(Vec3::new(3.0, 0.0, 0.0), -axis, Vec3::X).expect("not parallel");
        let column = crate::boolean_tests::column_on(world, 2, frame, 56.0, 60.0);
        world
            .boolean(body, &[column], crate::boolean::BoolOp::Unite)
            .expect("the column");
        crate::boolean_tests::name_all(world);
        let sphere = face_where(world, body, |f| matches!(f.surface(), Surface::Sphere(_)));
        let start = face_where(world, body, |f| {
            matches!(f.surface(), Surface::Plane(_)) && f.normal(f.inner_point()).dot(axis) > 0.5
        });
        let edge = world
            .body(body)
            .edges()
            .find(|e| e.faces().any(|f| f.id() == sphere) && e.faces().any(|f| f.id() == start))
            .expect("the edge where the start meets the ball")
            .id();
        (body, sphere, start, edge)
    }

    /// The faces, edges and vertices of `body`.
    fn counts(world: &World, body: BodyId) -> (usize, usize, usize) {
        let b = world.body(body);
        (b.faces().count(), b.edges().count(), b.vertices().count())
    }

    #[test]
    fn a_round_along_the_larger_part_of_a_circle_comes_back_as_the_sharp_edges_under_it() {
        // The round of 4 where the start of the wide column meets the ball runs along the larger part of the great
        // circle in which the plane of the start cuts the sphere, between the two points of the rim of the column;
        // the smaller part of that circle, outside the column, joins the same two points. The intersection of the
        // two supports comes in branches that end at the poles of the sphere or at its seam, so the part under the
        // round is several branches and the part beside it one. Taken out, the round leaves the solid as it was
        // before it: the same faces, edges and vertices and the same volume, not the ball cut off in the plane of
        // the start.
        for axis in [Vec3::Y, Vec3::Z] {
            let mut world = World::new();
            let (body, _, _, edge) = ball_on_a_wide_column(&mut world, 30.0, axis);
            let (before, sharp_volume) = (counts(&world, body), volume(&world, body));
            let round = blended(&mut world, body, &[edge], BlendSection::circular(Law::Constant(4.0)));
            assert!(volume(&world, body) > sharp_volume, "the concave round adds material");
            let unblended = unblend(&mut world, &round).expect("the round is taken out");
            assert_eq!(unblended.spines.len(), 1, "{axis:?}: one band");
            crate::boolean_tests::name_all(&mut world);
            assert_eq!(world.deep_check(Some(body)), vec![], "{axis:?}: the full check");
            assert_eq!(counts(&world, body), before, "{axis:?}");
            let got = volume(&world, body);
            assert!(
                (got - sharp_volume).abs() < 1e-6,
                "{axis:?}: {got} against {sharp_volume}"
            );
        }
    }

    #[test]
    fn a_ball_moved_with_its_round_along_the_larger_part_of_a_circle_is_the_larger_ball_rounded() {
        // The sphere of the ball on the wide column moved out by 1, with the round of 4 between it and the start of
        // the column: the round is taken out, the sphere moves, and the round is built again. The same body as the
        // ball of radius 31 on the column rounded alike, every blend face under its name.
        for axis in [Vec3::Y, Vec3::Z] {
            let rounded = |world: &mut World, radius: f64| {
                let (body, _, _, edge) = ball_on_a_wide_column(world, radius, axis);
                let round = blended(world, body, &[edge], BlendSection::circular(Law::Constant(4.0)));
                world.merge_blended(&round);
                body
            };
            let mut world = World::new();
            let body = rounded(&mut world, 30.0);
            let sphere = face_where(&world, body, |f| matches!(f.surface(), Surface::Sphere(_)));
            let names = super::tests::blend_names(&world, body);
            let result = world
                .local_operation(body, &[sphere], |_| FaceImage::offset(1.0), super::tests::keep)
                .expect("the round is built again");
            let [one] = result[..] else {
                panic!("one solid");
            };
            crate::boolean_tests::name_all(&mut world);
            assert_eq!(world.deep_check(Some(one)), vec![], "{axis:?}: the full check");
            assert_eq!(
                super::tests::blend_names(&world, one),
                names,
                "{axis:?}: every blend face under its name"
            );

            let mut general = World::new();
            let larger = rounded(&mut general, 31.0);
            assert_eq!(counts(&world, one), counts(&general, larger), "{axis:?}");
            let (got, expected) = (volume(&world, one), volume(&general, larger));
            assert_same_volume(&world, one, got, expected, &format!("{axis:?}"));
        }
    }
}
