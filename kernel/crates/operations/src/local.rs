//! The local operation on a solid ([`crate::OperationsWorld::local_operation`]): the faces chosen get an image other
//! than the identity (moved along their normals, drafted), every other face keeps its place, and the result is the
//! regularized raw image of the boundary ([`crate::OperationsWorld::offset_solid`]), with one rule for the rounds and
//! chamfers of the solid: a blend is no face with a shape of its own but the blend of the sharp edge between its two
//! supports, as the solid records it ([`BlendKind`]). The operation acts on the solid without the blends that touch
//! what it changes and builds them again on the result:
//!
//! 1. **The blends taken out** ([`taken_out`]) are the smallest set T of blend faces with: every blend one of whose
//!    supports is chosen; every blend that is chosen itself (it gets no image, it has no shape to move); every blend
//!    that shares an edge with a blend of T.
//! 2. **Taken out** ([`crate::blend::unblend`]): the sharp edges under them come back, on a working copy of the world.
//! 3. **The offset of the solid** without them, the faces under their images.
//! 4. **Built again** ([`crate::blend::blend_again`]): the edge of a blend in the result is the set of edges between
//!    the faces that carry the names of its two supports, which every face keeps under the operation; each blend is
//!    built there with its cross section and its name, the larger first.
//!
//! | Situation | Result |
//! |---|---|
//! | no blend touches what the operation changes | the offset of the solid as it is |
//! | every face chosen is a blend | [`LocalOperationError::OnlyBlends`] |
//! | a blend of T that this stage cannot take out | [`RebuildError::InTheWay`] |
//! | the supports of a blend share another edge besides the one under it | [`RebuildError::InTheWay`] |
//! | the supports of a blend share no edge in the result | [`RebuildError::Lost`] |
//! | the blend does not fit its edges in the result | [`RebuildError::Fails`] |
//!
//! **Stage.** Taken out are bands of a constant circular cross section between two supports that end at vertices,
//! where they meet other bands in mitres or end at faces that cap them; every other blend in T is in the way: a ring
//! band, a chamfer, a cross section whose curve is no arc (a conic, a curvature-continuous section), a cross section
//! with a course, a corner face and an end face. A round of a chord width is the arc of the ball its width solved to
//! at its edge and is built again with that radius.

use std::collections::{BTreeMap, BTreeSet};

use pm_naming::Name;
use pm_topology::{BlendKind, BodyId, BodyKind, EdgeId, FaceId, FaceRef, World};

use crate::blend::{BlendError, Spine, blend_again, unblend};
use crate::skin::{FaceImage, SkinCell};
use crate::solid_offset::{self, SolidOffsetError};

/// Why a local operation on a solid has no result.
#[derive(Clone, Debug, PartialEq)]
pub enum LocalOperationError {
    /// Every face chosen is a blend: a blend has no shape of its own to move, so nothing changes. The size of a blend
    /// is changed in the feature that made it.
    OnlyBlends,
    /// The offset of the solid without the blends taken out fails. Its objects are those of the solid given, or
    /// objects the world does not hold: a sharp edge under a blend taken out, an edge grown up to it and its vertices.
    Offset(SolidOffsetError),
    /// A blend taken out is not built again.
    Rebuild(RebuildError),
}

/// Why a blend that a local operation takes out is not built again. Each names the blend faces of the solid given.
#[derive(Clone, Debug, PartialEq)]
pub enum RebuildError {
    /// The blend cannot be taken out at this stage (a ring band, a chamfer, a conic cross section or one with a
    /// course, a corner or an end face), its sharp edge cannot be brought back, or its supports share another edge
    /// besides it: the operation is refused rather than built against the old blend surface.
    InTheWay(FaceId),
    /// The faces with the names of the two supports of the blend share no edge in the result: the change has parted
    /// them.
    Lost(FaceId),
    /// The blends built again on one solid of the result fail with this error of the blend. Its objects are those of
    /// a working copy that is dropped: it tells the kind of the failure, not where.
    Fails(Vec<FaceId>, Box<BlendError>),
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
    let images: BTreeMap<FaceId, FaceImage> = chosen
        .iter()
        .filter(|&&f| world.face(f).blend().is_none())
        .map(|&f| (f, image(f)))
        .collect();
    if images.is_empty() {
        return Err(LocalOperationError::OnlyBlends);
    }
    assert!(
        images.values().all(|i| !i.is_identity()),
        "the image of a face chosen is not the identity"
    );
    let image_of = |f: FaceId| images.get(&f).cloned().unwrap_or_else(FaceImage::identity);
    let taken = taken_out(world, body, &|f| chosen.contains(&f));
    if taken.is_empty() {
        return solid_offset::offset_solid(world, body, image_of, name).map_err(LocalOperationError::Offset);
    }
    let in_the_way = |f: FaceId| LocalOperationError::Rebuild(RebuildError::InTheWay(f));
    if let Some(&blocked) = taken.iter().find(|&&f| !can_be_taken_out(world.face(f))) {
        return Err(in_the_way(blocked));
    }
    // Everything happens in a working copy of the world, so that the IDs of the solid given stay those of the errors,
    // and only the solids of the result are taken over.
    let mut work = world.clone();
    let unblended = unblend(&mut work, &taken).map_err(in_the_way)?;
    let mut supports: Vec<[Name; 2]> = Vec::with_capacity(unblended.spines.len());
    for spine in &unblended.spines {
        let mut faces = work.edge(spine.edges[0]).faces().map(|f| f.name().clone());
        let pair = [
            faces
                .next()
                .expect("a sharp edge under a round lies between its two supports"),
            faces
                .next()
                .expect("a sharp edge under a round lies between its two supports"),
        ];
        // Where the supports share any other edge, the edges between them in the result are not those of the blend.
        if edges_between(&work, body, [&pair[0], &pair[1]]) != spine.edges {
            return Err(in_the_way(spine.round));
        }
        supports.push(pair.map(|source| name(SkinCell::Face(&source))));
    }
    let offset = solid_offset::offset_solid(&mut work, body, image_of, &name).map_err(LocalOperationError::Offset)?;
    let mut rebuilt: BTreeMap<BodyId, Vec<Spine>> = BTreeMap::new();
    for (spine, [a, b]) in unblended.spines.iter().zip(&supports) {
        let found = offset
            .iter()
            .map(|&result| (result, edges_between(&work, result, [a, b])))
            .find(|(_, edges)| !edges.is_empty());
        let Some((result, edges)) = found else {
            return Err(LocalOperationError::Rebuild(RebuildError::Lost(spine.round)));
        };
        let blend_name = world.face(spine.round).name().clone();
        rebuilt.entry(result).or_default().push(Spine {
            round: spine.round,
            edges,
            section: spine.section.clone(),
            name: Some(name(SkinCell::Face(&blend_name))),
        });
    }
    for (&result, spines) in &rebuilt {
        blend_again(&mut work, result, spines).map_err(|error| {
            LocalOperationError::Rebuild(RebuildError::Fails(
                spines.iter().map(|s| s.round).collect(),
                Box::new(error),
            ))
        })?;
    }
    Ok(offset
        .into_iter()
        .map(|b| world.copy_body_from(&work, b).body)
        .collect())
}

/// The blend faces of `body` a local operation takes out, ascending (T): every blend one of whose supports is chosen
/// ([`supports`]), every blend that is chosen itself, and every blend that shares an edge with one of those, over and
/// over. `chosen` says whether a face is one the operation changes.
///
/// # Cost
/// O(lanes of the blend faces of the body), no geometry.
pub(crate) fn taken_out(world: &World, body: BodyId, chosen: &impl Fn(FaceId) -> bool) -> Vec<FaceId> {
    let mut taken: BTreeSet<FaceId> = BTreeSet::new();
    for face in world.body(body).faces().filter(|f| f.blend().is_some()) {
        if chosen(face.id()) || supports(face).any(chosen) {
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

/// The supports of the blend face `face`, the faces it was built between, as far as this stage reads them: for a cross
/// section tangent to its supports (a ball, [`pm_geometry::BlendSection::contacts_tangential`]), the faces that are no blend across
/// its smooth edges, its
/// contact curves. A chamfer meets its supports in sharp edges, as it meets the faces that cap it, and is not read:
/// every face that is no blend across any of its edges stands for its supports, so that it is in T wherever a support
/// could move. A corner face and an end face stand on blends, not on supports: they come into T with their blends.
///
/// # Returns
/// The supports, a face once per edge it shares with `face`; none for a face that is no blend.
///
/// # Cost
/// O(lanes of the face), lazily.
fn supports(face: FaceRef<'_>) -> impl Iterator<Item = FaceId> + '_ {
    let across = match face.blend() {
        Some(BlendKind::Section(section)) => Some(section.contacts_tangential()),
        Some(BlendKind::Corner | BlendKind::End) | None => None,
    };
    face.edges()
        .filter(move |e| across.is_some_and(|smooth_only| !smooth_only || e.is_smooth()))
        .flat_map(move |e| {
            e.faces()
                .filter(move |g| g.id() != face.id() && g.blend().is_none())
                .map(|g| g.id())
        })
}

/// Whether this stage takes the blend face `face` out: a band of a constant circular cross section, the arc of a ball
/// of one radius ([`pm_geometry::BlendSection::constant_size`]). Whether it is a band between two supports that ends where an edge
/// reaches it is found by taking it out.
fn can_be_taken_out(face: FaceRef<'_>) -> bool {
    match face.blend() {
        Some(BlendKind::Section(section)) => section.constant_size().is_some(),
        Some(BlendKind::Corner | BlendKind::End) | None => false,
    }
}

/// The edges of `body` between a face named `names[0]` and one named `names[1]`, ascending.
///
/// # Cost
/// O(edges of the body), a comparison of names per face of an edge, and a sort of the edges found.
fn edges_between(world: &World, body: BodyId, names: [&Name; 2]) -> Vec<EdgeId> {
    let mut found: Vec<EdgeId> = world
        .body(body)
        .edges()
        .filter(|e| {
            let mut faces = e.faces().map(|f| f.name());
            match (faces.next(), faces.next(), faces.next()) {
                (Some(p), Some(q), None) => (p == names[0] && q == names[1]) || (p == names[1] && q == names[0]),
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
    use pm_geometry::{BlendSection, Law};
    use pm_naming::Token;
    use pm_numerics::Vec3;
    use pm_oriented_geometry::prelude::*;

    use super::*;
    use crate::boolean_tests::{block, name_all};
    use crate::prelude::*;
    use crate::{BlendCell, BlendChainSpec, BlendOptions, BoolOp, SectionCourses};

    fn named(token: Token, n: u32) -> Name {
        Name::numbered(None, token, n)
    }

    /// The name of every new solid and face of a local operation, as Move Face names them: a face keeps the name of
    /// the face it comes from.
    fn keep(cell: SkinCell<'_>) -> Name {
        match cell {
            SkinCell::Body => named(Token::Body, 1),
            SkinCell::Face(source) => source.clone(),
            SkinCell::Step(source) => Name::created(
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
        name_all(world);
        let section = Arc::new(section);
        let specs: Vec<BlendChainSpec> = edges
            .iter()
            .map(|&e| BlendChainSpec {
                edges: vec![e],
                section: section.clone(),
                skip_unblendable: false,
                courses: SectionCourses::default(),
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
        assert_eq!(again.blend(), world.face(round).blend());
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
        assert_eq!(taken_out(&world, body, &|f| f == side), expected_taken);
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
        assert_eq!(taken_out(&world, body, &|f| f == side), vec![]);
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

    #[test]
    fn a_chamfer_on_a_moved_face_is_in_the_way() {
        // A chamfer of 1 on a top edge of the block, its top moved: this stage takes out no chamfer.
        let mut world = World::new();
        let body = block(&mut world, 1, Vec3::ZERO, Vec3::new(40.0, 40.0, 20.0));
        let top_edge = edge(&world, body, Vec3::new(0.0, 0.0, 20.0), Vec3::new(40.0, 0.0, 20.0));
        let one = Law::Constant(1.0);
        let chamfer = blended(&mut world, body, &[top_edge], BlendSection::Chamfer(one.clone(), one))[0];
        let top = facing(&world, body, Vec3::Z);
        assert_eq!(
            moved(&mut world, body, &[top], 2.0),
            Err(LocalOperationError::Rebuild(RebuildError::InTheWay(chamfer)))
        );
    }

    #[test]
    fn a_round_whose_supports_share_another_edge_is_in_the_way() {
        // A groove across the top of the block splits the top into two pieces of one name, each with an edge to the
        // side y = 0. The round on one of them could not be told from the other in the result.
        let mut world = World::new();
        let body = block(&mut world, 1, Vec3::ZERO, Vec3::new(40.0, 40.0, 20.0));
        let groove = block(&mut world, 2, Vec3::new(15.0, -1.0, 15.0), Vec3::new(25.0, 41.0, 21.0));
        world.boolean(body, &[groove], BoolOp::Subtract).expect("the groove");
        let rim = edge(&world, body, Vec3::new(0.0, 0.0, 20.0), Vec3::new(15.0, 0.0, 20.0));
        let round = blended(&mut world, body, &[rim], BlendSection::circular(Law::Constant(2.0)))[0];
        assert!(
            unblend(&mut world.clone(), &[round]).is_ok(),
            "the round itself can be taken out"
        );
        let front = facing(&world, body, -Vec3::Y);
        assert_eq!(
            moved(&mut world, body, &[front], 1.0),
            Err(LocalOperationError::Rebuild(RebuildError::InTheWay(round)))
        );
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

        let rounds = taken_out(&world, body, &|_| true);
        let mut work = world.clone();
        let unblended = unblend(&mut work, &rounds).expect("the round is taken out");
        let sharp = solid_offset::offset_solid(&mut work, body, |_| FaceImage::offset(1.0), keep).expect("the offset");
        let spines: Vec<Spine> = unblended
            .spines
            .iter()
            .map(|spine| {
                let supports: Vec<Name> = work.edge(spine.edges[0]).faces().map(|f| f.name().clone()).collect();
                Spine {
                    edges: edges_between(&work, sharp[0], [&supports[0], &supports[1]]),
                    section: Arc::new(BlendSection::circular(Law::Constant(6.0))),
                    ..spine.clone()
                }
            })
            .collect();
        blend_again(&mut work, sharp[0], &spines).expect("the round of 6");
        let general = work.body(sharp[0]).mass_properties(1e-9).expect("converges").volume;
        assert!((volume - general).abs() < 1e-6, "{volume} against {general}");
    }
}
