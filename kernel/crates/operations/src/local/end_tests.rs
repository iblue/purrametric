//! Tests of blends taken out as the faces around them close the gap they leave: against the growth of their supports
//! where both take a blend out, and for a round whose end ran over a corner of its support, which only the faces around
//! it close; the local operation on such a round against the same faces moved before the round is built.

use super::tests::{blended, edge, keep};
use super::*;
use crate::blend_tests::ring_at;
use crate::boolean_tests::{block, column, name_all, prism_at};
use crate::prelude::*;
use pm_analysis::prelude::*;
use pm_face_algorithms::prelude::*;
use pm_geometry::{BlendSection, CurveEval, Law};
use pm_numerics::{Vec3, sqrt};
use pm_oriented_geometry::prelude::*;

/// The radius of the round of the prism of these tests, in mm: twice the width of the front at the bottom, so that
/// the end of the round runs over the corner there.
const ROUND: f64 = 2.0;

/// The corners of the cross section of the prism of these tests: a trapezoid whose front, y = 0, is 1 wide.
const TRAPEZOID: [(f64, f64); 4] = [(0.0, 0.0), (1.0, 0.0), (6.0, 10.0), (0.0, 10.0)];

/// The height of the prism of these tests, in mm.
const HEIGHT: f64 = 10.0;

/// The faces of the prism of these tests by their outward normals: the bottom, the top, the front, the side x = 0,
/// the back and the slanted wall.
fn normals() -> [(&'static str, Vec3); 6] {
    let slant = sqrt(5.0);
    [
        ("bottom", -Vec3::Z),
        ("top", Vec3::Z),
        ("front", -Vec3::Y),
        ("side", -Vec3::X),
        ("back", Vec3::Y),
        ("wall", Vec3::new(2.0 / slant, -1.0 / slant, 0.0)),
    ]
}

/// The plane face of `body` whose outward normal is `normal`.
fn facing(world: &World, body: BodyId, normal: Vec3) -> FaceId {
    world
        .body(body)
        .faces()
        .find(|f| f.blend().is_none() && f.normal(f.inner_point()).coincides(normal, 1e-9))
        .expect("a face of that normal")
        .id()
}

/// The sharp prism of these tests, its faces named.
fn prism(world: &mut World) -> BodyId {
    let body = prism_at(world, 1, &TRAPEZOID, 0.0, HEIGHT);
    name_all(world);
    body
}

/// Rounds the edge between the faces of `body` named as the bottom and the wall of the prism are (`names`), wherever
/// its vertices lie; the faces of the round.
fn round_between(world: &mut World, body: BodyId, names: [&Name; 2]) -> Vec<FaceId> {
    // No face of the prism is merged: each support is the face of its name.
    let supports = names.map(|name| Descent {
        name: name.clone(),
        apart: Vec::new(),
    });
    let [sharp] = edges_between(world, body, [&supports[0], &supports[1]])[..] else {
        panic!("one edge between the bottom and the wall");
    };
    blended(world, body, &[sharp], BlendSection::circular(Law::Constant(ROUND)))
}

/// The prism with the edge between its bottom and its slanted wall rounded: the end of the round at the front runs
/// over the corner at the origin, so that the front and the side x = 0 both cap it, and the edge between the bottom
/// and the front is gone. The body and the face of the round.
fn prism_with_a_round_over_a_corner(world: &mut World) -> (BodyId, FaceId) {
    let body = prism(world);
    let sharp = edge(world, body, Vec3::new(1.0, 0.0, 0.0), Vec3::new(6.0, 10.0, 0.0));
    let [round] = blended(world, body, &[sharp], BlendSection::circular(Law::Constant(ROUND)))[..] else {
        panic!("one face of the round");
    };
    (body, round)
}

/// The numbers of faces, edges and vertices of `body` and its volume, once it passes the full check.
fn measured(world: &mut World, body: BodyId) -> ((usize, usize, usize), f64) {
    name_all(world);
    assert_eq!(world.deep_check(Some(body)), vec![], "the full check");
    let b = world.body(body);
    let counts = (b.faces().count(), b.edges().count(), b.vertices().count());
    (counts, b.mass_properties(1e-9).expect("converges").volume)
}

/// The two ends of the one sharp edge of `spine` in `world`, the lower one first by x, then y, then z.
fn ends_of(world: &World, spine: &Spine) -> [Vec3; 2] {
    let [sharp] = spine.edges[..] else {
        panic!("one sharp edge, got {:?}", spine.edges);
    };
    let e = world.edge(sharp);
    let mut ends = [e.curve().eval(e.t0()), e.curve().eval(e.t1())];
    ends.sort_by(|a, b| (a.x, a.y, a.z).partial_cmp(&(b.x, b.y, b.z)).expect("finite"));
    ends
}

#[test]
fn the_faces_around_a_round_take_it_out_as_the_growth_of_its_supports_does() {
    // Three rounds both ways take out: a convex one (a vertical edge of a block), a concave one (the inner edge of an
    // L, whose caps took its ends into them) and a ring (the rim of a column). Each way gives one spine on the same
    // sharp edge between the faces of the same names, with the cross section the round recorded, and the same solid.
    type Build = fn(&mut World) -> (BodyId, Vec<FaceId>, f64);
    let convex: Build = |world| {
        let body = block(world, 1, Vec3::ZERO, Vec3::new(40.0, 40.0, 20.0));
        let sharp = edge(world, body, Vec3::new(40.0, 40.0, 0.0), Vec3::new(40.0, 40.0, 20.0));
        let round = blended(world, body, &[sharp], BlendSection::circular(Law::Constant(5.0)));
        (body, round, 40.0 * 40.0 * 20.0)
    };
    let concave: Build = |world| {
        let corners = [
            (0.0, 0.0),
            (10.0, 0.0),
            (10.0, 4.0),
            (4.0, 4.0),
            (4.0, 10.0),
            (0.0, 10.0),
        ];
        let body = prism_at(world, 1, &corners, 0.0, 5.0);
        name_all(world);
        let sharp = edge(world, body, Vec3::new(4.0, 4.0, 0.0), Vec3::new(4.0, 4.0, 5.0));
        let round = blended(world, body, &[sharp], BlendSection::circular(Law::Constant(1.5)));
        (body, round, 64.0 * 5.0)
    };
    let ring: Build = |world| {
        let body = column(world, 1, 0.0, 0.0, 10.0, 0.0, 20.0);
        name_all(world);
        let rim = ring_at(world, body, 20.0);
        let round = blended(world, body, &[rim], BlendSection::circular(Law::Constant(3.0)));
        (body, round, std::f64::consts::PI * 100.0 * 20.0)
    };
    for (kind, build) in [("convex", convex), ("concave", concave), ("ring", ring)] {
        let mut world = World::new();
        let (body, round, sharp_volume) = build(&mut world);
        let mut grown = world.clone();
        let by_growth = unblend(&mut grown, &round).expect("the supports grow to the sharp edge");
        let (by_patch, patched) = unblend_beside(&mut world, &round).expect("the faces around the round close");
        let ([a], [b]) = (&by_growth.spines[..], &by_patch.spines[..]) else {
            panic!("{kind}: one spine each");
        };
        assert_eq!((a.round, &a.section, &a.name), (b.round, &b.section, &b.name), "{kind}");
        let named = |world: &World, spine: &Spine| spine.supports.map(|f| world.face(f).name().clone());
        assert_eq!(
            named(&grown, a),
            named(&world, b),
            "{kind}: the supports, the left one first"
        );
        assert_eq!(
            patched.faces[&b.supports[0]], a.supports[0],
            "{kind}: the support comes from itself"
        );
        let (e, f) = (grown.edge(a.edges[0]), world.edge(b.edges[0]));
        assert_eq!(e.is_ring(), f.is_ring(), "{kind}");
        if !e.is_ring() {
            let (p, q) = (ends_of(&grown, a), ends_of(&world, b));
            assert!(
                p[0].coincides(q[0], 1e-9) && p[1].coincides(q[1], 1e-9),
                "{kind}: {p:?} {q:?}"
            );
        }
        let (counts, volume) = measured(&mut grown, body);
        assert_eq!(measured(&mut world, patched.body).0, counts, "{kind}");
        let rebuilt = world
            .body(patched.body)
            .mass_properties(1e-9)
            .expect("converges")
            .volume;
        assert!(
            (volume - sharp_volume).abs() < 1e-6 && (rebuilt - sharp_volume).abs() < 1e-6,
            "{kind}"
        );
        assert_eq!(by_growth.chains.len(), by_patch.chains.len(), "{kind}");
        assert_eq!(
            by_growth.vertices.len(),
            by_patch.vertices.len(),
            "{kind}: a sharp vertex per end"
        );
    }
}

#[test]
fn a_round_whose_end_ran_over_a_corner_is_taken_out_by_the_faces_around_it() {
    // The end of the round at the front lies on two sharp vertices: the edge between the bottom and the side arrives
    // on the bottom and meets the front before it meets the wall. The growth of the supports finds two points for one
    // end and refuses; the faces around the round close it in the corner (1, 0, 0) of the bottom, the front and the
    // wall and the corner at the origin, with the edge between the bottom and the front between them. The sharp edge
    // of the round runs from (1, 0, 0) to (6, 10, 0) between the bottom and the wall, and the solid is the prism.
    let mut world = World::new();
    let (body, round) = prism_with_a_round_over_a_corner(&mut world);
    let before = world.clone();
    assert_eq!(unblend(&mut world.clone(), &[round]).err(), Some(round));
    let (unblended, patched) = unblend_beside(&mut world, &[round]).expect("the faces around the round close");
    let [spine] = &unblended.spines[..] else {
        panic!("one spine");
    };
    assert_eq!(spine.round, round);
    let ends = ends_of(&world, spine);
    assert!(ends[0].coincides(Vec3::new(1.0, 0.0, 0.0), 1e-9), "{ends:?}");
    assert!(ends[1].coincides(Vec3::new(6.0, 10.0, 0.0), 1e-9), "{ends:?}");
    let names = normals();
    let support = |k: usize| {
        facing(
            &world,
            patched.body,
            names
                .iter()
                .find(|(n, _)| *n == ["bottom", "wall"][k])
                .expect("named")
                .1,
        )
    };
    let mut supports = spine.supports;
    supports.sort_unstable();
    let mut expected = [support(0), support(1)];
    expected.sort_unstable();
    assert_eq!(supports, expected);
    // A sharp vertex per end, each for a vertex of the contact curve of the round on its left support.
    assert_eq!(unblended.vertices.len(), 2);
    for (&sharp, &contact) in &unblended.vertices {
        assert_eq!(
            world
                .vertex(sharp)
                .edges()
                .next()
                .map(|e| e.faces().next().map(|f| f.body().id())),
            Some(Some(patched.body))
        );
        assert!(
            before
                .face(round)
                .edges()
                .any(|e| e.vertices().any(|v| v.id() == contact))
        );
    }
    // The given body stays, and the patched one is the prism.
    assert_eq!(before.body(body).faces().count(), world.body(body).faces().count());
    let (counts, volume) = measured(&mut world, patched.body);
    assert_eq!(counts, (6, 12, 8));
    assert!((volume - 350.0).abs() < 1e-6, "{volume}");
    // A band that is no band between two supports is refused before anything is built.
    let mut unreadable = before.clone();
    let no_sides: Vec<Option<BlendSide>> = unreadable.face(round).lanes().map(|_| None).collect();
    unreadable.face_mut(round).set_blend_sides(&no_sides);
    let bodies = unreadable.bodies().iter().count();
    assert_eq!(unblend_beside(&mut unreadable, &[round]).err(), Some(round));
    assert_eq!(unreadable.bodies().iter().count(), bodies);
}

#[test]
fn a_solid_built_anew_without_its_blends_is_read_by_what_its_objects_were() {
    // The round over the corner taken out of a working copy: the solid stands in a new body, each face of it is the
    // face of the solid given it comes from, an edge away from the round the edge it is the image of, and the sharp
    // edge under the round an edge of the working copy alone. A failure is named by the objects of the solid given
    // where it has them.
    let mut world = World::new();
    let (body, round) = prism_with_a_round_over_a_corner(&mut world);
    let mut work = world.clone();
    let mut place = Place::of(body);
    let top = facing(&world, body, Vec3::Z);
    assert_eq!((place.given_face(top), place.now(top)), (top, top));
    let unblended = take_out(&mut work, &mut place, &[round]).expect("taken out");
    assert_ne!(place.body, body);
    assert!(
        work.bodies().try_get(body).is_none(),
        "the body before is gone from the working copy"
    );
    assert_eq!(
        unblended.spines[0].round, round,
        "the round as the solid given names it"
    );
    let top_now = facing(&work, place.body, Vec3::Z);
    assert_ne!(top_now, top);
    assert_eq!((place.given_face(top_now), place.now(top)), (top, top_now));
    assert_eq!(place.given_face_in(&world, top_now), Some(top));
    assert_eq!(work.face(top_now).name(), world.face(top).name());
    for support in unblended.spines[0].supports {
        let given = place.given_face(support);
        assert_eq!(world.face(given).name(), work.face(support).name());
    }
    // An edge of the top is the image of the edge of the top of the solid given at the same place; the sharp edge is
    // the image of none.
    for e in work.face(top_now).edges() {
        let given = place.given_edge(&world, e.id()).expect("an image");
        let (p, q) = (
            e.curve().eval(e.t0()),
            world.edge(given).curve().eval(world.edge(given).t0()),
        );
        assert!(p.coincides(q, 1e-9));
        for v in e.vertices() {
            let old = place.given_vertex(&world, v.id()).expect("an image");
            assert!(world.vertex(old).point().coincides(v.point(), 1e-9));
        }
    }
    let sharp = unblended.spines[0].edges[0];
    assert_eq!(place.given_edge(&world, sharp), None);
    let lost = SolidOffsetError::Skin(SkinError::EdgeLost(sharp));
    assert_eq!(place.given_error(&world, lost.clone()), lost);
    let image = work.face(top_now).edges().next().expect("an edge").id();
    let given = place.given_edge(&world, image).expect("an image");
    assert_eq!(
        place.given_error(&world, SolidOffsetError::Skin(SkinError::Collapses(image))),
        SolidOffsetError::Skin(SkinError::Collapses(given))
    );
    assert_eq!(
        place.given_error(
            &world,
            SolidOffsetError::Skin(SkinError::Crosses(SkinFace::Image(top_now), SkinFace::Step(image)))
        ),
        SolidOffsetError::Skin(SkinError::Crosses(SkinFace::Image(top), SkinFace::Step(given)))
    );
    let name = world.face(top).name().clone();
    assert!(matches!(place.given_cell(SkinCell::Face(top_now, &name)), SkinCell::Face(f, _) if f == top));
    assert!(matches!(place.given_cell(SkinCell::Step(image, None)), SkinCell::Step(e, None) if e == given));
    assert!(matches!(place.given_cell(SkinCell::Step(sharp, None)), SkinCell::Step(e, None) if e == sharp));
    // The blends over a failure: at the sharp edge its round, at an object of the solid given none.
    let out = [&unblended];
    assert_eq!(blends_over(&world, &work, &place, &out, &lost), vec![round]);
    let kept = SolidOffsetError::Skin(SkinError::Collapses(image));
    assert_eq!(blends_over(&world, &work, &place, &out, &kept), Vec::<FaceId>::new());
    // A round the growth takes out leaves the solid where it stands.
    let mut world = World::new();
    let (body, round, _) = super::tests::rounded_block(&mut world);
    let mut work = world.clone();
    let mut place = Place::of(body);
    take_out(&mut work, &mut place, &[round]).expect("taken out");
    assert_eq!(place.body, body);
    assert!(place.sources.is_none());
}

#[test]
fn what_was_taken_out_names_its_faces_as_given() {
    let mut world = World::new();
    let (_, round) = prism_with_a_round_over_a_corner(&mut world);
    let (unblended, _) = unblend_beside(&mut world, &[round]).expect("taken out");
    let other = world
        .faces()
        .iter()
        .map(|(f, _)| f)
        .find(|&f| f != round)
        .expect("another face");
    let renamed = unblended.clone().with_faces_as(|f| if f == round { other } else { f });
    assert_eq!(renamed.spines[0].round, other);
    assert_eq!(renamed.chains[0].rounds, vec![other]);
    assert_eq!(
        renamed.spines[0].edges, unblended.spines[0].edges,
        "the sharp edges stay"
    );
    assert_eq!(
        renamed.spines[0].supports, unblended.spines[0].supports,
        "the supports stay"
    );
}

#[test]
fn every_face_at_a_round_over_a_corner_moves_as_before_the_round_is_built() {
    // Each face of the prism moved in and out, the round taken out by the faces around it and built again, against
    // the general case: the sharp prism with the face moved, then rounded on the edge between the bottom and the wall.
    // The side or the wall moved in by 1.5 passes the corner of the front, which is 1 wide: the front is gone, in the
    // one as in the other.
    for (which, normal) in normals() {
        for distance in [-1.5, -0.5, 0.5, 1.5] {
            let mut world = World::new();
            let (body, round) = prism_with_a_round_over_a_corner(&mut world);
            let face = facing(&world, body, normal);
            let local = world
                .local_operation(body, &[face], |_| FaceImage::offset(distance), keep)
                .unwrap_or_else(|error| panic!("{which} by {distance}: {error:?}"));
            let [result] = local[..] else {
                panic!("{which} by {distance}: one solid");
            };
            assert!(
                world
                    .body(result)
                    .faces()
                    .any(|f| f.blend().is_some() && f.name() == world.face(round).name()),
                "{which} by {distance}: the round is built again under its name"
            );
            let got = measured(&mut world, result);

            let mut general = World::new();
            let sharp = prism(&mut general);
            let chosen = facing(&general, sharp, normal);
            let names = [-Vec3::Z, normals()[5].1].map(|n| general.face(facing(&general, sharp, n)).name().clone());
            let moved = general
                .local_operation(sharp, &[chosen], |_| FaceImage::offset(distance), keep)
                .expect("the sharp prism with the face moved");
            let [moved] = moved[..] else {
                panic!("{which} by {distance}: one solid");
            };
            name_all(&mut general);
            round_between(&mut general, moved, [&names[0], &names[1]]);
            let expected = measured(&mut general, moved);
            assert_eq!(got.0, expected.0, "{which} by {distance}");
            assert!(
                (got.1 - expected.1).abs() < 1e-6,
                "{which} by {distance}: {} against {}",
                got.1,
                expected.1
            );
            let gone = matches!(which, "side" | "wall") && distance < -1.0;
            assert_eq!(
                got.0,
                if gone { (6, 12, 8) } else { (7, 15, 10) },
                "{which} by {distance}"
            );
        }
    }
}
