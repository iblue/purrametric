//! What is known of the edges of a skin before any new edge ([`KnownEdges`]): per sharp edge points of its new curve
//! beside places of the old one, and per edge its curves as far as its image needs them.

use pm_geometric_algorithms::{AtDistance, MeetingPoint};
use pm_geometry::{Curve, CurveContinuation, CurveEval, PCurve, PCurveEval, Plane, Surface};
use pm_numerics::{Comparison, LINEAR_RESOLUTION, Vec2, Vec3, classify, compare_parameters, part_bound};
use pm_topology::{EdgeId, EdgeRef, LaneRef};
use std::collections::BTreeMap;

use super::EDGE_PLACES;
use super::edge::lever;
use super::kind::{EdgeKind, PlaceImages, is_open_at, open_sine, parted_by};
use super::moving::Moving;

/// A point of the new curve of a sharp edge beside a place of the old one: the point at the distances of its two faces
/// in the plane across the old edge there, or the image of the place where the images of its two faces agree there,
/// with (u, v) of its feet on the base surfaces of the first and of the second face.
#[derive(Clone, Copy, Debug)]
pub(super) struct Beside {
    pub(super) position: Vec3,
    pub(super) uv: [Vec2; 2],
    /// Whether the images touch there (their images of the place agree, and so do their normals: an offset of two faces
    /// tangent at the place by one distance): the point is the image of the place, through which the new curve runs
    /// straight on, and no place a branch can be followed from.
    pub(super) tangent: bool,
    /// Whether the crossing of the two offsets is not determined there ([`is_open_at`]) and the point lies between the
    /// images of the place ([`EdgeKind::Bisector`]): no other face tells an end of the edge there by its distance alone
    /// where it is nearly tangent to both.
    pub(super) open: bool,
}

/// How the two faces of a sharp edge carry it at a place of it, each in the order of the lanes of the edge.
///
/// A face carries the edge with its image: the place to its image of the place, the tangent of the edge to the
/// direction of its lane on its image. The new curve of the edge lies on the images of both faces, so the edge as a
/// face carries it is the new curve as far as it stays on the image of the other face.
///
/// Invariant: `tangents` and `normals` are unit vectors; `leaves` is not negative, and has a value exactly where
/// `tangents` has one. Established by [`Carried::at`].
struct Carried {
    /// The direction of the edge as the image of each face carries it ([`Moving::carried_tangent`]); None where the
    /// face carries no direction there.
    tangents: [Option<Vec3>; 2],
    /// The normal of the image of each face at its image of the place.
    normals: [Vec3; 2],
    /// Per face how far the edge as it carries it leaves the image of the other face beside the place, to first
    /// order: the distance of its image of the place from the tangent plane of the other image at the other image of
    /// the place, and the rate at which its direction leaves that plane, over the room of the edge.
    leaves: [Option<f64>; 2],
}

impl Carried {
    /// How the faces `moving` of the lanes `lanes` carry their edge at the place whose images are `images`; `room` is
    /// the longest distance by which an image moves a place of the edge ([`PlaceImages::along`]).
    ///
    /// # Cost
    /// Per face a normal and the first derivatives of the curve of its lane and of its base surface.
    fn at(images: &PlaceImages, lanes: [LaneRef<'_>; 2], moving: [&Moving; 2], room: f64) -> Carried {
        let normals = [0, 1].map(|k| moving[k].normal_of(images.uv[k]));
        let tangents = [0, 1].map(|k| moving[k].carried_tangent(lanes[k], images.t, images.uv[k]));
        let apart = images.points[0] - images.points[1];
        let leaves = [0, 1].map(|k| {
            let other = normals[1 - k];
            tangents[k].map(|tangent| apart.dot(other).abs() + tangent.dot(other).abs() * room)
        });
        Carried {
            tangents,
            normals,
            leaves,
        }
    }

    /// Which face carries the edge whose places are `places` (0 or 1, in the order of its lanes): the one whose image
    /// of the edge stays nearer to the image of the other face, by the largest of [`Carried::leaves`] over the
    /// places. The plane across the edge as that face carries it is the one of the two that lies more across the new
    /// curve, and nearer to it.
    ///
    /// | The edge as its two faces carry it | Carrier |
    /// |---|---|
    /// | one stays nearer to the image of the other face | that face |
    /// | both alike within the linear resolution | the first |
    /// | only one carries a direction of the edge at every place | that face |
    /// | neither carries a direction at every place | the first; a place without a direction has no point |
    ///
    /// A face turned or shifted against one that keeps its place stays nearer: the edge moves with it. Offsets of
    /// both faces carry the edge alike, within the plane across it.
    ///
    /// # Cost
    /// O(places).
    fn carrier(places: &[Carried]) -> usize {
        let most = |k: usize| {
            places
                .iter()
                .try_fold(0.0, |most, place| place.leaves[k].map(|leaves| lever(most, leaves)))
        };
        match (most(0), most(1)) {
            (Some(first), Some(second)) => match classify(second - first, LINEAR_RESOLUTION) {
                Comparison::Less => 1,
                Comparison::Greater | Comparison::Within => 0,
            },
            (None, Some(_)) => 1,
            (Some(_), None) | (None, None) => 0,
        }
    }
}

/// The points of the new curve of the sharp edge `edge` beside its places: [`EDGE_PLACES`] parts with both ends, each
/// the point at the distances of the faces `a` and `b` of its lanes `first` and `second` in the plane across the edge
/// as a face carries it, sought beside the images of the place under the two faces ([`MeetingPoint::beside_feet`]).
/// That plane lies at the image of the place under the face that carries the edge ([`Carried::carrier`]), across its
/// image of the tangent of the edge there ([`Moving::carried_tangent`]). For images that are offsets of the faces it
/// is the plane across the old edge at the place, which holds both images of the place. An image that turns or shifts
/// one face against the other (the walls of a slot turned in its plate) moves the edge with it, by any angle and
/// distance, and the plane across the old edge may run along the new curve or miss it.
///
/// The new curve of two offsets can be so much smaller than the old edge that no plane across the old one meets it
/// (the mitre of two rounds hollowed to nearly their radius). Where no place between the ends has a point a branch
/// can be followed from, the middle one is followed from the old edge while both faces move
/// ([`MeetingPoint::followed`]), and where it has a point then, the others between the ends likewise. Not on the band
/// of a blend, which exists over its sections only: the piece of the old curve moved to a followed place
/// ([`Needed::hold_beside`](super::needed::Needed::hold_beside)) can lie beyond them.
///
/// At an end that both Faces offset by the same distance, test the displacement and the normals
/// over that displacement within the Edge tolerance to recognize a shared tangent end. Every
/// other place uses the linear resolution. A place whose images agree needs no solve. It is a
/// touch ([`Beside::tangent`]) where the normals of the two image surfaces agree there as well, over the room of the
/// edge (where no image moves a place of the edge, the ring of a met pair between faces that keep their place, where
/// the solid records the edge smooth), and otherwise an ordinary point of the branch, which may leave the image
/// across the old edge. None for a place whose images differ and do not meet in the plane across it, or at which the
/// carrier has no direction of the edge, unless it is followed. With the points the room the edge needs beside it: the
/// longest distance by which an image moves one of its places ([`PlaceImages::along`]).
///
/// # Cost
/// Per place the images of both faces and how each carries the edge ([`Carried::at`]), and one point at three
/// distances where the images differ; for an edge of two offsets without any, the steps of [`MeetingPoint::followed`]
/// for the middle place, and for each other place between the ends where the middle one has a point.
pub(super) fn beside(
    edge: EdgeRef<'_>,
    [first, second]: [LaneRef<'_>; 2],
    [a, b]: [&Moving; 2],
) -> (Vec<Option<Beside>>, f64) {
    let (images, room) = PlaceImages::along(edge, [first, second], [a, b]);
    let carried: Vec<Carried> = images
        .iter()
        .map(|images| Carried::at(images, [first, second], [a, b], room))
        .collect();
    let carrier = Carried::carrier(&carried);
    let mut points: Vec<Option<Beside>> = images
        .iter()
        .zip(&carried)
        .enumerate()
        .map(|(k, (images, carried))| {
            let uv = images.uv;
            // Where both Faces take the same offset, an end shared up to the tolerance of
            // the Edge remains a contact if the two normals also agree over the displacement.
            let smooth = edge.is_smooth();
            let common_end =
                (k == 0 || k == EDGE_PLACES) && images.is_shared_touch(smooth, [a, b], room, edge.tolerance());
            if common_end || images.agree() {
                return Some(Beside {
                    position: images.points[0],
                    uv: [a.carry.point(uv[0]), b.carry.point(uv[1])],
                    tangent: common_end || images.touch(smooth, [a, b], room, LINEAR_RESOLUTION),
                    open: false,
                });
            }
            let across = Surface::Plane(Plane::across(
                images.points[carrier],
                carried.tangents[carrier]?,
                carried.normals[carrier],
            )?);
            let in_plane = AtDistance {
                surface: &across,
                distance: 0.0,
                near: Vec2::ZERO,
            };
            let found = MeetingPoint::beside_feet([a.side_at(uv[0]), b.side_at(uv[1]), in_plane]).ok()?;
            Some(Beside {
                position: found.position,
                uv: [found.feet[0], found.feet[1]],
                tangent: false,
                open: false,
            })
        })
        .collect();
    let follows = |image: &Moving| image.on_own && !matches!(image.surface, Surface::Blend(_));
    let interior = 1..EDGE_PLACES;
    let lost = points[interior.clone()].iter().flatten().all(|place| place.tangent);
    if lost && follows(a) && follows(b) {
        let followed = |k: usize| {
            let uv = images[k].uv;
            let place = edge.curve().eval(part_bound(edge.t0(), edge.t1(), EDGE_PLACES, k));
            let (position, uv) = MeetingPoint::followed([a.side_at(uv[0]), b.side_at(uv[1])], place).ok()?;
            Some(Beside {
                position,
                uv,
                tangent: false,
                open: false,
            })
        };
        let middle = EDGE_PLACES / 2;
        if points[middle].is_none() {
            points[middle] = followed(middle);
        }
        if points[middle].is_some() {
            for k in interior.filter(|&k| k != middle) {
                points[k] = points[k].or_else(|| followed(k));
            }
        }
    }
    (points, room)
}

/// The points of the new curve of `edge`, of the kind [`EdgeKind::Bisector`], at its places ([`EDGE_PLACES`] parts with
/// both ends): the crossing of the offsets as far as it is determined there
/// ([`BisectorCurve::crossing`](pm_geometric_algorithms::BisectorCurve::crossing)), with their feet on the base
/// surfaces of the faces `moving` of its lanes `lanes`, and whether it is open there ([`Beside::open`]); with the room
/// the edge needs beside its images: how far the two images of a place lie apart at most. None for a place without such
/// a point.
///
/// # Cost
/// How far the faces part ([`parted_by`]), and per place a point of the curve, two images, and how open the crossing is
/// ([`is_open_at`]).
pub(super) fn on_bisector(
    edge: EdgeRef<'_>,
    lanes: [LaneRef<'_>; 2],
    moving: [&Moving; 2],
) -> (Vec<Option<Beside>>, f64) {
    let curve = Moving::bisector(moving, lanes.map(|lane| lane.pcurve()));
    let known = parted_by(edge);
    let mut room = 0.0;
    let points = (0..=EDGE_PLACES)
        .map(|k| {
            let t = part_bound(edge.t0(), edge.t1(), EDGE_PLACES, k);
            let images = [0, 1].map(|k| moving[k].image_of(lanes[k].pcurve().eval(t)));
            room = lever(room, images[0].dist(images[1]));
            let (position, uv) = curve.crossing(t, open_sine(known))?;
            Some(Beside {
                position,
                uv,
                tangent: false,
                open: is_open_at(lanes, t, known),
            })
        })
        .collect();
    (points, room)
}

/// What is known of the edges of a skin before any new edge, by their IDs: what the corners at the vertices are found
/// from ([`corner_point`](super::corner::corner_point)).
///
/// Invariant: every edge of the skin has a kind, every sharp one its places; the grown curves are those of edges that
/// keep an image. Established by [`planned_around`](super::planned::planned_around).
#[derive(Clone, Copy)]
pub(super) struct KnownEdges<'a> {
    /// What becomes of each edge ([`edge_kinds`](super::kind::edge_kinds)).
    pub(super) kinds: &'a BTreeMap<EdgeId, EdgeKind>,
    /// The points of the new edge beside the places of each sharp edge ([`beside`]).
    pub(super) places: &'a BTreeMap<EdgeId, Vec<Option<Beside>>>,
    /// The curves of the edges grown across the end of their data so far, with those of their lanes in the order of
    /// the lanes of the edge ([`grown_until`](crate::extend::grown_until)).
    pub(super) grown: &'a BTreeMap<EdgeId, CurveContinuation>,
}

/// Whether the curves `a` reach over more of their parameter than `b`, both grown from the curves of one edge.
///
/// # Cost
/// Two domains.
pub(super) fn reaches_farther(a: &CurveContinuation, b: &CurveContinuation) -> bool {
    let length = |curves: &CurveContinuation| curves.curve.given().range.map_or(0.0, |range| range.hi() - range.lo());
    compare_parameters(length(a), length(b)) == Comparison::Greater
}

/// An edge with its curves as far as its image in a skin needs them: its own, or those grown across the end of its
/// data at one end or both.
#[derive(Clone, Copy)]
pub(super) struct Reaching<'w, 'a> {
    pub(super) edge: EdgeRef<'w>,
    pub(super) grown: Option<&'a CurveContinuation>,
}

impl Reaching<'_, '_> {
    /// The curve of the edge.
    pub(super) fn curve(&self) -> &Curve {
        self.grown.map_or(self.edge.curve(), |grown| &grown.curve)
    }

    /// The curve of `lane`, a lane of the edge, in the parameter plane of its face.
    ///
    /// # Cost
    /// O(lanes of the edge), at most two.
    pub(super) fn pcurve<'c>(&'c self, lane: LaneRef<'c>) -> &'c PCurve {
        let own = || self.edge.lanes().position(|of| of.id() == lane.id());
        match self.grown.zip(own()) {
            Some((grown, at)) => &grown.pcurves[at],
            None => lane.pcurve(),
        }
    }
}

#[cfg(test)]
mod tests {
    use pm_face_algorithms::prelude::*;
    use pm_numerics::Transform;
    use pm_topology::{FaceId, FaceRef, World};
    use std::f64::consts::TAU;

    use crate::skin_tests::{face_facing, lanes_between};

    use super::*;
    use crate::skin::image::FaceImage;

    /// The image of the face `face` moved by `motion` where it is `moved`, and the identity otherwise.
    fn moved_or_kept(face: FaceRef<'_>, moved: FaceId, motion: &Transform) -> FaceImage {
        if face.id() == moved {
            let image = face
                .surface()
                .set_image(motion, face.inner_point())
                .expect("the image of the surface");
            FaceImage::moved(image.surface)
        } else {
            FaceImage::identity()
        }
    }

    #[test]
    fn an_edge_is_carried_by_the_face_whose_image_of_it_stays_on_the_image_of_the_other() {
        // The side y = 0 of the block 20 × 10 × 10 turned about the vertical through (10, 0, 5), the top at rest:
        // their edge ran along x, and the new one runs in the turned plane, after a quarter turn along y in the plane
        // x = 10. The side carries each place of the edge to a point of the new edge, the tangent to its direction;
        // the top keeps the place, which the turned side has left, and a tangent that runs out of the turned side.
        // Offsets of both faces are the general case of old: both carry the edge within the plane across it, and the
        // first does.
        let mut world = World::new();
        let body = crate::boolean_tests::block(&mut world, 1, Vec3::ZERO, Vec3::new(20.0, 10.0, 10.0));
        let (side, top) = (face_facing(&world, body, -Vec3::Y), face_facing(&world, body, Vec3::Z));
        let lanes = lanes_between(&world, side, top);
        let edge = lanes[0].edge();
        let of_side = lanes
            .iter()
            .position(|lane| lane.face().id() == side)
            .expect("a lane of the side");
        let pivot = Vec3::new(10.0, 0.0, 5.0);
        for angle in [0.3, TAU / 4.0, 2.0, 3.0 * TAU / 4.0] {
            let turn = Transform::from_rotation_about(pivot, Vec3::Z, angle);
            let turned_normal = turn.apply_direction(-Vec3::Y);
            let moving = lanes.map(|lane| Moving::of(lane.face(), &moved_or_kept(lane.face(), side, &turn)));
            let (images, room) = PlaceImages::along(edge, lanes, [&moving[0], &moving[1]]);
            let carried: Vec<Carried> = images
                .iter()
                .map(|images| Carried::at(images, lanes, [&moving[0], &moving[1]], room))
                .collect();
            assert_eq!(Carried::carrier(&carried), of_side, "{angle}");
            for (images, carried) in images.iter().zip(&carried) {
                let old = edge
                    .curve()
                    .derivatives(images.t, 1)
                    .at(1)
                    .normalized()
                    .expect("a tangent");
                let by_side = carried.tangents[of_side].expect("the side carries the edge");
                let by_top = carried.tangents[1 - of_side].expect("the top carries the edge");
                assert!(by_side.coincides(turn.apply_direction(old), 1e-12), "{by_side:?}");
                assert!(by_top.coincides(old, 1e-12), "{by_top:?}");
                let leaves = carried.leaves.map(|leaves| leaves.expect("a direction on both"));
                assert!(leaves[of_side].abs() < 1e-9, "{leaves:?}");
            }
            // Every place has its point: the image of the place under the side, which lies on the new edge, in
            // the turned plane at the height of the top.
            let (points, _) = beside(edge, lanes, [&moving[0], &moving[1]]);
            for (images, point) in images.iter().zip(&points) {
                let point = point.expect("a point beside the place").position;
                let expected = images.points[of_side];
                assert!(point.coincides(expected, 1e-9), "{angle}: {point:?} {expected:?}");
                assert!((point - pivot).dot(turned_normal).abs() < 1e-9 && (point.z - 10.0).abs() < 1e-9);
            }
        }
        let moving = lanes.map(|lane| Moving::of(lane.face(), &FaceImage::offset(2.0)));
        let (images, room) = PlaceImages::along(edge, lanes, [&moving[0], &moving[1]]);
        let carried: Vec<Carried> = images
            .iter()
            .map(|images| Carried::at(images, lanes, [&moving[0], &moving[1]], room))
            .collect();
        assert_eq!(Carried::carrier(&carried), 0);
        let (points, _) = beside(edge, lanes, [&moving[0], &moving[1]]);
        for (images, point) in images.iter().zip(&points) {
            let expected = edge.curve().eval(images.t) + Vec3::new(0.0, -2.0, 2.0);
            let point = point.expect("a point beside the place");
            assert!(
                point.position.coincides(expected, 1e-9),
                "{:?} {expected:?}",
                point.position
            );
        }
    }

    #[test]
    fn an_edge_moves_with_the_face_that_is_shifted_along_the_one_that_stays() {
        // The side of the column of radius 5 shifted by 15 across its axis, its end at rest: the circle between them
        // moves with the side, three radii beside where it was. Both faces carry the tangent alike; the side carries
        // each place onto the end, the end keeps places the shifted side has left. The planes across the old circle,
        // through its old axis, miss the new one at most places.
        let mut world = World::new();
        let body = crate::boolean_tests::column(&mut world, 1, 0.0, 0.0, 5.0, 0.0, 10.0);
        let side = world
            .body(body)
            .faces()
            .find(|face| matches!(face.surface(), Surface::Cylinder(_)))
            .expect("the side")
            .id();
        let end = face_facing(&world, body, Vec3::Z);
        let lanes = lanes_between(&world, side, end);
        let edge = lanes[0].edge();
        let of_side = lanes
            .iter()
            .position(|lane| lane.face().id() == side)
            .expect("a lane of the side");
        let by = Vec3::new(15.0, 0.0, 0.0);
        let shift = Transform::from_translation(by);
        let moving = lanes.map(|lane| Moving::of(lane.face(), &moved_or_kept(lane.face(), side, &shift)));
        let (images, room) = PlaceImages::along(edge, lanes, [&moving[0], &moving[1]]);
        let carried: Vec<Carried> = images
            .iter()
            .map(|images| Carried::at(images, lanes, [&moving[0], &moving[1]], room))
            .collect();
        assert_eq!(Carried::carrier(&carried), of_side);
        let (points, _) = beside(edge, lanes, [&moving[0], &moving[1]]);
        for (images, point) in images.iter().zip(&points) {
            let expected = edge.curve().eval(images.t) + by;
            let point = point.expect("a point beside the place");
            assert!(
                point.position.coincides(expected, 1e-9),
                "{:?} {expected:?}",
                point.position
            );
        }
    }

    #[test]
    fn the_carrier_of_an_edge_is_the_face_that_leaves_the_other_image_least() {
        // The places of an edge by how far each face leaves the image of the other with it: the largest over the
        // places decides, alike within the resolution is the first, and a face without a direction at a place does
        // not carry the edge.
        let place = |tangents: [Option<Vec3>; 2], leaves: [Option<f64>; 2]| Carried {
            tangents,
            normals: [Vec3::Y, Vec3::Z],
            leaves,
        };
        let both = [Some(Vec3::X), Some(Vec3::X)];
        let leaving = |first: f64, second: f64| place(both, [Some(first), Some(second)]);
        assert_eq!(Carried::carrier(&[leaving(0.0, 3.0), leaving(0.0, 1.0)]), 0);
        assert_eq!(Carried::carrier(&[leaving(2.0, 0.0), leaving(0.0, 0.5)]), 1);
        // The largest over the places, not the sum: 2 against 1.5 at their worst.
        assert_eq!(
            Carried::carrier(&[leaving(2.0, 1.5), leaving(0.0, 1.5), leaving(0.0, 1.5)]),
            1
        );
        assert_eq!(Carried::carrier(&[leaving(1.0, 1.0)]), 0);
        assert_eq!(Carried::carrier(&[leaving(1.0, 1.0 - LINEAR_RESOLUTION / 2.0)]), 0);
        let only_second = place([None, Some(Vec3::X)], [None, Some(4.0)]);
        assert_eq!(Carried::carrier(&[leaving(0.0, 9.0), only_second]), 1);
        let only_first = place([Some(Vec3::X), None], [Some(4.0), None]);
        assert_eq!(Carried::carrier(&[leaving(9.0, 0.0), only_first]), 0);
        let neither = place([None, None], [None, None]);
        assert_eq!(Carried::carrier(&[leaving(9.0, 0.0), neither]), 0);
    }
}
