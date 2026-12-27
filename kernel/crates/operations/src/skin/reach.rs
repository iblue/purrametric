//! How far the images of the faces of a solid go on beyond their faces ([`reaches`]): up to the points at which each
//! meets those beside it, over the edges and at the vertices.

use pm_geometric_algorithms::{AtDistance, MeetingPoint};
use pm_geometry::{CurveEval, Plane, Surface};
use pm_numerics::{Vec2, Vec3, larger_exact, part_bound};
use pm_oriented_geometry::prelude::*;
use pm_topology::{EdgeId, EdgeRef, FaceId, VertexId, VertexRef, World};
use std::collections::{BTreeMap, BTreeSet};

use super::EDGE_PLACES;
use super::beside::beside;
use super::lanes::{lanes_in, place_of};
use super::moving::Moving;
use super::rim::{NEAR, Rim};

/// How many of the largest distances a point may lie from the place whose images meet there: farther, the images are
/// all but parallel and meet, if at all, where nothing of the solid is near.
const FARTHEST: f64 = 100.0;

/// How far beyond its face each of the images `moving` of the faces of `index` goes on (the place of each), which are
/// all faces of a solid and go out of it (`outward`) or into it: the distance of the farthest of the points up to which
/// it does from the place of the face it lies beside. It goes on over an edge at which
///
/// | the image of the face across | up to |
/// |---|---|
/// | parts from it as they go | where the two meet |
/// | goes less far | that image |
/// | is turned inside out or has shrunk to a line or a point | the image of the face behind that one ([`Rim::behind_turned`]) |
///
/// and at the ends of such an edge up to where three images meet. 0 where it goes on over no edge; infinite where it
/// parts from another and is not met within [`FARTHEST`].
///
/// # Cost
/// Per edge [`EDGE_PLACES`] + 1 points at three distances, per vertex of n faces beside which an image goes on
/// n·(n − 1)·(n − 2) / 6.
pub(super) fn reaches(world: &World, index: &BTreeMap<FaceId, usize>, moving: &[Moving], outward: bool) -> Vec<f64> {
    let farther = |a: f64, b: f64| larger_exact(a, b, "distances as given; a tie changes nothing");
    let mut reaching = Reaching {
        index,
        moving,
        outward,
        room: moving
            .iter()
            .fold(0.0, |room, moving| farther(room, moving.distance.abs())),
        far: vec![0.0; moving.len()],
        growing: BTreeSet::new(),
        behind: BTreeMap::new(),
    };
    let mut edges: BTreeSet<EdgeId> = BTreeSet::new();
    for edge in index.keys().flat_map(|&face| world.face(face).edges()) {
        if edges.insert(edge.id()) {
            reaching.take_edge(edge);
        }
    }
    let vertices: BTreeSet<VertexId> = reaching.growing.iter().map(|&(_, vertex)| vertex).collect();
    for vertex in vertices {
        reaching.take_vertex(world.vertex(vertex));
    }
    reaching.far
}

/// The images of a solid while it is told how far they go on ([`reaches`]).
struct Reaching<'a> {
    index: &'a BTreeMap<FaceId, usize>,
    moving: &'a [Moving],
    outward: bool,
    /// The largest distance an image goes.
    room: f64,
    /// Per image how far it goes on, as far as the edges and vertices taken tell.
    far: Vec<f64>,
    /// The images that go on over an edge, with the vertices of that.
    growing: BTreeSet<(usize, VertexId)>,
    /// Per vertex the images that come behind one turned inside out over an edge there, with the parameters of a place
    /// of their faces near it.
    behind: BTreeMap<VertexId, Vec<(usize, Vec2)>>,
}

impl Reaching<'_> {
    /// Takes the distance of the point `met` from the place `at` of the face of the image `k` it lies beside, unless it
    /// lies beyond [`FARTHEST`]: whether it does not.
    fn takes(&mut self, k: usize, met: Vec3, at: Vec3) -> bool {
        let is_near = met.coincides(at, FARTHEST * self.room);
        if is_near {
            self.far[k] = larger_exact(
                self.far[k],
                met.dist(at),
                "the farther of two points as measured; a tie changes nothing",
            );
        }
        is_near
    }

    /// Takes how far the images of the two faces of `edge` go on over it.
    fn take_edge(&mut self, edge: EdgeRef<'_>) {
        let lanes = lanes_in(edge, self.index);
        let &[a, b] = lanes.as_slice() else {
            return;
        };
        let of = [a, b].map(|lane| self.index[&lane.face().id()]);
        if of[0] == of[1] {
            return;
        }
        let (points, _) = beside(edge, [a, b], of.map(|k| &self.moving[k]));
        for (place, point) in points.iter().enumerate() {
            let t = part_bound(edge.t0(), edge.t1(), EDGE_PLACES, place);
            let at = edge.curve().eval(t);
            for (side, lane) in [a, b].into_iter().enumerate() {
                let (k, other) = (of[side], &self.moving[of[1 - side]]);
                let Some(rim) = Rim::at(lane, t) else {
                    continue;
                };
                if rim.is_turned_across(other.distance) {
                    self.take_behind(k, &rim);
                    continue;
                }
                let parts = rim.opens(self.outward);
                if parts || other.goes_less_far_than(&self.moving[k]) {
                    self.growing.extend(edge.vertices().map(|vertex| (k, vertex.id())));
                    let is_met = point.as_ref().is_some_and(|point| self.takes(k, point.position, at));
                    if parts && !is_met {
                        self.far[k] = f64::INFINITY;
                    }
                }
            }
        }
    }

    /// Takes how far the image `k` goes on over the edge of its face at `rim`, where that of the face across is turned
    /// inside out or has shrunk to a line or a point.
    fn take_behind(&mut self, k: usize, rim: &Rim<'_>) {
        let (index, moving) = (self.index, self.moving);
        let (image, uv) = (&moving[k], rim.uv());
        let tangent = rim.lane.edge().tangent(rim.t);
        let Some(across) = Plane::across(rim.at, tangent, image.normal_of(uv)).map(Surface::Plane) else {
            return;
        };
        let in_plane = AtDistance {
            surface: &across,
            distance: 0.0,
            near: Vec2::ZERO,
        };
        let distance = |face: FaceId| moving[index[&face]].distance;
        // A little past the image: from the centre of a round every place of it is equally far.
        let Some(forth) = image.displacement(uv).normalized() else {
            return;
        };
        for end in rim.behind_turned(image.image_of(uv) + forth * NEAR, &distance) {
            let Some(there) = end.across().filter(|_| !end.opens(self.outward)) else {
                continue;
            };
            let next = index[&there.lane.face().id()];
            let sides = [image.side_at(uv), moving[next].side_at(there.uv()), in_plane];
            if let Ok(met) = MeetingPoint::beside_feet(sides) {
                self.takes(k, met.position, rim.at);
            }
            let ends = rim.lane.edge().vertices();
            for vertex in ends.filter(|vertex| vertex.point().coincides(rim.at, NEAR)) {
                self.growing.insert((k, vertex.id()));
                self.behind.entry(vertex.id()).or_default().push((next, there.uv()));
            }
        }
    }

    /// Takes how far the images that go on over an edge at `vertex` do so there: up to the points at which every three
    /// of the images of the faces at the vertex and of those behind them meet.
    fn take_vertex(&mut self, vertex: VertexRef<'_>) {
        let mut here = self.behind.remove(&vertex.id()).unwrap_or_default();
        for lane in vertex.edges().flat_map(|edge| lanes_in(edge, self.index)) {
            for (entering, end) in [(false, lane.start_vertex()), (true, lane.end_vertex())] {
                if end.is_some_and(|end| end.id() == vertex.id()) {
                    here.push((self.index[&lane.face().id()], place_of(lane, entering)));
                }
            }
        }
        let mut seen = BTreeSet::new();
        here.retain(|&(k, _)| seen.insert(k));
        for (i, &a) in here.iter().enumerate() {
            for (j, &b) in here.iter().enumerate().skip(i + 1) {
                for &c in &here[j + 1..] {
                    let three = [a, b, c];
                    let grows = three.map(|(k, _)| self.growing.contains(&(k, vertex.id())));
                    if !grows.contains(&true) {
                        continue;
                    }
                    let Ok(met) = MeetingPoint::beside_feet(three.map(|(k, uv)| self.moving[k].side_at(uv))) else {
                        continue;
                    };
                    for ((k, _), _) in three.into_iter().zip(grows).filter(|&(_, grows)| grows) {
                        self.takes(k, met.position, vertex.point());
                    }
                }
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use pm_geometry::{BlendSection, Law};
    use pm_numerics::sqrt;
    use pm_topology::{BodyId, FaceRef};

    use super::*;
    use crate::boolean_tests::block;
    use crate::local::tests::{blended, edge};
    use crate::skin::FaceImage;

    /// How far the image of each face of `body` goes on where every face goes to its `distance`, by the middle of the
    /// box of the face.
    fn reaches_of(world: &World, body: BodyId, distance: &dyn Fn(FaceRef<'_>) -> f64) -> Vec<(Vec3, f64)> {
        let faces: Vec<FaceId> = world.body(body).faces().map(|face| face.id()).collect();
        let index = faces.iter().enumerate().map(|(k, &face)| (face, k)).collect();
        let moving: Vec<Moving> = faces
            .iter()
            .map(|&face| Moving::of(world.face(face), &FaceImage::offset(distance(world.face(face)))))
            .collect();
        let outward = moving.iter().any(|moving| moving.distance > 0.0);
        let middle = |&face: &FaceId| world.face(face).space_box().center();
        faces
            .iter()
            .map(middle)
            .zip(reaches(world, &index, &moving, outward))
            .collect()
    }

    /// The reach told of the face whose box has its middle at `at`.
    fn reach_at(reaches: &[(Vec3, f64)], at: [f64; 3]) -> f64 {
        let [x, y, z] = at;
        let found = reaches
            .iter()
            .find(|(middle, _)| middle.dist(Vec3::new(x, y, z)) < 1e-9);
        found.unwrap_or_else(|| panic!("no face at {at:?}: {reaches:?}")).1
    }

    #[test]
    fn an_image_goes_on_over_the_edges_at_which_it_parts_from_another_or_passes_it() {
        let mut world = World::new();
        let body = block(&mut world, 1, Vec3::ZERO, Vec3::new(20.0, 20.0, 10.0));
        let top = [10.0, 10.0, 10.0];
        // Out of the solid every image goes on up to its corners, into it none does.
        let out = reaches_of(&world, body, &|_| 2.0);
        assert!(out.iter().all(|&(_, far)| (far - sqrt(12.0)).abs() < 1e-9), "{out:?}");
        let into = reaches_of(&world, body, &|_| -2.0);
        assert!(into.iter().all(|&(_, far)| far == 0.0), "{into:?}");
        // Below a top that stays the images of the sides go on up to its plane, at its corners up to where two of them
        // meet in it.
        let is_top = |face: FaceRef<'_>| face.space_box().min.z > 9.0;
        let open = reaches_of(&world, body, &|face| if is_top(face) { 0.0 } else { -2.0 });
        let side = reach_at(&open, [0.0, 10.0, 5.0]);
        assert!(
            (side - sqrt(8.0)).abs() < 1e-9 && reach_at(&open, top) == 0.0,
            "{open:?}"
        );
    }

    #[test]
    fn an_image_goes_on_past_a_round_turned_inside_out_up_to_the_face_behind_it() {
        // A round of radius 2 between the front, which is open, and the left side; walls of 3 inside.
        let mut world = World::new();
        let body = block(&mut world, 1, Vec3::ZERO, Vec3::new(20.0, 20.0, 10.0));
        let upright = edge(&world, body, Vec3::ZERO, Vec3::new(0.0, 0.0, 10.0));
        blended(&mut world, body, &[upright], BlendSection::circular(Law::Constant(2.0)));
        let is_front = |face: FaceRef<'_>| face.space_box().max.y < 1e-9;
        let left = [0.0, 11.0, 5.0];
        // The image of the left side ends at the plane of the front, 2 beside its edge and 3 above it, and at the ends
        // of that edge at the image of the top or the bottom, 3 inside.
        let open = reaches_of(&world, body, &|face| if is_front(face) { 0.0 } else { -3.0 });
        assert!((reach_at(&open, left) - sqrt(9.0 + 4.0 + 9.0)).abs() < 1e-9, "{open:?}");
        // Likewise with walls of 2, at which the image of the round has shrunk to its axis.
        let even = reaches_of(&world, body, &|face| if is_front(face) { 0.0 } else { -2.0 });
        assert!((reach_at(&even, left) - sqrt(4.0 + 4.0 + 4.0)).abs() < 1e-9, "{even:?}");
        // Before the centre of the round its image is there and nothing goes on past it.
        let thin = reaches_of(&world, body, &|face| if is_front(face) { 0.0 } else { -1.5 });
        assert_eq!(reach_at(&thin, left), 0.0);
        // Where the front moves alike the image of the left side ends at that of the front, 1 beside its edge.
        let closed = reaches_of(&world, body, &|_| -3.0);
        assert!(
            (reach_at(&closed, left) - sqrt(9.0 + 1.0 + 9.0)).abs() < 1e-9,
            "{closed:?}"
        );
    }
}
