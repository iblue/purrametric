//! How far the images of the faces of a solid or of a sheet go on beyond their faces ([`Reach`]): up to the points at
//! which each meets those beside it, over the edges and at the vertices. What a skin has of an image lies no farther
//! out, and where nothing is left of it there either the face is used up ([`used_up`]).

use pm_geometric_algorithms::prelude::*;
use pm_geometric_algorithms::{AtDistance, MeetingPoint};
use pm_geometry::{CurveEval, Plane, Surface};
use pm_numerics::{Box2, Vec2, Vec3, compare_exact, larger_exact, part_bound};
use pm_oriented_geometry::prelude::*;
use pm_topology::{EdgeId, EdgeRef, FaceId, FaceRef, LaneId, VertexId, VertexRef, World};
use std::cmp::Ordering;
use std::collections::{BTreeMap, BTreeSet};

use super::EDGE_PLACES;
use super::beside::beside;
use super::lanes::{lanes_in, place_of};
use super::moving::{Moving, largest_distance};
use super::needed::whole_domain;
use super::rim::{NEAR, Rim, goes_outward};

/// How many of the largest distances a point may lie from the place whose images meet there: farther, the images are
/// all but parallel and meet, if at all, where nothing of the solid is near.
pub(super) const FARTHEST: f64 = 100.0;

/// The point at which the image of a face meets another one beside a place of an edge of the face.
#[derive(Clone, Copy, Debug)]
pub(super) struct Foot {
    /// (u, v) of its foot on the base surface of the image.
    pub(super) uv: Vec2,
    /// Whether the images touch there, in the image of the place itself: the faces are tangent at it, and neither image
    /// goes on beyond it.
    pub(super) touches: bool,
}

/// How far the image of a face goes on beyond the face, and the points at which it meets those of the faces beside the
/// face, as their feet on the base surface of the image.
#[derive(Clone, Debug, Default)]
pub(super) struct Reach {
    /// Per lane of the face with another face across, beside each of the [`EDGE_PLACES`] + 1 places of its edge, in the
    /// order of the edge, the foot of the point at which the images of the two are met; that with the image of the face
    /// behind the one across where that one is turned inside out ([`Reach::of_solid`]).
    pub(super) lanes: BTreeMap<LaneId, [Option<Foot>; EDGE_PLACES + 1]>,
    /// The feet of the points at which the image meets those of two other faces at a vertex of the face, with the
    /// vertex.
    pub(super) corners: Vec<(VertexId, Vec2)>,
    /// The distance of the farthest of the points up to which the image goes on from the place of the face it lies
    /// beside. It goes on over an edge at which
    ///
    /// | the image of the face across | up to |
    /// |---|---|
    /// | parts from it as they go | where the two meet |
    /// | goes less far | that image |
    /// | is turned inside out or has shrunk to a line or a point | the image of the face behind that one ([`Rim::behind_turned`]) |
    ///
    /// and at the ends of such an edge up to where three images meet. 0 where it goes on over no edge; infinite where
    /// it parts from another and is not met within [`FARTHEST`].
    pub(super) far: f64,
}

impl Reach {
    /// The reaches of the images `moving` of the faces of `index` (the place of each), as far as the edges of the faces
    /// `faces` among them tell. What an image does over a face turned inside out is not told: it is taken as met by the
    /// image of that one.
    ///
    /// # Cost
    /// Per edge [`EDGE_PLACES`] + 1 points at three distances, per vertex of n faces n·(n − 1)·(n − 2) / 6.
    pub(super) fn of(
        world: &World,
        faces: &[FaceId],
        index: &BTreeMap<FaceId, usize>,
        moving: &[Moving],
    ) -> Vec<Reach> {
        Reaching::new(index, moving, false).over(world, faces)
    }

    /// The reaches of the images `moving` of the faces of `index` (the place of each), all faces of a solid, which go
    /// out of it or into it. Where the image of the face across an edge is turned inside out that of the face goes on
    /// past it up to the one behind it.
    ///
    /// # Cost
    /// That of [`Reach::of`] for all faces, and per place beside a face turned inside out that of
    /// [`Rim::behind_turned`] and a point at three distances.
    pub(super) fn of_solid(world: &World, index: &BTreeMap<FaceId, usize>, moving: &[Moving]) -> Vec<Reach> {
        let faces: Vec<FaceId> = index.keys().copied().collect();
        Reaching::new(index, moving, true).over(world, &faces)
    }

    /// All feet.
    pub(super) fn feet(&self) -> impl Iterator<Item = Vec2> {
        let beside = self.lanes.values().flatten().flatten().map(|foot| foot.uv);
        beside.chain(self.corners.iter().map(|&(_, foot)| foot))
    }

    /// Takes the distance of the point `met` from the place `at` of the face it lies beside.
    fn takes(&mut self, met: Vec3, at: Vec3) {
        self.far = larger_exact(
            self.far,
            met.dist(at),
            "the farther of two points as measured; a tie changes nothing",
        );
    }

    /// The box of the parameters of the base surface of `moving`, the image of `face`, over which the image can bound a
    /// skin: that of the face, and what the image grows by beyond an edge at which it and that of the face across part
    /// as they go ([`Rim::opens`]), up to where the two meet, and at the ends of such an edge up to where three do.
    ///
    /// # Cost
    /// O(lanes of the face and the points held).
    pub(super) fn grown(&self, face: FaceRef<'_>, moving: &Moving) -> Box2 {
        let mut region = moving.own;
        let Some(outward) = goes_outward(moving.distance) else {
            return region;
        };
        let mut corners = BTreeSet::new();
        for lane in face.lanes() {
            let edge = lane.edge();
            for (place, foot) in self.lanes.get(&lane.id()).into_iter().flatten().enumerate() {
                let t = part_bound(edge.t0(), edge.t1(), EDGE_PLACES, place);
                if Rim::at(lane, t, moving.distance.abs()).is_some_and(|rim| rim.opens(outward)) {
                    region = foot.map_or(region, |foot| region.union(&Box2::from_point(foot.uv)));
                    corners.extend(edge.vertices().map(|vertex| vertex.id()));
                }
            }
        }
        self.corners
            .iter()
            .filter(|(vertex, _)| corners.contains(vertex))
            .fold(region, |region, &(_, foot)| region.union(&Box2::from_point(foot)))
    }

    /// Whether nothing is left of the image `moving` of `face`: its base surface is turned inside out by the distance
    /// everywhere over the face, and over all the image grows by beyond it ([`Reach::grown`]).
    pub(super) fn leaves_nothing(&self, face: FaceRef<'_>, moving: &Moving) -> bool {
        moving.surface.inverted_over(moving.signed, self.grown(face, moving))
    }
}

/// The images of faces while it is told how far they go on ([`Reach`]).
struct Reaching<'a> {
    index: &'a BTreeMap<FaceId, usize>,
    moving: &'a [Moving],
    /// Whether the faces are all those of a solid and an image goes on past one turned inside out.
    goes_behind: bool,
    /// The largest distance an image goes.
    room: f64,
    /// Per image how far it goes on, as far as the edges and vertices taken tell.
    reaches: Vec<Reach>,
    /// The images that go on over an edge, with the vertices of that.
    growing: BTreeSet<(usize, VertexId)>,
    /// Per vertex the images that come behind one turned inside out over an edge there, with the parameters of a place
    /// of their faces near it.
    behind: BTreeMap<VertexId, Vec<(usize, Vec2)>>,
}

impl<'a> Reaching<'a> {
    fn new(index: &'a BTreeMap<FaceId, usize>, moving: &'a [Moving], goes_behind: bool) -> Reaching<'a> {
        Reaching {
            index,
            moving,
            goes_behind,
            room: largest_distance(moving),
            reaches: vec![Reach::default(); moving.len()],
            growing: BTreeSet::new(),
            behind: BTreeMap::new(),
        }
    }

    /// What the edges of `faces` tell, and the vertices of these edges.
    fn over(mut self, world: &World, faces: &[FaceId]) -> Vec<Reach> {
        let mut edges: BTreeSet<EdgeId> = BTreeSet::new();
        for edge in faces.iter().flat_map(|&face| world.face(face).edges()) {
            if edges.insert(edge.id()) {
                self.take_edge(edge);
            }
        }
        let vertices: BTreeSet<VertexId> = edges
            .iter()
            .flat_map(|&edge| world.edge(edge).vertices().map(|vertex| vertex.id()))
            .collect();
        for vertex in vertices {
            self.take_vertex(world.vertex(vertex));
        }
        self.reaches
    }

    /// Whether the point `met` is one at which images meet beside the place `at` of a face, no farther off than
    /// [`FARTHEST`] tells.
    fn is_near(&self, met: Vec3, at: Vec3) -> bool {
        met.coincides(at, FARTHEST * self.room)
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
            let met = point.as_ref().filter(|point| self.is_near(point.position, at));
            for (side, lane) in [a, b].into_iter().enumerate() {
                let (k, own, other) = (of[side], &self.moving[of[side]], &self.moving[of[1 - side]]);
                let rim = Rim::at(lane, t, self.room);
                if let Some(rim) = rim.filter(|rim| self.goes_behind && rim.is_turned_across(other.distance)) {
                    self.take_behind(k, place, &rim);
                    continue;
                }
                if let Some(point) = met {
                    self.reaches[k].lanes.entry(lane.id()).or_default()[place] = Some(Foot {
                        uv: point.uv[side],
                        touches: point.tangent,
                    });
                }
                let goes = goes_outward(own.distance).or(goes_outward(other.distance));
                let parts = goes.is_some_and(|outward| rim.is_some_and(|rim| rim.opens(outward)));
                if parts || other.goes_less_far_than(own) {
                    self.growing.extend(edge.vertices().map(|vertex| (k, vertex.id())));
                    match met {
                        Some(point) => self.reaches[k].takes(point.position, at),
                        None if parts => self.reaches[k].far = f64::INFINITY,
                        None => {}
                    }
                }
            }
        }
    }

    /// Takes how far the image `k` goes on over the edge of its face at `rim`, the place `place` of that, where the
    /// image of the face across is turned inside out or has shrunk to a line or a point: up to the farther of the
    /// images behind it, where there are two.
    fn take_behind(&mut self, k: usize, place: usize, rim: &Rim<'_>) {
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
        let mut farthest: Option<(f64, Vec2)> = None;
        // A little past the image: from the centre of a round every place of it is equally far.
        let Some(forth) = image.displacement(uv).normalized() else {
            return;
        };
        for end in rim.behind_turned(image.image_of(uv) + forth * NEAR, &distance) {
            let parts = |there: &Rim<'_>| {
                let own = distance(there.lane.face().id());
                goes_outward(own)
                    .or(goes_outward(image.distance))
                    .is_some_and(|outward| end.opens(outward))
            };
            let Some(there) = end.across().filter(|there| !parts(there)) else {
                continue;
            };
            let next = index[&there.lane.face().id()];
            let sides = [image.side_at(uv), moving[next].side_at(there.uv()), in_plane];
            let met = MeetingPoint::beside_feet(sides).ok();
            if let Some(met) = met.filter(|met| self.is_near(met.position, rim.at)) {
                self.reaches[k].takes(met.position, rim.at);
                let far = met.position.dist(rim.at);
                let is_farther = |(before, _): (f64, Vec2)| {
                    compare_exact(
                        far,
                        before,
                        "the farther of two points as measured; the first of two as far",
                    ) == Ordering::Greater
                };
                if farthest.is_none_or(is_farther) {
                    farthest = Some((far, met.feet[0]));
                }
            }
            let ends = rim.lane.edge().vertices();
            for vertex in ends.filter(|vertex| vertex.point().coincides(rim.at, NEAR)) {
                self.growing.insert((k, vertex.id()));
                self.behind.entry(vertex.id()).or_default().push((next, there.uv()));
            }
        }
        if let Some((_, uv)) = farthest {
            let foot = Foot { uv, touches: false };
            self.reaches[k].lanes.entry(rim.lane.id()).or_default()[place] = Some(foot);
        }
    }

    /// Takes the points at which every three of the images of the faces at `vertex` and of those behind them meet, and
    /// how far those of them that go on over an edge there do so.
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
                    let met = MeetingPoint::beside_feet(three.map(|(k, uv)| self.moving[k].side_at(uv))).ok();
                    let Some(met) = met.filter(|met| self.is_near(met.position, vertex.point())) else {
                        continue;
                    };
                    for ((k, _), foot) in three.into_iter().zip(met.feet) {
                        self.reaches[k].corners.push((vertex.id(), foot));
                        if self.growing.contains(&(k, vertex.id())) {
                            self.reaches[k].takes(met.position, vertex.point());
                        }
                    }
                }
            }
        }
    }
}

/// The faces among those of `index`, whose images are `moving` (the place of each), of whose image nothing is left
/// ([`Reach::leaves_nothing`]), in the order of `faces`, which are all of them. A cylinder has the same radius beyond
/// the face; a cone is wider there, and its image, gone over all of the face, can still bound the skin beyond the edge
/// at its wide end.
///
/// # Cost
/// O(1) per face; for one that is turned inside out over itself and not everywhere the points its edges go to.
pub(super) fn used_up(
    world: &World,
    faces: &[FaceId],
    index: &BTreeMap<FaceId, usize>,
    moving: &[Moving],
) -> Vec<FaceId> {
    let is_gone = |&face: &FaceId| {
        let k = index[&face];
        let image = &moving[k];
        image.surface.inverted_over(image.signed, image.own)
            && (image.surface.is_analytic() && image.surface.inverted_over(image.signed, whole_domain(&image.surface))
                || Reach::of(world, &[face], index, moving)[k].leaves_nothing(world.face(face), image))
    };
    faces.iter().copied().filter(is_gone).collect()
}

#[cfg(test)]
mod tests {
    use pm_face_algorithms::prelude::*;
    use pm_geometry::{BlendSection, Law};
    use pm_naming::Token;
    use pm_numerics::{cos, sqrt, tan};
    use pm_topology::BodyId;
    use std::f64::consts::{FRAC_PI_4, PI, TAU};

    use super::*;
    use crate::boolean_tests::block;
    use crate::local::tests::{blended, edge};
    use crate::prelude::*;
    use crate::skin::FaceImage;
    use crate::sweep_tests::{by_cell, polygon, y_axis};
    use crate::tests::{name, sheet};

    /// How far the image of each face of `body` goes on where every face goes to its `distance`, by the middle of the
    /// box of the face.
    fn reaches_of(world: &World, body: BodyId, distance: &dyn Fn(FaceRef<'_>) -> f64) -> Vec<(Vec3, f64)> {
        let faces: Vec<FaceId> = world.body(body).faces().map(|face| face.id()).collect();
        let index = faces.iter().enumerate().map(|(k, &face)| (face, k)).collect();
        let moving: Vec<Moving> = faces
            .iter()
            .map(|&face| Moving::of(world.face(face), &FaceImage::offset(distance(world.face(face)))))
            .collect();
        let middle = |&face: &FaceId| world.face(face).space_box().center();
        faces
            .iter()
            .map(middle)
            .zip(Reach::of_solid(world, &index, &moving))
            .map(|(middle, reach)| (middle, reach.far))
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

    /// A ring about y, 28 high from y = 0 on, its bore of radius 3.3 widened at the bottom by a chamfer to 4.05.
    fn chamfered(world: &mut World) -> BodyId {
        let corners = [(3.3, 28.0), (3.3, 0.75), (4.05, 0.0), (20.0, 0.0), (20.0, 28.0)];
        let profile = polygon(&corners.map(|(x, y)| Vec3::new(x, y, 0.0)));
        let sheet = sheet(world, std::slice::from_ref(&profile));
        world
            .revolve(sheet, &y_axis(), TAU, name(Token::Body, 2), by_cell)
            .expect("a ring")
    }

    /// The surfaces of the faces of the chamfered ring that are used up where every one goes to its `distance`.
    fn gone(distance: &dyn Fn(FaceRef<'_>) -> f64) -> Vec<Surface> {
        let mut world = World::new();
        let body = chamfered(&mut world);
        let faces: Vec<FaceId> = world.body(body).faces().map(|face| face.id()).collect();
        let index = faces.iter().enumerate().map(|(k, &face)| (face, k)).collect();
        let moving: Vec<Moving> = faces
            .iter()
            .map(|&face| Moving::of(world.face(face), &FaceImage::offset(distance(world.face(face)))))
            .collect();
        let gone = used_up(&world, &faces, &index, &moving);
        gone.into_iter()
            .map(|face| world.face(face).surface().clone())
            .collect()
    }

    #[test]
    fn a_cone_is_used_up_only_where_its_image_is_gone_beyond_the_edge_at_its_wide_end_too() {
        let holds_cone = |gone: &[Surface]| gone.iter().any(|surface| matches!(surface, Surface::Cone(_)));
        let holds_bore = |gone: &[Surface]| gone.iter().any(|surface| matches!(surface, Surface::Cylinder(_)));
        // Over the chamfer its image is gone once it has passed the axis at the wide end.
        let over_itself = 4.05 / cos(FRAC_PI_4);
        // Beyond its edge to the bottom it meets the image of the bottom on the line that halves the angle between the
        // two.
        let beyond = 4.05 / tan(PI / 8.0);
        for (thickness, cone_gone) in [
            (3.0, false),
            (over_itself + 0.01, false),
            (beyond - 0.01, false),
            (beyond + 0.01, true),
        ] {
            let gone = gone(&|_| thickness);
            assert_eq!(holds_cone(&gone), cone_gone, "by {thickness}");
            assert_eq!(holds_bore(&gone), thickness > 3.3, "by {thickness}");
        }
        // Where the bottom stays its plane ends the image before the edge, and nothing is left past the axis.
        let on_the_bottom = |thickness: f64| {
            move |face: FaceRef<'_>| {
                let at = face.point(face.inner_point());
                if at.y.abs() < 1e-9 { 0.0 } else { thickness }
            }
        };
        assert!(!holds_cone(&gone(&on_the_bottom(over_itself - 0.01))));
        assert!(holds_cone(&gone(&on_the_bottom(over_itself + 0.01))));
    }

    #[test]
    fn an_image_grows_beyond_the_edges_at_which_the_images_part_alone() {
        let mut world = World::new();
        let body = chamfered(&mut world);
        let faces: Vec<FaceId> = world.body(body).faces().map(|face| face.id()).collect();
        let index = faces.iter().enumerate().map(|(k, &face)| (face, k)).collect();
        let bottom = faces
            .iter()
            .position(|&face| world.face(face).point(world.face(face).inner_point()).y.abs() < 1e-9)
            .expect("a bottom");
        // Outwards the images part at both rims of the bottom, inwards at neither.
        for (distance, grows) in [(1.0, true), (-1.0, false)] {
            let moving: Vec<Moving> = faces
                .iter()
                .map(|&face| Moving::of(world.face(face), &FaceImage::offset(distance)))
                .collect();
            let reaches = Reach::of(&world, &faces, &index, &moving);
            let region = reaches[bottom].grown(world.face(faces[bottom]), &moving[bottom]);
            let own = moving[bottom].own;
            assert_eq!(
                region.max.x > own.max.x + 0.9,
                grows,
                "by {distance}: {region:?} against {own:?}"
            );
            assert!(region.contains(own.min) && region.contains(own.max));
        }
    }
}
