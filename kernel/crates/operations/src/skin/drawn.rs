//! Where the faces across a face of two edges that vanishes meet: a band between two rings, or a lens. Its two edges
//! are drawn into one new edge, which is sought on both faces beside the places of the two.

use pm_geometric_algorithms::prelude::*;
use pm_geometric_algorithms::{AtDistance, Hints, MeetingPoint, Orientation, PROJECTION_TARGET, SearchRegion};
use pm_geometry::{CurveEval, PCurveEval, Plane, Surface, SurfaceEval};
use pm_numerics::{
    Box2, Box3, Comparison, LINEAR_RESOLUTION, MODEL_EXTENT, Vec2, Vec3, classify, floored_tolerance, larger_tolerance,
    part_bound,
};
use pm_oriented_geometry::prelude::*;
use pm_topology::{BlendKind, Direction, LaneRef};
use std::cmp::Ordering;

use super::EDGE_PLACES;
use super::beside::Beside;
use super::edge::lever;
use super::kind::PlaceImages;
use super::loops::{SideLane, side_of};
use super::moving::Moving;
use super::needed::{Needed, face_plan, search_region, whole_domain};
use super::plan::FacePlan;
use super::rim::{Rim, goes_outward};

/// The side of a displaced Lane on which its Face, a support of a vanished one, meets the other support.
/// Established from the two contacts and their offsets by [`MeetingSide::of`].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) enum MeetingSide {
    /// The Face grows over the vanished Face.
    Beyond,
    /// The offset has passed the centres of a round or a lens has passed an opening. Both supports lose a strip.
    Inside,
    /// The Face grows or loses a strip: the other support goes farther than it and, over an Edge at which their images
    /// do not part, has come over the vanished Face to its Lane or past it.
    Either,
}

impl MeetingSide {
    /// Indices of the plane bounding the lens and its tangent round. The plane either
    /// stays at the opening or moves inward by the same thickness as the round.
    pub(super) fn at_opening(lanes: [LaneRef<'_>; 2], moving: [&Moving; 2]) -> Option<(usize, usize)> {
        let round = usize::from(lanes[0].blend_side().is_none());
        let cap = 1 - round;
        ((moving[cap].identity || moving[cap].shares_offset(moving[round]))
            && matches!(moving[cap].surface, Surface::Plane(_))
            && moving[round].on_own
            && classify(moving[round].distance, LINEAR_RESOLUTION) == Comparison::Less
            && lanes[round].blend_side().is_some()
            && lanes[round].edge().is_smooth())
        .then_some((cap, round))
    }

    /// The sides for the two `lanes`, whose Faces go to the images `a` and `b`.
    ///
    /// A vanished lens at a planar opening leaves the round and the plane cutting
    /// into one another. At the radius of a constant round the two contact images meet on the locus of
    /// centres. Past the radius the sharp intersection trims both supports. Where one support goes less far than the
    /// other ([`Moving::goes_less_far_than`]), as at an opening, the other one grows over the vanished Face and trims
    /// it wherever it comes to it: the side beside a round up to the plane of the opening. Over an Edge at which the
    /// images part it comes to nothing that is left of it: the end of a peg moved into the ball the peg stands on lies
    /// inside the ball.
    ///
    /// # Cost
    /// Two partner lookups. At most one inversion test on the Surface of the round, or the convexity of an Edge at
    /// [`EDGE_PLACES`] + 1 places.
    fn of(lanes: [LaneRef<'_>; 2], [a, b]: [&Moving; 2]) -> [Self; 2] {
        let [Some(first), Some(second)] = lanes.map(|lane| lane.partner()) else {
            return [Self::Beyond; 2];
        };
        let face = first.face();
        if face.id() == second.face().id() && face.lanes().count() == 2 && Self::at_opening(lanes, [a, b]).is_some() {
            return [Self::Inside; 2];
        }
        if face.id() == second.face().id()
            && let (Some(left), Some(right)) = (first.blend_side(), second.blend_side())
            && left != right
            && let Some(BlendKind::Section(section, _)) = face.blend()
            && let Some(radius) = section.constant_size()
            && a.shares_offset(b)
            && match pm_numerics::compare_with_tolerance(a.distance.abs(), radius, LINEAR_RESOLUTION) {
                Comparison::Less | Comparison::Within => false,
                Comparison::Greater => true,
            }
            && a.image.inverts(face)
        {
            return [Self::Inside; 2];
        }
        [(lanes[0], [a, b]), (lanes[1], [b, a])].map(|(lane, [own, other])| {
            if own.goes_less_far_than(other) && Self::closes_along(lane, other.distance) {
                Self::Either
            } else {
                Self::Beyond
            }
        })
    }

    /// Whether the images of the two Faces of the Edge of `lane` part at none of its places where one goes `distance`
    /// along its normals ([`Rim::opens`]).
    ///
    /// # Preconditions
    /// `distance` is not 0.
    fn closes_along(lane: LaneRef<'_>, distance: f64) -> bool {
        let outward = goes_outward(distance) == Some(true);
        let edge = lane.edge();
        (0..=EDGE_PLACES)
            .map(|place| part_bound(edge.t0(), edge.t1(), EDGE_PLACES, place))
            .all(|t| Rim::at(lane, t, distance.abs()).is_some_and(|rim| !rim.opens(outward)))
    }

    /// The direction of a Point from the Lane. Equal includes the Lane on either side.
    fn accepts(self, side: Ordering) -> bool {
        match side {
            Ordering::Less => self != Self::Inside,
            Ordering::Equal => true,
            Ordering::Greater => self != Self::Beyond,
        }
    }

    /// Whether a Point lies on the meeting side of the displaced Lane at `t`. Measure its
    /// displacement along the inward direction on the image. Keep the Point if the Lane
    /// does not resolve a direction or if the Point lies on the Lane within its tolerance.
    ///
    /// # Cost
    /// One tangent and one normal of the displaced Lane, and one evaluation of the image.
    fn reaches(self, lane: LaneRef<'_>, moving: &Moving, t: f64, uv: Vec2, point: Vec3, tol: f64) -> bool {
        let sense = match lane.direction() {
            Direction::Along => 1.0,
            Direction::Against => -1.0,
        };
        // The direction of the lane on the base surface at the image of the place.
        let Some(tangent) = moving.carried_tangent(lane, t, uv) else {
            return true;
        };
        let Some(into) = moving.normal_of(uv).cross(tangent * sense).normalized() else {
            return true;
        };
        match classify((point - moving.image_of(uv)).dot(into), tol) {
            Comparison::Less => self.accepts(Ordering::Less),
            Comparison::Within => true,
            Comparison::Greater => self.accepts(Ordering::Greater),
        }
    }

    /// Whether the image Point is on the meeting side of the ring, in the coordinates
    /// of the original Face. A Point on the ring within tolerance belongs to either side.
    ///
    /// # Cost
    /// One evaluation of the Surface and one projection onto the ring.
    fn at_ring(self, lane: LaneRef<'_>, plan: &FacePlan, uv: Vec2, tol: f64) -> bool {
        let at = plan.carry.frame().local(uv - plan.shift);
        let point = lane.face().surface().eval(at.x, at.y);
        self.accepts(side_of_ring(lane, point, tol))
    }
}

/// The points of the new edge between the faces across the two edges of a face of two edges that vanishes (a band
/// between two rings, a lens: [`Gaps`](super::gap::Gaps)), whose lanes on the two edges are `lanes` and whose images
/// are `moving`: per edge, beside each of its places ([`EDGE_PLACES`] parts with both ends), the point at the distances
/// of the two faces in the plane across the edge there, each with (u, v) of its feet on the base surfaces of the two
/// faces in the order of `lanes`. The foot on the face across the other edge is sought from that edge at its point
/// nearest to the place. A point counts only within the reach of both faces around the vanished face
/// ([`reach_around`]): the box of each with the feet of the places of the edge across from it, widened by the room.
/// Keep only the Points on the meeting side of their Lane. With the Points return the longest displacement of either
/// Edge. A place with no reachable Point gives none.
///
/// At a corner of a lens at which both edges end, the faces across them can be tangent: those a round lies between that
/// closes there in a point. No point problem finds their images there. They touch at the image of the corner
/// ([`PlaceImages::is_shared_touch`], within the tolerance of its vertex), and the new edge starts in that touch
/// ([`Beside::tangent`]). None of the other Points is a touch.
///
/// # Cost
/// Per place of each edge a projection onto the other edge, one point at three distances and the first derivatives of
/// the base surface of its face; per face the feet of the places of the edge across from it.
pub(super) fn drawn_beside(lanes: [LaneRef<'_>; 2], moving: [&Moving; 2]) -> ([Vec<Option<Beside>>; 2], f64) {
    let meets = MeetingSide::of(lanes, moving);
    let DrawnReach { places, room, reach } = DrawnReach::of(lanes, moving);
    let smooth = lanes.iter().all(|lane| lane.edge().is_smooth());
    let found = [0, 1].map(|k| {
        let ring = lanes[k].edge();
        // The vertex of a place at an end of this edge, where the other edge ends as well.
        let corner = |place: usize| {
            let end = match place {
                0 => ring.start(),
                EDGE_PLACES => ring.end(),
                _ => None,
            };
            end.filter(|v| lanes[1 - k].edge().vertices().any(|of_other| of_other.id() == v.id()))
        };
        places[k]
            .iter()
            .enumerate()
            .map(|(place, &(t, point, uv))| {
                if let Some(vertex) = corner(place) {
                    let images = PlaceImages::of_place(t, point, uv, moving);
                    if images.is_shared_touch(smooth, moving, room, vertex.tolerance()) {
                        return Some(Beside {
                            position: images.points[0],
                            uv: [0, 1].map(|face| moving[face].carry.point(uv[face])),
                            tangent: true,
                            open: false,
                        });
                    }
                }
                let across = Surface::Plane(Plane::across(
                    point,
                    ring.curve().derivatives(t, 1).at(1),
                    lanes[k].face().normal(uv[k]),
                )?);
                let in_plane = AtDistance {
                    surface: &across,
                    distance: 0.0,
                    near: Vec2::ZERO,
                };
                let sides = [moving[0].side_at(uv[0]), moving[1].side_at(uv[1]), in_plane];
                let found = MeetingPoint::at_distances(sides, point).ok()?;
                let feet = [found.feet[0], found.feet[1]];
                ((0..2).all(|face| moving[face].surface.region_holds(reach[face], feet[face]))
                    && meets[k].reaches(lanes[k], moving[k], t, uv[k], found.position, ring.tolerance()))
                .then_some(Beside {
                    position: found.position,
                    uv: feet,
                    tangent: false,
                    open: false,
                })
            })
            .collect()
    });
    (found, room)
}

/// Where the faces across the two edges of a face of two edges that vanishes (a band between two rings, a lens:
/// [`Gaps`](super::gap::Gaps)) are sought to meet.
///
/// Invariant: `places` holds per edge [`EDGE_PLACES`] + 1 places, both ends included; `room` is not negative.
/// Established by [`DrawnReach::of`].
struct DrawnReach {
    /// Per edge and place its parameter, its point and (u, v) of it on the faces across both edges, in the order of
    /// the lanes: on its own edge, and on the other edge where that lies nearest to the point.
    places: [Vec<(f64, Vec3, [Vec2; 2])>; 2],
    /// The longest distance by which the image of a face moves a place of either edge.
    room: f64,
    /// Per face across its reach around the vanished face ([`reach_around`]): its box with the feet of the places of
    /// the edge across from it, widened by the room.
    reach: [Box2; 2],
}

impl DrawnReach {
    /// The places, the room and the reach of the faces across the edges of the lanes `lanes`, whose images are
    /// `moving`.
    ///
    /// # Cost
    /// Per place of each edge a projection onto the other edge; per face the feet of the places of the edge across.
    fn of(lanes: [LaneRef<'_>; 2], moving: [&Moving; 2]) -> DrawnReach {
        let places: [Vec<(f64, Vec3, [Vec2; 2])>; 2] = [0, 1].map(|k| {
            let (own, other) = (lanes[k].edge(), lanes[1 - k].edge());
            (0..=EDGE_PLACES)
                .map(|place| {
                    let t = part_bound(own.t0(), own.t1(), EDGE_PLACES, place);
                    let point = own.curve().eval(t);
                    let near = other.curve().project(point, other.t0(), other.t1()).0;
                    let mut uv = [lanes[k].pcurve().eval(t), lanes[1 - k].pcurve().eval(near)];
                    if k == 1 {
                        uv.swap(0, 1);
                    }
                    (t, point, uv)
                })
                .collect()
        });
        let room = places.iter().flatten().fold(0.0, |most, (_, _, uv)| {
            lever(most, lever(moving[0].moves(uv[0]), moving[1].moves(uv[1])))
        });
        // Each face reaches over itself and the vanished face, to the places of the edge across from it.
        let reach = [0, 1].map(|k| {
            let across = places[1 - k]
                .iter()
                .map(|&(_, point, uv)| (point, moving[k].carry.point(uv[k])));
            reach_around(moving[k], across, room)
        });
        DrawnReach { places, room, reach }
    }
}

/// Whether the images of the faces across the two rings of a band that vanishes, whose lanes on the rings are `lanes`
/// and whose images are `moving`, meet on the expected side of both rings ([`MeetingSide`]).
/// The offsets of their base surfaces over their reaches
/// ([`DrawnReach`], [`face_plan`]) are intersected over those regions and the space both reach
/// ([`GeometricAlgorithmsSurface::intersect`]), to the tolerance of the rings and the deviation of the offsets. True
/// where the intersection has a point, or a branch with one of its places ([`EDGE_PLACES`] parts with both ends), that
/// lies on that side of both rings ([`MeetingSide::at_ring`]), or a region where they lie on each other facing the same
/// side: there they go on as one face across the rings. False where it has nothing else or the two reach no common
/// space. A region where they lie on each other facing opposite sides is nothing else: the rings have come to lie on
/// each other, and the two faces enclose nothing between them there, as where they have passed each other. None where
/// that is not known: an offset fails over its reach, the intersection fails, or it leaves a region undecided and finds
/// nothing that meets.
///
/// # Cost
/// That of [`DrawnReach::of`], the offset of each base surface over its reach, one intersection of two surfaces, and
/// per point and place of a branch two projections onto the rings.
pub(super) fn images_meet(lanes: [LaneRef<'_>; 2], moving: [&Moving; 2]) -> Option<bool> {
    let DrawnReach { reach, .. } = DrawnReach::of(lanes, moving);
    let plan = |k: usize| {
        let needed = Needed::over(reach[k]);
        face_plan(lanes[k].face().id(), moving[k], &needed).ok()
    };
    let (a, b) = (plan(0)?, plan(1)?);
    let Some(region) = search_region(&a, &b) else {
        return Some(false);
    };
    let tol = floored_tolerance(larger_tolerance(
        larger_tolerance(lanes[0].edge().tolerance(), lanes[1].edge().tolerance()),
        larger_tolerance(a.deviation, b.deviation),
    ));
    let found = a.surface.intersect(&b.surface, &region, &Hints::default(), tol).ok()?;
    let meets = MeetingSide::of(lanes, moving);
    let on_both =
        |uv_a: Vec2, uv_b: Vec2| meets[0].at_ring(lanes[0], &a, uv_a, tol) && meets[1].at_ring(lanes[1], &b, uv_b, tol);
    let at_point = found.points.iter().any(|point| on_both(point.uv_a, point.uv_b));
    let on_branch = found.branches.iter().any(|branch| {
        (0..=EDGE_PLACES).any(|place| {
            let t = part_bound(branch.t0, branch.t1, EDGE_PLACES, place);
            on_both(branch.pcurve_a.eval(t), branch.pcurve_b.eval(t))
        })
    });
    // The normals of the two offsets point the same way where the faces face the same side of them, or both the
    // other.
    let alike = if a.facing == b.facing {
        Orientation::Same
    } else {
        Orientation::Opposite
    };
    let as_one = found.regions.iter().any(|region| region.orientation == alike);
    if at_point || on_branch || as_one {
        return Some(true);
    }
    found.uncertain.is_empty().then_some(false)
}

/// On which side of the ring of `lane`, the one lane of a loop of its face, the point `point` of the surface of the
/// face (of the tolerance `tol`) lies ([`side_of`]): Greater on the side of the face, Less on the side away from it,
/// Equal on the ring within the tolerances.
///
/// # Cost
/// A projection onto the curve of the ring and a normal of the surface.
pub(super) fn side_of_ring(lane: LaneRef<'_>, point: Vec3, tol: f64) -> Ordering {
    let face = lane.face();
    let edge = lane.edge();
    let ring = SideLane {
        curve: edge.curve(),
        pcurve: lane.pcurve(),
        range: (edge.t0(), edge.t1()),
        along: lane.direction() == Direction::Along,
        tol: edge.tolerance(),
    };
    side_of(&[ring], face.surface(), face.facing().normal_sign(), point, tol)
}

/// The reach of the face `face` around a gap: the image of its box in the parameter plane of its base surface, with
/// the feet on that surface of the points of the gap `points`, each sought from the place of the base surface given
/// with it, a place of the boundary of the face beside the gap, and taken in the turn of a periodic surface at that
/// place, widened by `room` ([`Needed::widened`]). The gap lies beyond the boundary of the face there, not on its box:
/// a face around most of a turn (the side of a column around a bar through it) has the gap in the rest of the turn.
/// A point without a foot is not held.
///
/// # Cost
/// A projection onto the base surface per point.
pub(super) fn reach_around(face: &Moving, points: impl IntoIterator<Item = (Vec3, Vec2)>, room: f64) -> Box2 {
    let domain = face.surface.domain(Box2::unbounded()).range;
    let mut held = Needed::of(face);
    for (point, near) in points {
        if let Ok(foot) = face.surface.foot(point, near, domain, PROJECTION_TARGET) {
            held.hold(face.surface.unrolled(foot, near));
        }
    }
    held.widened(&face.surface, room)
}

/// Where the offsets `a` and `b` meet along the edge a face of two edges that vanishes draws its edges into, or along
/// a new edge between a face of each cycle of an annulus ([`super::split`]): that edge runs along the branch of their
/// intersection between its two ends, wherever the branch goes in between, which the places beside the edges or the
/// points at its ends do not bound (the hidden arc of the rim of a column whose end a ball covers runs far beside the
/// lens of the ball; the new edge between the side of a column and its end runs half around it). Where both offsets
/// are analytic, so that each is its surface wherever that has points, their whole surfaces within the model space
/// ([`whole_domain`]); otherwise where they can meet as for any edge ([`search_region`]).
pub(super) fn drawn_region(a: &FacePlan, b: &FacePlan) -> Option<SearchRegion> {
    if !(a.surface.is_analytic() && b.surface.is_analytic()) {
        return search_region(a, b);
    }
    let extent = Vec3::new(MODEL_EXTENT, MODEL_EXTENT, MODEL_EXTENT);
    Some(SearchRegion {
        uv_a: whole_domain(&a.surface),
        uv_b: whole_domain(&b.surface),
        space: Box3::new(-extent, extent),
    })
}

#[cfg(test)]
mod tests {
    use pm_numerics::sqrt;
    use pm_topology::{EdgeRef, FaceId, FaceRef, World};

    use super::*;
    use crate::boolean::BoolOp;
    use crate::prelude::*;
    use crate::skin::image::FaceImage;

    /// The lanes of the faces across the two edges of the band `band`, each on its edge, the edge of the lower ID
    /// first.
    fn across_band(world: &World, band: FaceId) -> [LaneRef<'_>; 2] {
        let mut edges: Vec<EdgeRef<'_>> = world.face(band).lanes().map(|lane| lane.edge()).collect();
        edges.sort_by_key(|edge| edge.id());
        let rings: [EdgeRef<'_>; 2] = edges.try_into().expect("a band between two rings has two edges");
        rings.map(|edge| {
            edge.lanes()
                .find(|lane| lane.face().id() != band)
                .expect("a ring of a band has a face across it")
        })
    }

    /// The image of a face across a band: the top (a plane) offset by `top`, the wall at rest.
    fn top_moved(face: FaceRef<'_>, top: f64) -> FaceImage {
        match face.surface() {
            Surface::Plane(_) => FaceImage::offset(top),
            _ => FaceImage::identity(),
        }
    }

    #[test]
    fn both_rings_retreat_when_the_supports_move_past_the_round_centres() {
        let mut world = World::new();
        let body = crate::boolean_tests::column(&mut world, 1, 0.0, 0.0, 10.0, 0.0, 10.0);
        crate::boolean_tests::name_all(&mut world);
        let rim = world
            .body(body)
            .edges()
            .find(|e| e.is_ring() && e.curve().eval(0.0).z > 5.0)
            .expect("top rim")
            .id();
        crate::blend_tests::fillet(&mut world, body, &[(vec![rim], 2.0)]).expect("round the rim");
        let band = world
            .body(body)
            .faces()
            .find(|f| f.blend().is_some())
            .expect("the torus")
            .id();
        let lanes = across_band(&world, band);
        // The Torus touches the top at radius 8 and the column at height 8. At an inward
        // offset of 3 the new rim has both radius and height 7, inside both rings.
        for (offset, inside) in [(3.0, false), (-1.0, false), (-2.0, false), (-3.0, true)] {
            let pair = lanes.map(|lane| Moving::of(lane.face(), &FaceImage::offset(offset)));
            let moving = [&pair[0], &pair[1]];
            let side = if inside {
                MeetingSide::Inside
            } else {
                MeetingSide::Beyond
            };
            assert_eq!(MeetingSide::of(lanes, moving), [side; 2], "{offset}");
            assert_eq!(images_meet(lanes, moving), Some(true), "{offset}");
        }
    }

    #[test]
    fn the_faces_across_a_band_meet_where_one_grew_over_it_and_the_other_at_the_ring_or_past_it() {
        // The chamfer 1 × 1 on the rim of the hole of radius 5 in the block 40 × 40 × 20, the top raised by 3: the top
        // at z = 23 and the wall of the hole meet in the circle of radius 5 there, inside the ring of the top (radius
        // 6) and above the ring of the wall (z = 19): both grew over the chamfer. Lowered by 3 instead, the top meets
        // the wall at z = 17, below the ring of the wall: the wall loses what lies above.
        let mut world = World::new();
        let (_, band) = crate::blend_tests::chamfered_hole(&mut world, 1.0);
        let lanes = across_band(&world, band);
        for (top, of_wall) in [(3.0, MeetingSide::Beyond), (-3.0, MeetingSide::Either)] {
            let moving = lanes.map(|lane| Moving::of(lane.face(), &top_moved(lane.face(), top)));
            let moving = [&moving[0], &moving[1]];
            let is_top = lanes.map(|lane| matches!(lane.face().surface(), Surface::Plane(_)));
            let sides = is_top.map(|is_top| if is_top { MeetingSide::Beyond } else { of_wall });
            assert_eq!(MeetingSide::of(lanes, moving), sides, "{top}");
            assert_eq!(images_meet(lanes, moving), Some(true), "{top}");
        }
        // The end of a column of radius 5 that stands on a ball of radius 10 and 2 out of it, moved in by 4: its plane
        // cuts the ball where the ball is, over an edge at which the two part. The ball stays whole.
        let mut world = World::new();
        let ball = crate::boolean_tests::ball(&mut world, 1, Vec3::ZERO, 10.0);
        let peg = crate::boolean_tests::column(&mut world, 2, 0.0, 0.0, 5.0, 0.0, 12.0);
        let body = world.boolean(ball, &[peg], BoolOp::Unite).expect("one solid").bodies[0];
        let side = world
            .body(body)
            .faces()
            .find(|f| matches!(f.surface(), Surface::Cylinder(_)))
            .expect("the side of the peg")
            .id();
        let lanes = across_band(&world, side);
        let moving = lanes.map(|lane| Moving::of(lane.face(), &top_moved(lane.face(), -4.0)));
        assert_eq!(
            MeetingSide::of(lanes, [&moving[0], &moving[1]]),
            [MeetingSide::Beyond; 2]
        );
        assert_eq!(images_meet(lanes, [&moving[0], &moving[1]]), Some(false));
        // The column of radius 5 and height 10 moved inwards by 6 everywhere: the start and the end across its side
        // are parallel and do not meet at all.
        let mut world = World::new();
        let body = crate::boolean_tests::column(&mut world, 1, 0.0, 0.0, 5.0, 0.0, 10.0);
        let side = world
            .body(body)
            .faces()
            .find(|f| matches!(f.surface(), Surface::Cylinder(_)))
            .expect("the side")
            .id();
        let lanes = across_band(&world, side);
        let moving = lanes.map(|lane| Moving::of(lane.face(), &FaceImage::offset(-6.0)));
        assert_eq!(images_meet(lanes, [&moving[0], &moving[1]]), Some(false));
    }

    #[test]
    fn the_new_edge_of_a_round_that_closed_in_a_point_starts_in_a_touch_at_the_image_of_that_point() {
        // The round of radius 1 between two walls that become tangent at both ends of their ridge, the natural spline
        // through (10, 0), (12, 10) and (10, 20) in x and z at y = 5: it closes in those ends, where the ridge rises
        // and falls with the slope 0.3 and both walls have the normal (1, 0, ∓0.3) / √1.09. Moved inwards by 1.5 it
        // vanishes, and the new edge between the walls starts and ends where they touch, 1.5 along those normals.
        // Between its ends they cross.
        let mut world = World::new();
        let (body, ridge) = crate::skin_tests::ridged_column(&mut world, 2.0);
        crate::boolean_tests::name_all(&mut world);
        crate::blend_tests::fillet(&mut world, body, &[(vec![ridge], 1.0)]).expect("a round along the ridge");
        let round = world
            .body(body)
            .faces()
            .find(|f| f.blend().is_some())
            .expect("the round")
            .id();
        assert_eq!(
            world.face(round).lanes().count(),
            2,
            "it closes in the ends of the ridge"
        );
        let lanes = across_band(&world, round);
        let moving = lanes.map(|lane| Moving::of(lane.face(), &FaceImage::offset(-1.5)));
        let (found, _) = drawn_beside(lanes, [&moving[0], &moving[1]]);
        let length = sqrt(1.09);
        let touches = [(0.0, -0.3), (20.0, 0.3)]
            .map(|(z, along)| Vec3::new(10.0, 5.0, z) - Vec3::new(1.0, 0.0, along) * (1.5 / length));
        for (lane, places) in lanes.iter().zip(&found) {
            let ends = [lane.edge().start(), lane.edge().end()].map(|v| v.expect("no ring").point().z > 10.0);
            for (place, upper) in [(0, ends[0]), (EDGE_PLACES, ends[1])] {
                let beside = places[place].as_ref().expect("the image of the corner");
                assert!(beside.tangent, "a touch at {:?}", beside.position);
                assert!(
                    beside.position.coincides(touches[usize::from(upper)], 1e-6),
                    "{:?} against {touches:?}",
                    beside.position
                );
            }
            let between: Vec<&Beside> = places[1..EDGE_PLACES].iter().flatten().collect();
            assert!(!between.is_empty(), "the walls cross between the ends");
            for beside in between {
                assert!(!beside.tangent, "no touch at {:?}", beside.position);
                assert!((beside.position.y - 5.0).abs() < 1e-6, "in the plane of symmetry");
            }
        }
        // A wall that moves farther than the other touches it nowhere.
        let apart = [lanes[0], lanes[1]]
            .into_iter()
            .zip([-1.5, -1.6])
            .map(|(lane, by)| Moving::of(lane.face(), &FaceImage::offset(by)))
            .collect::<Vec<_>>();
        let (found, _) = drawn_beside(lanes, [&apart[0], &apart[1]]);
        assert!(found.iter().flatten().flatten().all(|beside| !beside.tangent));
    }

    #[test]
    fn a_face_grows_over_the_face_across_its_lane_to_a_point_off_its_own_side() {
        // The top of the chamfered hole lies outside its ring of radius 6 about (20, 20) at z = 20, raised by 3. From
        // the image of the place (26, 20) of the ring, a point towards the hole is one the top grows to, one on the
        // ring within the tolerance as well; one outside, over the top itself, is not.
        let mut world = World::new();
        let (_, band) = crate::blend_tests::chamfered_hole(&mut world, 1.0);
        let lane = across_band(&world, band)
            .into_iter()
            .find(|lane| matches!(lane.face().surface(), Surface::Plane(_)))
            .expect("the top across the band");
        let moving = Moving::of(lane.face(), &FaceImage::offset(3.0));
        let edge = lane.edge();
        let t = edge
            .curve()
            .project(Vec3::new(26.0, 20.0, 20.0), edge.t0(), edge.t1())
            .0;
        let uv = lane.pcurve().eval(t);
        let grows = |p: Vec3| MeetingSide::Beyond.reaches(lane, &moving, t, uv, p, LINEAR_RESOLUTION);
        assert!(grows(Vec3::new(25.0, 20.0, 23.0)), "towards the hole");
        assert!(grows(Vec3::new(26.0, 20.0, 23.0)), "on the ring");
        assert!(!grows(Vec3::new(27.0, 20.0, 23.0)), "over the top");
        let trims = |p: Vec3| MeetingSide::Inside.reaches(lane, &moving, t, uv, p, LINEAR_RESOLUTION);
        assert!(!trims(Vec3::new(25.0, 20.0, 23.0)));
        assert!(trims(Vec3::new(26.0, 20.0, 23.0)));
        assert!(trims(Vec3::new(27.0, 20.0, 23.0)));
    }

    #[test]
    fn a_place_lies_beyond_a_ring_on_the_side_away_from_its_face_or_on_it() {
        // The top of the chamfered hole lies outside its ring of radius 6 about (20, 20) at z = 20, raised by 3: a
        // place of its image inside the ring is beyond it, one outside is not, one on it is. The wall lies below its
        // ring at z = 19: above it is beyond.
        let mut world = World::new();
        let (_, band) = crate::blend_tests::chamfered_hole(&mut world, 1.0);
        let lanes = across_band(&world, band);
        for lane in lanes {
            let face = lane.face();
            let moving = Moving::of(face, &top_moved(face, 3.0));
            let plan = face_plan(
                face.id(),
                &moving,
                &Needed {
                    room: 3.0,
                    ..Needed::of(&moving)
                },
            )
            .expect("an offset over the face");
            // The place of the image over the point `p` of the surface of the face, which may lie beside the face.
            let around = face.uv_box();
            let room = Vec2::new(5.0, 5.0);
            let at = |p: Vec3| {
                face.surface()
                    .project(p, Box2::new(around.min - room, around.max + room))
                    .0
                    + plan.shift
            };
            let beyond = |p: Vec3| MeetingSide::Beyond.at_ring(lane, &plan, at(p), LINEAR_RESOLUTION);
            let inside = |p: Vec3| MeetingSide::Inside.at_ring(lane, &plan, at(p), LINEAR_RESOLUTION);
            match face.surface() {
                Surface::Plane(_) => {
                    assert!(beyond(Vec3::new(25.0, 20.0, 20.0)), "inside the ring");
                    assert!(beyond(Vec3::new(26.0, 20.0, 20.0)), "on the ring");
                    assert!(!beyond(Vec3::new(30.0, 20.0, 20.0)), "outside the ring, on the top");
                    assert!(!inside(Vec3::new(25.0, 20.0, 20.0)));
                    assert!(inside(Vec3::new(26.0, 20.0, 20.0)));
                    assert!(inside(Vec3::new(30.0, 20.0, 20.0)));
                }
                _ => {
                    assert!(!beyond(Vec3::new(25.0, 20.0, 10.0)), "on the wall");
                    assert!(beyond(Vec3::new(25.0, 20.0, 19.5)), "above the ring of the wall");
                    assert!(inside(Vec3::new(25.0, 20.0, 10.0)));
                    assert!(!inside(Vec3::new(25.0, 20.0, 19.5)));
                }
            }
        }
    }
}
