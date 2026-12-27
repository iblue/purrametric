//! The places on the edges of a face ([`Rim`]): how the face lies there, how far the image of the face across goes, and
//! which face comes behind that one where nothing is left of its image; and the corners between its edges ([`Turn`]).
//!
//! Past a centre of curvature the image of a bent face is turned inside out. Of a round of a radius below the thickness
//! nothing is left, and the images of the faces on both its sides meet where they cut, as over an edge between the two:
//! what an image does beyond an edge to such a face hangs on the face behind it ([`Rim::behind_turned`]).

use pm_face_algorithms::prelude::*;
use pm_face_algorithms::{Convexity, FacePlace};
use pm_geometry::{Curve, CurveEval, PCurveEval, SurfaceEval};
use pm_numerics::{
    Comparison, LINEAR_RESOLUTION, MAX_LOCAL_TOL, Vec2, Vec3, compare_exact, compare_with_tolerance, larger_exact,
    smaller_exact,
};
use pm_oriented_geometry::prelude::*;
use pm_topology::{FaceId, LaneRef, VertexRef};
use std::cmp::Ordering;
use std::collections::BTreeSet;

use super::outline::Joint;

/// How near a point may lie to a bound of the wall for it not to be told on which side it lies, in mm: ten linear
/// resolutions, clear of what is left of the tolerances of the edges and of the feet.
pub(super) const NEAR: f64 = 10.0 * LINEAR_RESOLUTION;

/// Whether the measured length `a` is less than `b`; none within [`NEAR`].
pub(super) fn is_less(a: f64, b: f64) -> Option<bool> {
    match compare_with_tolerance(a, b, NEAR) {
        Comparison::Less => Some(true),
        Comparison::Greater => Some(false),
        Comparison::Within => None,
    }
}

/// Whether a face that goes `distance` along its normal goes out of its solid; none for one at rest.
pub(super) fn goes_outward(distance: f64) -> Option<bool> {
    match compare_exact(
        distance,
        0.0,
        "a distance as given, whose sign is the side it goes to: exactly 0 moves nothing",
    ) {
        Ordering::Equal => None,
        side => Some(side == Ordering::Greater),
    }
}

/// A place of the boundary of a face, as the face lies there, seen over the distance its faces go: an edge over which
/// they turn by less than it may be off over that distance has no side, and its faces go on into each other there
/// ([`FaceAlgorithmsEdgeRef::convexity`]).
///
/// Invariant: `out` is a unit vector, `size` is not negative. Established by [`Rim::at`].
#[derive(Clone, Copy)]
pub(super) struct Rim<'w> {
    pub(super) lane: LaneRef<'w>,
    /// The parameter on the edge.
    pub(super) t: f64,
    pub(super) at: Vec3,
    /// The unit direction out of the face, across the lane.
    pub(super) out: Vec3,
    /// How far the faces go at most, in mm.
    size: f64,
}

impl<'w> Rim<'w> {
    /// The place `t` of `lane`, whose faces go by `size` at most; none where the lane has no direction there.
    pub(super) fn at(lane: LaneRef<'w>, t: f64, size: f64) -> Option<Rim<'w>> {
        Some(Rim {
            lane,
            t,
            at: lane.edge().curve().eval(t),
            out: -lane.inward(t).normalized()?,
            size,
        })
    }

    /// The place of `lane` nearest to `p`, as [`Rim::at`] gives it.
    pub(super) fn nearest(lane: LaneRef<'w>, p: Vec3, size: f64) -> Option<Rim<'w>> {
        Rim::at(lane, lane.edge().project(p).0, size)
    }

    /// (u, v) on the face.
    pub(super) fn uv(&self) -> Vec2 {
        self.lane.pcurve().eval(self.t)
    }

    /// The same place on the face across the edge.
    ///
    /// # Preconditions
    /// The edge is one of a solid.
    pub(super) fn across(&self) -> Option<Rim<'w>> {
        Rim::at(self.lane_across(), self.t, self.size)
    }

    /// The lane of the face across the edge.
    fn lane_across(&self) -> LaneRef<'w> {
        self.lane.partner().expect("every edge of a solid has two lanes")
    }

    /// Whether `p` lies on the inner side of the plane across the face along the lane; none within [`NEAR`] of it.
    /// Where `p` lies past an end of an edge that bends in the face, the edge run on leaves that plane: between the
    /// plane and twice as far from it as the curvature at the end carries the edge up to there it is not told either.
    /// Nor is it where `p` lies between the planes across the two faces of an edge that has no side: the faces go on
    /// into each other there, and `p` lies beside both.
    ///
    /// # Cost
    /// At an end of an edge that is no line one evaluation of its second derivatives; near the plane two normals.
    pub(super) fn is_inside(&self, p: Vec3) -> Option<bool> {
        let off = p - self.at;
        let (out, strays) = (off.dot(self.out), 2.0 * self.strays(off));
        let least = smaller_exact(
            strays,
            0.0,
            "two bounds of a zone, in their order; a tie changes nothing",
        );
        let most = larger_exact(
            strays,
            0.0,
            "two bounds of a zone, in their order; a tie changes nothing",
        );
        let clear_by = |room: f64| match (is_less(out, least - room), is_less(most + room, out)) {
            (Some(true), _) => Some(true),
            (_, Some(true)) => Some(false),
            (_, _) => None,
        };
        // Over an edge without a side its faces part by no more than that.
        clear_by(MAX_LOCAL_TOL).or_else(|| clear_by(self.parts(off)))
    }

    /// How far the planes across the two faces of the edge part beside the place moved by `off`, where the edge has no
    /// side; 0 where it has one, or is stored as smooth.
    fn parts(&self, off: Vec3) -> f64 {
        if self.is_smooth() {
            self.lane.edge().opening(self.t).abs() * off.length()
        } else {
            0.0
        }
    }

    /// Whether `p` lies on the inner side of the side that the normals over the edge sweep, a smooth one whose two
    /// faces go by different distances; none within [`NEAR`] of it. Past an end of the edge that is the side of the
    /// plane across the next edge of the face where the images part at that one, out of the solid (`outward`) or into
    /// it: over such an edge they end with the normals of its end. Else that side goes on along the edge, as in
    /// [`Rim::is_inside`].
    ///
    /// # Cost
    /// At an end of the edge that of the convexity of the next one, else that of [`Rim::is_inside`].
    pub(super) fn is_inside_side(&self, p: Vec3, outward: bool) -> Option<bool> {
        let parts = |turn: &Turn<'_>| turn.beside().is_some_and(|beside| beside.opens(outward));
        let Some(turn) = Turn::at_ends(self).find(|turn| turn.is_at(self.at) && parts(turn)) else {
            return self.is_inside(p);
        };
        let [_, away] = turn.directions()?;
        is_less(0.0, (p - self.at).dot(away))
    }

    /// How far the edge run on past the end at which the place lies goes out of the face, off the plane across the face
    /// along the lane, up to beside the place moved by `off`: as its curvature at the end carries it. 0 where the place
    /// lies at no end or `off` does not lead past it.
    fn strays(&self, off: Vec3) -> f64 {
        let edge = self.lane.edge();
        if matches!(edge.curve(), Curve::Line(_)) || !self.is_end() {
            return 0.0;
        }
        let (start, end) = self.lane.range();
        let past = [(start, -1.0), (end, 1.0)].into_iter().filter_map(|(t, onward)| {
            let is_here = edge.curve().eval(t).coincides(self.at, NEAR);
            let along = is_here.then(|| self.lane.tangent(t).normalized())??;
            Some(off.dot(along) * onward)
        });
        let past = past.fold(0.0, |past, to| {
            larger_exact(
                past,
                to,
                "how far a point lies past an end; none of it is lost where it lies past none",
            )
        });
        let curvature = edge.curve().derivatives(self.t, 2).curvature();
        curvature.map_or(0.0, |curvature| curvature.dot(self.out) * past * past / 2.0)
    }

    /// The place nearest to `p` of the lane that follows this one in the loop at the end of the edge at which the place
    /// lies, or comes before it there; none where it lies at no end, or the lane follows itself.
    pub(super) fn beside_end(&self, p: Vec3) -> Option<Rim<'w>> {
        let turn = Turn::at_ends(self).find(|turn| turn.is_at(self.at))?;
        turn.nearest_beside(p)
    }

    /// The place at which `p` lies beside the loop of the face, as one comes to it from this one past the end of the
    /// edge at which it lies: edge by edge as long as the next one comes nearer to `p`. This place where it lies at no
    /// end, and where the loop comes no nearer past it.
    ///
    /// # Cost
    /// One projection per edge followed.
    pub(super) fn settled(&self, p: Vec3) -> Rim<'w> {
        let is_nearer = |next: &Rim<'_>, place: &Rim<'_>| {
            compare_exact(
                next.at.dist(p),
                place.at.dist(p),
                "distances of which the smallest is sought: every step comes nearer, so that they end; a tie stays",
            ) == Ordering::Less
        };
        let mut place = *self;
        while let Some(next) = place.beside_end(p).filter(|next| is_nearer(next, &place)) {
            place = next;
        }
        place
    }

    /// Whether the place is an end of the edge.
    pub(super) fn is_end(&self) -> bool {
        self.lane
            .edge()
            .vertices()
            .any(|vertex| vertex.point().coincides(self.at, NEAR))
    }

    /// Whether the faces of the edge go on into each other at the place: the edge has no side.
    pub(super) fn is_smooth(&self) -> bool {
        self.convexity() == Convexity::Smooth
    }

    /// The side of the edge at the place over the distance its faces go.
    fn convexity(&self) -> Convexity {
        self.lane.edge().convexity(self.t, self.size)
    }

    /// Whether the points beside the normals of both faces of the edge whose place of the solid nearest to them is this
    /// one lie in the solid: around a concave edge it goes by more than a half turn, around a convex one by less. None
    /// where the faces go on into each other smoothly, and at an end of the edge, where others meet it.
    ///
    /// # Cost
    /// The convexity of the edge.
    pub(super) fn holds_beside(&self) -> Option<bool> {
        if self.is_end() {
            return None;
        }
        match self.convexity() {
            Convexity::Convex(_) => Some(false),
            Convexity::Concave(_) => Some(true),
            Convexity::Smooth => None,
        }
    }

    /// Whether the images of the two faces of the edge part from each other at the place as they go out of the solid
    /// (`outward`) or into it, so that what lies between them beyond the edge is swept too: at a convex edge outside
    /// the solid, at a concave one inside it.
    pub(super) fn opens(&self, outward: bool) -> bool {
        match self.convexity() {
            Convexity::Convex(_) => outward,
            Convexity::Concave(_) => !outward,
            Convexity::Smooth => false,
        }
    }

    /// The height over the place, out of the solid (`outward`) or into it, at which the normals of the face across
    /// cross that lie side by side across the edge: its centre of curvature in that direction. Infinite where the face
    /// bends to the other side or not at all; none at a pole of its surface.
    ///
    /// # Preconditions
    /// The edge is one of a solid.
    ///
    /// # Cost
    /// One evaluation of the second derivatives of the surface.
    pub(super) fn centre_across(&self, outward: bool) -> Option<f64> {
        let bend = self.lane_across().normal_curvature_across(self.t)?;
        let bend = if outward { bend } else { -bend };
        let bends_here = compare_exact(
            bend,
            0.0,
            "a curvature that is noise has its centre past any thickness, on whichever side",
        ) == Ordering::Greater;
        Some(if bends_here { 1.0 / bend } else { f64::INFINITY })
    }

    /// Whether the image of the face across, `distance` along its normal, is turned inside out beside the place, over
    /// an edge at which the images do not part, or has shrunk to a line or a point there: it has come to the nearer of
    /// the two centres about which that face bends there ([`pm_geometry::Principal::side_of_centre`]) or past it, in
    /// whichever direction. Beyond an edge between two rounds that is an arc of both the second bends as the first
    /// does, but along the edge.
    ///
    /// # Preconditions
    /// The edge is one of a solid.
    ///
    /// # Cost
    /// That of the convexity of the edge and one evaluation of the second derivatives of the surface.
    pub(super) fn is_turned_across(&self, distance: f64) -> bool {
        let is_parting = |outward| self.opens(outward);
        if goes_outward(distance).is_none_or(is_parting) {
            return false;
        }
        let lane = self.lane_across();
        let (face, uv) = (lane.face(), lane.pcurve().eval(self.t));
        let forms = face.surface().derivatives(uv.x, uv.y, 2).fundamental_forms();
        let along_surface = distance * face.facing().normal_sign();
        forms.is_some_and(|forms| match forms.principal().side_of_centre(along_surface) {
            Comparison::Less | Comparison::Within => true,
            Comparison::Greater => false,
        })
    }

    /// The places that take that of this one for an image that goes on over `p`, where that of the face across is
    /// turned inside out ([`Rim::is_turned_across`]): on the edge of that face beyond which `p` lies, and where the
    /// image of the next face is turned inside out there as well, on the edge of that one, until a face comes whose
    /// image is not. That face lies across the place told, two of them where `p` lies beyond a corner. An edge at which
    /// the images part tells nothing of what goes on beside it, and is given only where `p` lies beyond no other. Empty
    /// where the image of the face across is not turned inside out; where that of the face of this place is as well,
    /// which drops out and goes on over nothing; and where `p` lies over a face whose image is: what the image passes
    /// over there it holds itself.
    ///
    /// # Parameters
    /// - `p`: the point, beyond this edge.
    /// - `distance`: how far each face goes along its normal.
    ///
    /// # Preconditions
    /// The faces are those of a solid.
    ///
    /// # Cost
    /// Per face turned inside out the place of it nearest to `p`; that of [`Rim::is_turned_across`] where there is
    /// none.
    pub(super) fn behind_turned(&self, p: Vec3, distance: &dyn Fn(FaceId) -> f64) -> Vec<Rim<'w>> {
        let goes = |rim: &Rim<'_>| distance(rim.lane_across().face().id());
        let drops_out = || self.across().is_some_and(|there| there.is_turned_across(goes(&there)));
        if !self.is_turned_across(goes(self)) || drops_out() {
            return Vec::new();
        }
        let mut behind = Vec::new();
        let mut seen = BTreeSet::from([self.lane.face().id()]);
        let mut asked = vec![*self];
        while let Some(rim) = asked.pop() {
            let across = goes(&rim);
            if !rim.is_turned_across(across) {
                behind.push(rim);
                continue;
            }
            let turned = rim.lane_across().face();
            let nearest = turned.nearest_below(p, f64::INFINITY).map(|place| place.at);
            let Some(FacePlace::Boundary(lane, t)) = nearest.filter(|_| seen.insert(turned.id())) else {
                continue;
            };
            let end = Rim::at(turned.lane_at(lane), t, self.size);
            let ends = end.into_iter().chain(end.and_then(|end| end.beside_end(p)));
            let beyond =
                ends.filter(|end| end.lane.edge().id() != rim.lane.edge().id() && end.is_inside(p) != Some(true));
            let outward = goes_outward(across) == Some(true);
            let (parting, meeting): (Vec<Rim<'w>>, Vec<Rim<'w>>) = beyond.partition(|end| end.opens(outward));
            asked.extend(if meeting.is_empty() { parting } else { meeting });
        }
        behind
    }
}

/// A corner of a face as one of its two lanes comes to it: the other lane, which follows that one in the loop of both
/// or comes before it, and the vertex between them.
#[derive(Clone, Copy)]
pub(super) struct Turn<'w> {
    pub(super) lane: LaneRef<'w>,
    /// Whether the other lane follows the lane.
    pub(super) leaves: bool,
    pub(super) vertex: VertexRef<'w>,
    pub(super) other: LaneRef<'w>,
    /// How far the faces go at most, as the places of its lanes hold it ([`Rim`]).
    size: f64,
}

impl<'w> Turn<'w> {
    /// The corner at the end of the lane of `rim` (`leaves`) or at its start; none on a ring and where the lane follows
    /// itself.
    pub(super) fn of(rim: &Rim<'w>, leaves: bool) -> Option<Turn<'w>> {
        let lane = rim.lane;
        let (vertex, other) = if leaves {
            (lane.end_vertex()?, lane.next())
        } else {
            (lane.start_vertex()?, lane.previous())
        };
        (other.id() != lane.id()).then_some(Turn {
            lane,
            leaves,
            vertex,
            other,
            size: rim.size,
        })
    }

    /// The corners at the start and at the end of the lane of `rim`.
    pub(super) fn at_ends(rim: &Rim<'w>) -> impl Iterator<Item = Turn<'w>> {
        let rim = *rim;
        [false, true]
            .into_iter()
            .filter_map(move |leaves| Turn::of(&rim, leaves))
    }

    /// Whether the vertex lies at `at`.
    pub(super) fn is_at(&self, at: Vec3) -> bool {
        self.vertex.point().coincides(at, NEAR)
    }

    /// The place of the lane at the vertex. None where it has no direction there.
    pub(super) fn own(&self) -> Option<Rim<'w>> {
        let (start, end) = self.lane.range();
        Rim::at(self.lane, if self.leaves { end } else { start }, self.size)
    }

    /// The place of the other lane at the vertex. None where it has no direction there.
    pub(super) fn beside(&self) -> Option<Rim<'w>> {
        let (start, end) = self.other.range();
        Rim::at(self.other, if self.leaves { start } else { end }, self.size)
    }

    /// The place of the other lane nearest to `p`. None where it has no direction there.
    pub(super) fn nearest_beside(&self, p: Vec3) -> Option<Rim<'w>> {
        Rim::nearest(self.other, p, self.size)
    }

    /// The directions of the lane towards the vertex and of the other lane away from it. None where one of the two has
    /// no direction there.
    fn directions(&self) -> Option<[Vec3; 2]> {
        let ((start, end), (first, last)) = (self.lane.range(), self.other.range());
        let [to, away] = if self.leaves {
            [self.lane.tangent(end), self.other.tangent(first)]
        } else {
            [-self.lane.tangent(start), -self.other.tangent(last)]
        };
        Some([to.normalized()?, away.normalized()?])
    }

    /// To which side of the lane the other one goes away from the vertex: `Greater` out of the face, at a corner that
    /// looks into it, `Less` into the face, at one that looks outwards; `Within` where it strays from the line of the
    /// lane by no more than [`NEAR`] over the length `size`. None where one of the two has no direction there.
    pub(super) fn side(&self, size: f64) -> Option<Comparison> {
        let [_, away] = self.directions()?;
        Some(self.own()?.out.side_within(away, size, NEAR))
    }

    /// How the edges at the places `own` of the lane and `beside` of the other one, those nearest to a point, meet, by
    /// lengths of `size`. None where one of the two lanes has no direction at the vertex, and where they run on along
    /// each other from there and it is not told about what ([`Turn::fold`]).
    pub(super) fn joint(&self, own: &Rim<'_>, beside: &Rim<'_>, size: f64) -> Option<Joint> {
        match self.side(size)? {
            Comparison::Less => Some(Joint::LooksOut),
            Comparison::Greater => Some(Joint::LooksIn),
            Comparison::Within => {
                let [to, away] = self.directions()?;
                match to.side_within(away, 1.0, NEAR) {
                    Comparison::Greater if !self.is_at(own.at) => Some(Joint::BesideFirst),
                    Comparison::Greater if !self.is_at(beside.at) => Some(Joint::BesideSecond),
                    // Straight over the vertex both have to hold the point.
                    Comparison::Greater => Some(Joint::LooksOut),
                    Comparison::Within | Comparison::Less => self.fold(size),
                }
            }
        }
    }

    /// Whether a point lies past the tip of a cusp of the face, whose places nearest to it on the two lanes are `own`
    /// and `beside`: both are the vertex, and the lanes run on along each other from there. It lies beyond both edges
    /// then, on whichever side of the line in which they come to the tip.
    pub(super) fn is_past_tip(&self, own: &Rim<'_>, beside: &Rim<'_>, size: f64) -> bool {
        let runs_back = || {
            self.directions()
                .is_some_and(|[to, away]| to.side_within(away, 1.0, NEAR) == Comparison::Less)
        };
        self.is_at(own.at) && self.is_at(beside.at) && self.side(size) == Some(Comparison::Within) && runs_back()
    }

    /// How two lanes meet that run on along each other from the vertex: about a cusp of the face, which looks outwards,
    /// where the other one bends off into the face, and about a slit, which looks into it, where it bends off out of
    /// the face. Told where the other one is about the length `size` away from the vertex, or at its far end if it is
    /// shorter. None where it lies within [`NEAR`] of the lane there too: both edges go along one curve.
    fn fold(&self, size: f64) -> Option<Joint> {
        let (first, last) = self.other.range();
        let [vertex, far] = if self.leaves { [first, last] } else { [last, first] };
        let share = smaller_exact(
            size / self.other.edge().length(),
            1.0,
            "a share of an edge, all of it where the length asked for reaches past its end",
        );
        let away = self.other.edge().curve().eval(vertex + (far - vertex) * share);
        let lies_in_the_face = Rim::nearest(self.lane, away, self.size)?.is_inside(away)?;
        Some(if lies_in_the_face {
            Joint::LooksOut
        } else {
            Joint::LooksIn
        })
    }

    /// Whether the edge at the place `rim` of the lane bends around so far up to the vertex that the place lies beyond
    /// the other edge, which it meets there: on the way from the place to a point nothing crosses that edge. Only at a
    /// corner that looks outwards, by lengths of `size` ([`Turn::side`]). None where one of the two edges has no
    /// direction there.
    pub(super) fn bends_around(&self, rim: &Rim<'_>, size: f64) -> Option<bool> {
        let looks_out = self.side(size)? == Comparison::Less;
        Some(looks_out && self.beside()?.is_inside(rim.at) == Some(false))
    }
}

#[cfg(test)]
mod tests {
    use std::f64::consts::PI;

    use pm_geometry::{BlendSection, Circle, Curve, Frame, Law};
    use pm_naming::{Name, Token};
    use pm_numerics::{atan2, sqrt};
    use pm_topology::{BodyId, Direction, FaceRef, World};

    use super::*;
    use crate::boolean::BoolOp;
    use crate::boolean_tests::{ball, block, column, column_on, extruded, prism_at};
    use crate::local::tests::{blended, edge};
    use crate::prelude::*;
    use crate::tests::segment;
    use crate::{ProfileLoop, ProfileSegment};

    /// How far the faces of these solids go, over which their edges are seen.
    const GOES: f64 = 3.0;

    /// The face of `body` whose box has its middle at `middle`.
    fn face_at(world: &World, body: BodyId, middle: Vec3) -> FaceId {
        let is_there = |face: &FaceRef<'_>| face.space_box().center().coincides(middle, 1e-6);
        world.body(body).faces().find(is_there).expect("a face there").id()
    }

    /// The place nearest to `p` of the lane of the face `face` that passes `at`.
    fn rim_at(world: &World, face: FaceId, at: Vec3, p: Vec3) -> Rim<'_> {
        let lane = world.face(face).lanes().find(|lane| lane.edge().project(at).1 < 1e-6);
        Rim::nearest(lane.expect("an edge there"), p, GOES).expect("the lane has a direction")
    }

    /// The corners of `face`, each as both of its lanes come to it.
    fn turns_of(face: FaceRef<'_>) -> impl Iterator<Item = Turn<'_>> {
        let places = face
            .lanes()
            .map(|lane| Rim::at(lane, lane.range().0, GOES).expect("the lane has a direction"));
        places.flat_map(|rim| {
            [false, true]
                .into_iter()
                .filter_map(move |leaves| Turn::of(&rim, leaves))
        })
    }

    /// The faces across the places [`Rim::behind_turned`] tells of `p` from the lane of `face` that passes `at`, where
    /// every face goes `distance` along its normal.
    fn behind(world: &World, face: FaceId, at: Vec3, p: Vec3, distance: f64) -> Vec<FaceId> {
        let behind = rim_at(world, face, at, p).behind_turned(p, &|_| distance);
        behind.iter().map(|rim| rim.lane_across().face().id()).collect()
    }

    /// A block of 20 by 20 and 10 high with a round of radius 2 at the upright edge in the origin.
    fn rounded_block(world: &mut World) -> BodyId {
        let body = block(world, 1, Vec3::ZERO, Vec3::new(20.0, 20.0, 10.0));
        let upright = edge(world, body, Vec3::ZERO, Vec3::new(0.0, 0.0, 10.0));
        blended(world, body, &[upright], BlendSection::circular(Law::Constant(2.0)));
        body
    }

    #[test]
    fn the_image_of_a_round_is_turned_from_its_radius_on_and_that_of_a_flat_face_never() {
        let mut world = World::new();
        let body = rounded_block(&mut world);
        let (at, left) = (
            Vec3::new(0.0, 2.0, 5.0),
            face_at(&world, body, Vec3::new(0.0, 11.0, 5.0)),
        );
        let rim = rim_at(&world, left, at, at);
        assert!(rim.is_smooth() && !rim.opens(false) && !rim.opens(true));
        assert!((rim.centre_across(false).expect("no pole") - 2.0).abs() < 1e-9);
        assert_eq!(rim.centre_across(true), Some(f64::INFINITY));
        let turned: Vec<f64> = [-3.0, -2.0, -1.0, 0.0, 3.0]
            .into_iter()
            .filter(|&distance| rim.is_turned_across(distance))
            .collect();
        assert_eq!(turned, [-3.0, -2.0]);
        let back = rim.across().expect("a lane with a direction");
        assert!([true, false].map(|outward| back.centre_across(outward)) == [Some(f64::INFINITY); 2]);
        assert!(!back.is_turned_across(-3.0) && !back.is_turned_across(3.0));
    }

    #[test]
    fn past_an_end_of_an_edge_the_loop_is_followed_as_long_as_it_comes_nearer_to_a_point() {
        // The top of the rounded block: its edge along x = 0 from y = 2 on, the arc about (2, 2), its edge along y = 0
        // from x = 2 on, and sharp corners else.
        let mut world = World::new();
        let body = rounded_block(&mut world);
        let top = face_at(&world, body, Vec3::new(10.0, 10.0, 10.0));
        let (left, right) = (Vec3::new(0.0, 11.0, 10.0), Vec3::new(20.0, 11.0, 10.0));
        let settled = |on: Vec3, p: Vec3| {
            let from = rim_at(&world, top, on, p);
            (from.at, from.settled(p).at)
        };
        let half = sqrt(2.0);
        for (on, p, from, to) in [
            // Past the round to the edge after it, onto the round, and onto the edge around a sharp corner.
            (left, [10.0, -3.0, 12.0], [0.0, 2.0, 10.0], [10.0, 0.0, 10.0]),
            (
                left,
                [-1.0, -1.0, 12.0],
                [0.0, 2.0, 10.0],
                [2.0 - half, 2.0 - half, 10.0],
            ),
            (right, [18.0, 21.0, 12.0], [20.0, 20.0, 10.0], [18.0, 20.0, 10.0]),
            // Beyond a sharp corner the corner itself, and beside the edge its own place.
            (right, [21.0, 22.0, 12.0], [20.0, 20.0, 10.0], [20.0, 20.0, 10.0]),
            (right, [21.0, 5.0, 12.0], [20.0, 5.0, 10.0], [20.0, 5.0, 10.0]),
        ] {
            let [p, from, to] = [p, from, to].map(|[x, y, z]| Vec3::new(x, y, z));
            let (begins, ends) = settled(on, p);
            assert!(
                begins.coincides(from, 1e-9) && ends.coincides(to, 1e-9),
                "{p:?}: from {begins:?} to {ends:?}"
            );
        }
        // However little the next edge comes nearer: at this point the corner is as near as the place on it to 5e-9.
        let p = Vec3::new(20.0 - 1e-4, 21.0, 10.0);
        assert!(settled(right, p).1.coincides(Vec3::new(20.0 - 1e-4, 20.0, 10.0), 1e-9));
    }

    #[test]
    fn over_an_edge_at_which_the_images_part_none_is_turned() {
        // A ball of radius 2 stands in the top of a block, its centre 1 above it.
        let mut world = World::new();
        let body = block(&mut world, 1, Vec3::ZERO, Vec3::new(20.0, 20.0, 10.0));
        let ball = ball(&mut world, 2, Vec3::new(10.0, 10.0, 11.0), 2.0);
        let body = world.boolean(body, &[ball], BoolOp::Unite).expect("one solid").bodies[0];
        let (at, top) = (
            Vec3::new(10.0 + sqrt(3.0), 10.0, 10.0),
            face_at(&world, body, Vec3::new(10.0, 10.0, 10.0)),
        );
        let rim = rim_at(&world, top, at, at);
        assert!(rim.opens(false) && !rim.opens(true) && !rim.is_smooth());
        assert!((rim.centre_across(false).expect("no pole") - 2.0).abs() < 1e-6);
        assert!(!rim.is_turned_across(-3.0));
    }

    #[test]
    fn across_an_oblique_edge_the_nearer_centre_of_curvature_counts() {
        // A column of radius 2 about y with an end at 45° to it. Where the edge crosses the generators at 45° the
        // column bends half as strongly along it and across it as around its axis.
        let mut world = World::new();
        let frame = Frame::new(Vec3::ZERO, Vec3::Y, Vec3::X).expect("not parallel");
        let column = column_on(&mut world, 1, frame, 2.0, 40.0);
        let past_the_end = [(-10.0, 5.0), (10.0, 25.0), (10.0, 50.0), (-10.0, 50.0)];
        let beyond = prism_at(&mut world, 2, &past_the_end, -5.0, 10.0);
        let cut = world.boolean(column, &[beyond], BoolOp::Subtract).expect("one solid");
        let end = face_at(&world, cut.bodies[0], Vec3::new(0.0, 15.0, 0.0));
        let at = Vec3::new(0.0, 15.0, 2.0);
        let rim = rim_at(&world, end, at, at);
        assert!((rim.centre_across(false).expect("no pole") - 4.0).abs() < 1e-6);
        assert!(rim.is_turned_across(-3.0) && !rim.is_turned_across(-1.5));
    }

    #[test]
    fn past_an_end_of_a_bent_edge_only_what_lies_clear_of_the_edge_run_on_is_told() {
        // Half a column of radius 5, and a block with what is left of it as a bite: beside the end of the arc at (0, 5)
        // the circle has left its tangent y = 5 by 0.1 at x = −1.
        let mut world = World::new();
        let cylinder = column(&mut world, 1, 0.0, 0.0, 5.0, 0.0, 10.0);
        let before = block(&mut world, 2, Vec3::new(-10.0, -10.0, -5.0), Vec3::new(0.0, 10.0, 15.0));
        let half = world
            .boolean(cylinder, &[before], BoolOp::Subtract)
            .expect("one half")
            .bodies[0];
        let cylinder = column(&mut world, 3, 0.0, 0.0, 5.0, -5.0, 20.0);
        let around = block(&mut world, 4, Vec3::new(0.0, -10.0, 0.0), Vec3::new(20.0, 10.0, 10.0));
        let bitten = world
            .boolean(around, &[cylinder], BoolOp::Subtract)
            .expect("a bite")
            .bodies[0];
        for (body, middle, is_around) in [(half, 2.5, false), (bitten, 10.0, true)] {
            let top = face_at(&world, body, Vec3::new(middle, 0.0, 10.0));
            let told = |x: f64, y: f64| {
                let p = Vec3::new(x, y, 10.0);
                let is_inside = rim_at(&world, top, Vec3::new(3.0, 4.0, 10.0), p).is_inside(p);
                is_inside.map(|is_inside| is_inside != is_around)
            };
            assert_eq!(
                [4.79, 4.81, 4.99, 5.01].map(|y| told(-1.0, y)),
                [Some(true), None, None, Some(false)]
            );
            // Beside the edge itself the place nearest to a point lies beside it.
            assert_eq!([4.89, 4.91].map(|y| told(1.0, y)), [Some(true), Some(false)]);
        }
    }

    #[test]
    fn past_an_end_of_a_smooth_edge_the_side_over_it_ends_in_the_plane_across_an_edge_at_which_the_images_part() {
        // A prism 20 high whose back rises by a half along x, its edge along y in the bottom rounded by 2: the bottom
        // ends at the round in x = 2 and at the back in an edge from (2, 11) on, along (2, 1). Outside, the images part
        // there.
        let mut world = World::new();
        let body = prism_at(
            &mut world,
            1,
            &[(0.0, 0.0), (20.0, 0.0), (20.0, 20.0), (0.0, 10.0)],
            0.0,
            20.0,
        );
        let along = edge(&world, body, Vec3::ZERO, Vec3::new(0.0, 10.0, 0.0));
        blended(&mut world, body, &[along], BlendSection::circular(Law::Constant(2.0)));
        let bottom = face_at(&world, body, Vec3::new(11.0, 10.0, 0.0));
        let told = |x: f64, y: f64, outward: bool| {
            let p = Vec3::new(x, y, if outward { -0.5 } else { 0.5 });
            let rim = rim_at(&world, bottom, Vec3::new(2.0, 5.0, 0.0), p);
            assert!(rim.is_smooth());
            rim.is_inside_side(p, outward)
        };
        let sides = [Some(false), None, Some(true)];
        assert_eq!([1.9, 2.0, 2.1].map(|x| told(x, 10.0, true)), sides);
        assert_eq!([1.4, 1.5, 1.6].map(|x| told(x, 12.0, true)), sides);
        assert_eq!([1.9, 2.0, 2.1].map(|x| told(x, 12.0, false)), sides);
    }

    #[test]
    fn a_corner_tells_how_its_edges_meet_from_either_of_its_lanes() {
        // An L with one side in two pieces: a corner that looks into it at (10, 10), one straight on at (5, 0).
        let mut world = World::new();
        let corners = [
            (0.0, 0.0),
            (5.0, 0.0),
            (20.0, 0.0),
            (20.0, 10.0),
            (10.0, 10.0),
            (10.0, 20.0),
            (0.0, 20.0),
        ];
        let body = prism_at(&mut world, 1, &corners, 0.0, 10.0);
        let top = face_at(&world, body, Vec3::new(10.0, 10.0, 10.0));
        let joints = |at: Vec3, p: Vec3| -> Vec<Option<Joint>> {
            let turns = turns_of(world.face(top)).filter(|turn| turn.is_at(at));
            let joint = |turn: Turn<'_>| {
                let own = Rim::nearest(turn.lane, p, GOES).expect("a direction");
                let beside = turn.nearest_beside(p).expect("a direction");
                turn.joint(&own, &beside, 5.0)
            };
            turns.map(joint).collect()
        };
        let at = |x: f64, y: f64| Vec3::new(x, y, 10.0);
        assert_eq!(joints(at(20.0, 0.0), at(21.0, -1.0)), [Some(Joint::LooksOut); 2]);
        assert_eq!(joints(at(10.0, 10.0), at(11.0, 11.0)), [Some(Joint::LooksIn); 2]);
        assert_eq!(joints(at(5.0, 0.0), at(5.0, -1.0)), [Some(Joint::LooksOut); 2]);
        let mut beside = joints(at(5.0, 0.0), at(7.0, -1.0));
        beside.sort_by_key(|joint| *joint == Some(Joint::BesideSecond));
        assert_eq!(beside, [Some(Joint::BesideFirst), Some(Joint::BesideSecond)]);
        // No edge of these bends around to its corner.
        let turns = turns_of(world.face(top));
        let bends = |turn: Turn<'_>| turn.bends_around(&turn.own().expect("a direction"), 5.0);
        assert!(turns.map(bends).all(|bends| bends == Some(false)));
    }

    #[test]
    fn edges_that_run_on_along_each_other_meet_about_a_cusp_or_about_a_slit_of_their_face() {
        // The strip between a circle of radius 10 and the line that touches it, up to 6 away from the place where they
        // touch, and what that strip leaves of the block it is cut out of.
        let mut world = World::new();
        let corners = vec![Vec3::ZERO, Vec3::new(6.0, 0.0, 0.0), Vec3::new(6.0, 2.0, 0.0)];
        let about = Frame::from_axes(Vec3::new(0.0, 10.0, 0.0), -Vec3::Y, Vec3::X, Vec3::Z);
        let arc = ProfileSegment {
            curve: Curve::Circle(Circle::new(about, 10.0)),
            t0: 0.0,
            t1: atan2(6.0, 8.0),
            direction: Direction::Against,
            name: Name::numbered(None, Token::Arc, 3),
        };
        let segments = vec![
            segment(corners[0], corners[1], 1),
            segment(corners[1], corners[2], 2),
            arc,
        ];
        let strip = extruded(&mut world, 1, 0.0, &[ProfileLoop { segments, corners }], 5.0);
        let mut cut = world.clone();
        let around = block(&mut cut, 2, Vec3::new(-20.0, -20.0, 0.0), Vec3::new(6.0, 20.0, 5.0));
        let left = cut
            .boolean(around, &[strip], BoolOp::Subtract)
            .expect("a block with a slit")
            .bodies[0];
        for (world, body, joint) in [(&world, strip, Joint::LooksOut), (&cut, left, Joint::LooksIn)] {
            let top = |face: &FaceRef<'_>| face.space_box().min.z > 4.0;
            let face = world.body(body).faces().find(top).expect("a face there");
            let turns_at = |x: f64| -> Vec<Turn<'_>> {
                let is_there = |turn: &Turn<'_>| turn.is_at(Vec3::new(x, 0.0, 5.0));
                turns_of(face).filter(is_there).collect()
            };
            let (tips, square) = (turns_at(0.0), turns_at(6.0));
            assert_eq!([tips.len(), square.len()], [2; 2]);
            for turn in tips {
                let [own, beside] = [turn.own(), turn.beside()].map(|rim| rim.expect("a direction"));
                assert_eq!(turn.joint(&own, &beside, 3.0), Some(joint));
                // Clear of each other only from about a hundredth of a millimetre and more away.
                assert_eq!(turn.joint(&own, &beside, 0.01), None);
                // Nearest to a point past the tip is the tip on both.
                assert!(turn.is_past_tip(&own, &beside, 3.0));
                let on_the_other = turn.nearest_beside(Vec3::new(3.0, 0.4, 5.0)).expect("a direction");
                assert!(!turn.is_past_tip(&own, &on_the_other, 3.0));
            }
            for turn in square {
                let [own, beside] = [turn.own(), turn.beside()].map(|rim| rim.expect("a direction"));
                assert!(!turn.is_past_tip(&own, &beside, 3.0));
            }
        }
    }

    #[test]
    fn behind_a_round_turned_inside_out_comes_the_face_on_its_other_side() {
        let mut world = World::new();
        let body = rounded_block(&mut world);
        let front = face_at(&world, body, Vec3::new(11.0, 0.0, 5.0));
        let (at, left) = (
            Vec3::new(0.0, 2.0, 5.0),
            face_at(&world, body, Vec3::new(0.0, 11.0, 5.0)),
        );
        let past = Vec3::new(2.5, 1.0, 5.0);
        assert_eq!(behind(&world, left, at, past, -3.0), [front]);
        // Over the round, whose image passes over the point, and with an image of the round that keeps its sides.
        assert_eq!(behind(&world, left, at, Vec3::new(1.0, 1.5, 5.0), -3.0), []);
        assert_eq!(behind(&world, left, at, past, -1.5), []);
    }

    #[test]
    fn behind_two_rounds_in_a_row_comes_the_face_past_both() {
        // A block of 20 by 20 whose corner in the origin is turned by an eighth of a circle of radius 2 and one of
        // radius 1 that goes on from it.
        let mut world = World::new();
        let half = sqrt(0.5);
        let (first, second) = (Vec3::new(2.0, 1.0 + half, 0.0), Vec3::new(2.0 - half, 1.0, 0.0));
        let corners = vec![
            Vec3::new(0.0, 1.0 + half, 0.0),
            Vec3::new(2.0 - 2.0 * half, 1.0 - half, 0.0),
            Vec3::new(2.0 - half, 0.0, 0.0),
            Vec3::new(20.0, 0.0, 0.0),
            Vec3::new(20.0, 20.0, 0.0),
            Vec3::new(0.0, 20.0, 0.0),
        ];
        let arc = |centre: Vec3, r: f64, eighth: f64, n: u32| ProfileSegment {
            curve: Curve::Circle(Circle::new(
                Frame::new(centre, Vec3::Z, Vec3::X).expect("not parallel"),
                r,
            )),
            t0: PI + eighth * PI / 4.0,
            t1: PI + (eighth + 1.0) * PI / 4.0,
            direction: Direction::Along,
            name: Name::numbered(None, Token::Arc, n),
        };
        let mut segments = vec![arc(first, 2.0, 0.0, 1), arc(second, 1.0, 1.0, 2)];
        segments.extend((2..6).map(|i| segment(corners[i], corners[(i + 1) % 6], i as u32 + 1)));
        let body = extruded(&mut world, 1, 0.0, &[ProfileLoop { segments, corners }], 10.0);
        let (at, left) = (
            Vec3::new(0.0, 1.0 + half, 5.0),
            face_at(&world, body, Vec3::new(0.0, (21.0 + half) / 2.0, 5.0)),
        );
        let front = face_at(&world, body, Vec3::new((22.0 - half) / 2.0, 0.0, 5.0));
        assert_eq!(behind(&world, left, at, Vec3::new(3.0, 1.0, 5.0), -3.0), [front]);
        // Past the first round and over the second.
        assert_eq!(behind(&world, left, at, Vec3::new(1.1, 0.5, 5.0), -3.0), []);
        // The image of the second alone is turned inside out: the first ends that of the side as a round does.
        assert_eq!(behind(&world, left, at, Vec3::new(1.8, 1.0, 5.0), -1.5), []);
    }

    #[test]
    fn past_a_rounded_corner_the_faces_past_its_rounds_come_but_for_those_the_point_lies_over() {
        // The three edges at a corner of a block have rounds of radius 2, which meet in an eighth of a ball.
        let mut world = World::new();
        let body = block(&mut world, 1, Vec3::ZERO, Vec3::new(20.0, 20.0, 10.0));
        let corner = Vec3::new(0.0, 0.0, 10.0);
        let edges = [Vec3::ZERO, Vec3::new(20.0, 0.0, 10.0), Vec3::new(0.0, 20.0, 10.0)];
        let edges = edges.map(|end| edge(&world, body, corner, end));
        blended(&mut world, body, &edges, BlendSection::circular(Law::Constant(2.0)));
        let top = face_at(&world, body, Vec3::new(11.0, 11.0, 10.0));
        let front = face_at(&world, body, Vec3::new(11.0, 0.0, 4.0));
        let along_front = Vec3::new(5.0, 2.0, 10.0);
        // Below the ball the point lies over the upright round, which passes over it itself.
        assert_eq!(
            behind(&world, top, along_front, Vec3::new(1.0, 1.0, 7.0), -3.0),
            [front]
        );
        assert_eq!(
            behind(&world, top, along_front, Vec3::new(3.0, 1.0, 7.0), -3.0),
            [front]
        );
    }
}
