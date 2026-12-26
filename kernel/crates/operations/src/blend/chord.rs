//! Whether a chamfer that is measured from its edge ([`pm_geometry::EdgeChord`]) has a cross section at a place of that
//! edge, by its measures alone.
//!
//! The plane across the edge cuts the body on either side of the edge in a way over its faces, and the measures name one
//! point on each: the first at the given length from the edge, or the first on the chord at the given angle in the other
//! one. Both points determine the chord. So a single place can prove that the chamfer does not exist, whatever the rest
//! of its band does and however far its construction came:
//!
//! | In the plane across the edge | What it proves |
//! |---|---|
//! | Both ways come to their contact point, and the chord cuts the edge off | Nothing: here is a cross section |
//! | Both contact points lie on faces of the body, and the chord runs through the edge or over it | There is no chamfer of these measures |
//! | A way never comes to its contact point | There is no chamfer of these measures |
//!
//! Where a way comes to an edge of the body, it goes on ([`way_over_the_body`]):
//!
//! | The edge | The way beyond it |
//! |---|---|
//! | Smooth | Over the next face, on which the contact point of the band moves on as well |
//! | Sharp | Over the surface of the face it leaves, as the band takes that support beyond its rim, where the next face trims it |
//! | The blended edge itself | Ends: it has come around the body |
//!
//! A surface goes on beyond a sharp edge without end, however far the body reaches: the chord meets a plane face far
//! behind its rim, and the next face trims the chamfer long before. So the way over it proves something only where it
//! closes or runs away from the chord for good ([`OnTheWay`]).
//!
//! Beyond a smooth edge at which a face of the blended edge ends, a length has a second place: the one on the surface of
//! that face. The chamfer keeps the chord on the surfaces of its two faces where the next face trims it, as an older round
//! beside the edge does. Nothing is proven then unless it is proven for both places. An angle has no such second place:
//! a chord that the next face trims runs through that face, and the way over it finds it there.

use std::cmp::Ordering;

use pm_face_algorithms::prelude::*;
use pm_face_algorithms::{Containment, Crossing, Transition};
use pm_geometric_algorithms::prelude::*;
use pm_geometric_algorithms::{ContactWay, OnTheWay, SoughtContact};
use pm_geometry::{BlendSection, CurveEval, EdgeChord, PCurveEval, SectionStop, SupportSide, SurfaceEval};
use pm_numerics::{
    Comparison, LINEAR_RESOLUTION, MIN_FEATURE_FACTOR, Vec2, Vec3, clamp_exact, classify, compare_exact,
    compare_parameters, larger_tolerance, parameter_step, part_bounds,
};
use pm_oriented_geometry::faces_space_box;
use pm_oriented_geometry::prelude::*;
use pm_topology::{BlendKind, EdgeId, EdgeRef, FaceId, FaceRef, LaneRef, VertexRef, World};

use super::BlendError;
use super::definition::Chain;
use super::trace::support_lanes;

/// Over how many faces a way is followed before it proves nothing. A plane cuts a wall of a body in few faces, and a way
/// that winds over more, such as over the turns of a thread, has left the edge it is measured from far behind.
const WAY_FACES: usize = 64;

/// Into how many parts a rim of the face of a chamfer is divided to ask at the places between them whether the face
/// keeps to its chords ([`keep_to_their_chords`]). A rim beyond a contact curve is one of the chamfer with a blend built
/// after it; it leaves the contact curve and comes back to it at its ends, where the support begins again between the
/// two, and lies the farthest beyond it in between.
const RIM_PARTS: usize = 4;

/// The failure that the first of `places` on `edge` proves of the chamfer `section`, measured from the edge (see the
/// module): [`BlendError::AngleMisses`] where the way beside the angle has no contact point and the faces turn there by
/// no more than the angle, so that the chord meets the tangent plane at the edge at no length; otherwise
/// [`BlendError::NoSection`] as a geometric limit, since closer to the edge a shorter chord meets the faces as their
/// tangent planes do.
///
/// # Parameters
/// - `edge`: the edge with the convexity of its blend.
/// - `section`: the cross section, its sides in the order of the supports of the edge ([`support_lanes`]).
/// - `places`: the parameters of the edge to ask, in this order, a place at an end of the edge just inside it
///   ([`clear_of_the_ends`]).
///
/// # Returns
/// Empty where no place proves anything, and for a section that is not measured from its edge.
///
/// # Preconditions
/// The edge has a lane in each direction, and every place lies in its range.
///
/// # Cost
/// The box of the body, and per place that of [`way_over_the_body`] on both sides.
pub(super) fn refusal(
    world: &World,
    (edge, convex): (EdgeId, bool),
    section: &BlendSection,
    places: impl IntoIterator<Item = f64>,
) -> Option<BlendError> {
    let chord = section.edge_chord()?;
    let across = AcrossTheEdge::new(world, (edge, convex));
    places.into_iter().find_map(|t| {
        let across = across.at(clear_of_the_ends(across.edge, t));
        let limit = || Some(BlendError::NoSection(edge, SectionStop::limit(across.t)));
        let ways = match chord {
            EdgeChord::Lengths([left, right]) => {
                let ways = [
                    across.way_to_length(SupportSide::Left, left),
                    across.way_to_length(SupportSide::Right, right),
                ];
                if ways.iter().flatten().any(WayOverTheBody::never_comes) {
                    return limit();
                }
                let [left, right] = ways;
                [left?, right?]
            }
            EdgeChord::LengthAngle { side, length, angle } => {
                let given = across.way_to_length(side, length)?;
                if given.never_comes() {
                    return limit();
                }
                let mut other = None;
                for from in given.contacts()? {
                    let found = across.way_to_chord((side, from), angle)?;
                    if found.met.is_some() {
                        other = Some(found);
                    }
                }
                let Some(other) = other else {
                    return match chord.lengths_at(across.edge.convexity(across.t).signed_angle().abs()) {
                        Some(_) => limit(),
                        None => Some(BlendError::AngleMisses(edge, across.t)),
                    };
                };
                match side {
                    SupportSide::Left => [given, other],
                    SupportSide::Right => [other, given],
                }
            }
        };
        match ways.map(|way| way.only_contact_on_a_face()) {
            [Some(left), Some(right)] if !EdgeChord::cuts_off([left, right], across.place) => limit(),
            _ => None,
        }
    })
}

/// The plane across a blended edge at a place of it, in which the measures of a chamfer name its contact points.
#[derive(Clone, Copy)]
struct AcrossTheEdge<'w> {
    world: &'w World,
    edge: EdgeRef<'w>,
    /// The lanes of the edge in its supports, left and right ([`support_lanes`]).
    lanes: [LaneRef<'w>; 2],
    /// No two points of the body lie farther apart.
    reach: f64,
    /// The place by the parameter of the edge.
    t: f64,
    /// The point of the edge there and its derivative.
    place: (Vec3, Vec3),
}

impl<'w> AcrossTheEdge<'w> {
    /// The plane across `edge`, given with the convexity of its blend, at the start of the edge.
    ///
    /// # Preconditions
    /// The edge has a lane in each direction.
    ///
    /// # Cost
    /// The box of the body.
    fn new(world: &'w World, (edge, convex): (EdgeId, bool)) -> Self {
        let edge = world.edge(edge);
        let lanes = support_lanes(edge, convex);
        AcrossTheEdge {
            world,
            edge,
            lanes,
            reach: faces_space_box(lanes[0].face().body().faces()).diagonal(),
            t: edge.t0(),
            place: (edge.curve().eval(edge.t0()), edge.curve().derivative(edge.t0())),
        }
    }

    /// The plane across the same edge at its parameter `t`, which lies in its range.
    fn at(self, t: f64) -> Self {
        let place = (self.edge.curve().eval(t), self.edge.curve().derivative(t));
        AcrossTheEdge { t, place, ..self }
    }

    /// The way over the face on `side` and on to the contact point at a length ([`way_over_the_body`]).
    fn way_to_length(&self, side: SupportSide, length: f64) -> Option<WayOverTheBody> {
        self.way(side, &SoughtContact::at_length(self.place, length, self.reach))
    }

    /// The way over the other face than that on the side of the contact point `from`, and on to the chord at `angle` in
    /// `from` ([`way_over_the_body`]).
    fn way_to_chord(&self, from: (SupportSide, Vec3), angle: f64) -> Option<WayOverTheBody> {
        let sought = SoughtContact::at_angle(self.place, from, angle, self.reach);
        self.way(from.0.other(), &sought)
    }

    fn way(&self, side: SupportSide, sought: &SoughtContact) -> Option<WayOverTheBody> {
        way_over_the_body(self.world, self.lanes[side.index()], self.t, sought)
    }

    /// The chords between the two contact points that the measures `chord` name here, each from the left one to the
    /// right one: one for every two places at which the contact points may lie ([`WayOverTheBody::contacts`]).
    ///
    /// # Returns
    /// Empty where one of the contact points is unknown or does not exist.
    ///
    /// # Cost
    /// One way per side, and with an angle one per place of the given contact point.
    fn chords(&self, chord: EdgeChord) -> Vec<[Vec3; 2]> {
        let places = |way: Option<WayOverTheBody>| -> Vec<Vec3> {
            way.and_then(|way| way.contacts().map(Iterator::collect))
                .unwrap_or_default()
        };
        match chord {
            EdgeChord::Lengths([left, right]) => {
                let right = places(self.way_to_length(SupportSide::Right, right));
                places(self.way_to_length(SupportSide::Left, left))
                    .into_iter()
                    .flat_map(|left| right.iter().map(move |&right| [left, right]))
                    .collect()
            }
            EdgeChord::LengthAngle { side, length, angle } => places(self.way_to_length(side, length))
                .into_iter()
                .flat_map(|from| {
                    places(self.way_to_chord((side, from), angle))
                        .into_iter()
                        .map(move |to| match side {
                            SupportSide::Left => [from, to],
                            SupportSide::Right => [to, from],
                        })
                })
                .collect(),
        }
    }
}

/// A contact point as the way over the body comes to it.
#[derive(Clone, Copy, Debug)]
enum Contact {
    /// On a face.
    OnFace(Vec3),
    /// On the surface of a face, beyond a sharp edge at which the face ends.
    BeyondItsFace(Vec3),
}

/// The place of `edge` nearest to `t` at which the plane across it stays clear of the vertices at its ends, by the
/// minimum feature size at their tolerance. Where a face stands across the edge at its end, the plane there holds the
/// rims of the faces beside the edge, and a way over them would run along these.
///
/// # Returns
/// The place; the middle of an edge that is too short for both distances.
///
/// # Cost
/// The derivatives of the edge at its ends.
fn clear_of_the_ends(edge: EdgeRef<'_>, t: f64) -> f64 {
    let (first, last) = (edge.t0(), edge.t1());
    let inside = |end: Option<VertexRef<'_>>, at: f64| {
        let clear = end.map_or(0.0, |vertex| MIN_FEATURE_FACTOR * vertex.tolerance());
        parameter_step(clear, edge.curve().derivative(at).length()).unwrap_or(0.0)
    };
    let (lo, hi) = (first + inside(edge.start(), first), last - inside(edge.end(), last));
    match compare_parameters(lo, hi) {
        Comparison::Less => clamp_exact(t, lo, hi, "a place of an edge against the part of it clear of its ends"),
        Comparison::Within | Comparison::Greater => (first + last) / 2.0,
    }
}

/// What the way over the body from the edge tells about the place of a contact point.
#[derive(Clone, Copy, Debug)]
struct WayOverTheBody {
    /// Where the way comes to it; none where it never does.
    met: Option<Contact>,
    /// Whether it has a place on the surface of the first face beyond the smooth edge at which that face ends; never
    /// where that face does not end at a smooth edge.
    on_the_first_surface: OnTheWay<Vec3>,
}

impl WayOverTheBody {
    /// Whether a contact point at a length has no place at all.
    fn never_comes(&self) -> bool {
        self.met.is_none() && self.on_the_first_surface == OnTheWay::Never
    }

    /// The places at which the chamfer may have the contact point of a length; empty where one of them is unknown.
    fn contacts(&self) -> Option<impl Iterator<Item = Vec3>> {
        let met = self.met.map(|contact| match contact {
            Contact::OnFace(point) | Contact::BeyondItsFace(point) => point,
        });
        let second = match self.on_the_first_surface {
            OnTheWay::At(point) => Some(point),
            OnTheWay::Never => None,
            OnTheWay::Unknown => return None,
        };
        Some(met.into_iter().chain(second))
    }

    /// The contact point where it lies on a face and has no other place.
    fn only_contact_on_a_face(self) -> Option<Vec3> {
        match (self.met, self.on_the_first_surface) {
            (Some(Contact::OnFace(point)), OnTheWay::Never) => Some(point),
            _ => None,
        }
    }
}

/// The way over the body in the plane across an edge to the contact point `sought`, from the edge at its parameter `t`
/// over the face of `lane` and on over the edges it comes to, as the module tells it.
///
/// # Returns
/// Empty where nothing is proven: the way over a face is not found ([`SoughtContact::way_over`]), begins outside it as
/// at some corners, runs along an edge or through a vertex, or nothing tells where it leads beyond a sharp edge.
///
/// # Cost
/// Per face the way over its surface and its crossings with the loops of the face.
fn way_over_the_body(world: &World, lane: LaneRef<'_>, t: f64, sought: &SoughtContact) -> Option<WayOverTheBody> {
    let blended = lane.edge().id();
    let mut face = lane.face().id();
    let (mut start, mut towards) = (lane.pcurve().eval(t), lane.inward(t));
    let mut on_the_first_surface = OnTheWay::Never;
    for passed in 0..WAY_FACES {
        let on = world.face(face);
        let way = sought.way_over(on.surface(), start, towards)?;
        let point = |at: f64| way.curve.eval(at);
        let rim = first_rim(on, &way)?;
        let lies_beyond = |at: f64| {
            rim.as_ref()
                .is_some_and(|rim| compare_parameters(at, rim.at) == ahead_on(&way))
        };
        let met = match (&rim, way.contact) {
            (_, OnTheWay::At(at)) if !lies_beyond(at) => Some(Contact::OnFace(point(at))),
            (Some(rim), _) if rim.edge == blended => None,
            (Some(rim), beyond) if world.edge(rim.edge).is_smooth() => {
                if passed == 0 {
                    on_the_first_surface = beyond.map(point);
                }
                (face, start) = rim.next?;
                towards = (way.curve.derivative(rim.at) * (way.range.1 - way.range.0)).normalized()?;
                continue;
            }
            (_, OnTheWay::At(at)) => Some(Contact::BeyondItsFace(point(at))),
            (_, OnTheWay::Never) => None,
            (_, OnTheWay::Unknown) => return None,
        };
        return Some(WayOverTheBody {
            met,
            on_the_first_surface,
        });
    }
    None
}

/// How the parameter of a place on `way` compares with that of a place before it.
fn ahead_on(way: &ContactWay) -> Comparison {
    match compare_exact(
        way.range.0,
        way.range.1,
        "the ends of a way as it was made, whose order is its direction",
    ) {
        Ordering::Less | Ordering::Equal => Comparison::Greater,
        Ordering::Greater => Comparison::Less,
    }
}

/// The edge over which a way leaves a face.
struct Rim {
    /// The parameter of the way there.
    at: f64,
    edge: EdgeId,
    /// The face beyond the edge, with the parameters of the place on it; empty at the boundary of a sheet.
    next: Option<(FaceId, Vec2)>,
}

/// The first edge over which `way` leaves `face`, on whose boundary it begins; none where it stays on it to its end.
///
/// The way begins on the face where a crossing at its start enters the face, or where the first one farther on leaves
/// it: of a way that closes, whose start is its end, the crossings name that place only once, and by its end where the
/// way runs against its curve.
///
/// # Returns
/// Empty where nothing is told: the crossings fail, or the way begins outside the face, runs along its boundary or
/// leaves it in a vertex.
///
/// # Cost
/// That of [`FaceAlgorithmsFaceRef::crossings`].
fn first_rim(face: FaceRef<'_>, way: &ContactWay) -> Option<Option<Rim>> {
    let along = ahead_on(way) == Comparison::Greater;
    let (lo, hi) = if along { way.range } else { (way.range.1, way.range.0) };
    let mut crossings: Vec<Crossing> = face.crossings(&way.curve, &way.pcurve, lo, hi, way.tolerance).ok()?;
    // A crossing tells its sides along the curve: where the way runs against it, it enters the face where the curve
    // leaves it.
    let (entering, leaving) = if along {
        (Transition::Entering, Transition::Leaving)
    } else {
        crossings.reverse();
        (Transition::Leaving, Transition::Entering)
    };
    let at_the_start = |crossing: &&Crossing| {
        let joint = crossing.lanes.iter().fold(way.tolerance, |joint, span| {
            larger_tolerance(joint, way.tolerance + face.lane_at(span.lane).edge().tolerance())
        });
        way.curve
            .eval(crossing.t0)
            .coincides(way.curve.eval(way.range.0), joint)
    };
    let mut crossings = crossings.iter().peekable();
    let begins = crossings.next_if(at_the_start);
    if begins.is_some_and(|begins| begins.kind != entering || !begins.in_a_point()) {
        return None;
    }
    let Some(leaves) = crossings.find(|crossing| crossing.kind != Transition::Touching || !crossing.in_a_point())
    else {
        return begins.map(|_| None);
    };
    let (true, true, [span]) = (leaves.kind == leaving, leaves.in_a_point(), &leaves.lanes[..]) else {
        return None;
    };
    let lane = face.lane_at(span.lane);
    let next = lane
        .partner()
        .map(|beyond| (beyond.face().id(), beyond.pcurve().eval(span.lane_t0)));
    Some(Some(Rim {
        at: span.t0,
        edge: lane.edge().id(),
        next,
    }))
}

/// Whether the chord from a contact point on `face` to the one on the other face leads out of the material over `face`,
/// on a concave edge out of the air: a point of it lies on the other side of the face, over its inside, by more than
/// `tol`. The points are asked from the middle of the chord on, each half as far from the contact point as the one
/// before, until the chord has risen over the tangent plane there by no more than that.
///
/// The tangent plane alone proves nothing: the face may bend up to the chord behind the contact point, or end there at
/// a smooth edge beyond which the next face does. Such a chord runs along the body, not over it.
///
/// # Parameters
/// - `from`, `to`: the contact point on `face` and the other one.
/// - `depth`: how deep `to` lies below the tangent plane of `face` at `from`, on the side the chord should lead to.
/// - `into`: the sign of that side along the outward normal, −1 on a convex edge.
/// - `tol`: how far a point of the chord may be off, the tolerances of both contact curves.
///
/// # Cost
/// One comparison where the chord does not rise over the tangent plane. Otherwise per point the nearest point of the
/// surface ([`GeometricAlgorithmsSurface::project`]) and its place in the face, up to log2(−`depth` / `tol`) points.
pub(super) fn leads_out(face: FaceRef<'_>, (from, to): (Vec3, Vec3), (depth, into): (f64, f64), tol: f64) -> bool {
    let region = face.uv_box();
    let mut part = 0.5;
    loop {
        match classify(depth * part, tol) {
            Comparison::Within | Comparison::Greater => return false,
            Comparison::Less => {}
        }
        let point = from + (to - from) * part;
        let (foot, _) = face.surface().project(point, region);
        let below = (point - face.surface().eval(foot.x, foot.y)).dot(face.normal(foot)) * into;
        if classify(below, tol) == Comparison::Less && face.classify(foot) == Containment::Inside {
            return true;
        }
        part /= 2.0;
    }
}

/// A body and the chains of its edges along which a call builds its blends.
type Along<'a> = (&'a World, &'a [Chain]);

/// Whether the faces of the chamfers of a call that was built on the sharp edges under older rounds keep to the chords
/// that their measures name: where a chamfer is measured from its edge, no rim of its face lies beyond a contact point.
///
/// An older round built again after the chamfer can reach over the strip beside it. The face of the chamfer grows then
/// until both meet, and what lies beyond its contact points is no chamfer of these measures.
///
/// # Parameters
/// - `faces`: blend faces of `world` with the rims they have in the end; those of the call of the number `call` are
///   asked.
/// - `given`: the body with its older rounds. Only along its edges the measures bind.
/// - `sharp`: the body without them, on which the call was built.
///
/// # Returns
/// True also where nothing is told: for a rim beyond the ends of the given edges, where a contact point is unknown, and
/// for a chamfer that is not measured from its edge.
///
/// # Cost
/// The box of the body per edge of the chains; per place on a rim the nearest point of the edges of its chamfer and the
/// ways to both contact points there.
pub(super) fn keep_to_their_chords(
    (world, faces): (&World, &[FaceId]),
    given: Along<'_>,
    sharp: Along<'_>,
    call: u32,
) -> bool {
    let bound: Vec<EdgeRef<'_>> = {
        let (world, chains) = given;
        chains
            .iter()
            .flat_map(|chain| chain.edges.iter().map(|&edge| world.edge(edge)))
            .collect()
    };
    let measured: Vec<(AcrossTheEdge<'_>, EdgeChord)> = sharp
        .1
        .iter()
        .flat_map(|chain| chain.edges.iter().map(move |&edge| (chain, edge)))
        .filter_map(|(chain, edge)| {
            let chord = chain.section_along(edge).edge_chord()?;
            Some((AcrossTheEdge::new(sharp.0, (edge, chain.convex)), chord))
        })
        .collect();
    faces.iter().all(|&face| {
        let face = world.face(face);
        let Some(BlendKind::Section(_, Some(record))) = face.blend() else {
            return true;
        };
        if record.call().number != call {
            return true;
        }
        let own: Vec<(AcrossTheEdge<'_>, EdgeChord)> = measured
            .iter()
            .filter(|(across, _)| record.is_between(across.lanes.map(|lane| lane.face().name())))
            .copied()
            .collect();
        face.edges().all(|rim| {
            // The rim lies on the face up to its tolerance, the contact points on their faces up to the resolution.
            let tol = rim.tolerance() + LINEAR_RESOLUTION;
            let inner = part_bounds(rim.t0(), rim.t1(), RIM_PARTS).skip(1).take(RIM_PARTS - 1);
            inner.map(|t| rim.curve().eval(t)).all(|point| {
                let Some((across, chord)) = beside(&own, point, tol) else {
                    return true;
                };
                if !bound.iter().any(|edge| holds(*edge, across.place.0, tol)) {
                    return true;
                }
                let chords = across.chords(chord);
                chords.is_empty() || chords.iter().any(|&chord| lies_between(chord, point, tol))
            })
        })
    })
}

/// Whether `edge` passes through `point` up to `tol`.
fn holds(edge: EdgeRef<'_>, point: Vec3, tol: f64) -> bool {
    let (_, far) = edge.curve().project(point, edge.t0(), edge.t1());
    classify(far, tol) != Comparison::Greater
}

/// The plane across the nearest of `edges` that holds `point` up to `tol`, with the measures of the chamfer there.
/// Empty where the nearest place is an end of an edge that the point lies beyond, or so close to one that the plane is
/// not clear of what stands there ([`clear_of_the_ends`]).
fn beside<'w>(
    edges: &[(AcrossTheEdge<'w>, EdgeChord)],
    point: Vec3,
    tol: f64,
) -> Option<(AcrossTheEdge<'w>, EdgeChord)> {
    let (across, chord, t, _) = edges
        .iter()
        .map(|&(across, chord)| {
            let edge = across.edge;
            let (t, far) = edge.curve().project(point, edge.t0(), edge.t1());
            (across, chord, t, far)
        })
        .min_by(|a, b| compare_exact(a.3, b.3, "which of several edges is the nearest; a tie keeps the first"))?;
    let across = across.at(t);
    let off = (point - across.place.0).dot(across.place.1.normalized()?);
    let in_the_plane = classify(off, tol) == Comparison::Within;
    let clear = compare_parameters(clear_of_the_ends(across.edge, t), t) == Comparison::Within;
    (in_the_plane && clear).then_some((across, chord))
}

/// Whether `point` lies between the ends of a chord along it, up to `tol`; a point beside the chord counts by its foot.
fn lies_between([left, right]: [Vec3; 2], point: Vec3, tol: f64) -> bool {
    let Some(along) = (right - left).normalized() else {
        return true;
    };
    let from_the_left = classify((point - left).dot(along), tol) != Comparison::Less;
    let to_the_right = classify((point - right).dot(along), tol) != Comparison::Greater;
    from_the_left && to_the_right
}

#[cfg(test)]
mod tests {
    use std::f64::consts::{FRAC_PI_2, PI, TAU};
    use std::sync::Arc;

    use pm_geometry::{Circle, Curve, EdgeChord, Frame, Law, SupportSide, Surface};
    use pm_naming::{Name, Token};
    use pm_numerics::{Vec3, asin, cos, sin, sqrt};
    use pm_topology::{BodyId, Direction};

    use super::super::{BlendChainSpec, BlendOptions, Propagation, SectionCourses, definition};
    use super::*;
    use crate::blend_tests::{blend_sections, edge_between, halved_rod};
    use crate::boolean_tests::{ball, block, column_on, extruded, name_all};
    use crate::tests::segment;
    use crate::{BoolOp, OperationsWorld, ProfileLoop, ProfileSegment};

    /// The height of the prisms of the tests.
    const HEIGHT: f64 = 10.0;

    fn middle_of(world: &World, edge: EdgeId) -> f64 {
        let e = world.edge(edge);
        (e.t0() + e.t1()) / 2.0
    }

    /// The refusal of `chord` in the middle of `edge`, convex, its sides in the order of the supports.
    fn refused(world: &World, edge: EdgeId, chord: EdgeChord) -> Option<BlendError> {
        let section = Arc::new(BlendSection::EdgeChord(chord));
        refusal(world, (edge, true), &section, [middle_of(world, edge)])
    }

    /// The chain of a chamfer of the lengths `lengths` along `edge` alone.
    fn chain_of(world: &World, body: BodyId, edge: EdgeId, lengths: [f64; 2]) -> Vec<Chain> {
        let spec = BlendChainSpec {
            edges: vec![edge],
            section: Arc::new(BlendSection::EdgeChord(EdgeChord::Lengths(lengths))),
            skip_unblendable: false,
            courses: SectionCourses::default(),
        };
        let alone = (|_| false, Propagation::default().kink());
        definition::chains_of_whole_edges(world, body, &[spec], alone).expect("a chain")
    }

    #[test]
    fn a_chamfer_keeps_to_its_chords_where_it_ends_at_its_contact_points_or_before() {
        let mut world = World::new();
        let body = block(&mut world, 1, Vec3::ZERO, Vec3::new(HEIGHT, HEIGHT, HEIGHT));
        name_all(&mut world);
        let edge = edge_between(&world, body, Vec3::ZERO, Vec3::new(HEIGHT, 0.0, 0.0));
        let sharp = world.clone();
        let section = Arc::new(BlendSection::EdgeChord(EdgeChord::Lengths([3.0, 2.0])));
        let made = blend_sections(&mut world, body, &[(vec![edge], section)], BlendOptions::default())
            .expect("a chamfer of a block");
        let face = world.face(made.faces[0]);
        let call = face.blend().and_then(BlendKind::call).expect("a chamfer").number;
        let kept = |lengths: [f64; 2], call: u32| {
            let chains = chain_of(&sharp, body, edge, lengths);
            keep_to_their_chords((&world, &made.faces), (&sharp, &chains), (&sharp, &chains), call)
        };
        // Lengths that the chamfer has, or that would reach farther than it does.
        for lengths in [[3.0, 2.0], [3.1, 2.0], [3.0, 2.1]] {
            assert!(kept(lengths, call), "{lengths:?}");
        }
        // Lengths beyond whose contact points it goes on, on one side or the other.
        for lengths in [[2.9, 2.0], [3.0, 1.9], [2.9, 2.1]] {
            assert!(!kept(lengths, call), "{lengths:?}");
        }
        // The chamfer of another call is not asked, and off the given edges the lengths bind nothing.
        assert!(kept([2.9, 2.0], call + 1));
        let shorter = chain_of(&sharp, body, edge, [2.9, 2.0]);
        assert!(keep_to_their_chords(
            (&world, &made.faces),
            (&sharp, &[]),
            (&sharp, &shorter),
            call
        ));
    }

    fn is_plane(face: FaceRef<'_>) -> bool {
        matches!(face.surface(), Surface::Plane(_))
    }

    /// The side of the section of the convex `edge` whose support is a face of which `of` holds.
    fn side_of(world: &World, edge: EdgeId, of: impl Fn(FaceRef<'_>) -> bool) -> SupportSide {
        let lanes = support_lanes(world.edge(edge), true);
        [SupportSide::Left, SupportSide::Right]
            .into_iter()
            .find(|side| of(lanes[side.index()].face()))
            .expect("a face of the edge")
    }

    /// The vertical edge of `body` through (x, y).
    fn upright_edge(world: &World, body: BodyId, (x, y): (f64, f64)) -> EdgeId {
        edge_between(world, body, Vec3::new(x, y, 0.0), Vec3::new(x, y, HEIGHT))
    }

    fn at_degrees(side: SupportSide, length: f64, degrees: f64) -> EdgeChord {
        EdgeChord::LengthAngle {
            side,
            length,
            angle: degrees.to_radians(),
        }
    }

    /// The arc of radius `radius` about `centre` between two angles about z, counted from x, which the outline of a prism
    /// follows from the first to the second.
    fn arc(centre: Vec3, radius: f64, (from, to): (f64, f64), number: u32) -> ProfileSegment {
        ProfileSegment {
            curve: Curve::Circle(Circle::new(
                Frame::new(centre, Vec3::Z, Vec3::X).expect("not parallel"),
                radius,
            )),
            t0: from,
            t1: to,
            direction: Direction::Along,
            name: Name::numbered(None, Token::Circle, number),
        }
    }

    /// The prism over one loop of straight sides through `corners`, of which the side from the corner `k` on is replaced
    /// by the arc given with `k`.
    fn prism(
        world: &mut World,
        corners: Vec<Vec3>,
        rounds: impl IntoIterator<Item = (usize, ProfileSegment)>,
    ) -> BodyId {
        let mut segments: Vec<ProfileSegment> = (0..corners.len())
            .map(|i| segment(corners[i], corners[(i + 1) % corners.len()], i as u32 + 1))
            .collect();
        for (k, round) in rounds {
            segments[k] = round;
        }
        let body = extruded(world, 1, 0.0, &[ProfileLoop { segments, corners }], HEIGHT);
        name_all(world);
        body
    }

    /// A prism whose cross section has a side of 10 along x that ends at the origin, from which a slope of the width
    /// `width` falls off by 30°. Beyond the slope the outline goes on in an arc of radius 5 that bends down to the
    /// vertical, smoothly from the slope or, `sharp`, from a corner of 20° more. The edge at the origin.
    fn slope_beside_a_side(world: &mut World, width: f64, sharp: bool) -> EdgeId {
        const ROUND: f64 = 5.0;
        let falls = 30.0f64.to_radians();
        let foot = Vec3::new(width * cos(falls), -width * sin(falls), 0.0);
        // The arc runs from the angle `from` about its centre, where its tangent falls by 90° − `from`, down to 0.
        let from = (if sharp { 40.0f64 } else { 60.0 }).to_radians();
        let centre = foot - Vec3::new(cos(from), sin(from), 0.0) * ROUND;
        let corners = vec![
            Vec3::ZERO,
            Vec3::new(-10.0, 0.0, 0.0),
            Vec3::new(-10.0, -20.0, 0.0),
            Vec3::new(centre.x + ROUND, -20.0, 0.0),
            Vec3::new(centre.x + ROUND, centre.y, 0.0),
            foot,
        ];
        let body = prism(world, corners, [(4, arc(centre, ROUND, (0.0, from), 5))]);
        upright_edge(world, body, (0.0, 0.0))
    }

    /// Whether the outward normal of `face` at the origin of its parameters is that of the upper side of the prisms, y.
    fn looks_up(face: FaceRef<'_>) -> bool {
        face.normal(Vec2::ZERO).dot(Vec3::Y) > 1.0 - 1e-9
    }

    #[test]
    fn a_chord_that_leaves_a_plane_behind_misses_it_unless_a_face_that_goes_on_from_the_plane_catches_it() {
        // Behind a corner no face goes on from the slope. Without one the round that does bends down to the chord, and
        // of a slope of 30 the wall below the round: it ends 0.3 short of the chord, at a sharp edge.
        for (width, sharp, caught) in [(1.0, false, true), (1.0, true, false), (30.0, false, true)] {
            let mut world = World::new();
            let edge = slope_beside_a_side(&mut world, width, sharp);
            let on_the_side = side_of(&world, edge, looks_up);
            // Both faces open by 30°: at 25° the chord meets the slope, or its plane beyond the foot.
            assert_eq!(refused(&world, edge, at_degrees(on_the_side, 0.5, 25.0)), None);
            let expected = (!caught).then(|| BlendError::AngleMisses(edge, middle_of(&world, edge)));
            assert_eq!(
                refused(&world, edge, at_degrees(on_the_side, 0.5, 35.0)),
                expected,
                "{width}, sharp {sharp}"
            );
            // Two lengths ask for no angle.
            assert_eq!(refused(&world, edge, EdgeChord::Lengths([0.5, 0.5])), None);
        }
    }

    #[test]
    fn the_planes_beside_an_edge_prove_no_limit_where_the_body_goes_on_from_one_of_them() {
        // The slope of 30° beside the edge holds no chord of 35°, neither where a round goes on from it, which catches
        // that chord, nor behind a corner, where nothing does.
        for (sharp, caught) in [(false, true), (true, false)] {
            let mut world = World::new();
            let edge = slope_beside_a_side(&mut world, 1.0, sharp);
            // A chamfer is given by the sides of its chain seen from outside, on a convex edge the exchanged ones of its
            // supports.
            let on_the_side = side_of(&world, edge, looks_up).other();
            let section = Arc::new(BlendSection::EdgeChord(at_degrees(on_the_side, 0.5, 35.0)));
            let body = world
                .edge(edge)
                .faces()
                .next()
                .expect("a side of the prism")
                .body()
                .id();
            match blend_sections(&mut world, body, &[(vec![edge], section)], BlendOptions::default()) {
                Ok(_) => assert!(caught),
                Err(BlendError::NoSection(of, stop)) => {
                    assert!(caught && of == edge && stop.rejection.is_some(), "{stop:?}");
                }
                Err(BlendError::AngleMisses(of, _)) => assert!(!caught && of == edge),
                Err(other) => panic!("{other:?}"),
            }
        }
    }

    #[test]
    fn a_round_that_goes_on_into_a_plane_catches_no_chord_where_only_its_circle_would() {
        // From the side along x a round of radius 5 falls off by 10° to 20°, and from there a plane by 20°. A chord at 11°
        // meets the round. One at 30° would meet its circle again, 3 farther than the round ends; the body goes on along
        // the plane, away from it.
        const ROUND: f64 = 5.0;
        let mut world = World::new();
        let on_the_circle = |falls: f64| {
            let falls = falls.to_radians();
            Vec3::new(sin(falls), cos(falls), 0.0) * ROUND
        };
        let centre = -on_the_circle(10.0);
        let smooth = centre + on_the_circle(20.0);
        let fall = 20.0f64.to_radians();
        let foot = smooth + Vec3::new(cos(fall), -sin(fall), 0.0) * 8.0;
        let corners = vec![
            Vec3::ZERO,
            Vec3::new(-10.0, 0.0, 0.0),
            Vec3::new(-10.0, -10.0, 0.0),
            Vec3::new(foot.x, -10.0, 0.0),
            foot,
            smooth,
        ];
        let round = arc(centre, ROUND, (70.0f64.to_radians(), 80.0f64.to_radians()), 6);
        let body = prism(&mut world, corners, [(5, round)]);
        let edge = upright_edge(&world, body, (0.0, 0.0));
        let on_the_side = side_of(&world, edge, looks_up);
        assert_eq!(refused(&world, edge, at_degrees(on_the_side, 0.2, 11.0)), None);
        assert_eq!(
            refused(&world, edge, at_degrees(on_the_side, 0.2, 30.0)),
            Some(BlendError::AngleMisses(edge, middle_of(&world, edge)))
        );
    }

    #[test]
    fn a_chord_at_an_angle_is_proven_to_miss_from_both_places_of_its_length_or_not_at_all() {
        // The side from the edge at the origin ends after 1 at a hollow round of radius 5, which rises from there. The
        // point 2 from the edge lies on the round, 0.1 higher, or on the plane of the side. The slope on the other side
        // falls off by 30°, and from the higher point the chord falls by 2.9° more than from the plane.
        const HOLLOW: f64 = 5.0;
        let fall = 30.0f64.to_radians();
        let centre = Vec3::new(-1.0, HOLLOW, 0.0);
        let (first, last) = (-FRAC_PI_2 - fall, -FRAC_PI_2);
        let top = centre + Vec3::new(cos(first), sin(first), 0.0) * HOLLOW;
        let foot = Vec3::new(cos(fall), -sin(fall), 0.0) * 3.0;
        let corners = vec![
            Vec3::ZERO,
            Vec3::new(-1.0, 0.0, 0.0),
            top,
            Vec3::new(top.x, -10.0, 0.0),
            Vec3::new(foot.x, -10.0, 0.0),
            foot,
        ];
        // The outline runs up the round against its circle.
        let mut round = arc(centre, HOLLOW, (first, last), 2);
        round.direction = Direction::Against;
        let mut world = World::new();
        let body = prism(&mut world, corners, [(1, round)]);
        let edge = upright_edge(&world, body, (0.0, 0.0));
        let side = side_of(&world, edge, looks_up);
        assert_eq!(refused(&world, edge, at_degrees(side, 2.0, 26.0)), None);
        // From the round it misses the slope, and from the plane it meets it.
        assert_eq!(refused(&world, edge, at_degrees(side, 2.0, 29.0)), None);
        let misses = Some(BlendError::AngleMisses(edge, middle_of(&world, edge)));
        assert_eq!(refused(&world, edge, at_degrees(side, 2.0, 31.0)), misses);
    }

    #[test]
    fn a_place_at_an_end_of_an_edge_is_asked_clear_of_the_vertex_there() {
        let mut world = World::new();
        let (_, edge) = halved_rod(&mut world, 1.0, HEIGHT);
        let e = world.edge(edge);
        let clear = MIN_FEATURE_FACTOR * LINEAR_RESOLUTION;
        let (start, end) = (e.t0(), e.t1());
        assert!((clear_of_the_ends(e, start) - (start + clear)).abs() < 1e-12);
        assert!((clear_of_the_ends(e, end) - (end - clear)).abs() < 1e-12);
        assert_eq!(clear_of_the_ends(e, start + 3.0), start + 3.0);
        // The flat ends of the rod stand across the edge there, and the proof does not run along their rims.
        let too_long = Arc::new(BlendSection::EdgeChord(EdgeChord::Lengths([2.1; 2])));
        for t in [start, end] {
            let limit = BlendError::NoSection(edge, SectionStop::limit(clear_of_the_ends(e, t)));
            assert_eq!(refusal(&world, (edge, true), &too_long, [t]), Some(limit));
        }
        // A ring has no vertex, and an edge shorter than twice the distance only its middle.
        let mut world = World::new();
        let ball = ball(&mut world, 1, Vec3::ZERO, 2.0);
        let above = block(&mut world, 2, Vec3::new(-3.0, -3.0, 1.0), Vec3::new(3.0, 3.0, 3.0));
        world.boolean(ball, &[above], BoolOp::Subtract).expect("a flat");
        let ring = world.body(ball).edges().next().expect("the rim of the flat");
        assert!(ring.is_ring());
        assert_eq!(clear_of_the_ends(ring, ring.t0()), ring.t0());
        let mut world = World::new();
        let thin = block(&mut world, 1, Vec3::ZERO, Vec3::new(5.0, 5.0, 1.5 * clear));
        let across = |z: f64| Vec3::new(5.0, 5.0, z);
        let short = world.edge(edge_between(&world, thin, across(0.0), across(1.5 * clear)));
        let middle = (short.t0() + short.t1()) / 2.0;
        assert_eq!(clear_of_the_ends(short, short.t0()), middle);
    }

    #[test]
    fn a_way_that_comes_back_to_the_edge_has_passed_every_length_and_only_the_surface_of_its_first_face_may_hold_one() {
        // A drop of three arcs: two of radius 4 that meet in the edge at the origin, about (2√3, ±2), and one of radius 1
        // about (2√3 + √5, 0) that both go on into smoothly. No point of it lies farther than 6.7 from the edge.
        const WIDE: f64 = 4.0;
        const NARROW: f64 = 1.0;
        let (along, beside) = (2.0 * sqrt(3.0), 2.0);
        let tip = Vec3::new(along + sqrt(5.0), 0.0, 0.0);
        // The point where the wide arc on the side `up` of the drop ends, on the line through both centres.
        let meets = |up: f64| {
            let centre = Vec3::new(along, -up * beside, 0.0);
            centre + (tip - centre) * (WIDE / (WIDE - NARROW))
        };
        let turn = asin(beside / (WIDE - NARROW));
        let rounds = [
            arc(Vec3::new(along, beside, 0.0), WIDE, (7.0 * PI / 6.0, TAU - turn), 1),
            arc(tip, NARROW, (-turn, turn), 2),
            arc(Vec3::new(along, -beside, 0.0), WIDE, (turn, 5.0 * PI / 6.0), 3),
        ];
        let mut world = World::new();
        let corners = vec![Vec3::ZERO, meets(-1.0), meets(1.0)];
        let body = prism(&mut world, corners, rounds.into_iter().enumerate());
        let edge = upright_edge(&world, body, (0.0, 0.0));
        let limit = Some(BlendError::NoSection(edge, SectionStop::limit(middle_of(&world, edge))));
        for swapped in [false, true] {
            let of = |length: f64| {
                let lengths = if swapped { [1.0, length] } else { [length, 1.0] };
                refused(&world, edge, EdgeChord::Lengths(lengths))
            };
            assert_eq!(of(6.5), None);
            // Beyond the tip, but on the cylinder of the wide arc: the tip may trim a chamfer that keeps its chord there.
            assert_eq!(of(7.5), None);
            assert_eq!(of(8.1), limit);
        }
    }

    #[test]
    fn a_chord_beside_a_ball_is_caught_by_it_at_every_angle() {
        // A ball of radius 20 cut 10 above its centre: the flat of radius 10√3 opens by 60° against it.
        let mut world = World::new();
        let ball = ball(&mut world, 1, Vec3::ZERO, 20.0);
        let above = block(
            &mut world,
            2,
            Vec3::new(-30.0, -30.0, 10.0),
            Vec3::new(30.0, 30.0, 30.0),
        );
        world.boolean(ball, &[above], BoolOp::Subtract).expect("a flat");
        name_all(&mut world);
        let rim = world.body(ball).edges().next().expect("the rim of the flat").id();
        let flat = side_of(&world, rim, is_plane);
        for degrees in [50.0, 60.0, 61.0, 89.0] {
            assert_eq!(refused(&world, rim, at_degrees(flat, 2.0, degrees)), None, "{degrees}");
        }
    }

    #[test]
    fn a_length_that_no_point_of_a_support_reaches_is_a_limit_of_the_size() {
        let mut world = World::new();
        let (_, edge) = halved_rod(&mut world, 1.0, HEIGHT);
        let round = side_of(&world, edge, |face| !is_plane(face));
        let lengths = |on_the_round: f64| {
            let mut lengths = [0.5; 2];
            lengths[round.index()] = on_the_round;
            EdgeChord::Lengths(lengths)
        };
        assert_eq!(refused(&world, edge, lengths(1.9)), None);
        let middle = middle_of(&world, edge);
        assert_eq!(
            refused(&world, edge, lengths(2.1)),
            Some(BlendError::NoSection(edge, SectionStop::limit(middle)))
        );
        // A round has no measure from the edge.
        let ball = Arc::new(BlendSection::circular(Law::Constant(0.1)));
        assert_eq!(refusal(&world, (edge, true), &ball, [middle]), None);
    }

    #[test]
    fn a_chord_over_its_edge_is_a_limit_of_the_size_where_both_contact_points_lie_on_their_faces() {
        // A groove of radius 1 along z, its axis 0.5 above the top y = 0 of a block: from the edge at x = √3/2 it falls
        // to its bottom and has come up again to the other rim, √3 away. A contact point farther away lies on the face
        // of the groove only where its other side stands higher, in a step; from there the chord leads over the edge.
        for step in [false, true] {
            let mut world = World::new();
            let body = block(
                &mut world,
                1,
                Vec3::new(-10.0, -10.0, 0.0),
                Vec3::new(10.0, 0.0, HEIGHT),
            );
            if step {
                let higher = block(&mut world, 2, Vec3::new(-9.0, -1.0, 0.0), Vec3::new(0.0, 0.4, HEIGHT));
                world.boolean(body, &[higher], BoolOp::Unite).expect("a step");
            }
            let axis = Frame::new(Vec3::new(0.0, 0.5, -1.0), Vec3::Z, Vec3::X).expect("not parallel");
            let groove = column_on(&mut world, 3, axis, 1.0, HEIGHT + 2.0);
            world.boolean(body, &[groove], BoolOp::Subtract).expect("a groove");
            name_all(&mut world);
            let edge = upright_edge(&world, body, (sqrt(3.0) / 2.0, 0.0));
            let on_the_groove = |length: f64| {
                let mut lengths = [0.5; 2];
                lengths[side_of(&world, edge, |face| !is_plane(face)).index()] = length;
                refused(&world, edge, EdgeChord::Lengths(lengths))
            };
            assert_eq!(on_the_groove(1.0), None);
            let over = step.then(|| BlendError::NoSection(edge, SectionStop::limit(middle_of(&world, edge))));
            assert_eq!(on_the_groove(1.8), over);
        }
    }

    #[test]
    fn a_chord_leads_out_where_a_point_of_it_lies_over_the_face_and_not_where_the_face_bends_up_to_it() {
        // A hollow round of radius 2 rises from the end of a floor along x, smoothly, up to the sharp edge 1 farther and
        // 0.268 higher. A wall falls off from there.
        const HOLLOW: f64 = 2.0;
        let mut world = World::new();
        let rises = 30.0f64.to_radians();
        let centre = Vec3::new(0.0, HOLLOW, 0.0);
        let top = centre + Vec3::new(sin(rises), -cos(rises), 0.0) * HOLLOW;
        let corners = vec![
            top,
            Vec3::ZERO,
            Vec3::new(-5.0, 0.0, 0.0),
            Vec3::new(-5.0, -5.0, 0.0),
            Vec3::new(top.x, -5.0, 0.0),
        ];
        // The outline runs along it from the top down, against its circle.
        let mut round = arc(centre, HOLLOW, (-FRAC_PI_2, -FRAC_PI_2 + rises), 1);
        round.direction = Direction::Against;
        let body = prism(&mut world, corners, [(0, round)]);
        let of = |is: fn(FaceRef<'_>) -> bool| {
            let mut faces = world.body(body).faces().filter(|&face| is(face));
            faces.next().expect("a face of the prism")
        };
        let hollow = of(|face| !is_plane(face));
        let floor = of(|face| looks_up(face) && is_plane(face));
        let tol = 2.0 * LINEAR_RESOLUTION;
        // From the smooth edge, `rise` over the floor on the wall: the hollow round lies x²/4 over the floor at x.
        let from = Vec3::new(0.0, 0.0, 5.0);
        let leads =
            |face: FaceRef<'_>, rise: f64| leads_out(face, (from, Vec3::new(top.x, rise, 5.0)), (-rise, -1.0), tol);
        // It passes the round 0.01 above it at a fifth of its way.
        assert!(leads(hollow, 0.1));
        // Over the floor it does not lead: that lies behind.
        assert!(!leads(floor, 0.1));
        // A rise of less than what the points may be off, or a chord that the round meets before: nothing leads out.
        assert!(!leads(hollow, 0.5 * tol));
        assert!(!leads(hollow, 1e-4));
        // Into the material.
        assert!(!leads(hollow, -0.1));
        // From the floor out over it.
        let behind = Vec3::new(-2.0, 0.0, 5.0);
        assert!(leads_out(
            floor,
            (behind, Vec3::new(top.x, 0.2, 5.0)),
            (-0.2, -1.0),
            tol
        ));
    }
}
