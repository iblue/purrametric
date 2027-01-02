//! The questions of low dimension before two faces are intersected: a vertex on an edge or a face, an edge against an
//! edge or a face. Each answers with the sum of the tolerances of both objects (a face counts with the linear
//! resolution) and only with what lies in the interior of both: a hit at the end of an edge or on the boundary of a
//! face belongs to the question of lower dimension.

use std::cmp::Ordering;
use std::f64::consts::FRAC_PI_2;
use std::sync::Arc;

use pm_geometric_algorithms::prelude::*;
use pm_geometric_algorithms::{
    Contact, ContactContinuation, CurveIntersection, CurvePoint, CurveQuestion, CurveSurfaceIntersection,
    CurveSurfacePoint, IntersectionAnswers, IntersectionContinuation, IntersectionError, Zone,
};
use pm_geometry::{
    Carrier, Continuation, Curve, CurveContinuation, CurveDomain, CurveEval, DomainLimit, NormalCone, PCurve,
    PCurveEval, Surface, SurfaceEval,
};
use pm_numerics::{
    Box2, Comparison, LINEAR_RESOLUTION, MIN_FEATURE_FACTOR, Vec2, Vec3, clamp_exact, classify as classify_value,
    compare_exact, compare_parameters, compare_with_tolerance, first_order_reach, larger_exact, larger_tolerance,
    parameter_step, same_parameter, second_order_reach, sin, smaller_exact, zone_side,
};
use pm_oriented_geometry::prelude::*;
use pm_topology::{EdgeRef, FaceRef, LaneRef, VertexRef};

use crate::classify::classify;
use crate::crossings::crossings;
use crate::enclosed_face::EnclosedFace;
use crate::face_face::piece_class;
use crate::{Containment, EdgeFaceIntersection, EdgeFacePoint, EdgeFaceSection, ExtendedEdge, FaceAlgorithmsEdgeRef};

/// True if `p`, with the tolerance `tol`, lies at an end vertex of the edge: within the sum of `tol` and the tolerance
/// of that vertex. A ring edge has no ends.
fn at_end(edge: EdgeRef<'_>, p: Vec3, tol: f64) -> bool {
    edge.vertices().any(|v| v.point().coincides(p, tol + v.tolerance()))
}

/// See [`crate::FaceAlgorithmsVertexRef::on_edge`].
pub(crate) fn on_edge(vertex: VertexRef<'_>, edge: EdgeRef<'_>) -> Option<f64> {
    let p = vertex.point();
    let tol = vertex.tolerance();
    let (t, distance) = edge.project(p);
    (classify_value(distance, tol + edge.tolerance()) == Comparison::Within && !at_end(edge, p, tol)).then_some(t)
}

/// See [`crate::FaceAlgorithmsVertexRef::on_face`].
pub(crate) fn on_face(vertex: VertexRef<'_>, face: FaceRef<'_>) -> Option<Vec2> {
    // At a corner of the face (within the tolerances of both vertices) the vertex lies on its rim, not inside: known
    // without projecting onto the surface.
    let at_corner = face.lanes().filter_map(|l| l.start_vertex()).any(|corner| {
        corner
            .point()
            .coincides(vertex.point(), corner.tolerance() + vertex.tolerance())
    });
    if at_corner {
        return None;
    }
    let reach = vertex.tolerance() + LINEAR_RESOLUTION;
    let (uv, _) = face.surface().project_within(vertex.point(), face.uv_box(), reach)?;
    (classify(face, uv) == Containment::Inside).then_some(uv)
}

/// See [`crate::FaceAlgorithmsEdgeRef::intersect_edge`].
pub(crate) fn intersect_edge(edge: EdgeRef<'_>, other: EdgeRef<'_>) -> Result<CurveIntersection, IntersectionError> {
    let tol = edge.tolerance() + other.tolerance();
    // A meeting at an end vertex of either edge belongs to the question of the vertex ([`at_end`]): the curves are not
    // asked for it, and need not follow each other beyond the end to classify it.
    let ends = |of: EdgeRef<'_>, within: f64| {
        of.vertices()
            .map(|v| Zone::new(v.point(), within + v.tolerance()))
            .collect::<Vec<_>>()
    };
    let zones: Vec<Zone> = ends(edge, other.tolerance())
        .into_iter()
        .chain(ends(other, edge.tolerance()))
        .collect();
    // Each edge is followed beyond the ends of its data along its continuation.
    let mut x = edge.curve().intersect_curve_knowing(
        other.curve(),
        (edge.t0(), edge.t1()),
        (other.t0(), other.t1()),
        tol,
        [&|| continuation(edge), &|| continuation(other)],
        &zones,
    )?;
    // A meeting whose zone holds an end vertex that lies on the other curve is the meeting at that vertex: the zone of
    // a crossing by the first order, that of a touch by the second, both over the width of the meeting at the vertex.
    let in_zone_of_end = |p: &CurvePoint, (e, o): (EdgeRef<'_>, EdgeRef<'_>), (t, s): (f64, f64)| match p.contact {
        Contact::Transversal => crossing_at_end(e, o, (t, s), p.position, tol),
        Contact::Tangential => touch_at_end(e, o, (t, s), p.position, tol),
    };
    x.points.retain(|p| {
        !at_end(edge, p.position, other.tolerance())
            && !at_end(other, p.position, edge.tolerance())
            && !in_zone_of_end(p, (edge, other), (p.t, p.s))
            && !in_zone_of_end(p, (other, edge), (p.s, p.t))
    });
    Ok(x)
}

/// See [`crate::FaceAlgorithmsEdgeRef::self_crossings`].
pub(crate) fn self_crossings(edge: EdgeRef<'_>) -> Result<CurveIntersection, IntersectionError> {
    let tol = 2.0 * edge.tolerance();
    let closed = edge.is_closed() || edge.is_ring();
    let mut x = edge.curve().self_crossings((edge.t0(), edge.t1()), closed, tol, None)?;
    x.points.retain(|p| !at_end(edge, p.position, edge.tolerance()));
    Ok(x)
}

/// True if the curves of `edge` and `other` cross at `position` (at the parameters `t` on `edge` and `s` on `other`)
/// within the zone of a crossing at an end vertex of `edge` that lies on `other` ([`end_in_zone`]): within the reach
/// w / sin β at which two curves crossing at the angle β part by the width w of the meeting at the vertex by their
/// first order ([`first_order_reach`]). Within that width the crossing lies anywhere in the stretch; where the stretch
/// holds the vertex, the crossing is the meeting at the vertex, which the question of lower dimension (the vertex on
/// `other`) has. Two edges that leave a vertex they share at a flat angle meet there over that stretch, and their
/// curves may cross anywhere in it; two edges whose ends lie apart within the tolerance of the vertex may run past
/// each other and cross beside it.
///
/// # Cost
/// The first derivatives of both curves at the crossing; a projection onto `other` per end vertex in the zone.
pub(crate) fn crossing_at_end(
    edge: EdgeRef<'_>,
    other: EdgeRef<'_>,
    (t, s): (f64, f64),
    position: Vec3,
    tol: f64,
) -> bool {
    let (Some(te), Some(to)) = (
        edge.curve().derivative(t).normalized(),
        other.curve().derivative(s).normalized(),
    ) else {
        return false;
    };
    let sine = te.cross(to).length();
    end_in_zone(
        edge,
        position,
        tol,
        |width| first_order_reach(sine, width),
        |q| other.project(q).1,
        other.tolerance(),
    )
}

/// True if the curves of `edge` and `other` touch at `position` (at the parameters `t` on `edge` and `s` on
/// `other`) within the zone of a touch at an end vertex of `edge` that lies on `other` ([`end_in_zone`]): within the
/// distance over which two curves whose curvatures differ as theirs do stay within the width of the meeting at the
/// vertex by their second order ([`second_order_reach`]). The touch is the one at the vertex, which the question of
/// lower dimension (the vertex on `other`) has.
///
/// # Cost
/// The second derivatives of both curves at the touch; a projection onto `other` per end vertex in the zone.
pub(crate) fn touch_at_end(
    edge: EdgeRef<'_>,
    other: EdgeRef<'_>,
    (t, s): (f64, f64),
    position: Vec3,
    tol: f64,
) -> bool {
    let (Some(ke), Some(ko)) = (
        edge.curve().derivatives(t, 2).curvature(),
        other.curve().derivatives(s, 2).curvature(),
    ) else {
        return false;
    };
    let difference = (ke - ko).length();
    end_in_zone(
        edge,
        position,
        tol,
        |width| second_order_reach(difference, width),
        |q| other.project(q).1,
        other.tolerance(),
    )
}

/// True if the curve of `edge` touches the surface of `face` at `point` within the zone of a touch at an end vertex
/// of `edge` that lies on the surface ([`end_in_zone`], over the [`second_order_reach`] of the touch): the touch is the
/// one at the vertex, which the question of lower dimension (the vertex on the face) has. The curvatures differ by the normal curvature of the surface along
/// the tangent of the curve against that of the curve, both along the normal of the surface
/// ([`pm_geometry::SurfaceDerivatives::normal_curvature_gap`]).
///
/// # Cost
/// The second derivatives of the curve and the surface at the touch; a projection onto the surface per end vertex in
/// the zone.
pub(crate) fn touch_at_end_on_face(edge: EdgeRef<'_>, face: FaceRef<'_>, point: &CurveSurfacePoint, tol: f64) -> bool {
    let surface = face.surface();
    let c = edge.curve().derivatives(point.t, 2);
    let d = surface.derivatives(point.uv.x, point.uv.y, 2);
    let Some(gap) = d.normal_curvature_gap(&c) else {
        return false;
    };
    let difference = gap.abs();
    let range = face.uv_box();
    end_in_zone(
        edge,
        point.position,
        tol,
        |width| second_order_reach(difference, width),
        |q| surface.project(q, range).1,
        LINEAR_RESOLUTION,
    )
}

/// True if an end vertex of `edge` lies within the zone of a meeting at `position` and on the other object. The zone
/// is the distance `reach` gives for the width of the meeting at the vertex ([`meeting_width`]): how far from the
/// meeting the two objects stay within that width of each other by the order of their contact (infinite where they do
/// not part by it). On the other object the vertex lies within the sum of its tolerance and `other_tol`, by the
/// distance `distance_to_other` gives.
///
/// # Preconditions
/// `reach` gives a distance that is not negative and not NaN.
///
/// # Cost
/// Per end vertex a call of `reach`; a call of `distance_to_other` per end vertex in the zone.
fn end_in_zone(
    edge: EdgeRef<'_>,
    position: Vec3,
    tol: f64,
    reach: impl Fn(f64) -> f64,
    distance_to_other: impl Fn(Vec3) -> f64,
    other_tol: f64,
) -> bool {
    edge.vertices().any(|v| {
        let in_zone = match zone_side(v.point().dist(position), reach(meeting_width(tol, v))) {
            Comparison::Less | Comparison::Within => true,
            Comparison::Greater => false,
        };
        in_zone
            && match classify_value(distance_to_other(v.point()), v.tolerance() + other_tol) {
                Comparison::Less | Comparison::Within => true,
                Comparison::Greater => false,
            }
    })
}

/// The highest order by which two objects that touch at a vertex part from it where only the vertex joins them: 3, that
/// of a section that continues its support with its curvature. A touch along a common tangent alone has the order 2.
const DEPARTURE_ORDER: f64 = 3.0;

/// Whether the stretch `t0` to `t1` of `edge`, over which it stays within `tol` of another object, is the departure of
/// the two from a vertex that `is_shared` says bounds both: the stretch then belongs to the vertex, as a touch there
/// does.
///
/// Where two objects part from the vertex as c · sⁿ over the length s, the stretch ends where that is the tolerance, at
/// an angle whose sine is its slope n · c · sⁿ⁻¹ there: s times the sine is n times the distance reached. So the
/// stretch is a departure where s times the sine at its far end is at most [`DEPARTURE_ORDER`] times the width of the
/// meeting at the vertex ([`meeting_width`]). An edge that lies on the other object first and then turns off from it
/// has a stretch as long as it lies there, with the sine of the turn; one whose stretch reaches its other end never
/// parts. A stretch that ends at the boundary of the other object before the two part counts as a departure: the
/// meeting with the boundary there is a question of lower dimension.
///
/// # Parameters
/// - `sine_at`: the sine of the angle at which the edge leaves the other object at the start (false) or the end (true)
///   of the stretch; none where a direction is not defined, then it is no departure.
///
/// # Cost
/// Two points of the curve and one call of `sine_at`.
pub(crate) fn departs_from_shared_vertex(
    edge: EdgeRef<'_>,
    (t0, t1): (f64, f64),
    is_shared: impl Fn(VertexRef<'_>) -> bool,
    sine_at: impl Fn(bool) -> Option<f64>,
    tol: f64,
) -> bool {
    let (start, end) = (edge.curve().eval(t0), edge.curve().eval(t1));
    [(edge.start(), start, end, true), (edge.end(), end, start, false)]
        .into_iter()
        .any(|(vertex, near, far, far_is_end)| {
            let Some(vertex) = vertex.filter(|&v| is_shared(v)) else {
                return false;
            };
            let beyond = if far_is_end { edge.end() } else { edge.start() };
            let reaches = |v: VertexRef<'_>, p: Vec3| v.point().coincides(p, v.tolerance() + tol);
            if !reaches(vertex, near) || beyond.is_some_and(|v| reaches(v, far)) {
                return false;
            }
            sine_at(far_is_end).is_some_and(|sine| {
                match classify_value(near.dist(far) * sine, DEPARTURE_ORDER * meeting_width(tol, vertex)) {
                    Comparison::Less | Comparison::Within => true,
                    Comparison::Greater => false,
                }
            })
        })
}

/// The width of a meeting with the tolerance `tol` at the vertex `v`: `tol` and twice the tolerance of the vertex. The
/// end of an edge lies within the tolerance of the vertex, and so does the place of the other object that the vertex
/// lies on, so the two may lie that far apart at the vertex.
fn meeting_width(tol: f64, v: VertexRef<'_>) -> f64 {
    tol + 2.0 * v.tolerance()
}

/// See [`crate::FaceAlgorithmsEdgeRef::crosses_only_at_shared_vertex`].
pub(crate) fn crosses_only_at_shared_vertex(edge: EdgeRef<'_>, other: EdgeRef<'_>) -> bool {
    let mut shared = edge.vertices().filter(|v| other.vertices().any(|w| w.id() == v.id()));
    let (Some(vertex), None) = (shared.next(), shared.next()) else {
        return false;
    };
    let (Some((cone_a, a_end)), Some((cone_b, b_end))) = (leaving(edge, vertex), leaving(other, vertex)) else {
        return false;
    };
    let (least, largest) = cone_a.angles_to(&cone_b);
    if compare_exact(
        least,
        0.0,
        "an angle between cones grown by the angular resolution: the growth is the tolerance, and a tie separates \
         nothing",
    ) != Ordering::Greater
    {
        return false;
    }
    let tol = edge.tolerance() + other.tolerance();
    let v = vertex.point();
    let parting = sin(smaller_exact(
        least,
        FRAC_PI_2,
        "an angle cut to the right angle, beyond which two vectors part by the longer one; a tie changes nothing",
    ));
    let ends = larger_exact(
        a_end.dist(v),
        b_end.dist(v),
        "distances of the two ends from one vertex, the larger of which bounds both; a tie changes nothing",
    );
    let reach = ends + (tol + a_end.dist(b_end)) / parting;
    let steepest = sin(clamp_exact(
        FRAC_PI_2,
        least,
        largest,
        "the right angle cut to the angles between two cones, the angle among them of the largest sine; a tie \
         changes nothing",
    ));
    let zone = first_order_reach(steepest, meeting_width(tol, vertex));
    let within = |distance: f64, tolerance: f64| match classify_value(distance, tolerance) {
        Comparison::Less | Comparison::Within => true,
        Comparison::Greater => false,
    };
    within(reach, zone)
        && (within(b_end.dist(v), vertex.tolerance() + other.tolerance())
            || within(a_end.dist(v), vertex.tolerance() + edge.tolerance()))
}

/// The cone of the tangents of `edge` over its range from the hull the curve stores
/// ([`pm_geometry::CurveEval::hull_tangent_cone`]), turned to point away from its end vertex `vertex`, and the point
/// of the curve at that end. Empty where the vertex is at both ends of the edge and where the cone is not narrower
/// than π/2, which then no longer holds every sum of its directions.
///
/// # Preconditions
/// `vertex` is a vertex of `edge`.
fn leaving(edge: EdgeRef<'_>, vertex: VertexRef<'_>) -> Option<(NormalCone, Vec3)> {
    let at = |end: Option<VertexRef<'_>>| end.is_some_and(|end| end.id() == vertex.id());
    let (t, turned) = match (at(edge.start()), at(edge.end())) {
        (true, false) => (edge.t0(), false),
        (false, true) => (edge.t1(), true),
        (true, true) | (false, false) => return None,
    };
    let cone = edge.curve().hull_tangent_cone(edge.t0(), edge.t1());
    let narrow = compare_exact(
        cone.half_angle(),
        FRAC_PI_2,
        "a half angle grown by the angular resolution against the right angle: the growth is the tolerance",
    ) == Ordering::Less;
    let cone = if turned {
        NormalCone::new(-cone.axis(), cone.half_angle())
    } else {
        cone
    };
    narrow.then(|| (cone, edge.curve().eval(t)))
}

/// True if the zone of the meeting `p` of `edge` with `face`, a crossing or a touch, reaches the boundary of the face:
/// the edge stays within the tolerance `tol` of the surface from the meeting up to a place of the boundary. Within the
/// tolerance the meeting lies anywhere in that stretch, and where the stretch meets the boundary it is a place of the
/// boundary, which the question of the edge against the edges of the face answers. E.g. an edge that runs along a wall
/// up to the round at its foot touches the round at its rim, and the touch is only found somewhere near it.
///
/// The zone reaches along the edge as far as a curve that crosses a surface at the angle β leaves its tolerance, tol /
/// sin β ([`first_order_reach`]), and no farther than one does whose curvature differs from that of the surface
/// ([`second_order_reach`]); for a touch the second alone. Where the edge leaves the face within that reach, the place
/// where it does is found by halving the stretch, and the zone reaches it if the edge lies within the tolerance there:
/// both reaches are those of one order alone and may be longer than the zone.
///
/// Only a zone longer than the minimum size of an edge with that tolerance ([`MIN_FEATURE_FACTOR`] times it) is
/// asked, for a crossing one at an angle below about 5.7°. A shorter zone is false.
///
/// # Cost
/// The second derivatives of the curve and the surface per meeting; for a longer zone two evaluations, two projections
/// and two classifications, and per end beyond the face as many again per halving of the reach down to the linear
/// resolution.
fn zone_reaches_boundary(edge: EdgeRef<'_>, face: FaceRef<'_>, p: &CurveSurfacePoint, tol: f64) -> bool {
    let (curve, surface) = (edge.curve(), face.surface());
    let c = curve.derivatives(p.t, 2);
    let Some(tangent) = c.at(1).normalized() else {
        return false;
    };
    let bend = surface.derivatives(p.uv.x, p.uv.y, 2).normal_curvature_gap(&c);
    let reach = match (p.contact, bend) {
        (Contact::Transversal, bend) => smaller_exact(
            first_order_reach(tangent.dot(surface.normal(p.uv.x, p.uv.y)), tol),
            bend.map_or(f64::INFINITY, |gap| second_order_reach(gap, tol)),
            "two upper bounds of one length: a tie changes nothing",
        ),
        (Contact::Tangential, Some(gap)) => second_order_reach(gap, tol),
        (Contact::Tangential, None) => return false,
    };
    match compare_with_tolerance(reach, MIN_FEATURE_FACTOR * tol, LINEAR_RESOLUTION) {
        Comparison::Less | Comparison::Within => return false,
        Comparison::Greater => {}
    }
    let step = reach / c.at(1).length();
    let foot = |t: f64| surface.project(curve.eval(t), face.uv_box());
    let kept = |t: f64| {
        clamp_exact(
            t,
            edge.t0(),
            edge.t1(),
            "a parameter of the stretch about a meeting, kept on the edge",
        )
    };
    [kept(p.t - step), kept(p.t + step)].into_iter().any(|end| {
        let (mut inside, mut beyond) = (p.t, end);
        if classify(face, foot(beyond).0) == Containment::Inside {
            return false;
        }
        while !same_parameter(inside, beyond) && !curve.eval(inside).coincides(curve.eval(beyond), LINEAR_RESOLUTION) {
            let middle = (inside + beyond) / 2.0;
            match classify(face, foot(middle).0) {
                Containment::Inside => inside = middle,
                Containment::Outside | Containment::Boundary(..) => beyond = middle,
            }
        }
        match classify_value(foot(inside).1, tol) {
            Comparison::Less | Comparison::Within => true,
            Comparison::Greater => false,
        }
    })
}

/// See [`crate::FaceAlgorithmsEdgeRef::intersect_surface`]: the faces of the edge carry it with the curves of its
/// lanes, and its continuation ([`continuation`]) is what its curve has beyond the ends of its data.
pub(crate) fn intersect_surface(
    edge: EdgeRef<'_>,
    surface: &Surface,
    (t0, t1): (f64, f64),
    uv: Box2,
    tol: f64,
) -> Result<CurveSurfaceIntersection, IntersectionError> {
    // Within the parameter resolution an end of the range reaches the end of a domain, which is then that end.
    let holds = |d: CurveDomain| {
        d.range
            .is_some_and(|r| same_parameter(r.lo(), t0) && same_parameter(r.hi(), t1))
    };
    assert!(
        holds(edge.curve().domain(t0, t1)) && edge.lanes().all(|lane| holds(lane.pcurve().domain(t0, t1))),
        "the curve of edge {:?} and the curves of its lanes are intersected within their domains, got [{t0}, {t1}]",
        edge.id()
    );
    let lanes: Vec<Carrier<'_>> = edge
        .lanes()
        .map(|lane| Carrier {
            surface: lane.face().surface(),
            pcurve: lane.pcurve().clone(),
        })
        .collect();
    let question = CurveQuestion {
        curve: edge.curve(),
        surface,
        range: (t0, t1),
        uv,
        tol,
        known: &lanes,
        continued: may_continue(edge).then(|| edge.tolerance()),
    };
    let beyond = || continuation(edge);
    match edge.world().scope() {
        Some(scope) => scope.slot::<IntersectionAnswers>().intersect_curve(&question, &beyond),
        None => edge
            .curve()
            .intersect_surface_knowing(surface, (t0, t1), uv, tol, &lanes, &beyond),
    }
}

/// See [`crate::FaceAlgorithmsEdgeRef::extended_beyond`].
pub(crate) fn extended_beyond(
    edge: EdgeRef<'_>,
    continuation: &dyn Continuation,
    end: usize,
    reach: f64,
    grown: Option<&CurveContinuation>,
) -> Result<ExtendedEdge, DomainLimit> {
    assert!(
        end <= 1,
        "an edge is extended beyond its start (0) or its end (1), got {end}"
    );
    let lanes: Vec<_> = edge.lanes().collect();
    assert!(
        lanes.len() == 2,
        "an edge extended across the end of its data has two lanes, got {}",
        lanes.len()
    );
    // The curves extended: those the operation got at the other end, or the curve of the edge with the curves of its
    // lanes as they lie now. Aligning a loop may have moved one by a period since the continuation was made from
    // them, and the extension is laid where they lie.
    let own = grown.cloned().unwrap_or_else(|| CurveContinuation {
        curve: edge.curve().clone(),
        pcurves: [lanes[0], lanes[1]].map(continuation_pcurve),
    });
    let data = own.curve.given();
    let short = data.range.is_some_and(|range| {
        let (at, beyond) = if end == 0 {
            (range.lo(), Comparison::Less)
        } else {
            (range.hi(), Comparison::Greater)
        };
        compare_parameters(reach, at) == beyond
    });
    assert!(
        short,
        "the curve of edge {:?} is extended where its data end before the reach {reach}, at its end {end}",
        edge.id()
    );
    let joined = continuation.extended(&own, end, reach)?;
    Ok(ExtendedEdge { end, reach, joined })
}

/// The PCurve used both to seed the continuation and to join the traced data to the Lane.
/// On a plane a separately fitted PCurve can have a different degree or run past the data.
/// Express the complete bounded intersection Curve in the plane when its height permits
/// that conversion. Keep its knots and end limits so all three Curves join at the same parameter.
///
/// # Cost
/// One shared clone for matching data. A planar conversion checks the height over the knot
/// intervals and builds one PCurve of the same size as the intersection Curve.
fn continuation_pcurve(lane: LaneRef<'_>) -> PCurve {
    let curve = lane.edge().curve();
    let original = lane.pcurve();
    if let (Curve::Nurbs(data), Surface::Plane(plane)) = (curve, lane.face().surface())
        && data.knots().degree() == pm_geometry::PIECE_DEGREE
        && !data.knots().is_periodic()
        && data.weights().is_empty()
    {
        let domain = data.domain(f64::NEG_INFINITY, f64::INFINITY);
        if domain.start == Some(DomainLimit::EndOfData)
            && domain.end == Some(DomainLimit::EndOfData)
            && !matches!(original, PCurve::Nurbs2(pc) if pc.knots()==data.knots()
                && pc.weights().is_empty() && pc.domain(f64::NEG_INFINITY, f64::INFINITY) == domain)
        {
            let (lo, hi) = data.knots().range();
            if let Some((PCurve::Nurbs2(image), _)) = curve.in_plane(plane, lo, hi) {
                let bounded = Arc::unwrap_or_clone(image).bounded([DomainLimit::EndOfData; 2]);
                return PCurve::Nurbs2(Arc::new(bounded));
            }
        }
    }
    original.clone()
}

/// Whether the curve of `edge` can have a continuation ([`continuation`]): whether it is defined by the surfaces of two
/// faces. The rim of a sheet (one lane) and a slit (both lanes in one face) are not. Two faces of one surface meet
/// where it meets itself, which is traced as any intersection.
fn may_continue(edge: EdgeRef<'_>) -> bool {
    let mut lanes = edge.lanes();
    match (lanes.next(), lanes.next(), lanes.next()) {
        (Some(a), Some(b), None) => a.face().id() != b.face().id(),
        _ => false,
    }
}

/// See [`crate::FaceAlgorithmsEdgeRef::continuation`]. It depends on the curve of the edge, the surfaces of its faces
/// with the curves of its lanes, and its tolerance, and on nothing else.
pub(crate) fn continuation(edge: EdgeRef<'_>) -> Option<Arc<dyn Continuation>> {
    // Only data end where nobody asked for more: a line, a circle and an ellipse go on as they are.
    if matches!(edge.curve(), Curve::Line(_) | Curve::Circle(_) | Curve::Ellipse(_)) {
        return None;
    }
    let data = edge.curve().given();
    if ![data.start, data.end].contains(&Some(DomainLimit::EndOfData)) {
        return None;
    }
    if !may_continue(edge) {
        return None;
    }
    let lanes: Vec<LaneRef<'_>> = edge.lanes().collect();
    let [a, b] = lanes.as_slice() else {
        return None;
    };
    let carrier = |lane: &LaneRef<'_>| (lane.face().surface().clone(), continuation_pcurve(*lane));
    let carriers = [carrier(a), carrier(b)];
    match edge.curve() {
        // The data of an intersection are continued by intersecting.
        Curve::Nurbs(_) => Some(Arc::new(IntersectionContinuation::new(edge.curve().clone(), carriers))),
        // A curve on a surface has more of itself only as the contact curve of a blend, from the blend.
        Curve::Surface(_) => {
            let tol = larger_tolerance(edge.tolerance(), LINEAR_RESOLUTION);
            ContactContinuation::of(edge.curve(), carriers, tol).map(|c| Arc::new(c) as Arc<dyn Continuation>)
        }
        Curve::Line(_) | Curve::Circle(_) | Curve::Ellipse(_) => None,
    }
}

/// See [`crate::FaceAlgorithmsEdgeRef::intersect_face`].
pub(crate) fn intersect_face(edge: EdgeRef<'_>, face: FaceRef<'_>) -> Result<EdgeFaceIntersection, IntersectionError> {
    intersect_face_over(edge, face, (edge.t0(), edge.t1()))
}

/// See [`crate::FaceAlgorithmsEdgeRef::section_over`].
pub(crate) fn section_over(
    edge: EdgeRef<'_>,
    face: FaceRef<'_>,
    (t0, t1): (f64, f64),
) -> Result<Option<EdgeFaceSection>, IntersectionError> {
    let (curve, surface) = (edge.curve(), face.surface());
    let tol = edge.tolerance() + LINEAR_RESOLUTION;
    let holds = |distance: f64| match classify_value(distance, tol) {
        Comparison::Less | Comparison::Within => true,
        Comparison::Greater => false,
    };
    let foot_at = |t: f64| surface.project(curve.eval(t), face.uv_box());
    // Most stretches between two places on a face leave it in between; their middle says so without a fit.
    let (middle, distance) = foot_at((t0 + t1) / 2.0);
    if !holds(distance) || classify(face, middle) == Containment::Outside {
        return Ok(None);
    }
    // One that passes through the face within the tolerance has one foot on it: a place, no way along it.
    let [start, middle, end] = [foot_at(t0).0, middle, foot_at(t1).0].map(|uv| surface.eval(uv.x, uv.y));
    if start.coincides(end, tol) && start.coincides(middle, tol) {
        return Ok(None);
    }
    let (pcurve, _) = curve.pcurve_on(surface, t0, t1, false)?;
    let deviation = curve.deviation_on_surface(surface, &pcurve, t0, t1);
    let lies_in = holds(deviation) && piece_class([(face, &pcurve)], (t0, t1)) == Some(true);
    Ok(lies_in.then_some(EdgeFaceSection {
        t0,
        t1,
        pcurve,
        deviation,
        along: None,
    }))
}

/// See [`crate::FaceAlgorithmsEdgeRef::intersect_face_beyond_shared_vertices`].
pub(crate) fn intersect_face_beyond_shared_vertices(
    edge: EdgeRef<'_>,
    enclosed: &mut EnclosedFace<'_>,
) -> Result<EdgeFaceIntersection, IntersectionError> {
    let face = enclosed.face();
    let none = || EdgeFaceIntersection {
        points: Vec::new(),
        sections: Vec::new(),
    };
    let tol = edge.tolerance() + LINEAR_RESOLUTION;
    let is_shared = |v: VertexRef<'_>| is_corner(face, v);
    let departs = |section: &EdgeFaceSection| {
        let sine_at = |at_end: bool| {
            let t = if at_end { section.t1 } else { section.t0 };
            let uv = section.pcurve.eval(t);
            let tangent = edge.curve().derivative(t).normalized()?;
            Some(tangent.dot(face.surface().normal(uv.x, uv.y)).abs())
        };
        departs_from_shared_vertex(edge, (section.t0, section.t1), is_shared, sine_at, tol)
    };
    let Some(beyond) = beyond_shared_vertices(edge, face, tol) else {
        return Ok(none());
    };
    let mut is_apart = || enclosed.is_apart_from_curve(edge.curve(), beyond, tol);
    let intersected = || {
        let mut met = match intersect_face(edge, face) {
            Err(IntersectionError::NotConverged(_)) => intersect_face_over(edge, face, beyond),
            whole => whole,
        }?;
        met.sections.retain(|section| !departs(section));
        Ok(met)
    };
    // Both orders have the same answer: what is proven apart meets nowhere, and what the intersection finds nowhere
    // needs no proof. A closed form tells faster than the enclosures, which tell faster than the general way.
    if edge.curve().is_analytic() && face.surface().is_analytic() {
        match intersected() {
            Ok(met) if met.points.is_empty() && met.sections.is_empty() => Ok(met),
            _ if is_apart() => Ok(none()),
            met => met,
        }
    } else if is_apart() {
        Ok(none())
    } else {
        intersected()
    }
}

/// Whether an edge of `face` ends at `vertex`.
///
/// # Cost
/// O(lanes of the face).
fn is_corner(face: FaceRef<'_>, vertex: VertexRef<'_>) -> bool {
    face.lanes().any(|l| l.edge().vertices().any(|w| w.id() == vertex.id()))
}

/// The range of `edge` without what belongs to the vertices it shares with the boundary of `face`: each reaches along
/// the edge by the smallest size of a feature at the width of the meeting there. None where nothing is left.
///
/// # Cost
/// The vertices of the face and a derivative of the edge per shared vertex.
fn beyond_shared_vertices(edge: EdgeRef<'_>, face: FaceRef<'_>, tol: f64) -> Option<(f64, f64)> {
    let (mut t0, mut t1) = (edge.t0(), edge.t1());
    // How far a vertex shared with the face reaches along the curve from the end t, as a parameter; none for a vertex
    // of the edge alone and where the curve stands still.
    let reach = |vertex: VertexRef<'_>, t: f64| {
        let length = MIN_FEATURE_FACTOR * meeting_width(tol, vertex);
        is_corner(face, vertex)
            .then(|| parameter_step(length, edge.curve().derivative(t).length()))
            .flatten()
    };
    if let Some(step) = edge.start().and_then(|v| reach(v, t0)) {
        t0 += step;
    }
    if let Some(step) = edge.end().and_then(|v| reach(v, t1)) {
        t1 -= step;
    }
    match compare_parameters(t1, t0) {
        Comparison::Less | Comparison::Within => None,
        Comparison::Greater => Some((t0, t1)),
    }
}

/// The intersection of [`intersect_face`] of the part of `edge` over (`t0`, `t1`), a part of its range.
fn intersect_face_over(
    edge: EdgeRef<'_>,
    face: FaceRef<'_>,
    range: (f64, f64),
) -> Result<EdgeFaceIntersection, IntersectionError> {
    let curve = edge.curve();
    let tol = edge.tolerance() + LINEAR_RESOLUTION;
    // On a face of the other body on the surface of a face of the edge (a wall cut at the wall it was built on) the
    // section is the curve of the lane, not a fit.
    let x = intersect_surface(edge, face.surface(), range, face.uv_box(), tol)?;
    let points = x
        .points
        .iter()
        .filter(|p| {
            !at_end(edge, p.position, LINEAR_RESOLUTION)
                && !(p.contact == Contact::Tangential && touch_at_end_on_face(edge, face, p, tol))
                && classify(face, p.uv) == Containment::Inside
                && !zone_reaches_boundary(edge, face, p, tol)
        })
        .map(|p| EdgeFacePoint {
            t: p.t,
            uv: p.uv,
            position: p.position,
            contact: p.contact,
        })
        .collect();
    let mut sections = Vec::new();
    for s in &x.sections {
        let places = crossings(face, curve, &s.pcurve, s.t0, s.t1, s.tolerance())?;
        let mut at = s.t0;
        // A stretch between places on the edge: a piece of its own only where it is longer than the parameter
        // resolution, a sliver otherwise; where places overlap, it is empty.
        let interior = |from: f64, to: f64, sections: &mut Vec<EdgeFaceSection>| {
            let long = match compare_parameters(to, from) {
                Comparison::Greater => true,
                Comparison::Within | Comparison::Less => false,
            };
            if long && classify(face, s.pcurve.eval((from + to) / 2.0)) == Containment::Inside {
                sections.push(EdgeFaceSection {
                    t0: from,
                    t1: to,
                    pcurve: s.pcurve.clone(),
                    deviation: s.tolerance(),
                    along: None,
                });
            }
        };
        for place in &places {
            interior(at, place.t0, &mut sections);
            // A span along a lane: a hit in a point has equal ends, a sliver ends within the parameter resolution.
            let along = |span: &crate::LaneSpan| match compare_parameters(span.t1, span.t0) {
                Comparison::Greater => true,
                Comparison::Within | Comparison::Less => false,
            };
            for span in place.lanes.iter().filter(|span| along(span)) {
                sections.push(EdgeFaceSection {
                    t0: span.t0,
                    t1: span.t1,
                    pcurve: s.pcurve.clone(),
                    deviation: s.tolerance(),
                    along: Some(span.lane),
                });
            }
            at = place.t1;
        }
        interior(at, s.t1, &mut sections);
    }
    sections.sort_by(|a, b| {
        compare_exact(
            a.t0,
            b.t0,
            "parameters of sections on one edge, sorted exactly: a tolerance would not be transitive",
        )
    });
    Ok(EdgeFaceIntersection { points, sections })
}
