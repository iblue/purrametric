//! The walk of single cross sections beyond an end of an edge, against the places a ball and a chord take between
//! planes, cylinders and a cone in closed form.

use std::sync::Arc;

use pm_geometry::test_support::blend_fixtures::{box_parts, circular, rim_parts};
use pm_geometry::{
    BlendSection, BlendSupport, BlendSurfaceError, Cone, Curve, CurveEval, Cylinder, EdgeChord, Frame, Law, Line,
    NormalSide, PCurveEval, Plane, Sample, Surface, SurfaceEval,
};
use pm_numerics::{LINEAR_RESOLUTION, Range, Vec2, Vec3, part_bounds, sqrt};

use crate::{SectionStep, SectionWalk, WalkDirection, WalkEnd};

/// How close a point of a step comes to the closed form: the bound of the deviation of a step, doubled for the places
/// off the middle, where it is measured.
const MATCH: f64 = 2.0 * LINEAR_RESOLUTION;

/// Into how many parts a step is cut to look at it.
const PARTS: usize = 4;

/// The places of `points` on `surfaces`.
fn places(surfaces: [&Surface; 2], points: [Vec3; 2]) -> [Vec2; 2] {
    [0, 1].map(|k| surfaces[k].uv_of(points[k], Vec2::ZERO).expect("an analytic support"))
}

/// The supports with the centre on the negative side of both normals, in the material of a convex edge.
fn inside(surfaces: [&Surface; 2]) -> [BlendSupport; 2] {
    surfaces.map(|s| BlendSupport::Surface(s.clone(), NormalSide::Negative))
}

/// All steps of `walk` up to `limit`, and why it ends before.
fn walked(walk: &mut SectionWalk, limit: f64) -> (Vec<SectionStep>, Option<WalkEnd>) {
    let mut steps = Vec::new();
    while !pm_numerics::same_parameter(walk.station(), limit) {
        match walk.advance(limit) {
            Ok(more) => steps.extend(more),
            Err(end) => return (steps, Some(end)),
        }
    }
    (steps, None)
}

/// Every place looked at of `steps`, with the step.
fn looked_at(steps: &[SectionStep]) -> impl Iterator<Item = (&SectionStep, f64)> {
    steps.iter().flat_map(|step| {
        let range = step.range();
        part_bounds(range.lo(), range.hi(), PARTS).map(move |u| (step, u))
    })
}

/// The ball of radius `r` in the convex edge of the box along x, whose centre lies `r` inside both faces, at the end
/// `at` of the edge from 0 to 5 beyond which `direction` leads.
fn on_the_box(section: Arc<BlendSection>, r: f64, (at, direction): (f64, WalkDirection)) -> SectionWalk {
    let (front, top, edge) = box_parts();
    let seeds = places([&front, &top], [Vec3::new(at, 0.0, 10.0 - r), Vec3::new(at, r, 10.0)]);
    SectionWalk::new(
        inside([&front, &top]),
        &section,
        (&edge, Range::new(0.0, 5.0)),
        direction,
        seeds,
    )
    .expect("a ball in the edge")
}

#[test]
fn a_ball_rolls_on_straight_between_two_planes_beyond_either_end_of_their_edge() {
    let r = 2.0;
    for (at, direction, limit) in [(5.0, WalkDirection::Up, 905.0), (0.0, WalkDirection::Down, -900.0)] {
        let mut walk = on_the_box(circular(Law::Constant(r)), r, (at, direction));
        assert_eq!(walk.station(), at);
        let (steps, end) = walked(&mut walk, limit);
        assert_eq!(end, None);
        // Straight supports: the goes grow, and each takes a single step.
        assert!(steps.len() <= 6, "{} steps", steps.len());
        let mut from = at;
        for step in &steps {
            let [near, far] = direction.ordered([step.range().lo(), step.range().hi()]);
            assert_eq!(near, from, "each step begins where the one before ends");
            from = far;
        }
        assert_eq!(from, limit);
        for (step, u) in looked_at(&steps) {
            assert!(step.contact_point(0, u).coincides(Vec3::new(u, 0.0, 10.0 - r), MATCH));
            assert!(step.contact_point(1, u).coincides(Vec3::new(u, r, 10.0), MATCH));
            let section = step.section(u).expect("a quarter of a circle");
            let ball = Vec3::new(u, r, 10.0 - r);
            let shoulder = ball + Vec3::new(0.0, -1.0, 1.0) * (r * sqrt(0.5));
            assert!(section.curve.eval(section.range.middle()).coincides(shoulder, MATCH));
            assert!(
                section
                    .curve
                    .eval(section.range.hi())
                    .coincides(section.contacts[1], MATCH)
            );
        }
    }
}

#[test]
fn a_ball_rolls_around_a_rim_over_more_than_a_turn_and_its_contacts_stay_on_both_supports() {
    let (mantle, top, rim) = rim_parts();
    let r = 1.0;
    let at = |angle: f64, radius: f64, z: f64| {
        let (sin, cos) = pm_numerics::sin_cos(angle);
        Vec3::new(radius * cos, radius * sin, z)
    };
    let end = 1.0;
    let seeds = places([&mantle, &top], [at(end, 5.0, 3.0 - r), at(end, 5.0 - r, 3.0)]);
    let mut walk = SectionWalk::new(
        inside([&mantle, &top]),
        &circular(Law::Constant(r)),
        (&rim, Range::new(0.0, end)),
        WalkDirection::Up,
        seeds,
    )
    .expect("a ball in the rim");
    // The centre runs around the axis at the distance 4: a turn is 25.13 long.
    let limit = end + 30.0;
    let (steps, stopped) = walked(&mut walk, limit);
    assert_eq!(stopped, None);
    let mut way = 0.0;
    for (step, u) in looked_at(&steps) {
        let off_axis = |p: Vec3| Vec3::new(p.x, p.y, 0.0).length();
        let [side, above] = [step.contact_point(0, u), step.contact_point(1, u)];
        assert!(
            (off_axis(side) - 5.0).abs() < MATCH && (side.z - 2.0).abs() < MATCH,
            "{side:?}"
        );
        assert!(
            (off_axis(above) - 4.0).abs() < MATCH && (above.z - 3.0).abs() < MATCH,
            "{above:?}"
        );
        let path = step.contact(0).expect("the contact moves along the mantle");
        let place = path.on_support.eval(u);
        assert!(mantle.eval(place.x, place.y).coincides(side, MATCH));
    }
    for step in &steps {
        way += step
            .contact_point(1, step.range().lo())
            .dist(step.contact_point(1, step.range().hi()));
    }
    assert!(way > 30.0, "the way is longer than the straight courses, got {way}");
}

#[test]
fn a_ball_that_turns_back_before_the_tip_of_a_cone_is_followed_around() {
    // The half of a cone whose tip points along x, cut by the plane y = 0 through its axis: the slope of its side is a
    // half. A ball of radius 1 between both rolls towards the tip, turns in front of it and comes back on the other
    // side; across the edge, a line to the tip, its cross sections fold where it turns.
    let half_angle = pm_numerics::atan2(1.0, 2.0);
    let tip = Vec3::new(10.0, 0.0, 0.0);
    let cone = Surface::Cone(Cone::new(
        Frame::new(Vec3::ZERO, -Vec3::X, Vec3::Z).expect("a frame"),
        5.0,
        half_angle,
    ));
    let plane = Surface::Plane(Plane::new(Frame::new(Vec3::ZERO, -Vec3::Y, Vec3::X).expect("a frame")));
    let (sin, cos) = pm_numerics::sin_cos(half_angle);
    // The centre lies at y = 1 and off the cone by 1: its distance d from the axis at x with (10 − x) sin − d cos = 1.
    let r = 1.0;
    let centre = |x: f64| {
        let off = ((tip.x - x) * sin - r) / cos;
        Vec3::new(x, r, sqrt(off * off - r * r))
    };
    let start = centre(0.0);
    let off = sqrt(start.y * start.y + start.z * start.z);
    let outward = Vec3::new(sin, start.y / off * cos, start.z / off * cos);
    let seeds = places([&cone, &plane], [start + outward * r, Vec3::new(0.0, 0.0, start.z)]);
    let edge = Curve::Line(Line::new(
        Vec3::new(-5.0, 0.0, 7.5),
        Vec3::new(2.0, 0.0, -1.0).normalized().expect("a way"),
    ));
    let along = (Vec3::new(0.0, 0.0, 5.0) - Vec3::new(-5.0, 0.0, 7.5)).length();
    let mut walk = SectionWalk::new(
        inside([&cone, &plane]),
        &circular(Law::Constant(r)),
        (&edge, Range::new(0.0, along)),
        WalkDirection::Up,
        seeds,
    );
    // The start named lies in the plane x = 0 and not in the one across the edge: Newton finds the one there.
    let walk = walk.as_mut().expect("a ball in the edge");
    let (steps, stopped) = walked(walk, along + 14.0);
    assert_eq!(stopped, None);
    let mut heights = Vec::new();
    for (step, u) in looked_at(&steps) {
        let [side, flat] = [step.contact_point(0, u), step.contact_point(1, u)];
        let ball = flat + Vec3::Y * r;
        assert!(flat.y.abs() < MATCH, "{flat:?}");
        assert!(
            (ball.dist(side) - r).abs() < MATCH,
            "{ball:?} touches the cone at {side:?}"
        );
        let width = sqrt(side.y * side.y + side.z * side.z);
        assert!(
            (width - (tip.x - side.x) / 2.0).abs() < 2.0 * MATCH,
            "{side:?} on the cone"
        );
        heights.push(ball.z);
    }
    assert!(
        heights.first().is_some_and(|z| *z > 3.0) && heights.last().is_some_and(|z| *z < -3.0),
        "{heights:?}"
    );
}

#[test]
fn a_size_that_changes_along_the_edge_changes_on_beyond_it_until_it_is_gone() {
    // From 1 to 2 along the edge from 0 to 5: a fifth per unit, 3 at 10 and 0 at −5.
    let law = Law::linear(Sample { at: 0.0, value: 1.0 }, Sample { at: 1.0, value: 2.0 });
    let size = |x: f64| 1.0 + x / 5.0;
    let section = circular(law);
    let mut up = on_the_box(section.clone(), 2.0, (5.0, WalkDirection::Up));
    let (steps, stopped) = walked(&mut up, 11.0);
    assert_eq!(stopped, None);
    let mut largest = 0.0f64;
    for (step, u) in looked_at(&steps) {
        // The course runs along the way of the centre, which leans from the edge; what counts is the size at a place.
        let above = step.contact_point(1, u);
        largest = largest.max(above.y);
        assert!((above.z - 10.0).abs() < MATCH);
    }
    assert!(largest > 3.0, "{largest}");
    let mut down = on_the_box(section, 1.0, (0.0, WalkDirection::Down));
    let (steps, stopped) = walked(&mut down, -20.0);
    assert!(matches!(stopped, Some(WalkEnd::NoSection(_))), "{stopped:?}");
    let last = steps.last().expect("a way before the end");
    let gone = last.contact_point(1, last.range().lo());
    assert!(gone.y < 0.1 && gone.x > -5.5, "{gone:?}");
    assert!(size(gone.x) < 0.2, "{gone:?}");
}

#[test]
fn a_chord_measured_from_its_edge_goes_on_between_two_planes_with_the_same_lengths() {
    let lengths = [1.0, 2.0];
    let section = Arc::new(BlendSection::EdgeChord(EdgeChord::Lengths(lengths)));
    let (front, top, edge) = box_parts();
    let on_faces = |x: f64| [Vec3::new(x, 0.0, 10.0 - lengths[0]), Vec3::new(x, lengths[1], 10.0)];
    for (end, direction, limit) in [(5.0, WalkDirection::Up, 25.0), (0.0, WalkDirection::Down, -20.0)] {
        let mut walk = SectionWalk::new(
            inside([&front, &top]),
            &section,
            (&edge, Range::new(0.0, 5.0)),
            direction,
            places([&front, &top], on_faces(end)),
        )
        .expect("a chord on both faces");
        let (steps, stopped) = walked(&mut walk, limit);
        assert_eq!(stopped, None);
        for (step, u) in looked_at(&steps) {
            let [left, right] = on_faces(u);
            assert!(step.contact_point(0, u).coincides(left, MATCH));
            assert!(step.contact_point(1, u).coincides(right, MATCH));
            let chord = step.section(u).expect("a chord");
            let middle = (left + right) * 0.5;
            assert!(chord.curve.eval(chord.range.middle()).coincides(middle, MATCH));
        }
    }
}

#[test]
fn a_chord_with_its_centre_beyond_a_support_goes_on_as_any_other() {
    // Two faces that meet at 45°, the lengths 4 and 1 along them: the normal at the far contact point meets the other
    // one behind the second face.
    let slope = pm_numerics::sin_cos(std::f64::consts::FRAC_PI_4);
    let (floor, ramp) = (Vec3::Y, Vec3::new(0.0, slope.1, slope.0));
    let plane =
        |along: Vec3, out: Vec3| Surface::Plane(Plane::new(Frame::new(Vec3::ZERO, out, along).expect("a frame")));
    // The material lies between both, above the floor and below the ramp.
    let (left, right) = (plane(floor, -Vec3::Z), plane(ramp, Vec3::X.cross(ramp)));
    let contacts = |x: f64| [Vec3::X * x + floor * 4.0, Vec3::X * x + ramp];
    let edge = Curve::Line(Line::new(Vec3::ZERO, Vec3::X));
    let mut walk = SectionWalk::new(
        inside([&left, &right]),
        &Arc::new(BlendSection::EdgeChord(EdgeChord::Lengths([4.0, 1.0]))),
        (&edge, Range::new(0.0, 5.0)),
        WalkDirection::Up,
        places([&left, &right], contacts(5.0)),
    )
    .expect("a chord on both faces");
    let (steps, stopped) = walked(&mut walk, 50.0);
    assert_eq!(stopped, None);
    for (step, u) in looked_at(&steps) {
        for (side, contact) in contacts(u).into_iter().enumerate() {
            assert!(step.contact_point(side, u).coincides(contact, MATCH));
        }
    }
}

#[test]
fn no_chord_goes_on_from_an_edge_whose_supports_go_over_into_each_other() {
    let flat = Surface::Plane(Plane::new(Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("a frame")));
    let edge = Curve::Line(Line::new(Vec3::ZERO, Vec3::X));
    let walk = SectionWalk::new(
        inside([&flat, &flat]),
        &Arc::new(BlendSection::EdgeChord(EdgeChord::Lengths([1.0, 1.0]))),
        (&edge, Range::new(0.0, 5.0)),
        WalkDirection::Up,
        places([&flat, &flat], [Vec3::new(5.0, -1.0, 0.0), Vec3::new(5.0, 1.0, 0.0)]),
    );
    assert!(matches!(walk.err(), Some(BlendSurfaceError::NoSection(_))));
}

#[test]
fn a_contact_goes_over_a_smooth_edge_onto_the_next_surface() {
    // The top of the box goes over at x = 8 into a cylinder of radius 5 that bends down.
    let r = 2.0;
    let round = Surface::Cylinder(Cylinder::new(
        Frame::new(Vec3::new(8.0, 0.0, 5.0), -Vec3::Y, Vec3::X).expect("a frame"),
        5.0,
    ));
    let mut walk = on_the_box(circular(Law::Constant(r)), r, (5.0, WalkDirection::Up));
    let steps = walk.advance(20.0).expect("a way");
    let mut before = steps;
    while before.last().is_some_and(|step| step.range().hi() < 8.0) {
        before = walk.advance(20.0).expect("a way");
    }
    let over = before
        .iter()
        .find(|step| step.range().hi() >= 8.0)
        .expect("the step over the edge");
    let place = round
        .uv_of(Vec3::new(8.0, r, 10.0), Vec2::ZERO)
        .expect("the start of the bend");
    let bend = BlendSupport::Surface(round.clone(), NormalSide::Negative);
    walk.onto((over, 8.0), 1, (bend, place)).expect("the ball at the edge");
    assert!((walk.station() - 8.0).abs() < 1e-12);
    let (steps, stopped) = walked(&mut walk, 13.0);
    assert_eq!(stopped, None);
    let axis = |p: Vec3| Vec3::new(p.x - 8.0, 0.0, p.z - 5.0).length();
    for (step, u) in looked_at(&steps) {
        let [front, above] = [step.contact_point(0, u), step.contact_point(1, u)];
        assert!(front.y.abs() < MATCH && (axis(front) - 3.0).abs() < MATCH, "{front:?}");
        assert!(
            (above.y - r).abs() < MATCH && (axis(above) - 5.0).abs() < MATCH,
            "{above:?}"
        );
    }
    let last = steps.last().expect("a way on the bend");
    assert!(
        last.contact_point(1, last.range().hi()).z < 6.0,
        "a good quarter around"
    );
}
