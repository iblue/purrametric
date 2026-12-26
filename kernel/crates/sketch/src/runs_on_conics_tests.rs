//! Tests that a conic that runs on from an edge of the model, or from an image of one, still does where the edge turns,
//! and stays the conic it was: as full, on the same side of its chord, and of the same size where it had to go along.

use pm_naming::Name;
use pm_numerics::{Transform, Vec2, Vec3};

use crate::chamfer::ChamferSize;
use crate::conic_tests::{conic, fullness, placed, points};
use crate::constraint::{Constraint, GeometricConstraint as G, ValueConstraint as V};
use crate::edit::{SketchEdit, SketchRef};
use crate::runs_on::Among;
use crate::runs_on_images_tests::{Drawing, IMAGES, Relation, every_motion};
use crate::runs_on_tests::{ALIKE, Edge};
use crate::shape::Shape;
use crate::sketch::Sketch;
use crate::test_support::{condition, constrain, dimension, empty, entity_id, fix, line, named, point, position};

/// How full the conics of the cases are drawn.
const RHO: f64 = 0.6;

/// How far the fullness of a conic that nothing asks for another one may be off: what the residuals of a solve leave
/// of it on triangles of the size of the cases.
const FULL: f64 = 1e-6;

/// The conic from the point `start` on: it leaves it along `out` and ends 9 beside that way.
fn conic_from(d: &mut Drawing, start: &Name, out: Vec3) -> (Name, Name) {
    let (from, beside) = (position(&d.s, start), Vec3::Z.cross(out));
    let end = d.point(from + out * 14.0 + beside * 9.0);
    (conic_between(d, start, &end, from + out * 10.0), end)
}

/// The conic between two points with a new apex.
fn conic_between(d: &mut Drawing, start: &Name, end: &Name, apex: Vec3) -> Name {
    let middle = (position(&d.s, start) + position(&d.s, end)) * 0.5;
    let apex_name = d.point(apex);
    d.edit(SketchEdit::AddShape {
        shape: Shape::Conic {
            start: named(start),
            end: named(end),
            apex: named(&apex_name),
            shoulder: middle + (apex - middle) * RHO,
        },
        construction: false,
    })
    .remove(0)
}

/// The doubled area of the triangle of a conic, with the sign of the side of its chord on which its apex lies.
fn side(s: &Sketch, conic: &Name) -> f64 {
    let c = placed(s, entity_id(s, conic));
    (c.end - c.start).cross(c.apex - c.start).z
}

/// The sides of the triangle of a conic.
fn sides(s: &Sketch, conic: &Name) -> [f64; 3] {
    let c = placed(s, entity_id(s, conic));
    [c.start.dist(c.apex), c.apex.dist(c.end), c.end.dist(c.start)]
}

/// Moves the edge by every motion: every pair of curves of the drawing keeps its sides, and every conic its fullness
/// and the side of its chord.
fn check(d: &Drawing, edge: Edge, conics: &[&Name], case: &str) {
    d.check_moved(edge, case);
    for (k, motion) in every_motion().iter().enumerate() {
        let moved = d.moved(edge, motion, case);
        for conic in conics {
            let case = format!("{case}, motion {k}, {}", conic.to_text());
            let rho = fullness(&moved, entity_id(&moved, conic));
            assert!((rho - RHO).abs() < FULL, "{case}: the fullness {rho}");
            let (was, is) = (side(&d.s, conic), side(&moved, conic));
            assert!(was * is > 0.0, "{case}: it turned over, {was} and {is}");
        }
    }
}

/// The turns about the end of the edge by more than a right angle, with a shift, in degrees.
const FAR_TURNS: [f64; 5] = [105.0, 150.0, 180.0, 210.0, 255.0];

fn turned(degrees: f64) -> Transform {
    Transform::from_rotation(Vec3::Z, degrees.to_radians())
        .then(&Transform::from_translation(Vec3::new(3.0, -8.0, 0.0)))
}

#[test]
fn a_conic_runs_on_from_an_edge_and_keeps_its_shape_where_it_turns_along() {
    for edge in [Edge::Line, Edge::Bent] {
        for is_dimensioned in [false, true] {
            let mut d = Drawing::on(edge);
            let (taken, joint) = (d.edge.clone(), d.joint.clone());
            let (conic, _) = conic_from(&mut d, &joint, Vec3::X);
            d.relate(Relation::Tangent, &taken, &conic);
            if is_dimensioned {
                let conic = named(&conic);
                d.edit(dimension(V::Rho { conic, value: RHO }));
            }
            let case = format!("{edge:?}, dimensioned {is_dimensioned}");
            check(&d, edge, &[&conic], &case);
            let was = sides(&d.s, &conic);
            for degrees in FAR_TURNS {
                let is = sides(&d.moved(edge, &turned(degrees), &case), &conic);
                let off = was.iter().zip(is).map(|(was, is)| (was - is).abs()).fold(0.0, f64::max);
                assert!(off < ALIKE, "{case}, {degrees}°: {was:?} and {is:?}");
            }
        }
    }
}

#[test]
fn a_conic_turned_back_in_a_solution_without_its_far_end_is_as_full_as_it_was() {
    // The line runs into the start of the conic. In the solution the start lies behind the far end of the line, which
    // so runs back over the conic. Both far ends are fixed: the start stays and the apex goes to its other side.
    let mut s = empty();
    let (end, apex) = (Vec2::new(40.0, 0.0), Vec2::new(10.0, 20.0));
    let conic = conic(&mut s, Vec2::ZERO, end, apex, RHO);
    let c = points(&s, conic);
    let far = point(&mut s, -5.0, -10.0);
    let line = line(&mut s, far, c.start);
    let tangent = G::Tangent {
        curve_a: line,
        curve_b: conic,
    };
    constrain(&mut s, Constraint::Geometric(tangent));
    fix(&mut s, far);
    fix(&mut s, c.end);
    let mut solution = s.clone();
    solution.set_position(c.start, Vec3::new(-8.0, -16.0, 0.0));
    solution.put_shoulders_in_their_triangles(&s, &s);
    let start = solution.turned_back(&s, (&s).into()).expect("the line runs back");
    let is = placed(&start, conic);
    assert!(
        is.apex.dist(placed(&solution, conic).apex) > ALIKE,
        "{is:?}: the apex stays"
    );
    let rho = fullness(&start, conic);
    assert!((rho - RHO).abs() < FULL, "the fullness {rho}");
}

#[test]
fn what_runs_on_from_the_other_end_of_a_conic_turns_along() {
    for edge in [Edge::Line, Edge::Bent] {
        // A line, another conic, and splines that go on in the curvature and in its change.
        for next in [None, Some(Relation::Tangent), Some(Relation::G2), Some(Relation::G3)] {
            let mut d = Drawing::on(edge);
            let (taken, joint) = (d.edge.clone(), d.joint.clone());
            let (conic, end) = conic_from(&mut d, &joint, Vec3::X);
            d.relate(Relation::Tangent, &taken, &conic);
            let (_, out) = d.end_of(&conic, false);
            let mut conics = vec![conic.clone()];
            match next {
                None => {
                    d.line_from(&conic, false, Relation::Tangent);
                }
                Some(Relation::Tangent) => {
                    let (second, _) = conic_from(&mut d, &end, out);
                    d.relate(Relation::Tangent, &conic, &second);
                    conics.push(second);
                }
                Some(relation) => {
                    let from = position(&d.s, &end);
                    let mut points = vec![end.clone()];
                    for (x, y) in [(3.0, 0.4), (6.0, 1.6), (9.0, 3.6), (12.0, 6.4), (15.0, 10.0)] {
                        points.push(d.point(from + out * x + Vec3::Z.cross(out) * y));
                    }
                    let spline = d.spline(&points, 5);
                    d.relate(relation, &conic, &spline);
                }
            }
            // A G2 or a G3 asks the conic for its curvature: how full it is may change there.
            match next {
                None | Some(Relation::Tangent) => {
                    check(
                        &d,
                        edge,
                        &conics.iter().collect::<Vec<_>>(),
                        &format!("{edge:?}, {next:?}"),
                    );
                }
                Some(_) => d.check_moved(edge, &format!("{edge:?}, {next:?}")),
            }
        }
    }
}

#[test]
fn a_conic_whose_other_end_is_held_still_runs_on_from_an_edge() {
    for edge in [Edge::Line, Edge::Bent] {
        let mut d = Drawing::on(edge);
        let (taken, joint) = (d.edge.clone(), d.joint.clone());
        let end = d.held(Vec3::new(30.0, 26.0, 0.0));
        let conic = conic_between(&mut d, &joint, &end, Vec3::X * 20.0);
        d.relate(Relation::Tangent, &taken, &conic);
        for degrees in [-60.0, -20.0, 20.0, 45.0, 100.0, 150.0, 200.0] {
            let motion = Transform::from_rotation(Vec3::Z, f64::to_radians(degrees));
            let moved = d.moved(edge, &motion, &format!("{edge:?}, {degrees}°"));
            let flipped = moved
                .hinges((&d.s).into(), Among::All)
                .iter()
                .filter(|h| h.has_flipped)
                .count();
            assert_eq!(flipped, 0, "{edge:?}, {degrees}°");
            assert!(position(&moved, &end).dist(Vec3::new(30.0, 26.0, 0.0)) < ALIKE);
            let rho = fullness(&moved, entity_id(&moved, &conic));
            assert!((rho - RHO).abs() < FULL, "{edge:?}, {degrees}°: {rho}");
        }
    }
}

#[test]
fn a_conic_runs_on_from_an_image_of_an_edge_and_a_line_from_an_image_of_a_conic() {
    for images in IMAGES {
        let mut d = Drawing::on(Edge::Line);
        let edge = d.edge.clone();
        let image = d.repeat(&[&edge], images).remove(0);
        let (from, out) = d.end_of(&image, false);
        let (conic, _) = conic_from(&mut d, &from, out);
        d.relate(Relation::Tangent, &image, &conic);
        check(&d, Edge::Line, &[&conic], &format!("from an image, {images:?}"));

        let mut d = Drawing::on(Edge::Line);
        let (edge, joint) = (d.edge.clone(), d.joint.clone());
        let (seed, _) = conic_from(&mut d, &joint, Vec3::X);
        d.relate(Relation::Tangent, &edge, &seed);
        let image = d.repeat(&[&seed], images).remove(0);
        d.line_from(&image, false, Relation::Tangent);
        check(&d, Edge::Line, &[&seed, &image], &format!("of a conic, {images:?}"));
    }
}

#[test]
fn a_corner_cut_beside_a_conic_stays_cut_where_the_edge_turns() {
    let chamfer = |corner: SketchRef, first: SketchRef| SketchEdit::Chamfer {
        corner,
        first,
        size: ChamferSize::Equal { distance: 2.0 },
    };
    let fillet = |corner: SketchRef, _: SketchRef| SketchEdit::Fillet { corner, radius: 2.0 };
    for cut in [&chamfer as &dyn Fn(SketchRef, SketchRef) -> SketchEdit, &fillet] {
        for edge in [Edge::Line, Edge::Bent] {
            // The edge, a conic, a line that runs on from it, and a line at the end of that one: their corner is cut.
            let mut d = Drawing::on(edge);
            let (taken, joint) = (d.edge.clone(), d.joint.clone());
            let (conic, _) = conic_from(&mut d, &joint, Vec3::X);
            d.relate(Relation::Tangent, &taken, &conic);
            let (line, corner) = d.line_from(&conic, false, Relation::Tangent);
            let far = d.point(position(&d.s, &corner) + Vec3::new(-14.0, 6.0, 0.0));
            d.line(&corner, &far);
            d.edit(cut(named(&corner), named(&line)));
            for (k, motion) in every_motion().iter().enumerate() {
                let moved = d.moved(edge, motion, &format!("{edge:?}, motion {k}"));
                let flipped = moved
                    .hinges((&d.s).into(), Among::All)
                    .iter()
                    .filter(|h| h.has_flipped)
                    .count();
                let overturned = moved.overturned_corners(&d.s).len();
                assert_eq!((flipped, overturned), (0, 0), "{edge:?}, motion {k}");
                let rho = fullness(&moved, entity_id(&moved, &conic));
                assert!((rho - RHO).abs() < FULL, "{edge:?}, motion {k}: {rho}");
                assert!(side(&d.s, &conic) * side(&moved, &conic) > 0.0, "{edge:?}, motion {k}");
            }
        }
    }
}

#[test]
fn a_conic_drawn_loosely_on_a_corner_of_the_model_stays_as_it_is_beside_one_that_turns_along() {
    // Two conics start at the end of the edge, the one tangent to it and the other one not: what turns the first along
    // leaves the second where it was drawn, on the side of its chord it lay on.
    let mut d = Drawing::on(Edge::Line);
    let (taken, joint) = (d.edge.clone(), d.joint.clone());
    let (tangent, _) = conic_from(&mut d, &joint, Vec3::X);
    d.relate(Relation::Tangent, &taken, &tangent);
    let end = d.held(Vec3::new(-6.0, 30.0, 0.0));
    let loose = conic_between(&mut d, &joint, &end, Vec3::new(5.0, 16.0, 0.0));
    let apex =
        d.s.point(d.s.entity(entity_id(&d.s, &loose)).geometry.conic().apex)
            .name
            .clone();
    d.edit(condition(G::Fix { point: named(&apex) }));
    for degrees in FAR_TURNS {
        let moved = d.moved(Edge::Line, &turned(degrees), "beside");
        let rho = fullness(&moved, entity_id(&moved, &loose));
        assert!((rho - RHO).abs() < FULL, "{degrees}°: {rho}");
        assert!(side(&d.s, &loose) * side(&moved, &loose) > 0.0, "{degrees}°");
        let was = sides(&d.s, &tangent);
        let is = sides(&moved, &tangent);
        let off = was.iter().zip(is).map(|(was, is)| (was - is).abs()).fold(0.0, f64::max);
        assert!(off < ALIKE, "{degrees}°: {was:?} and {is:?}");
    }
}
