//! The tests of the spine of a blend that runs out where its supports become tangent: when the cross sections run over
//! it, where its nodes lie, how it ends, and its surface against the one built along the edge.

use pm_geometry::*;
use pm_numerics::*;

use super::Build;
use super::guide::spine_guides;
use super::tests::{along_the_edge, quarter_ellipse_with_knots, tubes_in_a_t_definition};
use crate::prelude::*;

/// The radius of the tubes in a T of the fixtures, and the radius of their round.
const TUBE: f64 = 7.25;
const ROUND: f64 = 10.0;

/// How far a point of one surface may lie from the other where both are fits of the same balls: the accuracy of the
/// fit of each.
const BOTH_FITS: f64 = 2.0 * FIT_ACCURACY;

/// The samples along u and across the band at which two surfaces are compared.
const ALONG: usize = 32;
const ACROSS: usize = 4;

/// The definition of the round of the tubes in a T over the quarter of their ellipse that runs out at 1.
fn quarter() -> BlendDefinition {
    tubes_in_a_t_definition(TUBE, quarter_ellipse_with_knots(TUBE, &[]), ROUND)
}

/// The surface of `definition` over its spine, as the build makes it ([`Build::spine_definition`]).
fn over_the_spine(definition: BlendDefinition) -> BlendSurface {
    let edge = BlendBuild::new(definition, None).expect("a build");
    let on_spine = Build::of(&edge).spine_definition().expect("a spine");
    super::built(BlendBuild::new(on_spine, None).expect("a build")).expect("a ball fits along the whole spine")
}

/// The spine of a surface guided by it.
fn spine_of(b: &BlendSurface) -> Curve {
    match b.definition().guide() {
        BlendGuide::Spine(spine) => spine.as_ref().clone(),
        BlendGuide::Edge => panic!("the surface runs along its edge"),
    }
}

#[test]
fn only_a_run_out_where_the_supports_touch_goes_over_the_spine() {
    let tangent = quarter();
    assert!(spine_guides(&tangent));
    // The same blend with a contact curve that meets the edge at 1 while the supports still open, and without any
    // run-out: along the edge.
    let with_ends = |ends: [Option<RunOutEnd>; 2]| {
        let BlendStart::RunOuts(r) = *tangent.start() else {
            unreachable!("the fixture runs out")
        };
        BlendDefinition::new(
            tangent.left().clone(),
            tangent.right().clone(),
            tangent.section().clone(),
            tangent.edge().clone(),
            (tangent.t0(), tangent.t1()),
            BlendStart::RunOuts(BlendRunOuts { ends, ..r }),
        )
        .expect("a circle")
    };
    assert!(!spine_guides(&with_ends([None, Some(RunOutEnd::Meets)])));
    let BlendStart::RunOuts(r) = *tangent.start() else {
        unreachable!("the fixture runs out")
    };
    let from_the_edge = BlendDefinition::new(
        tangent.left().clone(),
        tangent.right().clone(),
        tangent.section().clone(),
        tangent.edge().clone(),
        (tangent.t0(), tangent.t1()),
        BlendStart::Edge(r.start.1),
    )
    .expect("a circle");
    assert!(!spine_guides(&from_the_edge));
    // A radius that varies has no spine.
    let growing = BlendDefinition::new(
        tangent.left().clone(),
        tangent.right().clone(),
        std::sync::Arc::new(BlendSection::Circular(Law::linear(vec![
            Sample { at: 0.0, value: ROUND },
            Sample {
                at: 1.0,
                value: ROUND * 1.5,
            },
        ]))),
        tangent.edge().clone(),
        (tangent.t0(), tangent.t1()),
        *tangent.start(),
    )
    .expect("a circle");
    assert!(!spine_guides(&growing));
    // A surface guided by its spine is guided already.
    assert!(!spine_guides(over_the_spine(quarter()).definition()));
    // The build takes the rule: the tubes in a T run over their spine.
    let built = BlendSurface::new(
        tangent.left().clone(),
        tangent.right().clone(),
        tangent.section().clone(),
        tangent.edge().clone(),
        tangent.t0(),
        tangent.t1(),
        *tangent.start(),
    )
    .expect("a ball fits");
    assert!(matches!(built.definition().guide(), BlendGuide::Spine(_)));
    assert_eq!(built.definition().edge(), tangent.edge(), "the edge stays the edge");
}

#[test]
fn the_nodes_of_a_spine_hold_centres_at_the_parameters_of_the_edge() {
    let definition = quarter();
    let b = over_the_spine(definition.clone());
    let spine = spine_of(&b);
    let (t0, t1) = b.range();
    let edge = definition.edge();
    for u in spine.spans(t0, t1) {
        let c = spine.eval(u);
        // On the offsets of both tubes, about the axes x and y, by the radius of the round.
        assert!(
            (sqrt(c.y * c.y + c.z * c.z) - TUBE - ROUND).abs() < LINEAR_RESOLUTION,
            "on the offset of x at {u}"
        );
        assert!(
            (sqrt(c.x * c.x + c.z * c.z) - TUBE - ROUND).abs() < LINEAR_RESOLUTION,
            "on the offset of y at {u}"
        );
        // In the plane of the edge at u.
        let d = edge.derivatives(u, 1);
        let tangent = d.at(1).normalized().expect("a regular edge");
        assert!(
            (c - d.at(0)).dot(tangent).abs() < LINEAR_RESOLUTION,
            "in the plane of the edge at {u}"
        );
        // And the cross section there has that centre.
        let section = b.section_at(u).expect("a cross section at a node");
        assert!(section.ball.dist(c) < LINEAR_RESOLUTION, "the ball at the node {u}");
    }
}

#[test]
fn a_spine_ends_in_the_ball_of_the_edge_and_at_the_limit_where_the_supports_touch() {
    let definition = quarter();
    let b = over_the_spine(definition.clone());
    let edge = along_the_edge(definition);
    let spine = spine_of(&b);
    // At the end 0, which does not run out, the ball of the edge there: the ball a neighbouring blend shares.
    let at_start = b.section_at(0.0).expect("a cross section");
    let edge_start = edge.section_at(0.0).expect("a cross section");
    assert!(at_start.ball.dist(edge_start.ball) < LINEAR_RESOLUTION);
    assert!(spine.eval(0.0).dist(at_start.ball) < LINEAR_RESOLUTION);
    // At the end 1 the centre of the limit, where both contact points fall together in the point of the tubes.
    assert!(b.runs_out(1));
    let at_end = b.section_at(1.0).expect("the limit is a cross section");
    assert!(at_end.contacts[0].position.dist(at_end.contacts[1].position) < LINEAR_RESOLUTION);
    assert!(spine.eval(1.0).dist(at_end.ball) < LINEAR_RESOLUTION);
    assert!(at_end.ball.dist(edge.section_at(1.0).expect("the limit").ball) < LINEAR_RESOLUTION);
}

#[test]
fn the_surface_over_the_spine_is_the_surface_along_the_edge() {
    // The special case against the general one: along the edge, where that build reaches the run-out, the same balls
    // within the accuracy of both fits, every sampled point of either on the other.
    let definition = quarter();
    let spine = over_the_spine(definition.clone());
    let edge = along_the_edge(definition);
    assert_eq!(spine.range(), edge.range());
    let (t0, t1) = spine.range();
    let us = Range::new(t0, t1);
    for (one, other) in [(&spine, &edge), (&edge, &spine)] {
        for i in 0..=ALONG {
            let u = t0 + (t1 - t0) * i as f64 / ALONG as f64;
            let c = one.section_at(u).expect("a cross section");
            let (vl, vr) = (c.contacts[0].v, c.contacts[1].v);
            for j in 0..=ACROSS {
                let v = vl + (vr - vl) * j as f64 / ACROSS as f64;
                let p = one.eval(u, v);
                let (distance, _) = other.tube_distance(p, us);
                assert!(
                    distance.abs() < BOTH_FITS,
                    "the point at ({u}, {v}) lies {distance} off the other"
                );
            }
        }
    }
}
