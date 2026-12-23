//! The tests of the spine of a blend that runs out where its supports become tangent: when the cross sections run over
//! it, where its nodes lie, how it ends, and its surface against the one built along the edge.

use std::sync::Arc;

use pm_geometry::*;
use pm_numerics::*;

use super::Build;
use super::guide::{part_spine, spine_guides};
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

/// A circular band between an inclined plane and a cylinder about z.
/// The centre ellipse and the outward normal are given independently
/// of the fit and the inversion.
pub(super) struct Turn<'a> {
    pub(super) wall: &'a Surface,
    pub(super) plane: &'a Surface,
    pub(super) guide: &'a Curve,
    pub(super) radius: f64,
    pub(super) normal: Vec3,
}

impl Turn<'_> {
    fn radial(u: f64) -> Vec3 {
        let (y, x) = sin_cos(u);
        Vec3::new(x, y, 0.0)
    }

    /// The two contact parameters at the analytic centre, in solver order.
    pub(super) fn parameters(&self, u: f64) -> [f64; 4] {
        let centre = self.guide.eval(u);
        let a = self
            .wall
            .uv_of(centre + Self::radial(u) * self.radius, Vec2::ZERO)
            .unwrap();
        let b = self
            .plane
            .uv_of(centre + self.normal * self.radius, Vec2::ZERO)
            .unwrap();
        [a.x, a.y, b.x, b.y]
    }

    /// Build the same turn from either end. With the prescribed guide use
    /// a fitted Edge. With a computed guide retain the endpoint tangents
    /// of the original Edge on both sides of the split.
    fn fitted(&self, edge: &Curve, lo: f64, hi: f64, independent: bool) -> [BlendSurface; 2] {
        use pm_geometry::test_support::blend_fixtures::circular;
        let edge = if independent {
            edge.clone()
        } else {
            let (arc, _) = NurbsCurve::fit(vec![lo, hi], |t| Ok(edge.eval(t)), |_, p, q| p.dist(q)).unwrap();
            Curve::Nurbs(Arc::new(arc))
        };
        [lo, hi].map(|start| {
            let [u, v, w, t] = self.parameters(start);
            let section = BlendStart::Section(start, [Vec2::new(u, v), Vec2::new(w, t)]);
            let definition = BlendDefinition::new(
                BlendSupport::Surface(self.wall.clone(), NormalSide::Negative),
                BlendSupport::Surface(self.plane.clone(), NormalSide::Negative),
                circular(Law::Constant(self.radius)),
                edge.clone(),
                (lo, hi),
                section,
            )
            .unwrap();
            let band = if independent {
                let data = BlendBuild::new(definition, None).unwrap();
                Build::of(&data)
                    .follow_centres(None)
                    .unwrap_or_else(|e| panic!("half {lo}..{hi} seed {start} r={} {e:?}", self.radius))
            } else {
                let definition = definition.guided_by_spine(self.guide.clone());
                let data = BlendBuild::new(definition, None).unwrap();
                super::built(data, None).unwrap()
            };
            assert_eq!(band.band_folds(lo, hi), None);
            self.verify(&band, lo, hi, independent);
            band
        })
    }

    /// Compare the solved section and the actual fitted points. Invert
    /// the fit from one spring to the other, including both endpoints.
    fn verify(&self, band: &BlendSurface, lo: f64, hi: f64, independent: bool) {
        for u in part_bounds(lo, hi, ALONG) {
            let section = band.section_at(u).unwrap();
            let angle = if independent {
                atan2(section.ball.y, section.ball.x)
            } else {
                u
            };
            let centre = self.guide.eval(angle);
            assert!(section.ball.dist(centre) <= LINEAR_RESOLUTION);
            let [first, last] = section.contacts;
            for (contact, direction) in [first, last].into_iter().zip([Self::radial(angle), self.normal]) {
                let expected = centre + direction * self.radius;
                assert!(contact.position.dist(expected) <= LINEAR_RESOLUTION);
                let actual = band.eval(u, contact.v);
                assert!(actual.dist(expected) <= LINEAR_RESOLUTION);
                let n = band.normal(u, contact.v);
                assert!(n.cross(direction).length() * self.radius <= LINEAR_RESOLUTION);
            }
            for v in part_bounds(first.v, last.v, ACROSS) {
                let point = band.eval(u, v);
                assert!((point.dist(centre) - self.radius).abs() <= FIT_ACCURACY);
                let inv = band.section_through_in(point, Range::new(lo, hi)).unwrap();
                assert!(band.section_at(inv).unwrap().ball.dist(centre) <= LINEAR_RESOLUTION);
            }
        }
    }

    /// The march and the fit both wind once on the cylinder. Recover the
    /// angle from each solved centre. At a regular correspondence the ordered
    /// guide must agree with the independent walk in space.
    pub(super) fn verify_circuit(&self, def: &BlendDefinition, ordered: bool) {
        let (lo, hi) = (def.t0(), def.t1());
        let [u, v, w, t] = self.parameters(hi);
        let back = def
            .restarted(BlendStart::Section(hi, [Vec2::new(u, v), Vec2::new(w, t)]))
            .unwrap();
        for definition in [def.clone(), back] {
            let band = super::defined(definition.clone(), None).unwrap();
            assert_eq!(band.band_folds(lo, hi), None);
            assert_eq!(matches!(band.definition().guide(), BlendGuide::Edge), ordered);
            self.verify(&band, lo, hi, true);
            if ordered {
                let build = BlendBuild::new(definition, None).unwrap();
                self.verify(&Build::of(&build).follow_centres(None).unwrap(), lo, hi, true);
            }
            let winding = band.data().chunks()[band.data().core()].winding();
            assert_eq!(self.wall.turns_between(Vec2::ZERO, winding.left), (1, 0));
            assert_eq!(self.plane.turns_between(Vec2::ZERO, winding.right), (0, 0));
        }
    }

    /// Test both walls on the full tube. The adjacent longitudinal
    /// intervals set the lever for checking the complete shared section.
    pub(super) fn verify_halves(&self, edge: &Curve, seam: f64, independent: bool) {
        use std::f64::consts::{PI, TAU};
        eprintln!("checking seam {seam} r={} independent={independent}", self.radius);
        struct Half {
            surface: Surface,
            start: Range,
            end: Range,
            across: Vec<f64>,
        }

        let [first, last] = [(seam, seam + PI), (seam + PI, seam + TAU)].map(|(lo, hi)| {
            self.fitted(edge, lo, hi, independent).map(|band| {
                let whole = Box2::new(Vec2::new(lo, -PI), Vec2::new(hi, PI));
                assert!(band.on_its_tube(whole, &band.bounding_box(whole), TUBE_PROOF_HALVINGS));
                for s in [self.wall, self.plane] {
                    band.clearance_spans(whole, s.implicit().unwrap(), NormalSide::Negative, -LINEAR_RESOLUTION)
                        .unwrap();
                }
                let (us, across) = band.spans(whole);
                Half {
                    surface: Surface::Blend(Arc::new(band)),
                    start: Range::new(lo, us[1]),
                    end: Range::new(us[us.len() - 2], hi),
                    across,
                }
            })
        });
        for (a, b) in first.iter().zip(&last) {
            for (left, right) in [(a, b), (b, a)] {
                let intervals = left.across.windows(2).map(|w| Range::new(w[0], w[1]));
                super::tests::tangent_sections((&left.surface, left.end), (&right.surface, right.start), intervals)
                    .expect("tangent planes agree over the complete cross section");
            }
        }
    }
}

/// A cylindrical round between two planes whose normals have equal
/// inclination to the plane of the rim. Each straight run meets the
/// centre ellipse at the azimuth of the common contact normal.
#[test]
fn a_narrow_offset_between_two_straight_runs_keeps_both_tangent_joins() {
    use pm_geometry::test_support::blend_fixtures::{circular, inclined_cylinder, seeds};
    use std::f64::consts::PI;
    const RADIUS: f64 = 8.0;
    let tilt = asin(sqrt(2.0 / 5.0));
    let (s, c) = sin_cos(tilt);
    let half = asin(sqrt(3.0 / 8.0));
    let (lo, hi) = (PI - half, PI + half);
    let (wall, plane, edge) = inclined_cylinder(RADIUS, 0.0, tilt);
    let normal = Vec3::new(s, 0.0, c);
    // At R/2 the centre ellipse loses the normal plane at the far
    // Edge endpoint. Both straight runs still have regular transitions.
    for radius in [3.98, 4.0, 4.02, 7.96, 7.99] {
        let (_, _, guide) = inclined_cylinder(RADIUS - radius, -radius / c, tilt);
        let turn = Turn {
            wall: &wall,
            plane: &plane,
            guide: &guide,
            radius,
            normal,
        };
        let prescribed = [lo, hi].map(|u| {
            let [a, b, c, d] = turn.parameters(u);
            [Vec2::new(a, b), Vec2::new(c, d)]
        });
        let roll = |limits| {
            BlendSurface::between_contacts(
                [
                    BlendSupport::Surface(wall.clone(), NormalSide::Negative),
                    BlendSupport::Surface(plane.clone(), NormalSide::Negative),
                ],
                circular(Law::Constant(radius)),
                edge.clone(),
                (lo, hi),
                limits,
            )
        };
        let computed = roll(prescribed).unwrap();
        turn.verify(&computed, lo, hi, true);
        let (us, _) = computed.spans(Box2::new(Vec2::new(lo, -PI), Vec2::new(hi, PI)));
        for (skin, side) in [(&wall, SupportSide::Left), (&plane, SupportSide::Right)] {
            let (on_band, on_skin, _) = computed.contact_pcurves(side, lo, hi).unwrap();
            let contact = SurfaceCurve::new(Surface::Blend(Arc::new(computed.clone())), on_band);
            let other = SurfaceCurve::new(skin.clone(), on_skin);
            let a = contact.pcurve().eval(lo);
            let b = other.pcurve().eval(lo);
            let which = if contact.surface().normal(a.x, a.y).dot(skin.normal(b.x, b.y)) > 0. {
                NormalSide::Positive
            } else {
                NormalSide::Negative
            };

            for ends in us.windows(2) {
                let span = Range::new(ends[0], ends[1]);
                let budget = ContactBudget::over(
                    contact
                        .tangent_lengths(span, [span.reach_from(span.lo()), pm_numerics::UpperBound::new(1.0)])
                        .unwrap(),
                    LINEAR_RESOLUTION,
                )
                .unwrap()
                .first_order();
                contact
                    .verified_contact(&other, which, span, budget)
                    .unwrap_or_else(|e| panic!("r={radius} {side:?} {span:?} {budget:?} {e:?}"));
            }
        }
        let mut missed = prescribed;
        missed[1][1] = prescribed[0][1];
        assert!(matches!(roll(missed), Err(BlendSurfaceError::NoSection(_))));
        let reference = turn.fitted(&edge, lo, hi, false);
        for (band, u) in reference
            .into_iter()
            .zip([lo, hi])
            .chain([lo, hi].map(|u| (computed.clone(), u)))
        {
            let tangent = edge.derivative(u).normalized().unwrap();
            let neighbour = pm_geometry::test_support::plane(edge.eval(u), Turn::radial(u));
            let straight = Curve::Line(Line::new(edge.eval(u), tangent));
            let shift = (guide.eval(u) - edge.eval(u)).dot(tangent);
            let along = if u == lo { -1.0 } else { 1.0 };
            assert!((shift - along * sqrt(3.0) * radius / 2.0).abs() <= LINEAR_RESOLUTION);
            let reach = Range::spanning(shift, shift + along * RADIUS);
            let definition = BlendDefinition::new(
                BlendSupport::Surface(neighbour.clone(), NormalSide::Negative),
                BlendSupport::Surface(plane.clone(), NormalSide::Negative),
                circular(Law::Constant(radius)),
                straight.clone(),
                reach.ends(),
                BlendStart::Edge(seeds(&neighbour, &plane, &straight, reach.lo())),
            )
            .unwrap();
            let run = super::built(BlendBuild::new(definition, None).unwrap(), None).unwrap();
            let [first, last] = band.section_at(u).unwrap().contacts;
            let (us, vs) = band.spans(Box2::new(Vec2::new(lo, first.v), Vec2::new(hi, last.v)));
            let spans = vs.windows(2).map(|p| Range::new(p[0], p[1]));
            let curved = Surface::Blend(Arc::new(band));
            let straight = Surface::Blend(Arc::new(run));
            let end = (&straight, reach);
            if u == lo {
                super::tests::tangent_sections(end, (&curved, Range::new(lo, us[1])), spans)
            } else {
                super::tests::tangent_sections((&curved, Range::new(us[us.len() - 2], hi)), end, spans)
            }
            .expect("the two tangent planes agree from spring to spring");
        }
    }
}

/// The two prescribed contacts lie inside a half rim. One or both
/// endpoint tangents of the rim can be orthogonal or opposed to the
/// actual direction of centre travel at the new limits.
#[test]
fn the_contact_order_orients_both_shifted_terminals() {
    use pm_geometry::test_support::blend_fixtures::{circular, inclined_cylinder};
    use std::f64::consts::PI;
    // The test cylinder carries a ball of a quarter of its radius.
    const WALL: f64 = 8.0;
    const BALL: f64 = WALL / 4.0;
    let (wall, plane, edge) = inclined_cylinder(WALL, 0.0, 0.0);
    let (_, _, guide) = inclined_cylinder(WALL - BALL, -BALL, 0.0);
    let turn = Turn {
        wall: &wall,
        plane: &plane,
        guide: &guide,
        radius: BALL,
        normal: Vec3::Z,
    };
    // Sweep each sixth of the half rim on the same nominal Edge range.
    const SIXTHS: usize = 6;
    for interval in part_bounds(0.0, PI, SIXTHS).collect::<Vec<_>>().windows(2) {
        let limits = [interval[0], interval[1]].map(|u| {
            let [a, b, c, d] = turn.parameters(u);
            [Vec2::new(a, b), Vec2::new(c, d)]
        });
        let [band, conic] = [
            circular(Law::Constant(BALL)),
            Arc::new(BlendSection::conic(Law::Constant(BALL), Law::Constant(0.5))),
        ]
        .map(|section| {
            BlendSurface::between_contacts(
                [
                    BlendSupport::Surface(wall.clone(), NormalSide::Negative),
                    BlendSupport::Surface(plane.clone(), NormalSide::Negative),
                ],
                section,
                edge.clone(),
                (0.0, PI),
                limits,
            )
            .unwrap()
        });
        turn.verify(&band, 0.0, PI, true);
        for u in part_bounds(0.0, PI, ALONG) {
            let section = band.section_at(u).unwrap();
            let [left, right] = section.contacts;
            assert!((left.v + right.v).abs() * BALL <= LINEAR_RESOLUTION);
            let other = conic.section_at(u).unwrap();
            assert!(other.ball.coincides(section.ball, LINEAR_RESOLUTION));
            for (p, q) in section.contacts.into_iter().zip(other.contacts) {
                assert!(p.position.coincides(q.position, LINEAR_RESOLUTION));
                assert!(conic.eval(u, q.v).coincides(p.position, LINEAR_RESOLUTION));
            }
        }
        for (u, a) in [0.0, PI].into_iter().zip(interval) {
            assert!(
                band.section_at(u)
                    .unwrap()
                    .ball
                    .coincides(guide.eval(*a), LINEAR_RESOLUTION)
            );
        }
    }
}

/// The definition of the round of the tubes in a T over the quarter of their ellipse that runs out at 1.
pub(super) fn quarter() -> BlendDefinition {
    tubes_in_a_t_definition(TUBE, quarter_ellipse_with_knots(TUBE, &[]), ROUND)
}

/// The surface of `definition` over its spine, as the build makes it ([`Build::spine_definition`]).
fn over_the_spine(definition: BlendDefinition) -> BlendSurface {
    let edge = BlendBuild::new(definition, None).expect("a build");
    let on_spine = Build::of(&edge).spine_definition().expect("a spine");
    super::built(BlendBuild::new(on_spine, None).expect("a build"), None).expect("a ball fits along the whole spine")
}

/// The spine of a surface guided by it.
fn spine_of(b: &BlendSurface) -> Curve {
    match b.definition().guide() {
        BlendGuide::Spine(spine) => spine.as_ref().clone(),
        BlendGuide::Edge => panic!("the surface runs along its edge"),
    }
}

#[test]
fn a_tangent_end_closed_or_passed_from_inside_goes_over_the_spine() {
    let tangent = quarter();
    assert!(spine_guides(&tangent));
    // The same blend with a contact curve that meets the edge at 1 while the supports still open, and without any
    // run-out when grown from the Edge: along the Edge. Passing the tip from inside needs the spine.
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
    assert!(spine_guides(&with_ends([None, None])));
    let BlendStart::RunOuts(r) = *tangent.start() else {
        unreachable!("the fixture runs out")
    };
    let from_the_edge = BlendDefinition::new(
        tangent.left().clone(),
        tangent.right().clone(),
        tangent.section().clone(),
        tangent.edge().clone(),
        (tangent.t0(), tangent.t1()),
        BlendStart::Edge(match r.start {
            RunOutStart::Grown(_, seeds) | RunOutStart::Section(_, seeds) => seeds,
        }),
    )
    .expect("a circle");
    assert!(!spine_guides(&from_the_edge));
    // A radius that varies has no spine.
    let growing = BlendDefinition::new(
        tangent.left().clone(),
        tangent.right().clone(),
        std::sync::Arc::new(BlendSection::circular(Law::linear(
            Sample { at: 0.0, value: ROUND },
            Sample {
                at: 1.0,
                value: ROUND * 1.5,
            },
        ))),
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

#[test]
fn a_ball_that_rolls_along_a_line_up_to_where_it_touches_a_cylinder_runs_out_over_its_spine() {
    // The foot circle of a cylinder of radius 7 about z on the plane z = 0, and the line x = 7 on that plane, which
    // touches the circle in (7, 0, 0): a ball of radius 3 outside the cylinder with the line on its surface has its
    // centre at the distance 10 from the axis and 3 from the line, (10 cos t, 10 sin t, √(9 − (10 cos t − 7)²)) in the
    // plane of the circle at the angle t; at t = 0 it touches both in (7, 0, 0), where the band closes. The edge is the
    // arc of the circle from −0.6 to 0 as a rational quadratic, an open edge; the surface starts at the cross section
    // known at its start, an end where it does not run out, as a ball that rolled onto the line there.
    let (boss, ball) = (7.0, 3.0);
    let axis = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("a frame");
    let cylinder = Surface::Cylinder(Cylinder::new(axis, boss));
    let floor = Surface::Plane(Plane::new(axis));
    let line = Curve::Line(Line::new(Vec3::new(boss, 0.0, 0.0), Vec3::Y));
    let on_floor = PCurve::Line2(Line2::new(Vec2::new(boss, 0.0), Vec2::Y));
    let cliff = CurveSupport::new(line, floor, on_floor, -10.0..10.0);
    let (from, half) = (-0.6, 0.3);
    let knots = std::sync::Arc::new(KnotVector::new(2, vec![0.0, 0.0, 0.0, 1.0, 1.0, 1.0], false).expect("knots"));
    let points = vec![
        Vec3::new(cos(from), sin(from), 0.0) * boss,
        Vec3::new(cos(-half), sin(-half), 0.0) * (boss / cos(half)),
        Vec3::new(boss, 0.0, 0.0),
    ];
    let edge = Curve::Nurbs(std::sync::Arc::new(
        Nurbs::new(knots, points, vec![1.0, cos(half), 1.0]).expect("an arc"),
    ));
    let centre = |t: f64| {
        let x = (boss + ball) * cos(t);
        Vec3::new(x, (boss + ball) * sin(t), sqrt(ball * ball - (x - boss) * (x - boss)))
    };
    let on_cylinder = |c: Vec3| {
        let foot = c - Vec3::new(c.x, c.y, 0.0) * (ball / (boss + ball));
        cylinder.uv_of(foot, Vec2::ZERO).expect("a point of the cylinder")
    };
    let (t0, t1) = (0.0, 1.0);
    let start = centre(from);
    let limit = centre(0.0);
    let seeds = [on_cylinder(start), cliff.place(start.y, start)];
    let touch = [on_cylinder(limit), cliff.place(0.0, limit)];
    let surface = BlendSurface::new(
        BlendSupport::Surface(cylinder, NormalSide::Positive),
        BlendSupport::Curve(std::sync::Arc::new(cliff)),
        std::sync::Arc::new(BlendSection::circular(Law::Constant(ball))),
        edge,
        t0,
        t1,
        BlendStart::RunOuts(BlendRunOuts {
            start: RunOutStart::Section(t0, seeds),
            ends: [None, Some(RunOutEnd::Tangent(touch))],
        }),
    )
    .expect("a ball fits up to where the line touches the cylinder");
    assert!(matches!(surface.definition().guide(), BlendGuide::Spine(_)));
    let first = surface.section_at(t0).expect("the cross section at the start");
    assert!(
        first.ball.dist(start) < LINEAR_RESOLUTION,
        "{:?} at the start",
        first.ball
    );
    for i in 1..ALONG {
        let u = t0 + (t1 - t0) * i as f64 / ALONG as f64;
        let c = surface.section_at(u).expect("a cross section").ball;
        let from_axis = sqrt(c.x * c.x + c.y * c.y);
        let from_line = sqrt((c.x - boss) * (c.x - boss) + c.z * c.z);
        assert!(
            (from_axis - boss - ball).abs() < LINEAR_RESOLUTION,
            "off the cylinder at {u}: {c:?}"
        );
        assert!(
            (from_line - ball).abs() < LINEAR_RESOLUTION,
            "off the line at {u}: {c:?}"
        );
        assert!(c.z > 0.0, "below the floor at {u}: {c:?}");
    }
    let end = surface.section_at(t1).expect("the limit");
    assert!(end.ball.dist(limit) < LINEAR_RESOLUTION, "{:?} at the end", end.ball);
    for contact in end.contacts {
        assert!(
            contact.position.dist(Vec3::new(boss, 0.0, 0.0)) < LINEAR_RESOLUTION,
            "{contact:?} at the end"
        );
    }
}

#[test]
fn the_spine_of_a_part_beyond_a_change_starts_on_the_spine_of_its_piece_and_ends_in_the_plane_of_the_edge() {
    // The round of the tubes runs out at 1 over its spine; a part beyond a change of support at 0.4 towards 0, where
    // it does not run out, and one towards 1, where it does.
    let b = over_the_spine(quarter());
    let spine = spine_of(&b);
    let edge = b.definition().edge().clone();
    let towards_start = part_spine(&spine, &edge, (0.0, 0.4), 0.4, false).expect("a spine");
    // At the change the point and the derivative of the spine of the piece: the same plane, the same ball.
    assert!(towards_start.eval(0.4).dist(spine.eval(0.4)) < 1e-12);
    assert!((towards_start.derivative(0.4) - spine.derivative(0.4)).length() < 1e-9);
    // Through the nodes of the spine of the piece inside the range.
    for t in spine.spans(0.0, 0.4) {
        assert!(towards_start.eval(t).dist(spine.eval(t)) < 1e-12, "the node at {t}");
    }
    // At the far end the normal plane of the edge: the derivative along the edge, its part along the edge that of the
    // spine there.
    let (along, own) = (
        edge.derivative(0.0).normalized().expect("a tangent"),
        towards_start.derivative(0.0),
    );
    assert!(own.cross(along).length() < 1e-9 * own.length());
    assert!((own.dot(along) - spine.derivative(0.0).dot(along)).abs() < 1e-9);
    // Where the piece runs out at the far end, the part reaches its limit as the piece does.
    let towards_end = part_spine(&spine, &edge, (0.4, 1.0), 0.4, true).expect("a spine");
    assert!((towards_end.derivative(1.0) - spine.derivative(1.0)).length() < 1e-9);
    assert!(towards_end.eval(1.0).dist(spine.eval(1.0)) < 1e-12);
}

#[test]
fn the_spine_of_a_part_that_ends_beyond_its_edge_goes_on_as_the_spine_of_its_piece() {
    // The edge of the tubes from 0.1 on, not continued before: at 0 it has no tangent to end across.
    let b = over_the_spine(quarter());
    let spine = spine_of(&b);
    let edge = b.definition().edge().clone();
    let nodes = [0.1, 0.4, 0.7, 1.0];
    let ended = NurbsCurve::interpolating(&nodes, &nodes.map(|t| edge.eval(t)), CubicEnds::Open([None, None]))
        .expect("regular")
        .bounded([DomainLimit::Pole; 2]);
    let ended = Curve::Nurbs(Arc::new(ended));
    let part = part_spine(&spine, &ended, (0.0, 0.4), 0.4, false).expect("a spine");
    assert!(part.eval(0.0).dist(spine.eval(0.0)) < 1e-12);
    assert!((part.derivative(0.0) - spine.derivative(0.0)).length() < 1e-9);
    // Up to its own end the edge decides, whether or not it goes on beyond.
    let up_to_its_end = part_spine(&spine, &ended, (0.1, 0.4), 0.4, false).expect("a spine");
    let along = ended.derivative(0.1).normalized().expect("a tangent");
    let own = up_to_its_end.derivative(0.1);
    assert!(own.cross(along).length() < 1e-9 * own.length());
}
