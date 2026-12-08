//! The spine of a blend that runs out where its supports become tangent, the curve whose normal planes carry its cross
//! sections there ([`BlendGuide::Spine`]).
//!
//! **When.** A blend surface runs over its spine where it runs out at an end of its range at which its supports
//! become tangent ([`RunOutEnd::Tangent`]): there both contact points come onto the shoulder, the band between them
//! closes in a point, and the system of the cross section is singular. The edge lies on its supports only within its
//! tolerance, so beside such an end it no longer tells on which side of it the contact points lie, and its breaks put
//! nodes of the fit wherever its curve has them, also where the cross sections are no longer conditioned
//! ([`Build::is_conditioned_at`]). The spine is the path of the centres of the balls: its cross sections are told by
//! the order of their contact points, not by the side of the edge, and its breaks follow the turn of the ball; the
//! shoulder stays towards the edge, as on every blend surface. Every other blend surface runs along its edge
//! ([`spine_guides`]). A spine is built for a circle of constant radius along an open edge between two surfaces, or
//! between a surface and a curve that touches it at the end (a ball that rolls along a cliff edge up to where the edge
//! touches the other support); a blend of another cross section that runs out so stays along its edge.
//!
//! **The spine** ([`Build::spine_definition`], on the build along the edge):
//!
//! 1. **Seed:** the first cross section of the build along the edge ([`Build::first`]) at its start
//!    ([`RunOutStart`]): between the run-outs, by continuation in the radius from the edge there or at a cross section
//!    known there, or at an end that does not run out, at the cross section known there; the seed then ends the spine
//!    at that end, and no march goes towards it.
//! 2. **March:** from the seed towards both ends of the range by pseudo-arclength continuation on the four unknowns of
//!    the cross section ([`Build::march_spine`]): a step of the length h along the tangent τ of the spine at the node
//!    before, the predictor x + h · dx/ds of the unknowns, and Newton on the system whose fourth equation holds the
//!    centre in the plane through c + h · τ perpendicular to τ. τ and dx/ds come from the null space of the first three
//!    equations ([`Build::spine_node`]). A step is kept where τ turned, and Newton moved the centre from the predictor,
//!    by at most [`MARCH_MAX_ANGLE`] of the step, and where the band between the contact points is still open; the next
//!    step aims at a turn of [`MARCH_TARGET_ANGLE`]. Towards an end where the supports become tangent the march goes
//!    up to the first node whose cross section is not conditioned ([`Build::is_conditioned_at`]), short of the centre
//!    of the limit, S + σ · r · n at the point S where they touch: a step that passes that centre or closes the band
//!    is halved. Towards any other end it goes until a node lies beyond the plane of the cross section of the edge
//!    there, perpendicular to the edge at its point at that end. A march ends without reaching its end where a step
//!    falls below 2⁻ᴷ of the first ([`BLEND_MARCH_HALVINGS`]).
//! 3. **Nodes:** at an end where the supports become tangent, the nodes whose cross sections are not conditioned drop
//!    and the centre of the limit ends the spine, at that end of the range; at any other end the cross section of the
//!    edge there ends it, the ball a neighbouring blend shares. Between them a node is kept where τ turned by
//!    [`MARCH_TARGET_ANGLE`] since the node kept before, so that the breaks of the fit follow the turn of the ball. A
//!    node gets the parameter of the edge whose normal plane holds its centre, the foot of the centre on the edge
//!    ([`pm_geometry::BlendCourse::foot`]); the seed keeps that of the start. A node whose parameter lies within the
//!    parameter resolution of the node kept before it or of the end is that one.
//! 4. **Curve:** the cubic C2 through the centres at those parameters ([`NurbsCurve::interpolating`]), at an end of the
//!    edge with the motion of the ball of the edge there, dc/dt, as its derivative, at an end where the supports become
//!    tangent with a natural end, where that motion is a limit.
//!
//! So u stays the parameter of the edge at every node of the spine, and the cross section there is the ball of the
//! build along the edge at that u; between the nodes the ball at u moves along the spine by the error of the
//! interpolation of the centres. The surface is the same set of circles. The cross sections on the spine are exact
//! wherever the spine lies: each solves the system with the plane of the spine at u.

use std::cmp::Ordering;
use std::sync::Arc;

use pm_geometry::{
    BlendDefinition, BlendGuide, BlendRunOuts, BlendSection, BlendStart, BlendSupport, BlendSurfaceError, CubicEnds,
    Curve, CurveEval, Law, NurbsCurve, RunOutEnd, RunOutStart, SectionSolution,
};
use pm_numerics::{
    ANGULAR_RESOLUTION, CORRECTOR_TARGET, Comparison, LINEAR_RESOLUTION, Range, TracedPoints, TracedPolyline, Vec2,
    Vec3, atan2, classify, compare_exact, compare_parameters, compare_with_tolerance, larger_exact, same_parameter,
    smaller_exact, solve_small,
};
use pm_trace::{Counter, Module, Tagged, Trace};

use super::Build;
use super::system::{BLEND_MARCH_HALVINGS, BLEND_MARCH_STEPS};
use crate::march::{MARCH_MAX_ANGLE, MARCH_TARGET_ANGLE};

/// The most a step of the march of the spine grows over the step before it: twice. A straight stretch of the spine,
/// over which the ball does not turn, is crossed in doubling steps, and the node that passes the plane at an end lies
/// at most one step beyond it.
const SPINE_STEP_GROWTH: f64 = 2.0;

/// Whether the cross sections of `definition` run over its spine ([`BlendGuide::Spine`]): the surface runs out at an
/// end of its range where its supports become tangent ([`RunOutEnd::Tangent`]), and it is a circle of constant radius
/// along an open edge between two supports of which at least one is a surface, the blend a spine is built for (see
/// the module). Every other blend surface runs along its edge.
///
/// # Cost
/// O(1).
pub(super) fn spine_guides(definition: &BlendDefinition) -> bool {
    let BlendStart::RunOuts(r) = definition.start() else {
        return false;
    };
    r.ends.iter().any(|end| matches!(end, Some(RunOutEnd::Tangent(_))))
        && matches!(definition.section().as_ref(), BlendSection::Circular(Law::Constant(_)))
        && (matches!(definition.left(), BlendSupport::Surface(..))
            || matches!(definition.right(), BlendSupport::Surface(..)))
        && definition.edge().period().is_none()
        && matches!(definition.guide(), BlendGuide::Edge)
}

/// The spine of a part of a blend beyond a change of support ([`crate::GeometricAlgorithmsBlended::continued_on`]),
/// over `range`, from `from`, the place of the change at one end of it, to the other end, the far one: `spine`, the
/// spine of the piece it continues, interpolated anew ([`NurbsCurve::interpolating`]) through its point at `from` with
/// its derivative there, its nodes inside `range` and its point at the far end. At the far end the derivative is the
/// part along `edge` of that of `spine` there, so that its normal plane is the normal plane of the edge; where the piece
/// runs out there (`far_runs_out`), the derivative of `spine`, whose limit the part reaches as the piece does.
///
/// So the part holds the ball of the piece at the change, its plane and point there those of `spine`, and at the far
/// end the ball of the edge on its own supports, whatever they are: the ball that a neighbour along the edge there
/// holds, or the next part of the same piece. A spine holds the ball of the edge at an end only on the supports it
/// was marched on, its normal plane there being oblique to that of the edge, and a part beyond a change of support
/// stands on others.
///
/// # Preconditions
/// `range` lies in the range of `spine`, `from` is one of its ends, and `edge` is the edge of the blend, in the space
/// of `spine`.
///
/// # Errors
/// [`BlendSurfaceError::NoSection`] at `from` where the edge has no tangent at the far end or the interpolation fails.
///
/// # Cost
/// An evaluation of `spine` per node inside `range`, the interpolation through them, O(n).
pub(crate) fn part_spine(
    spine: &Curve,
    edge: &Curve,
    (lo, hi): (f64, f64),
    from: f64,
    far_runs_out: bool,
) -> Result<Curve, BlendSurfaceError> {
    let no_section = || BlendSurfaceError::NoSection(from);
    let ahead = compare_exact(from, lo, "the place of a change, an end of the range as given") == Ordering::Equal;
    let far = if ahead { hi } else { lo };
    // The nodes of the spine inside the range; one within the parameter resolution of an end is that end.
    let ts: Vec<f64> = spine
        .spans(lo, hi)
        .into_iter()
        .filter(|&t| {
            compare_exact(t, lo, "a node of the spine against the range it was asked over") == Ordering::Equal
                || compare_exact(t, hi, "a node of the spine against the range it was asked over") == Ordering::Equal
                || !(same_parameter(t, lo) || same_parameter(t, hi))
        })
        .collect();
    let points: Vec<Vec3> = ts.iter().map(|&t| spine.eval(t)).collect();
    let at_far = spine.derivative(far);
    let far_rate = if far_runs_out {
        at_far
    } else {
        let along = edge.derivative(far).normalized().ok_or_else(no_section)?;
        along * along.dot(at_far)
    };
    let at_from = spine.derivative(from);
    let ends = if ahead {
        [at_from, far_rate]
    } else {
        [far_rate, at_from]
    };
    let curve = NurbsCurve::interpolating(&ts, &points, CubicEnds::Open(ends.map(Some))).map_err(|_| no_section())?;
    Ok(Curve::Nurbs(Arc::new(curve)))
}

/// A node of the march of the spine.
///
/// Invariant: `tangent` is a unit vector; `centre` and `contacts` are those of the unknowns `x`, `rate` their
/// derivative by the arc length of the spine along `tangent`. Established by [`Build::spine_node`].
#[derive(Clone, Copy, Debug)]
struct SpineNode {
    /// The centre of the ball.
    centre: Vec3,
    /// The unit tangent of the spine at the centre.
    tangent: Vec3,
    /// The parameters of the contact points on the left and the right support.
    x: [f64; 4],
    /// The derivative of `x` by the arc length of the spine along `tangent`.
    rate: [f64; 4],
    /// The contact points, left and right.
    contacts: [Vec3; 2],
}

/// The nodes of the spine from the seed towards one end of the range ([`Build::spine_nodes`]).
///
/// Invariant: `nodes` hold the parameters of the edge and the centres outwards from the seed, the seed not among them,
/// the end of the range last; `rate` is given exactly at an end that does not run out with tangent supports.
/// Established by [`Build::spine_nodes`].
struct SpineSide {
    /// The parameters of the edge and the centres of the nodes.
    nodes: Vec<(f64, Vec3)>,
    /// The motion of the ball of the edge at the end, by the parameter of the edge.
    rate: Option<Vec3>,
}

/// Where a march of the spine ends towards an end of the range ([`Build::march_spine`]).
#[derive(Clone, Copy, Debug)]
enum SpineEnd {
    /// The supports become tangent at that end: the centre of the limit of the cross section, short of which the
    /// march ends with the first node whose cross section is not conditioned.
    Limit(Vec3),
    /// Any other end: the plane of the cross section of the edge there, its point and its unit normal, beyond which
    /// the march ends with the first node.
    Plane(Vec3, Vec3),
}

impl Build<'_> {
    /// The definition of the blend of this build, which runs along its edge, with its cross sections carried by its
    /// spine ([`BlendDefinition::guided_by_spine`]); see the module for the steps.
    ///
    /// # Preconditions
    /// [`spine_guides`] holds for the definition of this build.
    ///
    /// # Errors
    /// [`BlendSurfaceError::NoSection`] at the start where it has no cross section or its band is closed; at an end
    /// that does not run out with tangent supports where the march does not reach its plane or the ball of the edge
    /// there is not the one it reached; at the parameter of a node where its foot on the edge is not found or lies
    /// before the node kept before it, where the balls do not move forward along the edge.
    ///
    /// # Cost
    /// The first cross section; per step of the march a Newton solve of the system of four unknowns and a solve of its
    /// Jacobian, about one step per [`MARCH_TARGET_ANGLE`] of the turn of the spine and the halvings towards a limit;
    /// per node kept a foot on the edge; a Newton per end of the edge; the interpolation of the nodes, O(n).
    pub(super) fn spine_definition(&self) -> Result<BlendDefinition, BlendSurfaceError> {
        let definition = self.definition;
        assert!(
            spine_guides(definition),
            "a spine guides a blend that runs out where its supports touch"
        );
        let BlendStart::RunOuts(run_outs) = *definition.start() else {
            unreachable!("a spine guides a blend that runs out")
        };
        let (t0, t1) = (definition.t0(), definition.t1());
        let at = run_outs.start.at();
        let no_section = |u: f64| BlendSurfaceError::NoSection(u);
        let first = self.first().map_err(|_| no_section(at))?;
        let r = first.radius;
        let along = self.course().derivative(at).normalized().ok_or(no_section(at))?;
        let seed = self.spine_node(first.x, along, r).ok_or(no_section(at))?;
        // The sign of the band at the seed tells which side of the spine an open band lies on.
        let side = match classify(Self::band(&seed) * r, LINEAR_RESOLUTION) {
            Comparison::Greater => 1.0,
            Comparison::Less => -1.0,
            Comparison::Within => return Err(no_section(at)),
        };
        let mut sides: Vec<SpineSide> = Vec::with_capacity(2);
        for (k, end) in [t0, t1].into_iter().enumerate() {
            // A start at this end, a cross section known there: the seed ends the spine there, with the motion of its
            // ball.
            if compare_exact(at, end, "a start as given against an end of the range as given") == Ordering::Equal {
                sides.push(SpineSide {
                    nodes: Vec::new(),
                    rate: Some(first.ball_rate),
                });
                continue;
            }
            let ahead = k == 1;
            let toward = match run_outs.ends[k].and_then(RunOutEnd::touch) {
                Some(touch) => SpineEnd::Limit(self.limit_centre(touch, r).ok_or(no_section(end))?),
                None => {
                    let d = self.course().derivatives(end, 1);
                    SpineEnd::Plane(d.at(0), d.at(1).normalized().ok_or(no_section(end))?)
                }
            };
            let marched = self.march_spine(&seed, ahead, r, side, toward);
            sides.push(self.spine_nodes(&seed, (at, end), &marched, toward)?);
        }
        let mut nodes: Vec<(f64, Vec3)> = sides[0].nodes.iter().rev().copied().collect();
        nodes.push((at, seed.centre));
        nodes.extend(sides[1].nodes.iter().copied());
        Trace::step(Module::GeometricAlgorithms, "procedural.spine", || {
            let centres: Vec<Vec3> = nodes.iter().map(|&(_, c)| c).collect();
            (
                format!("{} nodes of the spine over [{t0}, {t1}]", nodes.len()),
                vec![
                    Tagged::value("spine", TracedPolyline::new(centres.clone())),
                    Tagged::value("spine.nodes", TracedPoints::new(centres)),
                ],
            )
        });
        let ts: Vec<f64> = nodes.iter().map(|&(t, _)| t).collect();
        let centres: Vec<Vec3> = nodes.iter().map(|&(_, c)| c).collect();
        let spine = NurbsCurve::interpolating(&ts, &centres, CubicEnds::Open([sides[0].rate, sides[1].rate]))
            .map_err(|_| no_section(at))?;
        let start = BlendStart::RunOuts(BlendRunOuts {
            start: RunOutStart::Section(at, [Vec2::new(seed.x[0], seed.x[1]), Vec2::new(seed.x[2], seed.x[3])]),
            ends: run_outs.ends,
        });
        Ok(BlendDefinition::new(
            definition.left().clone(),
            definition.right().clone(),
            definition.section().clone(),
            definition.edge().clone(),
            (t0, t1),
            start,
        )?
        .guided_by_spine(Curve::Nurbs(Arc::new(spine))))
    }

    /// The nodes of the spine from the seed at `at` towards `end` (see the module, step 3) from the march `marched`
    /// towards it, and at an end that does not run out with tangent supports the motion of the ball of the edge there.
    ///
    /// # Errors
    /// As for [`Self::spine_definition`].
    ///
    /// # Cost
    /// A foot on the edge per node; at an end of the edge a Newton solve of its cross section.
    fn spine_nodes(
        &self,
        seed: &SpineNode,
        (at, end): (f64, f64),
        marched: &[SpineNode],
        toward: SpineEnd,
    ) -> Result<SpineSide, BlendSurfaceError> {
        let no_section = |u: f64| BlendSurfaceError::NoSection(u);
        let (outwards, sign) = match compare_exact(
            end,
            at,
            "an end of the range against the start inside it, both as given",
        ) {
            Ordering::Greater => (Comparison::Greater, 1.0),
            Ordering::Less | Ordering::Equal => (Comparison::Less, -1.0),
        };
        let (inner, last, rate) = match toward {
            SpineEnd::Plane(..) => {
                let Some(beyond) = marched.last() else {
                    return Err(no_section(end));
                };
                let before = marched.len().checked_sub(2).map_or(seed, |i| &marched[i]);
                let ball: SectionSolution = self.solve(end, beyond.x).map_err(|_| no_section(end))?;
                // The ball of the edge at the end lies on the last step of the march, which passed its plane: not
                // behind the node before it along its tangent, and the node after it not behind the ball.
                let not_behind = |from: Vec3, tangent: Vec3, to: Vec3| {
                    classify((to - from).dot(tangent) * sign, LINEAR_RESOLUTION) != Comparison::Less
                };
                if !(not_behind(before.centre, before.tangent, ball.ball)
                    && not_behind(ball.ball, beyond.tangent, beyond.centre))
                {
                    return Err(no_section(end));
                }
                (&marched[..marched.len() - 1], ball.ball, Some(ball.ball_rate))
            }
            SpineEnd::Limit(limit) => {
                // Beside the limit the cross sections that are not conditioned carry no node, nor a node that lies on
                // the limit.
                let mut count = marched.len();
                while count > 0
                    && (!self.is_conditioned_at(&marched[count - 1].x)
                        || marched[count - 1].centre.coincides(limit, LINEAR_RESOLUTION))
                {
                    count -= 1;
                }
                (&marched[..count], limit, None)
            }
        };
        let reach = Range::new(self.definition.t0(), self.definition.t1());
        let mut kept: Vec<(f64, Vec3)> = Vec::with_capacity(inner.len() + 1);
        let (mut near, mut turned_from) = (at, seed.tangent);
        for node in inner {
            let turn = (node.tangent - turned_from).length();
            if compare_with_tolerance(turn, MARCH_TARGET_ANGLE, ANGULAR_RESOLUTION) == Comparison::Less {
                continue;
            }
            let t = self
                .edge_course()
                .foot(node.centre, near, reach)
                .map_err(|_| no_section(near))?;
            match (compare_parameters(t, near), compare_parameters(end, t)) {
                (moved, ahead) if moved == outwards && ahead == outwards => {}
                (Comparison::Within, _) | (_, Comparison::Within) => continue,
                _ => return Err(no_section(t)),
            }
            kept.push((t, node.centre));
            (near, turned_from) = (t, node.tangent);
        }
        kept.push((end, last));
        Ok(SpineSide { nodes: kept, rate })
    }

    /// The march of the spine from `seed` towards the end of the range ahead (`ahead`) or behind, up to `toward`, the
    /// nodes outwards, the seed not among them (see the module, step 2). `side` is the sign of the band of an open
    /// cross section ([`Self::band`]). The march ends towards a plane with the first node beyond it, towards a limit
    /// with the first node whose cross section is not conditioned, and otherwise where a step falls below 2⁻ᴷ of the
    /// first ([`BLEND_MARCH_HALVINGS`]) or after [`BLEND_MARCH_STEPS`] attempts; a march that ends so before a plane
    /// has not reached it.
    ///
    /// # Cost
    /// A Newton solve of the system and a solve of its Jacobian per attempt, at most [`BLEND_MARCH_STEPS`].
    fn march_spine(&self, seed: &SpineNode, ahead: bool, r: f64, side: f64, toward: SpineEnd) -> Vec<SpineNode> {
        let sign = if ahead { 1.0 } else { -1.0 };
        // The step over which a curve of the curvature of the ball, 1 / r, turns by the aim of a step.
        let first = r * MARCH_TARGET_ANGLE;
        let shortest = first / f64::from(1u32 << BLEND_MARCH_HALVINGS);
        let mut nodes = Vec::new();
        let (mut at, mut h) = (*seed, first);
        for _ in 0..BLEND_MARCH_STEPS {
            if compare_exact(
                h,
                shortest,
                "a step halved from the first against the first halved as often as allowed",
            ) == Ordering::Less
            {
                break;
            }
            let along = at.tangent * sign;
            let point = at.centre + along * h;
            let predicted: [f64; 4] = std::array::from_fn(|i| at.x[i] + at.rate[i] * (h * sign));
            Trace::count(Counter::BlendSections, 1);
            let next = self
                .newton(
                    predicted,
                    self.bounds(&predicted),
                    |x: &[f64; 4]| self.offsets(x, r).map(|o| o.equations(point, along)),
                    CORRECTOR_TARGET,
                )
                .ok()
                .and_then(|(x, start)| self.spine_node(self.on_sheet(x, start), at.tangent, r));
            let Some(next) = next else {
                h /= 2.0;
                continue;
            };
            // The turn of the tangent and the correction of Newton over the step, against the bound of a march.
            let turn = (next.tangent - at.tangent).length();
            let corrected = next.centre.dist(point) / h;
            let follows =
                |way: f64| compare_with_tolerance(way, MARCH_MAX_ANGLE, ANGULAR_RESOLUTION) != Comparison::Greater;
            let way = larger_exact(turn, corrected, "two ways of one step, the larger of which bounds it");
            if !(follows(turn) && follows(corrected)) {
                h *= larger_exact(
                    MARCH_TARGET_ANGLE / way,
                    0.5,
                    "the aim of a step refused, at most halved as a refused step is: a tie halves either way",
                );
                continue;
            }
            // A band that closes, or a limit passed, over the step: the march comes as near to it as the cross
            // sections allow.
            let open = classify(Self::band(&next) * side * r, LINEAR_RESOLUTION) == Comparison::Greater;
            let before_limit = match toward {
                SpineEnd::Limit(limit) => {
                    classify((limit - next.centre).dot(along), LINEAR_RESOLUTION) == Comparison::Greater
                }
                SpineEnd::Plane(..) => true,
            };
            if !(open && before_limit) {
                h /= 2.0;
                continue;
            }
            nodes.push(next);
            // Towards a plane the first node beyond it ends the march; towards a limit the first node whose cross
            // section is not conditioned, since no node from there on carries the spine (see the module, step 3).
            let ended = match toward {
                SpineEnd::Plane(p, n) => {
                    classify((p - next.centre).dot(n) * sign, LINEAR_RESOLUTION) != Comparison::Greater
                }
                SpineEnd::Limit(_) => !self.is_conditioned_at(&next.x),
            };
            if ended {
                break;
            }
            let growth = match classify(way, ANGULAR_RESOLUTION) {
                Comparison::Greater => MARCH_TARGET_ANGLE / way,
                Comparison::Less | Comparison::Within => SPINE_STEP_GROWTH,
            };
            h *= smaller_exact(growth, SPINE_STEP_GROWTH, "the aim of a step against its most growth");
            at = next;
        }
        nodes
    }

    /// The node of the spine at the unknowns `x` of a solution for the radius `r`, its tangent oriented to the side of
    /// `along`: the tangent is the null space of the first three equations, the direction in which both centres move
    /// together ([`Self::offsets`]). With the fourth row (n · C_u, n · C_v, 0, 0) for n = `along` the system gives the
    /// motion dx with n · dc = 1, which the length of dc scales to the arc length. Empty at a pole of a support, where
    /// the Jacobian is singular or the centres do not move.
    ///
    /// # Cost
    /// The derivatives of both supports up to the second order, a solve of four unknowns.
    fn spine_node(&self, x: [f64; 4], along: Vec3, r: f64) -> Option<SpineNode> {
        let o = self.offsets(&x, r)?;
        let (_, jacobian) = o.equations(Vec3::ZERO, along);
        let dx = solve_small(jacobian, [0.0, 0.0, 0.0, 1.0])?;
        let dc = o.columns[0] * dx[0] + o.columns[1] * dx[1];
        let tangent = dc.normalized()?;
        let length = dc.length();
        Some(SpineNode {
            centre: o.centres[0],
            tangent,
            x,
            rate: dx.map(|d| d / length),
            contacts: [o.a.point, o.b.point],
        })
    }

    /// The band of the node `n`: the signed angle about its tangent from the left contact point to the right one, both
    /// seen from the centre in the plane perpendicular to the tangent. Its sign tells the side of the spine the band
    /// lies on, and where it vanishes the band has closed.
    ///
    /// # Cost
    /// O(1).
    fn band(n: &SpineNode) -> f64 {
        let across = |p: Vec3| {
            let d = p - n.centre;
            d - n.tangent * n.tangent.dot(d)
        };
        let (left, right) = (across(n.contacts[0]), across(n.contacts[1]));
        atan2(left.cross(right).dot(n.tangent), left.dot(right))
    }

    /// The centre of the limit of the cross section where the supports touch at the parameters `touch`: S + σ · r · n
    /// with S the point of a support that is a surface there, the left one if both are, and n its normal. Empty at a
    /// pole of the support.
    ///
    /// # Preconditions
    /// A support is a surface ([`spine_guides`]).
    ///
    /// # Cost
    /// An evaluation of that support with its first derivatives.
    fn limit_centre(&self, touch: [Vec2; 2], r: f64) -> Option<Vec3> {
        let side = (0..2)
            .find(|&side| matches!(self.definition.support_at(side), BlendSupport::Surface(..)))
            .expect("a spine guides a blend with a support that is a surface");
        let a = self.support_point(side, touch[side].x, touch[side].y)?;
        Some(a.point + a.normal * (self.sigma(side) * r))
    }
}
