//! The spine of a blend is the curve whose normal planes carry its cross sections ([`BlendGuide::Spine`]).
//!
//! A constant ball between two Surfaces can travel independently of its Edge. The seed fixes the
//! connected branch. The far end is the ball grown on the Edge there, or the same oriented section
//! after one circuit. A crossing of its plane elsewhere does not terminate the march. The increasing
//! coordinate is distance along the polygon of accepted centres scaled to the original range.
//! The cubic fit uses the oriented end tangents or closes periodically. Both contacts and their
//! winding are checked against the section fit. This construction uses the same march as a run-out.
//!
//! **Tangent run-outs.** A blend surface runs over its spine where it runs out at an end of its range at which its supports
//! become tangent ([`RunOutEnd::Tangent`]): there both contact points come onto the shoulder, the band between them
//! closes in a point, and the system of the cross section is singular. The edge lies on its supports only within its
//! tolerance, so beside such an end it no longer tells on which side of it the contact points lie, and its breaks put
//! nodes of the fit wherever its curve has them, also where the cross sections are no longer conditioned
//! ([`Build::is_conditioned_at`]). The spine is the path of the centres of the balls: its cross sections are told by
//! the order of their contact points, not by the side of the edge, and its breaks follow the turn of the ball; the
//! shoulder of the run-out stays towards the Edge. The guide for a tangent run-out ([`spine_guides`]) carries
//! a circle of constant radius along an open Edge between two Surfaces, or
//! between a surface and a curve that touches it at the end (a ball that rolls along a cliff edge up to where the edge
//! touches the other support); a blend of another cross section that runs out so stays along its edge.
//!
//! **The spine of a run-out** ([`Build::spine_definition`], on the build along the edge):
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
    BlendBuild, BlendDefinition, BlendGuide, BlendRunOuts, BlendStart, BlendSupport, BlendSurface, BlendSurfaceError,
    CubicEnds, Curve, CurveEval, NurbsCurve, RunOutEnd, RunOutStart, SectionRejection, SectionSolution, SectionStop,
};
use pm_numerics::{
    ANGULAR_RESOLUTION, CORRECTOR_TARGET, Comparison, LINEAR_RESOLUTION, Range, SolveError, TracedPoints,
    TracedPolyline, Vec2, Vec3, atan2, classify, compare_exact, compare_parameters, compare_with_tolerance,
    larger_exact, largest_exact, same_parameter, smaller_exact, solve_small,
};
use pm_trace::{Counter, Module, Tagged, Trace};

use super::system::{BLEND_MARCH_HALVINGS, BLEND_MARCH_STEPS, Offsets, Stopped};
use super::{Build, GeometricAlgorithmsBlendSurface};
use crate::march::{MARCH_MAX_ANGLE, MARCH_TARGET_ANGLE};

/// The most a step of the march of the spine grows over the step before it: twice. A straight stretch of the spine,
/// over which the ball does not turn, is crossed in doubling steps, and the node that passes the plane at an end lies
/// at most one step beyond it.
const SPINE_STEP_GROWTH: f64 = 2.0;

/// Whether the cross sections of `definition` run over its spine ([`BlendGuide::Spine`]): the surface runs out at an
/// end of its range where its supports become tangent ([`RunOutEnd::Tangent`]), and it is a circle of constant radius
/// along an open edge between two supports of which at least one is a surface, the blend a spine is built for (see
/// the module). On regular runs the Edge guide is tried first.
///
/// # Cost
/// O(1).
pub(super) fn spine_guides(definition: &BlendDefinition) -> bool {
    let BlendStart::RunOuts(r) = definition.start() else {
        return false;
    };
    r.ends.iter().any(|end| matches!(end, Some(RunOutEnd::Tangent(_))))
        && definition.section().constant_size().is_some()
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
    let no_section = || BlendSurfaceError::NoSection(SectionStop::unresolved(from, SectionRejection::Guide));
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
    let curve = NurbsCurve::interpolating(&ts, &points, CubicEnds::Open(ends.map(Some))).map_err(|error| {
        BlendSurfaceError::NoSection(SectionStop::unresolved(from, SectionRejection::Interpolation(error)))
    })?;
    Ok(Curve::Nurbs(Arc::new(curve)))
}

/// A node of the march of the spine.
///
/// Invariant: `tangent` is a unit vector; `centre` and `contacts` are those of the unknowns `x`, `rate` their
/// derivative by the arc length of the spine along `tangent`. Established by [`SpineNode::from_offsets`].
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
    /// Maximum angular speed of the two radii per unit of centre travel.
    angular_speed: f64,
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
enum SpineEnd<'a> {
    /// The supports become tangent at that end: the centre of the limit of the cross section, short of which the
    /// march ends with the first node whose cross section is not conditioned.
    Limit(Vec3),
    /// Any other end: the plane of the cross section of the edge there, its point and its unit normal, beyond which
    /// the march ends with the first node.
    Plane(Vec3, Vec3),
    /// First forward arrival at this oriented section, including a return to the start.
    Station(&'a SpineNode),
}

/// Whether these offsets can be followed between prescribed sections without
/// using the Edge as the independent coordinate. A control on the Edge
/// continues to use its original course.
pub(super) fn can_follow_centres(definition: &BlendDefinition) -> bool {
    definition.section().constant_ball_radius().is_some()
        && matches!(definition.guide(), BlendGuide::Edge)
        && matches!(definition.left(), BlendSupport::Surface(..))
        && matches!(definition.right(), BlendSupport::Surface(..))
        && !matches!(definition.start(), BlendStart::RunOuts(_))
}

impl SpineNode {
    /// At a solved pair of offsets the null vector of their difference
    /// gives both contact velocities, oriented along the specified axis.
    fn from_offsets(x: [f64; 4], along: Vec3, o: Offsets) -> Option<Self> {
        let (_, jacobian) = o.equations(Vec3::ZERO, along);
        let dx = solve_small(jacobian, [0.0, 0.0, 0.0, 1.0])?;
        let dc = o.columns[0] * dx[0] + o.columns[1] * dx[1];
        let tangent = dc.normalized()?;
        let length = dc.length();
        let rate = dx.map(|d| d / length);
        let angular_speed = largest_exact(
            [
                (o.a.nu * rate[0] + o.a.nv * rate[1]).length(),
                (o.b.nu * rate[2] + o.b.nv * rate[3]).length(),
            ],
            0.0,
            "upper bound on the angular speed, the same at a tie",
        );
        Some(SpineNode {
            centre: o.centres[0],
            tangent,
            x,
            rate,
            angular_speed,
            contacts: [o.a.point, o.b.point],
        })
    }

    /// Contact coordinates in the two parameter planes, in support order.
    fn parameters(&self) -> [Vec2; 2] {
        [Vec2::new(self.x[0], self.x[1]), Vec2::new(self.x[2], self.x[3])]
    }
}

impl Build<'_> {
    /// One regular section fixes the branch and the signed order of the contacts.
    fn seed_at(&self, at: f64) -> Result<(SpineNode, SectionSolution, f64), BlendSurfaceError> {
        let no_section = |u: f64| BlendSurfaceError::NoSection(SectionStop::unresolved(u, SectionRejection::Guide));
        let first = self.first().map_err(super::unsolved(at))?;
        let r = first.radius;
        let along = self.course().derivative(at).normalized().ok_or(no_section(at))?;
        let seed = self.spine_node(first.x, along, r).ok_or(no_section(at))?;
        let side = Self::travel_side(&seed, r).ok_or(no_section(at))?;
        Ok((seed, first, side))
    }

    /// The signed opening fixes which side of the spine carries an open roll.
    fn travel_side(seed: &SpineNode, r: f64) -> Option<f64> {
        match classify(Self::band(seed) * r, LINEAR_RESOLUTION) {
            Comparison::Greater => Some(1.0),
            Comparison::Less => Some(-1.0),
            Comparison::Within => None,
        }
    }

    /// Depart and arrive at known contacts. Neither ball has to lie in the
    /// endpoint normal plane of the Edge. The order of the contacts
    /// supplies the tangent even past a turn of the Edge projection.
    pub(super) fn between_contacts(&self, end: [Vec2; 2]) -> Result<BlendSurface, BlendSurfaceError> {
        let def = self.definition;
        let BlendStart::Section(lo, start) = *def.start() else {
            unreachable!("the first section is prescribed")
        };
        let r = def
            .section()
            .constant_ball_radius()
            .expect("the prescribed sections have a common radius");
        let node = |at, [left, right]: [Vec2; 2]| {
            let fail = || BlendSurfaceError::NoSection(SectionStop::unresolved(at, SectionRejection::Guide));
            let x = [left.x, left.y, right.x, right.y];
            let offsets = self.offsets(&x, r).ok_or_else(fail)?;
            if !offsets.centres[0].coincides(offsets.centres[1], LINEAR_RESOLUTION) {
                return Err(fail());
            }
            // Right follows left in the direction e × T around the centre.
            // Thus T is parallel to right × left for the two radial vectors.
            let left = offsets.a.normal * self.sigma(0);
            let right = offsets.b.normal * self.sigma(1);
            if left.is_parallel_within(right, r, LINEAR_RESOLUTION) {
                return Err(fail());
            }
            let along = right.cross(left).normalized().ok_or_else(fail)?;
            SpineNode::from_offsets(x, along, offsets).ok_or_else(fail)
        };
        let seed = node(lo, start)?;
        let target = node(def.t1(), end)?;
        let side = Self::travel_side(&seed, r)
            .ok_or_else(|| BlendSurfaceError::NoSection(SectionStop::unresolved(lo, SectionRejection::Guide)))?;
        self.follow(seed, target, lo, r, side, None)
    }

    /// Carry the run on the connected offset intersection. Use chord
    /// length as an increasing parameter for the interpolant. Only
    /// its normal planes enter the section solver. The two support offsets
    /// determine the centres and contact points again at every station.
    ///
    /// # Preconditions
    /// [`can_follow_centres`] holds.
    ///
    /// # Errors
    /// [`BlendSurfaceError::NoSection`] on loss of the branch, failure to
    /// close or fit, or a change of winding on either support.
    ///
    /// # Cost
    /// O(N) space and work for N accepted stations, besides the small
    /// systems solved at each attempt and the final section fit.
    pub(super) fn follow_centres(
        &self,
        continuation: Option<Arc<dyn pm_geometry::Continuation>>,
    ) -> Result<BlendSurface, BlendSurfaceError> {
        let def = self.definition;
        let (lo, hi) = (def.t0(), def.t1());
        let at = match def.start() {
            BlendStart::Section(u, _) => *u,
            _ => lo,
        };
        let ahead = same_parameter(at, lo);
        let fail = || BlendSurfaceError::NoSection(SectionStop::unresolved(at, SectionRejection::Guide));
        let (seed, initial, side) = self.seed_at(at)?;
        let r = initial.radius;
        let target = if def.is_closed() {
            seed
        } else {
            let end = if ahead { hi } else { lo };
            let edge = self.edge_course().eval(end);
            let uv = |side: usize| {
                let support = def.support_at(side);
                let from = seed.parameters()[side];
                let hit = support
                    .distance(edge, from, support.surface().search_bounds(from))
                    .ok()?;
                edge.coincides(hit.point, LINEAR_RESOLUTION).then_some(hit.uv)
            };
            let seeds = [uv(0).ok_or_else(fail)?, uv(1).ok_or_else(fail)?];
            let ball = self
                .grown_at(end, seeds, &mut Vec::new())
                .map_err(super::unsolved(end))?;
            let along = self.course().derivative(end).normalized().ok_or_else(fail)?;
            self.spine_node(ball.x, along, r).ok_or_else(fail)?
        };
        self.follow(seed, target, at, r, side, continuation)
    }

    /// March a connected branch between two stations, fit its guide and verify
    /// the terminal section of the resulting band on both lifted supports.
    fn follow(
        &self,
        seed: SpineNode,
        target: SpineNode,
        at: f64,
        r: f64,
        side: f64,
        continuation: Option<Arc<dyn pm_geometry::Continuation>>,
    ) -> Result<BlendSurface, BlendSurfaceError> {
        let def = self.definition;
        let (lo, hi) = (def.t0(), def.t1());
        let ahead = same_parameter(at, lo);
        let fail = || BlendSurfaceError::NoSection(SectionStop::unresolved(at, SectionRejection::Guide));
        let mut path = self
            .march_spine(&seed, ahead, r, side, SpineEnd::Station(&target))
            .map_err(|why| BlendSurfaceError::NoSection(SectionStop::unresolved(at, why)))?;
        let end = path.pop().expect("a completed march has a terminal section");
        if path
            .last()
            .is_some_and(|p| p.centre.coincides(target.centre, LINEAR_RESOLUTION))
        {
            path.pop();
        }
        if path.is_empty() && def.is_closed() {
            return Err(fail());
        }
        let (first, last) = if ahead {
            (seed, target)
        } else {
            path.reverse();
            (target, seed)
        };
        let mut centres = Vec::with_capacity(path.len() + 2);
        let mut knots = Vec::with_capacity(path.len() + 2);
        let mut length = 0.0;
        let mut previous = first.centre;
        for here in std::iter::once(first.centre).chain(path.iter().map(|p| p.centre)) {
            length += previous.dist(here);
            knots.push(length);
            centres.push(here);
            previous = here;
        }
        length += previous.dist(last.centre);
        if classify(length, LINEAR_RESOLUTION) != Comparison::Greater {
            return Err(fail());
        }
        for u in &mut knots {
            *u = lo + (hi - lo) * (*u / length);
        }
        knots.push(hi);
        let ends = if def.is_closed() {
            CubicEnds::Closed
        } else {
            centres.push(last.centre);
            let speed = length / (hi - lo);
            CubicEnds::Open([Some(first.tangent * speed), Some(last.tangent * speed)])
        };
        let spine = NurbsCurve::interpolating(&knots, &centres, ends).map_err(|error| {
            BlendSurfaceError::NoSection(SectionStop::unresolved(at, SectionRejection::Interpolation(error)))
        })?;
        let start = BlendStart::Section(at, seed.parameters());
        let on_spine = def.restarted(start)?.guided_by_spine(Curve::Nurbs(Arc::new(spine)));
        let run = BlendBuild::new(on_spine, continuation)?;
        let core = Build::of(&run).core().map_err(BlendSurfaceError::NoSection)?;
        // The fit marches again in the guide planes. Its terminal section
        // must agree with the first march on the same lifted parameter sheet.
        let terminal = core.spline().eval(if ahead { hi } else { lo });
        // The origin of the fitted frame depends on the profile. Recover
        // the rolling centres from the two actual contact parameters.
        let [a, b] = [terminal.left, terminal.right];
        let offsets = self.offsets(&[a.x, a.y, b.x, b.y], r).ok_or_else(fail)?;
        if !self.same_lift(&end, [a, b])
            || !offsets
                .centres
                .iter()
                .all(|c| c.coincides(end.centre, LINEAR_RESOLUTION))
        {
            return Err(fail());
        }
        let band = run.finished(core);
        // An oriented centre path can carry a backwards spring or a
        // folded shoulder. A new guide must carry the complete strip
        // between the prescribed stations in the direction of travel.
        if let Some(u) = band.band_folds(lo, hi) {
            return Err(BlendSurfaceError::NoSection(SectionStop::limit(u)));
        }
        Ok(band)
    }

    /// Test a forward crossing of the target normal plane. Correct it on the
    /// current sheet and use the incoming tangent to orient its velocity.
    /// The plane can meet the path away from the prescribed section.
    fn arrival(
        &self,
        target: &SpineNode,
        before: &SpineNode,
        after: &SpineNode,
        sign: f64,
        r: f64,
    ) -> Option<SpineNode> {
        let side = |n: &SpineNode| classify((n.centre - target.centre).dot(target.tangent) * sign, LINEAR_RESOLUTION);
        if side(before) != Comparison::Less || side(after) == Comparison::Less {
            return None;
        }
        let (x, start) = self
            .newton(
                after.x,
                self.bounds(&after.x),
                |x| self.offsets(x, r).map(|o| o.equations(target.centre, target.tangent)),
                CORRECTOR_TARGET,
            )
            .ok()?;
        let end = self.spine_node(self.on_sheet(x, start), before.tangent, r)?;
        if !end.centre.coincides(target.centre, LINEAR_RESOLUTION)
            || !end
                .tangent
                .is_same_direction_within(target.tangent, r, LINEAR_RESOLUTION)
            || !end
                .contacts
                .into_iter()
                .zip(target.contacts)
                .all(|(p, q)| p.coincides(q, LINEAR_RESOLUTION))
        {
            return None;
        }
        let [a, b, c, d] = self.on_sheet(target.x, end.x);
        self.same_lift(&end, [Vec2::new(a, b), Vec2::new(c, d)]).then_some(end)
    }

    /// Both contacts must reach the indicated copies of their supports. The
    /// spatial test alone cannot distinguish different winding numbers.
    fn same_lift(&self, end: &SpineNode, lifted: [Vec2; 2]) -> bool {
        for (i, support) in [self.definition.left(), self.definition.right()]
            .into_iter()
            .enumerate()
        {
            let uv = end.parameters()[i];
            let step = support.surface().parameter_reach([uv], LINEAR_RESOLUTION);
            if compare_with_tolerance(lifted[i].x, uv.x, step.x) != Comparison::Within
                || compare_with_tolerance(lifted[i].y, uv.y, step.y) != Comparison::Within
            {
                return false;
            }
        }
        true
    }

    /// The definition of the blend of this build, which runs along its edge, with its cross sections carried by its
    /// spine ([`BlendDefinition::guided_by_spine`]); see the module for the steps.
    ///
    /// # Preconditions
    /// [`spine_guides`] holds for the definition of this build.
    ///
    /// # Errors
    /// [`BlendSurfaceError::NoSection`] at the start where it has no cross section or its band is closed; at an end
    /// where the march fails to reach the terminal plane or the loss of conditioning at a tangent run-out,
    /// or where the ball of the Edge on the terminal plane is not the one reached by the march. Also at
    /// a node whose foot is missing or lies before the foot of the preceding node.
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
        let no_section = |u: f64| BlendSurfaceError::NoSection(SectionStop::unresolved(u, SectionRejection::Guide));
        let (seed, first, side) = self.seed_at(at)?;
        let r = first.radius;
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
            let marched = self
                .march_spine(&seed, ahead, r, side, toward)
                .map_err(|why| BlendSurfaceError::NoSection(SectionStop::unresolved(end, why)))?;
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
        let spine = NurbsCurve::interpolating(&ts, &centres, CubicEnds::Open([sides[0].rate, sides[1].rate])).map_err(
            |error| BlendSurfaceError::NoSection(SectionStop::unresolved(at, SectionRejection::Interpolation(error))),
        )?;
        let start = BlendStart::RunOuts(BlendRunOuts {
            start: RunOutStart::Section(at, seed.parameters()),
            ends: run_outs.ends,
        });
        Ok(definition
            .restarted(start)?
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
        toward: SpineEnd<'_>,
    ) -> Result<SpineSide, BlendSurfaceError> {
        let no_section = |u: f64| BlendSurfaceError::NoSection(SectionStop::unresolved(u, SectionRejection::Guide));
        let (outwards, sign) = match compare_exact(
            end,
            at,
            "an end of the range against the start inside it, both as given",
        ) {
            Ordering::Greater => (Comparison::Greater, 1.0),
            Ordering::Less | Ordering::Equal => (Comparison::Less, -1.0),
        };
        let (inner, last, rate) = match toward {
            SpineEnd::Station(_) => unreachable!("an independent march uses its own stations"),
            SpineEnd::Plane(..) => {
                let Some(beyond) = marched.last() else {
                    return Err(no_section(end));
                };
                let before = marched.len().checked_sub(2).map_or(seed, |i| &marched[i]);
                let ball: SectionSolution = self.solve(end, beyond.x).map_err(super::unsolved(end))?;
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
                .map_err(super::unsolved(near))?;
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
    /// with the first node whose cross section is not conditioned.
    ///
    /// # Errors
    /// [`SectionRejection::Spine`] if a step falls below 2⁻ᴷ of the first
    /// ([`BLEND_MARCH_HALVINGS`]) or the attempt budget runs out before reaching that end.
    ///
    /// # Cost
    /// A Newton solve of the system and a solve of its Jacobian per attempt, at most [`BLEND_MARCH_STEPS`].
    fn march_spine(
        &self,
        seed: &SpineNode,
        ahead: bool,
        r: f64,
        side: f64,
        toward: SpineEnd<'_>,
    ) -> Result<Vec<SpineNode>, SectionRejection> {
        let sign = if ahead { 1.0 } else { -1.0 };
        // The first step resolves the faster of the two rotating radii.
        // On nearly straight runs a turn at the ball curvature bounds the step.
        let first = MARCH_TARGET_ANGLE
            / larger_exact(
                seed.angular_speed,
                r.recip(),
                "the two bounds give the same step at a tie",
            );
        let shortest = first / f64::from(1u32 << BLEND_MARCH_HALVINGS);
        let mut nodes = Vec::new();
        let mut failure = None;
        let mut attempted = (seed.centre, sign * first);
        let stopped = |first, attempted, settled| {
            let stop = Stopped::<(Vec3, f64)>::new(first, attempted, settled);
            let (centre, step) = stop.interval;
            SectionRejection::Spine {
                centre,
                step,
                error: stop.error,
                settled: stop.settled,
            }
        };
        let (mut at, mut h) = (*seed, first);
        for _ in 0..BLEND_MARCH_STEPS {
            if compare_exact(
                h,
                shortest,
                "a step halved from the first against the first halved as often as allowed",
            ) == Ordering::Less
            {
                return Err(stopped(failure, attempted, true));
            }
            attempted = (at.centre, sign * h);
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
                .and_then(|(x, start)| {
                    self.spine_node(self.on_sheet(x, start), at.tangent, r)
                        .ok_or(SolveError::NotConverged)
                });
            let next = match next {
                Ok(node) => node,
                Err(error) => {
                    failure.get_or_insert((attempted, error));
                    h /= 2.0;
                    continue;
                }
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
                SpineEnd::Plane(..) | SpineEnd::Station(_) => true,
            };
            if !(open && before_limit) {
                h /= 2.0;
                continue;
            }
            // Towards a plane the first node beyond it ends the march; towards a limit the first node whose cross
            // section is not conditioned, since no node from there on carries the spine (see the module, step 3).
            let ended = match toward {
                SpineEnd::Plane(p, n) => {
                    classify((p - next.centre).dot(n) * sign, LINEAR_RESOLUTION) != Comparison::Greater
                }
                SpineEnd::Limit(_) => !self.is_conditioned_at(&next.x),
                SpineEnd::Station(target) => {
                    if let Some(end) = self.arrival(target, &at, &next, sign, r) {
                        nodes.push(end);
                        return Ok(nodes);
                    }
                    false
                }
            };
            nodes.push(next);
            if ended {
                return Ok(nodes);
            }
            let growth = match classify(way, ANGULAR_RESOLUTION) {
                Comparison::Greater => MARCH_TARGET_ANGLE / way,
                Comparison::Less | Comparison::Within => SPINE_STEP_GROWTH,
            };
            h *= smaller_exact(growth, SPINE_STEP_GROWTH, "the aim of a step against its most growth");
            at = next;
        }
        Err(stopped(failure, attempted, false))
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
        SpineNode::from_offsets(x, along, o)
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

#[cfg(test)]
mod tests {
    use super::*;
    use pm_geometry::test_support::blend_fixtures::{circular, inclined_cylinder, seeds};
    use pm_geometry::{BlendBuild, Law, NormalSide, SurfaceEval};
    use pm_numerics::sin_cos;
    use std::f64::consts::{FRAC_PI_3, FRAC_PI_4, TAU};

    /// Walk half a revolution each way from an exact centre. The plane through
    /// the cylinder axis and the seed cuts the centre ellipse again at the
    /// opposite radial direction. Only the two offsets determine the nodes.
    #[test]
    fn the_centre_and_contacts_remain_regular_where_the_edge_foot_turns() {
        const RADIUS: f64 = 20.0;
        const HEIGHT: f64 = 200.0;
        let (s, c) = sin_cos(FRAC_PI_3);
        let (wall, plane, edge) = inclined_cylinder(RADIUS, HEIGHT, FRAC_PI_3);
        let normal = Vec3::new(s, 0.0, c);
        let limit = RADIUS * (1.0 - s);
        for r in [2.0, limit, 3.0] {
            let a = RADIUS - r;
            let centre = |radial: Vec3| radial * a + Vec3::Z * (HEIGHT - (a * radial.x * s + r) / c);
            let tangent = |radial: Vec3| Vec3::new(-radial.y, radial.x, radial.y * s / c).normalized().unwrap();
            let contacts = |radial: Vec3| [centre(radial) + radial * r, centre(radial) + normal * r];
            // At the high tip the Edge equation has dφ/dθ = (R − r/(1 − sin α))/(R − r).
            let slope = (RADIUS - r / (1.0 - s)) / a;
            assert_eq!(slope.abs() <= pm_numerics::ANGULAR_RESOLUTION, r == limit);
            assert!(a * c > r, "the tube radius is below the smallest radius of curvature");
            for seam in [0.0, FRAC_PI_4, std::f64::consts::PI] {
                let support = |s| BlendSupport::Surface(s, NormalSide::Negative);
                let definition = BlendDefinition::new(
                    support(wall.clone()),
                    support(plane.clone()),
                    circular(Law::Constant(r)),
                    edge.clone(),
                    (seam, seam + TAU),
                    BlendStart::Edge(seeds(&wall, &plane, &edge, seam)),
                )
                .unwrap();
                let data = BlendBuild::new(definition, None).unwrap();
                let build = Build::of(&data);
                let (y, x) = sin_cos(seam);
                let radial = Vec3::new(x, y, 0.0);
                let (_, _, guide) = inclined_cylinder(a, HEIGHT - r / c, FRAC_PI_3);
                let turn = super::super::guide_tests::Turn {
                    wall: &wall,
                    plane: &plane,
                    guide: &guide,
                    radius: r,
                    normal,
                };
                let high = std::f64::consts::PI;
                let high = build.solve(high, turn.parameters(high)).unwrap();
                assert!(high.ball.dist(centre(-Vec3::X)) <= LINEAR_RESOLUTION);
                assert!(high.ball_rate.dist(tangent(-Vec3::X) * (a * slope)) <= LINEAR_RESOLUTION);
                let seed = build.spine_node(turn.parameters(seam), tangent(radial), r).unwrap();
                let side = Build::band(&seed).signum();
                let end = Vec3::Z.cross(-radial);
                for ahead in [false, true] {
                    let sign = if ahead { 1.0 } else { -1.0 };
                    let toward = SpineEnd::Plane(centre(-radial), end);
                    let nodes = build.march_spine(&seed, ahead, r, side, toward).unwrap();
                    let mut before = seed;
                    for node in &nodes {
                        assert!((node.centre - before.centre).dot(before.tangent) * sign > 0.0);
                        let d = Vec3::new(node.centre.x, node.centre.y, 0.0).normalized().unwrap();
                        let expected = contacts(d);
                        assert!(node.centre.dist(centre(d)) <= LINEAR_RESOLUTION);
                        assert!(node.tangent.dist(tangent(d)) * a <= LINEAR_RESOLUTION);
                        let rates = node.rate;
                        for (i, support) in [&wall, &plane].into_iter().enumerate() {
                            assert!(node.contacts[i].dist(expected[i]) <= LINEAR_RESOLUTION);
                            let jet = support.derivatives(node.x[2 * i], node.x[2 * i + 1], 1);
                            let velocity = jet.at(1, 0) * rates[2 * i] + jet.at(0, 1) * rates[2 * i + 1];
                            let mut target = tangent(d);
                            if i == 0 {
                                target = Vec3::new(target.x * RADIUS / a, target.y * RADIUS / a, target.z);
                            }
                            assert!(velocity.dist(target) * a <= LINEAR_RESOLUTION);
                        }
                        before = *node;
                    }
                    assert!(!nodes.is_empty());
                    assert!(before.centre.dot(radial) < 0.0);
                    assert!(before.centre.dot(end) * sign >= -LINEAR_RESOLUTION);
                }
                turn.verify_halves(&edge, seam, false);
                turn.verify_halves(&edge, seam, true);
                turn.verify_circuit(data.definition(), r < limit);
            }
        }
    }

    /// The centre of the round on a horizontal rim runs around a circle.
    /// A plane outside it cannot be reached in any number of turns.
    #[test]
    fn exhausting_the_spine_march_cannot_supply_a_partial_guide() {
        let (wall, plane, edge) = inclined_cylinder(5.0, 3.0, 0.0);
        let r = 1.0;
        let start = BlendStart::Edge(seeds(&wall, &plane, &edge, 0.0));
        let definition = BlendDefinition::new(
            BlendSupport::Surface(wall, NormalSide::Negative),
            BlendSupport::Surface(plane, NormalSide::Negative),
            circular(Law::Constant(r)),
            edge,
            (0.0, TAU),
            start,
        )
        .unwrap();
        let data = BlendBuild::new(definition, None).unwrap();
        let build = Build::of(&data);
        let seed = build.spine_node(build.first().unwrap().x, Vec3::Y, r).unwrap();
        let side = Build::band(&seed).signum();
        for ahead in [false, true] {
            let sign = if ahead { 1.0 } else { -1.0 };
            let beyond = SpineEnd::Plane(Vec3::Y * (5.0 * sign), Vec3::Y);
            let result = build.march_spine(&seed, ahead, r, side, beyond);
            let Err(SectionRejection::Spine {
                centre,
                step,
                error,
                settled,
            }) = result
            else {
                panic!("an unreachable plane stops the spine march")
            };
            assert!(!settled);
            assert_eq!(error, SolveError::NotConverged);
            assert!(step * sign > 0.0);
            assert!((centre.dist(Vec3::Z * 2.0) - 4.0).abs() <= LINEAR_RESOLUTION);
        }
    }

    /// The two cylinders meet tangentially at the end of their quarter
    /// ellipse. Their offsets have no regular section past the common tip.
    /// A plane beyond both cylinders therefore leaves the march short.
    #[test]
    fn the_minimum_step_at_a_closed_band_is_distinct_from_the_attempt_limit() {
        let data = BlendBuild::new(super::super::guide_tests::quarter(), None).unwrap();
        let build = Build::of(&data);
        let s = build.first().unwrap();
        let seed = build
            .spine_node(s.x, s.ball_rate.normalized().unwrap(), s.radius)
            .unwrap();
        let side = Build::band(&seed).signum();
        let depth = Vec3::new(seed.centre.x, 0.0, seed.centre.z).length();
        let toward = SpineEnd::Plane(-Vec3::Z * (depth + s.radius), -Vec3::Z);
        let result = build.march_spine(&seed, true, s.radius, side, toward);
        let Err(SectionRejection::Spine {
            centre, step, settled, ..
        }) = result
        else {
            panic!("a closed band cannot continue to the plane")
        };
        assert!(settled);
        assert!(step > 0.0 && centre.z < seed.centre.z && centre.z >= -depth - LINEAR_RESOLUTION);
    }
}
