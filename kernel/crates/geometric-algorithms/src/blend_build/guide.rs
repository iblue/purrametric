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
    SurfaceEval, representative_from, unroll,
};
use pm_numerics::{
    ANGULAR_RESOLUTION, Box3, CORRECTOR_TARGET, Comparison, LINEAR_RESOLUTION, Range, SolveError, TracedPoints,
    TracedPolyline, Vec2, Vec3, atan2, classify, compare_exact, compare_parameters, compare_with_tolerance,
    larger_exact, largest_exact, same_parameter, smaller_exact, solve_small,
};
use pm_trace::{Counter, Module, Tagged, Trace};

use super::system::{BLEND_MARCH_HALVINGS, BLEND_MARCH_STEPS, FIRST_SCALE, Offsets, Stopped};
use super::{BallAlong, Build, GeometricAlgorithmsBlendSurface, Room};
use crate::GeometricAlgorithmsCurve;
use crate::march::{MARCH_MAX_ANGLE, MARCH_TARGET_ANGLE};

/// The most a step of the march of the spine grows over the step before it: twice. A straight stretch of the spine,
/// over which the ball does not turn, is crossed in doubling steps, and the node that passes the plane at an end lies
/// at most one step beyond it.
const SPINE_STEP_GROWTH: f64 = 2.0;

/// Whether the cross sections of `definition` run over its spine ([`BlendGuide::Spine`]): the surface runs out at an
/// end of its range where its supports become tangent ([`RunOutEnd::Tangent`]) or starts inside to pass such a
/// place with both ends open. It is a circle of constant radius
/// along an open edge between two supports of which at least one is a surface, the blend a spine is built for (see
/// the module). On regular runs the Edge guide is tried first.
///
/// # Cost
/// O(1).
pub(super) fn spine_guides(definition: &BlendDefinition) -> bool {
    let BlendStart::RunOuts(r) = definition.start() else {
        return false;
    };
    (r.ends.iter().all(Option::is_none) || r.ends.iter().any(|end| matches!(end, Some(RunOutEnd::Tangent(_)))))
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
/// runs out there (`far_runs_out`), the derivative of `spine`, whose limit the part reaches as the piece does. It is
/// the derivative of `spine` as well where the curve of the edge ends before the far end, as one that comes to a pole
/// of a support does: no neighbour along the edge holds a ball at a place the edge does not reach.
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
    let edge_reaches = edge.domain(lo, hi).range.is_some_and(|within| {
        compare_exact(
            if ahead { within.hi() } else { within.lo() },
            far,
            "the part of a request a curve is defined on ends at the end of the request where the curve reaches it",
        ) == Ordering::Equal
    });
    let far_rate = if far_runs_out || !edge_reaches {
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

/// A station of the walk of the balls by the travel of a contact ([`Build::beyond_centre`]).
///
/// Invariant: `points` are the contact points on the left and the right support of the ball at the unknowns `x` and
/// `centre` is its centre, `travel` and `drift` their motions per unit of the motion of `x` along the walk; `side` is
/// the support whose contact the walk follows from here ([`Build::contact_station`]), `along` the unit direction of the travel of that contact and `rate`
/// the derivative of `x` by its arc length; `places` are the places of the Edge beside both contacts, counted on by
/// whole periods along a walk around a closed run; `stretch` and `beyond` are the least stretch of the offsets of both
/// supports at the ball and the side of their centres of curvature on which it lies ([`Build::outgrowth`]), all for the
/// radius of the walk. Established by [`Build::contact_station`].
#[derive(Clone, Copy, Debug)]
struct ContactStation {
    /// The parameters of the contact points on the left and the right support.
    x: [f64; 4],
    /// The contact points on the left and the right support.
    points: [Vec3; 2],
    /// The centre of the ball.
    centre: Vec3,
    /// The motions of the contact points per unit of the motion of `x` along the walk.
    travel: [Vec3; 2],
    /// The motion of the centre per unit of the motion of `x` along the walk.
    drift: Vec3,
    /// The support whose contact the walk follows from here.
    side: usize,
    /// The unit direction of the travel of that contact.
    along: Vec3,
    /// The derivative of `x` by the arc length of that travel.
    rate: [f64; 4],
    /// The places of the Edge beside the contacts, on by whole periods along a walk around a closed run.
    places: [f64; 2],
    /// The least stretch of the offsets of both supports at the ball.
    stretch: f64,
    /// Whether the ball lies beyond a centre of curvature of either support, at one, or short of all of them.
    beyond: Comparison,
}

impl ContactStation {
    /// The contact point the walk follows from here.
    fn point(&self) -> Vec3 {
        self.points[self.side]
    }

    /// The way from this station to `to` across the travel of the contact it follows: the motion of that contact
    /// along its direction.
    fn way_to(&self, to: &ContactStation) -> f64 {
        (to.points[self.side] - self.point()).dot(self.along)
    }

    /// Whether the balls of all places between this station and `to`, a step of the walk ahead, lie beyond a centre of
    /// curvature as those of both stations do: the stretch at both lies farther below 0 than it changes between them.
    fn stays_beyond_to(&self, to: &ContactStation) -> bool {
        let change = (to.stretch - self.stretch).abs();
        [self, to].iter().all(|station| {
            station.beyond == Comparison::Less
                && compare_exact(
                    station.stretch + change,
                    0.0,
                    "a stretch raised by what it changes over a step; at 0 a place between may lie at the centre",
                ) == Ordering::Less
        })
    }

    /// Whether the balls of all places between this station and `to`, a step of the walk ahead, cross something, where
    /// those of both stations cross it by `depths`: both together are deeper than the way of the centre between them.
    /// Along that way the depth changes by no more than the centre moves, so that every place on it lies within reach
    /// of one of the two. The way is the travel of the contact followed here times the speeds of the centre at both
    /// stations together, twice what a speed that changes evenly between them gives.
    ///
    /// # Preconditions
    /// The contact followed here moves at `to` as well.
    fn crosses_up_to(&self, to: &ContactStation, depths: [f64; 2]) -> bool {
        let speed = |station: &ContactStation| station.drift.length() / station.travel[self.side].length();
        let way = to.points[self.side].dist(self.point()) * (speed(self) + speed(to));
        // In the middle of the way half of the difference is left.
        compare_with_tolerance(depths[0] + depths[1], way, 2.0 * LINEAR_RESOLUTION) == Comparison::Greater
    }
}

/// The change of the stretch of an offset by the ball of radius `r` that a contact point solved to the target of the
/// corrector can show: the stretch is 1 − r · κ, and near a centre of curvature an error of the point moves r · κ by
/// about that error over r.
fn stretch_resolution(r: f64) -> f64 {
    CORRECTOR_TARGET / r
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

    /// A place of the Edge at which the supports alone prove that the blend has no cross section: where the ball of the
    /// constant radius r that touches both lies beyond a centre of curvature of one of them, and so crosses that
    /// support; and whether the ball fits somewhere along the run, `clearance` being how far what it must not cross
    /// lies from a centre. It does not ask how far a construction of the band gets.
    ///
    /// The balls are followed by the travel of a contact point, at each station that of the support whose offset the
    /// ball shrinks most, which stays regular where the centre stands still at a centre of curvature of that support,
    /// and both supports are asked at each station ([`Self::beyond_centre`]). The walk starts at the first ball whose
    /// contact on the left support lies across the run, or where there is none, on the right support
    /// ([`Self::contact_seed`]), and goes ahead along the Edge; on an open run, where no ball ahead fits or none
    /// crosses a support, it also goes back from the seed.
    ///
    /// # Returns
    /// The place of the Edge beside the contact on the crossed support of the first such ball on the run that the walk
    /// meets, in the range of the run, and whether the ball fits somewhere on the run ([`Self::beyond_centre`]).
    /// Neither is told where no ball has its contact on either support across the run.
    ///
    /// # Preconditions
    /// [`can_follow_centres`] holds and the definition starts at the seeds of the Edge ([`BlendStart::Edge`]).
    ///
    /// # Cost
    /// The length of the Edge, the seed and at most two walks ([`Self::contact_seed`], [`Self::beyond_centre`]). Where
    /// no ball of the full radius exists along the run, the search for a seed on both supports is the whole cost: at
    /// each place tried about three Newton solves, one of them refused, and at most about 5 K + 3, so at most about
    /// 2 (5 K + 3) [`BLEND_MARCH_STEPS`] along a run of as many steps of a march ([`BLEND_MARCH_HALVINGS`]).
    pub(super) fn ball_along(&self, clearance: impl Fn(Vec3) -> f64) -> BallAlong {
        let def = self.definition;
        let (lo, hi) = (def.t0(), def.t1());
        let seed = def.section().constant_ball_radius().and_then(|r| {
            let length = def.edge().length(lo, hi).ok()?;
            let (side, seed) = [0, 1]
                .into_iter()
                .find_map(|side| Some((side, self.contact_seed(side, r)?)))?;
            Some((r, length, side, seed))
        });
        let Some((r, length, side, (place, x, across))) = seed else {
            return BallAlong {
                crosses_at: None,
                room: Room::Untold,
            };
        };
        // The held contact lies in the normal plane of the Edge at the seed, which is the foot of the contact there.
        let mut near = [None; 2];
        near[side] = Some(place);
        let from_seed = |along: Vec3| {
            self.contact_station(x, side, along, near, r)
                .map_or((None, Room::Untold), |first| {
                    self.beyond_centre(first, length, r, &clearance)
                })
        };
        let (crosses_at, room) = from_seed(across);
        if def.is_closed() {
            // The walk counts on past the seam; the place itself lies in the range.
            return BallAlong {
                crosses_at: crosses_at.map(|at| representative_from(at, lo, hi - lo)),
                room,
            };
        }
        if crosses_at.is_some() && room == Room::Somewhere {
            return BallAlong { crosses_at, room };
        }
        // Behind the seed of an open run lies a part of it that the walk ahead does not cover.
        let (behind, room_behind) = from_seed(-across);
        BallAlong {
            crosses_at: crosses_at.or(behind),
            room: room.with(room_behind),
        }
    }

    /// The first ball of radius `r` along the run whose contact point on the support `side` lies across it, in the
    /// normal plane of the Edge at a place: the place, the unknowns and the unit tangent of the Edge there, the normal
    /// of that plane. The places tried start at the start of the run and lie a step of a march apart: the way over
    /// which the ball or the Edge turns by [`MARCH_TARGET_ANGLE`], whichever turns faster, so that the normal planes at
    /// two places tried turn by about that angle at most. At each the ball is grown from the Edge as the first cross
    /// section is, with the contact point held in the plane instead of the centre ([`Build::grown`]). The smallest
    /// ball, of the scale [`FIRST_SCALE`], lies at the start of the run next to the seeds of the definition, and at
    /// each further place next to the smallest ball at the place before.
    ///
    /// Two places a step apart have their balls next to each other, as two cross sections of a march have, and the
    /// scale at which the ball stops existing moves little from one to the next. So at each further place the
    /// continuation starts from the largest ball of the place before, solved here at its scale or, where Newton does
    /// not solve it there, at the scales below it by 2⁻ᴷ, 2 · 2⁻ᴷ, 4 · 2⁻ᴷ, … ([`Self::followed`]), and grows on from
    /// there; where none of those is solved, it starts from the smallest ball. Where it reaches the full radius, the
    /// ball is grown from the smallest one, and only a ball so grown from the Edge is a seed, as the first cross
    /// section of the round is. The two continuations may part: the one from the smallest ball doubles its steps and
    /// may reach the full radius in one step over a scale at which the short steps from the largest ball are refused,
    /// or the one from the largest ball may follow balls that the one from the smallest does not reach. While the ball
    /// of the place before is solved here, at its scale or below, the continuation from the smallest ball is not tried
    /// unless the one from the largest reaches the full radius. So where the two part over a stretch of places, the
    /// search finds a seed only past that stretch, where the continuation from the largest ball reaches the full radius
    /// or loses its ball, and none where the stretch runs to the end of the run.
    ///
    /// A contact point that moves around the run crosses the plane at its start wherever that start lies, also where
    /// the centres run beside that plane, and a ball beyond a centre of curvature is no fold of the continuation, since
    /// its contact point stays regular there. Where the contacts lie across a part of the run only, the search finds
    /// that part to the step, at its first place, unless the two continuations part there: then it finds it only past
    /// the stretch over which they part, and not at all where they part over the whole of it. A part shorter than a
    /// step may lie between two places tried. So it is for a ball many times the radius of a rod, whose contacts on the
    /// wall lie far along it, across the rim in a window of its normal planes that narrows as the ball grows: along the
    /// rim of the rod with tan α = 1 a window of about 3/72 of a turn for the ball of 90 mm and 1/72 for that of 212
    /// mm.
    ///
    /// # Returns
    /// Empty where no place tried has such a ball, where the continuation from the largest ball of the place before
    /// passes every place that has one without reaching the full radius, where the smallest ball of a continuation is
    /// not found, and where the definition does not start at the seeds of the Edge.
    ///
    /// # Cost
    /// Per place tried a Newton solve for the smallest ball and one for the largest ball of the place before. Where the
    /// scale at which the ball stops existing moves by less than 2ʲ⁻ᴷ between two places ([`BLEND_MARCH_HALVINGS`]),
    /// the continuation from there costs at most about 4 j + 1 solves ([`Build::grown`]), and where it falls by that
    /// much, j more to find the largest ball solved. Where none of those is solved, also a continuation from the
    /// smallest ball, at most about 4 K: at most about 5 K + 3 at a place. As many places as steps cover the run, at
    /// most [`BLEND_MARCH_STEPS`], and a continuation from the smallest ball at the seed.
    fn contact_seed(&self, side: usize, r: f64) -> Option<(f64, [f64; 4], Vec3)> {
        let def = self.definition;
        let BlendStart::Edge(seeds) = *def.start() else {
            return None;
        };
        let (lo, hi) = (def.t0(), def.t1());
        let mut smallest = [seeds[0].x, seeds[0].y, seeds[1].x, seeds[1].y];
        let mut largest = None;
        let mut at = lo;
        for _ in 0..BLEND_MARCH_STEPS {
            let edge = def.edge().derivatives(at, 2);
            let (point, across) = (edge.at(0), edge.at(1).normalized()?);
            let system = |x: &[f64; 4], scale: f64| {
                self.offsets(x, scale * r)
                    .map(|o| o.equations_at_contact(side, point, across))
            };
            (smallest, _) = self
                .newton(
                    smallest,
                    self.bounds(&smallest),
                    |x| system(x, FIRST_SCALE),
                    CORRECTOR_TARGET,
                )
                .ok()?;
            let mut reached = (smallest, FIRST_SCALE);
            let from_edge = |reached: &mut ([f64; 4], f64)| {
                self.grown(smallest, FIRST_SCALE, system, |x, scale| *reached = (*x, scale))
            };
            let grown = match largest.and_then(|(x, scale)| self.followed(x, scale, system)) {
                Some((x, scale)) => {
                    reached = (x, scale);
                    self.grown(x, scale, system, |x, scale| reached = (*x, scale))
                        .and_then(|_| from_edge(&mut reached))
                }
                None => from_edge(&mut reached),
            };
            if let Ok(x) = grown {
                return Some((at, x, across));
            }
            largest = Some(reached);
            let bend = larger_exact(
                1.0 / r,
                edge.curvature().map_or(0.0, |curvature| curvature.length()),
                "the curvatures of the ball and of the Edge, the larger of which turns faster",
            );
            at += MARCH_TARGET_ANGLE / bend / edge.at(1).length();
            if compare_parameters(at, hi) != Comparison::Less {
                return None;
            }
        }
        None
    }

    /// The ball of the unknowns `x` at the scale `scale` of the radius, the largest ball of a continuation at a place
    /// before, solved for the system `system` here: at that scale or, where Newton does not solve it there, at the
    /// scales below it by 2⁻ᴷ, 2 · 2⁻ᴷ, 4 · 2⁻ᴷ, … ([`FIRST_SCALE`]) above 2⁻ᴷ, each from `x`. The first solved, with
    /// its scale; empty where none is.
    ///
    /// # Cost
    /// At most K + 1 Newton solves ([`BLEND_MARCH_HALVINGS`]), one where the ball is solved at its scale.
    fn followed(
        &self,
        x: [f64; 4],
        scale: f64,
        system: impl Fn(&[f64; 4], f64) -> Option<([f64; 4], [[f64; 4]; 4])>,
    ) -> Option<([f64; 4], f64)> {
        let bounds = self.bounds(&x);
        let mut below = 0.0;
        loop {
            let at = scale - below;
            if compare_exact(
                at,
                FIRST_SCALE,
                "whole multiples of the first scale, exact, against it; at it the smallest ball is solved already",
            ) != Ordering::Greater
            {
                return None;
            }
            if let Ok((solved, _)) = self.newton(x, bounds, |x| system(x, at), CORRECTOR_TARGET) {
                return Some((solved, at));
            }
            below = larger_exact(
                2.0 * below,
                FIRST_SCALE,
                "a doubled multiple of the first scale against it, exact; from 0 the first scale",
            );
        }
    }

    /// The place of the Edge beside `point`: the foot of `point` on the Edge found from the place `near` of the station
    /// before ([`GeometricAlgorithmsCurve::foot_near`]), so that the places of a walk follow the branch of the Edge it
    /// is on, also where another stretch of the Edge comes nearer; without a station before, the nearest point of the
    /// Edge over the run ([`GeometricAlgorithmsCurve::project`]), since a contact need not lie beside the place where
    /// its ball was seeded: a ball beyond the axis of a rim touches the wall across the rim from there. On a closed run
    /// `near` may lie past the seam, and the place is moved by whole periods next to it, so that the places of a walk
    /// around the run go on past the seam.
    ///
    /// Where Newton does not converge the foot is the nearest point of the Edge over the range, which may lie on
    /// another stretch of it, and where it clamps it is an end. Such a place moves the place a walk reports, never its
    /// proof, which is the curvature at the contact, nor its end: a closed walk ends back at its seed, told by the
    /// contact points, and an open one only where the foot is an end and the contact lies beyond the normal plane of
    /// the Edge there ([`Self::beyond_centre`]).
    ///
    /// # Preconditions
    /// On an open run `near` lies in its range.
    ///
    /// # Cost
    /// Newton on the Edge from one start, the projection onto the Edge over the range where Newton fails or there is
    /// no station before.
    fn place_along(&self, point: Vec3, near: Option<f64>) -> f64 {
        let def = self.definition;
        let (lo, hi) = (def.t0(), def.t1());
        let Some(near) = near else {
            return def.edge().project(point, lo, hi).0;
        };
        if def.is_closed() {
            let start = representative_from(near, lo, hi - lo);
            unroll(def.edge().foot_near(point, lo, hi, start).t, near, hi - lo)
        } else {
            def.edge().foot_near(point, lo, hi, near).t
        }
    }

    /// The walk of the balls of radius `r` from the station `first` on, the seed, along the run of the length `length`,
    /// up to the first station at which the ball lies beyond a centre of curvature of either support, and as long as no
    /// ball on the run fits, on from there around the whole run. `clearance` is how far the nearest point of what the
    /// ball must not cross lies from a centre, no less than it is, and any length from the radius on where it lies no
    /// nearer than the contacts.
    ///
    /// At each station the walk follows the travel of the contact on the support whose offset the ball shrinks most
    /// ([`Self::contact_station`]). That contact stays regular where the ball reaches a centre of curvature of its
    /// support and the centre stands still; the contact on the other support stands still with the centre there, and a
    /// walk by its travel would step over the balls beyond that centre. So whichever support the ball outgrows, the
    /// walk follows the contact on it there, and the order of the supports does not matter wherever the parameters of
    /// both are regular along the walk. They are not across the pole of a sphere that keeps the frame it is given
    /// beside a support without a signed distance in closed form, also where the pole lies in the band
    /// ([`super::frames`]): a continuation whose bounds end short of the pole reaches a contact past it in the
    /// parameters, and the bounds about that contact start every Newton of the next step on the pole, where the system
    /// is empty, so that no step follows (open).
    ///
    /// The walk follows the least stretch of the offsets of both supports at the ball
    /// ([`pm_geometry::Principal::stretch`]), which falls to 0 where the ball reaches a centre of curvature and turns
    /// negative beyond it. It steps along the travel of the contact by r · [`MARCH_TARGET_ANGLE`], the way over which
    /// the ball turns by that angle about a centre that stands still, halving a step that does not follow and doubling
    /// the next one again. Where the stretch rises after it fell or stayed level, a least value lies within the last
    /// two steps, which the walk narrows down to 2⁻ᴷ of the first step ([`Self::least_between`],
    /// [`BLEND_MARCH_HALVINGS`]) before it goes on, also where the last step leaves the run. So between its stations it
    /// misses no stretch of the contact beyond a centre, however short: about its least value the stretch changes to
    /// the second order only. It judges the rise on the smaller stretch of the two supports, so that a least value of
    /// one between two stations is hidden where the stretch of the other lies lower at both, within what that least
    /// value rises over a step, about s″ h² / 8 for the step h: a thousandth or less on the rods, so that the other
    /// support would itself have to lie within a thousandth of a centre of curvature. At the first station beyond a
    /// centre it bisects back to the first contact beyond it ([`Self::first_beyond`]).
    ///
    /// A station belongs to the run where the place of the contact it follows lies in the range, however far the run
    /// turns: for a ball beyond a centre of curvature that is its contact on the support it crosses, which so crosses
    /// that support beside the run. On an open run that contact lies past the run where its foot on the Edge is an end
    /// of the run and it lies beyond the normal plane of the Edge there. Where the seed's contact lies past the run, as
    /// that of a ball beyond the axis of a rim lies across it, the walk goes on through balls beyond a centre that lie
    /// past the run. It has covered an open run where its contact leaves the run after it was on it, and any run where
    /// it comes back to the seed, crossing the plane across the travel of the contact there within its last step.
    /// Beside an end of an open run the contact it follows may change sides from one station to the next, and its
    /// place may leave the run and come back: the walk ends where it first leaves, and a ball beyond a centre beside
    /// the rest of the run stays unproved.
    ///
    /// That no ball fits is asked of every place of the run, not of the stations alone. Between two neighbouring
    /// stations no ball fits
    /// - where both lie beyond a centre, the stretch farther below 0 at both than it changes between them
    ///   ([`ContactStation::stays_beyond_to`]), or
    /// - where their balls cross deeper together than the way of the centre between them is long
    ///   ([`ContactStation::crosses_up_to`]). The ball of a station crosses as deep as the radius exceeds the clearance
    ///   about its centre, and from one place to another that depth changes by no more than the centre moves.
    ///
    /// Where neither tells it, the walk goes closer, down to the shortest step, below which it is not told. Both take
    /// the stretch, and with it the speed of the centre, to change over a step of less than a tenth of the radius by no
    /// more than it differs at its ends: a support whose curvature goes back and forth within one step would hide a
    /// place at which the ball fits.
    ///
    /// # Returns
    /// The place of the contact of the first station beyond a centre on the run, none where it meets no such station;
    /// and whether the ball fits somewhere on the run, `Untold` where the walk has not covered it and met no place where
    /// it fits. The walk ends before it has covered the run where it has found both a place beyond a centre and one
    /// where the ball fits, where no step follows, and where its attempts run out: [`BLEND_MARCH_STEPS`] for every
    /// [`BLEND_MARCH_STEPS`] steps of the longest length that `length` takes, so that a walk whose steps have to be
    /// much shorter over much of the run ends before it covers it.
    ///
    /// # Cost
    /// Those attempts, each a Newton solve of the system with the curvatures of both supports and a foot on the Edge
    /// ([`Self::contact_step`]); per least value of the stretch those of narrowing, and those of the bisection;
    /// `clearance` at the stations that do not lie well beyond a centre, up to the first ball that fits.
    fn beyond_centre(
        &self,
        first: ContactStation,
        length: f64,
        r: f64,
        clearance: &impl Fn(Vec3) -> f64,
    ) -> (Option<f64>, Room) {
        let def = self.definition;
        let (lo, hi) = (def.t0(), def.t1());
        // The ends of an open run, each with its point and the unit tangent of the Edge there, the normal of the plane
        // across the Edge there; an end without a tangent bounds nothing.
        let ends = [lo, hi].map(|at| (at, def.edge().eval(at), def.edge().derivative(at).normalized()));
        // The contact of the station past the end `(at, point, tangent)` on the side `outward` of its plane: its foot
        // is the end itself, which the foot returns exactly where it clamps there, and it lies beyond the plane.
        let past = |station: &ContactStation, (at, point, tangent): (f64, Vec3, Option<Vec3>), outward: Comparison| {
            compare_exact(
                station.places[station.side],
                at,
                "the foot as the projection returns it, which is the end itself where it clamps",
            ) == Ordering::Equal
                && tangent.is_some_and(|tangent| {
                    classify((station.point() - point).dot(tangent), LINEAR_RESOLUTION) == outward
                })
        };
        let on_run = |station: &ContactStation| {
            def.is_closed()
                || !(past(station, ends[0], Comparison::Less) || past(station, ends[1], Comparison::Greater))
        };
        // The place of a station beyond a centre on the run.
        let proved = |station: &ContactStation| on_run(station).then_some(station.places[station.side]);
        // Back at the seed: the last step crossed the plane across the travel of the contact that the walk followed
        // there, and the seed lies within it.
        let closes = |at: &ContactStation, next: &ContactStation| {
            let ahead = |station: &ContactStation| classify(first.way_to(station), LINEAR_RESOLUTION);
            let point = |station: &ContactStation| station.points[first.side];
            ahead(at) == Comparison::Less
                && ahead(next) != Comparison::Less
                && compare_with_tolerance(
                    point(next).dist(first.point()),
                    point(next).dist(point(at)),
                    LINEAR_RESOLUTION,
                ) != Comparison::Greater
        };
        // How deep the ball of a station crosses something, what it touches lying at the radius, and whether it fits
        // there with that depth.
        let depth = |station: &ContactStation| r - clearance(station.centre);
        let fits = |station: &ContactStation, depth: f64| {
            on_run(station)
                && station.beyond != Comparison::Less
                && classify(depth, LINEAR_RESOLUTION) != Comparison::Greater
        };
        // The place of the first station beyond a centre; whether the ball fits somewhere on the part of the run walked
        // so far; and the depth at the station `at` below, where it was asked. With a place where the ball fits, or
        // may fit, the walk has found what it seeks.
        let (mut crossing, mut room, mut deep) = if first.beyond == Comparison::Less {
            (proved(&first), Room::Nowhere, None)
        } else {
            let deep = depth(&first);
            let room = if fits(&first, deep) {
                Room::Somewhere
            } else {
                Room::Nowhere
            };
            (None, room, Some(deep))
        };
        let longest = MARCH_TARGET_ANGLE * r;
        let shortest = longest / f64::from(1u32 << BLEND_MARCH_HALVINGS);
        // As many attempts as a march has for every as many steps of the longest length as the run takes.
        let stretches = (length / (longest * BLEND_MARCH_STEPS as f64)).ceil() as usize;
        let attempts = BLEND_MARCH_STEPS * stretches.max(1);
        let resolution = stretch_resolution(r);
        // The station before `at` where the stretch did not rise from it to `at`, and whether the walk was on the run.
        let (mut fell, mut at, mut h, mut entered) = (None, first, longest, on_run(&first));
        let too_short = |h: f64| {
            compare_exact(
                h,
                shortest,
                "a step halved from the longest against the longest halved as often as allowed",
            ) == Ordering::Less
        };
        let mut covered = false;
        for _ in 0..attempts {
            if covered || (room != Room::Nowhere && crossing.is_some()) || too_short(h) {
                break;
            }
            let Some(next) = self.contact_step(&at, h, r) else {
                h /= 2.0;
                continue;
            };
            let inside = on_run(&next);
            let mut deep_next = None;
            if room != Room::Somewhere && (inside || on_run(&at)) && !at.stays_beyond_to(&next) {
                let depths = [*deep.get_or_insert_with(|| depth(&at)), depth(&next)];
                if fits(&next, depths[1]) {
                    room = Room::Somewhere;
                } else if room == Room::Nowhere && !at.crosses_up_to(&next, depths) {
                    // Closer stations may tell what these two do not.
                    if !too_short(h / 2.0) {
                        h /= 2.0;
                        continue;
                    }
                    room = Room::Untold;
                }
                deep_next = Some(depths[1]);
            }
            h = smaller_exact(
                2.0 * h,
                longest,
                "a doubled step against the longest; a tie takes the longest",
            );
            if next.beyond == Comparison::Less {
                // Into balls beyond a centre, from the first of them on; through them where they lie past the run.
                let beyond = match at.beyond {
                    Comparison::Less => None,
                    Comparison::Within | Comparison::Greater => Some(self.first_beyond(&at, next, r)),
                };
                crossing = crossing.or_else(|| beyond.iter().chain([&next]).find_map(proved));
                fell = None;
            } else {
                // Falling, or level at the resolution, where no least value can be told apart.
                let rose = compare_with_tolerance(next.stretch, at.stretch, resolution) == Comparison::Greater;
                if rose
                    && let Some(before) = fell.take()
                    && crossing.is_none()
                {
                    crossing = self
                        .least_between([before, at, next], shortest, r)
                        .and_then(|beyond| proved(&beyond));
                }
                if !rose {
                    fell = Some(at);
                }
            }
            covered = (entered && !inside) || closes(&at, &next);
            entered |= inside;
            (at, deep) = (next, deep_next);
        }
        if room == Room::Nowhere && !covered {
            room = Room::Untold;
        }
        (crossing, room)
    }

    /// The first station beyond a centre of curvature of either support that narrowing the least stretch between the
    /// stations `bracket` of a walk finds, for the ball of radius `r`: the stretch at the middle one lies below that at
    /// the outer ones. Each step halves the longer of the two parts of the bracket, stepping from its first station by
    /// half the way across the travel of its contact to the next ([`Self::contact_step`]), and keeps the part with the
    /// lower stretch in its middle, until both parts are within `shortest` or a step does not follow.
    ///
    /// # Returns
    /// That station, bisected back to the first contact beyond the centre ([`Self::first_beyond`]); empty where the
    /// least value is resolved short of every centre, and where a step does not follow.
    ///
    /// # Cost
    /// At most [`BLEND_MARCH_STEPS`] steps, about the logarithm of the bracket over `shortest` in base 4/3; those of
    /// the bisection.
    fn least_between(
        &self,
        [mut low, mut middle, mut high]: [ContactStation; 3],
        shortest: f64,
        r: f64,
    ) -> Option<ContactStation> {
        let resolution = stretch_resolution(r);
        let resolved = |from: &ContactStation, to: &ContactStation| {
            compare_with_tolerance(from.way_to(to), shortest, LINEAR_RESOLUTION) != Comparison::Greater
        };
        for _ in 0..BLEND_MARCH_STEPS {
            if resolved(&low, &middle) && resolved(&middle, &high) {
                return None;
            }
            let lower = compare_exact(
                low.way_to(&middle),
                middle.way_to(&high),
                "the lengths of the two parts of one bracket; a tie halves the part ahead",
            ) == Ordering::Greater;
            let (from, to) = if lower { (low, middle) } else { (middle, high) };
            let station = self.contact_step(&from, from.way_to(&to) / 2.0, r)?;
            if station.beyond == Comparison::Less {
                return Some(self.first_beyond(&from, station, r));
            }
            let below = compare_with_tolerance(station.stretch, middle.stretch, resolution) == Comparison::Less;
            (low, middle, high) = match (lower, below) {
                (true, true) => (low, station, middle),
                (true, false) => (station, middle, high),
                (false, true) => (middle, station, high),
                (false, false) => (low, middle, station),
            };
        }
        None
    }

    /// The first station between the station `at`, short of every centre of curvature of both supports, and the
    /// station `beyond`, beyond one, at which the ball of radius `r` lies beyond one: bisected in the plane across the
    /// travel of the contact that the walk follows at `at` down to the linear resolution; `beyond` itself where a step
    /// of the bisection does not follow.
    ///
    /// # Cost
    /// About log₂ of the way between the stations over the linear resolution Newton solves with the curvatures of
    /// both supports and a foot on the Edge each.
    fn first_beyond(&self, at: &ContactStation, beyond: ContactStation, r: f64) -> ContactStation {
        let (mut short, mut far, mut first) = (0.0, at.way_to(&beyond), beyond);
        for _ in 0..BLEND_MARCH_STEPS {
            if classify(far - short, LINEAR_RESOLUTION) != Comparison::Greater {
                break;
            }
            let middle = (short + far) / 2.0;
            let Some(station) = self.contact_step(at, middle, r) else {
                break;
            };
            match station.beyond {
                Comparison::Less => (far, first) = (middle, station),
                Comparison::Within | Comparison::Greater => short = middle,
            }
        }
        first
    }

    /// The station of a walk at the unknowns `x` of a ball of radius `r`, reached with the contact on the support
    /// `held` in the plane across `along` ([`ContactStation`]). With that contact held in the plane, the system gives
    /// the motion of the unknowns per unit of its travel across the plane, oriented to the side of `along`, and so the
    /// motions of both contacts. From here the walk follows the contact on the support whose offset the ball shrinks
    /// more, the one with the smaller stretch ([`Self::outgrowth`]); that on `held` where both are the same at the
    /// resolution of the stretch, and where the other contact does not move. The place of each contact is found from
    /// its place `near` at the station before, the nearest over the run where there is none ([`Self::place_along`]).
    /// Empty on a support by a curve, at a pole, where the Jacobian is singular or where neither contact moves.
    ///
    /// # Cost
    /// The derivatives of both supports up to the second order, twice, a solve of four unknowns, two feet on the Edge
    /// ([`Self::place_along`]).
    fn contact_station(
        &self,
        x: [f64; 4],
        held: usize,
        along: Vec3,
        near: [Option<f64>; 2],
        r: f64,
    ) -> Option<ContactStation> {
        let o = self.offsets(&x, r)?;
        let contacts = [o.a, o.b];
        let (_, jacobian) = o.equations_at_contact(held, contacts[held].point, along);
        let dx = solve_small(jacobian, [0.0, 0.0, 0.0, 1.0])?;
        let travel = [0, 1].map(|side| contacts[side].su * dx[2 * side] + contacts[side].sv * dx[2 * side + 1]);
        let ([left, right], beyond) = self.outgrowth(&o, &x, r)?;
        let shrinks_most = match compare_with_tolerance(left, right, stretch_resolution(r)) {
            Comparison::Less => 0,
            Comparison::Greater => 1,
            Comparison::Within => held,
        };
        let followed = |side: usize| {
            travel[side]
                .normalized()
                .map(|along| (side, along, travel[side].length()))
        };
        let (side, along, length) = followed(shrinks_most).or_else(|| followed(held))?;
        Some(ContactStation {
            x,
            points: [o.a.point, o.b.point],
            centre: (o.centres[0] + o.centres[1]) * 0.5,
            travel,
            drift: o.columns[0] * dx[0] + o.columns[1] * dx[1],
            side,
            along,
            rate: dx.map(|d| d / length),
            places: [0, 1].map(|side| self.place_along(contacts[side].point, near[side])),
            stretch: smaller_exact(
                left,
                right,
                "the stretches of both supports at one ball, the smaller of which counts",
            ),
            beyond,
        })
    }

    /// The stretches of the offsets of the left and the right support by the ball of radius `r` at the unknowns `x`,
    /// whose offsets are `o` ([`pm_geometry::Principal::stretch`]), and the side of the centres of curvature of both on
    /// which the ball lies ([`pm_geometry::Principal::side_of_centre`]): beyond a centre of either support, at one
    /// within the linear resolution, or short of all of them. Empty on a support by a curve and at a pole.
    ///
    /// # Cost
    /// The derivatives of both supports up to the second order.
    fn outgrowth(&self, o: &Offsets, x: &[f64; 4], r: f64) -> Option<([f64; 2], Comparison)> {
        let of = |side: usize| {
            let BlendSupport::Surface(surface, _) = self.definition.support_at(side) else {
                return None;
            };
            let at = surface.derivatives(x[2 * side], x[2 * side + 1], 2);
            let (normal, forms) = (at.normal()?, at.fundamental_forms()?);
            // The centre along the normal of the forms, S_u × S_v, against which the normal of the surface may point.
            let distance = ([o.a, o.b][side].normal * (self.sigma(side) * r)).dot(normal);
            let principal = forms.principal();
            Some((principal.stretch(distance), principal.side_of_centre(distance)))
        };
        let ((left, left_side), (right, right_side)) = (of(0)?, of(1)?);
        let side = match (left_side, right_side) {
            (Comparison::Less, _) | (_, Comparison::Less) => Comparison::Less,
            (Comparison::Within, _) | (_, Comparison::Within) => Comparison::Within,
            (Comparison::Greater, Comparison::Greater) => Comparison::Greater,
        };
        Some(([left, right], side))
    }

    /// The station of a walk the way `h` ahead of `at` across the travel of the contact it follows there, for the ball
    /// of radius `r`: that contact point in the plane across its travel at `at` that far ahead, solved from the
    /// predictor of first order. Empty where Newton fails or the step does not follow: where the direction of travel
    /// of that contact turns, or Newton moves it, further than a step of a march may ([`MARCH_MAX_ANGLE`]).
    ///
    /// # Cost
    /// A Newton solve of the system and the station there ([`Self::contact_station`]).
    fn contact_step(&self, at: &ContactStation, h: f64, r: f64) -> Option<ContactStation> {
        let point = at.point() + at.along * h;
        let predicted = std::array::from_fn(|i| at.x[i] + at.rate[i] * h);
        Trace::count(Counter::BlendSections, 1);
        let (x, start) = self
            .newton(
                predicted,
                self.bounds(&predicted),
                |x: &[f64; 4]| {
                    self.offsets(x, r)
                        .map(|o| o.equations_at_contact(at.side, point, at.along))
                },
                CORRECTOR_TARGET,
            )
            .ok()?;
        let next = self.contact_station(self.on_sheet(x, start), at.side, at.along, at.places.map(Some), r)?;
        let follows =
            |way: f64| compare_with_tolerance(way, MARCH_MAX_ANGLE, ANGULAR_RESOLUTION) != Comparison::Greater;
        let turned = next.travel[at.side]
            .normalized()
            .map(|along| (along - at.along).length());
        (turned.is_some_and(follows) && follows(next.points[at.side].dist(point) / h)).then_some(next)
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
            "the blend has an interior start and supports a spine"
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
    /// ([`BLEND_MARCH_HALVINGS`]), or the attempt budget runs out or the spine leaves the model space before reaching
    /// that end: along a straight spine that misses it the steps double at every node.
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
            if !Box3::model_space().contains(next.centre) {
                return Err(stopped(failure, attempted, false));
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
    use crate::GeometricAlgorithmsSurface;
    use pm_geometry::test_support::blend_fixtures::{circular, inclined_cylinder, seeds};
    use pm_geometry::{
        BlendBuild, BlendSection, Circle, Ellipse, Frame, Law, NormalSide, Plane, Sphere, Surface, SweepMotion,
        SweepSurface, Twist, centripetal_nodes,
    };
    use pm_numerics::{Box2, FIT_ACCURACY, acos, asin, cbrt, part_bounds, sin_cos, sqrt};
    use std::f64::consts::{FRAC_PI_2, FRAC_PI_3, FRAC_PI_4, FRAC_PI_6, PI, TAU};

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

    /// The radius of the rods of the tests, in mm.
    const ROD: f64 = 7.5;

    /// The wall, the plane of the end and the rim of a rod: the circle of radius [`ROD`] about the origin in z = 0,
    /// carried rigidly along the cubic through `path`, points (x, z) of the plane y = 0. `start` is its derivative at
    /// the first point, a natural end where none is given. A path that does not leave the circle at a right angle
    /// keeps it oblique all along, so that the section across the path is an ellipse.
    fn rod(path: [(f64, f64); 3], start: Option<(f64, f64)>) -> (Surface, Surface, Curve) {
        swept(|frame| Curve::Circle(Circle::new(frame, ROD)), path, start)
    }

    /// The wall swept by the profile `profile` in the plane z = 0, about the origin, along the spline with natural
    /// ends through the points `path` (x, z) in the plane y = 0, the start tangent along `start` where given, the
    /// plane at its end and the rim there: the profile placed by the motion at the end. `profile` makes the profile in
    /// a frame.
    fn swept(
        profile: impl Fn(Frame) -> Curve,
        path: [(f64, f64); 3],
        start: Option<(f64, f64)>,
    ) -> (Surface, Surface, Curve) {
        let in_space = |(x, z): (f64, f64)| Vec3::new(x, 0.0, z);
        let points = path.map(in_space);
        let ends = CubicEnds::Open([start.map(in_space), None]);
        let spine = NurbsCurve::interpolating(&centripetal_nodes(&points), &points, ends).expect("distinct points");
        let motion =
            SweepMotion::minimizing(Curve::Nurbs(Arc::new(spine)), (0.0, 1.0), 0.0, Twist::Rate(0.0)).expect("no cusp");
        let end = motion.transform(1.0);
        let at_start = profile(Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("perpendicular axes"));
        let frame = Frame::new(
            end.apply_point(Vec3::ZERO),
            end.apply_direction(Vec3::Z),
            end.apply_direction(Vec3::X),
        )
        .expect("a rigid motion keeps the axes perpendicular");
        (
            Surface::Sweep(Arc::new(SweepSurface::along(at_start, motion))),
            Surface::Plane(Plane::new(frame)),
            profile(frame),
        )
    }

    /// The parameters of the point of the rim of a rod at the angle `angle` on its wall and on the plane of its end.
    fn rim_seeds(angle: f64) -> [Vec2; 2] {
        let (sin, cos) = sin_cos(angle);
        [Vec2::new(angle.rem_euclid(TAU), 1.0), Vec2::new(ROD * cos, ROD * sin)]
    }

    /// The supports of a round of the rim of the swept wall `parts`, with the ball inside the wall and under its end,
    /// and its cross section of radius `r`.
    fn rim_round((wall, plane, _): &(Surface, Surface, Curve), r: f64) -> ([BlendSupport; 2], Arc<BlendSection>) {
        (
            [
                BlendSupport::Surface(wall.clone(), NormalSide::Negative),
                BlendSupport::Surface(plane.clone(), NormalSide::Negative),
            ],
            circular(Law::Constant(r)),
        )
    }

    /// The round of radius `r` along the whole rim of the rod `parts`.
    fn end_round(parts: &(Surface, Surface, Curve), r: f64) -> Result<BlendSurface, BlendSurfaceError> {
        let ([left, right], section) = rim_round(parts, r);
        let start = BlendStart::Edge(rim_seeds(0.0));
        let definition = BlendDefinition::new(left, right, section, parts.2.clone(), (0.0, TAU), start)?;
        super::super::defined(definition, None)
    }

    /// The place where the supports of the round of radius `r` along the rim of the rod `parts` over `range` of its
    /// angle prove that it has no cross section ([`BlendSurface::ball_along`]).
    fn proved_over(parts: &(Surface, Surface, Curve), r: f64, range: (f64, f64)) -> Option<f64> {
        proved_in_order(parts, r, range, WALL_FIRST)
    }

    /// As [`proved_over`], with the wall and the plane as the supports in the order `order` of their indices in
    /// [`rim_round`].
    fn proved_in_order(parts: &(Surface, Surface, Curve), r: f64, range: (f64, f64), order: [usize; 2]) -> Option<f64> {
        ball_from(parts, r, range, order, rim_seeds(range.0)).crosses_at
    }

    /// What is told of the ball of the round of radius `r` along the rim of the rod `parts` over `range` of its angle,
    /// with the supports in the order `order` as for [`proved_in_order`] and from the parameters `seeds` of the start of
    /// `range` on the wall and the end.
    fn ball_from(
        parts: &(Surface, Surface, Curve),
        r: f64,
        range: (f64, f64),
        order: [usize; 2],
        seeds: [Vec2; 2],
    ) -> BallAlong {
        let (supports, _) = rim_round(parts, r);
        BlendSurface::ball_along(
            order.map(|i| supports[i].clone()),
            r,
            parts.2.clone(),
            range,
            order.map(|i| seeds[i]),
            |centre| clearance_of_the_wall(parts, centre),
        )
    }

    /// How far the nearest point of the whole wall of the swept `parts` lies from `centre`.
    fn clearance_of_the_wall((wall, _, _): &(Surface, Surface, Curve), centre: Vec3) -> f64 {
        wall.project(centre, Box2::new(Vec2::ZERO, Vec2::new(TAU, 1.0))).1
    }

    /// The orders of the supports of a round of a rim: the wall as the left one, and the plane as the left one.
    const WALL_FIRST: [usize; 2] = [0, 1];
    const PLANE_FIRST: [usize; 2] = [1, 0];

    /// The section of an oblique rod is an ellipse with the half axes R and R · cos α, whose least radius of curvature
    /// is R · cos² α. A larger ball crosses the wall where it bends most, across the plane of the path. Along a line
    /// with tan α = 1/4 the limit is 16/17 of the radius of the rod, 7.058824. Every radius above it by more than the
    /// linear resolution is proved too large, however narrow the stretch of the contact beyond the centre is, also
    /// where that stretch is shorter than a step of the walk, as for the radii from 7.05888 to 7.0591. Their round is
    /// not built. A ball that bends more than the wall everywhere is never proved too large, and its round is built.
    #[test]
    fn every_ball_that_bends_less_than_the_wall_of_an_oblique_rod_is_proved_too_large_for_it() {
        let parts = rod([(0.0, 0.0), (5.0, 20.0), (10.0, 40.0)], None);
        let limit = ROD * 16.0 / 17.0;
        let just_above = [
            limit + 2.0 * LINEAR_RESOLUTION,
            7.05888,
            7.0589,
            7.0590,
            7.05902,
            7.0591,
        ];
        let radii = just_above
            .into_iter()
            .chain([1e-3, 1e-2, 0.1].map(|d| limit + d))
            .chain([ROD * 4.0 / sqrt(17.0) + 0.01, ROD, 10.0]);
        for r in radii {
            assert!(
                proved_over(&parts, r, (0.0, TAU)).is_some(),
                "r = {r}: a limit of the wall"
            );
            let Err(BlendSurfaceError::NoSection(stop)) = end_round(&parts, r) else {
                panic!("no ball of {r} fits a wall that bends with {limit}")
            };
            assert!(
                stop.rejection.is_some(),
                "r = {r}: the construction keeps its rejection, {stop:?}"
            );
        }
        let r = limit - 0.5;
        assert_eq!(proved_over(&parts, r, (0.0, TAU)), None);
        end_round(&parts, r).expect("a ball that bends more than the wall everywhere rolls around it");
    }

    /// Along the line with tan α = 1/4 the wall is a cylinder whose section is the ellipse of the half axes R across
    /// the plane of the path and b = R cos α in it: at the angle t of the rim its radius of curvature is
    /// R (cos² α sin² t + cos² t)^{3/2} / cos α. The first place of the walk from t = 0 at which the ball of radius r
    /// lies beyond that centre by the linear resolution is the t below π/2 with that radius r minus the resolution.
    /// The ball touches the wall there on the line of the cylinder through the rim at t, at the depth s below the rim
    /// at which it touches the plane of the end too, and the limit is the place of the rim beside that contact.
    #[test]
    fn the_limit_of_an_oblique_rod_lies_beside_the_first_contact_beyond_the_centre_of_curvature_of_its_wall() {
        let parts = rod([(0.0, 0.0), (5.0, 20.0), (10.0, 40.0)], None);
        let r = ROD * 16.0 / 17.0 + 0.01;
        let (sa, ca) = (1.0 / sqrt(17.0), 4.0 / sqrt(17.0));
        let cube_root = cbrt((r - LINEAR_RESOLUTION) * ca / ROD);
        let t = acos(sqrt((cube_root * cube_root - ca * ca) / (sa * sa)));
        let (sin_t, cos_t) = sin_cos(t);
        // The outward normal of the wall is (cos α cos t, cos α sin t, −sin α cos t) over its length; the centre lies
        // r inside it and r below the plane of the end, the contact s back along the axis (sin α, 0, cos α).
        let normal = Vec3::new(ca * cos_t, ca * sin_t, -sa * cos_t);
        let depth = r * (1.0 - normal.z / normal.length()) / ca;
        let expected = atan2(ROD * sin_t, ROD * cos_t - depth * sa);
        let place = proved_over(&parts, r, (0.0, TAU)).expect("a limit of the wall");
        // The bisection ends within the linear resolution of travel beyond the first contact.
        assert!(
            (place - expected).abs() <= 2.0 * LINEAR_RESOLUTION / ROD,
            "{place} against {expected} at the angle {t} of the wall"
        );
    }

    /// The oblique rods along the line with tan α = 1/4, where the least radius of curvature of the wall is 16/17 R,
    /// and along the line with tan α = 1, where it is R/2, each with that limit.
    fn oblique_rods() -> [([(f64, f64); 3], f64); 2] {
        [
            ([(0.0, 0.0), (5.0, 20.0), (10.0, 40.0)], ROD * 16.0 / 17.0),
            ([(0.0, 0.0), (20.0, 20.0), (40.0, 40.0)], ROD / 2.0),
        ]
    }

    /// The radii above the limit `limit` of an oblique rod that a proof has to find: just above it, where the ball
    /// crosses the wall along a short stretch only, the radius of the rod and four times that, where every ball does.
    fn above(limit: f64) -> [f64; 3] {
        [limit + 1e-4, ROD, 4.0 * ROD]
    }

    /// Whether a ball is proved too large for the wall of an oblique rod depends neither on where its rim starts nor on
    /// which support is the left one: from 12 starts around the rim, with the wall or the plane as the left support,
    /// the whole rim proves every radius tried above the limit, and none below it.
    #[test]
    fn whether_a_ball_is_proved_too_large_for_an_oblique_rod_depends_neither_on_its_seam_nor_the_order_of_its_supports()
    {
        const STARTS: usize = 12;
        for (path, limit) in oblique_rods() {
            let parts = rod(path, None);
            for k in 0..STARTS {
                let start = TAU * k as f64 / STARTS as f64;
                let whole = (start, start + TAU);
                for order in [WALL_FIRST, PLANE_FIRST] {
                    for r in above(limit) {
                        let place = proved_in_order(&parts, r, whole, order);
                        assert!(place.is_some(), "{path:?}, {order:?}, r = {r} over {whole:?}");
                    }
                    assert_eq!(
                        proved_in_order(&parts, limit - 0.5, whole, order),
                        None,
                        "{path:?}, {order:?}"
                    );
                }
            }
        }
    }

    /// A rim along which no ball fits is told from one along which it fits at some places. The section of an oblique rod
    /// is an ellipse with the half axes R and b = R · cos α, whose least radius of curvature is R · cos² α. Up to b a
    /// larger ball still fits in the middle of the flat sides, away from the tips, and above b it crosses the opposite
    /// side from everywhere, also where its contacts lie short of every centre of curvature. Just below b it fits only
    /// along a stretch in the middle of each side, much shorter than a step of the walk: from the place at the angle t
    /// of the ellipse the axis lies b · √(1 − sin² α cos² t) away along the normal, which is the largest ball that fits
    /// there. Beside that stretch the ball crosses the wall by less than the walk can tell, so it may stay untold that
    /// the ball fits there; that it fits nowhere is never said. Neither the order of the supports nor the start of the
    /// rim matters.
    #[test]
    fn a_ball_that_fits_a_wall_nowhere_is_told_from_one_that_fits_at_some_places() {
        const STARTS: usize = 5;
        // Half the length of the stretch over R, a tenth of a step of the walk.
        const STRETCH: f64 = 0.01;
        for (path, least) in oblique_rods() {
            let parts = rod(path, None);
            // b² = R · R cos² α, and sin² α = 1 − b² / R².
            let narrow = sqrt(ROD * least);
            let on_a_stretch = narrow * sqrt(1.0 - (1.0 - least / ROD) * STRETCH * STRETCH);
            for start in (0..STARTS).map(|k| TAU * k as f64 / STARTS as f64) {
                let whole = (start, start + TAU);
                for order in [WALL_FIRST, PLANE_FIRST] {
                    for (r, crosses, room) in [
                        (least - 0.5, false, &[Room::Somewhere][..]),
                        (least + 0.01, true, &[Room::Somewhere]),
                        ((least + narrow) / 2.0, true, &[Room::Somewhere]),
                        (on_a_stretch, true, &[Room::Somewhere, Room::Untold]),
                        (narrow + 0.01, true, &[Room::Nowhere]),
                        (ROD * ROD / narrow + 0.01, true, &[Room::Nowhere]),
                        (2.0 * ROD, true, &[Room::Nowhere]),
                    ] {
                        let ball = ball_from(&parts, r, whole, order, rim_seeds(start));
                        assert!(
                            ball.crosses_at.is_some() == crosses && room.contains(&ball.room),
                            "{path:?}, {order:?}, r = {r} from {start}: {ball:?}"
                        );
                    }
                }
            }
        }
    }

    /// The radius of the domes of the tests, in mm: a sphere through the rim of a rod, its centre on the axis of the rim.
    const DOME: f64 = 9.0;

    /// The straight rod with tan α = 1/20 with a dome of radius [`DOME`] in place of the plane of its end. Where
    /// `revolved`, the pole of the frame of the sphere lies on the axis of the rim, as a revolved dome has it;
    /// otherwise the axis of that frame lies across the rod.
    fn domed(revolved: bool) -> (Surface, Surface, Curve) {
        let (wall, end, rim) = rod([(0.0, 0.0), (1.0, 20.0), (2.0, 40.0)], None);
        let Surface::Plane(plane) = &end else {
            unreachable!("the end of a rod is a plane")
        };
        let frame = *plane.frame();
        let centre = frame.origin() - frame.z() * sqrt(DOME * DOME - ROD * ROD);
        let (axis, x) = if revolved {
            (frame.z(), frame.x())
        } else {
            (frame.x(), frame.y())
        };
        let sphere = Sphere::new(Frame::new(centre, axis, x).expect("perpendicular axes"), DOME);
        (wall, Surface::Sphere(sphere), rim)
    }

    /// The parameters of the point of the rim of the domed rod `parts` at the angle `angle` on its wall and its dome.
    fn dome_seeds(parts: &(Surface, Surface, Curve), angle: f64) -> [Vec2; 2] {
        let Surface::Sphere(sphere) = &parts.1 else {
            unreachable!("the end of a domed rod is a sphere")
        };
        let frame = sphere.frame();
        let point = parts.2.eval(angle) - frame.origin();
        let [x, y, z] = [frame.x(), frame.y(), frame.z()].map(|axis| point.dot(axis));
        [
            rim_seeds(angle)[0],
            Vec2::new(atan2(y, x).rem_euclid(TAU), atan2(z, sqrt(x * x + y * y))),
        ]
    }

    /// Under a dome the order of the supports and the start of the walk matter where the pole of the dome lies in the
    /// band (open). Beside the swept wall, which has no signed distance in closed form, the sphere keeps the frame it
    /// is given. A ball just above the limit touches a revolved dome near its pole, and a continuation of the seed
    /// whose bounds end short of the pole reaches its contact past the pole in the parameters. The bounds about that
    /// contact start every step of the walk on the pole, where the system is empty. So from the start at 0 with the
    /// wall as the left support the whole rim proves nothing, while from π/2 it proves. With the axis of the sphere
    /// turned across the rod, the whole rim proves from every start in both orders.
    #[test]
    fn whether_a_ball_under_a_dome_is_proved_too_large_depends_on_its_start_where_the_pole_of_the_dome_lies_in_the_band()
     {
        const STARTS: usize = 8;
        let r = ROD / (1.0 + 1.0 / 400.0) + 1e-3;
        let proved = |parts: &(Surface, Surface, Curve), start: f64, order: [usize; 2]| {
            let whole = (start, start + TAU);
            ball_from(parts, r, whole, order, dome_seeds(parts, start))
                .crosses_at
                .is_some()
        };
        let turned = domed(false);
        for k in 0..STARTS {
            let start = TAU * k as f64 / STARTS as f64;
            for order in [WALL_FIRST, PLANE_FIRST] {
                assert!(proved(&turned, start, order), "turned dome from {start}, {order:?}");
            }
        }
        let revolved = domed(true);
        assert!(proved(&revolved, FRAC_PI_2, WALL_FIRST));
        assert!(
            !proved(&revolved, 0.0, WALL_FIRST),
            "open: a contact past the pole of a sphere in the band beside a swept wall"
        );
    }

    /// Whether a ball is proved too large for the wall of an oblique rod does not depend on how its rim is divided:
    /// divided in two at 0.5, 1, 2, 2.6, π, 3.5, 4, 4π/3, 3π/2 and 5π/3 from its start, into arcs of up to 300°
    /// whose normal planes at the ends cut off part of the arc and its own start, at least one of the two parts proves
    /// every radius tried above the limit, with the wall or the plane as the left support; below the limit no part
    /// proves anything. The starts, at angles from the plane of the path, include those at which the arcs of 300°,
    /// 270° and 240° lie symmetric about that plane, with their Vertices at ±30°, ±45° and ±60°.
    #[test]
    fn whether_a_ball_is_proved_too_large_for_an_oblique_rod_does_not_depend_on_how_its_rim_is_divided() {
        let divisions = [
            0.5,
            1.0,
            2.0,
            2.6,
            PI,
            3.5,
            4.0,
            4.0 * FRAC_PI_3,
            3.0 * FRAC_PI_2,
            5.0 * FRAC_PI_3,
        ];
        for (path, limit) in oblique_rods() {
            let parts = rod(path, None);
            for start in [0.0, FRAC_PI_6, FRAC_PI_4, FRAC_PI_3, 5.0 * FRAC_PI_6, 11.0 * FRAC_PI_6] {
                let divided = |at: f64| [(start, start + at), (start + at, start + TAU)];
                for order in [WALL_FIRST, PLANE_FIRST] {
                    let proved = |r: f64, range: (f64, f64)| proved_in_order(&parts, r, range, order);
                    for (r, at) in above(limit).into_iter().flat_map(|r| divisions.map(|at| (r, at))) {
                        assert!(
                            divided(at).iter().any(|&part| proved(r, part).is_some()),
                            "{path:?}, {order:?}, r = {r} from {start}, divided at {at}"
                        );
                    }
                    for part in divisions.into_iter().flat_map(divided) {
                        assert_eq!(proved(limit - 0.5, part), None, "{path:?}, {order:?} over {part:?}");
                    }
                }
            }
        }
    }

    /// A ball many times the radius of a rod is proved too large from every start of its rim, with the wall or the
    /// plane as the left support. Its contacts on the wall lie far along it, across the rim from a window of its normal
    /// planes only, about 3/72 of a turn for the ball of 90 on the rod with tan α = 1, which the places tried for its
    /// seed find a step of a march apart. Where the contact moves far on a step that doubles the radius, as for the
    /// ball of 240 on the reported rod from 30 to 60 near the start π/8, Newton does not solve the step, and a halved
    /// one is solved.
    #[test]
    fn a_ball_many_times_the_radius_of_a_rod_is_proved_too_large_for_it_from_every_start_of_its_rim() {
        const STARTS: usize = 12;
        for (path, radii) in [
            (
                [(0.0, 0.0), (2.0, 20.0), (12.0, 40.0)],
                &[30.0 * ROD, 32.0 * ROD, 40.0 * ROD][..],
            ),
            ([(0.0, 0.0), (20.0, 20.0), (40.0, 40.0)], &[90.0, 300.0]),
            ([(0.0, 0.0), (10.0, 20.0), (20.0, 40.0)], &[187.5]),
            ([(0.0, 0.0), (5.0, 20.0), (10.0, 40.0)], &[212.0]),
            ([(0.0, 0.0), (0.0, 20.0), (20.0, 30.0)], &[120.0]),
            ([(0.0, 0.0), (0.0, 20.0), (-20.0, 30.0)], &[120.0]),
        ] {
            let parts = rod(path, None);
            for (r, k) in radii.iter().flat_map(|&r| (0..STARTS).map(move |k| (r, k))) {
                let start = TAU * k as f64 / STARTS as f64;
                for order in [WALL_FIRST, PLANE_FIRST] {
                    let ball = ball_from(&parts, r, (start, start + TAU), order, rim_seeds(start));
                    assert!(ball.crosses_at.is_some(), "{path:?}, {order:?}, r = {r} from {start}");
                    // Where the balls form an arc within the domain of the wall, not a ring, the walk ends before it is
                    // around.
                    assert_ne!(ball.room, Room::Somewhere, "{path:?}, {order:?}, r = {r} from {start}");
                }
            }
        }
    }

    /// The rim of a straight wall whose section is the ellipse of the half axes [`LONG`] and [`SHORT`], under the plane
    /// of its end: its least radius of curvature, [`SHORT`]² / [`LONG`] = 0.1, lies at the tips, the angles 0 and π.
    fn elliptic_rim() -> (Surface, Surface, Curve) {
        swept(
            |frame| Curve::Ellipse(Ellipse::new(frame, LONG, SHORT)),
            [(0.0, 0.0), (0.0, 20.0), (0.0, 40.0)],
            None,
        )
    }

    /// The half axes of the section of the wall of [`elliptic_rim`].
    const LONG: f64 = 40.0;
    const SHORT: f64 = 2.0;

    /// What is told of the ball of the round of radius `r` along the rim of the elliptic wall over `range` of its angle.
    fn ball_on_ellipse(parts: &(Surface, Surface, Curve), r: f64, range: (f64, f64)) -> BallAlong {
        let (supports, _) = rim_round(parts, r);
        let (sin, cos) = sin_cos(range.0);
        let seeds = [
            Vec2::new(range.0.rem_euclid(TAU), 1.0),
            Vec2::new(LONG * cos, SHORT * sin),
        ];
        BlendSurface::ball_along(supports, r, parts.2.clone(), range, seeds, |centre| {
            clearance_of_the_wall(parts, centre)
        })
    }

    /// On the rim of an elliptic wall the walk goes once around from any start, also where the tips lie hundreds of
    /// radii of the ball away: from the flat side, about 134 radii of 0.3 from a tip, as from near a tip. And it proves
    /// the first place after the start: the wall of the section (a cos t, b sin t) has the radius of curvature
    /// (a² sin² t + b² cos² t)^{3/2} / (a b), and the ball of radius 1 lies beyond it by the linear resolution from
    /// the angle π − w on, and from 2π − w, with sin² w = (((r − ε) a b)^{2/3} − b²) / (a² − b²). The contact lies
    /// on the line of the wall below the rim at that angle, so that is the place.
    #[test]
    fn the_walk_goes_around_a_long_rim_from_any_start_and_proves_the_first_place_after_it() {
        let parts = elliptic_rim();
        for start in [FRAC_PI_2, 2.0, 3.5, 5.0] {
            assert!(
                ball_on_ellipse(&parts, 0.3, (start, start + TAU)).crosses_at.is_some(),
                "from {start}"
            );
        }
        let r = 1.0;
        let root = cbrt((r - LINEAR_RESOLUTION) * LONG * SHORT);
        let reach = root * root;
        let w = asin(sqrt((reach - SHORT * SHORT) / (LONG * LONG - SHORT * SHORT)));
        for (start, expected) in [(FRAC_PI_2, PI - w), (2.0, PI - w), (3.5, TAU - w), (5.0, TAU - w)] {
            let ball = ball_on_ellipse(&parts, r, (start, start + TAU));
            assert_eq!(
                ball.room,
                Room::Somewhere,
                "from {start}: the ball fits along the flat sides"
            );
            let place = ball.crosses_at.expect("a limit of the wall");
            // The bisection ends within the linear resolution of travel, which is at least b per unit of the angle.
            assert!(
                (place - expected).abs() <= 2.0 * LINEAR_RESOLUTION / SHORT,
                "from {start}: {place} against {expected}"
            );
        }
    }

    /// With its own radius the ball of a rod whose path leaves the profile at a right angle touches the wall along a
    /// whole circle. It just fits, so nothing may call it too large, although its round is not built.
    #[test]
    fn a_ball_that_stands_still_in_a_rod_is_not_called_too_large() {
        for (path, start) in [
            ([(0.0, 0.0), (0.0, 20.0), (0.0, 40.0)], None),
            ([(0.0, 0.0), (2.0, 20.0), (12.0, 40.0)], Some((0.0, 45.0))),
        ] {
            let parts = rod(path, start);
            assert_eq!(proved_over(&parts, ROD, (0.0, TAU)), None);
            let Err(BlendSurfaceError::NoSection(stop)) = end_round(&parts, ROD) else {
                panic!("a ball that stands still has no path of its centre")
            };
            assert!(stop.rejection.is_some(), "{stop:?}");
        }
    }

    /// In a curved rod the path of the centres runs beside the axis of the rim without going around it, once the ball
    /// leaves less room than the path of the rod bends away from that axis. It stays at the distance R − r from the
    /// path of the rod all the same.
    #[test]
    fn the_centres_go_around_the_path_of_a_curved_rod_and_not_around_the_axis_of_its_rim() {
        let path = [(0.0, 0.0), (2.0, 20.0), (12.0, 40.0)];
        let parts = rod(path, Some((0.0, 45.0)));
        let Surface::Sweep(wall) = &parts.0 else {
            unreachable!("the wall of a rod is a sweep surface")
        };
        let Curve::Circle(rim) = &parts.2 else {
            unreachable!("the rim of a rod is a circle")
        };
        for r in [7.2, 7.45, 7.49] {
            let band = end_round(&parts, r).expect("a ball smaller than the rod");
            let mut turned = 0.0;
            let mut before: Option<Vec3> = None;
            for u in part_bounds(0.0, TAU, 64) {
                let centre = band.circle(u).centre;
                let (_, distance) = wall.spine().project(centre, 0.0, 1.0);
                assert!(
                    (distance - (ROD - r)).abs() <= 2.0 * FIT_ACCURACY,
                    "r = {r}, u = {u}: {distance}"
                );
                let beside = (centre - rim.frame().origin()).perpendicular_to(rim.frame().z());
                turned += before.map_or(0.0, |b| b.angle_about(beside, rim.frame().z()));
                before = Some(beside);
            }
            // At the height of the centres the path of the rod passes beside the axis of the rim by 0.052 mm for the
            // radius 7.2, 0.057 mm for 7.45 and 0.058 mm for 7.49: more than R − r only for the larger two.
            let around = if r < 7.4 { TAU } else { 0.0 };
            assert!((turned.abs() - around).abs() < 1e-6, "r = {r}: {turned}");
        }
    }

    /// The offset of a cylinder by its own radius is its axis: the contact point moves around the cylinder and the
    /// centre stands still. The equations with the centre in a plane across that motion lose a rank, those with the
    /// contact point there give its motion.
    #[test]
    fn the_equations_at_a_contact_stay_regular_where_the_centre_stands_still() {
        const RADIUS: f64 = 20.0;
        const HEIGHT: f64 = 200.0;
        let (wall, plane, edge) = inclined_cylinder(RADIUS, HEIGHT, FRAC_PI_3);
        let (s, c) = sin_cos(FRAC_PI_3);
        let centre = Vec3::Z * (HEIGHT - RADIUS / c);
        let contacts = [centre + Vec3::X * RADIUS, centre + Vec3::new(s, 0.0, c) * RADIUS];
        let a = wall.uv_of(contacts[0], Vec2::ZERO).expect("a point of the cylinder");
        let b = plane.uv_of(contacts[1], Vec2::ZERO).expect("a point of the plane");
        let start = BlendStart::Edge(seeds(&wall, &plane, &edge, 0.0));
        let support = |s| BlendSupport::Surface(s, NormalSide::Negative);
        let law = circular(Law::Constant(RADIUS));
        let definition = BlendDefinition::new(support(wall), support(plane), law, edge, (0.0, TAU), start).unwrap();
        let data = BlendBuild::new(definition, None).unwrap();
        let o = Build::of(&data)
            .offsets(&[a.x, a.y, b.x, b.y], RADIUS)
            .expect("no pole");
        assert!(o.centres.iter().all(|p| p.coincides(centre, LINEAR_RESOLUTION)));
        let one_ahead = [0.0, 0.0, 0.0, 1.0];
        let (_, jacobian) = o.equations(centre, Vec3::Y);
        assert_eq!(solve_small(jacobian, one_ahead), None);
        let (value, jacobian) = o.equations_at_contact(0, contacts[0], Vec3::Y);
        assert!(value.iter().all(|v| v.abs() <= LINEAR_RESOLUTION), "{value:?}");
        // One unit of length along the circle of the cylinder is the angle 1/R; nothing else moves.
        let moved = solve_small(jacobian, one_ahead).expect("the contact point moves on");
        for (got, expected) in moved.into_iter().zip([1.0 / RADIUS, 0.0, 0.0, 0.0]) {
            assert!((got - expected).abs() < 1e-12, "{moved:?}");
        }
    }
}
