//! A loop of the profile of a drafted extrusion on its way to the end ([`LoopFront`]): which edges reach the end, where
//! the others vanish, and the side edges their corners run along.
//!
//! The moved copy of a loop is a front that travels up. Its corners run by the rule of the drafted extrusion
//! ([`Track`]) as long as the edges beside them stay the same. An edge that shrinks to nothing changes that: its two
//! corners meet in one point, and from there on its neighbours follow each other, their moved copies meeting in a new
//! corner that starts in that point. So the way is cut at the heights where edges vanish:
//!
//! | At such a height | Then |
//! |---|---|
//! | the corners of the edges that vanish side by side lie in one point, and edges stay beside them | the side edges of these corners end in a vertex there, and a new corner of the two neighbours starts in it, a tangential one where they continue each other (a tooth worn off a straight wall) |
//! | every edge of the loop vanishes, in one point | the loop closes there: the apex of a cone or of a pyramid |
//! | the height is the end | the corners meet in the vertex of the cap, and no new corner starts |
//! | the corners lie apart, or the neighbours turn back on each other (a ridge) | the draft collapses |
//!
//! **What vanishes when.** The length of a line between two corners that move straight and the radius of a circle are
//! linear in the height, so the height where they reach 0 has a closed form. An arc shrinks to its centre as a whole
//! where both its corners are tangential, since these run along its radii; with a sharp corner beside it the arc is
//! used up before, at a height without a closed form. Such an arc and a line beside a corner that bends must reach the
//! end, else the draft collapses.
//!
//! **Checked at every such height.** Between two of them the edges of the front stay the same and all move at the same
//! rate, so a front that crosses itself somewhere on that way still does at its end. A front that is cut in two would
//! lose one of the parts later on and look whole at the end, so it is checked wherever edges vanish.

use std::cmp::Ordering;
use std::collections::BTreeMap;
use std::sync::Arc;

use pm_geometry::{Curve, KnotVector, Line, NurbsCurve};
use pm_numerics::{
    ANGULAR_RESOLUTION, Comparison, MIN_FEATURE_FACTOR, Vec2, Vec3, classify, compare_exact, compare_with_tolerance,
    largest_exact, smallest_exact, sqrt,
};
use pm_topology::{Direction, EdgeId, VertexId, World};

use super::{Draft, DraftedEdge, Shape, outward};
use crate::planar::{CurveSpan, SpanJoint, first_meeting};
use crate::product::Step;
use crate::sweep::SweepError;

/// Where a side edge of a drafted extrusion starts or ends.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub(super) enum Place {
    /// The copy of a vertex of the profile at the start.
    Start(VertexId),
    /// The point where edges of the loop vanish on the way, by its index in [`LoopFront::events`].
    Event(usize),
    /// A corner of the loop at the end, by its index in [`LoopFront::tops`].
    Top(usize),
}

/// A side edge: the way of one corner of the loop from where it starts to where it ends.
#[derive(Clone, Debug)]
pub(super) struct Rail {
    /// The edges of the profile whose moved copies meet in the corner, the one that ends there first.
    pub(super) edges: [EdgeId; 2],
    /// Where it starts: at a vertex of the profile or where edges between the two vanished.
    pub(super) from: Place,
    /// Where it ends.
    pub(super) to: Place,
    /// Its curve from the one to the other.
    pub(super) curve: Curve,
    /// The range of the curve.
    pub(super) range: (f64, f64),
    /// How far it rises from where it starts to where it ends.
    pub(super) rise: f64,
    /// True if the edges join tangentially there.
    pub(super) smooth: bool,
}

/// A corner of the loop at the end.
#[derive(Clone, Copy, Debug)]
pub(super) struct Top {
    /// The point.
    pub(super) point: Vec3,
    /// The vertex of the profile whose corner it is; none for a corner that only came to be on the way.
    pub(super) vertex: Option<VertexId>,
}

/// The way of a loop of the profile from the start to the end.
///
/// Invariant: the rails of one end of an edge follow each other from the start up in the order of `rails`; every place
/// is one of the points of this front. Established by [`LoopFront::of`].
#[derive(Clone, Debug, Default)]
pub(super) struct LoopFront {
    /// The side edges; none for a ring edge alone.
    pub(super) rails: Vec<Rail>,
    /// The points where edges vanish before the end or, with all others, at it.
    pub(super) events: Vec<Vec3>,
    /// The corners at the end.
    pub(super) tops: Vec<Top>,
    /// The edges that reach the end, in the order of the loop, each with its corners at the start and at the end of
    /// its step (indices in `tops`), none for a ring edge. Empty where the loop closes on the way.
    pub(super) open: Vec<(Step, Option<[usize; 2]>)>,
}

/// A corner of the front on its way.
#[derive(Clone, Copy, Debug)]
struct Corner {
    track: Track,
    from: Place,
    smooth: bool,
    /// The corner at the end it has reached; none on the way.
    top: Option<usize>,
}

/// A quantity that changes linearly with the height: value + rate·s.
#[derive(Clone, Copy, Debug)]
struct Linear {
    value: f64,
    rate: f64,
}

impl Linear {
    fn at(&self, s: f64) -> f64 {
        self.value + self.rate * s
    }

    /// The height up to `h` where it falls to 0: `h` where it is 0 there within `tol`; none where it is more than that.
    fn vanishes_by(&self, h: f64, tol: f64) -> Option<f64> {
        let falls = compare_exact(
            self.rate,
            0.0,
            "the rate of a size that is positive at the start and gone at the end, negative",
        ) == Ordering::Less;
        match classify(self.at(h), tol) {
            _ if !falls => None,
            Comparison::Greater => None,
            Comparison::Within => Some(h),
            Comparison::Less => Some(-self.value / self.rate),
        }
    }
}

impl LoopFront {
    /// The way of the loop `steps` of the profile to the end, by the rule of the module.
    ///
    /// # Parameters
    /// - `world`: the world of the profile.
    /// - `steps`: the edges of the loop in its order, or a ring edge alone.
    /// - `edges`: what the draft makes of every edge.
    /// - `is_smooth`: whether the edges at a vertex join tangentially.
    /// - `draft`: the draft.
    ///
    /// # Errors
    /// [`SweepError::DraftCollapses`] with an edge that vanishes where the rule has no way on, or that has less than
    /// the minimum size at the end or beside another height; [`SweepError::DraftCrosses`] with two edges of the loop
    /// that meet where others vanish; those of [`corner_track`].
    ///
    /// # Cost
    /// O(edges) per height where edges vanish, and [`first_meeting`] of the edges that stay.
    pub(super) fn of(
        world: &World,
        steps: &[Step],
        edges: &BTreeMap<EdgeId, DraftedEdge>,
        is_smooth: impl Fn(VertexId) -> bool,
        draft: &Draft,
    ) -> Result<LoopFront, SweepError> {
        let mut front = LoopFront::default();
        if let [step] = steps
            && world.edge(step.edge).start().is_none()
        {
            // A ring edge alone: a circle shrunk to its centre by the end closes in the apex of its cone.
            if edges[&step.edge].end_curve.is_some() {
                front.open.push((*step, None));
            }
            return Ok(front);
        }
        let count = steps.len();
        let mut active: Vec<(Step, Corner)> = Vec::with_capacity(count);
        for (i, &step) in steps.iter().enumerate() {
            let before = steps[(i + count - 1) % count];
            let v = step
                .vertices(world)
                .0
                .expect("an edge of a loop of several has vertices");
            let start = Origin {
                point: world.vertex(v).point(),
                height: 0.0,
            };
            let normal = is_smooth(v).then(|| {
                let end = before.range(world).1;
                outward(world, before.edge, before.direction, end, draft.normal)
            });
            let corner = Corner {
                track: corner_track(start, [before.edge, step.edge], edges, draft, normal)?,
                from: Place::Start(v),
                smooth: normal.is_some(),
                top: None,
            };
            active.push((step, corner));
        }
        let minimum = MIN_FEATURE_FACTOR * draft.tol;
        while let Some(height) = first_vanishing(&active, edges, draft) {
            let gone: Vec<bool> = sizes(&active, edges)
                .iter()
                .map(|size| match size.map(|size| classify(size.at(height), draft.tol)) {
                    None | Some(Comparison::Greater) => false,
                    Some(Comparison::Within | Comparison::Less) => true,
                })
                .collect();
            let first = active[gone
                .iter()
                .position(|&gone| gone)
                .expect("an edge vanishes at that height")]
            .0
            .edge;
            let left = draft.height - height;
            let at_end =
                compare_exact(left, 0.0, "the end of the height itself or a height before it") != Ordering::Greater;
            // A side edge on either side of the height keeps the minimum size.
            if !at_end && compare_with_tolerance(left, minimum, draft.tol) != Comparison::Greater {
                return Err(SweepError::DraftCollapses(first));
            }
            active = front.passed(world, &active, &gone, height, at_end, edges, draft)?;
            if active.is_empty() {
                return Ok(front);
            }
            if at_end {
                break;
            }
            check_front(world, &active, height, edges, draft)?;
        }
        let count = active.len();
        for i in 0..count {
            let (before, (step, corner)) = (active[(i + count - 1) % count].0, active[i]);
            if corner.top.is_none() {
                if !corner.track.keeps_to(draft.height, draft.tol) {
                    return Err(SweepError::DraftCollapses(before.edge));
                }
                let point = corner.track.point(draft.height);
                let vertex = match corner.from {
                    Place::Start(v) => Some(v),
                    Place::Event(_) | Place::Top(_) => None,
                };
                front.tops.push(Top { point, vertex });
                let to = Place::Top(front.tops.len() - 1);
                front.end_rail(&corner, [before, step], to, (point, draft.height), draft)?;
                active[i].1.top = Some(front.tops.len() - 1);
            }
        }
        let top = |i: usize| active[i % count].1.top.expect("every corner has reached the end");
        front.open = (0..count).map(|i| (active[i].0, Some([top(i), top(i + 1)]))).collect();
        Ok(front)
    }

    /// The front past the `height` where the edges of `active` marked in `gone` vanish: the edges that stay, with the
    /// new corners beside those that are gone; empty where none stays. The side edges that end there are added.
    ///
    /// # Errors
    /// [`SweepError::DraftCollapses`] with an edge that vanishes beside others in more than one point, or whose side
    /// edges are shorter than the minimum size; those of [`corner_track`].
    #[allow(
        clippy::too_many_arguments,
        reason = "the front, the height and what the draft makes of the profile"
    )]
    fn passed(
        &mut self,
        world: &World,
        active: &[(Step, Corner)],
        gone: &[bool],
        height: f64,
        at_end: bool,
        edges: &BTreeMap<EdgeId, DraftedEdge>,
        draft: &Draft,
    ) -> Result<Vec<(Step, Corner)>, SweepError> {
        let count = active.len();
        let back = |i: usize, by: usize| (i + count - by) % count;
        // The edges that vanish side by side, up to `last`: their number.
        let run_up_to = |last: usize| (0..count).take_while(|&k| gone[back(last, k)]).count();
        let mut met = |last: usize, run: usize| -> Result<(Place, Vec3), SweepError> {
            let edge = active[last].0.edge;
            let corners: Vec<usize> = if run == count {
                (0..count).collect()
            } else {
                (0..=run).rev().map(|k| back(last + 1, k)).collect()
            };
            let points: Vec<Vec3> = corners.iter().map(|&i| active[i].1.track.point(height)).collect();
            let point = points.iter().fold(Vec3::ZERO, |sum, &p| sum + p) * (1.0 / points.len() as f64);
            if !points.iter().all(|p| p.coincides(point, draft.tol)) {
                return Err(SweepError::DraftCollapses(edge));
            }
            let place = if at_end && run < count {
                self.tops.push(Top { point, vertex: None });
                Place::Top(self.tops.len() - 1)
            } else {
                self.events.push(point);
                Place::Event(self.events.len() - 1)
            };
            for i in corners {
                let beside = [active[back(i, 1)].0, active[i].0];
                self.end_rail(&active[i].1, beside, place, (point, height), draft)?;
            }
            Ok((place, point))
        };
        if gone.iter().all(|&gone| gone) {
            met(count - 1, count)?;
            return Ok(Vec::new());
        }
        // One edge alone, or two lines, enclose nothing.
        let staying = || (0..count).filter(|&i| !gone[i]).map(|i| active[i].0.edge);
        let are_lines = staying().all(|e| matches!(edges[&e].shape, Shape::Line { .. }));
        if staying().count() == 1 || (are_lines && staying().count() == 2) {
            let last = (0..count).rfind(|&i| gone[i]).expect("some edge vanishes");
            return Err(SweepError::DraftCollapses(active[last].0.edge));
        }
        let mut stay = Vec::with_capacity(count);
        for i in (0..count).filter(|&i| !gone[i]) {
            let run = run_up_to(back(i, 1));
            if run == 0 {
                stay.push(active[i]);
                continue;
            }
            let gone_last = active[back(i, 1)].0.edge;
            let (place, point) = met(back(i, 1), run)?;
            let beside = [active[back(i, run + 1)].0.edge, active[i].0.edge];
            let start = Origin { point, height };
            let normal = match joint_at(world, start, beside, edges, draft)? {
                Joint::Tangent(normal) => Some(normal),
                Joint::Sharp => None,
                Joint::Reversed => return Err(SweepError::DraftCollapses(gone_last)),
            };
            let corner = Corner {
                track: corner_track(start, beside, edges, draft, normal)?,
                from: place,
                smooth: normal.is_some(),
                // A corner that comes to be at the end has reached it where it starts, and runs nowhere.
                top: match place {
                    Place::Top(top) => Some(top),
                    Place::Start(_) | Place::Event(_) => None,
                },
            };
            stay.push((active[i].0, corner));
        }
        Ok(stay)
    }

    /// Adds the side edge of `corner`, between the edges `beside`, that ends in `to` at the `point` at `height`.
    ///
    /// # Errors
    /// [`SweepError::DraftCollapses`] with the edge that ends in the corner where the two moved edges stop crossing
    /// before that height (their two crossings come within the tolerance of each other, D within its square), or where
    /// the side edge is shorter than the minimum size.
    fn end_rail(
        &mut self,
        corner: &Corner,
        beside: [Step; 2],
        to: Place,
        (point, height): (Vec3, f64),
        draft: &Draft,
    ) -> Result<(), SweepError> {
        let edges = beside.map(|step| step.edge);
        let track = &corner.track;
        let rise = height - track.origin.height;
        let is_long = compare_with_tolerance(rise, MIN_FEATURE_FACTOR * draft.tol, draft.tol) == Comparison::Greater;
        if !is_long || !track.keeps_to(height, draft.tol) {
            return Err(SweepError::DraftCollapses(edges[0]));
        }
        let (curve, range) = match &track.bend {
            Some(_) => rail_curve(track, rise, draft.tol),
            None => straight_rail(track.origin.point, point),
        };
        self.rails.push(Rail {
            edges,
            from: corner.from,
            to,
            curve,
            range,
            rise,
            smooth: corner.smooth,
        });
        Ok(())
    }
}

/// Per edge of the front its size, where it is linear in the height and the edge vanishes with it: the length of a line
/// between two corners that move straight, the radius of an arc between two tangential corners.
fn sizes(active: &[(Step, Corner)], edges: &BTreeMap<EdgeId, DraftedEdge>) -> Vec<Option<Linear>> {
    let count = active.len();
    (0..count)
        .map(|i| {
            let (step, from) = &active[i];
            let to = &active[(i + 1) % count].1;
            match edges[&step.edge].shape {
                Shape::Line { direction, .. } if from.track.bend.is_none() && to.track.bend.is_none() => {
                    let ahead = match step.direction {
                        Direction::Along => direction,
                        Direction::Against => -direction,
                    };
                    let foot = |track: &Track| track.origin.point - track.along * track.origin.height;
                    Some(Linear {
                        value: (foot(&to.track) - foot(&from.track)).dot(ahead),
                        rate: (to.track.along - from.track.along).dot(ahead),
                    })
                }
                Shape::Circle { radius, rate, .. } if from.smooth && to.smooth => Some(Linear { value: radius, rate }),
                Shape::Line { .. } | Shape::Circle { .. } | Shape::Swept => None,
            }
        })
        .collect()
}

/// The least height up to the end where an edge of the front vanishes ([`sizes`]).
fn first_vanishing(active: &[(Step, Corner)], edges: &BTreeMap<EdgeId, DraftedEdge>, draft: &Draft) -> Option<f64> {
    let heights = sizes(active, edges)
        .into_iter()
        .flatten()
        .filter_map(|size| size.vanishes_by(draft.height, draft.tol));
    let least = smallest_exact(
        heights,
        f64::INFINITY,
        "heights of one construction, the smallest of which comes first",
    );
    least.is_finite().then_some(least)
}

/// Checks that the front `active` at `height`, where others of its edges have vanished, does not meet itself elsewhere
/// than at its corners.
///
/// # Errors
/// [`SweepError::DraftCrosses`] with the two edges that meet; those of [`DraftedEdge::range_between`].
///
/// # Cost
/// The moved copies of the edges and [`first_meeting`] of them.
fn check_front(
    world: &World,
    active: &[(Step, Corner)],
    height: f64,
    edges: &BTreeMap<EdgeId, DraftedEdge>,
    draft: &Draft,
) -> Result<(), SweepError> {
    let count = active.len();
    if let Some((step, _)) = active.iter().find(|(_, c)| !c.track.keeps_to(height, draft.tol)) {
        return Err(SweepError::DraftCollapses(step.edge));
    }
    let corner = |i: usize| active[i % count].1.track.point(height);
    let mut copies = Vec::with_capacity(count);
    for (i, (step, _)) in active.iter().enumerate() {
        let drafted = &edges[&step.edge];
        let curve = drafted
            .moved(world, step.edge, height, draft)
            .ok_or(SweepError::DraftCollapses(step.edge))?;
        let (from, to) = step.direction.ordered(corner(i), corner(i + 1));
        let range = drafted.range_between(world, step.edge, &curve, Some((from, to)), draft)?;
        copies.push((curve, range));
    }
    let spans: Vec<CurveSpan<'_>> = copies
        .iter()
        .map(|(curve, (t0, t1))| CurveSpan {
            curve,
            t0: *t0,
            t1: *t1,
            tol: draft.tol,
        })
        .collect();
    let joints: Vec<SpanJoint> = (0..count)
        .map(|i| SpanJoint {
            first: (i + count - 1) % count,
            second: i,
            point: corner(i),
            tol: draft.tol,
        })
        .collect();
    match first_meeting(&spans, &joints, draft.normal, &|_, _, _| true) {
        Some((i, j)) => Err(SweepError::DraftCrosses(active[i].0.edge, active[j].0.edge)),
        None => Ok(()),
    }
}

/// Where a corner starts: at a vertex of the profile, or at the height where the edges between its two vanished.
#[derive(Clone, Copy, Debug)]
struct Origin {
    /// The point.
    point: Vec3,
    /// How far above the start.
    height: f64,
}

/// Where a corner lies at every height s from its origin at the height s₀ on: origin + (s − s₀)·along, moved across by
/// a bend where a circle meets it.
///
/// Invariant: `along` has a component 1 along the direction of travel. Established by [`corner_track`].
#[derive(Clone, Copy, Debug)]
struct Track {
    /// Where it starts.
    origin: Origin,
    /// How far the corner moves per unit of height, without the bend.
    along: Vec3,
    /// How the corner moves across; none where it moves straight (two lines, a tangential join).
    bend: Option<Bend>,
}

/// The bend of a [`Track`]: (η(s) − η(0))·across with η(s) = sign·√D(s), D(s) = a·s² + b·s + c, where s is
/// counted from the origin of the track.
///
/// Invariant: `across` is a unit vector perpendicular to the `along` of its track; D(0) > 0; `sign` is ±1. Established
/// by [`corner_track`].
#[derive(Clone, Copy, Debug)]
struct Bend {
    across: Vec3,
    quadratic: [f64; 3],
    sign: f64,
}

impl Bend {
    /// D(s).
    fn discriminant(&self, s: f64) -> f64 {
        let [a, b, c] = self.quadratic;
        (a * s + b) * s + c
    }

    /// η(s) − η(0): how far the corner has moved across at height s.
    ///
    /// # Preconditions
    /// D(s) ≥ 0.
    fn moved(&self, s: f64) -> f64 {
        self.sign * (sqrt(self.discriminant(s)) - sqrt(self.discriminant(0.0)))
    }

    /// The slope dη/ds at height s.
    ///
    /// # Preconditions
    /// D(s) > 0.
    fn slope(&self, s: f64) -> f64 {
        let [a, b, _] = self.quadratic;
        self.sign * (2.0 * a * s + b) / (2.0 * sqrt(self.discriminant(s)))
    }

    /// The smallest value of D over [0, h]: at an end, or at the vertex of the parabola D where it lies inside (a
    /// maximum there is no smaller than the ends, so it may stand among them).
    fn smallest(&self, h: f64) -> f64 {
        let [a, b, _] = self.quadratic;
        let ends = [self.discriminant(0.0), self.discriminant(h)];
        // A leading coefficient of exactly 0 is a D linear by construction; a parabola however flat has its vertex
        // where the formula puts it, inside or far outside the height.
        let flat = compare_exact(
            a,
            0.0,
            "the leading coefficient as constructed: exactly 0 for a linear D",
        ) == Ordering::Equal;
        let vertex = (!flat).then(|| -b / (2.0 * a)).filter(|&s| {
            compare_exact(
                s,
                0.0,
                "the vertex of a parabola against the start of the height, exact as computed",
            ) == Ordering::Greater
                && compare_exact(
                    s,
                    h,
                    "the vertex of a parabola against the end of the height, exact as computed",
                ) == Ordering::Less
        });
        smallest_exact(
            ends.into_iter().chain(vertex.map(|s| self.discriminant(s))),
            f64::INFINITY,
            "values of one polynomial, the smallest of which bounds it over the height",
        )
    }
}

impl Track {
    /// The point of the corner at the height `s`.
    ///
    /// # Preconditions
    /// The two moved edges cross up to that height ([`Track::keeps_to`]).
    fn point(&self, s: f64) -> Vec3 {
        let rise = s - self.origin.height;
        let moved = self.bend.map_or(Vec3::ZERO, |bend| bend.across * bend.moved(rise));
        self.origin.point + self.along * rise + moved
    }

    /// Whether the two moved edges still cross up to the height `s`: their two crossings lie 2·√D apart, and within the
    /// tolerance of each other they are one, and the corner is lost.
    fn keeps_to(&self, s: f64, tol: f64) -> bool {
        self.bend
            .is_none_or(|bend| classify(bend.smallest(s - self.origin.height), tol * tol) == Comparison::Greater)
    }
}

/// How two edges of the front follow each other in a point where the edges between them have vanished.
#[derive(Clone, Copy, Debug)]
enum Joint {
    /// The second continues the first, with this outward normal at the point.
    Tangent(Vec3),
    /// They meet at an angle.
    Sharp,
    /// The second turns back on the first: they close on each other from both sides, and nothing stays between them.
    Reversed,
}

/// How the moved copies of the edges `beside` follow each other in `origin`, by their outward normals there: the same
/// or opposite within the tolerance over the larger of their extents, the length of a line and the radius of a circle.
///
/// # Errors
/// [`SweepError::Unsupported`] with an ellipse or a spline of the two, whose moved copy meets another edge there without
/// a closed form.
fn joint_at(
    world: &World,
    origin: Origin,
    beside: [EdgeId; 2],
    edges: &BTreeMap<EdgeId, DraftedEdge>,
    draft: &Draft,
) -> Result<Joint, SweepError> {
    let of = |e: EdgeId| match edges[&e].shape.moved(origin.height, draft) {
        Shape::Line { outward, .. } => {
            let edge = world.edge(e);
            Ok((outward, edge.t1() - edge.t0()))
        }
        Shape::Circle { centre, radius, rate } => {
            // The radius changes at the rate of the taper where the face lies inside the circle, against it outside.
            let away = (origin.point - centre) * (rate / draft.taper);
            Ok((away * (1.0 / away.length()), radius))
        }
        Shape::Swept => Err(SweepError::Unsupported(e, 0)),
    };
    let ((a, of_a), (b, of_b)) = (of(beside[0])?, of(beside[1])?);
    let extent = largest_exact([of_a, of_b], 0.0, "two sizes, the larger of which is the lever");
    Ok(if a.is_same_direction_within(b, extent, draft.tol) {
        Joint::Tangent(a)
    } else if a.is_same_direction_within(-b, extent, draft.tol) {
        Joint::Reversed
    } else {
        Joint::Sharp
    })
}

/// Where the corner between the edges `beside` runs from `origin`, where their copies moved to its height meet:
///
/// | Corner | along | bend |
/// |---|---|---|
/// | tangential (`normal`) | n + k·N, N the outward normal there | none |
/// | two lines with outward normals Nₐ, N_b | n + k·(Nₐ + N_b)/(1 + Nₐ·N_b), where both moved lines meet | none |
/// | a line (unit direction d, outward N) and a circle (centre c, radius r growing by ρ′) | n + k·N | across d, D(s) = β² + λ·s with β = d·(c − v), λ = 2·(k·N·(c − v) + ρ′·r), the sign against β |
/// | two circles (centres cₐ, c_b, radii rₐ, r_b growing by ρ′ₐ, ρ′_b) | n + a₁·û, û from cₐ to c_b | across ŵ = N × û, D(s) = ρₐ(s)² − a(s)², a(s) = a₀ + a₁·s the distance of the crossings from cₐ along û, the sign that of v − cₐ along ŵ |
///
/// with n the direction of travel, N the normal of the profile and k the taper. A line and a circle cross where the
/// point at τ along the moved line lies on the moved circle: τ² − 2βτ − λs = 0, its root τ = β + sign·√D through τ = 0
/// at the start. Two circles cross at a(s) along û and ±√D across, and ρₐ² − ρ_b² is linear in s (both radii change at
/// the rate of the taper), so a(s) is too. The sign of β, and of v − cₐ along ŵ, is that of a quantity a sharp corner
/// keeps away from 0: it is 0 only where the line or the second circle is tangent to the circle at v.
///
/// A sharp corner beside an ellipse or a spline has no track of a closed form: the moved edges meet where the swept
/// ruling meets the surface of the neighbour.
///
/// # Errors
/// [`SweepError::DraftCollapses`] with the first edge for two lines that turn back on each other, whose moved lines do
/// not meet; [`SweepError::Unsupported`] with the ellipse or the spline at a sharp corner beside one.
fn corner_track(
    origin: Origin,
    [incoming, outgoing]: [EdgeId; 2],
    edges: &BTreeMap<EdgeId, DraftedEdge>,
    draft: &Draft,
    normal: Option<Vec3>,
) -> Result<Track, SweepError> {
    let at = origin.point;
    let (n, k) = (draft.direction, draft.taper);
    let straight = |along: Vec3| Track {
        origin,
        along,
        bend: None,
    };
    if let Some(normal) = normal {
        return Ok(straight(n + normal * k));
    }
    let sign = |c: Vec3, along: Vec3| {
        let side = compare_exact(
            c.dot(along),
            0.0,
            "the side of a sharp corner a centre lies on, which only a tangential join puts on the line",
        );
        if side == Ordering::Greater { 1.0 } else { -1.0 }
    };
    let moved = |e: EdgeId| edges[&e].shape.moved(origin.height, draft);
    match (moved(incoming), moved(outgoing)) {
        (Shape::Swept, _) => Err(SweepError::Unsupported(incoming, 0)),
        (_, Shape::Swept) => Err(SweepError::Unsupported(outgoing, 0)),
        (Shape::Line { outward: a, .. }, Shape::Line { outward: b, .. }) => {
            let opening = 1.0 + a.dot(b);
            // The normals of two lines that turn back on each other are opposite: their moved lines never meet.
            match classify(opening, ANGULAR_RESOLUTION) {
                Comparison::Greater => Ok(straight(n + (a + b) * (k / opening))),
                Comparison::Within | Comparison::Less => Err(SweepError::DraftCollapses(incoming)),
            }
        }
        (Shape::Line { direction, outward }, Shape::Circle { centre, radius, rate })
        | (Shape::Circle { centre, radius, rate }, Shape::Line { direction, outward }) => {
            let c = centre - at;
            let beta = direction.dot(c);
            let lambda = 2.0 * (k * outward.dot(c) + rate * radius);
            Ok(Track {
                origin,
                along: n + outward * k,
                bend: Some(Bend {
                    across: direction,
                    quadratic: [0.0, lambda, beta * beta],
                    sign: -sign(c, direction),
                }),
            })
        }
        (
            Shape::Circle {
                centre: ca,
                radius: ra,
                rate: pa,
            },
            Shape::Circle {
                centre: cb,
                radius: rb,
                rate: pb,
            },
        ) => {
            let between = cb - ca;
            let distance = between.length();
            assert!(
                classify(distance, draft.tol) == Comparison::Greater,
                "two circles that meet at a corner that is not tangential have different centres"
            );
            let u = between * (1.0 / distance);
            let w = draft.normal.cross(u);
            let a0 = (distance * distance + ra * ra - rb * rb) / (2.0 * distance);
            let a1 = (pa * ra - pb * rb) / distance;
            Ok(Track {
                origin,
                along: n + u * a1,
                bend: Some(Bend {
                    across: w,
                    quadratic: [pa * pa - a1 * a1, 2.0 * (pa * ra - a0 * a1), ra * ra - a0 * a0],
                    sign: sign(at - ca, w),
                }),
            })
        }
    }
}

/// The side edge that runs straight from `start` to `end`, over its length.
///
/// # Preconditions
/// The two points lie apart, as the ends of a side edge do, which is longer than the least feature.
fn straight_rail(start: Vec3, end: Vec3) -> (Curve, (f64, f64)) {
    let (line, length) = Line::from_to(start, end).expect("the ends of a side edge lie apart");
    (Curve::Line(line), (0.0, length))
}

/// The side edge of `track` over the rise `h` from its origin: a line to the corner there where the corner moves straight
/// or its bend stays within `tol` of the chord at half the height (the special case of a conic that is flat
/// within the tolerance), over its length; otherwise the conic as one rational quadratic piece over [0, 1].
///
/// The conic is built in the plane of the track with the coordinates (ξ, η) of origin + ξ·along + η·across, an affine
/// map that keeps conics, tangents and barycentric coordinates: the ends (0, 0) and (h, η(h)), their tangents of slope
/// η′ meeting at the middle control point, and the weight w = b₁ / (2·√(b₀·b₂)) from the barycentric coordinates of
/// the point at h/2 in the triangle of the control points, the one weight a conic through it has.
///
/// # Cost
/// O(1): three points of the track and a 2 × 2 solve.
fn rail_curve(track: &Track, h: f64, tol: f64) -> (Curve, (f64, f64)) {
    let base = track.origin.height;
    let (start, end) = (track.point(base), track.point(base + h));
    let Some(bend) = track.bend else {
        return straight_rail(start, end);
    };
    let chord = end - start;
    let middle = track.point(base + 0.5 * h);
    let sagitta = (middle - start).cross(chord).length() / chord.length();
    match classify(sagitta, tol) {
        Comparison::Less | Comparison::Within => return straight_rail(start, end),
        Comparison::Greater => {}
    }
    let (rise, s0, s2) = (bend.moved(h), bend.slope(0.0), bend.slope(h));
    // The tangents η = s₀·ξ at the start and η = rise + s₂·(ξ − h) at the end meet at the middle control point.
    let xi = (rise - s2 * h) / (s0 - s2);
    let control = Vec2::new(xi, s0 * xi);
    let far = Vec2::new(h, rise);
    let through = Vec2::new(0.5 * h, bend.moved(0.5 * h));
    // through = b₁·control + b₂·far (the start is the origin), b₀ = 1 − b₁ − b₂.
    let det = control.x * far.y - control.y * far.x;
    let b1 = (through.x * far.y - through.y * far.x) / det;
    let b2 = (control.x * through.y - control.y * through.x) / det;
    let b0 = 1.0 - b1 - b2;
    let weight = b1 / (2.0 * sqrt(b0 * b2));
    let place = |p: Vec2| track.origin.point + track.along * p.x + bend.across * p.y;
    let knots = Arc::new(KnotVector::new(2, vec![0.0, 0.0, 0.0, 1.0, 1.0, 1.0], false).expect("a Bézier piece"));
    let conic = NurbsCurve::new(knots, vec![start, place(control), end], vec![1.0, weight, 1.0])
        .expect("three control points with positive weights of a conic arc inside the triangle of its tangents");
    (Curve::Nurbs(Arc::new(conic)), (0.0, 1.0))
}
