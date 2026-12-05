//! The layout of the patches: their developments, their placements across the joins of a spanning tree, the motions
//! of the ways around and the one motion R they must agree on.

use std::cmp::Ordering;
use std::collections::{BTreeSet, VecDeque};
use std::sync::Arc;

use pm_geometry::{Development, DevelopmentError, GridMap, PCurve, PCurveEval, Surface, SurfaceEval, periods_between};
use pm_numerics::{
    Box2, Comparison, LINEAR_RESOLUTION, Motion2, Twist2, Vec2, atan2, classify, compare_exact, compare_with_tolerance,
    larger_exact, part_bounds, same_parameter,
};

use super::meridian;
use super::region::PatchRegion;
use super::strain::{Bent, Holonomy, Problem, Rigid, Side, StrainError, Tie, Winding, solve};
use super::{
    FlatJoin, FlatOrigin, FlatPatch, FlatPath, FlatteningError, LargestChange, PatchMap, Turns, Window, angle_about,
};

/// The parts into which a join is divided to fit the placement of a patch to its neighbour: the motion is fitted to
/// the points at their bounds, nine with the ends. Two points fix a motion; eight parts see a misfit anywhere along a
/// ring edge, a part every 45°. Depends on nothing else.
pub const JOIN_PARTS: usize = 8;

/// The parts into which the path of a way around is divided per patch to follow its angle about the centre of a
/// rotation R: each part turns by less than half a revolution about it as long as a patch spans less than 32 half
/// revolutions, far more than a flat that does not lie over itself can. Depends on nothing else.
pub const SWEEP_PARTS: usize = 64;

/// What the layout gives: the map of each patch, how the flat goes around, and the boxes of the layout.
pub(super) struct Layout {
    pub(super) maps: Vec<PatchMap>,
    pub(super) turns: Turns,
    /// The angle about the centre of a rotation R about which the angles of the layout unroll: the middle of the angles
    /// it spans. 0 without a rotation.
    pub(super) unrolled_about: f64,
    /// The box of the layout: every patch once, as it is laid out.
    pub(super) extent: Box2,
    /// The box of the image of each patch as it is laid out.
    pub(super) boxes: Vec<Box2>,
    /// Per join the turn across it: its second side moved by Rᵏ lies on its first (0 for the joins of the tree).
    pub(super) join_turns: Vec<i32>,
    /// The largest change of the patches of least strain; none where every patch is unrolled.
    pub(super) largest_change: Option<LargestChange>,
}

/// A way around with its motion: how a patch reached around it lies against the patch as placed.
struct WayAround {
    motion: Motion2,
    path: FlatPath,
    /// The points of the path in the plane, from a point to its image under the motion: its angle about the centre of
    /// a rotation, followed along it, is the angle of the motion unrolled.
    points: Vec<Vec2>,
}

/// The lane (patch, loop, lane) of side `k` of `join`.
fn side<'p>(patches: &'p [FlatPatch], join: &FlatJoin, k: usize) -> &'p super::FlatLane {
    let (p, l, i) = join.sides[k];
    &patches[p].loops[l][i]
}

/// The parameters of the points of side `k` of `join` at the bounds of its [`JOIN_PARTS`] parts.
fn join_parameters(patches: &[FlatPatch], join: &FlatJoin, k: usize) -> Vec<Vec2> {
    let lane = side(patches, join, k);
    part_bounds(lane.range.0, lane.range.1, JOIN_PARTS)
        .map(|t| lane.pcurve.eval(t))
        .collect()
}

/// The largest distance between the points of two lists.
fn misfit(a: &[Vec2], b: &[Vec2]) -> f64 {
    a.iter().zip(b).map(|(&p, &q)| (p - q).length()).fold(0.0, |m, d| {
        larger_exact(m, d, "distances, the largest of which is asked for")
    })
}

/// Lays out `patches` (module doc of the flattening).
pub(super) fn lay_out(
    patches: &[FlatPatch],
    joins: &[FlatJoin],
    regions: &[PatchRegion],
    origin: FlatOrigin,
) -> Result<Layout, FlatteningError> {
    // The window of a patch that winds: one period about the origin on its patch, elsewhere from the start of its box.
    let windows: Vec<Option<Window>> = patches
        .iter()
        .enumerate()
        .map(|(f, patch)| {
            let axis = patch.winds?;
            let period = match axis {
                0 => patch.surface.periods().0,
                _ => patch.surface.periods().1,
            }
            .expect("a patch winds around a period of its surface");
            let start = if f == origin.patch {
                origin.uv.component(axis) - period / 2.0
            } else {
                regions[f].bounds().min.component(axis)
            };
            Some(Window {
                axis,
                start,
                period,
                turn: 0,
            })
        })
        .collect();
    // The box of each patch in its parameters, over its window where it winds.
    let parameter_boxes: Vec<Box2> = (0..patches.len())
        .map(|f| {
            let region = regions[f].bounds();
            match windows[f] {
                Some(w) => Box2::new(
                    region.min.with_component(w.axis, w.start),
                    region.max.with_component(w.axis, w.start + w.period),
                ),
                None => region,
            }
        })
        .collect();
    let mut developments: Vec<Option<Development>> = Vec::with_capacity(patches.len());
    for (f, patch) in patches.iter().enumerate() {
        developments.push(
            match Development::of(&patch.surface, parameter_boxes[f], |uv| regions[f].holds(uv)) {
                Ok(development) => Some(development),
                Err(DevelopmentError::NotDevelopable { .. }) => None,
                Err(DevelopmentError::NotComputed) => return Err(FlatteningError::NotComputed(f)),
            },
        );
    }
    // A join between a developable patch and one that cannot be unrolled is refused: the developable one keeps its
    // lengths and the flat is C1 across the join, which no map of least strain is (its energy has only the first
    // derivatives, so a rigid side would fix both the points along the edge and their derivatives across it). Each
    // such join is named as a way that does not fit.
    let mixed: Vec<FlatPath> = joins
        .iter()
        .enumerate()
        .filter(|(_, join)| developments[join.sides[0].0].is_some() != developments[join.sides[1].0].is_some())
        .map(|(j, join)| FlatPath {
            joins: vec![j],
            patches: vec![join.sides[0].0, join.sides[1].0],
        })
        .collect();
    if !mixed.is_empty() {
        return Err(FlatteningError::DevelopmentsDoNotFit(mixed));
    }
    // The patches that cannot be unrolled take the strain together: all patches then, as the patches are connected
    // through their joins and none of those joins a developable one. On one torus their flat is in closed form,
    // elsewhere solved.
    let mut largest_change: Option<LargestChange> = None;
    if developments.iter().any(Option::is_none) {
        let (strained, largest) = match meridian::flats(patches, joins, regions) {
            Some(flats) => flats?,
            None => bent(
                patches,
                joins,
                regions,
                &windows,
                &developments,
                &parameter_boxes,
                origin,
            )?,
        };
        for (f, development) in strained {
            developments[f] = Some(development);
        }
        largest_change = Some(largest);
    }
    let mut maps: Vec<PatchMap> = developments
        .into_iter()
        .zip(patches)
        .zip(&windows)
        .map(|((development, patch), window)| PatchMap {
            development: development.expect("every patch has a development or a map of least strain"),
            against: patch.against,
            place: Motion2::IDENTITY,
            window: *window,
        })
        .collect();

    // The patch of the origin: the origin to (0, 0), S_u there to +x, at a pole its limit along the origin's u.
    {
        let map = &mut maps[origin.patch];
        let at = map.point(origin.uv);
        let along = map
            .u_direction(
                &patches[origin.patch].surface,
                origin.uv,
                regions[origin.patch].middle(),
            )
            .expect("Φ_u, at a pole Φ_uv, does not vanish at the origin");
        let turn = Motion2::from_rotation(Vec2::new(along.x, -along.y), Vec2::ZERO);
        map.place = Motion2::translation(-at).then(&turn);
    }

    // The tree, breadth first from the origin; the parent join of every placed patch.
    let mut by_patch: Vec<Vec<usize>> = vec![Vec::new(); patches.len()];
    for (j, join) in joins.iter().enumerate() {
        by_patch[join.sides[0].0].push(j);
        if join.sides[1].0 != join.sides[0].0 {
            by_patch[join.sides[1].0].push(j);
        }
    }
    let mut parent: Vec<Option<Option<usize>>> = vec![None; patches.len()];
    parent[origin.patch] = Some(None);
    let mut in_tree = vec![false; joins.len()];
    let mut queue = VecDeque::from([origin.patch]);
    while let Some(a) = queue.pop_front() {
        for &j in &by_patch[a] {
            let join = &joins[j];
            let (near, far) = if join.sides[0].0 == a { (0, 1) } else { (1, 0) };
            let b = join.sides[far].0;
            if parent[b].is_some() {
                continue;
            }
            maps[b].place = fitted_place(patches, &maps[a], &maps[b], join, near, far, j)?;
            parent[b] = Some(Some(j));
            in_tree[j] = true;
            queue.push_back(b);
        }
    }
    assert!(
        parent.iter().all(Option::is_some),
        "the patches of a flattening are connected through their joins"
    );

    // The boxes of the patches and of the layout: of the polylines of their loops laid out, where they cross the lines
    // of their windows included.
    let boxes: Vec<Box2> = (0..patches.len())
        .map(|f| {
            let laid = regions[f].loops().iter().flat_map(|lp| maps[f].layout_polyline(lp));
            Box2::from_points(laid.flatten())
        })
        .collect();
    let extent = boxes
        .iter()
        .copied()
        .reduce(|a, b| a.union(&b))
        .expect("a flattening has a patch");

    // The ways around: the joins outside the tree, and the patches that wind.
    let mut ways = Vec::new();
    for (j, join) in joins.iter().enumerate() {
        if in_tree[j] {
            continue;
        }
        let (a, b) = (join.sides[0].0, join.sides[1].0);
        let reached = fitted_place(patches, &maps[a], &maps[b], join, 0, 1, j)?;
        let motion = maps[b].place.inverse().then(&reached);
        let (mut joins_on, mut patches_on) = (vec![j], vec![b]);
        let points = tree_path(
            patches,
            joins,
            &maps,
            &parent,
            b,
            a,
            join,
            &mut joins_on,
            &mut patches_on,
        );
        ways.push(WayAround {
            motion,
            path: FlatPath {
                joins: joins_on,
                patches: patches_on,
            },
            points,
        });
    }
    for (f, map) in maps.iter().enumerate() {
        let Some(Window {
            axis, start, period, ..
        }) = map.window
        else {
            continue;
        };
        let around = map
            .development
            .period_motion(axis, period)
            .expect("a development over a whole period has its motion once around");
        let seen = if map.against { around.mirrored() } else { around };
        let flat = map.place.inverse().then(&seen).then(&map.place);
        let other = regions[f].middle().component(1 - axis);
        let points = part_bounds(start, start + period, SWEEP_PARTS)
            .map(|t| map.point(Vec2::ZERO.with_component(axis, t).with_component(1 - axis, other)))
            .collect();
        ways.push(WayAround {
            motion: flat,
            path: FlatPath {
                joins: Vec::new(),
                patches: vec![f],
            },
            points,
        });
    }
    let (turns, exponents, unrolled_about) = agreed_turns(&ways, extent)?;
    let mut join_turns = vec![0; joins.len()];
    for (way, exponent) in ways.iter().zip(exponents) {
        // A way through a join outside the tree starts with that join; its motion takes the second side's patch onto
        // the place the join gives it.
        if let Some(&closing) = way.path.joins.first() {
            join_turns[closing] = exponent;
        }
        if way.path.joins.is_empty() {
            let w = maps[way.path.patches[0]]
                .window
                .as_mut()
                .expect("a way around one patch winds around it");
            w.turn = exponent;
        }
    }
    let windows: Vec<Option<Window>> = maps.iter().map(|m| m.window).collect();
    one_band(patches, joins, &join_turns, &windows)?;
    Ok(Layout {
        maps,
        turns,
        unrolled_about,
        extent,
        boxes,
        join_turns,
        largest_change,
    })
}

/// The placement of the patch of side `far` of `join` that takes its points onto those of side `near`, placed.
///
/// # Errors
/// [`FlatteningError::Reflects`] where the two sides run along the edge the same way or only a reflection takes the
/// points of one onto the other; [`FlatteningError::DevelopmentsDoNotFit`] naming the join where nothing fits within
/// the sum of the tolerances of the two sides.
fn fitted_place(
    patches: &[FlatPatch],
    near_map: &PatchMap,
    far_map: &PatchMap,
    join: &FlatJoin,
    near: usize,
    far: usize,
    j: usize,
) -> Result<Motion2, FlatteningError> {
    let (a, b) = (join.sides[near].0, join.sides[far].0);
    // The two sides of a join run along their edge opposite ways, each with its patch on its left, so that the patches
    // come to lie on the two sides of it; sides that run the same way can only be laid out by a reflection.
    if side(patches, join, near).backwards == side(patches, join, far).backwards {
        return Err(FlatteningError::Reflects(j));
    }
    let to: Vec<Vec2> = join_parameters(patches, join, near)
        .iter()
        .map(|&uv| near_map.point(uv))
        .collect();
    let from: Vec<Vec2> = join_parameters(patches, join, far)
        .iter()
        .map(|&uv| far_map.mirror(far_map.development.point(uv)))
        .collect();
    let tol = 2.0 * LINEAR_RESOLUTION;
    let fails = || {
        FlatteningError::DevelopmentsDoNotFit(vec![FlatPath {
            joins: vec![j],
            patches: vec![a, b],
        }])
    };
    let place = Motion2::fitted(&from, &to).ok_or_else(fails)?;
    let placed: Vec<Vec2> = from.iter().map(|&p| place.apply(p)).collect();
    match compare_with_tolerance(misfit(&placed, &to), 0.0, tol) {
        Comparison::Less | Comparison::Within => Ok(place),
        Comparison::Greater => {
            let mirrored: Vec<Vec2> = from.iter().map(|p| Vec2::new(p.x, -p.y)).collect();
            let reflects = Motion2::fitted(&mirrored, &to).is_some_and(|m| {
                let placed: Vec<Vec2> = mirrored.iter().map(|&p| m.apply(p)).collect();
                compare_with_tolerance(misfit(&placed, &to), 0.0, tol) != Comparison::Greater
            });
            Err(if reflects {
                FlatteningError::Reflects(j)
            } else {
                fails()
            })
        }
    }
}

/// The points of the way around closed by the join `closing` outside the tree, from its side on `from` (placed through
/// the tree) through the tree to its side on `to`: through each patch along the line in its parameter plane between
/// the middles of the joins it is entered and left by, mapped into the plane. Adds the joins and patches it runs
/// through.
#[allow(clippy::too_many_arguments)]
fn tree_path(
    patches: &[FlatPatch],
    joins: &[FlatJoin],
    maps: &[PatchMap],
    parent: &[Option<Option<usize>>],
    from: usize,
    to: usize,
    closing: &FlatJoin,
    joins_on: &mut Vec<usize>,
    patches_on: &mut Vec<usize>,
) -> Vec<Vec2> {
    // The tree paths from both ends up to the origin, cut where they meet.
    let up = |mut f: usize| {
        let mut chain = vec![(f, None)];
        while let Some(Some(j)) = parent[f] {
            let join = &joins[j];
            f = if join.sides[0].0 == f {
                join.sides[1].0
            } else {
                join.sides[0].0
            };
            chain.push((f, Some(j)));
        }
        chain
    };
    let (a, b) = (up(from), up(to));
    let meet = a
        .iter()
        .position(|(f, _)| b.iter().any(|(g, _)| g == f))
        .expect("tree paths meet at the origin");
    let top = a[meet].0;
    let down = b.iter().position(|(g, _)| *g == top).expect("found above");
    // The steps: (patch, the join entered by, the join left by); patches from `from` up to the meeting, then down to
    // `to`.
    let mut steps: Vec<usize> = a[..=meet].iter().map(|(f, _)| *f).collect();
    steps.extend(b[..down].iter().rev().map(|(g, _)| *g));
    let mut crossings: Vec<usize> = a[1..=meet].iter().filter_map(|(_, j)| *j).collect();
    crossings.extend(b[1..=down].iter().rev().filter_map(|(_, j)| *j));
    let middle_on = |join: &FlatJoin, f: usize| -> Vec2 {
        let k = if join.sides[0].0 == f { 0 } else { 1 };
        let lane = side(patches, join, k);
        lane.pcurve.eval((lane.range.0 + lane.range.1) / 2.0)
    };
    let mut points = Vec::new();
    let mut entry = middle_on(closing, from);
    for (i, &f) in steps.iter().enumerate() {
        let exit = if i + 1 < steps.len() {
            middle_on(&joins[crossings[i]], f)
        } else {
            middle_on(closing, to)
        };
        points.extend(part_bounds(0.0, 1.0, SWEEP_PARTS).map(|s| maps[f].point(entry + (exit - entry) * s)));
        if i + 1 < steps.len() {
            joins_on.push(crossings[i]);
            patches_on.push(steps[i + 1]);
            entry = middle_on(&joins[crossings[i]], steps[i + 1]);
        }
    }
    points
}

/// The turns the ways around agree on: none if every motion comes back within [`LINEAR_RESOLUTION`] over `extent`;
/// otherwise R from the first that does not, directed so that it moves the origin towards +x (towards +y where it
/// moves it across x), and every other one R, R⁻¹ or the identity. The way that gives R runs across the layout from
/// one side of where it closes to the other: about the centre of a rotation, the layout spans the angle of R from where
/// that way starts, and its angles unroll about the middle of that span. The middle of the turns is the angle of the
/// origin, unrolled there.
///
/// # Returns
/// The turns; per way the power of R its motion is: 1, −1 or 0; and the angle about which the angles of the layout
/// unroll about the centre of a rotation ([`Flattening::turn_at`]), 0 without one.
///
/// # Errors
/// [`FlatteningError::WaysGoAround`] naming the first way that goes around and every way that is neither R, nor R⁻¹,
/// nor the identity.
fn agreed_turns(ways: &[WayAround], extent: Box2) -> Result<(Turns, Vec<i32>, f64), FlatteningError> {
    let around: Vec<&WayAround> = ways
        .iter()
        .filter(|w| power_of(&w.motion, &Motion2::IDENTITY, &extent).is_none())
        .collect();
    let Some(first) = around.first() else {
        return Ok((Turns::None, vec![0; ways.len()], 0.0));
    };
    let mut r = first.motion;
    let mut points = first.points.clone();
    // The velocity of the origin under R, as the motion of the origin for a translation and the rotation of it about
    // the centre for a rotation.
    let size = extent.diagonal();
    let rotation = classify(r.angle() * size, LINEAR_RESOLUTION) != Comparison::Within;
    let center = rotation.then(|| fixed_point(&r));
    let velocity = match center {
        None => r.shift(),
        Some(c) => Vec2::new(c.y, -c.x) * r.angle(),
    };
    let forward = match classify(velocity.x, LINEAR_RESOLUTION) {
        Comparison::Within => {
            compare_exact(
                velocity.y,
                0.0,
                "the sign of the velocity across x, a convention of the direction where its part along x is within \
                 the resolution",
            ) != Ordering::Less
        }
        Comparison::Greater => true,
        Comparison::Less => false,
    };
    if !forward {
        r = r.inverse();
        points.reverse();
    }
    let mismatched: Vec<FlatPath> = around
        .iter()
        .filter(|w| power_of(&w.motion, &r, &extent).is_none())
        .map(|w| w.path.clone())
        .collect();
    if !mismatched.is_empty() {
        let mut paths = vec![first.path.clone()];
        paths.extend(mismatched);
        return Err(FlatteningError::WaysGoAround(paths));
    }
    let exponents = ways
        .iter()
        .map(|w| power_of(&w.motion, &r, &extent).expect("every way is R, R⁻¹ or the identity, checked above"))
        .collect();
    let (turns, unrolled_about) = match center {
        None => (Turns::Beside(r), 0.0),
        Some(c) => {
            // The way runs from one side of where the layout closes to the other, once across it.
            let angle = swept_angle(c, &points);
            let start = points[0] - c;
            let unrolled_about = atan2(start.y, start.x) + angle / 2.0;
            let turns = Turns::About {
                motion: r,
                center: c,
                angle,
                middle: angle_about(c, unrolled_about, Vec2::ZERO),
            };
            (turns, unrolled_about)
        }
    };
    Ok((turns, exponents, unrolled_about))
}

/// The power k of `r` that the motion `m` is, Rᵏ moving no point of `extent` farther than the linear resolution from
/// where `m` moves it: 0 for the identity, then 1 and −1; none for any other motion.
fn power_of(m: &Motion2, r: &Motion2, extent: &Box2) -> Option<i32> {
    [0, 1, -1].into_iter().find(|&k| {
        compare_with_tolerance(m.deviation_over(&r.power(k), extent), 0.0, LINEAR_RESOLUTION) != Comparison::Greater
    })
}

/// The boundaries of `patches` glued along `joins`, each with the power of R by which going around it once moves the
/// flat. A boundary is walked along its lanes, those that belong to no join, in the direction of their loops: from the
/// end of a lane to the start of the next lane of its loop, and where that lane belongs to a join, across the join to
/// its other side and on to the lane after that one, until a lane that belongs to no join. The images of the lanes are
/// those of their curves in the parameters as they are given, so that each step from the end of one lane to the start
/// of the next moves the image by a power of R: across a join by its turn, between two parameters of one point of a
/// patch that winds by the turn of its window per period between them. Going around once moves the flat by the sum of
/// these powers, negated: the image of the walk continued without a step comes back moved by it. One band with holes
/// has two boundaries that go around, by R and by R⁻¹, and every other comes back; on any set of patches the powers
/// add up to 0, as the boundaries together bound the patches.
///
/// # Parameters
/// - `join_turns`: per join the power k of R by which its second side lies on its first.
/// - `windows`: per patch that winds its window, with the power of R by which one period on moves the flat.
///
/// # Returns
/// Per boundary, in the order of the patches, loops and lanes of its first lane: the joins its walk crosses and the
/// patches of its lanes, and the power.
///
/// # Preconditions
/// The lanes of a loop follow each other, the two sides of a join run against each other, and every vertex at which a
/// boundary passes has two boundary lanes: the patches form a surface with two sides.
///
/// # Cost
/// O(lanes · joins at a vertex) steps, two evaluations of a curve per lane, and a set of the lanes walked.
pub(super) fn boundary_turns(
    patches: &[FlatPatch],
    joins: &[FlatJoin],
    join_turns: &[i32],
    windows: &[Option<Window>],
) -> Vec<(FlatPath, i32)> {
    type At = (usize, usize, usize);
    let lane = |(f, l, i): At| &patches[f].loops[l][i];
    let ends = |at: At| {
        let lane = lane(at);
        let (a, b) = (lane.pcurve.eval(lane.range.0), lane.pcurve.eval(lane.range.1));
        if lane.backwards { (b, a) } else { (a, b) }
    };
    let after = |(f, l, i): At| (f, l, (i + 1) % patches[f].loops[l].len());
    // The power of R between the images of two parameters of one point of patch f: whole periods along its window.
    let periods = |f: usize, from: Vec2, to: Vec2| {
        windows[f].map_or(0, |w| {
            periods_between(from.component(w.axis), to.component(w.axis), w.period) as i32 * w.turn
        })
    };
    let mut walked: BTreeSet<At> = BTreeSet::new();
    let mut boundaries = Vec::new();
    for (f, patch) in patches.iter().enumerate() {
        for (l, lp) in patch.loops.iter().enumerate() {
            for (i, start) in lp.iter().enumerate() {
                let first = (f, l, i);
                if start.join.is_some() || walked.contains(&first) {
                    continue;
                }
                let mut path = FlatPath {
                    joins: Vec::new(),
                    patches: Vec::new(),
                };
                let mut moved = 0;
                let mut at = first;
                loop {
                    walked.insert(at);
                    if !path.patches.contains(&at.0) {
                        path.patches.push(at.0);
                    }
                    let (mut on, mut from, mut next) = (at.0, ends(at).1, after(at));
                    let mut crossed = 0;
                    while let Some(j) = lane(next).join {
                        crossed += 1;
                        assert!(
                            crossed <= 2 * joins.len(),
                            "the joins at a vertex end at a boundary lane, each crossed once at each of its ends"
                        );
                        moved += periods(on, from, ends(next).0);
                        let s = usize::from(joins[j].sides[0] != next);
                        moved += if s == 0 { -join_turns[j] } else { join_turns[j] };
                        if !path.joins.contains(&j) {
                            path.joins.push(j);
                        }
                        let other = joins[j].sides[1 - s];
                        (on, from, next) = (other.0, ends(other).1, after(other));
                    }
                    moved += periods(on, from, ends(next).0);
                    at = next;
                    if at == first {
                        break;
                    }
                    assert!(!walked.contains(&at), "every boundary lane lies on one boundary");
                }
                boundaries.push((path, -moved));
            }
        }
    }
    boundaries
}

/// Checks that at most two boundaries of `patches` go around ([`boundary_turns`]): more mean two independent ways
/// around that go around, which no row of copies under one motion lays out.
///
/// # Errors
/// [`FlatteningError::WaysGoAround`] naming the boundaries that go around, where more than two do.
///
/// # Cost
/// That of [`boundary_turns`].
pub(super) fn one_band(
    patches: &[FlatPatch],
    joins: &[FlatJoin],
    join_turns: &[i32],
    windows: &[Option<Window>],
) -> Result<(), FlatteningError> {
    let around: Vec<FlatPath> = boundary_turns(patches, joins, join_turns, windows)
        .into_iter()
        .filter(|(_, turn)| *turn != 0)
        .map(|(path, _)| path)
        .collect();
    match around.len() {
        0..=2 => Ok(()),
        _ => Err(FlatteningError::WaysGoAround(around)),
    }
}

/// The fixed point of a rotation `r`: c with r(c) = c, from (I − Rot)·c = shift.
///
/// # Preconditions
/// `r` turns by an angle that is not a whole number of revolutions.
fn fixed_point(r: &Motion2) -> Vec2 {
    let rot = r.rotation();
    let (a, b) = (1.0 - rot.x, rot.y);
    // (I − Rot) = [[a, b], [−b, a]]; its determinant a² + b² is 2 − 2 cos of the angle.
    let det = a * a + b * b;
    assert!(
        compare_exact(det, 0.0, "the determinant of I − Rot, zero only for no rotation at all") == Ordering::Greater,
        "a rotation by a whole number of revolutions has no fixed point"
    );
    let s = r.shift();
    Vec2::new((a * s.x - b * s.y) / det, (b * s.x + a * s.y) / det)
}

/// The angle by which `points` turn about `center`, followed along them.
fn swept_angle(center: Vec2, points: &[Vec2]) -> f64 {
    points
        .windows(2)
        .map(|pair| {
            let (a, b) = (pair[0] - center, pair[1] - center);
            atan2(a.cross(b), a.dot(b))
        })
        .sum()
}

/// The developments of the patches that cannot be unrolled, `developments` none for them: their maps of least strain,
/// solved with the developable patches joined to them (module doc of the strain). The developable patches joined to each
/// other form rigid components, laid out among themselves from their first patch as the layout does; each bent patch
/// starts from its development integrated along its parameter lines over its box `boxes` (its window where it winds);
/// both are placed at the start along a tree of the pieces from the piece of the origin, each fitted to the pieces
/// placed across a join. Every join between two pieces, and the seam of a bent patch that winds, is a tie.
///
/// **R** (section 4): where a component goes around a band, its developments fix it; where none does but a way around
/// runs through bent patches (a bent patch that winds, or a tie that closes a ring of pieces), R is solved from the
/// energy, from its start once around: a band of a sphere comes out a strip or a sector, as its least strain lays it.
/// Only a bent patch that winds around a smooth pole it reaches (a cap) goes around by a whole turn about the image of
/// the pole, the identity once around: the pole closes its region there. Without a way around, the identity.
///
/// # Returns
/// Per bent patch its development, and the largest change of lengths and angles.
///
/// # Errors
/// [`FlatteningError::NotComputed`] where a start or the solve fails; [`FlatteningError::Folds`] for a patch the map
/// folds, or only ties of the tree of the pieces do not hold; [`FlatteningError::WaysGoAround`] where more than two
/// boundaries go around with the powers of R the solve holds the ways to ([`boundary_turns`]), for a way of a component
/// that is no power of R, and for the ties that close ways around and do not hold together with one R;
/// [`FlatteningError::DevelopmentsDoNotFit`] as the layout gives it for a component; [`FlatteningError::Reflects`] for
/// a join only a reflection lays out.
#[allow(clippy::too_many_arguments)]
fn bent(
    patches: &[FlatPatch],
    joins: &[FlatJoin],
    regions: &[PatchRegion],
    windows: &[Option<Window>],
    developments: &[Option<Development>],
    boxes: &[Box2],
    origin: FlatOrigin,
) -> Result<(Vec<(usize, Development)>, LargestChange), FlatteningError> {
    let n = patches.len();
    let developable = |f: usize| developments[f].is_some();
    // The maps of the developable patches, placed within their components below.
    let mut maps: Vec<Option<PatchMap>> = (0..n)
        .map(|f| {
            developments[f].clone().map(|development| PatchMap {
                development,
                against: patches[f].against,
                place: Motion2::IDENTITY,
                window: windows[f],
            })
        })
        .collect();
    // The components of developable patches, each laid out from its first patch, the origin's first of all.
    let mut component: Vec<Option<usize>> = vec![None; n];
    let mut components: Vec<Vec<usize>> = Vec::new();
    let mut in_tree = vec![false; joins.len()];
    let order = std::iter::once(origin.patch).chain((0..n).filter(|&f| f != origin.patch));
    for root in order {
        if !developable(root) || component[root].is_some() {
            continue;
        }
        let c = components.len();
        component[root] = Some(c);
        let mut members = vec![root];
        let mut queue = VecDeque::from([root]);
        while let Some(a) = queue.pop_front() {
            for (j, join) in joins.iter().enumerate() {
                let (s0, s1) = (join.sides[0].0, join.sides[1].0);
                if !(s0 == a || s1 == a) || !developable(s0) || !developable(s1) {
                    continue;
                }
                let (near, far) = if s0 == a { (0, 1) } else { (1, 0) };
                let b = join.sides[far].0;
                if component[b].is_some() {
                    continue;
                }
                let (near_map, far_map) = (
                    maps[a].as_ref().expect("a developable patch has a map"),
                    maps[b].as_ref().expect("a developable patch has a map"),
                );
                let place = fitted_place(patches, near_map, far_map, join, near, far, j)?;
                maps[b].as_mut().expect("a developable patch has a map").place = place;
                component[b] = Some(c);
                in_tree[j] = true;
                members.push(b);
                queue.push_back(b);
            }
        }
        components.push(members);
    }
    let map_of = |f: usize| maps[f].as_ref().expect("a developable patch has a map");
    // The ways around within the components: the joins outside their trees and the patches that wind, each with its
    // component, its motion in the component and the join or the patch whose window it closes.
    let mut ways: Vec<(usize, Motion2, FlatPath)> = Vec::new();
    for (j, join) in joins.iter().enumerate() {
        let (a, b) = (join.sides[0].0, join.sides[1].0);
        if in_tree[j] || !developable(a) || !developable(b) || component[a] != component[b] {
            continue;
        }
        let reached = fitted_place(patches, map_of(a), map_of(b), join, 0, 1, j)?;
        ways.push((
            component[a].expect("a developable patch lies in a component"),
            map_of(b).place.inverse().then(&reached),
            FlatPath {
                joins: vec![j],
                patches: vec![a, b],
            },
        ));
    }
    for f in (0..n).filter(|&f| developable(f)) {
        let Some(w) = windows[f] else {
            continue;
        };
        let map = map_of(f);
        let around = map
            .development
            .period_motion(w.axis, w.period)
            .expect("a development over a whole period has its motion once around");
        let seen = if map.against { around.mirrored() } else { around };
        ways.push((
            component[f].expect("a developable patch lies in a component"),
            map.place.inverse().then(&seen).then(&map.place),
            FlatPath {
                joins: Vec::new(),
                patches: vec![f],
            },
        ));
    }
    let mut extents: Vec<Box2> = components
        .iter()
        .map(|members| {
            members
                .iter()
                .map(|&f| Box2::from_points(boxes[f].corners().map(|uv| map_of(f).point(uv))))
                .reduce(|a, b| a.union(&b))
                .expect("a component has a patch")
        })
        .collect();
    let goes_around = |c: usize, m: &Motion2| {
        compare_with_tolerance(
            m.deviation_over(&Motion2::IDENTITY, &extents[c]),
            0.0,
            LINEAR_RESOLUTION,
        ) == Comparison::Greater
    };
    // The component whose developments fix R comes first, so that its motion holds the gauge and R is fixed in it.
    let banded = ways
        .iter()
        .find(|(c, m, _)| goes_around(*c, m))
        .map(|(c, m, _)| (*c, *m));
    if let Some((c, _)) = banded {
        components.swap(0, c);
        extents.swap(0, c);
        for slot in component.iter_mut() {
            *slot = slot.map(|k| match k {
                k if k == c => 0,
                0 => c,
                k => k,
            });
        }
    }
    // The bent patches and their starts: the development integrated over their boxes, without its period.
    let bent_patches: Vec<usize> = (0..n).filter(|&f| !developable(f)).collect();
    let mut bent_index: Vec<Option<usize>> = vec![None; n];
    let mut starts: Vec<(GridMap, Option<Motion2>)> = Vec::with_capacity(bent_patches.len());
    for (p, &f) in bent_patches.iter().enumerate() {
        bent_index[f] = Some(p);
        let integrated =
            Development::integrated(&patches[f].surface, boxes[f]).map_err(|_| FlatteningError::NotComputed(f))?;
        let around = integrated.period().map(|(_, _, m)| m);
        let start = GridMap::new(
            integrated.us().to_vec(),
            integrated.vs().to_vec(),
            integrated.nodes().to_vec(),
            None,
        );
        starts.push((start, around));
    }
    let mirror = |f: usize, p: Vec2| if patches[f].against { Vec2::new(p.x, -p.y) } else { p };
    // The pieces: the components, then the bent patches. The point of patch f at `uv` in its piece, before the piece
    // is placed.
    let rigid_count = components.len();
    let piece_of = |f: usize| match component[f] {
        Some(c) => c,
        None => rigid_count + bent_index[f].expect("a bent patch has an index"),
    };
    let in_piece = |f: usize, uv: Vec2| match bent_index[f] {
        Some(p) => mirror(f, starts[p].0.point(uv)),
        None => map_of(f).point(uv),
    };
    // The ties: the joins between pieces. A bent patch that winds closes around itself through R^s ∘ Ψ, without a tie.
    let mut tie_joins: Vec<usize> = Vec::new();
    let mut tie_sides: Vec<[(usize, PCurve); 2]> = Vec::new();
    let mut tie_ranges: Vec<(f64, f64)> = Vec::new();
    for (j, join) in joins.iter().enumerate() {
        let (a, b) = (join.sides[0].0, join.sides[1].0);
        if piece_of(a) == piece_of(b) {
            continue;
        }
        let lane = |k: usize| side(patches, join, k);
        tie_joins.push(j);
        tie_sides.push([(a, lane(0).pcurve.clone()), (b, lane(1).pcurve.clone())]);
        tie_ranges.push(lane(0).range);
    }
    // The start places of the pieces, along a tree of them from the piece of the origin, each fitted to the piece
    // placed across a tie.
    let pieces = rigid_count + bent_patches.len();
    let mut places: Vec<Option<Motion2>> = vec![None; pieces];
    places[piece_of(origin.patch)] = Some(Motion2::IDENTITY);
    let mut tree_tie = vec![false; tie_sides.len()];
    let along = |t: usize, k: usize| -> Vec<Vec2> {
        let (f, pcurve) = &tie_sides[t][k];
        part_bounds(tie_ranges[t].0, tie_ranges[t].1, JOIN_PARTS)
            .map(|s| in_piece(*f, pcurve.eval(s)))
            .collect()
    };
    let mut queue = VecDeque::from([piece_of(origin.patch)]);
    while let Some(x) = queue.pop_front() {
        for t in 0..tie_sides.len() {
            let (pa, pb) = (piece_of(tie_sides[t][0].0), piece_of(tie_sides[t][1].0));
            if pa == pb || !(pa == x || pb == x) {
                continue;
            }
            let (near, far) = if pa == x { (0, 1) } else { (1, 0) };
            let y = if pa == x { pb } else { pa };
            if places[y].is_some() {
                continue;
            }
            let placed = places[x].expect("placed above");
            let to: Vec<Vec2> = along(t, near).into_iter().map(|q| placed.apply(q)).collect();
            let place =
                Motion2::fitted(&along(t, far), &to).ok_or(FlatteningError::NotComputed(tie_sides[t][far].0))?;
            places[y] = Some(place);
            tree_tie[t] = true;
            queue.push_back(y);
        }
    }
    let places: Vec<Motion2> = places
        .into_iter()
        .map(|p| p.expect("the pieces are connected through their joins"))
        .collect();
    let placed_point = |t: usize, k: usize| -> Vec<Vec2> {
        let piece = piece_of(tie_sides[t][k].0);
        along(t, k).into_iter().map(|q| places[piece].apply(q)).collect()
    };
    // The twists of the starts of the bent patches that wind, in the flat: their motions once around, on the branch of
    // the angle by which each turns along its window.
    let windings: Vec<Option<Winding>> = bent_patches
        .iter()
        .enumerate()
        .map(|(p, &f)| {
            let w = windows[f]?;
            let (start, around) = &starts[p];
            let around = around.expect("the start over a whole period has its motion once around");
            let (seen, turned) = if patches[f].against {
                (
                    around.mirrored(),
                    -start.turning(w.axis, regions[f].middle().component(1 - w.axis)),
                )
            } else {
                (around, start.turning(w.axis, regions[f].middle().component(1 - w.axis)))
            };
            let place = places[piece_of(f)];
            Some(Winding {
                axis: w.axis,
                start: w.start,
                period: w.period,
                twist: Twist2::of(place.inverse().then(&seen).then(&place), turned),
            })
        })
        .collect();
    // The box of the flat at the start: the components and the starts of the bent patches, placed.
    let size = (0..rigid_count)
        .map(|c| Box2::from_points(extents[c].corners().map(|q| places[c].apply(q))))
        .chain(bent_patches.iter().enumerate().map(|(p, &f)| {
            Box2::from_points(
                starts[p]
                    .0
                    .nodes()
                    .iter()
                    .map(|n| places[piece_of(f)].apply(mirror(f, n.point))),
            )
        }))
        .reduce(|a, b| a.union(&b))
        .expect("a flattening with a bent patch has a piece");
    // R: fixed by a component that goes around, a whole turn around a pole a winding patch reaches, else solved from
    // the way around through the bent patches.
    let rings: Vec<usize> = (0..tie_sides.len()).filter(|&t| !tree_tie[t]).collect();
    let first_winding = bent_patches.iter().zip(&windings).find_map(|(&f, w)| w.map(|w| (f, w)));
    let holonomy = match (banded, first_winding) {
        (Some((_, r)), winding) => {
            let r = places[0].inverse().then(&r).then(&places[0]);
            Holonomy::Fixed(Twist2::of(r, winding.map_or(r.angle(), |(_, w)| w.twist.angle())))
        }
        (None, Some((f, winding))) => match closing_sides(&patches[f].surface, winding, &regions[f]) {
            [false, false] => Holonomy::Free(winding.twist),
            closing => Holonomy::Fixed(around_hole(
                &patches[f],
                winding,
                closing,
                |uv| {
                    let p = bent_index[f].expect("a patch that winds here is bent");
                    places[piece_of(f)].apply(mirror(f, starts[p].0.point(uv)))
                },
                regions[f].middle().component(1 - winding.axis),
            )),
        },
        (None, None) if rings.is_empty() => Holonomy::Identity,
        (None, None) => {
            // R from the misfit of the first ring at the start.
            let t = rings[0];
            let r = Motion2::fitted(&placed_point(t, 1), &placed_point(t, 0)).unwrap_or(Motion2::IDENTITY);
            Holonomy::Free(Twist2::of(r, r.angle()))
        }
    };
    let turn_start = match holonomy {
        Holonomy::Identity => Motion2::IDENTITY,
        Holonomy::Fixed(twist) | Holonomy::Free(twist) => twist.exp(1.0),
    };
    // The turn of every tie: 0 on the tree, and for a ring the power of R that fits it best at the start.
    let turns: Vec<i32> = (0..tie_sides.len())
        .map(|t| {
            if tree_tie[t] || matches!(holonomy, Holonomy::Identity) {
                return 0;
            }
            let (to, from) = (placed_point(t, 0), placed_point(t, 1));
            [-1, 0, 1]
                .into_iter()
                .map(|k| {
                    let moved: Vec<Vec2> = from.iter().map(|&q| turn_start.power(k).apply(q)).collect();
                    (k, misfit(&moved, &to))
                })
                .reduce(
                    |best, next| match compare_exact(next.1, best.1, "misfits, the smallest of which fits") {
                        Ordering::Less => next,
                        Ordering::Greater | Ordering::Equal => best,
                    },
                )
                .expect("three powers")
                .0
        })
        .collect();
    // The powers of R the solve holds the ways to: across a tie its turn, once around a bent patch that winds R itself,
    // within a component the power its developments give. More than two boundaries that go around are two
    // independent ways that go around: refused before the solve. Where R is the identity, every way comes back.
    if power_of(&turn_start, &Motion2::IDENTITY, &size).is_none() {
        let mut held_turns = vec![0; joins.len()];
        for (t, &k) in turns.iter().enumerate() {
            held_turns[tie_joins[t]] = k;
        }
        let mut held_windows = windows.to_vec();
        for &f in &bent_patches {
            if let Some(w) = held_windows[f].as_mut() {
                w.turn = 1;
            }
        }
        for (_, m, path) in &ways {
            let f = path.patches[0];
            let c = component[f].expect("a developable patch lies in a component");
            let flat = places[c].inverse().then(m).then(&places[c]);
            let k =
                power_of(&flat, &turn_start, &size).ok_or_else(|| FlatteningError::WaysGoAround(vec![path.clone()]))?;
            match path.joins.first() {
                Some(&j) => held_turns[j] = k,
                None => {
                    held_windows[f]
                        .as_mut()
                        .expect("a way around one patch winds around it")
                        .turn = k
                }
            }
        }
        one_band(patches, joins, &held_turns, &held_windows)?;
    }
    let problem = Problem {
        bent: bent_patches
            .iter()
            .enumerate()
            .map(|(p, &f)| Bent {
                surface: &patches[f].surface,
                region: &regions[f],
                mirrored: patches[f].against,
                start: starts[p].0.clone(),
                place: places[piece_of(f)],
                window: windings[p],
            })
            .collect(),
        rigid: (0..rigid_count)
            .map(|c| Rigid {
                place: places[c],
                extent: extents[c],
            })
            .collect(),
        ties: (0..tie_sides.len())
            .map(|t| {
                let side_of = |k: usize| {
                    let (f, pcurve) = &tie_sides[t][k];
                    let side = match bent_index[*f] {
                        Some(p) => Side::Bent(p),
                        None => Side::Rigid {
                            piece: piece_of(*f),
                            map: map_of(*f),
                        },
                    };
                    (side, &patches[*f].surface, pcurve.clone())
                };
                Tie {
                    sides: [side_of(0), side_of(1)],
                    range: tie_ranges[t],
                    turn: turns[t],
                }
            })
            .collect(),
        holonomy,
        size: size.diagonal(),
    };
    let solution = solve(&problem).map_err(|error| match error {
        StrainError::NotComputed => FlatteningError::NotComputed(bent_patches[0]),
        StrainError::Folds(p) => FlatteningError::Folds(vec![bent_patches[p]]),
        // A tie of the tree closes no way around: where only such ties fail, the solve has.
        StrainError::TiesDoNotHold(ties) => match ties.iter().filter(|&&t| !tree_tie[t]).copied().collect::<Vec<_>>() {
            rings if rings.is_empty() => {
                FlatteningError::NotComputed(ties.first().map_or(bent_patches[0], |&t| tie_sides[t][0].0))
            }
            rings => FlatteningError::WaysGoAround(
                rings
                    .into_iter()
                    .map(|t| FlatPath {
                        joins: vec![tie_joins[t]],
                        patches: {
                            let mut on = vec![tie_sides[t][0].0, tie_sides[t][1].0];
                            on.dedup();
                            on
                        },
                    })
                    .collect(),
            ),
        },
    })?;
    let developed = bent_patches
        .iter()
        .zip(solution.maps)
        .map(|(&f, map)| (f, Development::Strained(Arc::new(map))))
        .collect();
    Ok((developed, solution.largest))
}

/// The sides across the window of a patch that winds, its region `region` and its winding `winding`, at which its
/// region closes, [below the patch, above it]: a pole of `surface` whose contracting line runs along the window, that
/// the region reaches on that side, and at which the surface is smooth over the whole period
/// ([`Surface::is_smooth_at_pole`]): a cap of a sphere closes at its pole. A pole beyond the region (a dome with a
/// vent, a band of a sphere) closes nothing: the way around the band is solved like any other.
fn closing_sides(surface: &Surface, winding: Winding, region: &PatchRegion) -> [bool; 2] {
    let across = 1 - winding.axis;
    let bounds = region.bounds();
    let (lo, hi) = (bounds.min.component(across), bounds.max.component(across));
    // The lever of the normals at the pole: the size of the patch along the window.
    let lever = bounds.max.component(winding.axis) - bounds.min.component(winding.axis);
    let window = (winding.start, winding.start + winding.period);
    let mut sides = [false; 2];
    for pole in surface.poles() {
        if pole.axis.index() != winding.axis || !surface.is_smooth_at_pole(&pole, window, lever) {
            continue;
        }
        if same_parameter(pole.at, lo) {
            sides[0] = true;
        }
        if same_parameter(pole.at, hi) {
            sides[1] = true;
        }
    }
    sides
}

/// The twist of the flat around the pole that closes the patch `patch` that winds by `winding` on the sides `closing`
/// ([`closing_sides`]): a whole turn about a point, which is the identity once around. Its sense puts a side
/// that closes inside: the left of the way along the window lies above it across in the plane of the map along u, below
/// it along v, and the flat of a patch against its surface mirrors that; where both sides close, the sense the start
/// turns in. Its velocity keeps that of the start at the point `start_point` of the start at the start of the window and
/// `across` the other parameter, so that the start keeps its length along the window there: ω′ ⊥m + v′ = ω ⊥m + v.
fn around_hole(
    patch: &FlatPatch,
    winding: Winding,
    closing: [bool; 2],
    start_point: impl Fn(Vec2) -> Vec2,
    across: f64,
) -> Twist2 {
    let sense = match closing {
        [true, true] => match compare_exact(winding.twist.angle(), 0.0, "the sense a start turns in, any where none") {
            Ordering::Less => -1.0,
            Ordering::Equal | Ordering::Greater => 1.0,
        },
        [below, _] => {
            let in_map = if (winding.axis == 0) != below { 1.0 } else { -1.0 };
            if patch.against { -in_map } else { in_map }
        }
    };
    let angle = std::f64::consts::TAU * sense;
    let m = start_point(
        Vec2::ZERO
            .with_component(winding.axis, winding.start)
            .with_component(1 - winding.axis, across),
    );
    let start = winding.twist;
    Twist2::new(angle, start.velocity() + m.perpendicular() * (start.angle() - angle))
}
