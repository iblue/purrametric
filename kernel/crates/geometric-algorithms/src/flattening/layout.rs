//! The layout of the patches: their developments, their placements across the joins of a spanning tree, the motions
//! of the ways around and the one motion R they must agree on.

use std::cmp::Ordering;
use std::collections::VecDeque;
use std::sync::Arc;

use pm_geometry::{Development, DevelopmentError, PCurveEval, SurfaceEval};
use pm_numerics::{
    Box2, Comparison, LINEAR_RESOLUTION, Motion2, Vec2, atan2, classify, compare_exact, compare_with_tolerance,
    larger_exact, part_bounds,
};

use super::region::PatchRegion;
use super::strain::{StrainError, least_strain};
use super::{FlatJoin, FlatOrigin, FlatPatch, FlatPath, FlatteningError, PatchMap, Turns, Window};

/// The parts into which a join is divided to fit the placement of a patch to its neighbour: the motion is fitted to
/// the points at their bounds, nine with the ends. Two points fix a motion; eight parts see a misfit anywhere along a
/// ring edge, a part every 45°. Depends on nothing else.
pub const JOIN_PARTS: usize = 8;

/// The parts into which the path of a way around is divided per patch to follow its angle about the centre of a
/// rotation R: each part turns by less than half a revolution about it as long as a patch spans less than 32 half
/// revolutions, far more than a flat that does not lie over itself can. Depends on nothing else.
pub const SWEEP_PARTS: usize = 64;

/// What the layout gives: the map of each patch, how the flat goes around, and the box of the main turn.
pub(super) struct Layout {
    pub(super) maps: Vec<PatchMap>,
    pub(super) turns: Turns,
    pub(super) extent: Box2,
    /// The box of the image of each patch on the main turn.
    pub(super) boxes: Vec<Box2>,
    /// Per join the turn across it: its second side moved by Rᵏ lies on its first (0 for the joins of the tree).
    pub(super) join_turns: Vec<i32>,
    /// The largest strain of the patches of least strain; none where every patch is unrolled.
    pub(super) largest_strain: Option<f64>,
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
    let mut maps = Vec::with_capacity(patches.len());
    let mut largest_strain: Option<f64> = None;
    let mut curved = Vec::new();
    for (f, patch) in patches.iter().enumerate() {
        let mut region = regions[f].bounds();
        if let Some(w) = windows[f] {
            region = Box2::new(
                region.min.with_component(w.axis, w.start),
                region.max.with_component(w.axis, w.start + w.period),
            );
        }
        let development = match Development::of(&patch.surface, region, |uv| regions[f].holds(uv)) {
            Ok(development) => development,
            // A patch alone that cannot be unrolled takes the strain: the map of least strain from its development
            // integrated along its parameter lines.
            Err(DevelopmentError::NotDevelopable { .. }) if patches.len() == 1 && windows[f].is_none() => {
                let start =
                    Development::integrated(&patch.surface, region).map_err(|_| FlatteningError::NotComputed(f))?;
                let strained = least_strain(&patch.surface, &start, &regions[f]).map_err(|error| match error {
                    StrainError::NotComputed => FlatteningError::NotComputed(f),
                    StrainError::Folds => FlatteningError::Folds(vec![f]),
                })?;
                largest_strain = Some(strained.largest);
                Development::Strained(Arc::new(strained.map))
            }
            Err(DevelopmentError::NotDevelopable { .. }) => {
                curved.push(f);
                continue;
            }
            Err(DevelopmentError::NotComputed) => return Err(FlatteningError::NotComputed(f)),
        };
        maps.push(PatchMap {
            development,
            against: patch.against,
            place: Motion2::IDENTITY,
            window: windows[f],
        });
    }
    if !curved.is_empty() {
        return Err(FlatteningError::NotDevelopable(curved));
    }

    // The patch of the origin: the origin to (0, 0), S_u there to +x.
    {
        let map = &mut maps[origin.patch];
        let at = map.point(origin.uv);
        let along = map.jacobian(origin.uv)[0]
            .normalized()
            .expect("the origin lies away from a pole, where S_u is not zero");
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
            maps[b].place = fitted_place(patches, &maps, join, near, far, j)?;
            parent[b] = Some(Some(j));
            in_tree[j] = true;
            queue.push_back(b);
        }
    }
    assert!(
        parent.iter().all(Option::is_some),
        "the patches of a flattening are connected through their joins"
    );

    // The boxes of the patches and of the main turn: of the polylines of their loops laid onto the main turn, where they
    // cross the lines of their windows included.
    let boxes: Vec<Box2> = (0..patches.len())
        .map(|f| {
            let laid = regions[f].loops().iter().flat_map(|lp| maps[f].laid_polyline(lp));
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
        let reached = fitted_place(patches, &maps, join, 0, 1, j)?;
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
    let (turns, exponents) = agreed_turns(&ways, extent)?;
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
    Ok(Layout {
        maps,
        turns,
        extent,
        boxes,
        join_turns,
        largest_strain,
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
    maps: &[PatchMap],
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
        .map(|&uv| maps[a].point(uv))
        .collect();
    let from: Vec<Vec2> = join_parameters(patches, join, far)
        .iter()
        .map(|&uv| maps[b].mirror(maps[b].development.point(uv)))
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
/// moves it across x), and every other one R, R⁻¹ or the identity. A rotation has the middle of the main turn halfway
/// along the way that gives it, which runs across the main turn from one side of its seam to the other.
///
/// # Returns
/// The turns, and per way the power of R its motion is: 1, −1 or 0.
///
/// # Errors
/// [`FlatteningError::DevelopmentsDoNotFit`] naming the first way that goes around and every way that is neither R,
/// nor R⁻¹, nor the identity.
fn agreed_turns(ways: &[WayAround], extent: Box2) -> Result<(Turns, Vec<i32>), FlatteningError> {
    let comes_back = |m: &Motion2, target: &Motion2| {
        compare_with_tolerance(m.deviation_over(target, &extent), 0.0, LINEAR_RESOLUTION) != Comparison::Greater
    };
    let around: Vec<&WayAround> = ways
        .iter()
        .filter(|w| !comes_back(&w.motion, &Motion2::IDENTITY))
        .collect();
    let Some(first) = around.first() else {
        return Ok((Turns::None, vec![0; ways.len()]));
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
        .filter(|w| !comes_back(&w.motion, &r) && !comes_back(&w.motion, &r.inverse()))
        .map(|w| w.path.clone())
        .collect();
    if !mismatched.is_empty() {
        let mut paths = vec![first.path.clone()];
        paths.extend(mismatched);
        return Err(FlatteningError::DevelopmentsDoNotFit(paths));
    }
    let exponents = ways
        .iter()
        .map(|w| {
            if comes_back(&w.motion, &Motion2::IDENTITY) {
                0
            } else if comes_back(&w.motion, &r) {
                1
            } else {
                -1
            }
        })
        .collect();
    let turns = match center {
        None => Turns::Beside(r),
        Some(c) => {
            // The way runs from one side of the seam where the band closes to the other, once across the main turn.
            let angle = swept_angle(c, &points);
            let start = points[0] - c;
            Turns::About {
                motion: r,
                center: c,
                angle,
                middle: atan2(start.y, start.x) + angle / 2.0,
            }
        }
    };
    Ok((turns, exponents))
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
