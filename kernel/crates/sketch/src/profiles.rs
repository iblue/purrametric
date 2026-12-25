//! Profiles for features: the boundary of chosen regions as loops, so that extrude, revolve, sweep and loft do not
//! each write it again. Steps 2 to 6 join any areas of an arrangement of named curves ([`joined_areas`]): the
//! regions here, the areas of walls for thin features.
//!
//! 1. **Regions:** the regions of the sketch for the names.
//! 2. **Neighbours:** two chosen regions are neighbours if they share an edge: a segment of the same curve of the same
//!    entity over the same range, in opposite directions, compared exactly because both come from the same edge.
//!    Regions that touch only at a node are no neighbours; together they would give a face that touches itself in a
//!    point. Profiles are the connected components.
//! 3. **Common boundary:** every segment that occurs in opposite direction in another region of the profile goes with
//!    its counterpart: the line between two chosen halves, the boundary of a hole whose inside is chosen too.
//! 4. **Loops:** the remaining segments join at their corners. Where several begin at a corner (regions of the profile
//!    also touch there), the loop goes on with the one that turns most to the left, by the order of the regions.
//! 5. **Joining:** two consecutive segments of the same curve of the same entity whose ranges meet at the corner, in
//!    the same direction, with no other segment beginning there, become one segment and the corner goes. A rectangle
//!    halved by a line whose halves are both chosen has four corners again; a circle with both halves chosen is one
//!    segment again. The joined segment keeps the pieces of the other entities lying on either part, each with its
//!    range: it is a piece of each of them where they lie.
//! 6. **Order:** the loop of positive area is the outer contour and comes first, the holes after it by their first
//!    corner (x, then y). Every loop begins at its lexicographically smallest corner, so the same regions give the
//!    same loops however they were chosen.
//! 7. **Minimum size:** a segment shorter than the minimum size (or within the linear resolution of it) would give an
//!    edge every later operation fails on. Checked here and not in the regions, so a sketch with a tiny piece still
//!    shows its regions; only the feature that uses it fails.
//!
//! A profile is connected and therefore has exactly one outer contour; its loops do not intersect and nest
//! correctly, because they are boundaries of areas of the arrangement. That is the precondition of the planar sheet,
//! which does not check it itself.
//!
//! **Cost:** O(s²) comparisons for s segments of the chosen regions (a profile has few segments), O(s) for tracing
//! and joining, one length per segment.

use std::cmp::Ordering;

use pm_geometry::{CurveEval, unroll};
use pm_naming::Name;
use pm_numerics::{
    Comparison, DisjointSets, LINEAR_RESOLUTION, MIN_FEATURE_FACTOR, Vec3, compare_exact, compare_with_tolerance,
    equal_exact, same_parameter,
};

use crate::error::SketchError;
use crate::loops::{SketchLoop, SketchSegment};
use crate::order::counterclockwise;
use crate::sketch::Sketch;

/// The boundary of connected chosen regions.
///
/// Invariant: `loops[0]` is the outer contour (counterclockwise seen from +z), the further loops are holes
/// (clockwise); the area lies left of every loop; `sources` is sorted by name. Established by
/// [`Sketch::profiles`] and [`Sketch::walls`].
#[derive(Clone, Debug)]
pub struct SketchProfile {
    /// The outer contour first, then the holes.
    pub loops: Vec<SketchLoop>,
    /// What the profile is made of, sorted by name, as the sources of the names of the caps: the regions it consists
    /// of; for a wall the regions and entities whose contours it thickens.
    pub sources: Vec<Name>,
}

/// A segment of a region with the corners at its start and end; both empty on a closed curve without corners.
#[derive(Clone)]
struct Piece {
    segment: SketchSegment,
    start: Option<Vec3>,
    end: Option<Vec3>,
}

/// True if `a` and `b` are the same edge passed in opposite directions.
fn opposite(a: &SketchSegment, b: &SketchSegment) -> bool {
    let same = |x: f64, y: f64| {
        compare_exact(
            x,
            y,
            "ends of segments of one arrangement: the same edge has the same numbers in both regions",
        ) == Ordering::Equal
    };
    a.entity == b.entity && a.curve == b.curve && same(a.t0, b.t0) && same(a.t1, b.t1) && a.reversed != b.reversed
}

/// The pieces of the loops of an area, each with the corners at its ends.
fn pieces(loops: &[SketchLoop]) -> Vec<Piece> {
    let mut out = Vec::new();
    for lane in loops {
        let n = lane.segments.len();
        for (i, segment) in lane.segments.iter().enumerate() {
            out.push(Piece {
                segment: segment.clone(),
                start: lane.corners.get(i).copied(),
                end: lane.corners.get((i + 1) % n).copied(),
            });
        }
    }
    out
}

impl Sketch {
    /// Joins neighbouring regions among `regions` into profiles; their common boundary goes. Per profile the loops of
    /// pieces of entities with their corners, in the coordinates of the sketch (see the module). Sorted by the smallest
    /// name of their regions.
    ///
    /// # Errors
    /// [`SketchError::Unknown`] if a name is no region of this sketch; [`SketchError::BelowMinimumSize`] with the
    /// entities of the segments shorter than the minimum size; those of [`Sketch::regions`].
    ///
    /// # Cost
    /// See the module, plus [`Sketch::regions`].
    pub fn profiles(&self, regions: &[Name]) -> Result<Vec<SketchProfile>, SketchError> {
        let all = self.regions()?;
        let mut chosen: Vec<usize> = Vec::new();
        for name in regions {
            let i = all
                .iter()
                .position(|r| &r.name == name)
                .ok_or_else(|| SketchError::Unknown(name.clone()))?;
            chosen.push(i);
        }
        chosen.sort();
        chosen.dedup();
        let areas: Vec<&[SketchLoop]> = chosen.iter().map(|&i| all[i].loops.as_slice()).collect();
        let mut profiles = Vec::new();
        for JoinedAreas { loops, members } in joined_areas(&areas)? {
            below_minimum_size(loops.iter().flat_map(|l| &l.segments))?;
            let mut names: Vec<Name> = members.iter().map(|&m| all[chosen[m]].name.clone()).collect();
            names.sort();
            profiles.push(SketchProfile { loops, sources: names });
        }
        profiles.sort_by(|a, b| a.sources[0].cmp(&b.sources[0]));
        Ok(profiles)
    }
}

/// Areas of one arrangement joined into one profile ([`joined_areas`]).
///
/// Invariant: `loops` holds the outer contour first and the holes after it in their order (steps 4 to 6 of the
/// module); `members` is ascending and not empty. Established by [`joined_areas`].
pub(crate) struct JoinedAreas {
    /// The loops of the joined boundary.
    pub(crate) loops: Vec<SketchLoop>,
    /// The indices of the areas joined, into the areas given to [`joined_areas`].
    pub(crate) members: Vec<usize>,
}

/// Steps 2 to 6 of the module: the areas given by their loops (each the loops of an area of one arrangement, outer
/// contour first) joined into profiles where they share an edge, their common edges gone and consecutive pieces of
/// one curve joined. Per profile its loops, the outer contour first and the holes ordered, and the indices of the
/// areas it consists of, ascending ([`JoinedAreas`]).
///
/// # Preconditions
/// The areas are areas of one arrangement ([`crate::regions::Area`]), each given once.
///
/// # Errors
/// [`SketchError::IntersectionFailed`] where segments that begin at one corner cannot be ordered;
/// [`SketchError::Degenerate`] for a curve whose area does not converge.
///
/// # Cost
/// O(s²) comparisons for the s segments of the areas, O(s) for tracing and joining.
pub(crate) fn joined_areas(areas: &[&[SketchLoop]]) -> Result<Vec<JoinedAreas>, SketchError> {
    let pieces_of: Vec<Vec<Piece>> = areas.iter().map(|loops| pieces(loops)).collect();
    let mut sets = DisjointSets::new(areas.len());
    for a in 0..areas.len() {
        for b in a + 1..areas.len() {
            let neighbours = pieces_of[a]
                .iter()
                .any(|x| pieces_of[b].iter().any(|y| opposite(&x.segment, &y.segment)));
            if neighbours {
                sets.union(a, b);
            }
        }
    }
    let mut profiles = Vec::new();
    for members in sets.groups() {
        let mut remaining: Vec<Piece> = Vec::new();
        for &m in &members {
            for p in &pieces_of[m] {
                let shared = members
                    .iter()
                    .filter(|&&o| o != m)
                    .any(|&o| pieces_of[o].iter().any(|q| opposite(&p.segment, &q.segment)));
                if !shared {
                    remaining.push(p.clone());
                }
            }
        }
        let mut loops = trace(remaining)?;
        for lane in &mut loops {
            join(lane);
            rotate(lane);
        }
        // A connected profile has exactly one outer contour, of positive area, and its holes have negative areas: the
        // loop of the largest signed area is the outer contour.
        let areas = loops
            .iter()
            .map(SketchLoop::signed_area)
            .collect::<Result<Vec<f64>, _>>()?;
        let outer = (1..loops.len()).fold(0, |best, k| {
            match compare_exact(
                areas[k],
                areas[best],
                "the largest of the signed areas of the loops of a profile, the only positive one: never tied",
            ) {
                Ordering::Greater => k,
                Ordering::Less | Ordering::Equal => best,
            }
        });
        assert!(
            compare_exact(
                areas[outer],
                0.0,
                "the signed area of the outer contour, positive by the orientation of the arrangement: checked as the \
                 invariant",
            ) == Ordering::Greater,
            "a connected profile has exactly one outer contour, of positive area; the largest area is {}",
            areas[outer]
        );
        let outer = vec![loops.remove(outer)];
        let mut holes = loops;
        holes.sort_by(|a, b| first_point(a).total_cmp(&first_point(b)));
        let mut members = members;
        members.sort();
        profiles.push(JoinedAreas {
            loops: outer.into_iter().chain(holes).collect(),
            members,
        });
    }
    Ok(profiles)
}

/// Step 7: checks that every one of `segments` is surely longer than the minimum size, [`MIN_FEATURE_FACTOR`] times the
/// linear resolution: a length within the linear resolution of it does not surely reach it, and fails as below it.
///
/// # Errors
/// [`SketchError::BelowMinimumSize`] with every entity a short segment lies on, sorted, each once;
/// [`SketchError::Degenerate`] for a curve whose length does not converge.
///
/// # Cost
/// A length per segment.
pub(crate) fn below_minimum_size<'a>(segments: impl Iterator<Item = &'a SketchSegment>) -> Result<(), SketchError> {
    let minimum = MIN_FEATURE_FACTOR * LINEAR_RESOLUTION;
    let mut short: Vec<Name> = Vec::new();
    for segment in segments {
        match compare_with_tolerance(segment.length()?, minimum, LINEAR_RESOLUTION) {
            Comparison::Less | Comparison::Within => short.extend(segment.entities().cloned()),
            Comparison::Greater => {}
        }
    }
    if short.is_empty() {
        return Ok(());
    }
    short.sort();
    short.dedup();
    Err(SketchError::BelowMinimumSize(short))
}

/// Step 4: the loops the pieces form at their corners.
fn trace(pieces: Vec<Piece>) -> Result<Vec<SketchLoop>, SketchError> {
    let mut used = vec![false; pieces.len()];
    let mut loops = Vec::new();
    for first in 0..pieces.len() {
        if used[first] {
            continue;
        }
        used[first] = true;
        if pieces[first].start.is_none() {
            loops.push(SketchLoop {
                segments: vec![pieces[first].segment.clone()],
                corners: Vec::new(),
            });
            continue;
        }
        let mut lane = vec![first];
        loop {
            let current = &pieces[*lane.last().expect("a loop has a piece")];
            let corner = current.end.expect("a piece with a start corner has an end corner");
            let candidates: Vec<usize> = (0..pieces.len())
                .filter(|&k| {
                    equal_exact(
                        &pieces[k].start,
                        &Some(corner),
                        "corners of pieces, copies of the position of one point where they meet",
                    ) && (k == first || !used[k])
                })
                .collect();
            let next = match candidates.as_slice() {
                [] => panic!("the boundary of regions is closed at every corner"),
                [only] => *only,
                _ => {
                    let mut departures = vec![current.segment.return_departure()];
                    departures.extend(candidates.iter().map(|&k| pieces[k].segment.departure()));
                    let order = counterclockwise(&departures).map_err(|(i, j)| {
                        let entity = |x: usize| {
                            if x == 0 {
                                current.segment.entity.clone()
                            } else {
                                pieces[candidates[x - 1]].segment.entity.clone()
                            }
                        };
                        SketchError::IntersectionFailed {
                            a: entity(i),
                            b: entity(j),
                        }
                    })?;
                    let at = order
                        .iter()
                        .position(|&x| x == 0)
                        .expect("the arriving piece is ordered");
                    candidates[order[(at + order.len() - 1) % order.len()] - 1]
                }
            };
            if next == first {
                break;
            }
            used[next] = true;
            lane.push(next);
        }
        loops.push(SketchLoop {
            segments: lane.iter().map(|&k| pieces[k].segment.clone()).collect(),
            corners: lane.iter().map(|&k| pieces[k].start.expect("a corner")).collect(),
        });
    }
    Ok(loops)
}

/// True if segment `b` continues `a` on the same curve of the same entity in the same direction, their ranges meeting
/// (for a closed curve up to a multiple of the period).
fn continues(a: &SketchSegment, b: &SketchSegment) -> bool {
    if a.entity != b.entity || a.curve != b.curve || a.reversed != b.reversed {
        return false;
    }
    let (end, start) = if a.reversed { (a.t0, b.t1) } else { (a.t1, b.t0) };
    let start = match a.curve.period() {
        Some(p) => unroll(start, end, p),
        None => start,
    };
    same_parameter(end, start)
}

/// `a` followed by `b` as one segment, with the pieces of the other entities of both: an entity lying on both keeps
/// a piece from each.
fn joined(a: &SketchSegment, b: &SketchSegment) -> SketchSegment {
    let length = b.t1 - b.t0;
    let (t0, t1) = if a.reversed {
        (a.t0 - length, a.t1)
    } else {
        (a.t0, a.t1 + length)
    };
    let others = a.others.iter().chain(&b.others).cloned().collect();
    SketchSegment {
        t0,
        t1,
        others,
        ..a.clone()
    }
}

/// Step 5: joins consecutive segments of the same entity at corners where no other segment of the loop begins. A loop
/// that is one segment all the way around a closed curve has no corner; one that leaves a crossing of a closed curve with
/// itself and comes back to it keeps that corner.
fn join(lane: &mut SketchLoop) {
    let mut i = 0;
    while lane.segments.len() > 1 && i < lane.segments.len() {
        let next = (i + 1) % lane.segments.len();
        let alone = lane.corners.is_empty()
            || lane
                .corners
                .iter()
                .filter(|&&c| {
                    equal_exact(
                        &c,
                        &lane.corners[next],
                        "corners of pieces, copies of the position of one point where they meet",
                    )
                })
                .count()
                == 1;
        if alone && continues(&lane.segments[i], &lane.segments[next]) {
            let one = joined(&lane.segments[i], &lane.segments[next]);
            lane.segments[i] = one;
            lane.segments.remove(next);
            lane.corners.remove(next);
            if next < i {
                i -= 1;
            }
        } else {
            i += 1;
        }
    }
    if let [all] = lane.segments.as_slice()
        && continues(all, all)
    {
        lane.corners.clear();
    }
}

/// Step 6: lets the loop begin at its lexicographically smallest corner.
fn rotate(lane: &mut SketchLoop) {
    let Some(smallest) = (0..lane.corners.len()).min_by(|&a, &b| lane.corners[a].total_cmp(&lane.corners[b])) else {
        return;
    };
    lane.corners.rotate_left(smallest);
    lane.segments.rotate_left(smallest);
}

/// The first corner, or the start of the only segment of a loop without corners.
fn first_point(lane: &SketchLoop) -> Vec3 {
    match lane.corners.first() {
        Some(&c) => c,
        None => {
            let s = &lane.segments[0];
            s.curve.eval(s.start_parameter())
        }
    }
}
