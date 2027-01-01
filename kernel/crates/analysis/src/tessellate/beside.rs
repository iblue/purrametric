//! Lanes of a face that run beside each other closer than the chord of its boundary: two curves that touch in a point,
//! that leave a vertex in one direction, or that bound a gap thinner than the chord.
//!
//! The polygon of a curve lies within the chord of it, on either side. Where two curves lie farther apart, their
//! polygons do not cross. Closer than that they may, however fine the chord: beside a point where two curves touch
//! there is always a place where they lie closer still. There both polygons get their corners at matching places: every
//! sample of one curve has one of the other across from it. The sides between two such pairs do not cross where the
//! curves do not. Two samples across from each other within the tolerances of their edges are one point of the face:
//! there the curves are one, whatever side of each other they lie on, and nothing lies between them.
//!
//! | Polygons of a face | Next ([`Sampling::finer`]) |
//! |---|---|
//! | do not cross | the face stays as it is |
//! | cross, its lanes not matched | its lanes matched, at the same chord |
//! | cross, its lanes matched | half the chord, its lanes matched |
//! | cross at [`FINEST_BOUNDARY_CHORD`](super::FINEST_BOUNDARY_CHORD), its lanes matched | the face is not valid |

use std::cmp::Ordering;
use std::collections::{BTreeMap, BTreeSet};
use std::sync::Arc;

use pm_geometric_algorithms::PreparedCurve;
use pm_geometry::CurveEval;
use pm_numerics::{LINEAR_RESOLUTION, compare_exact, larger_exact, same_parameter};
use pm_topology::{EdgeId, EdgeRef, FaceId, FaceRef, World};

use super::{finer_boundary_chord, invalid_face};

/// How many chords apart two lanes of a face are matched. Their polygons lie within a chord each, so beyond two chords
/// they do not cross; twice that lets the sides that lead out of the matched stretch part before they are on their own.
const BESIDE_CHORDS: f64 = 4.0;

/// The largest sine of the angle between two curves that run beside each other: 0.25, about 14°. At a larger angle they
/// cross or meet at a corner, where the foot of a sample wanders towards the corner from curve to curve. Together with
/// [`MATCH_SHIFT`] it ends the matching: the foot of a foot lies no farther from its sample than this part of the
/// distance.
const BESIDE_SINE: f64 = 0.25;

/// How far along its curve, as a part of the distance between the curves, a sample may lie from the place across from
/// another and still match it: a quarter. The sides between two pairs so skewed do not cross. At least [`BESIDE_SINE`].
const MATCH_SHIFT: f64 = 0.25;

/// The samples of edges: per edge its parameters, ascending from t0 to t1.
pub(crate) type Samples = BTreeMap<EdgeId, Arc<[f64]>>;

/// How a face samples its boundary (see the module).
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct Sampling {
    /// The chord at which its edges are sampled by their curves.
    pub(crate) chord: f64,
    /// Whether its lanes that run beside each other have their samples at matching places.
    pub(crate) matched: bool,
}

impl Sampling {
    /// The sampling at `chord` alone, with which every face begins.
    pub(crate) fn at(chord: f64) -> Sampling {
        Sampling { chord, matched: false }
    }

    /// The next sampling for `face`, whose polygons crossed with this one (see the module).
    ///
    /// # Preconditions
    /// The face is valid: its polygons do not cross at the finest chord with its lanes matched. Otherwise
    /// [`pm_errors::BugKind::Inconsistent`] is raised with the face.
    pub(crate) fn finer(self, face: FaceRef<'_>) -> Sampling {
        if !self.matched {
            return Sampling { matched: true, ..self };
        }
        let chord = finer_boundary_chord(self.chord)
            .unwrap_or_else(|| invalid_face(face, format!("its loops cross at a chord of {}", self.chord)));
        Sampling { chord, matched: true }
    }
}

/// Adds to `samples` what the faces `asking` need to have their lanes matched, those among them whose entry in `of`
/// says so, and every face of `of` with matched lanes at an edge that gets a sample by that, until all are matched.
///
/// # Preconditions
/// `samples` holds the edges of every face with matched lanes.
///
/// # Returns
/// The edges with new samples.
///
/// # Cost
/// That of [`missing_matches`] per face asking, again for every face at an edge that changed; nothing for a face whose
/// lanes are not matched.
pub(crate) fn match_lanes(
    world: &World,
    of: &BTreeMap<FaceId, Sampling>,
    asking: impl IntoIterator<Item = FaceId>,
    samples: &mut Samples,
) -> BTreeSet<EdgeId> {
    let matched = |f: &FaceId| of.get(f).is_some_and(|sampling| sampling.matched);
    let mut ask: BTreeSet<FaceId> = asking.into_iter().filter(matched).collect();
    let mut changed = BTreeSet::new();
    while let Some(f) = ask.pop_first() {
        let mut missing: BTreeMap<EdgeId, Vec<f64>> = BTreeMap::new();
        for (e, t) in missing_matches(world.face(f), of[&f].chord, samples) {
            missing.entry(e).or_default().push(t);
        }
        for (e, ts) in missing {
            let more = with_samples(&samples[&e], &ts);
            if Arc::ptr_eq(&more, &samples[&e]) {
                continue;
            }
            samples.insert(e, more);
            changed.insert(e);
            ask.extend(world.edge(e).faces().map(|at| at.id()).filter(matched));
        }
    }
    changed
}

/// The samples the edges of `face` lack to be matched at the chord `chord`: per sample of an edge that lies within
/// [`BESIDE_CHORDS`] chords beside another edge of the face, the place across from it on that edge, where the edge has
/// no sample within [`MATCH_SHIFT`] of the distance or the linear resolution of it. A foot at an end of the edge is the
/// sample there, including a projected point inside the tolerance of its vertex.
///
/// An edge that comes close to itself is not matched with itself.
///
/// # Cost
/// Per pair of edges of the face whose boxes lie so close an evaluation per sample, and a projection per sample in the
/// box of the other.
fn missing_matches(face: FaceRef<'_>, chord: f64, samples: &Samples) -> Vec<(EdgeId, f64)> {
    let reach = BESIDE_CHORDS * chord;
    let ids: BTreeSet<EdgeId> = face.lanes().map(|lane| lane.edge().id()).collect();
    let edges: Vec<EdgeRef<'_>> = ids.iter().map(|&e| face.world().edge(e)).collect();
    let boxes: Vec<_> = edges.iter().map(|e| e.space_box()).collect();
    let mut missing = Vec::new();
    for (onto, beside) in boxes.iter().enumerate() {
        let near = beside.expanded(reach);
        let other = edges[onto];
        let mut prepared: Option<PreparedCurve> = None;
        for (k, edge) in edges.iter().enumerate() {
            if k == onto || !boxes[k].intersects(&near) {
                continue;
            }
            for &t in samples[&edge.id()].iter() {
                let p = edge.curve().eval(t);
                if !near.contains(p) {
                    continue;
                }
                let curve = prepared.get_or_insert_with(|| PreparedCurve::new(other.curve(), other.t0(), other.t1()));
                let (s, apart) = curve.project(p);
                if runs_beside(*edge, t, other, s, apart, reach)
                    && !has_sample_near(other, &samples[&other.id()], s, apart)
                    && other.vertex_at(s).is_none()
                {
                    missing.push((other.id(), s));
                }
            }
        }
    }
    missing
}

/// Whether `edge` at its parameter `t` runs beside `other` at `s`, the foot of its point there, `apart` from it: closer
/// than `reach`, along it within [`BESIDE_SINE`], and with the foot inside the edge.
///
/// # Cost
/// The tangents of both curves.
fn runs_beside(edge: EdgeRef<'_>, t: f64, other: EdgeRef<'_>, s: f64, apart: f64, reach: f64) -> bool {
    let is_close = compare_exact(
        apart,
        reach,
        "a distance against the width of the stretch that is matched, a margin of the sampling",
    ) != Ordering::Greater;
    if !is_close || same_parameter(s, other.t0()) || same_parameter(s, other.t1()) {
        return false;
    }
    let directions = (
        edge.curve().derivative(t).normalized(),
        other.curve().derivative(s).normalized(),
    );
    let (Some(a), Some(b)) = directions else {
        return false;
    };
    compare_exact(
        a.cross(b).length(),
        BESIDE_SINE,
        "the sine of an angle against the largest one of two curves beside each other, a margin of the sampling",
    ) != Ordering::Greater
}

/// Whether one of the samples `ts` of `edge` matches the place `s` on it, across from a point `apart` from it.
///
/// # Cost
/// A binary search and two evaluations.
fn has_sample_near(edge: EdgeRef<'_>, ts: &[f64], s: f64, apart: f64) -> bool {
    let shift = larger_exact(
        MATCH_SHIFT * apart,
        LINEAR_RESOLUTION,
        "a margin of the sampling and the least distance of two points, the larger of which is the room of a match",
    );
    let after = ts.partition_point(|&t| {
        compare_exact(
            t,
            s,
            "a sample against a place on the same edge, the two next to it on either side",
        ) == Ordering::Less
    });
    let at = edge.curve().eval(s);
    ts[after.saturating_sub(1)..(after + 1).min(ts.len())]
        .iter()
        .any(|&t| edge.curve().eval(t).coincides(at, shift))
}

/// The samples of an edge with the samples `more` put among them; the same list if it has them all. A sample within the
/// parameter resolution of another is that one.
///
/// # Cost
/// O(samples), and an allocation where the list changes.
pub(crate) fn with_samples(samples: &Arc<[f64]>, more: &[f64]) -> Arc<[f64]> {
    let mut more: Vec<f64> = more.to_vec();
    more.sort_by(|a, b| compare_exact(*a, *b, "parameters of one edge, put in order"));
    more.dedup_by(|a, b| same_parameter(*a, *b));
    let mut merged: Vec<f64> = Vec::with_capacity(samples.len() + more.len());
    let mut added = false;
    let mut next = more.iter().copied().peekable();
    for &t in samples.iter() {
        while let Some(&h) = next.peek() {
            let before = compare_exact(h, t, "parameters of one edge, put in order") == Ordering::Less;
            if !before {
                break;
            }
            next.next();
            if !merged.last().is_some_and(|&last| same_parameter(last, h)) && !same_parameter(h, t) {
                merged.push(h);
                added = true;
            }
        }
        merged.push(t);
    }
    if added { merged.into() } else { Arc::clone(samples) }
}

#[cfg(test)]
mod tests {
    use pm_geometric_algorithms::prelude::*;
    use pm_numerics::Vec2;

    use super::*;
    use crate::FINEST_BOUNDARY_CHORD;
    use crate::tests::square_with_holes_at;

    #[test]
    fn a_face_whose_polygons_cross_matches_its_lanes_before_it_halves_its_chord() {
        let mut world = World::new();
        let face = square_with_holes_at(&mut world, &[Vec2::new(2.0, 2.0)]);
        let face = world.face(face);
        let first = Sampling::at(0.1);
        assert!(!first.matched);
        let second = first.finer(face);
        assert_eq!(
            second,
            Sampling {
                chord: 0.1,
                matched: true
            }
        );
        assert_eq!(
            second.finer(face),
            Sampling {
                chord: 0.05,
                matched: true
            }
        );
    }

    #[test]
    fn a_face_whose_matched_polygons_cross_at_the_finest_chord_is_a_bug() {
        let mut world = World::new();
        let face = square_with_holes_at(&mut world, &[Vec2::new(2.0, 2.0)]);
        let finest = Sampling {
            chord: FINEST_BOUNDARY_CHORD,
            matched: true,
        };
        let bug = pm_errors::Bug::guard(|| finest.finer(world.face(face))).expect_err("no finer chord");
        assert_eq!(bug.kind, pm_errors::BugKind::Inconsistent);
    }

    #[test]
    fn the_samples_of_two_curves_match_where_they_run_beside_each_other_and_only_there() {
        // Two holes of radius 1 with a gap of 0.002 between them, on a line at an angle to the axes.
        let gap = 0.002;
        let away = Vec2::new(pm_numerics::cos(0.5), pm_numerics::sin(0.5)) * (1.0 + gap / 2.0);
        let mut world = World::new();
        let face = square_with_holes_at(&mut world, &[Vec2::new(2.0, 2.0) - away, Vec2::new(2.0, 2.0) + away]);
        let chord = 0.01;
        let edges: Vec<EdgeId> = world.face(face).lanes().map(|lane| lane.edge().id()).collect();
        let mut samples: Samples = edges
            .iter()
            .map(|&e| {
                let (t0, t1) = (world.edge(e).t0(), world.edge(e).t1());
                let n = 40;
                (
                    e,
                    (0..=n).map(|k| t0 + (t1 - t0) * f64::from(k) / f64::from(n)).collect(),
                )
            })
            .collect();
        let before = samples.clone();
        // Not asked for, nothing changes.
        let plain = BTreeMap::from([(face, Sampling::at(chord))]);
        assert!(match_lanes(&world, &plain, [face], &mut samples).is_empty());
        assert_eq!(samples, before);
        let matched = BTreeMap::from([(face, Sampling { chord, matched: true })]);
        let changed = match_lanes(&world, &matched, [face], &mut samples);
        assert_eq!(
            changed,
            edges[4..].iter().copied().collect(),
            "the sides of the square lie far off"
        );
        let [a, b] = [edges[4], edges[5]].map(|e| world.edge(e));
        for (one, other) in [(a, b), (b, a)] {
            for &t in samples[&one.id()].iter() {
                let p = one.curve().eval(t);
                let across = samples[&other.id()]
                    .iter()
                    .map(|&s| other.curve().eval(s).dist(p))
                    .fold(f64::INFINITY, f64::min);
                let (_, apart) = other.curve().project(p, other.t0(), other.t1());
                // Farther apart the angle between the circles is more than that of two curves beside each other.
                if apart <= 0.015 {
                    assert!(
                        across <= apart * (1.0 + MATCH_SHIFT) + LINEAR_RESOLUTION,
                        "{across} against {apart}"
                    );
                }
            }
        }
        let far = before[&a.id()].len() + before[&b.id()].len();
        assert!(
            samples[&a.id()].len() + samples[&b.id()].len() < 2 * far,
            "only beside each other"
        );
        // Matched, they stay as they are.
        let once = samples.clone();
        assert!(match_lanes(&world, &matched, [face], &mut samples).is_empty());
        assert_eq!(samples, once);
    }

    #[test]
    fn matching_a_neighbor_at_a_vertex_does_not_add_a_second_sample_there() {
        use pm_numerics::Vec3;
        use std::f64::consts::TAU;

        // A hole beside the split bottom Edge. Its lowest point projects
        // just beyond the split. The matching margin is one resolution,
        // while the Edge and its Vertex together cover two.
        for sign in [-1.0, 1.0] {
            for (offset, distinct) in [(1.5, false), (3.0, true)] {
                let mut world = World::new();
                let centre = Vec2::new(2.0 + sign * offset * LINEAR_RESOLUTION, 1.0 + 4.0 * LINEAR_RESOLUTION);
                let face = square_with_holes_at(&mut world, &[centre]);
                let bottom = world.face(face).lanes().next().unwrap().edge().id();
                let vertex = world.add_vertex(Vec3::new(2.0, 0.0, 0.0), None, None);
                let right = world.split_edge(bottom, 2.0, vertex).unwrap();
                let samples: Samples = world
                    .face(face)
                    .edges()
                    .map(|edge| {
                        let ts: Arc<[f64]> = if edge.start().is_none() {
                            [0.0, 0.25 * TAU, 0.5 * TAU, 0.75 * TAU, TAU].into()
                        } else {
                            [edge.t0(), edge.t1()].into()
                        };
                        (edge.id(), ts)
                    })
                    .collect();
                let projected = if sign > 0.0 { right } else { bottom };
                let missing = missing_matches(world.face(face), 0.01, &samples);
                assert_eq!(missing.iter().any(|&(e, _)| e == projected), distinct, "{missing:?}");
                assert!(missing.iter().all(|&(e, t)| world.edge(e).vertex_at(t).is_none()));
            }
        }
    }

    #[test]
    fn samples_are_put_in_order_and_one_that_is_there_changes_nothing() {
        let samples: Arc<[f64]> = [0.0, 1.0, 2.0].into();
        assert!(Arc::ptr_eq(&with_samples(&samples, &[]), &samples));
        assert!(Arc::ptr_eq(&with_samples(&samples, &[1.0, 1.0 + 1e-14]), &samples));
        assert_eq!(
            &with_samples(&samples, &[1.5, 0.5, 0.5])[..],
            &[0.0, 0.5, 1.0, 1.5, 2.0]
        );
    }
}
