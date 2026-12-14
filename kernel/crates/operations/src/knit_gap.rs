//! The tolerance of a knit of its own, its gap control ([`crate::OperationsWorld::knit`]): what lies within it counts as
//! lying on each other.
//!
//! **The rule.** Every boundary edge of the sheets, and every vertex on one, takes part with at least half the
//! tolerance, so that two of them within the tolerance of each other meet by the sum of their tolerances, as everywhere
//! in the kernel ([`loosened`]). A boundary edge no longer than the tolerance is no edge at it: it lies within the
//! tolerance of one point, and it collapses into its start before anything is sewn (the sliver a fill leaves where it
//! closes a gap between two ends of its boundary). After the knit, every edge and vertex so raised carries what it had,
//! or what its geometry needs where that is more ([`tightened`]): an edge joined across a gap the gap, an edge that
//! stayed boundary its own tolerance again.
//!
//! | Two boundary objects of different sheets | Without a tolerance of its own | With the tolerance t |
//! |---|---|---|
//! | within the sum of their own tolerances | on each other | on each other |
//! | farther apart than that, within t | apart | on each other, joined; the gap their tolerance |
//! | farther apart than t | apart | apart |

use std::cmp::Ordering;
use std::collections::{BTreeMap, BTreeSet};

use pm_analysis::prelude::*;
use pm_geometry::CurveEval;
use pm_numerics::{
    Comparison, LINEAR_RESOLUTION, MAX_LOCAL_TOL, compare_exact, compare_with_tolerance, exceeds_local_tolerance,
    larger_tolerance,
};
use pm_topology::{BodyId, EdgeId, VertexId, World};

use crate::knit::KnitError;

/// The share of the tolerance of a knit each boundary object takes part with: a half, so that two of them meet within
/// the sum, the whole tolerance. From the rule of the sum of tolerances.
const SHARE: f64 = 0.5;

/// The largest tolerance of a knit of its own: two boundary objects within it of each other, each raised to [`SHARE`]
/// of it, merge into one whose tolerance covers the other's ball, its share plus their distance, at most (1 + SHARE)
/// times the tolerance; at this bound that stays within [`MAX_LOCAL_TOL`], the bound of every stored tolerance.
pub const MAX_KNIT_TOLERANCE: f64 = MAX_LOCAL_TOL / (1.0 + SHARE);

/// What [`loosened`] raised, for [`tightened`] to set back.
///
/// Invariant: `edges` and `vertices` hold the stored tolerances of the objects raised, before; `before` every edge the
/// sheets had after the collapses. Established by [`loosened`].
#[derive(Clone, Debug, Default)]
pub(crate) struct Loosened {
    edges: BTreeMap<EdgeId, f64>,
    vertices: BTreeMap<VertexId, f64>,
    before: BTreeSet<EdgeId>,
}

/// Prepares the sheets `sheets` of `world` for a knit with the tolerance `tolerance` (see the module): collapses the
/// boundary edges no longer than it, and raises the tolerance of every other boundary edge and every vertex on one to
/// at least half of it.
///
/// # Preconditions
/// The sheets are sheets of `world`; `tolerance` is above 0 and at most [`MAX_KNIT_TOLERANCE`].
///
/// # Errors
/// [`KnitError::ToleranceExceeded`] where the vertex a collapse leaves would need more than [`MAX_LOCAL_TOL`].
///
/// # Cost
/// Per boundary edge its length and two writes, per collapse O(length of its loop).
pub(crate) fn loosened(world: &mut World, sheets: &[BodyId], tolerance: f64) -> Result<Loosened, KnitError> {
    assert!(
        compare_exact(tolerance, 0.0, "a tolerance as given, checked as the precondition") == Ordering::Greater
            && compare_exact(
                tolerance,
                MAX_KNIT_TOLERANCE,
                "a tolerance as given against its bound, a contract"
            ) != Ordering::Greater,
        "the tolerance of a knit lies in (0, {MAX_KNIT_TOLERANCE}], got {tolerance}"
    );
    let boundary = |world: &World| -> Vec<EdgeId> {
        sheets
            .iter()
            .flat_map(|&sheet| world.body(sheet).edges())
            .filter(|e| e.lanes().count() == 1)
            .map(|e| e.id())
            .collect()
    };
    for edge in boundary(world) {
        let e = world.edge(edge);
        let (Some(start), Some(end)) = (e.start(), e.end()) else {
            continue;
        };
        let lane = e.lanes().next().expect("a boundary edge has a lane");
        let alone = lane.r#loop().lanes().count() < 2;
        let Ok(length) = e.curve().length(e.t0(), e.t1()) else {
            continue;
        };
        // No longer than the tolerance at the linear resolution, the resolution of a length.
        let short = match compare_with_tolerance(length, tolerance, LINEAR_RESOLUTION) {
            Comparison::Less | Comparison::Within => true,
            Comparison::Greater => false,
        };
        if start.id() == end.id() || alone || !short {
            continue;
        }
        // The start now holds the points that lay at the end, which lay within its tolerance of the end.
        let tol = larger_tolerance(start.tolerance(), end.tolerance() + length);
        if exceeds_local_tolerance(tol) {
            return Err(KnitError::ToleranceExceeded(start.point(), tol));
        }
        world.collapse_edge(edge, tol);
    }
    let half = SHARE * tolerance;
    let mut loose = Loosened::default();
    for edge in boundary(world) {
        let e = world.edge(edge);
        let vertices: Vec<VertexId> = e.vertices().map(|v| v.id()).collect();
        let had = e.tolerance();
        loose.edges.insert(edge, had);
        world.edge_mut(edge).set_tol(larger_tolerance(had, half));
        for vertex in vertices {
            let had = world.vertex(vertex).tolerance();
            loose.vertices.entry(vertex).or_insert(had);
            world.vertex_mut(vertex).raise_tol(half);
        }
    }
    loose.before = sheets
        .iter()
        .flat_map(|&sheet| world.body(sheet).edges())
        .map(|e| e.id())
        .collect();
    Ok(loose)
}

/// Sets back the tolerances [`loosened`] raised, on the body `body` the knit left: every edge raised, and every piece of
/// one (an edge new in the knit), carries what it had (a piece the floor of the tolerances) or what its geometry
/// deviates ([`AnalysisEdgeRef::deviation`]), whichever is more; every vertex raised likewise
/// ([`AnalysisVertexRef::deviation`]).
///
/// # Errors
/// [`KnitError::ToleranceExceeded`] where a deviation lies above [`MAX_LOCAL_TOL`].
///
/// # Cost
/// Per edge of the body raised or new a few evaluations per lane and span; per vertex raised two per edge at it.
pub(crate) fn tightened(world: &mut World, body: BodyId, loose: &Loosened) -> Result<(), KnitError> {
    let edges: Vec<(EdgeId, f64)> = world
        .body(body)
        .edges()
        .filter_map(|e| match loose.edges.get(&e.id()) {
            Some(&had) => Some((e.id(), had)),
            None if !loose.before.contains(&e.id()) => Some((e.id(), LINEAR_RESOLUTION)),
            None => None,
        })
        .collect();
    for (edge, had) in edges {
        let e = world.edge(edge);
        let deviation = e.deviation();
        if exceeds_local_tolerance(deviation) {
            return Err(KnitError::ToleranceExceeded(e.curve().eval(e.t0()), deviation));
        }
        world.edge_mut(edge).set_tol(larger_tolerance(had, deviation));
    }
    for (&vertex, &had) in &loose.vertices {
        if world.vertices().try_get(vertex).is_none() {
            continue;
        }
        let v = world.vertex(vertex);
        let deviation = v.deviation();
        if exceeds_local_tolerance(deviation) {
            return Err(KnitError::ToleranceExceeded(v.point(), deviation));
        }
        world.vertex_mut(vertex).set_tol(larger_tolerance(had, deviation));
    }
    Ok(())
}
