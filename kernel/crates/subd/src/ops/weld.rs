//! Weld and Weld by distance: vertices become one. The weld of groups of vertices is the one function Stitch and
//! Collapse use as well.

use std::collections::BTreeMap;

use pm_numerics::{Comparison, DisjointSets, Vec3, compare_with_tolerance, total_order_key};

use crate::builder::CageBuilder;
use crate::cage::{Cage, Elements};
use crate::error::{CageError, Parameter};
use crate::ids::CageVertexId;
use crate::ops::support::{distinct, require_vertices, tidied, unchanged};
use crate::ops::{Outcome, size};
use crate::source::GeometrySource;

/// The fewest distinct vertices a weld joins: one vertex is already one.
const WELD_MIN_VERTICES: usize = 2;

/// Where the vertex a weld makes lies.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum WeldTarget {
    /// At the position of the first vertex of the list; the first vertex is the one that remains.
    First,
    /// At the position of the last vertex of the list; the last vertex is the one that remains.
    Last,
    /// At the centroid of the vertices; the first vertex of the list is the one that remains.
    Centre,
}

/// The parameters of the tool Weld: the given vertices become one.
///
/// The vertex that remains keeps its handle, its number and its tags; it is a corner if any of the welded vertices was
/// one. The edges of the others go to it: two edges that then join the same two vertices become one edge, with the
/// smaller number and the sharper tag.
///
/// # Under symmetry
///
/// Carried ([`SymmetryClass::Carried`](crate::SymmetryClass::Carried)): it runs on the expanded cage with its elements
/// and geometry carried into the frame of the first element it names. The position of a vertex it makes is that of a
/// vertex it names or a point between named vertices, so nothing is displaced.
#[derive(Clone, Debug, PartialEq)]
pub struct WeldParameters {
    /// The vertices to weld, in the order that decides which one is the first and which the last; repeats count once.
    /// At least two distinct vertices of the cage.
    pub vertices: Vec<CageVertexId>,
    /// Where the vertex that remains lies.
    pub target: WeldTarget,
}

/// The parameters of the tool Weld by distance: the given vertices that are closer than a distance become one, group by
/// group.
///
/// Two vertices are in one group if their distance is at most `distance`, or if a chain of vertices of the selection
/// joins them in steps of at most `distance` (the groups are transitive). Each group of two or more vertices is welded
/// at its centroid; the vertex that remains is the one that comes first in the list.
///
/// # Under symmetry
///
/// Carried ([`SymmetryClass::Carried`](crate::SymmetryClass::Carried)): it runs on the expanded cage with its elements
/// and geometry carried into the frame of the first element it names. The position of a vertex it makes is that of a
/// vertex it names or a point between named vertices, so nothing is displaced.
#[derive(Clone, Debug, PartialEq)]
pub struct WeldByDistanceParameters {
    /// The vertices to look at, in the order that decides which vertex of a group remains; repeats count once.
    pub vertices: Vec<CageVertexId>,
    /// The distance within which two vertices are one, in millimetres; above the linear resolution.
    pub distance: f64,
}

/// A set of vertices that become one: the survivor stays, the others are welded to it, and it is put at `position`.
#[derive(Clone, Debug)]
pub(crate) struct WeldGroup {
    /// The vertex that remains.
    pub survivor: CageVertexId,
    /// All vertices of the group, the survivor included, each once.
    pub members: Vec<CageVertexId>,
    /// Where the survivor is put.
    pub position: Vec3,
}

/// Welds disjoint groups of vertices, each to its survivor, and removes what the weld leaves behind: faces with fewer
/// than three distinct vertices, double edges, and vertices left with two edges inside the surface.
///
/// The survivor of a group is a corner if any member was one, and lies at the position of the group. The survivors
/// that still exist are selected. A component that is left as faces on the same vertices (two triangles back to back)
/// has no vertex with more than two edges, and so disappears altogether.
///
/// # Parameters
/// - `cage`: the cage.
/// - `groups`: the groups; no vertex is in two groups.
///
/// # Errors
/// [`CageError::NotManifold`] if the weld makes an edge with three faces, the faces around a survivor fall into
/// several fans, or a face visits a survivor twice; [`CageError::Orientation`] if it makes two faces run through an
/// edge the same way; [`CageError::ValenceTooHigh`] if a survivor gets too many edges.
pub(crate) fn weld_groups(cage: &Cage, groups: &[WeldGroup]) -> Result<Outcome, CageError> {
    let mut builder = CageBuilder::new(cage);
    let mut map = BTreeMap::new();
    for group in groups {
        let corner = group.members.iter().any(|&m| cage.vertex(m).is_corner());
        builder.set_position(group.survivor, group.position);
        builder.set_corner(group.survivor, corner);
        for &member in &group.members {
            if member != group.survivor {
                map.insert(member, group.survivor);
            }
        }
    }
    builder.merge_vertices(&map);
    let selection = Elements {
        vertices: groups.iter().map(|group| group.survivor).collect(),
        ..Elements::default()
    };
    tidied(builder.finish(), selection)
}

/// Runs the tool Weld: the given vertices become one.
///
/// # Parameters
/// - `cage`: the cage.
/// - `parameters`: the vertices and where the vertex that remains lies.
/// - `_context`: the geometry of other features, which the tool does not use.
///
/// # Preconditions
/// The cage holds the vertices.
///
/// # Errors
/// [`CageError::TooFewElements`] for fewer than two distinct vertices; [`CageError::NotManifold`] if the weld would
/// leave the cage without a manifold surface: an edge would get three faces, the faces around the vertex would fall into
/// several fans (two boundary vertices that do not share a face cannot be welded one by one: stitch their chains),
/// or a face would visit it twice. The frozen vertices are handled by [`Cage::apply`](crate::Cage::apply). A component
/// that is left as faces on the same vertices disappears (see [`weld_groups`]).
///
/// # Cost
/// O(elements log elements) in the cage, whatever the number of vertices.
pub(crate) fn run(
    cage: &Cage,
    parameters: &WeldParameters,
    _context: &dyn GeometrySource,
) -> Result<Outcome, CageError> {
    require_vertices(cage, &parameters.vertices);
    let vertices = distinct(&parameters.vertices);
    if vertices.len() < WELD_MIN_VERTICES {
        return Err(CageError::TooFewElements {
            needed: WELD_MIN_VERTICES,
        });
    }
    let (first, last) = (vertices[0], vertices[vertices.len() - 1]);
    let (survivor, position) = match parameters.target {
        WeldTarget::First => (first, cage.vertex(first).position()),
        WeldTarget::Last => (last, cage.vertex(last).position()),
        WeldTarget::Centre => (
            first,
            Vec3::centroid(vertices.iter().map(|&v| cage.vertex(v).position())),
        ),
    };
    weld_groups(
        cage,
        &[WeldGroup {
            survivor,
            members: vertices,
            position,
        }],
    )
}

/// Runs the tool Weld by distance: the groups of selected vertices that are closer than the distance are welded at
/// their centroids. If no two vertices are that close, the cage is returned as it is.
///
/// # Parameters
/// - `cage`: the cage.
/// - `parameters`: the vertices to look at and the distance.
/// - `_context`: the geometry of other features, which the tool does not use.
///
/// # Preconditions
/// The cage holds the vertices.
///
/// # Errors
/// [`CageError::SizeNotPositive`] with [`Parameter::Distance`] if the distance is not a finite number above the linear
/// resolution; [`CageError::NotManifold`] as for [`WeldParameters`]: welding all vertices of a seam closes it, welding
/// the vertices of one side of it only does not.
///
/// # Cost
/// O(n log n + n k) for n vertices of which k lie within the distance of the next ones along the x axis, then the cost
/// of the weld.
pub(crate) fn run_by_distance(
    cage: &Cage,
    parameters: &WeldByDistanceParameters,
    _context: &dyn GeometrySource,
) -> Result<Outcome, CageError> {
    let distance = size(parameters.distance, Parameter::Distance)?;
    require_vertices(cage, &parameters.vertices);
    let vertices = distinct(&parameters.vertices);
    let points: Vec<Vec3> = vertices.iter().map(|&v| cage.vertex(v).position()).collect();
    // Along the x axis, a vertex is looked at together with those that follow it within the distance in x only.
    let mut order: Vec<usize> = (0..vertices.len()).collect();
    order.sort_by_key(|&i| (total_order_key(points[i].x), i));
    let mut sets = DisjointSets::new(vertices.len());
    for (rank, &i) in order.iter().enumerate() {
        for &j in &order[rank + 1..] {
            if compare_with_tolerance(points[j].x, points[i].x, distance) == Comparison::Greater {
                break;
            }
            if points[i].coincides(points[j], distance) {
                sets.union(i, j);
            }
        }
    }
    let groups: Vec<WeldGroup> = sets
        .groups()
        .into_iter()
        .filter(|members| members.len() > 1)
        .map(|members| WeldGroup {
            survivor: vertices[members[0]],
            position: Vec3::centroid(members.iter().map(|&m| points[m])),
            members: members.iter().map(|&m| vertices[m]).collect(),
        })
        .collect();
    if groups.is_empty() {
        return Ok(unchanged(cage));
    }
    weld_groups(cage, &groups)
}
