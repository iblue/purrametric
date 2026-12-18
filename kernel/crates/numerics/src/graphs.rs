//! Bridges, chords, rings and unique paths in multigraphs on the indices 0..n.

use crate::DisjointSets;

/// Which edges of the undirected multigraph on the nodes 0..`nodes` are bridges: edges whose removal disconnects
/// their ends. `edges[i]` holds the two nodes of edge i, or nothing for an edge without nodes (a closed curve on its
/// own), which is never a bridge; neither is a loop (both nodes the same) nor one of several edges between the same
/// two nodes, as parallel edges are told apart by their index. Tarjan's algorithm, iteratively, the nodes and their
/// edges visited in index order.
///
/// # Preconditions
/// Every node of `edges` is < `nodes`.
///
/// # Cost
/// O(nodes + edges) time; the adjacency lists, the discovery times and the stack: O(nodes + edges) memory in a few
/// allocations.
pub fn bridges(nodes: usize, edges: &[Option<(usize, usize)>]) -> Vec<bool> {
    let mut bridge = vec![false; edges.len()];
    visit_tree_edges(nodes, edges, 0..nodes, |_, _, e, is_bridge| bridge[e] = is_bridge);
    bridge
}

/// Collects the disjoint simple cycles of an undirected multigraph. Delete bridges,
/// then keep components with exactly two incident ends at every node. A component
/// with a shared node or a chord has no unambiguous cycle and contributes nothing.
/// Edges without nodes are omitted. Two parallel edges and a self-loop each form
/// a cycle. The first edge of each cycle has its smallest index and runs forward.
///
/// # Returns
/// Per cycle the edge indices and traversal directions, true for forward. Cycles
/// are returned in order of their first edge.
///
/// # Preconditions
/// The incident nodes are below `nodes`.
///
/// # Errors
/// None.
///
/// # Cost
/// O(nodes + edges) time and space, including [`bridges`] and the result.
pub fn simple_rings(nodes: usize, edges: &[Option<(usize, usize)>]) -> Vec<Vec<(usize, bool)>> {
    let mut used = bridges(nodes, edges);
    let mut incidence = vec![Vec::new(); nodes];
    for (i, &edge) in edges.iter().enumerate() {
        if !used[i]
            && let Some((a, b)) = edge
        {
            incidence[a].push((i, true));
            incidence[b].push((i, false));
        }
    }
    let mut rings = Vec::new();
    for first in 0..edges.len() {
        let Some((start, _)) = edges[first] else { continue };
        if used[first] {
            continue;
        }
        let mut ring = Vec::new();
        let (mut i, mut forward) = (first, true);
        while !used[i] {
            used[i] = true;
            ring.push((i, forward));
            let (a, b) = edges[i].expect("an incident edge has ends");
            let at = if forward { b } else { a };
            let [u, v] = incidence[at].as_slice() else {
                break;
            };
            if at == start {
                rings.push(ring);
                break;
            }
            (i, forward) = if u.0 == i { *v } else { *u };
        }
    }
    rings
}

/// A simple path between distinct marked nodes with no marked node in
/// its interior. Return each edge index with its traversal direction
/// (`true` for the listed direction), or `None` if there is no such path.
///
/// Only the first edge needs approval from `accept`. Each eligible edge is
/// queried at most once. The witness is the depth-first path visiting higher
/// edge indices first. An edge joining two marks is traversed backwards.
///
/// # Preconditions
/// Every endpoint indexes `marked`. Approval is independent of traversal direction.
///
/// # Errors
/// Propagates an error from `accept` without considering another witness.
///
/// # Cost
/// O(V + E) storage for V nodes and E edges. Two passes over the incidences,
/// with disjoint-set operations on interior nodes, then at most one linear search.
///
/// # Examples
/// ```
/// use pm_numerics::first_chord;
/// let edges = [(0, 1), (2, 1), (1, 3)];
/// let rim = [true, false, true, false];
/// assert_eq!(first_chord(&edges, &rim, |k| Ok::<_, ()>(k == 0)), Ok(Some(vec![(0, true), (1, false)])));
/// ```
pub fn first_chord<E>(
    edges: &[(usize, usize)],
    marked: &[bool],
    mut accept: impl FnMut(usize) -> Result<bool, E>,
) -> Result<Option<Vec<(usize, bool)>>, E> {
    // All starts into an interior component can reach a distinct terminal
    // exactly when the component touches at least two different terminals.
    let mut interior = DisjointSets::new(marked.len());
    for &(a, b) in edges {
        assert!(
            a < marked.len() && b < marked.len(),
            "both ends of a chord edge belong to the graph"
        );
        if !marked[a] && !marked[b] {
            interior.union(a, b);
        }
    }
    let mut anchor: Vec<_> = marked.iter().enumerate().map(|(i, &m)| m.then_some(i)).collect();
    let mut spans = vec![false; marked.len()];
    for &(a, b) in edges {
        for (start, to) in [(a, b), (b, a)] {
            if marked[start] {
                let root = interior.find(to);
                spans[root] |= *anchor[root].get_or_insert(start) != start;
            }
        }
    }
    for (first, &(a, b)) in edges.iter().enumerate().rev() {
        let (start, to) = if marked[b] { (b, a) } else { (a, b) };
        if !marked[start] || start == to || !spans[interior.find(to)] || !accept(first)? {
            continue;
        }
        let mut chord = vec![(first, start == a)];
        if !marked[to] {
            let mut next = adjacent(marked.len(), edges.iter().copied().enumerate());
            for (neighbours, &terminal) in next.iter_mut().zip(marked) {
                if terminal {
                    neighbours.clear();
                }
            }
            let rest =
                first_path(&next, to, |v| marked[v] && v != start).expect("the component reaches a second marked node");
            chord.extend(rest.into_iter().map(|(u, e)| (e, edges[e].0 == u)));
        }
        return Ok(Some(chord));
    }
    Ok(None)
}

/// The simple paths between two nodes. Established by [`simple_paths`] and [`directed_paths`]. A path visits no node twice.
#[derive(Clone, Debug, Eq, PartialEq)]
pub enum SimplePaths {
    /// The nodes belong to different connected components.
    Disconnected,
    /// Exactly one path. Its edge indices in order from the specified start to the end.
    Unique(Vec<usize>),
    /// At least two paths, possibly differing only by parallel edges.
    Multiple,
}

/// Classifies the simple paths from `start` to `end` in the undirected graph of [`bridges`]. A node has
/// exactly the empty path to itself. An edge without nodes belongs to no path.
///
/// # Parameters
/// - `nodes` is the number of nodes.
/// - `edges` lists the two incident nodes of each edge, or none for an isolated ring.
/// - `start` and `end` specify the ordered pair of nodes to connect.
///
/// # Returns
/// [`SimplePaths::Unique`] with the path in traversal order, [`SimplePaths::Disconnected`] if there
/// is no path, or [`SimplePaths::Multiple`] if the path is ambiguous.
///
/// # Preconditions
/// Both ends and every node of `edges` are below `nodes`.
///
/// # Errors
/// None.
///
/// # Cost
/// O(nodes + edges) time and space. Independent of the number of paths.
///
/// # Examples
/// ```
/// use pm_numerics::{SimplePaths, simple_paths};
/// let edges = [Some((0, 1)), None, Some((1, 2))];
/// assert_eq!(simple_paths(3, &edges, 2, 0), SimplePaths::Unique(vec![2, 0]));
/// ```
pub fn simple_paths(nodes: usize, edges: &[Option<(usize, usize)>], start: usize, end: usize) -> SimplePaths {
    let next = adjacent(
        nodes,
        edges.iter().copied().enumerate().filter_map(|(i, e)| Some((i, e?))),
    );
    paths(&next, start, end)
}

/// Classifies the simple paths from `start` to `end` following the directed arcs in `arcs`.
/// The unique path lists arc indices in traversal order. Parallel arcs give different paths.
/// A node has exactly the empty simple path to itself.
///
/// # Preconditions
/// Both ends of the path and both ends of each arc are below `nodes`.
///
/// # Errors
/// None. Disconnection and multiple paths are values of [`SimplePaths`].
///
/// # Cost
/// O(nodes + arcs) time and space. At most two traversals of each arc.
///
/// # Examples
/// ```
/// use pm_numerics::{SimplePaths, directed_paths};
/// let arcs = [(0, 1), (2, 1), (1, 2)];
/// assert_eq!(directed_paths(3, &arcs, 0, 2), SimplePaths::Unique(vec![0, 2]));
/// ```
pub fn directed_paths(nodes: usize, arcs: &[(usize, usize)], start: usize, end: usize) -> SimplePaths {
    let mut next = vec![Vec::new(); nodes];
    for (i, &(u, v)) in arcs.iter().enumerate() {
        assert!(u < nodes && v < nodes, "both ends of an arc belong to the graph");
        next[u].push((i, v));
    }
    paths(&next, start, end)
}

/// Undirected neighbour lists in edge order. Traverse a self-loop only once.
fn adjacent(nodes: usize, edges: impl Iterator<Item = (usize, (usize, usize))>) -> Vec<Vec<(usize, usize)>> {
    let mut next = vec![Vec::new(); nodes];
    for (i, (a, b)) in edges {
        assert!(
            a < nodes && b < nodes,
            "edge {i} between {a} and {b} names a node beyond the {nodes} nodes"
        );
        next[a].push((i, b));
        if a != b {
            next[b].push((i, a));
        }
    }
    next
}

/// Iterative depth-first path as (node, outgoing edge), taking the last
/// listed neighbour first. A completed subtree cannot lead to a new target.
fn first_path(
    next: &[Vec<(usize, usize)>],
    start: usize,
    target: impl Fn(usize) -> bool,
) -> Option<Vec<(usize, usize)>> {
    let mut visited = vec![false; next.len()];
    let mut stack = vec![(start, next[start].len())];
    visited[start] = true;
    while let Some(&mut (u, ref mut remaining)) = stack.last_mut() {
        if target(u) {
            stack.pop();
            for (node, slot) in &mut stack {
                *slot = next[*node][*slot].0;
            }
            return Some(stack);
        }
        if *remaining == 0 {
            stack.pop();
            continue;
        }
        *remaining -= 1;
        let (_, v) = next[u][*remaining];
        if !visited[v] {
            visited[v] = true;
            stack.push((v, next[v].len()));
        }
    }
    None
}

/// Find one path and look for a detour from a vertex of the path to a later vertex,
/// through off-path vertices alone. Every other simple path supplies such a detour
/// between its first departure and first return. Conversely any such detour suffices.
fn paths(next: &[Vec<(usize, usize)>], start: usize, end: usize) -> SimplePaths {
    let nodes = next.len();
    assert!(start < nodes && end < nodes, "both ends of a path belong to the graph");
    let Some(path) = first_path(next, start, |v| v == end) else {
        return SimplePaths::Disconnected;
    };
    let mut rank = vec![None; nodes];
    for (i, &(u, _)) in path.iter().enumerate() {
        rank[u] = Some(i);
    }
    rank[end] = Some(path.len());

    // Each off-path vertex only needs the earliest departure that reaches it. Every
    // return available from a later departure is also a return for that earlier one.
    let mut stack = Vec::new();
    let mut seen = vec![false; nodes];
    for (i, &(from, step)) in path.iter().enumerate() {
        stack.push(from);
        while let Some(u) = stack.pop() {
            for &(edge, v) in &next[u] {
                if u == from && edge == step {
                    continue;
                }
                if let Some(j) = rank[v] {
                    if j > i {
                        return SimplePaths::Multiple;
                    }
                } else if !seen[v] {
                    seen[v] = true;
                    stack.push(v);
                }
            }
        }
    }
    SimplePaths::Unique(path.into_iter().map(|(_, edge)| edge).collect())
}

/// Visits each tree edge at the return from its child with the child, parent, edge index and whether
/// it is a bridge. Non-tree edges lie on a cycle. Only components reached from `roots` are visited.
fn visit_tree_edges(
    nodes: usize,
    edges: &[Option<(usize, usize)>],
    roots: impl IntoIterator<Item = usize>,
    mut visit: impl FnMut(usize, usize, usize, bool),
) {
    let adjacent = adjacent(
        nodes,
        edges.iter().copied().enumerate().filter_map(|(i, e)| Some((i, e?))),
    );
    let unvisited = usize::MAX;
    let mut discovered = vec![unvisited; nodes];
    let mut low = vec![0; nodes];
    let mut time = 0;
    for root in roots {
        if discovered[root] != unvisited {
            continue;
        }
        discovered[root] = time;
        low[root] = time;
        time += 1;
        let mut stack: Vec<(usize, Option<usize>, usize)> = vec![(root, None, 0)];
        while let Some(top) = stack.last_mut() {
            let (v, parent_edge, next) = *top;
            if next < adjacent[v].len() {
                top.2 += 1;
                let (e, w) = adjacent[v][next];
                if Some(e) == parent_edge {
                    continue;
                }
                if discovered[w] == unvisited {
                    discovered[w] = time;
                    low[w] = time;
                    time += 1;
                    stack.push((w, Some(e), 0));
                } else {
                    low[v] = low[v].min(discovered[w]);
                }
            } else {
                stack.pop();
                if let (Some(e), Some(&(u, _, _))) = (parent_edge, stack.last()) {
                    low[u] = low[u].min(low[v]);
                    visit(v, u, e, low[v] > discovered[u]);
                }
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn rings_keep_orientations_past_hanging_branches_and_bridges() {
        let edges = [
            Some((1, 0)),
            Some((1, 2)),
            Some((2, 0)),
            Some((2, 3)),
            Some((3, 4)),
            Some((3, 4)),
            Some((4, 5)),
            Some((3, 6)),
            Some((6, 6)),
            None,
        ];
        assert_eq!(
            simple_rings(7, &edges),
            vec![
                vec![(0, true), (2, false), (1, false)],
                vec![(4, true), (5, false)],
                vec![(8, true)]
            ]
        );
        let shared = [Some((0, 1)), Some((0, 1)), Some((1, 2)), Some((2, 1))];
        assert!(simple_rings(3, &shared).is_empty());
        assert!(simple_rings(2, &[Some((0, 1)), Some((1, 0)), Some((0, 1))]).is_empty());
        assert!(simple_rings(0, &[None]).is_empty());
    }

    #[test]
    fn chords_match_exhaustive_enumeration_with_every_set_of_admissible_starts() {
        let all: Vec<_> = (0..4).flat_map(|u| (0..u).map(move |v| (u, v))).collect();
        for graph in 0..(1 << all.len()) {
            let edges: Vec<_> = all
                .iter()
                .enumerate()
                .filter_map(|(i, &e)| (graph & (1 << i) != 0).then_some(e))
                .collect();
            for marks in 0..16 {
                let marked = [0, 1, 2, 3].map(|i| marks & (1 << i) != 0);
                for allowed in 0..(1 << edges.len()) {
                    let accepts = |i: usize| allowed & (1 << i) != 0;
                    let mut paths = Vec::new();
                    for (i, &(a, b)) in edges.iter().enumerate().filter(|(i, _)| accepts(*i)) {
                        for (start, to) in [(a, b), (b, a)] {
                            if marked[start] {
                                paths.push((vec![start, to], vec![(i, start == a)]));
                            }
                        }
                    }
                    let mut expected = None;
                    while let Some((nodes, path)) = paths.pop() {
                        let at = *nodes.last().unwrap();
                        if marked[at] {
                            expected = Some(path);
                            break;
                        }
                        for (i, &(a, b)) in edges.iter().enumerate() {
                            for (from, to) in [(a, b), (b, a)] {
                                if from == at && !nodes.contains(&to) {
                                    let mut vertices = nodes.clone();
                                    vertices.push(to);
                                    let mut branch = path.clone();
                                    branch.push((i, from == a));
                                    paths.push((vertices, branch));
                                }
                            }
                        }
                    }
                    let actual = first_chord(&edges, &marked, |k| Ok::<_, ()>(accepts(k))).unwrap();
                    assert_eq!(actual, expected, "{edges:?} {marked:?} {allowed:b}");
                }
            }
        }
    }

    #[test]
    fn chord_approval_only_visits_starts_reaching_a_second_terminal() {
        let marked = [true, false, false, true];
        let mut edges = vec![(0, 0), (0, 1), (1, 2), (1, 2), (2, 0)];
        assert_eq!(first_chord(&edges, &marked, Err), Ok(None));
        edges.push((3, 1));
        assert_eq!(first_chord(&edges, &marked, Err), Err(5));
        assert_eq!(
            first_chord(&edges, &marked, |k| Ok::<_, ()>(k == 1)),
            Ok(Some(vec![(1, true), (5, false)]))
        );
        assert_eq!(first_chord(&[], &[], Err), Ok(None));
    }

    #[test]
    fn a_long_chain_of_parallel_edges_does_not_require_enumerating_its_paths() {
        let n = 4096;
        let mut marked = vec![false; n + 1];
        marked[0] = true;
        let edges: Vec<_> = (0..n).flat_map(|i| [(i, i + 1); 2]).collect();
        assert_eq!(first_chord(&edges, &marked, Err), Ok(None));
        marked[n] = true;
        let path = first_chord(&edges, &marked, |_| Ok::<_, ()>(true)).unwrap().unwrap();
        assert_eq!(path, (0..n).rev().map(|i| (2 * i + 1, false)).collect::<Vec<_>>());
    }

    #[test]
    fn directed_detours_must_rejoin_ahead() {
        let mut arcs = vec![(0, 1), (1, 2), (2, 3), (2, 4), (4, 1), (1, 1)];
        assert_eq!(directed_paths(5, &arcs, 0, 3), SimplePaths::Unique(vec![0, 1, 2]));
        assert_eq!(directed_paths(5, &arcs, 3, 0), SimplePaths::Disconnected);
        assert_eq!(directed_paths(5, &arcs, 1, 1), SimplePaths::Unique(vec![]));
        arcs.push((4, 3));
        assert_eq!(directed_paths(5, &arcs, 0, 3), SimplePaths::Multiple);
        assert_eq!(directed_paths(2, &[(0, 1), (0, 1)], 0, 1), SimplePaths::Multiple);
    }

    #[test]
    fn every_directed_graph_on_four_nodes_agrees_with_its_simple_paths() {
        let all: Vec<_> = (0..4)
            .flat_map(|u| (0..4).filter(move |&v| u != v).map(move |v| (u, v)))
            .collect();
        for mask in 0..(1 << all.len()) {
            let arcs: Vec<_> = all
                .iter()
                .enumerate()
                .filter_map(|(i, &a)| (mask & (1 << i) != 0).then_some(a))
                .collect();
            let candidates: [&[usize]; 5] = [&[0, 3], &[0, 1, 3], &[0, 2, 3], &[0, 1, 2, 3], &[0, 2, 1, 3]];
            let paths: Vec<Vec<usize>> = candidates
                .iter()
                .filter_map(|p| {
                    p.windows(2)
                        .map(|pair| arcs.iter().position(|a| *a == (pair[0], pair[1])))
                        .collect()
                })
                .collect();
            let expected = match paths.as_slice() {
                [] => SimplePaths::Disconnected,
                [only] => SimplePaths::Unique(only.clone()),
                _ => SimplePaths::Multiple,
            };
            assert_eq!(directed_paths(4, &arcs, 0, 3), expected, "{arcs:?}");
        }
    }

    #[test]
    fn only_a_cycle_on_the_path_gives_a_choice() {
        // A triangle and a loop beside the path 4-2-3. Starting inside the triangle gives two ways to 3.
        let edges = [
            Some((2, 3)),
            Some((2, 0)),
            Some((0, 1)),
            Some((1, 2)),
            Some((2, 4)),
            Some((2, 2)),
            None,
        ];
        assert_eq!(simple_paths(6, &edges, 4, 3), SimplePaths::Unique(vec![4, 0]));
        assert_eq!(simple_paths(6, &edges, 3, 4), SimplePaths::Unique(vec![0, 4]));
        assert_eq!(simple_paths(6, &edges, 0, 3), SimplePaths::Multiple);
        assert_eq!(simple_paths(6, &edges, 0, 5), SimplePaths::Disconnected);
        assert_eq!(simple_paths(6, &edges, 2, 2), SimplePaths::Unique(vec![]));
    }

    #[test]
    fn a_chain_of_parallel_pairs_has_many_paths_but_none_to_an_isolated_node() {
        let n = 64;
        let edges: Vec<_> = (0..n).flat_map(|i| [Some((i, i + 1)), Some((i + 1, i))]).collect();
        assert_eq!(simple_paths(n + 2, &edges, 0, n), SimplePaths::Multiple);
        assert_eq!(simple_paths(n + 2, &edges, 0, n + 1), SimplePaths::Disconnected);
    }

    #[test]
    fn a_path_is_all_bridges_and_a_cycle_none() {
        let path = [Some((0, 1)), Some((1, 2))];
        assert_eq!(bridges(3, &path), vec![true, true]);
        let triangle = [Some((0, 1)), Some((1, 2)), Some((2, 0))];
        assert_eq!(bridges(3, &triangle), vec![false, false, false]);
    }

    #[test]
    fn a_tail_on_a_cycle_and_the_link_between_two_cycles_are_bridges() {
        // The triangle 0-1-2 with the tail 2-3, and the triangle 4-5-6 linked to it by 3-4.
        let edges = [
            Some((0, 1)),
            Some((1, 2)),
            Some((2, 0)),
            Some((2, 3)),
            Some((3, 4)),
            Some((4, 5)),
            Some((5, 6)),
            Some((6, 4)),
        ];
        assert_eq!(
            bridges(7, &edges),
            vec![false, false, false, true, true, false, false, false]
        );
    }

    #[test]
    fn loops_parallel_edges_and_edges_without_nodes_are_no_bridges() {
        // A loop at 0, two edges between 1 and 2, an edge without nodes, and the bridge 0-1.
        let edges = [Some((0, 0)), Some((1, 2)), Some((2, 1)), None, Some((0, 1))];
        assert_eq!(bridges(3, &edges), vec![false, false, false, false, true]);
        // Isolated nodes and no edges.
        assert!(bridges(4, &[]).is_empty());
    }

    #[test]
    #[should_panic(expected = "beyond the 2 nodes")]
    fn an_edge_to_a_node_beyond_the_graph_is_a_bug() {
        bridges(2, &[Some((0, 2))]);
    }
}
