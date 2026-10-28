//! Graphs over the indices 0..n: the bridges of an undirected multigraph, e.g. the edges of the plane graph of a
//! sketch that bound no area, or the entities of a sketch that close no chain.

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
    let mut adjacent: Vec<Vec<(usize, usize)>> = vec![Vec::new(); nodes];
    for (i, &(a, b)) in edges.iter().enumerate().filter_map(|(i, e)| e.as_ref().map(|e| (i, e))) {
        assert!(
            a < nodes && b < nodes,
            "edge {i} between {a} and {b} names a node beyond the {nodes} nodes"
        );
        adjacent[a].push((i, b));
        if a != b {
            adjacent[b].push((i, a));
        }
    }
    let unvisited = usize::MAX;
    let mut discovered = vec![unvisited; nodes];
    let mut low = vec![0; nodes];
    let mut bridge = vec![false; edges.len()];
    let mut time = 0;
    for root in 0..nodes {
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
                    if low[v] > discovered[u] {
                        bridge[e] = true;
                    }
                }
            }
        }
    }
    bridge
}

#[cfg(test)]
mod tests {
    use super::*;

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
