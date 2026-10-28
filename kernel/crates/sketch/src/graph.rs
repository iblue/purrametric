//! The arrangement of the curves of a sketch: the curves cut at their intersections into a plane graph of nodes and
//! edges, without the edges that bound no area (bridges). The first five steps of the regions:
//!
//! 1. **Curves:** the curve of every entity that is no construction geometry; point entities have none.
//! 2. **Intersections:** candidates are the pairs whose boxes (grown by the linear resolution) overlap, from a
//!    [`BoxTree`], in the order of the entities. Every pair is intersected with the linear resolution as the
//!    tolerance; points (crossing or touching) and the ends of sections lying on each other become intersection
//!    points with their parameter on both curves.
//! 3. **Nodes:** the end points of the curves and the intersection points; two that lie at most the linear resolution
//!    apart are one node (connected components). Its position is that of the sketch point with the smallest ID among
//!    them, otherwise that of the first intersection point. An intersection at the end of a curve thereby becomes its
//!    end point. A member farther than the linear resolution from its node (a chain of close points) is `Crowded`.
//! 4. **Edges:** every curve is cut at the parameters of its nodes; each piece between consecutive nodes is an edge,
//!    directed like the entity. A closed curve without nodes is one edge without nodes. Pieces lying on each other
//!    are one edge with several entities; its direction and curve are those of the entity with the smallest name.
//! 5. **Bridges:** an edge on no cycle of the graph (Tarjan, O(nodes + edges)) bounds no area; on both its sides lies
//!    the same. All bridges go at once, which changes nothing for the other edges.

use pm_geometric_algorithms::prelude::*;
use pm_geometric_algorithms::{CurveOverlap, DistanceCheck};
use pm_geometry::{CurveEval, representative_from, unroll};
use pm_naming::Name;
use pm_numerics::{Box3, BoxTree, DisjointSets, LINEAR_RESOLUTION, Vec3};

use crate::curve::EntityCurve;
use crate::error::SketchError;
use crate::id::{EntityId, SketchPointId};
use crate::sketch::Sketch;

/// A curve of the arrangement with its entity.
pub(crate) struct ArrangedCurve {
    /// Its name.
    pub(crate) name: Name,
    /// Its curve.
    pub(crate) curve: EntityCurve,
}

/// An edge of the arrangement: a piece of a curve between two nodes, directed like its entity.
///
/// Invariant: t0 < t1; `from` and `to` are both empty exactly for a closed curve without nodes; `others` holds the
/// curves lying on the edge with whether they run in its direction. Established by [`Sketch::arrangement`].
pub(crate) struct Edge {
    /// The curve the edge lies on, the one of the smallest name among those lying on each other.
    pub(crate) curve: usize,
    /// Start of the range on the curve.
    pub(crate) t0: f64,
    /// End of the range on the curve.
    pub(crate) t1: f64,
    /// The node at t0.
    pub(crate) from: Option<usize>,
    /// The node at t1.
    pub(crate) to: Option<usize>,
    /// The other curves on the edge and whether each runs in the direction of the edge.
    pub(crate) others: Vec<(usize, bool)>,
}

/// The plane graph of the curves of a sketch, without bridges.
pub(crate) struct Arrangement {
    /// The curves, ascending by entity.
    pub(crate) curves: Vec<ArrangedCurve>,
    /// The position of every node.
    pub(crate) nodes: Vec<Vec3>,
    /// The edges, by curve and along it.
    pub(crate) edges: Vec<Edge>,
}

/// An intersection point of two curves: an index into the curves with a < b, the parameters on both and the point.
pub(crate) struct Hit {
    pub(crate) a: usize,
    pub(crate) b: usize,
    pub(crate) t: f64,
    pub(crate) s: f64,
    pub(crate) position: Vec3,
}

/// Where a curve passes a point of the arrangement: its parameter, the point, and whether it is an end of the curve.
#[derive(Clone, Copy)]
struct Occurrence {
    t: f64,
    item: usize,
    end: bool,
}

/// A point where two entities of a sketch meet, as step 2 finds it: a crossing, a touching or an end of a section
/// where they lie on each other.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct EntityIntersection {
    /// The parameter on the first entity's curve.
    pub t: f64,
    /// The parameter on the second entity's curve.
    pub s: f64,
    /// The point, in the coordinates of the sketch.
    pub position: Vec3,
}

impl Sketch {
    /// The points where the entities `a` and `b` meet, as the regions intersect them (step 2 with the linear
    /// resolution as the tolerance, construction geometry included), ascending by the parameter on `a`. Empty if
    /// either is a point entity.
    ///
    /// # Preconditions
    /// Both entities exist in this sketch.
    ///
    /// # Errors
    /// [`SketchError::Degenerate`] for an entity without a valid curve; [`SketchError::IntersectionFailed`] if the
    /// intersection fails.
    ///
    /// # Cost
    /// One intersection of two curves; the list is allocated.
    pub fn entity_intersections(&self, a: EntityId, b: EntityId) -> Result<Vec<EntityIntersection>, SketchError> {
        let mut curves = Vec::with_capacity(2);
        for id in [a, b] {
            match self.entity_curve(id)? {
                Some(curve) => curves.push(ArrangedCurve {
                    name: self.entity(id).name.clone(),
                    curve,
                }),
                None => return Ok(Vec::new()),
            }
        }
        let (hits, _) = intersections(&curves, true)?;
        let mut points: Vec<EntityIntersection> = hits
            .iter()
            .map(|h| EntityIntersection {
                t: h.t,
                s: h.s,
                position: h.position,
            })
            .collect();
        points.sort_by(|p, q| p.t.total_cmp(&q.t));
        Ok(points)
    }

    /// Steps 1 to 5 of the regions (see the module).
    ///
    /// # Errors
    /// [`SketchError::Degenerate`] for an entity without a valid curve; [`SketchError::IntersectionFailed`] if the
    /// intersection of two curves fails; [`SketchError::Crowded`] for chains of close points.
    ///
    /// # Cost
    /// O(n log n) for the candidates of n curves, one intersection per candidate pair, O(k log k) for k points, O(e)
    /// for the bridges; the lists of curves, points and edges are allocated per call.
    pub(crate) fn arrangement(&self) -> Result<Arrangement, SketchError> {
        let mut curves = Vec::new();
        for (id, e) in self.entities() {
            if e.construction {
                continue;
            }
            if let Some(curve) = self.entity_curve(id)? {
                curves.push(ArrangedCurve {
                    name: e.name.clone(),
                    curve,
                });
            }
        }
        let (hits, overlaps) = intersections(&curves, false)?;
        let (nodes, occurrences) = self.nodes(&curves, &hits)?;
        let mut edges = Vec::new();
        let mut edges_of: Vec<Vec<usize>> = Vec::with_capacity(curves.len());
        for (c, list) in occurrences.into_iter().enumerate() {
            let first = edges.len();
            cut_curve(c, &curves[c].curve, list, &mut edges);
            edges_of.push((first..edges.len()).collect());
        }
        let edges = merge_overlapping(&curves, edges, &edges_of, &overlaps);
        let edges = without_bridges(edges, nodes.len());
        Ok(Arrangement { curves, nodes, edges })
    }

    /// Step 3: the nodes, and per curve where it passes them (with the node in place of the point).
    #[allow(clippy::type_complexity, reason = "a private step of the regions")]
    fn nodes(&self, curves: &[ArrangedCurve], hits: &[Hit]) -> Result<(Vec<Vec3>, Vec<Vec<Occurrence>>), SketchError> {
        let mut ends: Vec<SketchPointId> = curves
            .iter()
            .flat_map(|c| [c.curve.start, c.curve.end])
            .flatten()
            .collect();
        ends.sort();
        ends.dedup();
        let mut positions: Vec<Vec3> = ends.iter().map(|&p| self.point(p).position).collect();
        positions.extend(hits.iter().map(|h| h.position));
        let item_of_end = |p: SketchPointId| ends.binary_search(&p).expect("every end point is an item");
        let mut occurrences: Vec<Vec<Occurrence>> = vec![Vec::new(); curves.len()];
        for (c, curve) in curves.iter().enumerate() {
            if let (Some(s), Some(e)) = (curve.curve.start, curve.curve.end) {
                occurrences[c].push(Occurrence {
                    t: curve.curve.t0,
                    item: item_of_end(s),
                    end: true,
                });
                occurrences[c].push(Occurrence {
                    t: curve.curve.t1,
                    item: item_of_end(e),
                    end: true,
                });
            }
        }
        for (h, hit) in hits.iter().enumerate() {
            let item = ends.len() + h;
            occurrences[hit.a].push(Occurrence {
                t: hit.t,
                item,
                end: false,
            });
            occurrences[hit.b].push(Occurrence {
                t: hit.s,
                item,
                end: false,
            });
        }
        // Two positions within the linear resolution are one node: their balls of half the resolution meet.
        let mut sets = DisjointSets::new(positions.len());
        sets.unite_touching(|i| (positions[i], LINEAR_RESOLUTION / 2.0));
        let mut node_of = vec![0; positions.len()];
        let mut nodes = Vec::new();
        for i in 0..positions.len() {
            let root = sets.find(i);
            if root == i {
                node_of[i] = nodes.len();
                nodes.push(positions[i]);
            } else {
                node_of[i] = node_of[root];
            }
        }
        let crowded: Vec<bool> = (0..positions.len())
            .map(|i| positions[i].dist(nodes[node_of[i]]) > LINEAR_RESOLUTION)
            .collect();
        let mut crowded_nodes = vec![false; nodes.len()];
        for (i, &c) in crowded.iter().enumerate() {
            crowded_nodes[node_of[i]] |= c;
        }
        let mut names: Vec<Name> = occurrences
            .iter()
            .enumerate()
            .filter(|(_, list)| list.iter().any(|o| crowded_nodes[node_of[o.item]]))
            .map(|(c, _)| curves[c].name.clone())
            .collect();
        if !names.is_empty() {
            names.sort();
            names.dedup();
            return Err(SketchError::Crowded(names));
        }
        for list in &mut occurrences {
            for o in list.iter_mut() {
                o.item = node_of[o.item];
            }
        }
        passes_through_nodes(curves, &nodes, &mut occurrences);
        Ok((nodes, occurrences))
    }
}

/// The boxes of the curves over their ranges, grown by the linear resolution: whatever lies on a curve within the
/// resolution lies in its box.
fn curve_boxes(curves: &[ArrangedCurve]) -> Vec<Box3> {
    curves
        .iter()
        .map(|c| {
            c.curve
                .curve
                .bounding_box(c.curve.t0, c.curve.t1)
                .expanded(LINEAR_RESOLUTION)
        })
        .collect()
}

/// Step 3, the nodes on curves: a curve passes every node that lies on it within the linear resolution, also where
/// no intersection of its own put it there. Where three curves meet within the resolution, the intersection of each
/// pair can find its point a little apart from the others: e.g. two arcs touching each other and a short line tangent
/// to both, which runs within the resolution past the point where the arcs touch, but meets each arc only at its own
/// point of tangency. The points of the arcs become a node the line does not pass, and the order at the nodes no
/// longer describes a plane graph: tracing gives a cycle that runs along both sides of every edge.
///
/// Rejected: intersecting with a larger tolerance (it moves the problem to the next larger chain); merging the nodes
/// of a curve with nodes near it (a node is where curves meet, and moving it moves the curves).
///
/// # Cost
/// A query of a tree over the boxes of the curves per node and a projection (closed form for lines and circles) per
/// curve whose box contains the node, which outside such chains are the curves through it.
fn passes_through_nodes(curves: &[ArrangedCurve], nodes: &[Vec3], occurrences: &mut [Vec<Occurrence>]) {
    let tree = BoxTree::new(curve_boxes(curves));
    for (n, &node) in nodes.iter().enumerate() {
        for c in tree.query(&Box3::from_point(node)) {
            if occurrences[c].iter().any(|o| o.item == n) {
                continue;
            }
            let curve = &curves[c].curve;
            let (t, distance) = curve.curve.project(node, curve.t0, curve.t1);
            if distance <= LINEAR_RESOLUTION {
                occurrences[c].push(Occurrence { t, item: n, end: false });
            }
        }
    }
}

/// Step 2: the intersection points of every candidate pair, and the sections lying on each other. With `first_only`
/// only the pairs of the first curve with the others, as trimming needs them; the hits then all have a = 0.
///
/// # Errors
/// [`SketchError::IntersectionFailed`] with the names of the first pair whose intersection fails.
///
/// # Cost
/// O(n log n) for the candidates of n curves and one intersection per candidate pair; the lists are allocated.
#[allow(clippy::type_complexity, reason = "a step of the regions and of trimming")]
pub(crate) fn intersections(
    curves: &[ArrangedCurve],
    first_only: bool,
) -> Result<(Vec<Hit>, Vec<(usize, usize, pm_geometric_algorithms::CurveOverlap)>), SketchError> {
    let mut hits = Vec::new();
    let mut overlaps = Vec::new();
    if curves.is_empty() {
        return Ok((hits, overlaps));
    }
    let boxes = curve_boxes(curves);
    let tree = BoxTree::new(boxes.clone());
    let firsts = if first_only { 1 } else { boxes.len() };
    for (i, b) in boxes.iter().enumerate().take(firsts) {
        for j in tree.query(b) {
            if j <= i {
                continue;
            }
            let (ca, cb) = (&curves[i].curve, &curves[j].curve);
            let x = ca
                .curve
                .intersect_curve(&cb.curve, ca.t0, ca.t1, cb.t0, cb.t1, LINEAR_RESOLUTION)
                .map_err(|_| SketchError::IntersectionFailed {
                    a: curves[i].name.clone(),
                    b: curves[j].name.clone(),
                })?;
            for p in &x.points {
                hits.push(Hit {
                    a: i,
                    b: j,
                    t: p.t,
                    s: p.s,
                    position: p.position,
                });
            }
            for o in &x.overlaps {
                for (t, s) in [(o.t0, o.s0), (o.t1, o.s1)] {
                    hits.push(Hit {
                        a: i,
                        b: j,
                        t,
                        s,
                        position: ca.curve.eval(t),
                    });
                }
                overlaps.push((i, j, *o));
            }
        }
    }
    Ok((hits, overlaps))
}

/// Step 4 for one curve: its edges between consecutive nodes, appended to `edges`.
fn cut_curve(c: usize, curve: &EntityCurve, mut list: Vec<Occurrence>, edges: &mut Vec<Edge>) {
    let period = curve.t1 - curve.t0;
    if curve.closed {
        for o in &mut list {
            o.t = representative_from(o.t, curve.t0, period);
        }
    }
    list.sort_by(|a, b| a.t.total_cmp(&b.t).then(b.end.cmp(&a.end)).then(a.item.cmp(&b.item)));
    // Consecutive passes of the same node are one; an end of the curve gives its exact parameter.
    let mut stops: Vec<(f64, usize)> = Vec::with_capacity(list.len());
    let mut stop_is_end: Vec<bool> = Vec::with_capacity(list.len());
    for o in list {
        match stops.last_mut() {
            Some(last) if last.1 == o.item => {
                let is_end = stop_is_end.last_mut().expect("one flag per stop");
                if o.end && !*is_end {
                    last.0 = o.t;
                    *is_end = true;
                }
            }
            _ => {
                stops.push((o.t, o.item));
                stop_is_end.push(o.end);
            }
        }
    }
    let edge = |t0: f64, t1: f64, from: Option<usize>, to: Option<usize>| Edge {
        curve: c,
        t0,
        t1,
        from,
        to,
        others: Vec::new(),
    };
    if curve.closed {
        if stops.len() > 1 && stops[0].1 == stops[stops.len() - 1].1 {
            stops.pop();
        }
        match stops.len() {
            0 => edges.push(edge(curve.t0, curve.t1, None, None)),
            n => {
                for i in 0..n {
                    let (t0, a) = stops[i];
                    let (t1, b) = if i + 1 < n {
                        stops[i + 1]
                    } else {
                        (stops[0].0 + period, stops[0].1)
                    };
                    edges.push(edge(t0, t1, Some(a), Some(b)));
                }
            }
        }
    } else {
        if stops.len() == 1 {
            // Start and end are one node and nothing lies between: one edge from the node back to it.
            let node = stops[0].1;
            edges.push(edge(curve.t0, curve.t1, Some(node), Some(node)));
            return;
        }
        for w in stops.windows(2) {
            edges.push(edge(w[0].0, w[1].0, Some(w[0].1), Some(w[1].1)));
        }
    }
}

/// The middle of the range of an edge, as the representative nearest to [lo, hi] for a closed curve.
fn middle_in(edge: &Edge, curve: &EntityCurve, lo: f64, hi: f64) -> f64 {
    let m = (edge.t0 + edge.t1) / 2.0;
    if curve.closed {
        unroll(m, (lo + hi) / 2.0, curve.t1 - curve.t0)
    } else {
        m
    }
}

/// Step 4, the edges lying on each other: joined into one edge on the curve of the smallest name, which remembers the
/// others with their direction. An edge lies in an overlap if its middle does, on both curves; on a closed second
/// curve the overlap is taken in its direction across the seam of the range ([`CurveOverlap::second_range`]), e.g.
/// an arc of a circle that runs over the start of the circle drawn on top of it.
fn merge_overlapping(
    curves: &[ArrangedCurve],
    edges: Vec<Edge>,
    edges_of: &[Vec<usize>],
    overlaps: &[(usize, usize, CurveOverlap)],
) -> Vec<Edge> {
    let mut sets = DisjointSets::new(edges.len());
    for &(a, b, o) in overlaps {
        let on_b = &curves[b].curve;
        let (lo, hi) = o.second_range(on_b.closed.then_some(on_b.t1 - on_b.t0));
        for &ea in &edges_of[a] {
            let ma = middle_in(&edges[ea], &curves[a].curve, o.t0, o.t1);
            if ma < o.t0 || ma > o.t1 {
                continue;
            }
            for &eb in &edges_of[b] {
                let mb = middle_in(&edges[eb], &curves[b].curve, lo, hi);
                if mb < lo || mb > hi {
                    continue;
                }
                let (x, y) = (&edges[ea], &edges[eb]);
                let matches = if o.same_direction {
                    x.from == y.from && x.to == y.to
                } else {
                    x.from == y.to && x.to == y.from
                };
                if matches {
                    sets.union_oriented(ea, eb, o.same_direction);
                }
            }
        }
    }
    unite_parallel(curves, &edges, &mut sets);
    let mut groups: Vec<Vec<usize>> = vec![Vec::new(); edges.len()];
    for e in 0..edges.len() {
        groups[sets.find(e)].push(e);
    }
    let mut merged = Vec::new();
    let mut taken: Vec<Option<Edge>> = edges.into_iter().map(Some).collect();
    for group in groups.into_iter().filter(|g| !g.is_empty()) {
        let primary = *group
            .iter()
            .min_by(|&&x, &&y| {
                let (cx, cy) = (taken[x].as_ref(), taken[y].as_ref());
                let name = |e: Option<&Edge>| &curves[e.expect("not taken yet").curve].name;
                name(cx).cmp(name(cy))
            })
            .expect("a group has a member");
        let primary_flipped = sets.find_oriented(primary).1;
        let others: Vec<(usize, bool)> = group
            .iter()
            .filter(|&&e| e != primary)
            .map(|&e| {
                let curve = taken[e].as_ref().expect("not taken yet").curve;
                (curve, sets.find_oriented(e).1 == primary_flipped)
            })
            .collect();
        let mut edge = taken[primary].take().expect("not taken yet");
        edge.others = others;
        merged.push(edge);
    }
    merged
}

/// Step 4, the edges lying on each other without an overlap of their curves: two edges of different curves between
/// the same two nodes lie on each other if every point of each lies within the linear resolution of the other, e.g.
/// a short line tangent to an arc and the piece of the arc between the same nodes, which bend apart by less than the
/// resolution. The intersection of their curves sees a touching point there, not an overlap; between them would lie a
/// region narrower than the resolution, which nothing can be built from.
///
/// Edges from a node back to itself are left as they are: their direction does not follow from their nodes, and two
/// such loops lying on each other are pieces of equal closed curves, which overlap.
///
/// # Cost
/// O(e log e) to find the edges between equal nodes, and for each such pair two measurements of the largest distance
/// ([`GeometricAlgorithmsCurve::max_distance_to_piece`]), which stop at the first point off the other; edges between
/// equal nodes are rare.
fn unite_parallel(curves: &[ArrangedCurve], edges: &[Edge], sets: &mut DisjointSets) {
    let mut between: Vec<((usize, usize), usize)> = edges
        .iter()
        .enumerate()
        .filter_map(|(i, e)| match (e.from, e.to) {
            (Some(a), Some(b)) if a != b => Some(((a.min(b), a.max(b)), i)),
            _ => None,
        })
        .collect();
    between.sort();
    for group in between.chunk_by(|x, y| x.0 == y.0) {
        for (k, &(_, i)) in group.iter().enumerate() {
            for &(_, j) in &group[k + 1..] {
                let (x, y) = (&edges[i], &edges[j]);
                if x.curve == y.curve || sets.find(i) == sets.find(j) {
                    continue;
                }
                let (cx, cy) = (&curves[x.curve].curve.curve, &curves[y.curve].curve.curve);
                let within = |check: DistanceCheck| matches!(check, DistanceCheck::Within(_));
                if within(cx.max_distance_to_piece(cy, x.t0, x.t1, y.t0, y.t1, LINEAR_RESOLUTION))
                    && within(cy.max_distance_to_piece(cx, y.t0, y.t1, x.t0, x.t1, LINEAR_RESOLUTION))
                {
                    sets.union_oriented(i, j, x.from == y.from);
                }
            }
        }
    }
}

/// Step 5: the edges without the bridges (Tarjan's algorithm, iteratively). Loops of a single edge and edges
/// without nodes are never bridges; parallel edges between the same nodes are distinguished by the edge.
fn without_bridges(edges: Vec<Edge>, nodes: usize) -> Vec<Edge> {
    let mut adjacent: Vec<Vec<(usize, usize)>> = vec![Vec::new(); nodes];
    for (i, e) in edges.iter().enumerate() {
        if let (Some(a), Some(b)) = (e.from, e.to) {
            adjacent[a].push((i, b));
            if a != b {
                adjacent[b].push((i, a));
            }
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
    edges
        .into_iter()
        .zip(bridge)
        .filter(|(_, b)| !b)
        .map(|(e, _)| e)
        .collect()
}
