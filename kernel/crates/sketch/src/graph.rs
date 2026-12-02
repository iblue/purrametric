//! The arrangement of the curves of a sketch: the curves cut at their intersections into a graph of nodes and edges, a
//! plane graph in a planar sketch. The regions take the graph without the edges that bound no area (bridges), the pieces of curves take every
//! edge. The steps:
//!
//! 1. **Curves:** the curves the caller chooses, by entity; for the regions those of every entity that is no
//!    construction geometry ([`Sketch::entity_curves`]): one per entity, none of a point entity, and of a text one per
//!    stroke, named after the stroke. Besides the curves the caller may give marks: points that cut every curve they
//!    lie on, as the point entities cut the curves into pieces.
//! 2. **Intersections:** candidates are the pairs whose boxes (grown by the linear resolution) overlap, from a
//!    [`BoxTree`], in the order of the entities. Every pair is intersected with the linear resolution as the
//!    tolerance, in the plane of a planar sketch ([`GeometricAlgorithmsCurve::intersect_curve_in_plane`]: a line or a
//!    circle against another curve by the signed distance), in space in a spatial one
//!    ([`GeometricAlgorithmsCurve::intersect_curve`]); points (crossing or touching) and the ends of sections lying on
//!    each other become intersection points with their parameter on both curves.
//! 3. **Nodes:** the end points of the curves (points of the sketch, and the ends of the strokes of texts, which are
//!    no points of the sketch), the intersection points and the marks; two that lie at most the linear resolution
//!    apart are one node (connected components). Its position is that of the sketch point with the smallest ID among
//!    them, otherwise that of the first end of a stroke, otherwise that of the first intersection point, otherwise
//!    that of the first mark. An intersection at the end of a curve thereby becomes its end point. A member farther
//!    than the linear resolution from its node (a chain of close points) is `Crowded`. A curve passes every node
//!    that lies on it within the linear resolution.
//! 4. **Edges:** every curve is cut at the parameters of its nodes; each piece between consecutive nodes is an edge,
//!    directed like the entity. A closed curve without nodes is one edge without nodes. For the regions, pieces lying
//!    on each other are one edge with several entities; its direction and curve are those of the entity with the
//!    smallest name.
//! 5. **Bridges:** for the regions, an edge on no cycle of the graph (Tarjan, O(nodes + edges)) bounds no area; on
//!    both its sides lies the same. All bridges go at once, which changes nothing for the other edges.

use std::cmp::Ordering;
use std::f64::consts::FRAC_PI_2;
use std::ops;

use pm_geometric_algorithms::prelude::*;
use pm_geometric_algorithms::{CurveIntersection, CurveOverlap, DistanceCheck, IntersectionError};
use pm_geometry::{Curve, CurveEval, representative_from, unroll};
use pm_naming::Name;
use pm_numerics::{
    Box3, BoxTree, Comparison, DisjointSets, LINEAR_RESOLUTION, Placement, Range, Vec3, bridges, classify,
    compare_exact, consecutive_stops, same_parameter,
};

use crate::curve::{EntityCurve, NamedCurve};
use crate::error::SketchError;
use crate::id::SketchPointId;
use crate::sketch::{Sketch, SketchSpace};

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
    pub(crate) curves: Vec<NamedCurve>,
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
    /// The points where the curves named `a` and `b` meet, entities or strokes of texts ([`Sketch::named_curve`]), as
    /// the regions intersect them (step 2 with the linear resolution as the tolerance, construction geometry
    /// included), ascending by the parameter on `a`. Empty if either has no single curve (a point entity, a text) or
    /// is no curve of this sketch.
    ///
    /// # Errors
    /// [`SketchError::Degenerate`] for an entity without a valid curve; [`SketchError::IntersectionFailed`] if the
    /// intersection fails.
    ///
    /// # Cost
    /// One intersection of two curves; the list is allocated.
    pub fn curve_intersections(&self, a: &Name, b: &Name) -> Result<Vec<EntityIntersection>, SketchError> {
        let mut curves = Vec::with_capacity(2);
        for name in [a, b] {
            match self.named_curve(name)? {
                Some(curve) => curves.push(NamedCurve {
                    name: name.clone(),
                    curve,
                }),
                None => return Ok(Vec::new()),
            }
        }
        let (hits, _) = intersections(&curves, 1, self.space())?;
        let mut points: Vec<EntityIntersection> = hits
            .iter()
            .map(|h| EntityIntersection {
                t: h.t,
                s: h.s,
                position: h.position,
            })
            .collect();
        points.sort_by(|p, q| {
            compare_exact(
                p.t,
                q.t,
                "parameters on the same curve sorted exactly, an order with a tolerance would not be transitive",
            )
        });
        Ok(points)
    }

    /// Steps 1 to 5 of the regions (see the module): the curves of every entity that is no construction geometry,
    /// without marks.
    ///
    /// # Errors
    /// [`SketchError::Degenerate`] for an entity without a valid curve; [`SketchError::IntersectionFailed`] if the
    /// intersection of two curves fails; [`SketchError::Crowded`] for chains of close points.
    ///
    /// # Cost
    /// That of [`Sketch::cut_curves`] and O(e) for the bridges.
    pub(crate) fn arrangement(&self) -> Result<Arrangement, SketchError> {
        let mut curves = Vec::new();
        for (id, e) in self.entities() {
            if !e.construction {
                curves.extend(self.entity_curves(id)?);
            }
        }
        let cuts = self.cut_curves(curves, &[])?;
        let edges = merge_overlapping(&cuts.curves, cuts.edges, &cuts.edges_of, &cuts.overlaps);
        let edges = without_bridges(edges, cuts.nodes.len());
        Ok(Arrangement {
            curves: cuts.curves,
            nodes: cuts.nodes,
            edges,
        })
    }

    /// Steps 2 to 4 of the arrangement (see the module) for `curves` and the points `marks`, without joining the edges
    /// lying on each other: every curve cut at every node it passes.
    ///
    /// # Errors
    /// [`SketchError::IntersectionFailed`] if the intersection of two curves fails; [`SketchError::Crowded`] for chains
    /// of close points.
    ///
    /// # Cost
    /// O(n log n) for the candidates of n curves, one intersection per candidate pair, O(k log k) for k points and
    /// marks, a query of a tree of the curves per node; the lists of curves, points and edges are allocated per call.
    pub(crate) fn cut_curves(&self, curves: Vec<NamedCurve>, marks: &[Vec3]) -> Result<Cuts, SketchError> {
        let (hits, overlaps) = intersections(&curves, curves.len(), self.space())?;
        let Passes {
            nodes,
            occurrences,
            marks: mark_nodes,
        } = self.nodes(&curves, &hits, marks)?;
        let mut passing: Vec<Vec<usize>> = vec![Vec::new(); nodes.len()];
        for (c, list) in occurrences.iter().enumerate() {
            for o in list {
                if passing[o.item].last() != Some(&c) {
                    passing[o.item].push(c);
                }
            }
        }
        let mut edges = Vec::new();
        let mut edges_of: Vec<ops::Range<usize>> = Vec::with_capacity(curves.len());
        for (c, list) in occurrences.into_iter().enumerate() {
            let first = edges.len();
            cut_curve(c, &curves[c].curve, list, &nodes, &mut edges);
            edges_of.push(first..edges.len());
        }
        Ok(Cuts {
            curves,
            nodes,
            edges,
            edges_of,
            overlaps,
            passing,
            marks: mark_nodes,
        })
    }

    /// Step 3: the nodes, per curve where it passes them (with the node in place of the point), and the node of every
    /// mark.
    fn nodes(&self, curves: &[NamedCurve], hits: &[Hit], marks: &[Vec3]) -> Result<Passes, SketchError> {
        let mut ends: Vec<SketchPointId> = curves
            .iter()
            .flat_map(|c| [c.curve.start, c.curve.end])
            .flatten()
            .collect();
        ends.sort();
        ends.dedup();
        let mut positions: Vec<Vec3> = ends.iter().map(|&p| self.point(p).position).collect();
        // The ends of open curves without points of the sketch (the strokes of texts), two per curve in its order.
        let mut free_ends = Vec::new();
        for (c, curve) in curves.iter().enumerate() {
            let EntityCurve { closed, start, end, .. } = curve.curve;
            if !closed && start.is_none() && end.is_none() {
                free_ends.push((c, positions.len()));
                positions.push(curve.curve.curve.eval(curve.curve.t0));
                positions.push(curve.curve.curve.eval(curve.curve.t1));
            }
        }
        let first_hit = positions.len();
        positions.extend(hits.iter().map(|h| h.position));
        let first_mark = positions.len();
        positions.extend_from_slice(marks);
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
        for &(c, item) in &free_ends {
            for (t, item) in [(curves[c].curve.t0, item), (curves[c].curve.t1, item + 1)] {
                occurrences[c].push(Occurrence { t, item, end: true });
            }
        }
        for (h, hit) in hits.iter().enumerate() {
            let item = first_hit + h;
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
        let JoinedPoints {
            node_of,
            nodes,
            crowded,
        } = joined_points(&positions);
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
        Ok(Passes {
            marks: (first_mark..first_mark + marks.len()).map(|m| node_of[m]).collect(),
            nodes,
            occurrences,
        })
    }
}

/// What step 3 gives: the nodes, where every curve passes them, and the node of every mark.
///
/// Invariant: every item of an occurrence and every mark indexes `nodes`. Established by [`Sketch::cut_curves`].
struct Passes {
    nodes: Vec<Vec3>,
    occurrences: Vec<Vec<Occurrence>>,
    marks: Vec<usize>,
}

/// Steps 2 to 4 of the arrangement: the curves cut at their nodes, before the edges lying on each other are joined.
///
/// Invariant: `edges_of` has one range per curve, the ranges follow each other and cover `edges`, and the edges of a
/// curve run along it (an open curve from its start to its end, a closed one around from its first node); `passing`
/// has one list per node, the curves passing it ascending and each once; `marks` has the node of every mark. Every
/// curve passes the nodes its edges begin and end at. Established by [`Sketch::cut_curves`].
pub(crate) struct Cuts {
    /// The curves, in the order given.
    pub(crate) curves: Vec<NamedCurve>,
    /// The position of every node.
    pub(crate) nodes: Vec<Vec3>,
    /// The edges, by curve and along it, none joined with another.
    pub(crate) edges: Vec<Edge>,
    /// Per curve the range of its edges in `edges`.
    pub(crate) edges_of: Vec<ops::Range<usize>>,
    /// The sections where two curves lie on each other: the indices of both curves and the section.
    pub(crate) overlaps: Vec<(usize, usize, CurveOverlap)>,
    /// Per node the curves passing it.
    pub(crate) passing: Vec<Vec<usize>>,
    /// Per mark its node.
    pub(crate) marks: Vec<usize>,
}

/// The boxes of the curves over their ranges, grown by the linear resolution: whatever lies on a curve within the
/// resolution lies in its box.
fn curve_boxes(curves: &[NamedCurve]) -> Vec<Box3> {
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

/// Points joined into nodes as the arrangement joins them ([`joined_points`]).
///
/// Invariant: `node_of` and `crowded` have one entry per point, `node_of` indexes `nodes`. Established by
/// [`joined_points`].
pub(crate) struct JoinedPoints {
    /// Per point its node.
    pub(crate) node_of: Vec<usize>,
    /// Per node its position, that of its first point.
    pub(crate) nodes: Vec<Vec3>,
    /// Per point whether it lies farther than the linear resolution from its node, at the end of a chain of close
    /// points.
    pub(crate) crowded: Vec<bool>,
}

/// The points `positions` joined into nodes (step 3 of the module): two that lie at most the linear resolution apart
/// are one node, their balls of half the resolution meet (connected components); a node lies where its first point
/// does, and a point farther than the linear resolution from it is crowded.
///
/// # Cost
/// O(n log n) for n points ([`DisjointSets::unite_touching`]).
pub(crate) fn joined_points(positions: &[Vec3]) -> JoinedPoints {
    let mut sets = DisjointSets::new(positions.len());
    sets.unite_touching(|i| (positions[i], LINEAR_RESOLUTION / 2.0));
    let node_of = sets.labels();
    let nodes: Vec<Vec3> = sets.groups().iter().map(|group| positions[group[0]]).collect();
    let crowded = (0..positions.len())
        .map(|i| !positions[i].coincides(nodes[node_of[i]], LINEAR_RESOLUTION))
        .collect();
    JoinedPoints {
        node_of,
        nodes,
        crowded,
    }
}

/// Step 3, the nodes on curves: a curve passes every node that lies on it within the linear resolution, also where
/// no intersection of its own put it there. Where three curves meet within the resolution, the intersection of each
/// pair can find its point a little apart from the others: e.g. two arcs touching each other and a short line tangent
/// to both, which runs within the resolution past the point where the arcs touch, but meets each arc only at its own
/// point of tangency. The points of the arcs become a node the line does not pass, and the order at the nodes no
/// longer describes a plane graph: tracing gives a cycle that runs along both sides of every edge.
///
/// # Cost
/// A query of a tree over the boxes of the curves per node and a projection (closed form for lines and circles) per
/// curve whose box contains the node, which outside such chains are the curves through it.
fn passes_through_nodes(curves: &[NamedCurve], nodes: &[Vec3], occurrences: &mut [Vec<Occurrence>]) {
    let tree = BoxTree::new(curve_boxes(curves));
    for (n, &node) in nodes.iter().enumerate() {
        for c in tree.query(&Box3::from_point(node)) {
            if occurrences[c].iter().any(|o| o.item == n) {
                continue;
            }
            let curve = &curves[c].curve;
            let (t, distance) = curve.curve.project(node, curve.t0, curve.t1);
            // A distance is never less than 0: within the resolution the node lies on the curve.
            match classify(distance, LINEAR_RESOLUTION) {
                Comparison::Less | Comparison::Within => occurrences[c].push(Occurrence { t, item: n, end: false }),
                Comparison::Greater => {}
            }
        }
    }
}

/// Step 2: the intersection points of the candidate pairs whose first curve is among the first `firsts` curves, and
/// the sections lying on each other: all of them for the regions (`firsts` the number of curves), those of the first
/// curve with the others for trimming (1, the hits then all have a = 0), those of the curves of a sketch with each
/// other and with the curves after them for the points a pointer snaps to. A curve among the first that may cross
/// itself is intersected with itself as well ([`self_hits`]): its hits have a = b, at two parameters of it. The curves
/// are intersected as the curves of a sketch of `space` ([`intersect_in`]).
///
/// # Errors
/// [`SketchError::IntersectionFailed`] with the names of the first pair whose intersection fails.
///
/// # Cost
/// O(n log n) for the candidates of n curves and one intersection per candidate pair, and per curve that may cross
/// itself those of [`self_hits`]; the lists are allocated.
#[allow(clippy::type_complexity, reason = "a step of the regions and of trimming")]
pub(crate) fn intersections(
    curves: &[NamedCurve],
    firsts: usize,
    space: SketchSpace,
) -> Result<(Vec<Hit>, Vec<(usize, usize, pm_geometric_algorithms::CurveOverlap)>), SketchError> {
    let mut hits = Vec::new();
    let mut overlaps = Vec::new();
    if curves.is_empty() {
        return Ok((hits, overlaps));
    }
    let boxes = curve_boxes(curves);
    let tree = BoxTree::new(boxes.clone());
    for (i, b) in boxes.iter().enumerate().take(firsts) {
        for j in tree.query(b) {
            if j <= i {
                continue;
            }
            let (ca, cb) = (&curves[i].curve, &curves[j].curve);
            let x = intersect_in(space, &ca.curve, (ca.t0, ca.t1), &cb.curve, (cb.t0, cb.t1)).map_err(|_| {
                SketchError::IntersectionFailed {
                    a: curves[i].name.clone(),
                    b: curves[j].name.clone(),
                }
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
        for (t, s, position) in self_hits(&curves[i], space)? {
            hits.push(Hit {
                a: i,
                b: i,
                t,
                s,
                position,
            });
        }
    }
    Ok((hits, overlaps))
}

/// The intersection of the curve `a` over `range_a` with `b` over `range_b` within the linear resolution, as the curves of
/// a sketch of `space`: in the plane of a planar sketch, where all its curves lie
/// ([`GeometricAlgorithmsCurve::intersect_curve_in_plane`], which tells apart close crossings the distance without a
/// sign shows as one), in space for a spatial sketch ([`GeometricAlgorithmsCurve::intersect_curve`]), whose curves
/// meet where they come within the resolution of each other.
///
/// # Errors
/// Those of the intersection.
///
/// # Cost
/// One intersection of two curves.
fn intersect_in(
    space: SketchSpace,
    a: &Curve,
    range_a: (f64, f64),
    b: &Curve,
    range_b: (f64, f64),
) -> Result<CurveIntersection, IntersectionError> {
    match space {
        SketchSpace::Planar => a.intersect_curve_in_plane(b, range_a, range_b, LINEAR_RESOLUTION, Vec3::Z),
        SketchSpace::Spatial => a.intersect_curve(b, range_a.0, range_a.1, range_b.0, range_b.1, LINEAR_RESOLUTION),
    }
}

/// The most halvings of a piece of a curve while it is cut into pieces that do not cross themselves ([`self_hits`]):
/// after 20 a piece is a millionth (2⁻²⁰) of its span, over which the tangent of a regular curve turns by far less than
/// a right angle. Bounds the search only for a curve that is not regular, which no entity yields. Depends on the
/// parametrization, not on the size.
const SIMPLE_PIECE_HALVINGS: usize = 20;

/// The points where the curve `arranged` crosses or touches itself, (t, s, position) with t < s: none for a line, a
/// circle or an ellipse, which never cross themselves; a spline is cut at its spans and then halved until the tangents
/// of every piece lie within less than a right angle of one direction (its tangent cone, [`CurveEval::tangent_cone`]),
/// so that the piece runs forward along that direction and cannot meet itself, and every two pieces whose boxes meet
/// are intersected in the plane of the sketch. The joint of two neighbouring pieces is where they meet, no point of
/// the curve meeting itself, and is left out; the pieces lie on each other nowhere, the curve being regular.
///
/// # Errors
/// [`SketchError::IntersectionFailed`] with the name of the curve if the intersection of two of its pieces fails.
///
/// # Cost
/// For a spline its spans, a tangent cone per piece and per halving, and an intersection per pair of pieces whose
/// boxes meet, mostly the neighbours; allocations of the pieces and their tree.
fn self_hits(arranged: &NamedCurve, space: SketchSpace) -> Result<Vec<(f64, f64, Vec3)>, SketchError> {
    let EntityCurve { curve, t0, t1, .. } = &arranged.curve;
    let (t0, t1) = (*t0, *t1);
    match curve {
        Curve::Line(_) | Curve::Circle(_) | Curve::Ellipse(_) => return Ok(Vec::new()),
        Curve::Nurbs(_) | Curve::Surface(_) => {}
    }
    // The pieces, as the parameters between them: the spans, each halved while its tangents may turn by a right angle.
    let mut pieces: Vec<f64> = Vec::new();
    for span in curve.spans(t0, t1).windows(2) {
        let mut stack = vec![(span[0], span[1], 0)];
        let mut ends = Vec::new();
        while let Some((lo, hi, depth)) = stack.pop() {
            let turns = compare_exact(
                curve.tangent_cone(lo, hi).half_angle(),
                FRAC_PI_2,
                "the half angle of a cone grown outward against a right angle: at a tie a tangent may be across",
            ) != Ordering::Less;
            if turns && depth < SIMPLE_PIECE_HALVINGS {
                let mid = (lo + hi) / 2.0;
                stack.push((mid, hi, depth + 1));
                stack.push((lo, mid, depth + 1));
            } else {
                ends.push(lo);
            }
        }
        pieces.extend(ends);
    }
    pieces.push(t1);
    let count = pieces.len() - 1;
    let boxes: Vec<Box3> = pieces
        .windows(2)
        .map(|w| curve.bounding_box(w[0], w[1]).expanded(LINEAR_RESOLUTION))
        .collect();
    let tree = BoxTree::new(boxes.clone());
    let closed = arranged.curve.closed;
    let mut hits = Vec::new();
    for (k, b) in boxes.iter().enumerate() {
        for l in tree.query(b) {
            if l <= k {
                continue;
            }
            let (range_k, range_l) = ((pieces[k], pieces[k + 1]), (pieces[l], pieces[l + 1]));
            let x =
                intersect_in(space, curve, range_k, curve, range_l).map_err(|_| SketchError::IntersectionFailed {
                    a: arranged.name.clone(),
                    b: arranged.name.clone(),
                })?;
            // The joints of neighbours: the end of piece k at the start of piece l, and on a closed curve the end of the
            // last at the start of the first.
            let joint = |t: f64, s: f64| {
                (l == k + 1 && same_parameter(t, range_k.1) && same_parameter(s, range_l.0))
                    || (closed
                        && k == 0
                        && l == count - 1
                        && same_parameter(t, range_k.0)
                        && same_parameter(s, range_l.1))
            };
            for p in &x.points {
                if !joint(p.t, p.s) {
                    hits.push((p.t, p.s, p.position));
                }
            }
        }
    }
    Ok(hits)
}

/// Step 4 for one curve: its edges between consecutive nodes, appended to `edges`. Consecutive passes of the same node
/// are one where the curve stays at the node between them (its middle lies within the linear resolution of the node,
/// `nodes` their positions), as where two intersections find one point at parameters a little apart; a curve that
/// leaves the node and comes back (a spline that crosses itself) passes it twice, with the loop between them as an
/// edge.
fn cut_curve(c: usize, curve: &EntityCurve, mut list: Vec<Occurrence>, nodes: &[Vec3], edges: &mut Vec<Edge>) {
    let period = curve.t1 - curve.t0;
    if curve.closed {
        for o in &mut list {
            o.t = representative_from(o.t, curve.t0, period);
        }
    }
    list.sort_by(|a, b| {
        compare_exact(
            a.t,
            b.t,
            "parameters on the same curve sorted exactly, an order with a tolerance would not be transitive",
        )
        .then(b.end.cmp(&a.end))
        .then(a.item.cmp(&b.item))
    });
    // Whether the curve stays at the node `item` from t to s: its middle within the linear resolution of the node.
    let stays = |t: f64, s: f64, item: usize| {
        curve
            .curve
            .eval((t + s) / 2.0)
            .coincides(nodes[item], LINEAR_RESOLUTION)
    };
    // Consecutive passes of the same node where the curve stays there are one; an end of the curve gives its exact
    // parameter.
    let mut stops: Vec<(f64, usize)> = Vec::with_capacity(list.len());
    let mut stop_is_end: Vec<bool> = Vec::with_capacity(list.len());
    for o in list {
        match stops.last_mut() {
            Some(last) if last.1 == o.item && stays(last.0, o.t, o.item) => {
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
        // The last stop and the first across the seam, at the same node where the curve stays there.
        let last = stops.len().saturating_sub(1);
        if stops.len() > 1 && stops[0].1 == stops[last].1 && stays(stops[last].0, stops[0].0 + period, stops[0].1) {
            stops.pop();
        }
        if stops.is_empty() {
            edges.push(edge(curve.t0, curve.t1, None, None));
            return;
        }
    } else if let [(_, node)] = stops[..] {
        // Start and end are one node and nothing lies between: one edge from the node back to it.
        edges.push(edge(curve.t0, curve.t1, Some(node), Some(node)));
        return;
    }
    for [(t0, a), (t1, b)] in consecutive_stops(&stops, curve.closed.then_some(period)) {
        edges.push(edge(t0, t1, Some(a), Some(b)));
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
    curves: &[NamedCurve],
    edges: Vec<Edge>,
    edges_of: &[ops::Range<usize>],
    overlaps: &[(usize, usize, CurveOverlap)],
) -> Vec<Edge> {
    let mut sets = DisjointSets::new(edges.len());
    for &(a, b, o) in overlaps {
        let on_b = &curves[b].curve;
        let (lo, hi) = o.second_range(on_b.closed.then_some(on_b.t1 - on_b.t0));
        for ea in edges_of[a].clone() {
            // The middle of an edge within the parameter resolution of an end of the overlap lies in it.
            let ma = middle_in(&edges[ea], &curves[a].curve, o.t0, o.t1);
            match Range::new(o.t0, o.t1).holds(ma) {
                Placement::Before | Placement::Beyond => continue,
                Placement::Within => {}
            }
            for eb in edges_of[b].clone() {
                let mb = middle_in(&edges[eb], &curves[b].curve, lo, hi);
                match Range::new(lo, hi).holds(mb) {
                    Placement::Before | Placement::Beyond => continue,
                    Placement::Within => {}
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
    let groups = sets.groups();
    let mut merged = Vec::new();
    let mut taken: Vec<Option<Edge>> = edges.into_iter().map(Some).collect();
    for group in groups {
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
fn unite_parallel(curves: &[NamedCurve], edges: &[Edge], sets: &mut DisjointSets) {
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

/// Step 5: the edges without the bridges ([`bridges`]). Loops of a single edge and edges without nodes are never
/// bridges; parallel edges between the same nodes are distinguished by the edge.
fn without_bridges(edges: Vec<Edge>, nodes: usize) -> Vec<Edge> {
    let ends: Vec<Option<(usize, usize)>> = edges.iter().map(|e| e.from.zip(e.to)).collect();
    edges
        .into_iter()
        .zip(bridges(nodes, &ends))
        .filter(|(_, b)| !b)
        .map(|(e, _)| e)
        .collect()
}
