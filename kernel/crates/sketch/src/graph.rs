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
//!
//!    **Copies.** In a Surface Sketch whose flat goes around ([`Sketch::turns`]), two curves also meet where one meets
//!    a copy of the other under Rᵏ on another turn, and a curve where it meets a copy of itself. The candidates are the
//!    turns whose copies of the box of the one can meet the box of the other ([`Turns::reaching`]), the pairs from the
//!    tree queried with the box moved back by Rᵏ; each copy is the curve moved by Rᵏ, its parameter kept, over the
//!    parts whose copies lie within the reach ([`Turns::copy_ranges`]): beyond the reach of a flat that turns about a
//!    centre, a copy would lie over the flat of another turn, the same place of the plane but another of the Faces.
//!    The one curve meets the copies with its own parts within the reach: beyond the cut it lies on nothing.
//!    The point on the other curve lies at R⁻ᵏ of the point on the one, a node of its own. Sections lying on a copy
//!    give intersection points at their ends; a curve lying on a copy of itself or on itself is `OverlapsItself`. A
//!    Surface Sketch restored from its content meets no copies until its feature hands its Faces over.
//! 3. **Nodes:** the end points of the curves (points of the sketch, and the ends of the strokes of texts, which are
//!    no points of the sketch), the intersection points and the marks; two that lie at most the linear resolution
//!    apart are one node (connected components). Its position is that of the sketch point with the smallest ID among
//!    them, otherwise that of the first end of a stroke, otherwise that of the first intersection point, otherwise
//!    that of the first mark. An intersection at the end of a curve thereby becomes its end point. A curve passes
//!    every node that lies on it within the linear resolution. A member farther than the linear resolution from its
//!    node lies at the end of a chain of close points. An intersection there is one at the node if both its curves
//!    pass the node: two curves that meet at a flat angle leave each other at a place that is only as sure as the
//!    rounding over the angle, and several that lie on each other each find another one. Any other member there is
//!    `Crowded`.
//! 4. **Edges:** every curve is cut at the parameters of its nodes; each piece between consecutive nodes is an edge,
//!    directed like the entity. A closed curve without nodes is one edge without nodes. For the regions, pieces lying
//!    on each other are one edge with several entities; its direction and curve are those of the entity with the
//!    smallest name, and it keeps every other piece with its range along its own curve and its direction: the edge is
//!    a piece of each of the curves.
//! 5. **Bridges:** for the regions, an edge on no cycle of the graph (Tarjan, O(nodes + edges)) bounds no area; on
//!    both its sides lies the same. All bridges go at once, which changes nothing for the other edges.

use std::ops;

use pm_geometric_algorithms::prelude::*;
use pm_geometric_algorithms::{CurveIntersection, CurveOverlap, DistanceCheck, IntersectionError, Turns};
use pm_geometry::{Curve, CurveEval, Frame, PCurve, Plane, representative_from, unroll};
use pm_naming::Name;
use pm_numerics::{
    Box2, Box3, BoxTree, Comparison, DisjointSets, LINEAR_RESOLUTION, Placement, Range, Vec3, bridges, classify,
    compare_exact, consecutive_stops,
};

use crate::curve::{EntityCurve, NamedCurve};
use crate::error::SketchError;
use crate::id::{EntityId, SketchPointId};
use crate::sketch::{Sketch, SketchSpace};

/// An edge of the arrangement: a piece of a curve between two nodes, directed like its entity.
///
/// Invariant: t0 < t1; `from` and `to` are both empty exactly for a closed curve without nodes; `others` holds the
/// pieces of the other curves lying on the edge, each curve once. Established by [`Sketch::arrangement`].
///
/// # Cost
/// 80 bytes, without an allocation where the edge lies on one curve; where it lies on several, one allocation of 32
/// bytes per other curve.
#[derive(Clone, Debug)]
pub struct ArrangementEdge {
    /// The curve the edge lies on, the one of the smallest name among those lying on each other.
    pub curve: usize,
    /// Start of the range on the curve.
    pub t0: f64,
    /// End of the range on the curve.
    pub t1: f64,
    /// The node at t0.
    pub from: Option<usize>,
    /// The node at t1.
    pub to: Option<usize>,
    /// The pieces of the other curves on the edge, by curve.
    pub others: Vec<OtherCurve>,
}

/// The piece of another curve that lies on an edge of the arrangement ([`ArrangementEdge::others`]): the edge is a
/// piece of that curve as well, over this range of it.
///
/// Invariant: t0 < t1, the range of the piece of the curve between the nodes of the edge, as an edge of that curve
/// has it (on a closed curve up to a multiple of the period). Established by [`Sketch::arrangement`].
///
/// # Cost
/// 32 bytes.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct OtherCurve {
    /// The index of the curve.
    pub curve: usize,
    /// Start of the range on that curve.
    pub t0: f64,
    /// End of the range on that curve.
    pub t1: f64,
    /// The curve runs in the direction of the edge.
    pub same: bool,
}

impl ArrangementEdge {
    /// The same edge as a piece of another curve that lies on it: over the range of that curve and in its direction,
    /// with the curve it was given by among the others.
    ///
    /// # Parameters
    /// - `k`: the position of the curve in [`ArrangementEdge::others`].
    ///
    /// # Preconditions
    /// `k` is a position in `others`.
    ///
    /// # Cost
    /// O(`others`), with an allocation for them.
    ///
    /// # Examples
    /// ```
    /// use pm_sketch::{ArrangementEdge, OtherCurve};
    ///
    /// // A piece of curve 0 from node 5 to node 6, on which curve 3 runs the other way.
    /// let back = OtherCurve { curve: 3, t0: 7.0, t1: 9.0, same: false };
    /// let edge = ArrangementEdge { curve: 0, t0: 0.0, t1: 2.0, from: Some(5), to: Some(6), others: vec![back] };
    /// let on = edge.on_other(0);
    /// assert_eq!((on.curve, on.t0, on.t1, on.from, on.to), (3, 7.0, 9.0, Some(6), Some(5)));
    /// assert_eq!(on.others, [OtherCurve { curve: 0, t0: 0.0, t1: 2.0, same: false }]);
    /// ```
    pub fn on_other(&self, k: usize) -> ArrangementEdge {
        let to = self.others[k];
        let (from, end) = if to.same {
            (self.from, self.to)
        } else {
            (self.to, self.from)
        };
        // Two curves run the same way where both run along the edge or both against it.
        let mut others: Vec<OtherCurve> = self
            .others
            .iter()
            .enumerate()
            .filter(|&(i, _)| i != k)
            .map(|(_, other)| OtherCurve {
                same: other.same == to.same,
                ..*other
            })
            .collect();
        others.push(OtherCurve {
            curve: self.curve,
            t0: self.t0,
            t1: self.t1,
            same: to.same,
        });
        others.sort_by_key(|other| other.curve);
        ArrangementEdge {
            curve: to.curve,
            t0: to.t0,
            t1: to.t1,
            from,
            to: end,
            others,
        }
    }
}

/// The graph of the curves of a sketch (see the module, steps 1 to 4): its curves, its nodes and its edges, the
/// pieces lying on each other one edge.
///
/// Invariant: every curve of an edge and every node it names is in the lists; the edges of every curve follow each
/// other along it. Established by [`Sketch::arranged`].
///
/// # Cost
/// A named curve per curve, a point per node, 80 bytes per edge ([`ArrangementEdge`]).
#[derive(Clone, Debug)]
pub struct Arrangement {
    /// The curves, in the order given: those of the entities ascending by entity.
    pub curves: Vec<NamedCurve>,
    /// The position of every node.
    pub nodes: Vec<Vec3>,
    /// The edges, by curve and along it.
    pub edges: Vec<ArrangementEdge>,
}

impl Arrangement {
    /// Step 5: the graph without its bridges, the edges on no cycle ([`bridges`]): in a plane every area lies on both
    /// sides of such an edge, so it bounds none. Loops of a single edge and edges without nodes are never bridges;
    /// parallel edges between the same nodes are distinguished by the edge. On the Faces of a Surface Sketch the
    /// flat is no plane graph of the Faces (a ring around a band runs from a point to its copy, a bridge in the
    /// flat), so its regions keep every edge.
    ///
    /// # Cost
    /// O(nodes + edges).
    pub fn without_bridges(self) -> Arrangement {
        let ends: Vec<Option<(usize, usize)>> = self.edges.iter().map(|e| e.from.zip(e.to)).collect();
        let bridge = bridges(self.nodes.len(), &ends);
        let edges = self
            .edges
            .into_iter()
            .zip(bridge)
            .filter(|(_, b)| !b)
            .map(|(e, _)| e)
            .collect();
        Arrangement { edges, ..self }
    }
}

/// An intersection point of two curves: an index into the curves with a ≤ b, the parameters on both, the point on
/// `a`, and the turn of the copy of `b` that meets `a` there (0 in the flat itself; `b` passes R⁻ᵗᵘʳⁿ of the point).
pub(crate) struct Hit {
    pub(crate) a: usize,
    pub(crate) b: usize,
    pub(crate) t: f64,
    pub(crate) s: f64,
    pub(crate) position: Vec3,
    pub(crate) turn: i32,
}

/// Where a curve passes a point of the arrangement: its parameter, the point, and whether it is an end of the curve.
#[derive(Clone, Copy)]
struct Occurrence {
    t: f64,
    item: usize,
    end: bool,
}

/// A point where two entities of a sketch meet, as step 2 finds it: a crossing, a touching or an end of a section
/// where they lie on each other, in the flat or, in a Surface Sketch that goes around, with a copy of the second on
/// another turn.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct EntityIntersection {
    /// The parameter on the first entity's curve.
    pub t: f64,
    /// The parameter on the second entity's curve.
    pub s: f64,
    /// The point on the first entity's curve, in the coordinates of the sketch.
    pub position: Vec3,
    /// The turn of the copy of the second entity that meets the first there: 0 where they meet in the flat; the
    /// second passes R⁻ᵗᵘʳⁿ of the point.
    pub turn: i32,
}

impl Sketch {
    /// The points where the curves named `a` and `b` meet, entities or strokes of texts ([`Sketch::named_curve`]), as
    /// the regions intersect them (step 2 with the linear resolution as the tolerance, construction geometry
    /// included), in the flat and on other turns, ascending by the parameter on `a`. Where `a` crosses itself or
    /// meets its own copy is no such point. Empty if either has no single curve (a point entity, a text) or is no
    /// curve of this sketch.
    ///
    /// # Errors
    /// [`SketchError::Degenerate`] for an entity without a valid curve; [`SketchError::IntersectionFailed`] if the
    /// intersection fails; [`SketchError::OverlapsItself`] if `a` lies on itself or on a copy of itself.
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
        let (hits, _) = intersections(&curves, 1, self.space(), self.turns())?;
        let mut points: Vec<EntityIntersection> = hits
            .iter()
            .filter(|h| h.b != h.a)
            .map(|h| EntityIntersection {
                t: h.t,
                s: h.s,
                position: h.position,
                turn: h.turn,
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

    /// The curve of an entity of a Surface Sketch, or the first stroke of a text, that lies on a copy of itself on
    /// another turn, so that the arrangement refuses it with [`SketchError::OverlapsItself`]: its name. None in a
    /// sketch that does not go around, and for an entity without a valid curve or one whose intersection with its copy
    /// fails, of which the arrangement says that.
    ///
    /// # Preconditions
    /// The entity exists in this sketch.
    ///
    /// # Cost
    /// O(1) per curve that no copy of itself can reach, else that of [`copy_hits`] for it alone; the curves are
    /// allocated.
    pub(crate) fn curve_over_itself(&self, entity: EntityId) -> Option<Name> {
        let turns = self.turns();
        turns.motion()?;
        self.entity_curves(entity).ok()?.into_iter().find_map(|curve| {
            let alone = std::slice::from_ref(&curve);
            let boxes = curve_boxes(alone);
            let own = Box2::new(boxes[0].min.xy(), boxes[0].max.xy());
            if turns.reaching(&own, &own).all(|turn| turn == 0) {
                return None;
            }
            match copy_hits(alone, 1, &boxes, &BoxTree::new(boxes.clone()), turns, &mut Vec::new()) {
                Err(SketchError::OverlapsItself(name)) => Some(name),
                Ok(()) | Err(_) => None,
            }
        })
    }

    /// Steps 1 to 4 of the arrangement (see the module) for the regions: the curves of every entity that is no
    /// construction geometry, without marks, the pieces lying on each other one edge. The regions of a planar sketch
    /// take it without its bridges ([`Arrangement::without_bridges`]); those of a Surface Sketch take every edge
    /// onto its Faces.
    ///
    /// # Errors
    /// [`SketchError::Degenerate`] for an entity without a valid curve; [`SketchError::IntersectionFailed`] if the
    /// intersection of two curves fails; [`SketchError::OverlapsItself`] for a curve that lies on itself or on a copy
    /// of itself; [`SketchError::Crowded`] for chains of close points.
    ///
    /// # Cost
    /// For n curves and k nodes: O(n log n) for the candidates, one intersection per candidate pair, O(k log k) for
    /// the nodes, and the joining of the edges lying on each other; the lists are allocated per call.
    pub fn arrangement(&self) -> Result<Arrangement, SketchError> {
        let mut curves = Vec::new();
        for (id, e) in self.own_entities() {
            if !e.construction {
                curves.extend(self.entity_curves(id)?);
            }
        }
        self.arranged(curves)
    }

    /// Steps 2 to 4 of the arrangement (see the module) for any named `curves`, without marks, the pieces lying on
    /// each other one edge: the arrangement of the entities for the regions ([`Sketch::arrangement`]), of the loops of
    /// walls for the walls of thin features. Curves without points of the sketch at their ends end at nodes of their
    /// own, as the strokes of a text do.
    ///
    /// # Errors
    /// [`SketchError::IntersectionFailed`] if the intersection of two curves fails; [`SketchError::OverlapsItself`] for
    /// a curve that lies on itself or on a copy of itself; [`SketchError::Crowded`] for chains of close points.
    ///
    /// # Cost
    /// As [`Sketch::arrangement`], without the curves of the entities.
    pub(crate) fn arranged(&self, curves: Vec<NamedCurve>) -> Result<Arrangement, SketchError> {
        let cuts = self.cut_curves(curves, &[])?;
        let edges = merge_overlapping(&cuts.curves, cuts.edges, &cuts.edges_of, &cuts.overlaps);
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
    /// [`SketchError::IntersectionFailed`] if the intersection of two curves fails; [`SketchError::OverlapsItself`] for
    /// a curve that lies on itself or on a copy of itself; [`SketchError::Crowded`] for chains of close points.
    ///
    /// # Cost
    /// O(n log n) for the candidates of n curves, one intersection per candidate pair, O(k log k) for k points and
    /// marks, a query of a tree of the curves per node; the lists of curves, points and edges are allocated per call.
    pub(crate) fn cut_curves(&self, curves: Vec<NamedCurve>, marks: &[Vec3]) -> Result<Cuts, SketchError> {
        let (hits, overlaps) = intersections(&curves, curves.len(), self.space(), self.turns())?;
        let Passes {
            nodes,
            occurrences,
            marks: mark_nodes,
            meeting,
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
            meeting,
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
        // Where the other curve of a hit with a copy passes it: R⁻ᵏ of the point, on its own turn.
        let mut on_b: Vec<usize> = (first_hit..first_hit + hits.len()).collect();
        for (h, hit) in hits.iter().enumerate() {
            if hit.turn != 0 {
                let motion = self
                    .turn_motion()
                    .expect("a hit with a copy lies in a sketch whose flat goes around")
                    .power(-hit.turn);
                on_b[h] = positions.len();
                positions.push(motion.apply(hit.position.xy()).with_z(0.0));
            }
        }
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
            occurrences[hit.a].push(Occurrence {
                t: hit.t,
                item: first_hit + h,
                end: false,
            });
            occurrences[hit.b].push(Occurrence {
                t: hit.s,
                item: on_b[h],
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
            crowded_nodes[node_of[i]] |= c && !(first_hit..first_mark).contains(&i);
        }
        for (c, list) in occurrences.iter_mut().enumerate() {
            passes_at_nodes(&curves[c].curve, list, (&nodes, &node_of), &crowded, &mut crowded_nodes);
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
        let mut meeting: Vec<Vec<usize>> = vec![Vec::new(); nodes.len()];
        for (h, hit) in hits.iter().enumerate().filter(|(_, hit)| hit.turn != 0) {
            meeting[node_of[first_hit + h]].push(hit.b);
            meeting[node_of[on_b[h]]].push(hit.a);
        }
        for list in &mut meeting {
            list.sort_unstable();
            list.dedup();
        }
        Ok(Passes {
            marks: (first_mark..first_mark + marks.len()).map(|m| node_of[m]).collect(),
            nodes,
            occurrences,
            meeting,
        })
    }
}

/// What step 3 gives: the nodes, where every curve passes them, the node of every mark, and per node the curves
/// that meet it on another turn.
///
/// Invariant: every item of an occurrence and every mark indexes `nodes`; `meeting` has one list per node, ascending
/// and each curve once. Established by [`Sketch::cut_curves`].
struct Passes {
    nodes: Vec<Vec3>,
    occurrences: Vec<Vec<Occurrence>>,
    marks: Vec<usize>,
    meeting: Vec<Vec<usize>>,
}

/// Steps 2 to 4 of the arrangement: the curves cut at their nodes, before the edges lying on each other are joined.
///
/// Invariant: `edges_of` has one range per curve, the ranges follow each other and cover `edges`, and the edges of a
/// curve run along it (an open curve from its start to its end, a closed one around from its first node); `passing`
/// and `meeting` have one list per node, the curves ascending and each once; `marks` has the node of every mark. Every
/// curve passes the nodes its edges begin and end at. Established by [`Sketch::cut_curves`].
pub(crate) struct Cuts {
    /// The curves, in the order given.
    pub(crate) curves: Vec<NamedCurve>,
    /// The position of every node.
    pub(crate) nodes: Vec<Vec3>,
    /// The edges, by curve and along it, none joined with another.
    pub(crate) edges: Vec<ArrangementEdge>,
    /// Per curve the range of its edges in `edges`.
    pub(crate) edges_of: Vec<ops::Range<usize>>,
    /// The sections where two curves lie on each other: the indices of both curves and the section.
    pub(crate) overlaps: Vec<(usize, usize, CurveOverlap)>,
    /// Per node the curves passing it.
    pub(crate) passing: Vec<Vec<usize>>,
    /// Per node the curves whose copies on another turn meet the curves passing it there (see the module): they cut
    /// there on the Faces without passing the node in the flat.
    pub(crate) meeting: Vec<Vec<usize>>,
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

/// Step 3, the intersections at the end of a chain of close points: moves each pass of `curve` in `list` that is an
/// item of `crowded` to where the curve passes the node of the item, of `nodes` by `node_of`: where another of its
/// passes is, or the place next to the node if that lies within the linear resolution of it. Marks the node in
/// `crowded_nodes` if the curve does not pass it there. The ends of the curve stay.
///
/// # Cost
/// O(passes of the curve) and a projection for each pass that is crowded.
fn passes_at_nodes(
    curve: &EntityCurve,
    list: &mut [Occurrence],
    (nodes, node_of): (&[Vec3], &[usize]),
    crowded: &[bool],
    crowded_nodes: &mut [bool],
) {
    let period = curve.t1 - curve.t0;
    for i in 0..list.len() {
        let Occurrence { t, item, end } = list[i];
        if end || !crowded[item] {
            continue;
        }
        let node = node_of[item];
        // On a closed curve the pass at the node may be written across the seam.
        let beside = |there: f64| match curve.closed {
            true => representative_from(there, t - period / 2.0, period),
            false => there,
        };
        // The same pass, not another one of a curve that comes back to the node: the curve is no farther from the node
        // halfway than at the intersection.
        let away = curve.curve.eval(t).dist(nodes[node]);
        let is_same_pass = |there: f64| curve.curve.eval((t + there) / 2.0).coincides(nodes[node], away);
        let passed = list
            .iter()
            .filter(|o| node_of[o.item] == node && !crowded[o.item])
            .map(|o| beside(o.t))
            .find(|&there| is_same_pass(there));
        let there = passed.or_else(|| {
            let (there, distance) = curve.curve.project(nodes[node], curve.t0, curve.t1);
            match classify(distance, LINEAR_RESOLUTION) {
                Comparison::Less | Comparison::Within => Some(beside(there)).filter(|&there| is_same_pass(there)),
                Comparison::Greater => None,
            }
        });
        match there {
            Some(there) => list[i].t = there,
            None => crowded_nodes[node] = true,
        }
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
/// O(occurrences) for the lists of the curves through each node. A query of a tree over the boxes of the curves per
/// node and a projection (closed form for lines and circles) per curve whose box contains the node and which does not
/// pass it yet: of circles that overlap closely all those around the node.
fn passes_through_nodes(curves: &[NamedCurve], nodes: &[Vec3], occurrences: &mut [Vec<Occurrence>]) {
    let tree = BoxTree::new(curve_boxes(curves));
    // The curves through each node, ascending.
    let mut through: Vec<Vec<usize>> = vec![Vec::new(); nodes.len()];
    for (c, list) in occurrences.iter().enumerate() {
        for o in list {
            through[o.item].push(c);
        }
    }
    for (n, &node) in nodes.iter().enumerate() {
        for c in tree.query(&Box3::from_point(node)) {
            if through[n].binary_search(&c).is_ok() {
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
/// are intersected as the curves of a sketch of `space` ([`intersect_in`]). Where the flat goes around by `turns`, the
/// curves meet copies too ([`copy_hits`]); the sections lying on each other are those in the flat itself.
///
/// # Errors
/// [`SketchError::IntersectionFailed`] with the names of the first pair whose intersection fails;
/// [`SketchError::OverlapsItself`] for a curve that lies on itself or on a copy of itself.
///
/// # Cost
/// O(n log n) for the candidates of n curves and one intersection per candidate pair, and per curve that may cross
/// itself those of [`self_hits`]; those of [`copy_hits`]; the lists are allocated.
#[allow(clippy::type_complexity, reason = "a step of the regions and of trimming")]
pub(crate) fn intersections(
    curves: &[NamedCurve],
    firsts: usize,
    space: SketchSpace,
    turns: Turns,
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
                    turn: 0,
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
                        turn: 0,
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
                turn: 0,
            });
        }
    }
    copy_hits(curves, firsts, &boxes, &tree, turns, &mut hits)?;
    Ok((hits, overlaps))
}

/// Step 2 with the copies on other turns (see the module), appended to `hits`: for every curve among the first
/// `firsts` and every turn k ≠ 0 whose copies can reach its box, the curves whose boxes its box moved back by Rᵏ meets,
/// each pair once (a later curve, or the curve itself on a later turn), the parts of the curve within the reach
/// intersected with the parts of the copy that lie within the reach. Nothing without R.
///
/// # Errors
/// [`SketchError::IntersectionFailed`] with the names of the pair whose intersection fails;
/// [`SketchError::OverlapsItself`] for a curve that lies on a copy of itself.
///
/// # Cost
/// Per curve its curve in the plane of the flat ([`GeometricAlgorithmsCurve::on_plane`]) and its parts within the reach
/// (two intersections with a line where the flat turns about a centre); per curve and turn a query of the tree, per
/// candidate pair the parts of the copy (two such intersections) and one intersection per pair of parts.
fn copy_hits(
    curves: &[NamedCurve],
    firsts: usize,
    boxes: &[Box3],
    tree: &BoxTree,
    turns: Turns,
    hits: &mut Vec<Hit>,
) -> Result<(), SketchError> {
    if turns.motion().is_none() {
        return Ok(());
    }
    let in_plane = |b: &Box3| Box2::new(b.min.xy(), b.max.xy());
    let all = in_plane(&boxes.iter().fold(Box3::empty(), |all, b| all.union(b)));
    // The curves of the flat, whose parts within the reach the turns find.
    let plane = Plane::new(Frame::WORLD);
    let flat: Vec<PCurve> = curves
        .iter()
        .map(|c| c.curve.curve.on_plane(&plane, c.curve.t0, c.curve.t1).0)
        .collect();
    for i in 0..firsts.min(curves.len()) {
        let own = in_plane(&boxes[i]);
        let ca = &curves[i].curve;
        let reached = turns
            .copy_ranges(&flat[i], (ca.t0, ca.t1), 0)
            .map_err(|_| SketchError::IntersectionFailed {
                a: curves[i].name.clone(),
                b: curves[i].name.clone(),
            })?;
        for k in turns.reaching(&own, &all) {
            if k == 0 {
                continue;
            }
            // The boxes whose copies under Rᵏ meet the box of i: those that meet it moved back by R⁻ᵏ.
            let back = turns.power(-k);
            let moved = Box2::from_points(own.corners().map(|c| back.apply(c)));
            let query = Box3::new(moved.min.with_z(boxes[i].min.z), moved.max.with_z(boxes[i].max.z));
            let forward = turns.power(k).in_space();
            for j in tree.query(&query) {
                if j < i || (j == i && k < 0) {
                    continue;
                }
                let failed = |_| SketchError::IntersectionFailed {
                    a: curves[i].name.clone(),
                    b: curves[j].name.clone(),
                };
                let cb = &curves[j].curve;
                let copy = cb
                    .curve
                    .similar(&forward)
                    .expect("a rigid motion moves every curve, keeping its parameter");
                let parts = turns.copy_ranges(&flat[j], (cb.t0, cb.t1), k).map_err(failed)?;
                for (&own_part, &part) in reached.iter().flat_map(|a| parts.iter().map(move |b| (a, b))) {
                    let x = intersect_in(SketchSpace::Planar, &ca.curve, own_part, &copy, part).map_err(failed)?;
                    if j == i && !x.overlaps.is_empty() {
                        return Err(SketchError::OverlapsItself(curves[i].name.clone()));
                    }
                    let ends = x.overlaps.iter().flat_map(|o| [(o.t0, o.s0), (o.t1, o.s1)]);
                    let points = x.points.iter().map(|p| (p.t, p.s));
                    for (t, s) in points.chain(ends) {
                        hits.push(Hit {
                            a: i,
                            b: j,
                            t,
                            s,
                            position: ca.curve.eval(t),
                            turn: k,
                        });
                    }
                }
            }
        }
    }
    Ok(())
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
pub(crate) fn intersect_in(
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

/// The points where the curve `arranged` crosses or touches itself, (t, s, position) with t < s
/// ([`GeometricAlgorithmsCurve::self_crossings`] in the plane of the sketch or in space): none for a line, a circle or
/// an ellipse.
///
/// # Errors
/// [`SketchError::OverlapsItself`] with the name of the curve where it lies on itself along a section, as a spline does
/// that turns and runs back along itself within the linear resolution: an edge there would be a piece of the same curve
/// twice. [`SketchError::IntersectionFailed`] with its name if the intersection of two of its pieces fails.
///
/// # Cost
/// That of [`GeometricAlgorithmsCurve::self_crossings`].
fn self_hits(arranged: &NamedCurve, space: SketchSpace) -> Result<Vec<(f64, f64, Vec3)>, SketchError> {
    let EntityCurve {
        curve, t0, t1, closed, ..
    } = &arranged.curve;
    let normal = match space {
        SketchSpace::Planar => Some(Vec3::Z),
        SketchSpace::Spatial => None,
    };
    let x = curve
        .self_crossings((*t0, *t1), *closed, LINEAR_RESOLUTION, normal)
        .map_err(|_| SketchError::IntersectionFailed {
            a: arranged.name.clone(),
            b: arranged.name.clone(),
        })?;
    if !x.overlaps.is_empty() {
        return Err(SketchError::OverlapsItself(arranged.name.clone()));
    }
    Ok(x.points.iter().map(|p| (p.t, p.s, p.position)).collect())
}

/// Step 4 for one curve: its edges between consecutive nodes, appended to `edges`. Consecutive passes of the same node
/// are one where the curve stays there between them (its middle lies within the linear resolution of the node, `nodes`
/// their positions, or of the first pass, as the node may lie that far off the curve), as where two intersections find
/// one point at parameters a little apart; a curve that leaves the node and comes back (a spline that crosses itself)
/// passes it twice, with the loop between them as an edge.
fn cut_curve(
    c: usize,
    curve: &EntityCurve,
    mut list: Vec<Occurrence>,
    nodes: &[Vec3],
    edges: &mut Vec<ArrangementEdge>,
) {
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
    // Whether the curve stays at the node `item` from t to s.
    let stays = |t: f64, s: f64, item: usize| {
        let middle = curve.curve.eval((t + s) / 2.0);
        middle.coincides(nodes[item], LINEAR_RESOLUTION) || middle.coincides(curve.curve.eval(t), LINEAR_RESOLUTION)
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
    let edge = |t0: f64, t1: f64, from: Option<usize>, to: Option<usize>| ArrangementEdge {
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
fn middle_in(edge: &ArrangementEdge, curve: &EntityCurve, lo: f64, hi: f64) -> f64 {
    let m = (edge.t0 + edge.t1) / 2.0;
    if curve.closed {
        unroll(m, (lo + hi) / 2.0, curve.t1 - curve.t0)
    } else {
        m
    }
}

/// Step 4, the edges lying on each other: joined into one edge on the curve of the smallest name, which keeps the
/// others with their ranges and their direction. An edge lies in an overlap if its middle does, on both curves; on a
/// closed second curve the overlap is taken in its direction across the seam of the range
/// ([`CurveOverlap::second_range`]), e.g. an arc of a circle that runs over the start of the circle drawn on top of it.
fn merge_overlapping(
    curves: &[NamedCurve],
    edges: Vec<ArrangementEdge>,
    edges_of: &[ops::Range<usize>],
    overlaps: &[(usize, usize, CurveOverlap)],
) -> Vec<ArrangementEdge> {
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
    let mut taken: Vec<Option<ArrangementEdge>> = edges.into_iter().map(Some).collect();
    for group in groups {
        let primary = *group
            .iter()
            .min_by(|&&x, &&y| {
                let (cx, cy) = (taken[x].as_ref(), taken[y].as_ref());
                let name = |e: Option<&ArrangementEdge>| &curves[e.expect("not taken yet").curve].name;
                name(cx).cmp(name(cy))
            })
            .expect("a group has a member");
        let primary_flipped = sets.find_oriented(primary).1;
        let others: Vec<OtherCurve> = group
            .iter()
            .filter(|&&e| e != primary)
            .map(|&e| {
                let other = taken[e].as_ref().expect("not taken yet");
                OtherCurve {
                    curve: other.curve,
                    t0: other.t0,
                    t1: other.t1,
                    same: sets.find_oriented(e).1 == primary_flipped,
                }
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
fn unite_parallel(curves: &[NamedCurve], edges: &[ArrangementEdge], sets: &mut DisjointSets) {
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
