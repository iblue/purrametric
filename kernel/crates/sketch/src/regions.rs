//! Regions: the connected areas of the plane that the entities of a sketch bound without one running through them.
//!
//! The usual method for an arrangement of curves: the curves cut at their intersections into a plane graph
//! ([`crate::graph`], steps 1–5), the edges ordered at every node by their angle, and the boundaries of the areas
//! traced as cycles, every area to the left of its boundary. Then:
//!
//! 6. **Order at the nodes:** counterclockwise by the tangent leaving the node; on a tie within the angular
//!    resolution by signed curvature; curves equal in both touch to second order: `IntersectionFailed`.
//! 7. **Cycles:** every edge has two sides. From every side not yet visited, in the order of the edges, a cycle is
//!    traced: at the end node it goes on with the edge that follows the reverse of the arriving one clockwise, the
//!    one that turns most to the left. An edge without nodes is a cycle of its own with each side.
//! 8. **Orientation:** the signed area of every cycle in closed form. Positive: the outer contour of a bounded area.
//!    Negative: the outer boundary of a connected component of the graph, seen from outside. Within the sketch
//!    resolution times the diagonal of its box (`area_sense`), the cycle bounds no area: two of its curves lie
//!    on each other unrecognised, `IntersectionFailed`.
//! 9. **Nesting:** every negative cycle is a hole of the smallest positive cycle of another component that contains
//!    it; in none, it bounds the unbounded area and goes. Containment is tested at the middle of an edge of the
//!    negative cycle by a ray towards +x that counts the crossings of the candidate with sign (upwards +1, downwards
//!    −1): 1 inside, 0 outside. If the ray meets a node, touches an edge or crosses one within the linear resolution
//!    of the point, the middle of the next edge is taken; if every middle is degenerate, the quarters of the edges,
//!    then the eighths, and so on (`CONTAINMENT_PROBE_DEPTH`). Two components never intersect, so the cycles nest.
//! 10. **Regions:** every positive cycle with its holes, as loops of one segment per edge. Its nesting is the number
//!     of components around its own: 0 if the negative cycle of its component is a hole of none, else one more than
//!     the nesting of the region that has it as a hole.
//! 11. **Bounds:** every entity of every edge with the side the region lies on, seen in its direction.
//! 12. **Names:** `Region(sketch)` with a link `Twin` whose key is `Evidence::Bounded(bounds)`; regions with equal
//!     bounds are ranked by their box, and all regions share one split group of their keys and boxes.
//!
//! Every decision about position falls with the linear resolution, which matches the planar sheet that is built from
//! a profile and lies an order of magnitude above the sketch resolution a solved sketch satisfies: a point with
//! `PointOnCurve` lies surely on its curve.
//!
//! **Cost** for n entities, k intersection points and e edges: O(n log n) for the candidates, one intersection per
//! candidate pair (closed forms for lines and circles, about 1 µs), O(e log e) for the order at the nodes, O(e) for
//! the tracing, per negative cycle a query of a tree over the boxes of the positive cycles and a ray per candidate
//! whose box meets its own (a candidate that contains it has its points in its box). A sketch of 50 entities takes
//! well under 1 ms. The lists of
//! curves, points, edges and cycles are allocated per call; regions are computed after a solve, not while dragging.
//!
//! Rejected: a ray with parity per region instead of tracing (it says whether a point lies in an area, not which
//! edges bound it); regions only from closed chains of shared points (a line through a circle would give no halves,
//! which is exactly what users draw to divide a profile); rejecting entities on each other (drawing a line twice is a
//! common slip, and as one edge it does no harm); keeping bridges as slits (an extrusion would make a wall of no
//! thickness from them).

use std::cmp::Ordering;
use std::sync::Arc;

use pm_geometric_algorithms::prelude::*;
use pm_geometric_algorithms::{DistanceCheck, Polygon, Triangulation};
use pm_geometry::{Curve, CurveEval, Line};
use pm_naming::{Bound, Evidence, Link, LinkKind, Name, RegionSide, SplitGroup, Token};
use pm_numerics::{
    Box3, BoxTree, Comparison, DisjointSets, LINEAR_RESOLUTION, Vec3, compare_exact, compare_with_tolerance,
    larger_exact, part_bound,
};

use crate::area_sense;
use crate::curve::EntityCurve;
use crate::error::SketchError;
use crate::graph::Arrangement;
use crate::id::SketchObject;
use crate::loops::{SketchLoop, SketchSegment};
use crate::order::{counterclockwise, departure};
use crate::sketch::Sketch;

/// Factor of the overshoot of the ray of the containment test beyond the box of the candidate, in linear
/// resolutions: twice the tolerance of the intersection, so that no crossing within the tolerance lies at the end of
/// the ray.
const RAY_OVERSHOOT_FACTOR: f64 = 2.0;

/// The number of steps by which [`Region::interior_points`] shrinks its move into the region, each by a factor of 4:
/// from a quarter of the diagonal of the box of the region down to 4⁻¹² ≈ 6·10⁻⁸ of it, which reaches into a region of
/// a metre that is 6·10⁻⁵ mm wide, below the minimum size of a feature at the linear resolution.
const INTERIOR_OFFSET_STEPS: u32 = 12;

/// Depth of the dyadic refinement of the points at which step 9 tests containment: at depth k every edge of the
/// negative cycle offers the points at the odd multiples of 2^−k of its parameter range, depth 1 being its middle.
/// Depth 6 tries 63 points per edge.
///
/// The middles alone do not suffice: a cycle of one edge (a circle) has a single middle, and it lies on the height of
/// the circle's center, where a node of a concentric arc ending on a tangent line lies, too. A ray decides wherever
/// its height avoids the nodes and turning points of the candidate by the linear resolution; these are finitely many
/// heights, and every negative cycle bounds an area, so it has a non-horizontal edge whose points at distinct dyadic
/// parameters lie at distinct heights. Each degenerate height excludes at most one point per monotone piece of the
/// edge, so the search fails only if the candidate has a node or turning point at the height of every one of the 63
/// points. The coincidences of a symmetric construction hit the middle (depth 1) or the quarters (depth 2); six
/// depths leave a wide margin, and their cost arises only in the degenerate case.
const CONTAINMENT_PROBE_DEPTH: u32 = 6;

/// A region of a planar sketch: a connected area bounded by its entities.
///
/// Invariant: `loops[0]` is the outer contour, counterclockwise seen from +z; the further loops are the holes,
/// clockwise; every loop has the area to its left. `bounds` is sorted like `Evidence::Bounded`. Established by
/// [`Sketch::regions`].
#[derive(Clone, Debug)]
pub struct Region {
    /// `Region(Sketch 1) ‹Sketch 1: Twin, Bounded(…)›`.
    pub name: Name,
    /// The bounding entities with the side the region lies on, those of the holes included; sorted by entity, then
    /// side.
    pub bounds: Vec<Bound>,
    /// The boundary: the outer contour, then the holes. One segment per edge of the graph, also where an entity runs
    /// on at a node.
    pub loops: Vec<SketchLoop>,
    /// The box of the outer contour, in the coordinates of the sketch.
    pub bounding_box: Box3,
    /// The number of connected components of the sketch whose areas surround this region's component (step 10): 0 for
    /// a region of an outermost contour, 1 for one in a hole of such a region, and so on.
    pub nesting: usize,
}

impl Region {
    /// The triangulation of the region in the sketch's coordinates: its loops as polygons sampled within `chord` and
    /// `angle` ([`SketchLoop::polygon`]), triangulated with the loops as boundary. Returns the points (z = 0) and
    /// three indices per triangle, counterclockwise seen from +z.
    ///
    /// # Preconditions
    /// `chord` > 0; `angle` > 0; the sampled loops do not cross: the loops of a region touch only at nodes, and a
    /// chord stays within the region except on curves closer than it, which the regions' minimum distance rules out
    /// for a chord far below the size of the sketch.
    ///
    /// # Cost
    /// The sampling of every segment and the triangulation, O(n^1.5) for n points.
    pub fn mesh(&self, chord: f64, angle: f64) -> (Vec<Vec3>, Vec<u32>) {
        let polygons: Vec<Polygon> = self.loops.iter().map(|l| l.polygon(chord, angle)).collect();
        let triangulation = Triangulation::new(&polygons).expect("the sampled loops of a region do not cross");
        let points = triangulation.points().iter().map(|p| p.with_z(0.0)).collect();
        let triangles = triangulation
            .triangles()
            .flat_map(|t| triangulation.corners(t))
            .collect();
        (points, triangles)
    }

    /// Whether the point `p` of the plane of the sketch lies inside the region: inside its outer contour and outside
    /// its holes, by the rays of step 9 against every loop. Empty where a ray does not decide (it meets a node, touches
    /// or runs along an edge, or `p` lies within the linear resolution of a loop).
    ///
    /// # Cost
    /// Per loop a ray against each of its segments.
    pub fn contains_point(&self, p: Vec3) -> Option<bool> {
        let mut sum = 0;
        for lane in &self.loops {
            sum += winding(p, lane, &self.bounding_box)?;
        }
        match sum {
            0 => Some(false),
            1 => Some(true),
            w => panic!("a point lies inside the loops of a region 0 or 1 times, got {w}"),
        }
    }

    /// Points inside the region, away from its loops: per point of its outer contour (in the order of the points of
    /// step 9), the first point moved into the region perpendicular to the contour by a quarter of the diagonal of its
    /// box, or a sixteenth, and so on down to [`INTERIOR_OFFSET_STEPS`] steps, that the region contains
    /// ([`Region::contains_point`]). None for a region thinner than the smallest step everywhere. Fills a gap:
    /// whoever relates the regions of two arrangements of the same curves, one with more curves than the other, asks
    /// which region of the coarser one holds a region of the finer one, which a point inside the finer region decides
    /// where the rays of the coarser one decide at it; several points, because a point at the height of a node of the
    /// other arrangement leaves its ray undecided.
    ///
    /// # Cost
    /// Lazily, per point one evaluation and at most [`INTERIOR_OFFSET_STEPS`] tests of [`Region::contains_point`].
    pub fn interior_points(&self) -> impl Iterator<Item = Vec3> + '_ {
        let size = self.bounding_box.diagonal();
        let lane = &self.loops[0];
        (1..=CONTAINMENT_PROBE_DEPTH)
            .flat_map(move |depth| {
                let parts = 1_usize << depth;
                lane.segments.iter().flat_map(move |segment| {
                    (1..parts)
                        .step_by(2)
                        .map(move |i| (segment, part_bound(segment.t0, segment.t1, parts, i)))
                })
            })
            .filter_map(move |(segment, t)| {
                let along = segment.curve.derivative(t).normalized()?;
                let along = if segment.reversed { -along } else { along };
                // The region lies to the left of its loops.
                let inward = Vec3::Z.cross(along);
                let on = segment.curve.eval(t);
                (1..=INTERIOR_OFFSET_STEPS)
                    .map(|k| on + inward * (size / (4_u32.pow(k) as f64)))
                    .find(|&p| self.contains_point(p) == Some(true))
            })
    }

    /// True if the region belongs to the profile of the sketch as a whole: by the even-odd rule, a region whose nesting
    /// is even. A contour inside another one is a hole of it, a contour inside that hole is solid again; the regions
    /// that divide one contour (e.g. by a line through it) all belong to it.
    ///
    /// # Cost
    /// O(1).
    pub fn in_sketch_profile(&self) -> bool {
        self.nesting.is_multiple_of(2)
    }

    /// True if this region lies in a hole of `other`: `other` has holes, and this region lies inside its outer contour,
    /// which for a region other than `other` means in one of its holes, since the regions of a sketch do not overlap.
    /// A region that shares an edge with the outer contour of `other` lies on its other side, outside. Otherwise it is
    /// decided exactly as the nesting of step 9: at the first point of the outer contour of this region for which a
    /// ray towards +x decides against the outer contour of `other`; points on that contour (where the regions touch
    /// at a node) do not decide.
    ///
    /// The shared edge comes first because rays may not decide at all for a neighbour: a half disc whose arc lies on
    /// the outer contour of `other` and whose diameter runs along a horizontal line of it gives no point whose ray
    /// decides.
    ///
    /// Decision (the translator of the library sampled both regions into polygons and tested a point of a
    /// triangulation): a crescent between two arcs of a large sketch tapers to tips thinner than any chord relative to
    /// the size of the sketch, and its sampled loops crossed there, so that the triangulation failed. The rays of step
    /// 9 need no sampling. Rejected: a finer chord, which only moves the thickness at which the tips cross.
    ///
    /// # Preconditions
    /// Both regions come from the same solved sketch; a ray from one of the tried points decides (see
    /// [`CONTAINMENT_PROBE_DEPTH`]).
    ///
    /// # Cost
    /// A comparison of every pair of segments of both outer contours, then per tried point a ray against every segment
    /// of the outer contour of `other`; usually the first point decides.
    pub fn lies_in_hole_of(&self, other: &Region) -> bool {
        if self.name == other.name || other.loops.len() < 2 {
            return false;
        }
        let contour = &other.loops[0].segments;
        let same = |a: f64, b: f64| {
            compare_exact(
                a,
                b,
                "ends of segments of one arrangement: a shared edge has the same numbers on both sides",
            ) == Ordering::Equal
        };
        let shared = |s: &SketchSegment| {
            contour
                .iter()
                .any(|o| o.entity == s.entity && same(o.t0, s.t0) && same(o.t1, s.t1))
        };
        if self.loops[0].segments.iter().any(shared) {
            return false;
        }
        for p in probes(&self.loops[0]) {
            if !other.bounding_box.contains(p) {
                return false;
            }
            match winding(p, &other.loops[0], &other.bounding_box) {
                Some(0) => return false,
                Some(1) => return true,
                Some(w) => panic!("a point of another region lies inside a simple contour 0 or 1 times, got {w}"),
                None => continue,
            }
        }
        panic!(
            "every point of a contour up to depth {CONTAINMENT_PROBE_DEPTH} lies on the contour of the other region or \
             gives a degenerate ray towards it"
        )
    }

    /// The entities that lie on `segment`, a segment of a loop of this region: the entity it comes from, then those
    /// that step 4 joined into its edge because they lie on it within the linear resolution (e.g. a line drawn twice,
    /// or the side of a rectangle on the side of another), in the order of the bounds. Every entity of an edge bounds
    /// the regions on its sides (step 11), so the candidates are the bounds of this region; each is measured by the
    /// largest distance of the segment from the range of its curve, the measurement of step 4.
    /// Enumeration is lazy and borrows the names; it allocates no list of coincident sources.
    ///
    /// # Preconditions
    /// `segment` is a segment of a loop of this region, and this region one of the regions of `sketch`.
    ///
    /// # Cost
    /// Per other entity among the bounds whose box meets that of the segment its curve and a measurement of the
    /// largest distance ([`GeometricAlgorithmsCurve::max_distance_to_piece`]), which stops at the first point off it.
    pub fn entities_on<'a>(&'a self, segment: &'a SketchSegment, sketch: &'a Sketch) -> impl Iterator<Item = &'a Name> {
        // The bounds are sorted by entity: an entity bounding on both sides comes twice in a row.
        std::iter::once(&segment.entity).chain(self.bounds.chunk_by(|a, b| a.entity == b.entity).filter_map(
            move |bounds| {
                let entity = &bounds[0].entity;
                if *entity == segment.entity {
                    return None;
                }
                let Ok(SketchObject::Entity(id)) = sketch.object(entity) else {
                    panic!(
                        "the bound {} of a region of the sketch is no entity of it",
                        entity.to_text()
                    );
                };
                let curve = sketch
                    .entity_curve(id)
                    .ok()
                    .flatten()
                    .expect("an entity that bounds a region has a curve: the regions fail for a degenerate one");
                segment.lies_on(&curve).then_some(entity)
            },
        ))
    }
}

impl SketchSegment {
    /// True if this segment lies on `curve`, within its range: its largest distance from that range is within the
    /// linear resolution. Also true for an entity that bounds no region, such as a construction line.
    ///
    /// # Cost A box test and a measurement of the largest distance
    /// ([`GeometricAlgorithmsCurve::max_distance_to_piece`]), which stops at the first point off it.
    pub fn lies_on(&self, curve: &EntityCurve) -> bool {
        let reach = self.bounding_box().expanded(LINEAR_RESOLUTION);
        if !curve.curve.bounding_box(curve.t0, curve.t1).intersects(&reach) {
            return false;
        }
        matches!(
            self.curve
                .max_distance_to_piece(&curve.curve, self.t0, self.t1, curve.t0, curve.t1, LINEAR_RESOLUTION),
            DistanceCheck::Within(_)
        )
    }
}

/// A cycle of sides of edges: dart 2·e runs edge e in its direction, dart 2·e + 1 against it.
struct Cycle {
    darts: Vec<usize>,
    lane: SketchLoop,
    area: f64,
    /// The sense of the cycle by its area ([`area_sense`] over the diagonal of its box): positive, the outer contour of a bounded area, or
    /// negative, the outer boundary of a component; never `Within`, which fails in [`cycles`].
    positive: bool,
    component: usize,
    bounding_box: Box3,
}

impl Sketch {
    /// The regions of the solved sketch (see the module), sorted by name. Point entities and construction geometry
    /// bound nothing.
    ///
    /// # Errors
    /// [`SketchError::Degenerate`] for an entity without a valid curve at its solved position;
    /// [`SketchError::IntersectionFailed`] if an intersection fails, two curves touch at a node to second order, or a
    /// cycle bounds no area wider than the sketch resolution (two of its curves lie on each other unrecognised);
    /// [`SketchError::Crowded`] for chains of close points.
    ///
    /// # Cost
    /// See the module.
    pub fn regions(&self) -> Result<Vec<Region>, SketchError> {
        let arrangement = self.arrangement()?;
        let cycles = cycles(&arrangement)?;
        let mut holes: Vec<Vec<usize>> = vec![Vec::new(); cycles.len()];
        // The positive cycle whose hole the negative cycle of a component is, by component; none for an outermost one.
        let components = cycles.iter().map(|c| c.component + 1).max().unwrap_or(0);
        let mut surrounding: Vec<Option<usize>> = vec![None; components];
        // Only a positive cycle whose box meets the box of a negative one can contain it: a tree over the boxes of
        // the positive cycles finds those, so that a sketch of thousands of holes does not test every pair.
        let positives: Vec<usize> = (0..cycles.len()).filter(|&c| cycles[c].positive).collect();
        let tree = BoxTree::new(positives.iter().map(|&c| cycles[c].bounding_box).collect());
        for (n, negative) in cycles.iter().enumerate().filter(|(_, c)| !c.positive) {
            let mut container: Option<usize> = None;
            for p in tree.query(&negative.bounding_box).into_iter().map(|i| positives[i]) {
                let positive = &cycles[p];
                if positive.component == negative.component || !contains(positive, negative) {
                    continue;
                }
                if container.is_none_or(|c| {
                    compare_exact(
                        positive.area,
                        cycles[c].area,
                        "areas of cycles that contain the same one and so nest, the inner one smaller by the area \
                         between them: the smallest is the container",
                    ) == Ordering::Less
                }) {
                    container = Some(p);
                }
            }
            if let Some(c) = container {
                holes[c].push(n);
                surrounding[negative.component] = Some(c);
            }
        }
        let nesting = nestings(&cycles, &surrounding);
        let mut regions: Vec<(Vec<Bound>, Vec<SketchLoop>, Box3, usize)> = Vec::new();
        for (p, outer) in cycles.iter().enumerate().filter(|(_, c)| c.positive) {
            let members: Vec<&Cycle> = std::iter::once(outer)
                .chain(holes[p].iter().map(|&h| &cycles[h]))
                .collect();
            let mut bounds = Vec::new();
            for cycle in &members {
                for &d in &cycle.darts {
                    let (edge, forward) = (&arrangement.edges[d / 2], d.is_multiple_of(2));
                    let side = |along: bool| if along { RegionSide::Left } else { RegionSide::Right };
                    bounds.push(Bound {
                        entity: arrangement.curves[edge.curve].name.clone(),
                        side: side(forward),
                    });
                    for &(other, same) in &edge.others {
                        bounds.push(Bound {
                            entity: arrangement.curves[other].name.clone(),
                            side: side(forward == same),
                        });
                    }
                }
            }
            let Evidence::Bounded(bounds) = Evidence::bounded(bounds) else {
                unreachable!("Evidence::bounded builds bounds");
            };
            let loops = members.iter().map(|c| c.lane.clone()).collect();
            regions.push((bounds, loops, outer.bounding_box, nesting[outer.component]));
        }
        Ok(self.named(regions))
    }

    /// Step 12: names the regions and sorts them by name.
    fn named(&self, regions: Vec<(Vec<Bound>, Vec<SketchLoop>, Box3, usize)>) -> Vec<Region> {
        let base = Name::created(self.name().clone(), Token::Region, Vec::new());
        let evidence = regions.iter().map(|r| Evidence::Bounded(r.0.clone())).collect();
        let boxes = regions.iter().map(|r| r.2).collect();
        let group = Arc::new(SplitGroup::ranked(evidence, boxes));
        let keys = group.keys().to_vec();
        let mut named: Vec<Region> = regions
            .into_iter()
            .zip(keys)
            .map(|((bounds, loops, bounding_box, nesting), key)| Region {
                name: Name::linked(
                    base.clone(),
                    Link::new(LinkKind::Twin, self.name().clone(), key, Some(Arc::clone(&group))),
                ),
                bounds,
                loops,
                bounding_box,
                nesting,
            })
            .collect();
        named.sort_by(|a, b| a.name.cmp(&b.name));
        named
    }
}

/// Step 10: the nesting of every component, by component: 0 if it lies in no other, else one more than the nesting of
/// the component of the positive cycle that surrounds it (`surrounding`, by component).
///
/// The surroundings form a forest: a component lies in the smallest positive cycle of another component that contains
/// it, whose area is larger than its own, so no chain returns to where it began.
///
/// # Cost
/// O(c · d) for c components nested d deep, no allocation besides the result.
fn nestings(cycles: &[Cycle], surrounding: &[Option<usize>]) -> Vec<usize> {
    (0..surrounding.len())
        .map(|component| {
            let mut nesting = 0;
            let mut current = surrounding[component];
            while let Some(c) = current {
                nesting += 1;
                current = surrounding[cycles[c].component];
            }
            nesting
        })
        .collect()
}

/// Steps 6 to 8 and the components of step 9: every cycle of the arrangement with its loop, area and component.
fn cycles(arrangement: &Arrangement) -> Result<Vec<Cycle>, SketchError> {
    let edges = &arrangement.edges;
    let curves = &arrangement.curves;
    let darts = 2 * edges.len();
    let start_node = |d: usize| {
        if d.is_multiple_of(2) {
            edges[d / 2].from
        } else {
            edges[d / 2].to
        }
    };
    let end_node = |d: usize| {
        if d.is_multiple_of(2) {
            edges[d / 2].to
        } else {
            edges[d / 2].from
        }
    };
    // Step 6: the darts leaving every node, counterclockwise.
    let mut leaving: Vec<Vec<usize>> = vec![Vec::new(); arrangement.nodes.len()];
    for d in 0..darts {
        if let Some(n) = start_node(d) {
            leaving[n].push(d);
        }
    }
    let mut position = vec![0; darts];
    for list in &mut leaving {
        let departures: Vec<_> = list
            .iter()
            .map(|&d| {
                let e = &edges[d / 2];
                let curve = &curves[e.curve].curve.curve;
                if d.is_multiple_of(2) {
                    departure(curve, e.t0, true)
                } else {
                    departure(curve, e.t1, false)
                }
            })
            .collect();
        let order = counterclockwise(&departures).map_err(|(i, j)| SketchError::IntersectionFailed {
            a: curves[edges[list[i] / 2].curve].name.clone(),
            b: curves[edges[list[j] / 2].curve].name.clone(),
        })?;
        *list = order.iter().map(|&k| list[k]).collect();
        for (k, &d) in list.iter().enumerate() {
            position[d] = k;
        }
    }
    // Components: nodes joined by edges; an edge without nodes is a component of its own.
    let mut sets = DisjointSets::new(arrangement.nodes.len() + edges.len());
    for e in edges.iter() {
        if let (Some(a), Some(b)) = (e.from, e.to) {
            sets.union(a, b);
        }
    }
    // Step 7: trace from every unvisited side.
    let mut visited = vec![false; darts];
    let mut cycles = Vec::new();
    for first in 0..darts {
        if visited[first] {
            continue;
        }
        let mut trace = Vec::new();
        let mut d = first;
        loop {
            visited[d] = true;
            trace.push(d);
            let Some(node) = end_node(d) else {
                break;
            };
            let list = &leaving[node];
            let twin = d ^ 1;
            d = list[(position[twin] + list.len() - 1) % list.len()];
            if d == first {
                break;
            }
        }
        let segments: Vec<SketchSegment> = trace
            .iter()
            .map(|&d| {
                let e = &edges[d / 2];
                SketchSegment {
                    curve: curves[e.curve].curve.curve.clone(),
                    t0: e.t0,
                    t1: e.t1,
                    reversed: !d.is_multiple_of(2),
                    entity: curves[e.curve].name.clone(),
                }
            })
            .collect();
        let corners: Vec<Vec3> = trace
            .iter()
            .filter_map(|&d| start_node(d).map(|n| arrangement.nodes[n]))
            .collect();
        let bounding_box = segments.iter().fold(Box3::empty(), |b, s| b.union(&s.bounding_box()));
        let lane = SketchLoop { segments, corners };
        let component = match start_node(first) {
            Some(n) => sets.find(n),
            None => sets.find(arrangement.nodes.len() + first / 2),
        };
        // A cycle whose area is no wider than the sketch resolution bounds no area: two of its curves lie on each
        // other within the resolution without the intersection having found them lying on each other.
        let area = lane.signed_area();
        let positive = match area_sense(area, bounding_box.diagonal()) {
            Comparison::Greater => true,
            Comparison::Less => false,
            Comparison::Within => {
                let segment = |s: Option<&SketchSegment>| {
                    s.expect("a cycle has a segment per dart, and at least one dart")
                        .entity
                        .clone()
                };
                return Err(SketchError::IntersectionFailed {
                    a: segment(lane.segments.first()),
                    b: segment(lane.segments.last()),
                });
            }
        };
        cycles.push(Cycle {
            area,
            positive,
            darts: trace,
            lane,
            component,
            bounding_box,
        });
    }
    Ok(cycles)
}

/// Step 9: true if the positive cycle `outer` contains the negative cycle `inner` of another component, tested at
/// the first point of `inner` for which the ray decides: the middles of its edges in order, then the further points
/// of the dyadic refinement up to [`CONTAINMENT_PROBE_DEPTH`].
///
/// # Preconditions
/// The cycles belong to different components, which do not intersect; a ray from one of the tried points decides
/// (see [`CONTAINMENT_PROBE_DEPTH`]).
fn contains(outer: &Cycle, inner: &Cycle) -> bool {
    for p in probes(&inner.lane) {
        if !outer.bounding_box.contains(p) {
            // The box surely contains the outer cycle; a point of the other component outside it lies outside.
            return false;
        }
        match winding(p, &outer.lane, &outer.bounding_box) {
            Some(0) => return false,
            Some(1) => return true,
            Some(w) => panic!("a point of another component lies inside a simple cycle 0 or 1 times, got {w}"),
            None => continue,
        }
    }
    panic!(
        "every point of a cycle up to depth {CONTAINMENT_PROBE_DEPTH} gives a degenerate ray towards a cycle of \
         another component"
    )
}

/// The points at which step 9 tests the containment of the loop `lane`, in the order they are tried: depth by depth
/// up to [`CONTAINMENT_PROBE_DEPTH`], at depth k for every segment in order the points at the parameters t0 + i/2^k ·
/// (t1 − t0) for odd i. Depth 1 gives the middles of the edges; no point repeats.
///
/// # Cost
/// One evaluation per point, lazily: a decision at the first middle evaluates one point.
fn probes(lane: &SketchLoop) -> impl Iterator<Item = Vec3> + '_ {
    (1..=CONTAINMENT_PROBE_DEPTH).flat_map(move |depth| {
        let parts = 1_usize << depth;
        lane.segments.iter().flat_map(move |segment| {
            (1..parts).step_by(2).map(move |i| {
                let t = part_bound(segment.t0, segment.t1, parts, i);
                segment.curve.eval(t)
            })
        })
    })
}

/// The winding number of the loop `lane` within `bounding_box` around `p` from a ray towards +x; empty if the ray
/// does not decide (it meets a node, touches or runs along an edge, or crosses one within the linear resolution of
/// `p`).
fn winding(p: Vec3, lane: &SketchLoop, bounding_box: &Box3) -> Option<i32> {
    let beyond = larger_exact(
        bounding_box.max.x - p.x,
        0.0,
        "a reach of a ray is not negative: a box that ends before the point leaves only the overshoot, a tie as well",
    );
    let reach = beyond + RAY_OVERSHOOT_FACTOR * LINEAR_RESOLUTION;
    let ray = Curve::Line(Line::new(p, Vec3::X));
    let mut sum = 0;
    for segment in &lane.segments {
        let x = ray
            .intersect_curve(&segment.curve, 0.0, reach, segment.t0, segment.t1, LINEAR_RESOLUTION)
            .ok()?;
        if !x.overlaps.is_empty() {
            return None;
        }
        for hit in &x.points {
            let at_corner = lane
                .corners
                .iter()
                .any(|c| c.coincides(hit.position, LINEAR_RESOLUTION));
            // A crossing within the linear resolution of the point (the ray starts there, so never before it).
            let at_point = match compare_with_tolerance(hit.t, 0.0, LINEAR_RESOLUTION) {
                Comparison::Less | Comparison::Within => true,
                Comparison::Greater => false,
            };
            if hit.contact == pm_geometric_algorithms::Contact::Tangential || at_point || at_corner {
                return None;
            }
            // Upwards or downwards: the direction of the segment against the ray, the length of the ray as the lever.
            // A segment along the ray within the resolution does not decide.
            let direction = segment.curve.derivative(hit.s).normalized()?;
            let direction = if segment.reversed { -direction } else { direction };
            match direction.side_within(Vec3::Y, reach, LINEAR_RESOLUTION) {
                Comparison::Greater => sum += 1,
                Comparison::Less => sum -= 1,
                Comparison::Within => return None,
            }
        }
    }
    Some(sum)
}
