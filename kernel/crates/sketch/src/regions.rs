//! Regions: the connected areas of the plane that the entities of a sketch bound without one running through them.
//!
//! Steps 6 to 11 take only an arrangement of named curves, whatever the curves are: the areas of an arrangement
//! ([`Area`], [`areas`]) are those of the entities for the regions and those of the loops of walls for the walls of
//! thin features. Only the names of step 12 belong to the regions. The usual method for an arrangement of curves:
//! the curves cut at their intersections into a plane graph ([`crate::graph`], steps 1–5), the edges ordered at every
//! node by their angle, and the boundaries of the areas traced as cycles, every area to the left of its boundary.
//! Then:
//!
//! 6. **Order at the nodes:** counterclockwise by the tangent leaving the node; those that leave in the same
//!    direction, as where two curves touch or cross at a flat angle, by the side of each other they run on beyond the
//!    node; curves that lie on each other as far as the shorter one goes: `IntersectionFailed`.
//! 7. **Cycles:** every edge has two sides. From every side not yet visited, in the order of the edges, a cycle is
//!    traced: at the end node it goes on with the edge that follows the reverse of the arriving one clockwise, the
//!    one that turns most to the left. An edge without nodes is a cycle of its own with each side.
//! 8. **Orientation:** the signed area of every cycle, in closed form but for curves with weights. Positive: the outer
//!    contour of a bounded area. Negative: the outer boundary of a connected component of the graph, seen from outside.
//!    Within the sketch resolution times the diagonal of its box (`area_sense`), the cycle bounds no area: two of its
//!    curves lie on each other unrecognised, `IntersectionFailed`. So it is where the graph of a component is not
//!    traced as one drawn in the plane, for which its nodes less its edges plus its cycles are 2 (Euler) and one cycle
//!    alone is negative: then two of its curves lie on other sides of each other than their crossings tell, as where
//!    they come within the linear resolution of each other over a long way, and the areas beside them would be lost or
//!    joined.
//! 9. **Nesting:** every negative cycle is a hole of the smallest positive cycle of another component that contains
//!    it; in none, it bounds the unbounded area and goes. Containment is tested at the middle of an edge of the
//!    negative cycle by a ray towards +x that counts the crossings of the candidate with sign (upwards +1, downwards
//!    −1): 1 inside, 0 outside. If the ray meets a node, touches an edge or crosses one within the linear resolution
//!    of the point, the middle of the next edge is taken; if every middle is degenerate, the quarters of the edges,
//!    then the eighths, and so on (`CONTAINMENT_PROBE_DEPTH`). Two components never intersect, so the cycles nest.
//! 10. **Regions:** every positive cycle with its holes, as loops of one segment per edge, which carries the piece of
//!     every curve of the edge: a stretch several curves share is a piece of each. Its nesting is the number
//!     of components around its own: 0 if the negative cycle of its component is a hole of none, else one more than
//!     the nesting of the region that has it as a hole.
//! 11. **Bounds:** every entity of every edge with the side the region lies on, seen in its direction.
//! 12. **Names:** `Region(sketch)` with a link `Twin` whose key is `Evidence::Bounded(bounds)`; regions with equal
//!     bounds are ranked by their box, and all regions share one split group of their keys and boxes.
//!
//! Every decision about position falls with the linear resolution, which matches the planar sheet that is built from
//! a profile and lies an order of magnitude above the constraint resolution a solved sketch satisfies: a point with
//! `PointOnCurve` lies surely on its curve.
//!
//! Regions come from the tracing, not from closed chains of shared points: a line through a circle divides it into
//! two halves. Entities lying on each other are one edge, and a bridge between two cycles is not kept as a slit of a
//! region.
//!
//! **Cost** for n entities, k intersection points and e edges: O(n log n) for the candidates, one intersection per
//! candidate pair (closed forms for lines and circles, about 1 µs), O(e log e) for the order at the nodes, O(e) for
//! the tracing, per negative cycle a query of a tree over the boxes of the positive cycles and a ray per candidate
//! whose box meets its own (a candidate that contains it has its points in its box). A sketch of 50 entities takes
//! well under 1 ms. The lists of curves, points, edges and cycles are allocated per call; regions are computed after a
//! solve, not while dragging.

use std::cmp::Ordering;
use std::sync::Arc;

use pm_geometric_algorithms::prelude::*;
use pm_geometric_algorithms::{
    CONTAINMENT_PROBE_DEPTH, DistanceCheck, PlanarLoop, Polygon, RAY_OVERSHOOT_FACTOR, Triangulation,
};
use pm_geometry::{CurveEval, Frame};
use pm_naming::{Bound, Evidence, Link, LinkKind, Name, RegionSide, SplitGroup, Token};
use pm_numerics::{
    Box3, BoxTree, Comparison, DisjointSets, LINEAR_RESOLUTION, Vec3, compare_exact, larger_exact, part_bound,
};

use crate::area_sense;
use crate::curve::EntityCurve;
use crate::error::SketchError;
use crate::graph::Arrangement;
use crate::loops::{EntityPiece, SketchLoop, SketchSegment};
use crate::order::{Departure, closest, counterclockwise, departure};
use crate::sketch::{Sketch, SketchSpace};

/// The number of steps by which [`Region::interior_points`] shrinks its move into the region, each by a factor of 4:
/// from a quarter of the diagonal of the box of the region down to 4⁻¹² ≈ 6·10⁻⁸ of it, which reaches into a region of
/// a metre that is 6·10⁻⁵ mm wide, below the minimum size of a feature at the linear resolution.
const INTERIOR_OFFSET_STEPS: u32 = 12;

/// The nodes less the edges plus the areas, the unbounded one with them, of every connected graph drawn in a plane
/// (Euler): what tells whether a graph was traced as one (step 8 of the module).
const EULER_CHARACTERISTIC: i64 = 2;

/// An area of an arrangement of named curves (steps 6 to 11 of the module): a connected area bounded by the curves,
/// with its loops, the curves bounding it and the number of components around it. The regions are the areas of the
/// arrangement of the entities, named; the walls of thin features take the areas of the arrangement of their loops.
///
/// Invariant: `loops[0]` is the outer contour, counterclockwise seen from +z; the further loops are the holes,
/// clockwise; every loop has the area to its left. `bounds` is sorted like `Evidence::Bounded`. Established by
/// [`areas`].
#[derive(Clone, Debug)]
pub(crate) struct Area {
    /// The bounding curves with the side the area lies on, those of the holes included; sorted by curve, then side.
    pub(crate) bounds: Vec<Bound>,
    /// The boundary: the outer contour, then the holes. One segment per edge of the arrangement.
    pub(crate) loops: Vec<SketchLoop>,
    /// The box of the outer contour.
    pub(crate) bounding_box: Box3,
    /// The number of connected components of the arrangement whose areas surround this area's component (step 10).
    pub(crate) nesting: usize,
}

impl Area {
    /// Points inside the area, away from its loops, as [`Region::interior_points`].
    ///
    /// # Cost
    /// Lazily, per point one evaluation and at most [`INTERIOR_OFFSET_STEPS`] tests whether the area contains it.
    pub(crate) fn interior_points(&self) -> impl Iterator<Item = Vec3> + '_ {
        interior_points(&self.loops, &self.bounding_box)
    }
}

/// A region of a sketch: a connected area bounded by its entities, in the plane of the sketch or, in a spatial sketch,
/// in that of a flat contour ([`Region::plane`]).
///
/// Invariant: `loops[0]` is the outer contour, counterclockwise seen from +z of `plane`; the further loops are the
/// holes, clockwise; every loop has the area to its left. `bounds` is sorted like `Evidence::Bounded`. Established by
/// [`Sketch::regions`].
#[derive(Clone, Debug)]
pub struct Region {
    /// `Region(Sketch 1) ‹Sketch 1: Twin, Bounded(…)›`.
    pub name: Name,
    /// The bounding entities with the side the region lies on, those of the holes included; sorted by entity, then
    /// side.
    pub bounds: Vec<Bound>,
    /// The boundary in the coordinates of `plane`: the outer contour, then the holes. One segment per edge of the graph,
    /// also where an entity runs on at a node.
    pub loops: Vec<SketchLoop>,
    /// The box of the outer contour, in the coordinates of `plane`.
    pub bounding_box: Box3,
    /// The number of connected components of the sketch whose areas surround this region's component (step 10): 0 for
    /// a region of an outermost contour, 1 for one in a hole of such a region, and so on.
    pub nesting: usize,
    /// The plane the loops lie in, in the coordinates of the sketch, right-handed, its z the side the region is seen
    /// from: the plane z = 0 of a planar sketch as it is; of a spatial sketch the plane of the contour, from the side
    /// the contour gives it ([`crate::flat`]).
    pub plane: Frame,
}

impl Region {
    /// The triangulation of the region in the coordinates of [`Region::plane`], those of the sketch for a planar one: its loops as polygons sampled within `chord` and
    /// `angle` ([`SketchLoop::polygon`]), triangulated with the loops as boundary. Where two curves lie closer to each
    /// other than the chord, the polygons may cross: the loops are then sampled at half the chord, and so on, down to
    /// the linear resolution, within which the loops of a region touch only at nodes. Returns the points (z = 0) and
    /// three indices per triangle, counterclockwise seen from +z; both empty where the polygons still cross there.
    ///
    /// # Preconditions
    /// `chord` > 0; `angle` > 0.
    ///
    /// # Cost
    /// The sampling of every segment and the triangulation, O(n^1.5) for n points; both once more per halving.
    pub fn mesh(&self, chord: f64, angle: f64) -> (Vec<Vec3>, Vec<u32>) {
        let mut chord = chord;
        let triangulation = loop {
            let polygons: Vec<Polygon> = self.loops.iter().map(|l| l.polygon(chord, angle)).collect();
            if let Ok(triangulation) = Triangulation::new(&polygons) {
                break triangulation;
            }
            let finest = compare_exact(
                chord,
                LINEAR_RESOLUTION,
                "a chord halved from the one asked for against the finest one, at which it is not halved again",
            ) != Ordering::Greater;
            if finest {
                return (Vec::new(), Vec::new());
            }
            chord /= 2.0;
        };
        let points = triangulation.points().iter().map(|p| p.with_z(0.0)).collect();
        let triangles = triangulation
            .triangles()
            .flat_map(|t| triangulation.corners(t))
            .collect();
        (points, triangles)
    }

    /// Whether the point `p` of the plane of the region, in the coordinates of that plane, lies inside the region: inside its outer contour and outside
    /// its holes, by the rays of step 9 against every loop. Empty where a ray does not decide (it meets a node, touches
    /// or runs along an edge, or `p` lies within the linear resolution of a loop).
    ///
    /// # Cost
    /// Per loop a ray against each of its segments.
    pub fn contains_point(&self, p: Vec3) -> Option<bool> {
        contains_point(&self.loops, &self.bounding_box, p)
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
        interior_points(&self.loops, &self.bounding_box)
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
        let own = self.loops[0].pieces();
        let ring = PlanarLoop {
            pieces: &own,
            corners: &self.loops[0].corners,
        };
        for p in ring.probes() {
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
}

impl SketchSegment {
    /// True if this segment lies on `curve`, within its range: its largest distance from that range is within the
    /// linear resolution. Also true for an entity that bounds no region, such as a construction line.
    ///
    /// # Cost
    /// A box test and a measurement of the largest distance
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
    /// The sense of the cycle by its area ([`area_sense`] over the diagonal of its box): positive, the outer contour of
    /// a bounded area, or negative, the outer boundary of a component; never `Within`, which fails in [`cycles`].
    positive: bool,
    component: usize,
    bounding_box: Box3,
}

impl Sketch {
    /// The regions of the solved sketch (see the module), sorted by name. Point entities and construction geometry
    /// bound nothing. In a spatial sketch every flat closed contour bounds regions in its plane ([`crate::flat`]); why
    /// others bound none tells [`Sketch::regions_with_gaps`].
    ///
    /// # Errors
    /// None for a spatial sketch. For a planar one [`SketchError::Degenerate`] for an entity without a valid curve at
    /// its solved position; [`SketchError::IntersectionFailed`] if an intersection fails, or two curves run so closely along each other that
    /// the areas beside them cannot be told (steps 6 to 8 of the module), with the names of the two;
    /// [`SketchError::OverlapsItself`] for a curve that lies on itself; [`SketchError::Crowded`] for chains of close
    /// points.
    ///
    /// # Cost
    /// See the module.
    pub fn regions(&self) -> Result<Vec<Region>, SketchError> {
        match self.space() {
            SketchSpace::Planar => {}
            SketchSpace::Spatial => return Ok(self.regions_with_gaps()?.regions),
        }
        if let Some(regions) = self.laid_regions() {
            return Ok(regions.to_vec());
        }
        let arrangement = self.arrangement()?.without_bridges();
        Ok(self.named(areas(&arrangement)?))
    }

    /// Step 12: names the regions and sorts them by name.
    fn named(&self, areas: Vec<Area>) -> Vec<Region> {
        let names = self.region_names(areas.iter().map(|a| (a.bounds.clone(), a.bounding_box)).collect());
        let mut named: Vec<Region> = areas
            .into_iter()
            .zip(names)
            .map(|(area, name)| Region {
                name,
                bounds: area.bounds,
                loops: area.loops,
                bounding_box: area.bounding_box,
                nesting: area.nesting,
                plane: Frame::WORLD,
            })
            .collect();
        named.sort_by(|a, b| a.name.cmp(&b.name));
        named
    }

    /// The names of the regions of this sketch whose bounds and boxes are `regions` (see the module, step 12), in
    /// their order: `Region(sketch)` with a link `Twin` whose key is `Evidence::Bounded` of its bounds; regions with
    /// equal bounds are ranked by their boxes, and all share one split group. The regions of a planar sketch and those
    /// on the Faces of a Surface Sketch are named alike.
    ///
    /// # Preconditions
    /// Every list of bounds is sorted as `Evidence::bounded` sorts it; the boxes are in one frame (the coordinates of
    /// the sketch, or the world for all of them).
    ///
    /// # Cost
    /// O(r log r) for r regions to rank them, one split group shared by the names.
    pub fn region_names(&self, regions: Vec<(Vec<Bound>, Box3)>) -> Vec<Name> {
        let base = Name::created(self.name().clone(), Token::Region, Vec::new());
        let (evidence, boxes): (Vec<Evidence>, Vec<Box3>) = regions
            .into_iter()
            .map(|(bounds, bounding_box)| (Evidence::Bounded(bounds), bounding_box))
            .unzip();
        let group = Arc::new(SplitGroup::ranked(evidence, boxes));
        group
            .keys()
            .iter()
            .map(|key| {
                Name::linked(
                    base.clone(),
                    Link::new(
                        LinkKind::Twin,
                        self.name().clone(),
                        key.clone(),
                        Some(Arc::clone(&group)),
                    ),
                )
            })
            .collect()
    }
}

/// Steps 6 to 11 of the module: the areas of `arrangement`, every positive cycle with its holes, the curves bounding
/// it and its nesting, in the order of the cycles.
///
/// # Preconditions
/// The arrangement is a plane graph (that of a planar sketch, without its bridges where the caller wants no slits).
///
/// # Errors
/// [`SketchError::IntersectionFailed`] if two curves run so closely along each other that the areas beside them cannot
/// be told (steps 6 to 8), [`SketchError::OverlapsItself`] if one curve does so along itself.
///
/// # Cost
/// See the module: the order at the nodes, the tracing, and per negative cycle a query of a tree over the boxes of
/// the positive cycles and a ray per candidate.
pub(crate) fn areas(arrangement: &Arrangement) -> Result<Vec<Area>, SketchError> {
    let cycles = cycles(arrangement)?;
    let mut holes: Vec<Vec<usize>> = vec![Vec::new(); cycles.len()];
    // The positive cycle whose hole the negative cycle of a component is, by component; none for an outermost one.
    let components = cycles.iter().map(|c| c.component + 1).max().unwrap_or(0);
    let mut surrounding: Vec<Option<usize>> = vec![None; components];
    // Only a positive cycle whose box meets the box of a negative one can contain it: a tree over the boxes of the
    // positive cycles finds those, so that a sketch of thousands of holes does not test every pair.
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
    let mut areas = Vec::new();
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
                for other in &edge.others {
                    bounds.push(Bound {
                        entity: arrangement.curves[other.curve].name.clone(),
                        side: side(forward == other.same),
                    });
                }
            }
        }
        let Evidence::Bounded(bounds) = Evidence::bounded(bounds) else {
            unreachable!("Evidence::bounded builds bounds");
        };
        areas.push(Area {
            bounds,
            loops: members.iter().map(|c| c.lane.clone()).collect(),
            bounding_box: outer.bounding_box,
            nesting: nesting[outer.component],
        });
    }
    Ok(areas)
}

/// Whether the point `p` lies inside the area bounded by `loops` within `bounding_box`, the box of its outer contour:
/// inside the outer contour and outside the holes, by the rays of step 9 against every loop. Empty where a ray does
/// not decide (it meets a node, touches or runs along an edge, or `p` lies within the linear resolution of a loop).
///
/// # Preconditions
/// `loops` are the loops of an area of an arrangement ([`Area`]).
///
/// # Cost
/// Per loop a ray against each of its segments.
fn contains_point(loops: &[SketchLoop], bounding_box: &Box3, p: Vec3) -> Option<bool> {
    let mut sum = 0;
    for lane in loops {
        sum += winding(p, lane, bounding_box)?;
    }
    match sum {
        0 => Some(false),
        1 => Some(true),
        w => panic!("a point lies inside the loops of an area 0 or 1 times, got {w}"),
    }
}

/// Points inside the area bounded by `loops` within `bounding_box`, away from its loops: per point of its outer
/// contour (in the order of the points of step 9), the first point moved into the area perpendicular to the contour
/// by a quarter of the diagonal of its box, or a sixteenth, and so on down to [`INTERIOR_OFFSET_STEPS`] steps, that
/// the area contains ([`contains_point`]). None for an area thinner than the smallest step everywhere.
///
/// # Preconditions
/// As [`contains_point`].
///
/// # Cost
/// Lazily, per point one evaluation and at most [`INTERIOR_OFFSET_STEPS`] tests of [`contains_point`].
fn interior_points<'a>(loops: &'a [SketchLoop], bounding_box: &'a Box3) -> impl Iterator<Item = Vec3> + 'a {
    let size = bounding_box.diagonal();
    let lane = &loops[0];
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
            // The area lies to the left of its loops.
            let inward = Vec3::Z.cross(along);
            let on = segment.curve.eval(t);
            (1..=INTERIOR_OFFSET_STEPS)
                .map(|k| on + inward * (size / (4_u32.pow(k) as f64)))
                .find(|&p| contains_point(loops, bounding_box, p) == Some(true))
        })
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
        let departures = departures(arrangement, list);
        let order = counterclockwise(&departures).map_err(|(i, j)| {
            let [a, b] = [i, j].map(|k| curves[edges[list[k] / 2].curve].name.clone());
            lying_on_each_other(a, b)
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
                let forward = d.is_multiple_of(2);
                SketchSegment {
                    curve: curves[e.curve].curve.curve.clone(),
                    t0: e.t0,
                    t1: e.t1,
                    reversed: !forward,
                    entity: curves[e.curve].name.clone(),
                    others: e
                        .others
                        .iter()
                        .map(|o| EntityPiece {
                            entity: curves[o.curve].name.clone(),
                            t0: o.t0,
                            t1: o.t1,
                            reversed: forward != o.same,
                        })
                        .collect(),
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
        // A cycle whose area is no wider than the constraint resolution bounds no area: two of its curves lie on each
        // other within the resolution without the intersection having found them lying on each other.
        let area = lane.signed_area()?;
        let positive = match area_sense(area, bounding_box.diagonal()) {
            Comparison::Greater => true,
            Comparison::Less => false,
            Comparison::Within => {
                let (a, b) = next_to_each_other(&lane);
                return Err(lying_on_each_other(a, b));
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
    check_plane(arrangement, &leaving, &mut sets, &cycles)?;
    Ok(cycles)
}

/// Step 8, the check of the graph: whether it was traced as one drawn in the plane, component by component. `sets` are
/// the components, `leaving` the darts that leave every node.
///
/// # Errors
/// [`lying_on_each_other`] for the first component that is not. The graph tells only that two of its curves lie on
/// other sides of each other than their crossings say, not which: named are the two that run most closely along each
/// other from a node of the component ([`closest`]), the ones most likely to; where no two leave a node in the same
/// direction, the two next to each other along its smallest cycle ([`next_to_each_other`]).
///
/// # Cost
/// O(nodes + edges + cycles); the search for the names only where the check fails.
fn check_plane(
    arrangement: &Arrangement,
    leaving: &[Vec<usize>],
    sets: &mut DisjointSets,
    cycles: &[Cycle],
) -> Result<(), SketchError> {
    let nodes = arrangement.nodes.len();
    // Per component its nodes and cycles less its edges, and its negative cycles.
    let mut count = vec![0_i64; nodes + arrangement.edges.len()];
    let mut negative: Vec<Vec<usize>> = vec![Vec::new(); count.len()];
    for n in 0..nodes {
        count[sets.find(n)] += 1;
    }
    for n in arrangement.edges.iter().filter_map(|edge| edge.from) {
        count[sets.find(n)] -= 1;
    }
    for (c, cycle) in cycles.iter().enumerate() {
        count[cycle.component] += 1;
        if !cycle.positive {
            negative[cycle.component].push(c);
        }
    }
    let of_plane = |c: &Cycle| count[c.component] == EULER_CHARACTERISTIC && negative[c.component].len() == 1;
    let Some(wrong) = cycles.iter().find(|cycle| !of_plane(cycle)) else {
        return Ok(());
    };
    let of_component = (0..nodes).filter(|&n| sets.find(n) == wrong.component);
    let closest = of_component
        .filter_map(|n| {
            let (apart, (i, j)) = closest(&departures(arrangement, &leaving[n]))?;
            Some((apart, [leaving[n][i], leaving[n][j]]))
        })
        .min_by(|x, y| compare_exact(x.0, y.0, "the closest of a few pairs: of equal ones either would do"));
    let (a, b) = match closest {
        Some((_, darts)) => darts
            .map(|d| arrangement.curves[arrangement.edges[d / 2].curve].name.clone())
            .into(),
        None => {
            let size = |cycle: &Cycle| cycle.area.abs();
            let smallest = cycles
                .iter()
                .filter(|cycle| cycle.component == wrong.component)
                .min_by(|x, y| {
                    compare_exact(
                        size(x),
                        size(y),
                        "the smallest of a few cycles: of equal ones either would do",
                    )
                })
                .expect("the component has the cycle that showed it");
            next_to_each_other(&smallest.lane)
        }
    };
    Err(lying_on_each_other(a, b))
}

/// The error for two curves that lie on each other or run too closely along each other to tell the areas beside them:
/// [`SketchError::IntersectionFailed`] with their names, [`SketchError::OverlapsItself`] where they are one curve.
fn lying_on_each_other(a: Name, b: Name) -> SketchError {
    if a == b {
        SketchError::OverlapsItself(a)
    } else {
        SketchError::IntersectionFailed { a, b }
    }
}

/// How the darts `darts` leave their node: dart 2·e runs edge e in its direction, dart 2·e + 1 against it.
fn departures<'a>(arrangement: &'a Arrangement, darts: &[usize]) -> Vec<Departure<'a>> {
    darts
        .iter()
        .map(|&d| {
            let e = &arrangement.edges[d / 2];
            let curve = &arrangement.curves[e.curve].curve.curve;
            if d.is_multiple_of(2) {
                departure(curve, e.t0, e.t1)
            } else {
                departure(curve, e.t1, e.t0)
            }
        })
        .collect()
}

/// The entities of the two segments of the loop `lane` that lie next to each other, those that lie on each other where
/// it bounds no area: the longest one, by its box, and of those of other entities the one next to its middle; the same
/// entity twice where the loop has one alone.
///
/// # Cost
/// A projection per segment.
fn next_to_each_other(lane: &SketchLoop) -> (Name, Name) {
    let size = |segment: &SketchSegment| segment.bounding_box().diagonal();
    let longest = lane
        .segments
        .iter()
        .max_by(|x, y| {
            compare_exact(
                size(x),
                size(y),
                "the longest of a loop by its boxes: of equal ones either would do",
            )
        })
        .expect("a loop has a segment");
    let middle = longest.curve.eval((longest.t0 + longest.t1) / 2.0);
    let distance = |segment: &SketchSegment| segment.curve.project(middle, segment.t0, segment.t1).1;
    let nearest = lane
        .segments
        .iter()
        .filter(|segment| segment.entity != longest.entity)
        .min_by(|x, y| {
            compare_exact(
                distance(x),
                distance(y),
                "the nearest of a few curves: of equal ones either would do",
            )
        })
        .unwrap_or(longest);
    (longest.entity.clone(), nearest.entity.clone())
}

/// Step 9: true if the positive cycle `outer` contains the negative cycle `inner` of another component, tested at
/// the first point of `inner` for which the ray decides: the middles of its edges in order, then the further points
/// of the dyadic refinement up to [`CONTAINMENT_PROBE_DEPTH`].
///
/// # Preconditions
/// The cycles belong to different components, which do not intersect; a ray from one of the tried points decides
/// (see [`CONTAINMENT_PROBE_DEPTH`]).
fn contains(outer: &Cycle, inner: &Cycle) -> bool {
    let own = inner.lane.pieces();
    let cycle = PlanarLoop {
        pieces: &own,
        corners: &inner.lane.corners,
    };
    for p in cycle.probes() {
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

/// The winding number of the loop `lane` within `bounding_box` around `p` from a ray towards +x; empty if the ray
/// does not decide (it meets a node, touches or runs along an edge, or crosses one within the linear resolution of
/// `p`); see [`PlanarLoop::winding`], which counts the crossings.
pub(crate) fn winding(p: Vec3, lane: &SketchLoop, bounding_box: &Box3) -> Option<i32> {
    let beyond = larger_exact(
        bounding_box.max.x - p.x,
        0.0,
        "a reach of a ray is not negative: a box that ends before the point leaves only the overshoot, a tie as well",
    );
    let reach = beyond + RAY_OVERSHOOT_FACTOR * LINEAR_RESOLUTION;
    let own = lane.pieces();
    let ring = PlanarLoop {
        pieces: &own,
        corners: &lane.corners,
    };
    ring.winding(p, Vec3::X, Vec3::Z, reach)
}
