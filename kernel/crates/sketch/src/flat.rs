//! The regions of a spatial sketch: every closed contour of its curves that lies in one plane bounds regions there, as
//! the curves of a planar sketch do in its plane.
//!
//! 1. **Closed curves:** the curves of every entity that is no construction geometry, arranged where they meet in space
//!    ([`crate::graph`]), without the edges on no cycle (bridges). Where nothing is left no plane is looked for. A
//!    curve that is on no cycle bounds nothing, whatever plane it lies in.
//! 2. **Seeds:** what fixes a plane of a contour: a bent curve that lies in a plane, and two straight ones that meet
//!    at an angle. Every flat contour holds one, since straight pieces along one line do not close.
//! 3. **Growing:** a seed takes the curves that meet what it has and lie in one plane with it
//!    ([`common_plane`]), all of one round at once, until none is left; those on no cycle among them go. What a
//!    seed gathers depends on the curves alone, not on their order.
//! 4. **One plane:** gathered curves that do not touch belong to one plane if all of them together lie in one, so that
//!    a circle in a square is a hole of it. This relation is not transitive at the tolerance: of three contours at
//!    slightly different heights the first and the last may lie too far apart while each lies in one plane with the
//!    one between. All that are related through others are therefore taken together, and if they lie in no plane
//!    together none of them has regions, with [`RegionGap::NotFlat`]: which contour is a hole of which is not decided
//!    there, and no order of the curves decides it.
//! 5. **Regions:** the curves of a plane laid into it ([`Sketch::laid_in`]) are a planar sketch; its areas are those of
//!    [`crate::regions`]. If they cannot be formed, that plane alone has none ([`RegionGap::Failed`]).
//! 6. **Side:** seen from its normal, a region lies left of the entity of the smallest name on its outer contour, in
//!    the direction of the entity ([`lies_ahead`]). An entity with the region on both sides is passed over for the
//!    next; if all are, the first piece of the smallest one decides. The side goes along with the contour however it
//!    is moved, and nothing outside the contour changes it.
//! 7. **Names** as in a planar sketch, the sides of the bounds seen from the normal of the region.
//!
//! **Cost** for n curves on cycles, m meetings of them, p planes and s curves per plane: the arrangement of all curves
//! in space; per plane, and per seed that finds none, the curves that meet it, each against its plane (O(1) for a line
//! or an arc) and, unless it lies in it, a plane through all of them, O(s); per pair of planes an O(1) test that tells
//! most apart; then the arrangement of the curves of every plane. A seed within a plane already found costs a lookup.

use std::cmp::Ordering;
use std::collections::{BTreeMap, BTreeSet};
use std::f64::consts::TAU;

use pm_geometry::{Curve, CurveEval, CurvePart, CurvesPlane, Frame, NearestPlane, Plane, PlaneHeight};
use pm_naming::{Bound, Evidence, Name, RegionSide};
use pm_numerics::{
    Box3, Comparison, DisjointSets, LINEAR_RESOLUTION, Mat3, Transform, Vec3, bridges, classify, compare_exact,
    equal_exact,
};

use crate::curve::NamedCurve;
use crate::entity::EntityGeometry;
use crate::error::SketchError;
use crate::graph::Arrangement;
use crate::id::{EntityId, SketchObject};
use crate::loops::{SketchLoop, SketchSegment};
use crate::regions::{Area, Region, areas};
use crate::sketch::{FramePlane, Sketch, SketchSpace};

/// How far two planes may lie apart, in linear resolutions, where curves of both could still lie in one plane: each
/// plane lies within the resolution of its own curves, and the common one as well, so that along either normal the two
/// planes are at most four of them apart where their curves lie. Depends on the tolerance the curves lie in a plane within.
const COMMON_PLANE_REACH: f64 = 4.0;

/// Why curves of a sketch bound no regions, though the user may expect them to.
#[derive(Clone, Debug, PartialEq)]
pub enum RegionGap {
    /// No curves of the sketch close a contour.
    NotClosed,
    /// Curves close contours that lie in no plane.
    NotFlat {
        /// The entities, sorted by name.
        entities: Vec<Name>,
        /// How far they leave the plane they come nearest to, in mm ([`NearestPlane::deviation`]).
        deviation: f64,
    },
    /// The regions of these curves cannot be formed.
    Failed {
        /// The entities, sorted by name.
        entities: Vec<Name>,
        /// Why.
        error: SketchError,
    },
}

/// The regions of a sketch with what bounds none.
///
/// Invariant: `regions` is sorted by name; `gaps` is empty for a planar sketch. Established by
/// [`Sketch::regions_with_gaps`].
#[derive(Clone, Debug, Default)]
pub struct SketchRegions {
    /// The regions, sorted by name.
    pub regions: Vec<Region>,
    /// Why curves of a spatial sketch bound none, in the order of their entities.
    pub gaps: Vec<RegionGap>,
}

/// The turn by half about x, which takes the coordinates of a plane to those of the same plane seen from behind: exact,
/// as it only changes signs.
fn turned_over() -> Transform {
    Transform::new(Mat3::from_columns(Vec3::X, -Vec3::Y, -Vec3::Z), Vec3::ZERO)
}

/// The frame of the same plane seen from behind: x kept, y and the normal reversed ([`turned_over`]).
fn from_behind(plane: &Frame) -> Frame {
    Frame::from_axes(plane.origin(), plane.x(), -plane.y(), -plane.z())
}

/// Whether two frames of planes are the same numbers.
fn same_frame(a: &Frame, b: &Frame) -> bool {
    equal_exact(
        a,
        b,
        "the frames of the regions of one plane: copies of one frame, turned over by changes of signs only",
    )
}

/// The frame of a plane with the unit normal `normal` through `point`, in the coordinates of the sketch: the origin
/// that of the sketch projected onto it, x that of the sketch where the plane lies across its z, otherwise horizontal,
/// by the rule of the frame of a sketch on a plane.
fn frame_of(normal: Vec3, point: Vec3, size: f64) -> Frame {
    let hint = if normal.is_parallel_within(Vec3::Z, size, LINEAR_RESOLUTION) {
        Vec3::X
    } else {
        Vec3::Z.cross(normal)
    };
    Frame::new(normal * point.dot(normal), normal, hint).expect("the x axis is not parallel to the normal")
}

/// The range of a curve that has to lie in a plane for its image there to be the same curve: that of the curve, and of
/// a conic taken over as it is the whole turn, which the image keeps a conic.
fn part_of<'a>(sketch: &Sketch, entity: EntityId, curve: &'a NamedCurve) -> CurvePart<'a> {
    let c = &curve.curve;
    let whole = matches!(sketch.entity(entity).geometry, EntityGeometry::FixedCurve(_))
        && matches!(c.curve, Curve::Circle(_) | Curve::Ellipse(_));
    let (t0, t1) = if whole { (0.0, TAU) } else { (c.t0, c.t1) };
    CurvePart {
        curve: &c.curve,
        t0,
        t1,
        tol: LINEAR_RESOLUTION,
    }
}

/// Whether the area bounded on the outside by `outer` keeps the side it is seen from (`true`), or is to be seen from
/// behind, so that it lies left of the entity that decides (step 6 of the module).
///
/// # Preconditions
/// `outer` is an outer contour, counterclockwise.
fn lies_ahead(outer: &SketchLoop) -> bool {
    // Per entity: the first piece by its start with whether the area lies left of it, and whether it lies on both sides.
    let mut entities: BTreeMap<Name, (f64, bool, bool)> = BTreeMap::new();
    for piece in outer.segments.iter().flat_map(SketchSegment::pieces) {
        let left = !piece.reversed;
        entities
            .entry(piece.entity)
            .and_modify(|(t0, first, both)| {
                *both |= *first != left;
                if compare_exact(piece.t0, *t0, "starts of pieces along one curve of one arrangement") == Ordering::Less
                {
                    (*t0, *first) = (piece.t0, left);
                }
            })
            .or_insert((piece.t0, left, false));
    }
    let one_sided = entities.values().find(|(_, _, both)| !both);
    let (_, left, _) = one_sided
        .or_else(|| entities.values().next())
        .expect("a contour has a piece");
    *left
}

impl Region {
    /// Whether this region and `other`, regions of one sketch, lie in one plane, seen from either side. The regions of
    /// one plane share its frame, so that this is no measurement.
    ///
    /// # Cost
    /// O(1).
    pub fn shares_plane(&self, other: &Region) -> bool {
        same_frame(&self.plane, &other.plane) || same_frame(&self.plane, &from_behind(&other.plane))
    }

    /// The same region seen from behind its plane: the frame turned over, its loops in the other direction in those
    /// coordinates. The name and the bounds are those of the region, seen from its own side, and stay.
    fn turned(&self) -> Region {
        let turn = turned_over();
        let loops = self.loops.iter().map(|l| turned_loop(l, &turn)).collect::<Vec<_>>();
        Region {
            name: self.name.clone(),
            bounds: self.bounds.clone(),
            bounding_box: outer_box(&loops[0], &Transform::IDENTITY),
            loops,
            nesting: self.nesting,
            plane: from_behind(&self.plane),
        }
    }
}

/// The loop moved by `turn`, a turn that reverses the plane, and run the other way, so that the area stays left of it.
fn turned_loop(l: &SketchLoop, turn: &Transform) -> SketchLoop {
    let segments = l.segments.iter().rev().map(|s| {
        let mut turned = s.clone();
        turned.curve = s.curve.transformed(turn);
        turned.reversed = !s.reversed;
        for other in &mut turned.others {
            other.reversed = !other.reversed;
        }
        turned
    });
    // The corner at the start of the last segment run backwards is the one at the start of the first.
    let corners = l.corners.first().into_iter().chain(l.corners.iter().skip(1).rev());
    SketchLoop {
        segments: segments.collect(),
        corners: corners.map(|&c| turn.apply_point(c)).collect(),
    }
}

/// The box of the loop carried by `place`.
fn outer_box(l: &SketchLoop, place: &Transform) -> Box3 {
    l.segments.iter().fold(Box3::empty(), |b, s| {
        b.union(&s.curve.transformed(place).bounding_box(s.t0, s.t1))
    })
}

/// How curves lie in the plane they come nearest to, see [`common_plane`].
enum CommonPlane {
    /// Every curve lies in it.
    In,
    /// No curve surely leaves it, but one lies at the tolerance from it.
    AtTolerance,
    /// A curve leaves it.
    Off,
}

/// The plane the curves `parts`, which span one, come nearest to ([`Plane::nearest_to_curves`]), and how they lie in it
/// by the bound of the plane rule ([`Curve::height_against`]). That plane is one of the curves as a whole; the plane
/// laid through three of their samples depends on which come first, and at the tolerance so would the decision.
fn common_plane(parts: &[CurvePart<'_>]) -> (Plane, CommonPlane) {
    let plane = Plane::nearest_to_curves(parts).plane;
    let mut lie = CommonPlane::In;
    for part in parts {
        match part.curve.height_against(&plane, (part.t0, part.t1), part.tol) {
            PlaneHeight::In(_) => {}
            PlaneHeight::AtTolerance => lie = CommonPlane::AtTolerance,
            PlaneHeight::Off => return (plane, CommonPlane::Off),
        }
    }
    (plane, lie)
}

/// The closed curves of a spatial sketch (step 1 of the module).
struct Closed<'a> {
    sketch: &'a Sketch,
    /// The curves on cycles and all others, with their entities.
    curves: &'a [(EntityId, NamedCurve)],
    /// The arrangement without its bridges.
    graph: Arrangement,
    /// Per curve those that meet it on a cycle, ascending.
    meeting: Vec<BTreeSet<usize>>,
}

/// Curves gathered from a seed (step 3): in one plane, every one on a cycle of them.
struct Gathered {
    curves: BTreeSet<usize>,
    nearest: NearestPlane,
    middle: Vec3,
}

impl<'a> Closed<'a> {
    fn part(&self, c: usize) -> CurvePart<'a> {
        let (entity, curve) = &self.curves[c];
        part_of(self.sketch, *entity, curve)
    }

    fn parts(&self, curves: impl IntoIterator<Item = usize>) -> Vec<CurvePart<'a>> {
        curves.into_iter().map(|c| self.part(c)).collect()
    }

    fn names(&self, curves: impl IntoIterator<Item = usize>) -> Vec<Name> {
        let mut names: Vec<Name> = curves.into_iter().map(|c| self.curves[c].1.name.clone()).collect();
        names.sort();
        names.dedup();
        names
    }

    /// That `curves` lie in no plane.
    fn not_flat(&self, curves: &BTreeSet<usize>) -> RegionGap {
        RegionGap::NotFlat {
            entities: self.names(curves.iter().copied()),
            deviation: Plane::nearest_to_curves(&self.parts(curves.iter().copied())).deviation,
        }
    }

    /// Those of `curves` that lie on a cycle of `curves`.
    fn on_cycles(&self, curves: &BTreeSet<usize>, edges_of: &[Vec<usize>]) -> BTreeSet<usize> {
        let mut edges: Vec<usize> = curves.iter().flat_map(|&c| edges_of[c].iter().copied()).collect();
        edges.sort_unstable();
        edges.dedup();
        let ends: Vec<Option<(usize, usize)>> = edges
            .iter()
            .map(|&e| self.graph.edges[e].from.zip(self.graph.edges[e].to))
            .collect();
        // The nodes numbered anew, so that the search costs what the curves have, not what the sketch has.
        let mut nodes: Vec<usize> = ends.iter().flatten().flat_map(|&(a, b)| [a, b]).collect();
        nodes.sort_unstable();
        nodes.dedup();
        let at = |n: usize| nodes.binary_search(&n).expect("every end is a node");
        let ends: Vec<Option<(usize, usize)>> = ends.iter().map(|e| e.map(|(a, b)| (at(a), at(b)))).collect();
        let bridge = bridges(nodes.len(), &ends);
        let mut found = BTreeSet::new();
        for (&e, _) in edges.iter().zip(bridge).filter(|(_, b)| !b) {
            let edge = &self.graph.edges[e];
            let of_edge = std::iter::once(edge.curve).chain(edge.others.iter().map(|o| o.curve));
            found.extend(of_edge.filter(|c| curves.contains(c)));
        }
        found
    }

    /// Step 3: what the seed gathers, before the curves on no cycle go.
    ///
    /// # Errors
    /// What it has gathered, where the curves of one round lie in one plane with it each but not together, at the
    /// tolerance.
    fn grown(&self, seed: BTreeSet<usize>, mut plane: Plane) -> Result<BTreeSet<usize>, BTreeSet<usize>> {
        let mut own = seed;
        let mut off: BTreeSet<usize> = BTreeSet::new();
        loop {
            let beside: BTreeSet<usize> = own
                .iter()
                .flat_map(|&c| self.meeting[c].iter().copied())
                .filter(|c| !own.contains(c) && !off.contains(c))
                .collect();
            let mut taken = Vec::new();
            for c in beside {
                let part = self.part(c);
                let lies = match part.curve.height_against(&plane, (part.t0, part.t1), part.tol) {
                    PlaneHeight::In(_) => true,
                    // The plane of a short seed is not told far from it: the curve may tell it.
                    PlaneHeight::AtTolerance | PlaneHeight::Off => {
                        match common_plane(&self.parts(own.iter().copied().chain([c]))).1 {
                            CommonPlane::In | CommonPlane::AtTolerance => true,
                            CommonPlane::Off => false,
                        }
                    }
                };
                if lies {
                    taken.push(c);
                } else {
                    off.insert(c);
                }
            }
            if taken.is_empty() {
                return Ok(own);
            }
            own.extend(taken);
            match common_plane(&self.parts(own.iter().copied())) {
                (of_all, CommonPlane::In) => plane = of_all,
                (_, CommonPlane::AtTolerance | CommonPlane::Off) => return Err(own),
            }
        }
    }

    /// Steps 2 and 3: every set of curves gathered from a seed, each once, and those that lie in no plane together
    /// though their parts do.
    fn gathered(&self) -> (Vec<Gathered>, Vec<BTreeSet<usize>>) {
        let mut edges_of: Vec<Vec<usize>> = vec![Vec::new(); self.curves.len()];
        for (e, edge) in self.graph.edges.iter().enumerate() {
            edges_of[edge.curve].push(e);
            for other in &edge.others {
                edges_of[other.curve].push(e);
            }
        }
        let mut found: Vec<BTreeSet<usize>> = Vec::new();
        // Per curve the sets that hold it, by which a seed within one of them is told.
        let mut in_sets: Vec<Vec<usize>> = vec![Vec::new(); self.curves.len()];
        let mut straight = vec![false; self.curves.len()];
        let mut seeds: Vec<(BTreeSet<usize>, Plane)> = Vec::new();
        for c in (0..self.curves.len()).filter(|&c| !edges_of[c].is_empty()) {
            match Plane::of_curves(&[self.part(c)], &[]) {
                CurvesPlane::In(plane) => seeds.push((BTreeSet::from([c]), plane)),
                CurvesPlane::Straight { .. } => straight[c] = true,
                CurvesPlane::Off(_) | CurvesPlane::AtTolerance(_) => {}
                CurvesPlane::Known(_) => unreachable!("no plane is offered as known"),
            }
        }
        let mut undecided: Vec<BTreeSet<usize>> = Vec::new();
        let mut take = |seed: BTreeSet<usize>, plane: Plane, in_sets: &mut Vec<Vec<usize>>| {
            let (grown, together) = match self.grown(seed, plane) {
                Ok(grown) => (grown, true),
                Err(grown) => (grown, false),
            };
            let closed = self.on_cycles(&grown, &edges_of);
            // A set without a cycle is remembered as well: its other seeds find the same.
            for &c in &grown {
                in_sets[c].push(found.len());
            }
            if together {
                found.push(closed);
            } else {
                found.push(BTreeSet::new());
                undecided.push(closed);
            }
        };
        for (seed, plane) in seeds {
            let c = *seed.first().expect("a seed of one curve");
            if in_sets[c].is_empty() {
                take(seed, plane, &mut in_sets);
            }
        }
        for a in (0..self.curves.len()).filter(|&c| straight[c]) {
            for &b in self.meeting[a].iter().filter(|&&b| b > a && straight[b]) {
                if in_sets[a].iter().any(|s| in_sets[b].contains(s)) {
                    continue;
                }
                if let CurvesPlane::In(plane) = Plane::of_curves(&self.parts([a, b]), &[]) {
                    take(BTreeSet::from([a, b]), plane, &mut in_sets);
                }
            }
        }
        found.sort();
        found.dedup();
        undecided.retain(|curves| !curves.is_empty());
        undecided.sort();
        undecided.dedup();
        let gathered = found
            .into_iter()
            .filter(|curves| !curves.is_empty())
            .map(|curves| {
                let parts = self.parts(curves.iter().copied());
                let all = parts
                    .iter()
                    .fold(Box3::empty(), |b, p| b.union(&p.curve.bounding_box(p.t0, p.t1)));
                Gathered {
                    nearest: Plane::nearest_to_curves(&parts),
                    middle: all.center(),
                    curves,
                }
            })
            .collect();
        (gathered, undecided)
    }

    /// Whether the curves of `a` and `b` surely lie in no common plane, told from their planes and middles alone: the
    /// middle of the one lies farther from the plane of the other than the tolerances allow, those of the planes
    /// carried there by the lever.
    fn surely_apart(a: &Gathered, b: &Gathered) -> bool {
        let beyond = |from: &Gathered, to: &Gathered| {
            let frame = from.nearest.plane.frame();
            let away = to.middle - frame.origin();
            let lever = 1.0 + away.length() / from.nearest.width;
            let height = away.dot(frame.z()).abs();
            match classify(height, COMMON_PLANE_REACH * LINEAR_RESOLUTION * lever) {
                Comparison::Greater => true,
                Comparison::Within | Comparison::Less => false,
            }
        };
        beyond(a, b) || beyond(b, a)
    }

    /// Step 4: the sets of curves of one plane each, and those that are related but lie in no plane together.
    fn planes(&self, gathered: &[Gathered]) -> (Vec<BTreeSet<usize>>, Vec<BTreeSet<usize>>) {
        let mut sets = DisjointSets::new(gathered.len());
        for (i, a) in gathered.iter().enumerate() {
            for (j, b) in gathered.iter().enumerate().skip(i + 1) {
                if Self::surely_apart(a, b) {
                    continue;
                }
                match common_plane(&self.parts(a.curves.union(&b.curves).copied())).1 {
                    CommonPlane::In | CommonPlane::AtTolerance => sets.union(i, j),
                    CommonPlane::Off => {}
                }
            }
        }
        let (mut flat, mut not_flat) = (Vec::new(), Vec::new());
        for group in sets.groups() {
            let curves: BTreeSet<usize> = group.iter().flat_map(|&g| gathered[g].curves.iter().copied()).collect();
            match common_plane(&self.parts(curves.iter().copied())).1 {
                CommonPlane::In => flat.push(curves),
                CommonPlane::Off | CommonPlane::AtTolerance => not_flat.push(curves),
            }
        }
        (flat, not_flat)
    }

    /// The frame of the plane `curves` lie in: across an axis of the sketch where they lie in such a plane, through its
    /// origin first, which keeps their coordinates as they are; otherwise the plane they come nearest to
    /// ([`frame_of`]).
    fn frame(&self, curves: &BTreeSet<usize>) -> Frame {
        let parts = self.parts(curves.iter().copied());
        let size = parts
            .iter()
            .fold(Box3::empty(), |b, p| b.union(&p.curve.bounding_box(p.t0, p.t1)))
            .diagonal();
        let (nearest, _) = common_plane(&parts);
        let nearest = nearest.frame();
        let known = [Vec3::ZERO, nearest.origin()]
            .map(|point| FramePlane::ALL.map(|plane| Plane::new(frame_of(plane.normal(), point, size))))
            .concat();
        let holds = |plane: &&Plane| {
            parts
                .iter()
                .all(|p| matches!(p.curve.height_against(plane, (p.t0, p.t1), p.tol), PlaneHeight::In(_)))
        };
        known
            .iter()
            .find(holds)
            .map_or_else(|| frame_of(nearest.z(), nearest.origin(), size), |plane| *plane.frame())
    }
}

impl Sketch {
    /// The regions of the solved sketch with why curves bound none: of a planar sketch as [`Sketch::regions`]; of a
    /// spatial one those of its flat closed contours (see [`crate::flat`]), of which one without regions takes none
    /// from the others.
    ///
    /// # Errors
    /// Those of [`Sketch::regions`] for a planar sketch; none for a spatial one, whose failures are gaps.
    ///
    /// # Cost
    /// That of [`Sketch::regions`]; for a spatial sketch see [`crate::flat`].
    pub fn regions_with_gaps(&self) -> Result<SketchRegions, SketchError> {
        match self.space() {
            SketchSpace::Planar => Ok(SketchRegions {
                regions: self.regions()?,
                gaps: Vec::new(),
            }),
            SketchSpace::Spatial => Ok(self.spatial_regions()),
        }
    }

    /// The regions of a spatial sketch and its gaps, by the steps of the module.
    fn spatial_regions(&self) -> SketchRegions {
        let mut gaps = Vec::new();
        let mut curves: Vec<(EntityId, NamedCurve)> = Vec::new();
        for (id, entity) in self.own_entities().filter(|(_, e)| !e.construction) {
            match self.entity_curves(id) {
                Ok(found) => curves.extend(found.into_iter().map(|c| (id, c))),
                Err(error) => gaps.push(RegionGap::Failed {
                    entities: vec![entity.name.clone()],
                    error,
                }),
            }
        }
        if curves.is_empty() {
            return SketchRegions {
                regions: Vec::new(),
                gaps,
            };
        }
        let graph = match self.arranged(curves.iter().map(|(_, c)| c.clone()).collect()) {
            Ok(arrangement) => arrangement.without_bridges(),
            Err(error) => {
                let mut entities: Vec<Name> = curves.into_iter().map(|(_, c)| c.name).collect();
                entities.sort();
                gaps.push(RegionGap::Failed { entities, error });
                return SketchRegions {
                    regions: Vec::new(),
                    gaps,
                };
            }
        };
        if graph.edges.is_empty() {
            gaps.push(RegionGap::NotClosed);
            return SketchRegions {
                regions: Vec::new(),
                gaps,
            };
        }
        let mut at_node: Vec<BTreeSet<usize>> = vec![BTreeSet::new(); graph.nodes.len()];
        let mut connected = DisjointSets::new(curves.len());
        for edge in &graph.edges {
            let of_edge = || std::iter::once(edge.curve).chain(edge.others.iter().map(|o| o.curve));
            for node in edge.from.into_iter().chain(edge.to) {
                at_node[node].extend(of_edge());
            }
            of_edge().for_each(|c| connected.union(edge.curve, c));
        }
        let mut meeting: Vec<BTreeSet<usize>> = vec![BTreeSet::new(); curves.len()];
        for around in &at_node {
            for &c in around {
                meeting[c].extend(around.iter().copied().filter(|&o| o != c));
                connected.union(c, *around.first().expect("a node has a curve"));
            }
        }
        let on_cycle: BTreeSet<usize> = (0..graph.edges.len())
            .flat_map(|e| {
                let edge = &graph.edges[e];
                std::iter::once(edge.curve).chain(edge.others.iter().map(|o| o.curve))
            })
            .collect();
        let closed = Closed {
            sketch: self,
            curves: &curves,
            graph,
            meeting,
        };
        let (gathered, undecided) = closed.gathered();
        let (flat, mut not_flat) = closed.planes(&gathered);
        not_flat.extend(undecided);
        let mut told: BTreeSet<usize> = BTreeSet::new();
        let mut found: Vec<(Frame, Area)> = Vec::new();
        for curves in &not_flat {
            told.extend(curves);
            gaps.push(closed.not_flat(curves));
        }
        for curves in &flat {
            told.extend(curves);
            let plane = closed.frame(curves);
            let entities: BTreeSet<EntityId> = curves.iter().map(|&c| closed.curves[c].0).collect();
            let laid = self.laid_in(&plane, &entities);
            match laid.arrangement().and_then(|a| areas(&a.without_bridges())) {
                Ok(areas) => found.extend(areas.into_iter().map(|area| (plane, area))),
                Err(error) => gaps.push(RegionGap::Failed {
                    entities: closed.names(curves.iter().copied()),
                    error,
                }),
            }
        }
        // A connected part none of whose curves is told of lies in no plane.
        let mut parts: BTreeMap<usize, BTreeSet<usize>> = BTreeMap::new();
        for &c in &on_cycle {
            parts.entry(connected.find(c)).or_default().insert(c);
        }
        gaps.extend(
            parts
                .values()
                .filter(|curves| curves.is_disjoint(&told))
                .map(|curves| closed.not_flat(curves)),
        );
        SketchRegions {
            regions: self.named_in_planes(found),
            gaps,
        }
    }

    /// Steps 6 and 7: the regions of the areas `found` in their planes, each seen from its own side, named together and
    /// sorted by name.
    fn named_in_planes(&self, found: Vec<(Frame, Area)>) -> Vec<Region> {
        let ahead: Vec<bool> = found.iter().map(|(_, area)| lies_ahead(&area.loops[0])).collect();
        let bounds: Vec<Vec<Bound>> = found
            .iter()
            .zip(&ahead)
            .map(|((_, area), &ahead)| {
                if ahead {
                    return area.bounds.clone();
                }
                let other = |side| match side {
                    RegionSide::Left => RegionSide::Right,
                    RegionSide::Right => RegionSide::Left,
                };
                let swapped = area.bounds.iter().map(|b| Bound {
                    entity: b.entity.clone(),
                    side: other(b.side),
                });
                match Evidence::bounded(swapped.collect()) {
                    Evidence::Bounded(bounds) => bounds,
                    _ => unreachable!("Evidence::bounded builds bounds"),
                }
            })
            .collect();
        // Ranked by their boxes in the sketch, the one frame all planes share.
        let boxes = found
            .iter()
            .map(|(plane, area)| outer_box(&area.loops[0], &plane.to_world()));
        let names = self.region_names(bounds.iter().cloned().zip(boxes).collect());
        let mut regions: Vec<Region> = found
            .into_iter()
            .zip(ahead)
            .zip(bounds.into_iter().zip(names))
            .map(|(((plane, area), ahead), (bounds, name))| {
                let region = Region {
                    name,
                    bounds,
                    loops: area.loops,
                    bounding_box: area.bounding_box,
                    nesting: area.nesting,
                    plane,
                };
                if ahead { region } else { region.turned() }
            })
            .collect();
        regions.sort_by(|a, b| a.name.cmp(&b.name));
        regions
    }

    /// The planar sketch a profile of regions `chosen` and of `entities` of this spatial sketch lies in: this sketch
    /// laid into the plane of the regions, its frame that plane in the world, seen from the side of the first of the
    /// regions, so that adding regions does not turn a feature over. What a feature asks a planar sketch (its frame,
    /// [`Sketch::profiles`], [`Sketch::contours`], [`Sketch::walls`]) it asks this one, by the same names and IDs. Its
    /// regions are those of this sketch in that plane.
    ///
    /// # Parameters
    /// - `regions`: the regions of this sketch ([`Sketch::regions`]).
    /// - `chosen`: the names of the regions of the profile, in the order they were chosen.
    /// - `entities`: the entities of the profile besides them.
    ///
    /// # Preconditions
    /// The sketch is spatial; `chosen` is not empty; every entity exists in this sketch.
    ///
    /// # Errors
    /// [`SketchError::Unknown`] for a name that is no region of `regions`; [`SketchError::NotInOnePlane`] with the
    /// regions and entities that lie outside the plane of the first region; [`SketchError::Degenerate`] for an entity
    /// without a valid curve.
    ///
    /// # Cost
    /// O(points + entities) to lay the sketch into the plane, a copy of every region of the plane.
    pub fn in_plane_of(
        &self,
        regions: &[Region],
        chosen: &[Name],
        entities: &[EntityId],
    ) -> Result<Sketch, SketchError> {
        assert!(
            self.space() == SketchSpace::Spatial,
            "a planar sketch lies in its plane"
        );
        let found = chosen
            .iter()
            .map(|name| {
                regions
                    .iter()
                    .find(|r| &r.name == name)
                    .ok_or_else(|| SketchError::Unknown(name.clone()))
            })
            .collect::<Result<Vec<_>, _>>()?;
        let first = *found.first().expect("a plane is that of at least one region");
        let plane = first.plane;
        let mut outside: Vec<Name> = found
            .iter()
            .filter(|r| !first.shares_plane(r))
            .map(|r| r.name.clone())
            .collect();
        let of_plane = Plane::new(plane);
        for &id in entities {
            let curves = self.entity_curves(id)?;
            let lies = |c: &NamedCurve| {
                let part = part_of(self, id, c);
                match part.curve.height_against(&of_plane, (part.t0, part.t1), part.tol) {
                    PlaneHeight::In(_) => true,
                    PlaneHeight::AtTolerance | PlaneHeight::Off => false,
                }
            };
            if !curves.iter().all(lies) {
                outside.push(self.entity(id).name.clone());
            }
        }
        if !outside.is_empty() {
            outside.sort();
            return Err(SketchError::NotInOnePlane(outside));
        }
        let in_plane: Vec<Region> = regions
            .iter()
            .filter(|r| first.shares_plane(r))
            .map(|r| {
                if same_frame(&r.plane, &plane) {
                    r.clone()
                } else {
                    r.turned()
                }
            })
            .collect();
        let bounding: BTreeSet<EntityId> = in_plane
            .iter()
            .flat_map(|r| &r.bounds)
            .filter_map(|b| match self.object(&b.entity) {
                Ok(SketchObject::Entity(id)) => Some(id),
                _ => None,
            })
            .chain(entities.iter().copied())
            .collect();
        Ok(self.laid_in(&plane, &bounding).with_regions(in_plane))
    }

    /// How far the entities `names` leave the plane they come nearest to, in mm, if they lie in no plane: why a region
    /// they bounded is gone while they are all there. None if one of them does not exist or has no curve, or if they
    /// lie in a plane.
    ///
    /// # Cost
    /// That of [`Plane::nearest_to_curves`] and a bound per curve.
    pub fn deviation_from_plane(&self, names: &[Name]) -> Option<f64> {
        let curves = names
            .iter()
            .map(|name| self.named_curve(name).ok().flatten())
            .collect::<Option<Vec<_>>>()?;
        let parts: Vec<CurvePart<'_>> = curves
            .iter()
            .map(|c| CurvePart {
                curve: &c.curve,
                t0: c.t0,
                t1: c.t1,
                tol: LINEAR_RESOLUTION,
            })
            .collect();
        if parts.is_empty() {
            return None;
        }
        match common_plane(&parts).1 {
            CommonPlane::Off | CommonPlane::AtTolerance => Some(Plane::nearest_to_curves(&parts).deviation),
            CommonPlane::In => None,
        }
    }
}
