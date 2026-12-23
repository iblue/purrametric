//! The rim of a face in the parameter plane of its surface: the chain of every loop, run so that the face lies left,
//! with one point per vertex, and the sides of the mesh that close the face where no loop does.
//!
//! A side of a chain lies on a lane, between two neighbouring samples of its edge, or it is a side of the mesh: along
//! a pole, where a loop passes it from the end of one lane to the start of the next at another value of the coordinate
//! that contracts there, or along the end of the surface. Where no loop closes a face across a direction in which it
//! closes around a period (a cap of a sphere over its pole, a strip that reaches the end of its surface), a ring of
//! sides of the mesh along that end does; a face without a loop around it on a surface that closes nowhere gets the
//! rectangle of the surface.
//!
//! A surface that closes around a period is not cut open. A face closes along a direction if one of its loops winds
//! around it, or if the face reaches around it beyond all its loops (a sphere with a hole). A loop that winds is a
//! chain that closes one period on; every point has, besides its (u, v), the sheet it lies on: the whole periods by
//! which it lies beyond its (u, v) along the directions in which the face closes. Along the other directions a point
//! has the (u, v) at which it lies, unrolled.

use std::cmp::Ordering;
use std::collections::{BTreeMap, BTreeSet};

use pm_geometry::{PCurveEval, Surface, SurfaceEval, periods_between};
use pm_numerics::{
    Box2, Comparison, DisjointSets, LINEAR_RESOLUTION, MIN_FEATURE_FACTOR, Vec2, Vec3, compare_exact,
    compare_with_tolerance, largest_exact,
};
use pm_oriented_geometry::bounds_from_below;
use pm_oriented_geometry::prelude::*;
use pm_topology::{FaceRef, LaneRef, VertexId};

use super::{PERIOD_PIECES, invalid_face, is_descending, same_uv};

/// What the side from a point of the rim to the next one is.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum RimSide {
    /// On a lane: between the samples `piece` and `piece + 1` of the lane `lane` of the rim.
    Lane { lane: usize, piece: usize },
    /// A side of the mesh: along a pole or along the end of the surface.
    Mesh,
}

/// A point of the rim: it lies at `uv` moved by `sheet` periods along the directions in which the face closes.
#[derive(Clone, Copy, Debug)]
pub(crate) struct RimPoint {
    pub(crate) uv: Vec2,
    pub(crate) sheet: [i32; 2],
    /// The side from this point to the next.
    pub(crate) side: RimSide,
}

/// The chain of one loop, or a ring of sides of the mesh: from each point to the next, and from the last to the first
/// `turns` periods on.
#[derive(Clone, Debug)]
pub(crate) struct Chain {
    pub(crate) points: Vec<RimPoint>,
    pub(crate) turns: [i32; 2],
}

/// A lane of the rim with the parameters of its points, in the order in which the face lies left in (u, v).
///
/// Invariant: sample j of the lane is point `start + j` of chain `chain`, counted on around the chain beyond its last
/// point. Established by [`Outline::rim`].
#[derive(Clone, Debug)]
pub(crate) struct RimLane<'w> {
    pub(crate) lane: LaneRef<'w>,
    pub(crate) ts: Vec<f64>,
    pub(crate) chain: usize,
    pub(crate) start: usize,
}

/// What does not depend on the samples of the edges: the loops of a face in the order of their chains, where they
/// lie, along which directions the face closes, and the sides of the mesh that close it.
///
/// Invariant: `loops`, `windings` and `shifts` have one entry per loop of the face; `region` is bounded and spans one
/// period along a direction in which the face closes. Established by [`Outline::new`].
///
/// # Cost
/// A few words per lane.
pub(crate) struct Outline<'w> {
    face: FaceRef<'w>,
    loops: Vec<Vec<LaneRef<'w>>>,
    windings: Vec<(i32, i32)>,
    shifts: Vec<Vec2>,
    closes: [bool; 2],
    region: Box2,
    rings: Vec<Chain>,
}

/// The rim of a face with the samples of its edges.
///
/// Invariant: the chains of the loops come first, in the order of the loops, then the rings of sides of the mesh;
/// every lane of the face has its parameters in `lanes`. Established by [`Outline::rim`].
pub(crate) struct Rim<'w> {
    pub(crate) lanes: Vec<RimLane<'w>>,
    pub(crate) chains: Vec<Chain>,
}

impl<'w> Outline<'w> {
    /// The outline of `face`.
    ///
    /// # Preconditions
    /// The face is bounded: where no loop closes it, its surface ends. Otherwise [`pm_errors::BugKind::Inconsistent`]
    /// is raised with the face.
    ///
    /// # Cost
    /// The windings of the loops and the layout of the face ([`OrientedFaceRef::uv_layout`]).
    pub(crate) fn new(face: FaceRef<'w>) -> Outline<'w> {
        let surface = face.surface();
        let (pu, pv) = surface.periods();
        let periods = [pu, pv];
        let mirrored = face.is_uv_mirrored();
        let loops: Vec<Vec<LaneRef<'w>>> = face
            .loops()
            .map(|lp| {
                let mut lanes: Vec<LaneRef<'w>> = lp.lanes().collect();
                if mirrored {
                    lanes.reverse();
                }
                lanes
            })
            .collect();
        let windings: Vec<(i32, i32)> = face.loops().map(|lp| lp.uv_winding()).collect();
        let winds = [windings.iter().any(|w| w.0 != 0), windings.iter().any(|w| w.1 != 0)];
        // Without a loop that winds, the face lies inside its outer loop, or it reaches beyond all its loops, around
        // every period its surface has.
        let reaches_around = !(winds[0] || winds[1]) && face.outer_loop().is_none();
        let closes = [0, 1].map(|d| periods[d].is_some() && (winds[d] || reaches_around));
        let layout = face.uv_layout();
        let mut region = layout.range;
        for d in 0..2 {
            if let (true, Some(p)) = (closes[d], periods[d]) {
                let from = region.min.component(d);
                region = Box2::new(region.min, region.max.with_component(d, from + p));
            }
        }
        if !region.is_finite() {
            invalid_face(face, "it has no bounding loop on an unbounded surface".to_string());
        }
        let mut rings = Vec::new();
        let mesh_point = |uv: Vec2| RimPoint {
            uv,
            sheet: [0, 0],
            side: RimSide::Mesh,
        };
        match closes {
            [true, true] => {}
            [false, false] => {
                if reaches_around {
                    // Around its holes the face is the rectangle of the surface.
                    rings.push(Chain {
                        points: [
                            region.min,
                            Vec2::new(region.max.x, region.min.y),
                            region.max,
                            Vec2::new(region.min.x, region.max.y),
                        ]
                        .map(mesh_point)
                        .to_vec(),
                        turns: [0, 0],
                    });
                }
            }
            _ => {
                let d = if closes[0] { 0 } else { 1 };
                let o = 1 - d;
                let along = |w: &(i32, i32)| if d == 0 { w.0 } else { w.1 };
                // A loop that winds bounds the face from below (the face lies at the larger coordinate across) or from
                // above; where one of them is missing, or no loop winds at all, the face reaches the end of the
                // surface there.
                let below = windings.iter().any(|w| along(w) != 0 && bounds_from_below(d, along(w)));
                let above = windings
                    .iter()
                    .any(|w| along(w) != 0 && !bounds_from_below(d, along(w)));
                let period = periods[d].expect("a face closes along a periodic direction");
                let from = region.min.component(d);
                // Counterclockwise around the face: the ring below runs along +u, or along −v; the ring above the
                // other way.
                let forwards = if d == 0 { 1 } else { -1 };
                for (missing, across, direction) in [
                    (!below, region.min.component(o), forwards),
                    (!above, region.max.component(o), -forwards),
                ] {
                    if !missing {
                        continue;
                    }
                    if periods[o].is_some() {
                        invalid_face(
                            face,
                            "a band around its surface is bounded on one side only".to_string(),
                        );
                    }
                    let points = (0..PERIOD_PIECES)
                        .map(|k| {
                            let step = period * (k as f64 / PERIOD_PIECES as f64);
                            mesh_point(
                                Vec2::ZERO
                                    .with_component(d, from + f64::from(direction) * step)
                                    .with_component(o, across),
                            )
                        })
                        .collect();
                    let mut turns = [0, 0];
                    turns[d] = direction;
                    rings.push(Chain { points, turns });
                }
            }
        }
        Outline {
            face,
            loops,
            windings,
            shifts: layout.shifts,
            closes,
            region,
            rings,
        }
    }

    /// The face.
    pub(crate) fn face(&self) -> FaceRef<'w> {
        self.face
    }

    /// Along which of u and v the face closes around a period.
    pub(crate) fn closes(&self) -> [bool; 2] {
        self.closes
    }

    /// The range of the face in the parameter plane: one period along a direction in which it closes, bounded along
    /// the others.
    pub(crate) fn region(&self) -> Box2 {
        self.region
    }

    /// The rim with the samples `samples` gives for each lane: the parameters of its edge, ascending along the curve.
    /// With `matched`, for a face whose lanes have their samples at matching places ([`super::beside`]), two samples
    /// across from each other within the tolerances of their edges are one point ([`Outline::one_point_per_touch`]).
    ///
    /// # Preconditions
    /// The samples of a lane begin and end with the ends of its edge.
    ///
    /// # Cost
    /// One evaluation of the curve of a lane in the parameter plane per sample; per vertex the places of the lanes
    /// that begin there; with `matched` that of [`Outline::one_point_per_touch`].
    pub(crate) fn rim(&self, samples: impl Fn(LaneRef<'w>) -> Vec<f64>, matched: bool) -> Rim<'w> {
        let surface = self.face.surface();
        let (pu, pv) = surface.periods();
        let periods = [pu, pv];
        let mut lanes: Vec<RimLane<'w>> = Vec::new();
        let mut chains: Vec<Chain> = Vec::with_capacity(self.loops.len() + self.rings.len());
        for (c, in_order) in self.loops.iter().enumerate() {
            let first = lanes.len();
            for &lane in in_order {
                let mut ts = samples(lane);
                let (s, t) = lane.uv_range();
                if is_descending(s, t) {
                    ts.reverse();
                }
                lanes.push(RimLane {
                    lane,
                    ts,
                    chain: c,
                    start: 0,
                });
            }
            let turns = self.windings[c];
            // Where the loop closes: the start of its first lane, moved by its winding.
            let turned = Vec2::new(
                pu.map_or(0.0, |p| f64::from(turns.0) * p),
                pv.map_or(0.0, |p| f64::from(turns.1) * p),
            );
            let start_of = |l: &RimLane<'w>| l.lane.pcurve().eval(l.ts[0]);
            let closing = start_of(&lanes[first]) + turned;
            let mut points: Vec<RimPoint> = Vec::new();
            let count = lanes.len() - first;
            for k in 0..count {
                let index = first + k;
                lanes[index].start = points.len();
                let (lane, n) = (lanes[index].lane, lanes[index].ts.len());
                assert!(n >= 2, "a lane has samples at both ends, got {n}");
                for j in 0..n - 1 {
                    points.push(RimPoint {
                        uv: lane.pcurve().eval(lanes[index].ts[j]),
                        sheet: [0, 0],
                        side: RimSide::Lane { lane: index, piece: j },
                    });
                }
                let next = if k + 1 < count {
                    start_of(&lanes[index + 1])
                } else {
                    closing
                };
                let end = lane.pcurve().eval(lanes[index].ts[n - 1]);
                if passes_pole(surface, end, next) {
                    // The lane keeps its last point, and a side along the pole leads on from it.
                    points.push(RimPoint {
                        uv: end,
                        sheet: [0, 0],
                        side: RimSide::Mesh,
                    });
                }
            }
            // Into the copy of the parameter plane in which the loops bound the face together: along a direction in
            // which the face closes that is a sheet, along another one a place.
            let shift = self.shifts[c];
            for point in &mut points {
                for (d, period) in periods.iter().enumerate() {
                    let by = shift.component(d);
                    match (self.closes[d], *period) {
                        (true, Some(p)) => point.sheet[d] += (by / p).round() as i32,
                        _ => point.uv = point.uv.with_component(d, point.uv.component(d) + by),
                    }
                }
            }
            chains.push(Chain {
                points,
                turns: [
                    if self.closes[0] { turns.0 } else { 0 },
                    if self.closes[1] { turns.1 } else { 0 },
                ],
            });
        }
        self.one_point_per_vertex(&mut chains, &lanes);
        if matched {
            self.one_point_per_touch(&mut chains, &lanes);
        }
        chains.extend(self.rings.iter().cloned());
        Rim { lanes, chains }
    }

    /// Gives every lane that begins at a vertex in its chain the same point there: the start of the first such lane of
    /// the face at the same place ([`SurfaceEval::is_same_place`], within the minimum size of the tolerance of the
    /// vertex), on the sheet next to the start of the lane (along a direction in which the face does not close: moved
    /// by periods next to it). A chain takes the point of a vertex from the lane that begins there (in the direction
    /// of the chain, which on a face mirrored in the parameter plane runs the loop backwards), and the curves of two
    /// lanes meet at their vertex only up to rounding; where a vertex begins one lane of the face, that is the only
    /// point the polygons have there. A vertex at which two lanes begin (the root of a slit, whose loop runs out along
    /// it and back, or two loops touching at a vertex) would otherwise get two corners a rounding apart, and the sides
    /// at them would cross or pass through a corner, which no valid face does.
    ///
    /// A vertex on an edge along which a face meets itself (the side face of a twisted sweep on both rims of one side
    /// edge) lies at two places of the face, each a corner of its own: moved onto the first, the polygon jumped across
    /// the face from the other one.
    ///
    /// # Cost
    /// O(lanes · log vertices); one map of the vertices; two evaluations of the surface per further lane at a vertex.
    fn one_point_per_vertex(&self, chains: &mut [Chain], lanes: &[RimLane<'w>]) {
        let surface = self.face.surface();
        let mut first: BTreeMap<VertexId, Vec<Vec2>> = BTreeMap::new();
        for lane in lanes {
            // The chain runs the lane from its first sample, the start of its edge if they ascend.
            let edge = lane.lane.edge();
            let ascending = compare_exact(
                lane.ts[0],
                lane.ts[lane.ts.len() - 1],
                "the first and the last sample of a lane, its ends, distinct and ordered as the chain runs",
            ) != Ordering::Greater;
            let at_first = if ascending { edge.start() } else { edge.end() };
            let Some(vertex) = at_first else {
                continue;
            };
            let point = &mut chains[lane.chain].points[lane.start];
            let here = self.place_of(point);
            let reach = MIN_FEATURE_FACTOR * vertex.tolerance();
            let places = first.entry(vertex.id()).or_default();
            let place = match places.iter().find(|&&place| surface.is_same_place(place, here, reach)) {
                Some(&place) => place,
                None => {
                    places.push(here);
                    here
                }
            };
            self.move_to(point, place);
        }
    }

    /// Gives two samples of different lanes that lie across from each other within the sum of the tolerances of their
    /// edges the same point, that of the first in the order of the chains: there the curves of the lanes are one, and
    /// nothing of the face lies between them. Each sample is one with at most one of another lane, the pairs taken from
    /// the closest on, so that two rows of samples finer than the tolerance pair up and do not all become one point.
    /// Two places of the face at one point in space ([`SurfaceEval::is_same_place`]) stay two.
    ///
    /// # Cost
    /// One evaluation of the surface per point of the rim, O(points · log points) to find those close together, and two
    /// evaluations per pair of them.
    fn one_point_per_touch(&self, chains: &mut [Chain], lanes: &[RimLane<'w>]) {
        let surface = self.face.surface();
        /// A point of the rim: its place in space, the lane that begins its side, and where it is in the chains.
        struct Sampled {
            at: Vec3,
            lane: usize,
            chain: usize,
            index: usize,
        }
        let mut points: Vec<Sampled> = Vec::new();
        for (c, chain) in chains.iter().enumerate() {
            for (index, point) in chain.points.iter().enumerate() {
                if let RimSide::Lane { lane, .. } = point.side {
                    points.push(Sampled {
                        at: surface.eval(point.uv.x, point.uv.y),
                        lane,
                        chain: c,
                        index,
                    });
                }
            }
        }
        let tolerance = |k: usize| lanes[points[k].lane].lane.edge().tolerance();
        let widest = largest_exact(
            lanes.iter().map(|lane| lane.lane.edge().tolerance()),
            0.0,
            "tolerances of edges, the largest of which bounds the reach of all; a tie changes nothing",
        );
        let order =
            |a: f64, b: f64| compare_exact(a, b, "coordinates and distances, put in order; ties keep the order");
        let mut along: Vec<usize> = (0..points.len()).collect();
        along.sort_by(|&i, &j| order(points[i].at.x, points[j].at.x));
        let mut pairs: Vec<(f64, usize, usize)> = Vec::new();
        for (k, &i) in along.iter().enumerate() {
            for &j in &along[k + 1..] {
                if order(points[j].at.x - points[i].at.x, 2.0 * widest) == Ordering::Greater {
                    break;
                }
                let apart = points[i].at.dist(points[j].at);
                if points[i].lane != points[j].lane
                    && compare_with_tolerance(apart, 0.0, tolerance(i) + tolerance(j)) == Comparison::Within
                {
                    pairs.push((apart, i.min(j), i.max(j)));
                }
            }
        }
        pairs.sort_by(|a, b| order(a.0, b.0).then((a.1, a.2).cmp(&(b.1, b.2))));
        // Per sample and other lane whether it has its partner there.
        let mut taken: BTreeSet<(usize, usize)> = BTreeSet::new();
        let mut one = DisjointSets::new(points.len());
        for (_, i, j) in pairs {
            let (with_j, with_i) = ((i, points[j].lane), (j, points[i].lane));
            if taken.contains(&with_j) || taken.contains(&with_i) {
                continue;
            }
            let [a, b] = [i, j].map(|k| self.place_of(&chains[points[k].chain].points[points[k].index]));
            if !surface.is_same_place(a, b, tolerance(i) + tolerance(j)) {
                continue;
            }
            taken.extend([with_j, with_i]);
            one.union(i, j);
        }
        for k in 0..points.len() {
            let first = one.find(k);
            if first != k {
                let place = self.place_of(&chains[points[first].chain].points[points[first].index]);
                self.move_to(&mut chains[points[k].chain].points[points[k].index], place);
            }
        }
    }

    /// Where `point` lies, its sheets counted in.
    fn place_of(&self, point: &RimPoint) -> Vec2 {
        let mut place = point.uv;
        for (d, period) in self.periods().into_iter().enumerate() {
            if let (true, Some(p)) = (self.closes[d], period) {
                place = place.with_component(d, place.component(d) + f64::from(point.sheet[d]) * p);
            }
        }
        place
    }

    /// Moves `point` to `place`, the same place of the face up to whole periods, on the sheet next to where it lies;
    /// along a direction in which the face does not close moved by periods next to it.
    fn move_to(&self, point: &mut RimPoint, place: Vec2) {
        let here = self.place_of(point);
        let mut uv = place;
        for (d, period) in self.periods().into_iter().enumerate() {
            let Some(p) = period else {
                continue;
            };
            let turns = periods_between(place.component(d), here.component(d), p);
            if self.closes[d] {
                point.sheet[d] = turns as i32;
            } else {
                uv = uv.with_component(d, place.component(d) + turns * p);
            }
        }
        point.uv = uv;
    }

    /// The periods of the surface along u and v.
    fn periods(&self) -> [Option<f64>; 2] {
        let (pu, pv) = self.face.surface().periods();
        [pu, pv]
    }
}

/// True if a loop passes a pole from `end`, the end of a lane, to `next`, the start of the next lane or the point
/// where the loop closes after its last lane: they lie apart in the parameter plane, on a pole of the surface within
/// the linear resolution.
fn passes_pole(surface: &Surface, end: Vec2, next: Vec2) -> bool {
    !same_uv(end, next) && surface.is_pole(end, LINEAR_RESOLUTION)
}

impl Rim<'_> {
    /// The chain and the index in it of sample `j` of lane `lane`, and whether the sample lies beyond the last point
    /// of the chain, where the chain has closed and the point is its first again, the turns of the chain on.
    pub(crate) fn place_of(&self, lane: usize, j: usize) -> (usize, usize, bool) {
        let l = &self.lanes[lane];
        let n = self.chains[l.chain].points.len();
        let at = l.start + j;
        (l.chain, at % n, at >= n)
    }

    /// Where sample `j` of lane `lane` lies: its (u, v) and its sheet, the turns of its chain counted in where the
    /// sample closes it.
    pub(crate) fn sample_point(&self, lane: usize, j: usize) -> (Vec2, [i32; 2]) {
        let (chain, at, closed) = self.place_of(lane, j);
        let c = &self.chains[chain];
        let point = c.points[at];
        let turns = if closed { c.turns } else { [0, 0] };
        (point.uv, [point.sheet[0] + turns[0], point.sheet[1] + turns[1]])
    }
}
