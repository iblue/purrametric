//! The tessellation of one face, in the parameter plane of its surface:
//!
//! 1. The edges of the lanes are sampled into polylines (deviation of the chords at most `chord`, tangents of
//!    neighbouring points at most `angle` apart); vertices are always points, and samples next to a vertex that lie
//!    on another edge there are left out (where two edges touch at a vertex). Every face of an edge samples the same
//!    curve with the same parameters, so the meshes meet at the edge.
//! 2. The chain of each loop in the parameter plane, run so that the face lies left, gives a polygon. A loop that
//!    winds around a periodic surface (the circles of a cylinder mantle) is open in the plane; the meshes close the
//!    strip between two such loops (or between one and a pole) by sides on the line u = a and u = a + P, where the
//!    points occur twice. A face without a loop that bounds it (a sphere, a torus, a sphere with holes) gets the
//!    rectangle of the domain as its outer polygon.
//! 3. The constrained Delaunay triangulation of the polygons, then refinement: a triangle whose image deviates from
//!    the surface by more than `chord` (at its centre and at the middles of its splittable sides) or whose normals
//!    differ by more than `angle` is split, the one with the longest side in space first, on equal length the one
//!    with the smaller number, so that the mesh is deterministic. A side that is not a lane is split at its middle;
//!    otherwise a point goes into the centre.
//! 4. Every point gets the point and the normal of the face at its (u, v), every lane its polyline with the tangent
//!    and the curvature of the curve, in the direction of travel of the lane.
//!
//! Steps 3 and 4 also mesh a rectangle of a surface without a face ([`mesh_patch`]), for drawing a surface in the
//! trace: the same refinement with the normal of the surface instead of that of a face. Steps 1 and 2 and the
//! triangulation of step 3 also serve the mass properties ([`PlaneRegion`]).

use std::cmp::{Ordering, Reverse};
use std::collections::{BTreeSet, BinaryHeap};

use pm_geometric_algorithms::prelude::*;
use pm_geometric_algorithms::{Polygon, Side, Triangulation, TriangulationError};
use pm_geometry::{CurveEval, PCurveEval, Surface, SurfaceEval, periods_between, unroll};
use pm_numerics::{Box2, LINEAR_RESOLUTION, MIN_FEATURE_FACTOR, Roots, Vec2, Vec3, same_parameter};
use pm_oriented_geometry::prelude::*;
use pm_topology::{EdgeRef, FaceRef, LaneRef, VertexRef};

use crate::mesh::{FaceMesh, MeshEdge, MeshQuality, MeshVertex};

/// Most points of the mesh of one face. Bounds the memory of a face whose refinement does not converge (a deviation
/// the quality cannot reach, e.g. against a curve sampled with a coarser tolerance than the surface allows): about
/// 10 MB per face. A face that fills a screen of 2·10⁶ pixels at a chord of half a pixel needs a few hundred
/// thousand points at most. Depends on nothing else.
const MESH_MAX_POINTS: usize = 1 << 18;

/// What the refinement evaluates: the point and the normal at (u, v). Implemented by a face (the normal out of the
/// material) and by a bare surface (its own normal); generic, so the inner loop of the refinement makes no dynamic
/// call.
trait Meshed {
    fn point(&self, uv: Vec2) -> Vec3;
    fn normal(&self, uv: Vec2) -> Vec3;
}

impl Meshed for FaceRef<'_> {
    fn point(&self, uv: Vec2) -> Vec3 {
        OrientedFaceRef::point(*self, uv)
    }

    fn normal(&self, uv: Vec2) -> Vec3 {
        OrientedFaceRef::normal(*self, uv)
    }
}

impl Meshed for Surface {
    fn point(&self, uv: Vec2) -> Vec3 {
        self.eval(uv.x, uv.y)
    }

    fn normal(&self, uv: Vec2) -> Vec3 {
        SurfaceEval::normal(self, uv.x, uv.y)
    }
}

/// The mesh of a rectangle of a surface: points, normals of the surface and triangles, three indices each,
/// counterclockwise seen from the side the normal points to.
pub(crate) struct Patch {
    pub(crate) points: Vec<Vec3>,
    pub(crate) normals: Vec<Vec3>,
    pub(crate) triangles: Vec<u32>,
}

/// Meshes the rectangle `uv` of `surface` with the refinement of the faces: two triangles, refined until they meet
/// `quality`; every side of the rectangle may be split.
///
/// # Preconditions
/// `uv` is finite, not empty and lies in the domain of the surface, where the normal is defined.
///
/// # Cost
/// O(points · log points), as for a face.
pub(crate) fn mesh_patch(surface: &Surface, uv: Box2, quality: MeshQuality) -> Patch {
    assert!(
        uv.is_finite() && uv.area() > 0.0,
        "a patch is a finite rectangle with area, got {uv:?}"
    );
    let corners = vec![
        uv.min,
        Vec2::new(uv.max.x, uv.min.y),
        uv.max,
        Vec2::new(uv.min.x, uv.max.y),
    ];
    let rectangle = Polygon {
        splittable: vec![true; corners.len()],
        points: corners,
    };
    let mut tri = Triangulation::new(&[rectangle]).expect("a rectangle does not cross itself");
    let mut uvs: Vec<Vec2> = tri.points().to_vec();
    let mut points: Vec<Vec3> = uvs.iter().map(|&p| Meshed::point(surface, p)).collect();
    let mut normals: Vec<Vec3> = uvs.iter().map(|&p| Meshed::normal(surface, p)).collect();
    refine(surface, quality, &mut tri, &mut uvs, &mut points, &mut normals);
    let triangles = tri.triangles().flat_map(|t| tri.corners(t)).collect();
    Patch {
        points,
        normals,
        triangles,
    }
}

/// A lane of the face with the parameters of its points, in the order in which the face lies left in (u, v).
struct LanePoints<'w> {
    lane: LaneRef<'w>,
    ts: Vec<f64>,
}

/// Leaves out the inner samples of the edge next to a vertex that lie on another edge at that vertex, within the sum
/// of the tolerances of both edges ([`GeometricAlgorithmsCurve::leading_on`]): where two edges touch at a vertex, the
/// face between them has no width there, and a sample a hair from the vertex (e.g. where the sampling breaks a circle
/// at a quadrant point) can lie across the other edge, so that the polygon of the face would cross itself. Decided per
/// edge against all edges at its vertices, not per face against the neighbouring lane, so that every face of the edge
/// keeps the same samples and the meshes meet at it. `ts` ascends along the curve.
///
/// # Cost
/// Per vertex and other edge a projection per sample up to the first one off it, usually one.
fn without_corner_samples(edge: EdgeRef<'_>, ts: &mut Vec<f64>) {
    let n = ts.len();
    if n <= 2 {
        return;
    }
    let run = |vertex: Option<VertexRef<'_>>, inner: &[f64], backwards: bool| -> usize {
        let Some(vertex) = vertex else {
            return 0;
        };
        vertex
            .edges()
            .filter(|other| other.id() != edge.id())
            .map(|other| {
                let tol = edge.tolerance() + other.tolerance();
                let (curve, s0, s1) = (other.curve(), other.t0(), other.t1());
                if backwards {
                    edge.curve().leading_on(inner.iter().rev().copied(), curve, s0, s1, tol)
                } else {
                    edge.curve().leading_on(inner.iter().copied(), curve, s0, s1, tol)
                }
            })
            .max()
            .unwrap_or(0)
    };
    let after = run(edge.start(), &ts[1..n - 1], false);
    let before = run(edge.end(), &ts[1 + after..n - 1], true);
    ts.drain(n - 1 - before..n - 1);
    ts.drain(1..1 + after);
}

/// A point of a chain in the parameter plane, unrolled.
#[derive(Clone, Copy)]
struct ChainPoint {
    uv: Vec2,
}

/// The polygon of one loop in the parameter plane, with the places of the points of its lanes.
struct Chain {
    points: Vec<ChainPoint>,
    /// Per lane of this chain (index into the lanes of the face) and per parameter the chain indices of its point,
    /// two where the point lies on the seam inside the lane.
    places: Vec<(usize, Vec<Vec<usize>>)>,
    /// The winding along the periodic direction of the strip: 0 for a closed loop, ±1 for a loop around the surface.
    winding: i32,
}

/// See the module documentation.
///
/// # Preconditions
/// As for [`PlaneRegion::new`].
///
/// # Cost
/// O(points · log points) for the triangulation and the refinement; allocations per face, none per point beyond the
/// growth of the buffers.
pub(crate) fn tessellate(face: FaceRef<'_>, quality: MeshQuality) -> FaceMesh {
    PlaneRegion::new(face, quality).mesh(quality)
}

/// A face in the parameter plane of its surface: its lanes sampled (step 1), the chains of its loops closed into
/// polygons (step 2) and their triangulation (step 3) before the refinement. The mesh refines it; the mass properties
/// integrate over its triangles and correct its sides on lanes to the curves of the lanes.
///
/// Invariants: every lane of the face has its parameters in `lanes`, in the order in which the face lies left in
/// (u, v); `places` gives per chain and chain index the polygon and the position of the point in `tri`. Established
/// by [`PlaneRegion::new`].
pub(crate) struct PlaneRegion<'w> {
    face: FaceRef<'w>,
    lanes: Vec<LanePoints<'w>>,
    chains: Vec<Chain>,
    places: Vec<Vec<(usize, usize)>>,
    tri: Triangulation,
}

/// A side of the triangulation of a [`PlaneRegion`] that lies on a lane: the chord from `uv.0` to `uv.1`, whose
/// curve in the parameter plane runs from the parameter `t.0` to `t.1` of the lane, shifted by `shift` (periods, so
/// that it meets the chord at `uv.0`). The face lies left of the chord in that direction.
#[derive(Clone, Copy, Debug)]
pub(crate) struct LaneSide<'w> {
    pub(crate) lane: LaneRef<'w>,
    pub(crate) t: (f64, f64),
    pub(crate) uv: (Vec2, Vec2),
    pub(crate) shift: Vec2,
}

impl<'w> PlaneRegion<'w> {
    /// The region of `face`, its lanes sampled to `quality`; where the polygons of two loops cross because the
    /// loops lie closer than the chord, the boundary is sampled finer until they do not.
    ///
    /// # Preconditions
    /// On a surface periodic in both directions the loops wind in at most one of them; a face without a bounding
    /// loop lies on a surface bounded in its non-periodic directions; the loops of the face lie in one copy of the
    /// parameter plane in the direction they do not wind in.
    ///
    /// # Cost
    /// O(boundary points · log boundary points) for the triangulation, repeated for every halving of the chord.
    pub(crate) fn new(face: FaceRef<'w>, quality: MeshQuality) -> PlaneRegion<'w> {
        let floor = MIN_FEATURE_FACTOR * LINEAR_RESOLUTION / 2.0;
        let mut chord = quality.chord();
        loop {
            match PlaneRegion::attempt(face, quality, chord) {
                Ok(region) => return region,
                Err(TriangulationError::Crossing) => {
                    // The polylines of two loops cross because the loops lie closer than the chord: sample the
                    // boundary finer. Below half the minimum size the loops of a valid face cannot cross.
                    assert!(chord > floor, "the loops of {:?} cross", face.name());
                    chord /= 2.0;
                }
            }
        }
    }

    /// One region with the boundary sampled at `boundary_chord`.
    fn attempt(
        face: FaceRef<'w>,
        quality: MeshQuality,
        boundary_chord: f64,
    ) -> Result<PlaneRegion<'w>, TriangulationError> {
        let surface = face.surface();
        let periods = surface.periods();
        let mirrored = face.is_uv_mirrored();
        let mut lanes: Vec<LanePoints<'_>> = Vec::new();
        let mut loops: Vec<Vec<usize>> = Vec::new();
        for lp in face.loops() {
            let mut in_order: Vec<LaneRef<'_>> = lp.lanes().collect();
            if mirrored {
                in_order.reverse();
            }
            let mut indices = Vec::new();
            for lane in in_order {
                let e = lane.edge();
                let mut ts = e.curve().sample(e.t0(), e.t1(), boundary_chord, Some(quality.angle()));
                without_corner_samples(e, &mut ts);
                let (s, t) = lane.uv_range();
                if s > t {
                    ts.reverse();
                }
                indices.push(lanes.len());
                lanes.push(LanePoints { lane, ts });
            }
            loops.push(indices);
        }
        // The windings of the loops along the chains as run here (reversed on a mirrored face), and the periodic
        // direction of the strip.
        let windings: Vec<(i32, i32)> = face
            .loops()
            .map(|lp| {
                let (u, v) = lp.winding();
                if mirrored { (-u, -v) } else { (u, v) }
            })
            .collect();
        let strip = windings
            .iter()
            .find(|w| **w != (0, 0))
            .map(|w| if w.0 != 0 { 0 } else { 1 });
        if let Some(d) = strip {
            assert!(
                windings.iter().all(|w| (if d == 0 { w.1 } else { w.0 }) == 0),
                "the loops of {:?} wind in at most one direction",
                face.name()
            );
        }
        let seam = strip.map(|d| {
            let first = loops[windings.iter().position(|w| *w != (0, 0)).expect("a winding loop")][0];
            let uv = lanes[first].lane.pcurve().eval(lanes[first].ts[0]);
            (d, uv.component(d), period(periods, d))
        });
        if let Some((d, a, p)) = seam {
            for (l, w) in loops.iter().zip(&windings) {
                if *w != (0, 0) {
                    put_point_on_seam(&mut lanes, l, d, a, p);
                }
            }
        }
        let mut chains: Vec<Chain> = loops
            .iter()
            .zip(&windings)
            .map(|(l, w)| chain(&lanes, l, strip.map_or(0, |d| if d == 0 { w.0 } else { w.1 })))
            .collect();
        if let Some((d, a, p)) = seam {
            for c in chains.iter_mut().filter(|c| c.winding != 0) {
                rotate_to_seam(c, d, a, p);
            }
        }
        let (polygons, places) = polygons(face, &chains, seam);
        let tri = Triangulation::new(&polygons)?;
        Ok(PlaneRegion {
            face,
            lanes,
            chains,
            places,
            tri,
        })
    }

    /// The triangles in the parameter plane, each as its three corners in (u, v), counterclockwise.
    pub(crate) fn triangles(&self) -> impl Iterator<Item = [Vec2; 3]> + '_ {
        self.tri
            .triangles()
            .map(|t| self.tri.corners(t).map(|v| self.tri.point(v)))
    }

    /// The number of triangles.
    pub(crate) fn triangle_count(&self) -> usize {
        self.tri.triangles().count()
    }

    /// The sides of the triangulation on lanes, one per pair of neighbouring sampled points of every lane.
    pub(crate) fn lane_sides(&self) -> Vec<LaneSide<'w>> {
        let mut sides = Vec::new();
        for (k, chain) in self.chains.iter().enumerate() {
            for (lane_index, params) in &chain.places {
                let lp = &self.lanes[*lane_index];
                for j in 0..params.len() - 1 {
                    // A point on the seam inside the lane has two chain indices; the side uses the one next to the
                    // other end, as the polygon does.
                    let (a, b) = params[j]
                        .iter()
                        .find_map(|&a| params[j + 1].iter().find(|&&b| b == a + 1).map(|&b| (a, b)))
                        .expect("neighbouring points of a lane are neighbours in its chain");
                    let uv = (self.uv_of(k, a), self.uv_of(k, b));
                    let t = (lp.ts[j], lp.ts[j + 1]);
                    sides.push(LaneSide {
                        lane: lp.lane,
                        t,
                        uv,
                        shift: uv.0 - lp.lane.pcurve().eval(t.0),
                    });
                }
            }
        }
        sides
    }

    /// The (u, v) of the point `index` of chain `chain` in the triangulation, shifted by periods as its polygon is.
    fn uv_of(&self, chain: usize, index: usize) -> Vec2 {
        self.tri.point(vertex_of(&self.tri, &self.places, chain, index))
    }

    /// Steps 3 (refinement) and 4: the mesh of the face.
    fn mesh(self, quality: MeshQuality) -> FaceMesh {
        let PlaneRegion {
            face,
            lanes,
            chains,
            places,
            mut tri,
        } = self;
        let mirrored = face.is_uv_mirrored();
        let mut uvs: Vec<Vec2> = tri.points().to_vec();
        let mut points: Vec<Vec3> = uvs.iter().map(|&uv| face.point(uv)).collect();
        let mut normals: Vec<Vec3> = uvs.iter().map(|&uv| face.normal(uv)).collect();
        refine(&face, quality, &mut tri, &mut uvs, &mut points, &mut normals);
        let vertex_of = |chain: usize, index: usize| vertex_of(&tri, &places, chain, index);
        let mut triangles = Vec::new();
        let mut side_normals = Vec::new();
        for t in tri.triangles() {
            let [a, b, c] = tri.corners(t);
            let corners = if mirrored { [a, c, b] } else { [a, b, c] };
            for i in 0..3 {
                let (x, y) = (corners[i], corners[(i + 1) % 3]);
                side_normals.push(face.normal((uvs[x as usize] + uvs[y as usize]) * 0.5));
            }
            triangles.extend_from_slice(&corners);
        }
        let mut edges = Vec::with_capacity(lanes.len());
        let mut vertices = Vec::new();
        let mut seen = BTreeSet::new();
        for (k, chain) in chains.iter().enumerate() {
            for (lane_index, params) in &chain.places {
                let lp = &lanes[*lane_index];
                let mut flat: Vec<(u32, f64)> = Vec::new();
                for (j, list) in params.iter().enumerate() {
                    for &index in list {
                        flat.push((vertex_of(k, index), lp.ts[j]));
                    }
                }
                let (start, _) = lp.lane.range();
                let (s, _) = lp.lane.uv_range();
                if s != start {
                    flat.reverse();
                }
                edges.push(mesh_edge(lp.lane, &flat));
                if let Some(v) = lp.lane.start_vertex()
                    && seen.insert(v.id())
                {
                    vertices.push(MeshVertex {
                        vertex: v.id(),
                        index: flat[0].0,
                    });
                }
            }
        }
        FaceMesh {
            face: face.id(),
            points,
            normals,
            uvs,
            triangles,
            side_normals,
            edges,
            vertices,
        }
    }
}

/// The vertex of `tri` at the point `index` of chain `chain`, by the places of the chains in the polygons.
fn vertex_of(tri: &Triangulation, places: &[Vec<(usize, usize)>], chain: usize, index: usize) -> u32 {
    let (polygon, position) = places[chain][index];
    tri.input_vertices()[polygon][position]
}

/// The period along `d`.
fn period(periods: (Option<f64>, Option<f64>), d: usize) -> f64 {
    let p = if d == 0 { periods.0 } else { periods.1 };
    p.expect("a loop winds only in a periodic direction")
}

/// Makes sure that a point of the winding loop lies on the seam a (modulo the period): if none does, the parameter
/// where its polyline crosses the seam is found on the curve of its lane and inserted there.
fn put_point_on_seam(lanes: &mut [LanePoints<'_>], indices: &[usize], d: usize, a: f64, p: f64) {
    let on_seam = |uv: Vec2| same_parameter(unroll(uv.component(d), a, p), a);
    for &i in indices {
        let lp = &lanes[i];
        if lp.ts.iter().any(|&t| on_seam(lp.lane.pcurve().eval(t))) {
            return;
        }
    }
    for &i in indices {
        let lane = lanes[i].lane;
        let pcurve = lane.pcurve();
        let ts = &lanes[i].ts;
        for j in 0..ts.len() - 1 {
            let (ca, cb) = (pcurve.eval(ts[j]).component(d), pcurve.eval(ts[j + 1]).component(d));
            let (fa, fb) = ((ca - a) / p, (cb - a) / p);
            let n = fa.min(fb).ceil();
            if n > fa.max(fb) {
                continue;
            }
            let target = a + n * p;
            let (lo, hi) = (ts[j].min(ts[j + 1]), ts[j].max(ts[j + 1]));
            let f = |t: f64| {
                let dv = pcurve.derivatives(t, 1);
                (dv.at(0).component(d) - target, dv.at(1).component(d))
            };
            let t = Roots::find_in(f, lo, hi, 0.0).expect("the curve of a lane is continuous across the seam");
            lanes[i].ts.insert(j + 1, t);
            return;
        }
    }
    unreachable!("a winding loop crosses every line across the strip");
}

/// The chain of the loop: every lane contributes its points except the last, which is the first of the next lane;
/// the last lane contributes its last point as well. For a closed loop that point coincides with the first and is
/// dropped from the polygon later.
fn chain(lanes: &[LanePoints<'_>], indices: &[usize], winding: i32) -> Chain {
    let mut points = Vec::new();
    let mut starts = Vec::new();
    for &i in indices {
        starts.push(points.len());
        let lp = &lanes[i];
        for &t in &lp.ts[..lp.ts.len() - 1] {
            points.push(ChainPoint {
                uv: lp.lane.pcurve().eval(t),
            });
        }
    }
    let last = &lanes[indices[indices.len() - 1]];
    let end_t = *last.ts.last().expect("a polyline has points");
    points.push(ChainPoint {
        uv: last.lane.pcurve().eval(end_t),
    });
    let final_index = points.len() - 1;
    let places = indices
        .iter()
        .enumerate()
        .map(|(k, &i)| {
            let n = lanes[i].ts.len();
            let end = if k + 1 < indices.len() {
                starts[k + 1]
            } else {
                final_index
            };
            let list = (0..n)
                .map(|j| if j + 1 < n { vec![starts[k] + j] } else { vec![end] })
                .collect();
            (i, list)
        })
        .collect();
    Chain {
        points,
        places,
        winding,
    }
}

/// Rotates a winding chain so that it begins at its point on the seam, and shifts it by periods so that it begins
/// at a. The point on the seam then occurs twice, at the start and at the end.
fn rotate_to_seam(c: &mut Chain, d: usize, a: f64, p: f64) {
    let m = c.points.len() - 1;
    let r = (0..m)
        .find(|&i| same_parameter(unroll(c.points[i].uv.component(d), a, p), a))
        .expect("a point of the winding chain lies on the seam");
    let shift = f64::from(c.winding) * p;
    if r != 0 {
        let mut rotated: Vec<ChainPoint> = c.points[r..=m].to_vec();
        for q in &c.points[1..=r] {
            rotated.push(ChainPoint {
                uv: q.uv.with_component(d, q.uv.component(d) + shift),
            });
        }
        let map = |old: usize| {
            if old >= r {
                old - r
            } else if old == 0 {
                m - r
            } else {
                m - r + old
            }
        };
        for (_, params) in &mut c.places {
            let n = params.len();
            for (j, list) in params.iter_mut().enumerate() {
                let old = list[0];
                *list = if old == r {
                    match (j == 0, j + 1 == n) {
                        (true, _) => vec![0],
                        (false, true) => vec![m],
                        (false, false) => vec![m, 0],
                    }
                } else {
                    vec![map(old)]
                };
            }
        }
        c.points = rotated;
    }
    let k = periods_between(c.points[0].uv.component(d), a, p);
    for q in &mut c.points {
        q.uv = q.uv.with_component(d, q.uv.component(d) + k * p);
    }
}

/// The polygons of the face and, per chain and chain index, the polygon and the position of the point.
fn polygons(
    face: FaceRef<'_>,
    chains: &[Chain],
    seam: Option<(usize, f64, f64)>,
) -> (Vec<Polygon>, Vec<Vec<(usize, usize)>>) {
    let mut polygons: Vec<Polygon> = Vec::new();
    let mut places: Vec<Vec<(usize, usize)>> = chains.iter().map(|c| vec![(0, 0); c.points.len()]).collect();
    let mut outer = false;
    let mut holes = pm_numerics::Box2::empty();
    for (k, c) in chains.iter().enumerate().filter(|(_, c)| c.winding == 0) {
        let n = c.points.len() - 1;
        let pts: Vec<Vec2> = c.points[..n].iter().map(|q| q.uv).collect();
        let area: f64 = (0..n).map(|i| pts[i].cross(pts[(i + 1) % n])).sum();
        if area > 0.0 {
            outer = true;
        } else {
            holes = holes.union(&pm_numerics::Box2::from_points(pts.iter().copied()));
        }
        let polygon = polygons.len();
        for (i, place) in places[k].iter_mut().enumerate() {
            *place = (polygon, if i == n { 0 } else { i });
        }
        polygons.push(Polygon {
            splittable: vec![false; n],
            points: pts,
        });
    }
    let surface = face.surface();
    let domain = surface.domain(pm_numerics::Box2::unbounded()).range;
    if let Some((d, _, p)) = seam {
        let o = 1 - d;
        let (lo, hi) = (domain.min.component(o), domain.max.component(o));
        // A chain bounds the face on the side of larger o if it runs +u (face left of +u is +v), or −v.
        let high_side = |c: &Chain| (c.winding > 0) == (d == 0);
        let mut strips: Vec<usize> = (0..chains.len()).filter(|&k| chains[k].winding != 0).collect();
        strips.sort_by(|&x, &y| {
            chains[x].points[0]
                .uv
                .component(o)
                .total_cmp(&chains[y].points[0].uv.component(o))
        });
        let mut pending: Option<Option<usize>> = None;
        let mut bands: Vec<(Option<usize>, Option<usize>)> = Vec::new();
        for &k in &strips {
            if high_side(&chains[k]) {
                assert!(pending.is_none(), "the strips of {:?} nest", face.name());
                pending = Some(Some(k));
            } else {
                bands.push((pending.take().unwrap_or(None), Some(k)));
            }
        }
        if let Some(lower) = pending {
            bands.push((lower, None));
        }
        for (lower, upper) in bands {
            let mut pts: Vec<Vec2> = Vec::new();
            let mut splittable: Vec<bool> = Vec::new();
            let index = polygons.len();
            let low_points: Vec<Vec2> = match lower {
                Some(k) => {
                    for (i, place) in places[k].iter_mut().enumerate() {
                        *place = (index, i);
                    }
                    chains[k].points.iter().map(|q| q.uv).collect()
                }
                None => {
                    assert!(
                        lo.is_finite(),
                        "the face {:?} is bounded below in its strip",
                        face.name()
                    );
                    let a = seam.map_or(0.0, |s| s.1);
                    let sign = if d == 0 { 1.0 } else { -1.0 };
                    vec![
                        Vec2::ZERO.with_component(o, lo).with_component(d, a),
                        Vec2::ZERO.with_component(o, lo).with_component(d, a + sign * p),
                    ]
                }
            };
            let virtual_low = lower.is_none();
            for (i, &q) in low_points.iter().enumerate() {
                pts.push(q);
                splittable.push(virtual_low || i + 1 == low_points.len());
            }
            let end = low_points.last().expect("a chain has points").component(d);
            match upper {
                Some(k) => {
                    let start = chains[k].points[0].uv.component(d);
                    let shift = periods_between(start, end, p) * p;
                    let base = pts.len();
                    let n = chains[k].points.len();
                    for (i, q) in chains[k].points.iter().enumerate() {
                        places[k][i] = (index, base + i);
                        pts.push(q.uv.with_component(d, q.uv.component(d) + shift));
                        splittable.push(i + 1 == n);
                    }
                }
                None => {
                    assert!(
                        hi.is_finite(),
                        "the face {:?} is bounded above in its strip",
                        face.name()
                    );
                    let begin = low_points[0].component(d);
                    pts.push(Vec2::ZERO.with_component(o, hi).with_component(d, end));
                    splittable.push(true);
                    pts.push(Vec2::ZERO.with_component(o, hi).with_component(d, begin));
                    splittable.push(true);
                }
            }
            polygons.push(Polygon {
                points: pts,
                splittable,
            });
        }
    } else if !outer {
        let (pu, pv) = surface.periods();
        let range = |lo: f64, hi: f64, p: Option<f64>, hole_lo: f64, hole_hi: f64| match p {
            Some(p) if hole_lo <= hole_hi => {
                let c = (hole_lo + hole_hi) / 2.0;
                (c - p / 2.0, c + p / 2.0)
            }
            Some(p) => (0.0, p),
            None => {
                assert!(
                    lo.is_finite() && hi.is_finite(),
                    "the face {:?} without a bounding loop is bounded",
                    face.name()
                );
                (lo, hi)
            }
        };
        let (u0, u1) = range(domain.min.x, domain.max.x, pu, holes.min.x, holes.max.x);
        let (v0, v1) = range(domain.min.y, domain.max.y, pv, holes.min.y, holes.max.y);
        polygons.push(Polygon {
            points: vec![
                Vec2::new(u0, v0),
                Vec2::new(u1, v0),
                Vec2::new(u1, v1),
                Vec2::new(u0, v1),
            ],
            splittable: vec![true; 4],
        });
    }
    (polygons, places)
}

/// A triangle waiting in the queue of the refinement: the longest side in space first, then the smaller number.
#[derive(PartialEq)]
struct Queued {
    length: f64,
    triangle: Reverse<u32>,
    version: u32,
}

impl Eq for Queued {}

impl PartialOrd for Queued {
    fn partial_cmp(&self, other: &Queued) -> Option<Ordering> {
        Some(self.cmp(other))
    }
}

impl Ord for Queued {
    fn cmp(&self, other: &Queued) -> Ordering {
        self.length
            .total_cmp(&other.length)
            .then(self.triangle.cmp(&other.triangle))
            .then(self.version.cmp(&other.version))
    }
}

/// Refines the triangulation until every triangle meets the quality (or the mesh has [`MESH_MAX_POINTS`] points),
/// keeping (u, v), points and normals of the new vertices.
fn refine<S: Meshed>(
    face: &S,
    quality: MeshQuality,
    tri: &mut Triangulation,
    uvs: &mut Vec<Vec2>,
    points: &mut Vec<Vec3>,
    normals: &mut Vec<Vec3>,
) {
    let side_length = |points: &[Vec3], c: [u32; 3], i: usize| {
        let (a, b) = Triangulation::side_ends(c, i);
        points[a as usize].dist(points[b as usize])
    };
    let longest = |tri: &Triangulation, points: &[Vec3], t: u32| {
        let c = tri.corners(t);
        (0..3).map(|i| side_length(points, c, i)).fold(0.0, f64::max)
    };
    let mut queue = BinaryHeap::new();
    for t in tri.triangles() {
        queue.push(Queued {
            length: longest(tri, points, t),
            triangle: Reverse(t),
            version: tri.version(t),
        });
    }
    while let Some(Queued {
        triangle: Reverse(t),
        version,
        ..
    }) = queue.pop()
    {
        if points.len() >= MESH_MAX_POINTS {
            break;
        }
        if !tri.contains(t) || tri.version(t) != version || !is_coarse(face, quality, tri, uvs, points, normals, t) {
            continue;
        }
        let c = tri.corners(t);
        let mut order = [0, 1, 2];
        order.sort_by(|&x, &y| side_length(points, c, y).total_cmp(&side_length(points, c, x)));
        let can_split = [0, 1, 2].map(|i| {
            let (a, b) = Triangulation::side_ends(c, i);
            let (a, b) = (uvs[a as usize], uvs[b as usize]);
            let m = (a + b) * 0.5;
            tri.side(t, i) != Side::Fixed && !(same_parameter(m.x, a.x) && same_parameter(m.y, a.y))
        });
        let inserted = if can_split[order[0]] {
            Some(tri.split_side(t, order[0]))
        } else {
            tri.insert_in(t, uv_centre(uvs, c)).or_else(|| {
                order
                    .iter()
                    .copied()
                    .find(|&i| can_split[i])
                    .map(|i| tri.split_side(t, i))
            })
        };
        let Some(v) = inserted else {
            continue;
        };
        let uv = tri.point(v);
        assert_eq!(v as usize, uvs.len(), "the triangulation numbers its vertices in order");
        uvs.push(uv);
        points.push(face.point(uv));
        normals.push(face.normal(uv));
        for &n in tri.changed() {
            if tri.contains(n) {
                queue.push(Queued {
                    length: longest(tri, points, n),
                    triangle: Reverse(n),
                    version: tri.version(n),
                });
            }
        }
    }
}

/// True if the triangle does not meet the quality: its image deviates from the surface by more than the chord at its
/// centre or at the middle of a side that may be split, or the normals at its corners and its centre differ by more
/// than the angle (between corners only across sides that may be split; a lane is already sampled to the quality).
fn is_coarse<S: Meshed>(
    face: &S,
    quality: MeshQuality,
    tri: &Triangulation,
    uvs: &[Vec2],
    points: &[Vec3],
    normals: &[Vec3],
    t: u32,
) -> bool {
    let corners = tri.corners(t);
    let uv_centre = uv_centre(uvs, corners);
    let c = corners.map(|v| v as usize);
    let centre = (points[c[0]] + points[c[1]] + points[c[2]]) * (1.0 / 3.0);
    if face.point(uv_centre).dist(centre) > quality.chord() {
        return true;
    }
    let n_centre = face.normal(uv_centre);
    if c.iter().any(|&k| normals[k].angle(n_centre) > quality.angle()) {
        return true;
    }
    (0..3).any(|i| {
        if tri.side(t, i) == Side::Fixed {
            return false;
        }
        let (x, y) = Triangulation::side_ends(corners, i);
        let (x, y) = (x as usize, y as usize);
        let mid = face.point((uvs[x] + uvs[y]) * 0.5);
        mid.dist((points[x] + points[y]) * 0.5) > quality.chord() || normals[x].angle(normals[y]) > quality.angle()
    })
}

/// The centre of a triangle in the parameter plane: the mean of the (u, v) of its corners.
fn uv_centre(uvs: &[Vec2], corners: [u32; 3]) -> Vec2 {
    let [a, b, c] = corners.map(|v| uvs[v as usize]);
    (a + b + c) * (1.0 / 3.0)
}

/// The polyline of a lane from its points (mesh index and parameter) in the direction of travel.
fn mesh_edge(lane: LaneRef<'_>, flat: &[(u32, f64)]) -> MeshEdge {
    let edge = lane.edge();
    let mut tangents = Vec::with_capacity(flat.len());
    let mut curvatures = Vec::with_capacity(flat.len());
    for &(_, t) in flat {
        tangents.push(lane.tangent(t).normalized().unwrap_or(Vec3::ZERO));
        let d = edge.curve().derivatives(t, 2);
        curvatures.push(d.curvature().unwrap_or(Vec3::ZERO));
    }
    MeshEdge {
        edge: edge.id(),
        indices: flat.iter().map(|&(i, _)| i).collect(),
        tangents,
        curvatures,
    }
}
