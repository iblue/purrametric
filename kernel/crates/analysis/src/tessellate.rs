//! The tessellation of one face, in the parameter plane of its surface:
//!
//! 1. The edges of the lanes are sampled into polylines (deviation of the chords at most `chord`, tangents of
//!    neighbouring points at most `angle` apart); vertices are always points, and samples next to a vertex that lie
//!    on another edge there are left out (where two edges touch at a vertex). Where the polygons of two loops of a
//!    face cross because the loops lie closer than the chord, the face samples its boundary at half the chord, and
//!    so on until they do not; a strip gets a sample of every winding loop on its seam (step 2). The face alone
//!    decides that ([`PlaneRegion::new`], the region of the mass properties); for a mesh the samples of every edge
//!    are decided once for all faces at it, with the finest chord they ask for and all their samples on seams
//!    ([`Boundaries`](crate::boundary::Boundaries)), and every face is built from those ([`PlaneRegion::shared`]), so
//!    that the meshes meet at the edge.
//! 2. The chain of each loop in the parameter plane, run so that the face lies left, gives a polygon. A loop that
//!    winds around a periodic surface (the circles of a cylinder mantle) is open in the plane; the meshes close the
//!    strip between two such loops (or between one and a pole) by sides on the line u = a and u = a + P, where the
//!    points occur twice. A loop that passes a pole (the apex of a cone, the pole of a sphere) leaves one lane there at
//!    another value of the coordinate that contracts than it enters the next; the polygon follows it along the pole
//!    with a side the refinement may split. A face without a loop that bounds it (a sphere, a torus, a sphere with
//!    holes) gets the rectangle of the domain as its outer polygon, its sides along a period in quarters.
//! 3. The constrained Delaunay triangulation of the polygons in the metric plane ([`Metric`]: the parameter plane
//!    scaled per direction by the step the quality allows there), then refinement: a triangle whose image deviates from
//!    the surface by more than `chord` (at its centre and at the middles of its splittable sides) or whose normals
//!    differ by more than `angle` (only if it is at least `chord` long in space) is split, the one with the longest
//!    side in space first, on equal length the one with the smaller number, so that the mesh is deterministic. Of its
//!    sides that are no lane, the one that misses the quality most is split at its middle (on a cylinder the side
//!    across the axis, not a longer one along it, whose middle lies on the surface); a triangle whose sides meet the
//!    quality gets a point at the centre of its circle in space where that lies inside it, otherwise its longest side
//!    is split, so that the new triangles are well shaped. Around a new point the sides are flipped by the shape of
//!    the triangles on the surface ([`SurfaceDelaunay`]).
//! 4. Every point gets the point and the normal of the face at its (u, v), every lane its polyline with the tangent
//!    and the curvature of the curve, in the direction of travel of the lane.
//!
//! Steps 3 and 4 also mesh a rectangle of a surface without a face ([`mesh_patch`]), for drawing a surface in the
//! trace: the same refinement with the normal of the surface instead of that of a face. Steps 1 and 2 and the
//! triangulation of step 3 also serve the mass properties ([`PlaneRegion`]).

use std::cmp::{Ordering, Reverse};
use std::collections::{BTreeMap, BTreeSet, BinaryHeap};
use std::sync::Arc;

use pm_arena::PersistentMap;
use pm_errors::{Bug, BugKind};
use pm_geometric_algorithms::prelude::*;
use pm_geometric_algorithms::{FlipRule, PlaneDelaunay, Polygon, Side, Triangulation, TriangulationError};
use pm_geometry::{
    CurveEval, PCurveEval, ParameterScales, Surface, SurfaceEval, periods_between, periods_from, representative_from,
    unroll,
};
use pm_numerics::{Box2, LINEAR_RESOLUTION, MIN_FEATURE_FACTOR, Roots, Vec2, Vec3, same_parameter, sqrt};
use pm_oriented_geometry::bounds_from_below;
use pm_oriented_geometry::prelude::*;
use pm_topology::{EdgeId, EdgeRef, FaceRef, LaneId, LaneRef, VertexId, VertexRef, World};
use pm_trace::Module;

use crate::mesh::{FaceMesh, MeshEdge, MeshQuality, MeshVertex};

/// Most points of the mesh of one face. Bounds the memory of a face whose refinement does not converge (a deviation
/// the quality cannot reach, e.g. against a curve sampled with a coarser tolerance than the surface allows): about
/// 10 MB per face. A face that fills a screen of 2·10⁶ pixels at a chord of half a pixel needs a few hundred
/// thousand points at most. Depends on nothing else.
const MESH_MAX_POINTS: usize = 1 << 18;

/// The pieces into which a side of the rectangle of the domain (the outer polygon of a face without a bounding loop)
/// is split where it spans a period: a quarter turn each, so that the chord of each piece in space stays within about
/// 11 % of the length of its image. The refinement splits the triangles with the longest sides in space first; a side
/// over the whole period has its ends at one point in space and a chord of length 0, however far its middle lies from
/// it (on a torus with a hole, the circle on top of the tube), so that it came last, while the triangles beside it were
/// split towards it without end. Depends on nothing else: four is the fewest pieces of a turn that keep the chord a
/// measure of the arc (half a turn is a diameter, 57 % shorter than its arc).
const PERIOD_PIECES: usize = 4;

/// The finest chord at which a face samples its boundary so that the polygons of its loops do not cross: half the
/// minimum size of a feature at the linear resolution. Two loops of a valid face lie at least the minimum size apart,
/// so their polylines, each within the chord of its curve, cannot cross below half of it; a face whose polygons still
/// cross there is not valid. Depends on [`MIN_FEATURE_FACTOR`] and [`LINEAR_RESOLUTION`].
pub(crate) const FINEST_BOUNDARY_CHORD: f64 = MIN_FEATURE_FACTOR * LINEAR_RESOLUTION / 2.0;

/// The plane the triangulation runs in: the parameter plane scaled per direction so that a unit in it is the step the
/// quality allows along that direction on the surface. So the Delaunay criterion makes triangles as long in each
/// direction as the surface allows there: on a cylinder narrow around the axis, where the chord needs points every few
/// millimetres, and long along it, where the surface is straight.
///
/// The step along a direction of normal curvature κ (the largest over the face, [`SurfaceEval::parameter_scales`]) is
/// the chord whose sagitta h²·κ / 8 is the chord of the quality, and whose ends' normals differ by at most its angle:
/// h = min(√(8·chord / κ), angle / κ). Along a straight direction (κ = 0, a plane, the axis of a cylinder) the step is
/// the size of the face, the longest of its sides in space; it bounds every step too, so that a plane is scaled the
/// same in both directions.
///
/// Decision (the documentation triangulates "in the parameter plane" without saying with which measure): one scale per
/// direction and face. In the bare parameter plane a unit of u on a cylinder of radius 50 is 50 mm long and a unit of v
/// 1 mm: a triangle well shaped in (u, v) is a sliver on the surface, and each split by the refinement made new
/// slivers, until the mesh was a fine grid in (u, v), hundreds of thousands of points where hundreds suffice. Scaled by
/// lengths alone, the triangles are well shaped in space but as short along the axis of a cylinder as around it, a grid
/// of thousands of points. Everything outside the triangulation stays in (u, v): the refinement judges triangles on the
/// surface as before, and flips sides by the shape of the triangles on the surface ([`SurfaceDelaunay`]), where one
/// scale per direction does not fit a surface whose lengths vary (a torus).
///
/// Invariant: both scales are positive and finite. Established by [`Metric::of`].
#[derive(Clone, Copy, Debug)]
struct Metric {
    scale: Vec2,
}

impl Metric {
    /// The metric plane of `surface` over `region` (e.g. the box of a face in (u, v)) for `quality`.
    ///
    /// # Preconditions
    /// As for [`SurfaceEval::parameter_scales`]; `region` has an extent in both directions.
    fn of(surface: &Surface, region: Box2, quality: MeshQuality) -> Metric {
        let ParameterScales { lengths, curvatures } = surface.parameter_scales(region);
        let size = ((region.max.x - region.min.x) * lengths.x).max((region.max.y - region.min.y) * lengths.y);
        let step = |curvature: f64| {
            if curvature > 0.0 {
                sqrt(8.0 * quality.chord() / curvature)
                    .min(quality.angle() / curvature)
                    .min(size)
            } else {
                size
            }
        };
        let scale = Vec2::new(lengths.x / step(curvatures.x), lengths.y / step(curvatures.y));
        assert!(
            scale.x.is_finite() && scale.y.is_finite() && scale.x > 0.0 && scale.y > 0.0,
            "a region with an extent has finite scales, got {scale:?} over {region:?}"
        );
        Metric { scale }
    }

    /// The point of the metric plane at (u, v).
    fn to_plane(self, uv: Vec2) -> Vec2 {
        Vec2::new(uv.x * self.scale.x, uv.y * self.scale.y)
    }

    /// The (u, v) of a point of the metric plane.
    fn to_uv(self, q: Vec2) -> Vec2 {
        Vec2::new(q.x / self.scale.x, q.y / self.scale.y)
    }

    /// The polygon in the metric plane.
    fn polygon(self, polygon: &Polygon) -> Polygon {
        Polygon {
            points: polygon.points.iter().map(|&uv| self.to_plane(uv)).collect(),
            splittable: polygon.splittable.clone(),
        }
    }
}

/// The triangulation of `polygons` (in (u, v)) in the metric plane, and the (u, v) of its vertices: those of the
/// polygons as given, not taken back from the plane, so that the points on the boundary are exactly those of the
/// lanes.
///
/// # Errors
/// As for [`Triangulation::new`].
fn triangulate(polygons: &[Polygon], metric: Metric) -> Result<(Triangulation, Vec<Vec2>), TriangulationError> {
    let scaled: Vec<Polygon> = polygons.iter().map(|p| metric.polygon(p)).collect();
    let tri = Triangulation::new(&scaled)?;
    let mut uvs = vec![Vec2::ZERO; tri.points().len()];
    for (polygon, vertices) in polygons.iter().zip(tri.input_vertices()) {
        for (&uv, &v) in polygon.points.iter().zip(vertices) {
            uvs[v as usize] = uv;
        }
    }
    Ok((tri, uvs))
}

/// What the refinement evaluates: the point and the normal at (u, v). Implemented by a face (the normal out of the
/// material) and by a bare surface (its own normal); generic, so the inner loop of the refinement makes no dynamic
/// call.
trait Meshed {
    fn point(&self, uv: Vec2) -> Vec3;
    fn normal(&self, uv: Vec2) -> Vec3;
    /// True if counterclockwise in (u, v) is clockwise seen from the side the normal points to.
    fn is_mirrored(&self) -> bool;
    /// True if (u, v) lies on a pole of the surface within the linear resolution ([`Surface::is_pole`]).
    fn is_pole(&self, uv: Vec2) -> bool;
}

impl Meshed for FaceRef<'_> {
    fn point(&self, uv: Vec2) -> Vec3 {
        OrientedFaceRef::point(*self, uv)
    }

    fn normal(&self, uv: Vec2) -> Vec3 {
        OrientedFaceRef::normal(*self, uv)
    }

    fn is_mirrored(&self) -> bool {
        OrientedFaceRef::is_uv_mirrored(self)
    }

    fn is_pole(&self, uv: Vec2) -> bool {
        FaceRef::surface(*self).is_pole(uv, LINEAR_RESOLUTION)
    }
}

impl Meshed for Surface {
    fn point(&self, uv: Vec2) -> Vec3 {
        self.eval(uv.x, uv.y)
    }

    fn normal(&self, uv: Vec2) -> Vec3 {
        SurfaceEval::normal(self, uv.x, uv.y)
    }

    fn is_mirrored(&self) -> bool {
        false
    }

    fn is_pole(&self, uv: Vec2) -> bool {
        Surface::is_pole(self, uv, LINEAR_RESOLUTION)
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
    let metric = Metric::of(surface, uv, quality);
    let (mut tri, mut uvs) = triangulate(&[rectangle], metric).expect("a rectangle does not cross itself");
    let mut points: Vec<Vec3> = uvs.iter().map(|&p| Meshed::point(surface, p)).collect();
    let mut normals: Vec<Vec3> = uvs.iter().map(|&p| Meshed::normal(surface, p)).collect();
    // A patch is drawn as far as it is refined.
    refine(surface, quality, metric, &mut tri, &mut uvs, &mut points, &mut normals);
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

/// The parameters at which the faces of `edge` sample it (step 1): chords deviating at most `chord`, tangents at most
/// `angle` apart, ascending from t0 to t1, without the samples next to a vertex that lie on another edge there.
///
/// # Cost
/// O(samples) evaluations, plus the projections of [`without_corner_samples`].
pub(crate) fn edge_samples(edge: EdgeRef<'_>, chord: f64, angle: f64) -> Vec<f64> {
    let mut ts = edge.curve().sample(edge.t0(), edge.t1(), chord, Some(angle));
    without_corner_samples(edge, &mut ts);
    ts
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
    /// The side from this point to the next one lies on no lane but along a pole: the loop passes the pole from the
    /// end of one lane to the start of the next at another value of the coordinate that contracts there. The
    /// refinement may split it, as it splits the sides the polygon of a strip adds.
    pole_side: bool,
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

impl Chain {
    /// Whether this chain, winding along the direction `d` of a strip, bounds the face from below across the strip
    /// (see [`bounds_from_below`]).
    fn bounds_from_below(&self, d: usize) -> bool {
        bounds_from_below(d, self.winding)
    }

    /// Moves every point by `by`.
    fn shift(&mut self, by: Vec2) {
        for q in &mut self.points {
            q.uv = q.uv + by;
        }
    }
}

/// A face in the parameter plane of its surface: its lanes sampled (step 1), the chains of its loops closed into
/// polygons (step 2) and their triangulation (step 3) before the refinement. The mesh refines it; the mass properties
/// integrate over its triangles and correct its sides on lanes to the curves of the lanes.
///
/// Invariants: every lane of the face has its parameters in `lanes`, in the order in which the face lies left in
/// (u, v); `places` gives per chain and chain index the polygon and the position of the point in `tri`; `tri` lies in
/// the plane of `metric`, and `uvs` holds the (u, v) of each of its vertices; the samples of `request` on the seam are
/// samples of their lanes. Established by [`PlaneRegion::new`], [`PlaneRegion::own`] and [`PlaneRegion::shared`].
pub(crate) struct PlaneRegion<'w> {
    face: FaceRef<'w>,
    lanes: Vec<LanePoints<'w>>,
    chains: Vec<Chain>,
    places: Vec<Vec<(usize, usize)>>,
    metric: Metric,
    tri: Triangulation,
    uvs: Vec<Vec2>,
    request: BoundaryRequest,
}

/// What the boundary of a face asks of the samples of its edges, decided from the face alone: the chord at which
/// its edges are sampled so that the polygons of its loops do not cross, and on a strip the line where its mesh
/// closes, with the sample of every winding loop on that line. Every face of an edge samples it with the finest chord
/// its faces ask for and with all their samples on seams, so that the meshes meet at the edge.
///
/// Invariant: `on_seam` has one entry per winding loop of the face, in the order of its loops: a lane of that loop
/// and the parameter on the curve of its edge where the loop crosses the seam; empty without `seam`, which is
/// (direction, coordinate, period) as in [`seam_position`]. Established by [`PlaneRegion::own`].
#[derive(Clone, Debug, PartialEq)]
pub(crate) struct BoundaryRequest {
    chord: f64,
    seam: Option<SeamLine>,
    on_seam: Vec<(LaneId, f64)>,
}

impl BoundaryRequest {
    /// The chord at which the face samples its edges.
    pub(crate) fn chord(&self) -> f64 {
        self.chord
    }

    /// The parameters on the curve of `edge` where the seam of the face crosses it, in the order of its loops.
    pub(crate) fn seam_samples(&self, world: &World, edge: EdgeId) -> impl Iterator<Item = f64> {
        self.on_seam
            .iter()
            .filter(move |(lane, _)| world.lane(*lane).edge().id() == edge)
            .map(|&(_, t)| t)
    }
}

/// The line where the mesh of a strip closes in the parameter plane: the direction d (0 for u, 1 for v), the
/// coordinate a along it and the period p, the line being where the coordinate d is a modulo p.
type SeamLine = (usize, f64, f64);

/// Where the samples of the lanes of a [`PlaneRegion`] come from.
#[derive(Clone, Copy)]
enum Sampling<'a> {
    /// The face alone: every edge sampled at this chord, the seam decided from these samples.
    Own(f64),
    /// The samples every edge shares with the other faces at it, and the seam the face asked for.
    Shared(&'a PersistentMap<EdgeId, Arc<[f64]>>, &'a BoundaryRequest),
}

/// A side of the triangulation of a [`PlaneRegion`] that lies on a lane: the chord from `uv.0` to `uv.1`, whose
/// curve in the parameter plane runs from the parameter `t.0` to `t.1` of the lane, shifted by `shift` (whole periods,
/// so that it meets the chord at `uv.0` up to the rounding by which the curves of two lanes meet at a vertex). The
/// face lies left of the chord in that direction.
#[derive(Clone, Copy, Debug)]
pub(crate) struct LaneSide<'w> {
    pub(crate) lane: LaneRef<'w>,
    pub(crate) t: (f64, f64),
    pub(crate) uv: (Vec2, Vec2),
    pub(crate) shift: Vec2,
}

impl<'w> PlaneRegion<'w> {
    /// The region of `face` alone, its lanes sampled to `quality`; where the polygons of two loops cross because the
    /// loops lie closer than the chord, the boundary is sampled finer until they do not. Its [`BoundaryRequest`] is
    /// what the face asks of the samples of its edges; the mass properties integrate over this region, the meshes
    /// over the one from the samples the faces of each edge share ([`PlaneRegion::shared`]).
    ///
    /// # Preconditions
    /// On a surface periodic in both directions the loops wind in at most one of them; a face without a bounding
    /// loop lies on a surface bounded in its non-periodic directions. Loops that still cross when sampled at half the
    /// minimum size raise [`BugKind::Inconsistent`] with the face.
    ///
    /// # Cost
    /// O(boundary points · log boundary points) for the triangulation, repeated for every halving of the chord.
    pub(crate) fn new(face: FaceRef<'w>, quality: MeshQuality) -> PlaneRegion<'w> {
        PlaneRegion::own(face, quality, quality.chord())
    }

    /// The region of `face` alone as for [`PlaneRegion::new`], its lanes sampled with chords of at most `chord`
    /// (at most the chord of `quality`), halved until the polygons of its loops do not cross.
    ///
    /// # Preconditions
    /// As for [`PlaneRegion::new`]; `chord` is positive.
    ///
    /// # Cost
    /// As for [`PlaneRegion::new`].
    pub(crate) fn own(face: FaceRef<'w>, quality: MeshQuality, chord: f64) -> PlaneRegion<'w> {
        let mut chord = chord;
        loop {
            match PlaneRegion::attempt(face, quality, Sampling::Own(chord)) {
                Ok(region) => return region,
                Err(TriangulationError::Crossing) => {
                    // The polylines of two loops cross because the loops lie closer than the chord: sample the
                    // boundary finer.
                    if chord <= FINEST_BOUNDARY_CHORD {
                        invalid_face(face, format!("its loops cross at a chord of {chord}"));
                    }
                    chord /= 2.0;
                }
            }
        }
    }

    /// The region of `face` from the samples its edges share with the other faces at them (`samples`, per edge
    /// ascending from t0 to t1) and the seam the face asked for in `request`, so that its mesh meets the meshes of
    /// those faces at every edge.
    ///
    /// # Preconditions
    /// As for [`PlaneRegion::new`]; `samples` holds every edge of the face, with the samples of `request` on its
    /// seam among them; `request` is the one of a region of `face` alone in this world.
    ///
    /// # Errors
    /// [`TriangulationError::Crossing`] if the polygons of the loops cross with these samples, because the samples
    /// of the neighbours brought a polyline across another one where two loops lie closer than the chord.
    ///
    /// # Cost
    /// As for one triangulation of [`PlaneRegion::new`].
    pub(crate) fn shared(
        face: FaceRef<'w>,
        quality: MeshQuality,
        samples: &PersistentMap<EdgeId, Arc<[f64]>>,
        request: &BoundaryRequest,
    ) -> Result<PlaneRegion<'w>, TriangulationError> {
        PlaneRegion::attempt(face, quality, Sampling::Shared(samples, request))
    }

    /// What the face asks of the samples of its edges, as decided for this region.
    pub(crate) fn request(&self) -> &BoundaryRequest {
        &self.request
    }

    /// True if every lane of the region has exactly the samples `samples` holds for its edge, so that
    /// [`PlaneRegion::shared`] with them would build this region again.
    ///
    /// # Cost
    /// O(boundary points), no allocation.
    pub(crate) fn uses(&self, samples: &PersistentMap<EdgeId, Arc<[f64]>>) -> bool {
        self.lanes.iter().all(|lp| {
            let Some(shared) = samples.get(&lp.lane.edge().id()) else {
                return false;
            };
            let (s, t) = lp.lane.uv_range();
            if s > t {
                lp.ts.iter().rev().eq(shared.iter())
            } else {
                lp.ts[..] == shared[..]
            }
        })
    }

    /// One region with the boundary sampled as `sampling` says.
    fn attempt(
        face: FaceRef<'w>,
        quality: MeshQuality,
        sampling: Sampling<'_>,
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
                let mut ts = match sampling {
                    Sampling::Own(chord) => edge_samples(lane.edge(), chord, quality.angle()),
                    Sampling::Shared(samples, _) => samples
                        .get(&lane.edge().id())
                        .expect("every edge of the face has shared samples")
                        .to_vec(),
                };
                let (s, t) = lane.uv_range();
                if s > t {
                    ts.reverse();
                }
                indices.push(lanes.len());
                lanes.push(LanePoints { lane, ts });
            }
            loops.push(indices);
        }
        // The windings of the loops along the chains as run here (with the face on the left), and the periodic
        // direction of the strip.
        let windings: Vec<(i32, i32)> = face.loops().map(|lp| lp.uv_winding()).collect();
        let strip = windings
            .iter()
            .find(|w| **w != (0, 0))
            .map(|w| if w.0 != 0 { 0 } else { 1 });
        if let Some(d) = strip
            && windings.iter().any(|w| (if d == 0 { w.1 } else { w.0 }) != 0)
        {
            invalid_face(face, "its loops wind in both directions".to_string());
        }
        let winding_loops = || {
            loops
                .iter()
                .zip(&windings)
                .filter(|(_, w)| **w != (0, 0))
                .map(|(l, _)| l)
        };
        // Per winding loop its sample on the seam, as the lane (an index into `lanes`) and the index of the
        // parameter in its samples.
        let (seam, on_seam): (Option<SeamLine>, Vec<(usize, usize)>) = match sampling {
            Sampling::Own(_) => {
                // The seam goes where it crosses every winding loop once and no closed loop (they lie in any copy
                // of the periodic parameter plane), and runs along no lane.
                let polylines: Vec<(Vec<Vec2>, bool)> = loops
                    .iter()
                    .zip(&windings)
                    .map(|(l, w)| {
                        let points = l
                            .iter()
                            .flat_map(|&i| {
                                let lane = &lanes[i];
                                lane.ts.iter().map(move |&t| lane.lane.pcurve().eval(t))
                            })
                            .collect();
                        (points, *w != (0, 0))
                    })
                    .collect();
                let seam = strip.map(|d| {
                    let first = winding_loops().next().expect("a winding loop")[0];
                    let uv = lanes[first].lane.pcurve().eval(lanes[first].ts[0]);
                    let p = period(periods, d);
                    (d, seam_position(uv.component(d), &polylines, d, p), p)
                });
                let on_seam = match seam {
                    Some((d, a, p)) => {
                        let indices: Vec<Vec<usize>> = winding_loops().cloned().collect();
                        indices
                            .iter()
                            .map(|l| put_point_on_seam(&mut lanes, l, d, a, p))
                            .collect()
                    }
                    None => Vec::new(),
                };
                (seam, on_seam)
            }
            Sampling::Shared(_, request) => {
                assert_eq!(
                    request.seam.map(|s| s.0),
                    strip,
                    "the request of {:?} belongs to its loops",
                    face.id()
                );
                let on_seam = winding_loops()
                    .zip(&request.on_seam)
                    .map(|(l, &(lane, t))| {
                        let i = *l
                            .iter()
                            .find(|&&i| lanes[i].lane.id() == lane)
                            .expect("the sample on the seam lies on a lane of its loop");
                        let j = lanes[i]
                            .ts
                            .iter()
                            .position(|&s| s == t)
                            .expect("the shared samples hold the samples on the seams");
                        (i, j)
                    })
                    .collect();
                (request.seam, on_seam)
            }
        };
        let request = match sampling {
            Sampling::Own(chord) => BoundaryRequest {
                chord,
                seam,
                on_seam: on_seam
                    .iter()
                    .map(|&(i, j)| (lanes[i].lane.id(), lanes[i].ts[j]))
                    .collect(),
            },
            Sampling::Shared(_, request) => request.clone(),
        };
        let mut chains: Vec<Chain> = loops
            .iter()
            .zip(&windings)
            .map(|(l, w)| chain(&lanes, l, strip.map_or(0, |d| if d == 0 { w.0 } else { w.1 })))
            .collect();
        one_point_per_vertex(&mut chains, &lanes, periods);
        if let Some((d, a, p)) = seam {
            let winding_chains = chains.iter_mut().filter(|c| c.winding != 0);
            for (c, &sample) in winding_chains.zip(&on_seam) {
                rotate_to_seam(c, sample, d, a, p);
            }
        }
        let layout = face.uv_layout();
        let outer = face.outer_loop();
        place_chains(&mut chains, &layout.shifts, outer, periods, seam);
        let (polygons, places) = polygons(face, &chains, outer, seam);
        let metric = Metric::of(surface, layout.range, quality);
        let (tri, uvs) = triangulate(&polygons, metric)?;
        Ok(PlaneRegion {
            face,
            lanes,
            chains,
            places,
            metric,
            tri,
            uvs,
            request,
        })
    }

    /// The triangles in the parameter plane, each as its three corners in (u, v), counterclockwise.
    pub(crate) fn triangles(&self) -> impl Iterator<Item = [Vec2; 3]> + '_ {
        self.tri
            .triangles()
            .map(|t| self.tri.corners(t).map(|v| self.uvs[v as usize]))
    }

    /// The number of triangles.
    pub(crate) fn triangle_count(&self) -> usize {
        self.tri.triangles().count()
    }

    /// The sides of the triangulation on lanes, one per pair of neighbouring sampled points of every lane.
    pub(crate) fn lane_sides(&self) -> Vec<LaneSide<'w>> {
        let (pu, pv) = self.face.surface().periods();
        let whole = |d: f64, p: Option<f64>| p.map_or(0.0, |p| periods_between(0.0, d, p) * p);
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
                    // At a vertex the chord begins at the point every lane there shares, which lies off this curve
                    // by the rounding at the vertex; the curve moves by whole periods only.
                    let off = uv.0 - lp.lane.pcurve().eval(t.0);
                    sides.push(LaneSide {
                        lane: lp.lane,
                        t,
                        uv,
                        shift: Vec2::new(whole(off.x, pu), whole(off.y, pv)),
                    });
                }
            }
        }
        sides
    }

    /// The (u, v) of the point `index` of chain `chain` in the triangulation, shifted by periods as its polygon is.
    fn uv_of(&self, chain: usize, index: usize) -> Vec2 {
        self.uvs[vertex_of(&self.tri, &self.places, chain, index) as usize]
    }

    /// Steps 3 (refinement) and 4: the mesh of the face. The refinement works on a copy of the triangulation, so
    /// that regions decided together can be meshed in parallel from a shared list.
    ///
    /// # Cost
    /// O(points · log points); the copy of the triangulation is O(boundary points).
    pub(crate) fn mesh(&self, quality: MeshQuality) -> FaceMesh {
        let PlaneRegion {
            face,
            lanes,
            chains,
            places,
            metric,
            tri,
            uvs,
            ..
        } = self;
        let (face, metric) = (*face, *metric);
        let (mut tri, mut uvs) = (tri.clone(), uvs.clone());
        let mirrored = face.is_uv_mirrored();
        let mut points: Vec<Vec3> = uvs.iter().map(|&uv| face.point(uv)).collect();
        let mut normals: Vec<Vec3> = uvs.iter().map(|&uv| face.normal(uv)).collect();
        let complete = refine(&face, quality, metric, &mut tri, &mut uvs, &mut points, &mut normals);
        let vertex_of = |chain: usize, index: usize| vertex_of(&tri, places, chain, index);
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
            complete,
        }
    }
}

/// Raises [`BugKind::Inconsistent`] for a face whose loops do not bound a region in the parameter plane of its
/// surface, although a valid face has one (see the preconditions of [`PlaneRegion::new`]): the face is named as the
/// object, `detail` says why.
#[cold]
#[track_caller]
fn invalid_face(face: FaceRef<'_>, detail: String) -> ! {
    Bug::raise(
        BugKind::Inconsistent,
        Module::Analysis,
        vec![face.name().clone()],
        format!("the face {:?} bounds no region: {detail}", face.id()),
    )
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

/// How often the polyline `points` of a loop crosses the lines where the coordinate `d` is a + k · p; empty if it
/// touches one of them at a point without crossing or runs along one. The polyline ends where it began, a whole
/// number of periods on for a winding loop; it is read as a cycle, its first point continuing its last. A point within
/// the parameter resolution of a line lies on it; it crosses there if its neighbours lie on both sides.
fn crossings(points: &[Vec2], d: usize, a: f64, p: f64) -> Option<usize> {
    // The coordinates in periods from the line a, snapped onto a line within the parameter resolution, and without
    // repeated points (the shared ends of lanes).
    let snapped = |x: f64| {
        let k = periods_between(a, x, p);
        if same_parameter(x, a + k * p) { k } else { (x - a) / p }
    };
    let mut ts: Vec<f64> = Vec::with_capacity(points.len());
    for q in points {
        let t = snapped(q.component(d));
        if ts.last() != Some(&t) {
            ts.push(t);
        }
    }
    let n = ts.len() - 1;
    let shift = (ts[n] - ts[0]).round();
    let on = |t: f64| t == t.round();
    let mut count = 0;
    for i in 0..n {
        let (t0, t1) = (ts[i], ts[i + 1]);
        let (lo, hi) = (t0.min(t1), t0.max(t1));
        // The lines strictly inside the segment.
        let first = if on(lo) { lo + 1.0 } else { lo.ceil() };
        let last = if on(hi) { hi - 1.0 } else { hi.floor() };
        if last >= first {
            count += (last - first) as usize + 1;
        }
        // The point at its start, if it lies on a line: its neighbours on both sides, the one before it read across
        // the end of the cycle.
        if on(t0) {
            let before = if i == 0 { ts[n - 1] - shift } else { ts[i - 1] };
            if (before - t0) * (t1 - t0) >= 0.0 {
                return None;
            }
            count += 1;
        }
    }
    Some(count)
}

/// Where the seam of a strip goes, the line where the coordinate `d` is a (modulo the period `p`): one that crosses
/// every winding polyline among `polylines` exactly once, no closed one, and runs along none. `preferred` if it does;
/// otherwise the middle of the widest gap between the coordinates of the points that does, the first on equal gaps.
///
/// # Preconditions
/// Such a line exists, as for every face whose loops do not run back and forth across the whole period.
fn seam_position(preferred: f64, polylines: &[(Vec<Vec2>, bool)], d: usize, p: f64) -> f64 {
    let valid = |a: f64| {
        polylines
            .iter()
            .all(|(points, winding)| crossings(points, d, a, p) == Some(usize::from(*winding)))
    };
    if valid(preferred) {
        return preferred;
    }
    let mut xs: Vec<f64> = polylines
        .iter()
        .flat_map(|(points, _)| points.iter().map(|q| representative_from(q.component(d), preferred, p)))
        .collect();
    xs.sort_by(f64::total_cmp);
    xs.dedup();
    let mut gaps: Vec<(f64, f64)> = (0..xs.len())
        .map(|i| {
            let next = xs.get(i + 1).copied().unwrap_or(xs[0] + p);
            (next - xs[i], (xs[i] + next) / 2.0)
        })
        .collect();
    gaps.sort_by(|x, y| y.0.total_cmp(&x.0));
    gaps.into_iter()
        .map(|(_, middle)| middle)
        .find(|&a| valid(a))
        .expect("a line across the strip crosses every winding loop once and no closed loop")
}

/// Moves the chains into the copy of the parameter plane the polygons use. First by the shifts of the layout of the
/// face ([`OrientedFaceRef::uv_layout`], one per loop and chain), where the topology fixes the copy: across a strip
/// above the chain that bounds the face from below, and the holes of a disc in the copy of its outer loop. Then where
/// it leaves the copy open: along a strip the closed chains go between its seams (the winding ones begin on the seam
/// already); without a strip and an outer loop (`outer`, the index of the loop the face lies inside), beyond the
/// line that cuts no loop.
fn place_chains(
    chains: &mut [Chain],
    shifts: &[Vec2],
    outer: Option<usize>,
    periods: (Option<f64>, Option<f64>),
    seam: Option<SeamLine>,
) {
    for (c, &by) in chains.iter_mut().zip(shifts) {
        if by != Vec2::ZERO {
            c.shift(by);
        }
    }
    let lowest = |c: &Chain, d: usize| c.points.iter().fold(f64::INFINITY, |m, q| m.min(q.uv.component(d)));
    for d in 0..2 {
        let Some(p) = (if d == 0 { periods.0 } else { periods.1 }) else {
            continue;
        };
        let reference = match seam {
            Some((sd, a, _)) if sd == d => a,
            Some(_) => continue,
            None => {
                if outer.is_some() {
                    continue;
                }
                let closed: Vec<&Chain> = chains.iter().filter(|c| c.winding == 0).collect();
                let Some(first) = closed.first() else {
                    continue;
                };
                let polylines: Vec<(Vec<Vec2>, bool)> = closed
                    .iter()
                    .map(|c| (c.points.iter().map(|q| q.uv).collect(), false))
                    .collect();
                seam_position(lowest(first, d), &polylines, d, p)
            }
        };
        for c in chains.iter_mut().filter(|c| c.winding == 0) {
            let k = periods_from(lowest(c, d), reference, p);
            c.shift(Vec2::ZERO.with_component(d, k * p));
        }
    }
}

/// Makes sure that a point of the winding loop lies on the seam a (modulo the period): if none does, the parameter
/// where its polyline crosses the seam is found on the curve of its lane and inserted there. Returns that sample, as
/// the lane (an index into `lanes`) and the index of the parameter in its samples, so that the chain begins there.
///
/// Decided here once, not again from the coordinates: the parameter found is on the seam within the resolution of the
/// parameter of the lane, which on a long curve (e.g. an intersection curve parametrized by its length) is coarser than
/// the resolution of the coordinate of the seam. A sample within that resolution of the parameter found is taken
/// instead, so that no two samples of a lane lie closer than the resolution.
fn put_point_on_seam(lanes: &mut [LanePoints<'_>], indices: &[usize], d: usize, a: f64, p: f64) -> (usize, usize) {
    let on_seam = |uv: Vec2| same_parameter(unroll(uv.component(d), a, p), a);
    for &i in indices {
        let lp = &lanes[i];
        if let Some(j) = lp.ts.iter().position(|&t| on_seam(lp.lane.pcurve().eval(t))) {
            return (i, j);
        }
    }
    for &i in indices {
        let lane = lanes[i].lane;
        let pcurve = lane.pcurve();
        let ts = &lanes[i].ts;
        for j in 0..ts.len() - 1 {
            let (ca, cb) = (pcurve.eval(ts[j]).component(d), pcurve.eval(ts[j + 1]).component(d));
            // The first line of the seam at or after the lower end of the chord, if it is not beyond the upper.
            let target = representative_from(a, ca.min(cb), p);
            if target > ca.max(cb) {
                continue;
            }
            let (lo, hi) = (ts[j].min(ts[j + 1]), ts[j].max(ts[j + 1]));
            let f = |t: f64| {
                let dv = pcurve.derivatives(t, 1);
                (dv.at(0).component(d) - target, dv.at(1).component(d))
            };
            let t = Roots::find_in(f, lo, hi, 0.0).expect("the curve of a lane is continuous across the seam");
            if same_parameter(t, ts[j]) {
                return (i, j);
            }
            if same_parameter(t, ts[j + 1]) {
                return (i, j + 1);
            }
            lanes[i].ts.insert(j + 1, t);
            return (i, j + 1);
        }
    }
    unreachable!("a winding loop crosses every line across the strip");
}

/// The chain of the loop: every lane contributes its points except the last, which is the first of the next lane;
/// the last lane contributes its last point as well. For a closed loop that point coincides with the first and is
/// dropped from the polygon later.
///
/// Where the loop passes a pole (the end of a lane and the start of the next lie apart in the parameter plane, on a
/// pole of the surface within the linear resolution), the lane keeps its last point, and the side from it to the
/// start of the next lane runs along the pole (see [`ChainPoint::pole_side`]). At the end of a closed loop that side
/// leads back to the first point, which is then repeated at the end for the polygon to drop.
fn chain(lanes: &[LanePoints<'_>], indices: &[usize], winding: i32) -> Chain {
    let first_uv = |lp: &LanePoints<'_>| lp.lane.pcurve().eval(lp.ts[0]);
    let last_uv = |lp: &LanePoints<'_>| lp.lane.pcurve().eval(*lp.ts.last().expect("a polyline has points"));
    let along_pole = |from: &LanePoints<'_>, to: &LanePoints<'_>| {
        let (end, start) = (last_uv(from), first_uv(to));
        !(same_parameter(end.x, start.x) && same_parameter(end.y, start.y))
            && from.lane.face().surface().is_pole(end, LINEAR_RESOLUTION)
    };
    let mut points = Vec::new();
    let mut starts = Vec::new();
    let mut own_ends = Vec::new();
    for (k, &i) in indices.iter().enumerate() {
        starts.push(points.len());
        let lp = &lanes[i];
        for &t in &lp.ts[..lp.ts.len() - 1] {
            points.push(ChainPoint {
                uv: lp.lane.pcurve().eval(t),
                pole_side: false,
            });
        }
        let own = k + 1 < indices.len() && along_pole(lp, &lanes[indices[k + 1]]);
        own_ends.push(own.then_some(points.len()));
        if own {
            points.push(ChainPoint {
                uv: last_uv(lp),
                pole_side: true,
            });
        }
    }
    let last = &lanes[indices[indices.len() - 1]];
    let closing = winding == 0 && along_pole(last, &lanes[indices[0]]);
    points.push(ChainPoint {
        uv: last_uv(last),
        pole_side: closing,
    });
    let final_index = points.len() - 1;
    if closing {
        points.push(points[0]);
    }
    let places = indices
        .iter()
        .enumerate()
        .map(|(k, &i)| {
            let n = lanes[i].ts.len();
            let end = match own_ends[k] {
                Some(own) => own,
                None if k + 1 < indices.len() => starts[k + 1],
                None => final_index,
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

/// Gives every lane that begins at a vertex in its chain the same point there: the start of the first such lane of the
/// face, moved by periods next to the start of the lane. A chain takes the point of a vertex from the lane that
/// begins there (in the direction of the chain, which on a face mirrored in the parameter plane runs the loop
/// backwards), and the curves of two lanes meet at their vertex only up to rounding; where a vertex begins one lane
/// of the face, that is the only point the polygons have there. A vertex at which two lanes begin (the root of a slit,
/// whose loop runs out along it and back, or two loops touching at a vertex) would otherwise get two corners a
/// rounding apart, and the sides at them would cross or pass through a corner, which no valid face does. The last
/// point of a chain, where it closes, keeps its place: a closed polygon drops it, and in a winding chain it is the
/// first a period on.
///
/// # Cost
/// O(lanes · log vertices); one map of the vertices.
fn one_point_per_vertex(chains: &mut [Chain], lanes: &[LanePoints<'_>], periods: (Option<f64>, Option<f64>)) {
    let shift = |from: f64, to: f64, p: Option<f64>| p.map_or(0.0, |p| periods_between(from, to, p) * p);
    let mut first: BTreeMap<VertexId, Vec2> = BTreeMap::new();
    for chain in chains.iter_mut() {
        for (i, params) in &chain.places {
            // The chain runs the lane from its first sample, the start of its edge if they ascend.
            let lp = &lanes[*i];
            let edge = lp.lane.edge();
            let at_first = if lp.ts[0] <= lp.ts[lp.ts.len() - 1] {
                edge.start()
            } else {
                edge.end()
            };
            let Some(vertex) = at_first else {
                continue;
            };
            let point = &mut chain.points[params[0][0]];
            let here = point.uv;
            let uv = *first.entry(vertex.id()).or_insert(here);
            point.uv = uv + Vec2::new(shift(uv.x, here.x, periods.0), shift(uv.y, here.y, periods.1));
        }
    }
}

/// Rotates a winding chain so that it begins at its point on the seam, the sample `on_seam` of [`put_point_on_seam`],
/// and shifts it by periods so that it begins at a. The point on the seam then occurs twice, at the start and at the
/// end.
///
/// # Preconditions
/// `on_seam` is a sample of a lane of the chain.
fn rotate_to_seam(c: &mut Chain, on_seam: (usize, usize), d: usize, a: f64, p: f64) {
    let m = c.points.len() - 1;
    let (lane, sample) = on_seam;
    let index = c
        .places
        .iter()
        .find(|(i, _)| *i == lane)
        .map(|(_, params)| params[sample][0])
        .expect("the sample on the seam belongs to a lane of the chain");
    // The last point of a winding chain is its first one a period on.
    let r = if index == m { 0 } else { index };
    let shift = f64::from(c.winding) * p;
    if r != 0 {
        let mut rotated: Vec<ChainPoint> = c.points[r..=m].to_vec();
        for q in &c.points[1..=r] {
            rotated.push(ChainPoint {
                uv: q.uv.with_component(d, q.uv.component(d) + shift),
                ..*q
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

/// The polygons of the face and, per chain and chain index, the polygon and the position of the point. `outer` is the
/// index of the loop the face lies inside ([`OrientedFaceRef::outer_loop`]); without one the face reaches over
/// the domain around its holes.
fn polygons(
    face: FaceRef<'_>,
    chains: &[Chain],
    outer: Option<usize>,
    seam: Option<SeamLine>,
) -> (Vec<Polygon>, Vec<Vec<(usize, usize)>>) {
    let mut polygons: Vec<Polygon> = Vec::new();
    let mut places: Vec<Vec<(usize, usize)>> = chains.iter().map(|c| vec![(0, 0); c.points.len()]).collect();
    let mut holes = pm_numerics::Box2::empty();
    for (k, c) in chains.iter().enumerate().filter(|(_, c)| c.winding == 0) {
        let n = c.points.len() - 1;
        let pts: Vec<Vec2> = c.points[..n].iter().map(|q| q.uv).collect();
        if outer != Some(k) {
            holes = holes.union(&pm_numerics::Box2::from_points(pts.iter().copied()));
        }
        let polygon = polygons.len();
        for (i, place) in places[k].iter_mut().enumerate() {
            *place = (polygon, if i == n { 0 } else { i });
        }
        polygons.push(Polygon {
            splittable: c.points[..n].iter().map(|q| q.pole_side).collect(),
            points: pts,
        });
    }
    let surface = face.surface();
    let domain = surface.domain(pm_numerics::Box2::unbounded()).range;
    if let Some((d, _, p)) = seam {
        let o = 1 - d;
        let (lo, hi) = (domain.min.component(o), domain.max.component(o));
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
            if chains[k].bounds_from_below(d) {
                if pending.is_some() {
                    invalid_face(face, "its strips nest".to_string());
                }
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
                    if !lo.is_finite() {
                        invalid_face(face, "it is unbounded below in its strip".to_string());
                    }
                    let a = seam.map_or(0.0, |s| s.1);
                    let sign = if d == 0 { 1.0 } else { -1.0 };
                    vec![
                        Vec2::ZERO.with_component(o, lo).with_component(d, a),
                        Vec2::ZERO.with_component(o, lo).with_component(d, a + sign * p),
                    ]
                }
            };
            let virtual_low = lower.is_none();
            let low_poles: Vec<bool> = match lower {
                Some(k) => chains[k].points.iter().map(|q| q.pole_side).collect(),
                None => vec![false; low_points.len()],
            };
            for (i, &q) in low_points.iter().enumerate() {
                pts.push(q);
                splittable.push(virtual_low || i + 1 == low_points.len() || low_poles[i]);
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
                        splittable.push(i + 1 == n || q.pole_side);
                    }
                }
                None => {
                    if !hi.is_finite() {
                        invalid_face(face, "it is unbounded above in its strip".to_string());
                    }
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
    } else if outer.is_none() {
        let (pu, pv) = surface.periods();
        let range = |lo: f64, hi: f64, p: Option<f64>, hole_lo: f64, hole_hi: f64| match p {
            Some(p) if hole_lo <= hole_hi => {
                let c = (hole_lo + hole_hi) / 2.0;
                (c - p / 2.0, c + p / 2.0)
            }
            Some(p) => (0.0, p),
            None => {
                if !(lo.is_finite() && hi.is_finite()) {
                    invalid_face(face, "it has no bounding loop on an unbounded surface".to_string());
                }
                (lo, hi)
            }
        };
        let (u0, u1) = range(domain.min.x, domain.max.x, pu, holes.min.x, holes.max.x);
        let (v0, v1) = range(domain.min.y, domain.max.y, pv, holes.min.y, holes.max.y);
        let pieces = |p: Option<f64>| if p.is_some() { PERIOD_PIECES } else { 1 };
        let (nu, nv) = (pieces(pu), pieces(pv));
        let mut points = Vec::with_capacity(2 * (nu + nv));
        for (from, to, n) in [
            (Vec2::new(u0, v0), Vec2::new(u1, v0), nu),
            (Vec2::new(u1, v0), Vec2::new(u1, v1), nv),
            (Vec2::new(u1, v1), Vec2::new(u0, v1), nu),
            (Vec2::new(u0, v1), Vec2::new(u0, v0), nv),
        ] {
            points.extend((0..n).map(|k| from + (to - from) * (k as f64 / n as f64)));
        }
        polygons.push(Polygon {
            splittable: vec![true; points.len()],
            points,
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

/// The Delaunay rule on the surface for the refinement ([`FlipRule`]): the side from q to r between the triangles
/// (v, q, r) and (q, s, r) is flipped where s lies inside the ball whose great circle passes through v, q and r (the
/// ball around their circumcentre in space, [`Vec3::circumcentre`]), and only where both new triangles face the way of
/// the surface (their normal agrees with the sum of the normals of the surface at their corners).
///
/// The ball is the circle of the plane carried into space: in a plane the test is that of the plane, and on a sphere
/// the ball cuts it along the circle through the three points and holds the smaller of the two caps, so that the
/// flips build its convex hull. The triangles are judged where the mesh lies, not in the metric plane, whose one scale
/// per direction fits the surface only where its lengths are largest: on the inside of a torus a step in u is shorter
/// than on the outside by (R − r) / (R + r), and triangles Delaunay in the plane are fans of slivers there. The plane
/// only keeps a flip from folding the triangles in (u, v); a flip can still fold them in space, which the facing rules
/// out.
///
/// The ball judges only two triangles that stand for the surface: both face its way, neither has a corner on a pole,
/// and the surface is flat across them within the angle of the quality (the normals at the ends of each of their sides
/// lie within it), as across every triangle of the finished mesh. Otherwise the plane decides, by its Delaunay
/// criterion, which lets the refinement end: across a larger quad, early in the refinement, where a triangle spans a
/// good part of a torus, the flips by the ball kept it from ending (a whole torus at a fine chord filled the limit of
/// points at two spots); a triangle folded over in space (near a pole, where a side split at its middle in (u, v) runs
/// round the pole) has no circle on the surface, nor have three corners on a line in space, and the plane flips such
/// triangles away. So it does where a corner lies on a pole: the surface shrinks a whole line of (u, v) to that point,
/// a triangle well shaped in space reaches far along that line, and the chords between its corners fold over.
///
/// Decision (the documentation leaves the criterion of the refinement open): Delaunay in space by the ball. On a
/// surface curved more in one direction than in the other it may choose of the two diagonals of four points the one
/// that lies deeper below the surface, a valley across a convex surface; the refinement still splits every side that
/// misses the chord, so the mesh keeps its quality. Rejected: the sum of the angles opposite the side in space, which
/// on a sphere tells the two diagonals of four points near a circle apart no better than the plane does; Delaunay in
/// the plane of the first fundamental form at the middle of the four points, the same in the limit; Delaunay in the
/// metric of the step at that point (an anisotropic mesh), whose step along a line of curvature 0 (the top of a
/// torus) is the whole face, so that the triangles there grew into long streaks around the axis; and refusing a flip
/// whose new side lies deeper at its middle than the old one, which on a sphere keeps the valley where the
/// diagonal of the hull is the longer one, and made the triangles worse wherever it applied.
///
/// Deviation: the flips of the refinement follow the surface, the construction stays Delaunay in the plane. The
/// construction decides by the exact predicates and needs them to terminate; the flips around an inserted point end
/// whatever the rule says ([`FlipRule`]), and the plane still decides whether a flip is possible.
///
/// # Cost
/// Per flip asked for: five angles, one circumcentre, two distances and four cross products, no evaluation of the
/// surface, no allocation.
struct SurfaceDelaunay<'a> {
    /// As [`Meshed::is_mirrored`] of the face.
    mirrored: bool,
    /// The angle of the quality.
    angle: f64,
    /// The points in space, the normals and whether they lie on a pole, of the vertices so far.
    points: &'a [Vec3],
    normals: &'a [Vec3],
    poles: &'a [bool],
    /// The same of the vertex being inserted, the one after them.
    new: (Vec3, Vec3, bool),
}

impl FlipRule for SurfaceDelaunay<'_> {
    fn flips(&mut self, vertices: [u32; 4], plane: [Vec2; 4]) -> bool {
        let at = |v: u32| {
            let i = v as usize;
            if i < self.points.len() {
                (self.points[i], self.normals[i], self.poles[i])
            } else {
                self.new
            }
        };
        let [v, q, r, s] = vertices.map(at);
        let faces = |a: (Vec3, Vec3, bool), b: (Vec3, Vec3, bool), c: (Vec3, Vec3, bool)| {
            facing([(a.0, a.1), (b.0, b.1), (c.0, c.1)], self.mirrored) > 0.0
        };
        let flat = [(v, q), (q, r), (r, v), (q, s), (s, r)]
            .iter()
            .all(|(a, b)| a.1.angle(b.1) <= self.angle);
        let pole = [v, q, r, s].iter().any(|x| x.2);
        let delaunay = match Vec3::circumcentre(v.0, q.0, r.0) {
            Some(centre) if !pole && flat && faces(v, q, r) && faces(q, s, r) => s.0.dist(centre) < v.0.dist(centre),
            _ => PlaneDelaunay.flips(vertices, plane),
        };
        delaunay && faces(v, q, s) && faces(v, s, r)
    }
}

/// How a triangle counterclockwise in the plane, its corners given with the normals of the surface there, faces the
/// way of the surface in space: positive if its normal agrees with the sum of theirs, negative if it faces against
/// the surface, zero without area. `mirrored` as [`Meshed::is_mirrored`].
fn facing(corners: [(Vec3, Vec3); 3], mirrored: bool) -> f64 {
    let [(a, na), (b, nb), (c, nc)] = corners;
    let along = (b - a).cross(c - a).dot(na + nb + nc);
    if mirrored { -along } else { along }
}

/// Refines the triangulation until every triangle meets the quality (or the mesh has [`MESH_MAX_POINTS`] points),
/// keeping (u, v), points and normals of the new vertices. False if it stopped at the limit with a triangle still too
/// coarse; true otherwise, also where a triangle too coarse has no point to split it at (sides shorter than the
/// parameter resolution).
fn refine<S: Meshed>(
    face: &S,
    quality: MeshQuality,
    metric: Metric,
    tri: &mut Triangulation,
    uvs: &mut Vec<Vec2>,
    points: &mut Vec<Vec3>,
    normals: &mut Vec<Vec3>,
) -> bool {
    // Whether each vertex lies on a pole, for the rule of the flips.
    let mut poles: Vec<bool> = uvs.iter().map(|&uv| face.is_pole(uv)).collect();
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
        if !tri.contains(t) || tri.version(t) != version || !is_coarse(face, quality, tri, uvs, points, normals, t) {
            continue;
        }
        if points.len() >= MESH_MAX_POINTS {
            return false;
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
        // The splittable side that misses the quality most, the first of equal ones.
        let errors = [0, 1, 2].map(|i| {
            if can_split[i] {
                side_error(face, quality, uvs, points, normals, c, i)
            } else {
                0.0
            }
        });
        let worst = (1..3).fold(0, |w, i| if errors[i] > errors[w] { i } else { w });
        // The new point in the metric plane: on the side that misses the quality, otherwise at the centre of the
        // circle of the triangle in space (by its barycentric weights) where that lies inside it, otherwise on its
        // longest side that may be split, the one opposite its obtuse angle.
        let plane = c.map(|v| tri.point(v));
        let mids = [0, 1, 2].map(|i| {
            let (a, b) = Triangulation::side_ends([0, 1, 2], i);
            (plane[a as usize] + plane[b as usize]) * 0.5
        });
        let w = Vec3::circumcentre_weights(points[c[0] as usize], points[c[1] as usize], points[c[2] as usize]);
        let centre = w
            .iter()
            .all(|&x| x > 0.0)
            .then(|| (plane[0] * w[0] + plane[1] * w[1] + plane[2] * w[2]) * (1.0 / (w[0] + w[1] + w[2])));
        let longest_side = order.iter().copied().find(|&i| can_split[i]);
        let inserted = {
            let rule = |p: Vec2| {
                let uv = metric.to_uv(p);
                SurfaceDelaunay {
                    mirrored: face.is_mirrored(),
                    angle: quality.angle(),
                    points,
                    normals,
                    poles: &poles,
                    new: (face.point(uv), face.normal(uv), face.is_pole(uv)),
                }
            };
            let split = |tri: &mut Triangulation, i: usize| {
                let mut r = rule(mids[i]);
                (tri.split_side(t, i, &mut r), r.new)
            };
            if errors[worst] > 1.0 {
                Some(split(tri, worst))
            } else {
                centre
                    .and_then(|p| {
                        let mut r = rule(p);
                        tri.insert_in(t, p, &mut r).map(|v| (v, r.new))
                    })
                    .or_else(|| longest_side.map(|i| split(tri, i)))
            }
        };
        let Some((v, (point, normal, pole))) = inserted else {
            continue;
        };
        let uv = metric.to_uv(tri.point(v));
        assert_eq!(v as usize, uvs.len(), "the triangulation numbers its vertices in order");
        uvs.push(uv);
        points.push(point);
        normals.push(normal);
        poles.push(pole);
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
    true
}

/// True if the triangle does not meet the quality: its image deviates from the surface by more than the chord at its
/// centre or at the middle of a side that may be split, or the normals at its corners and its centre differ by more
/// than the angle (between corners only across sides that may be split; a lane is already sampled to the quality).
///
/// The angle counts only for a triangle or a side at least as long in space as the chord. Where the normal jumps, at
/// the apex of a cone (whose normal there depends on the direction from which it is approached), no triangle at the
/// apex meets the angle however small it is, and the refinement would split towards the apex without end; a smaller
/// triangle deviates from the surface by less than the chord anyway, so that a mesh of the quality needs no more.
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
    let longest = (0..3)
        .map(|i| points[c[i]].dist(points[c[(i + 1) % 3]]))
        .fold(0.0, f64::max);
    if longest >= quality.chord() && c.iter().any(|&k| normals[k].angle(n_centre) > quality.angle()) {
        return true;
    }
    (0..3).any(|i| tri.side(t, i) != Side::Fixed && side_error(face, quality, uvs, points, normals, corners, i) > 1.0)
}

/// How far the side `i` of the triangle with `corners` misses the quality, as a multiple of it: the larger of the
/// deviation of the middle of its chord from the surface over the chord, and of the angle between the normals at its
/// ends over the angle, the angle only for a side at least as long in space as the chord (see [`is_coarse`]). Above 1
/// the side is too coarse.
fn side_error<S: Meshed>(
    face: &S,
    quality: MeshQuality,
    uvs: &[Vec2],
    points: &[Vec3],
    normals: &[Vec3],
    corners: [u32; 3],
    i: usize,
) -> f64 {
    let (x, y) = Triangulation::side_ends(corners, i);
    let (x, y) = (x as usize, y as usize);
    let mid = face.point((uvs[x] + uvs[y]) * 0.5);
    let deviation = mid.dist((points[x] + points[y]) * 0.5) / quality.chord();
    if points[x].dist(points[y]) < quality.chord() {
        return deviation;
    }
    deviation.max(normals[x].angle(normals[y]) / quality.angle())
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

#[cfg(test)]
mod tests {
    use std::f64::consts::TAU;

    use pm_geometry::{Frame, Plane, Sphere};

    use super::*;

    /// Whether the rule of the refinement for `quality` flips the side from `uvs[1]` to `uvs[2]` on `surface`, between
    /// the triangle of the first three points, counterclockwise in (u, v), and the last point beyond that side; and
    /// whether the rule of the metric plane does.
    fn flips(surface: &Surface, uvs: [Vec2; 4], quality: MeshQuality) -> (bool, bool) {
        let region = uvs.iter().fold(Box2::empty(), |b, &uv| b.union(&Box2::new(uv, uv)));
        let metric = Metric::of(surface, region, quality);
        let points = uvs.map(|uv| Meshed::point(surface, uv));
        let normals = uvs.map(|uv| Meshed::normal(surface, uv));
        let mut rule = SurfaceDelaunay {
            mirrored: false,
            angle: quality.angle(),
            points: &points,
            normals: &normals,
            poles: &[false; 4],
            new: (points[3], normals[3], false),
        };
        let plane = uvs.map(|uv| metric.to_plane(uv));
        (
            rule.flips([0, 1, 2, 3], plane),
            PlaneDelaunay.flips([0, 1, 2, 3], plane),
        )
    }

    /// The quads of the tests of the rule: the triangle (0, 0), (2, −1), (2, 1) and a fourth point beyond its side at
    /// u = 2, inside its circle (centre (1.25, 0), radius 1.25) or outside it, none on it, all scaled by `scale`
    /// (per direction) about `at`.
    fn quads(at: Vec2, scale: Vec2) -> Vec<[Vec2; 4]> {
        let mut quads = vec![];
        for x in [0.1, 0.3, 0.7, 2.0] {
            for y in [-0.4, 0.2] {
                quads.push(
                    [(0.0, 0.0), (2.0, -1.0), (2.0, 1.0), (2.0 + x, y)]
                        .map(|(u, v)| at + Vec2::new(u * scale.x, v * scale.y)),
                );
            }
        }
        quads
    }

    #[test]
    fn in_a_plane_the_rule_of_the_refinement_is_delaunay_in_the_plane() {
        let plane = Surface::Plane(Plane::new(
            Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel"),
        ));
        let mut flipped = 0;
        for uvs in quads(Vec2::new(3.0, -2.0), Vec2::new(1.0, 1.0)) {
            let (surface, expected) = flips(&plane, uvs, MeshQuality::new(0.05, 0.2));
            assert_eq!(surface, expected, "{uvs:?}");
            flipped += usize::from(expected);
        }
        assert!(
            flipped > 0 && flipped < quads(Vec2::ZERO, Vec2::new(1.0, 1.0)).len(),
            "both cases occur"
        );
    }

    #[test]
    fn on_a_sphere_the_rule_of_the_refinement_builds_the_convex_hull() {
        // Far from the equator, where a step in u is shorter than one in v by the cosine of the latitude (0.45 at
        // 1.1) and the metric plane (one scale per direction over the region) does not fit the surface; stretched
        // along u, so that the quads are not much thinner in space than in the plane.
        let sphere = Surface::Sphere(Sphere::new(
            Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel"),
            50.0,
        ));
        let (mut flipped, mut planar) = (0, 0);
        let quads = quads(Vec2::new(0.3, 1.1), Vec2::new(0.25, 0.1));
        // The normals turn by 0.27 along the side from the first corner to the second: an angle of 0.5 lets the
        // surface decide, one of 0.2 the plane.
        let (coarse, fine) = (MeshQuality::new(0.05, 0.5), MeshQuality::new(0.05, 0.2));
        for &uvs in &quads {
            // The side from q to r lies on the hull where s lies below the plane of v, q and r.
            let [v, q, r, s] = uvs.map(|uv| Meshed::point(&sphere, uv));
            let hull = (s - v).dot((q - v).cross(r - v)) > 0.0;
            let (surface, plane) = flips(&sphere, uvs, coarse);
            assert_eq!(surface, hull, "{uvs:?}");
            flipped += usize::from(hull);
            planar += usize::from(plane != hull);
            let (surface, plane) = flips(&sphere, uvs, fine);
            assert_eq!(surface, plane, "{uvs:?}");
        }
        assert!(flipped > 0 && flipped < quads.len(), "both cases occur");
        assert!(planar > 0, "the plane decides some quad otherwise");
    }

    /// A winding loop along u from 1 to 1 + 2π with a notch between u = 2 and u = 3 that runs back: up at u = 3, to
    /// the left to u = 2 and down again.
    fn notched() -> Vec<Vec2> {
        [
            (1.0, 0.0),
            (3.0, 0.0),
            (3.0, 4.0),
            (2.0, 5.0),
            (2.5, 0.0),
            (1.0 + TAU, 0.0),
        ]
        .map(|(u, v)| Vec2::new(u, v))
        .to_vec()
    }

    #[test]
    fn a_line_crosses_a_winding_loop_once_beside_its_notch_and_thrice_through_it() {
        let loop_ = notched();
        assert_eq!(crossings(&loop_, 0, 5.0, TAU), Some(1));
        assert_eq!(crossings(&loop_, 0, 2.7, TAU), Some(3));
        // Along the lane at u = 3, and through the corner at u = 2 where the loop turns back: neither is a seam.
        assert_eq!(crossings(&loop_, 0, 3.0, TAU), None);
        assert_eq!(crossings(&loop_, 0, 2.0, TAU), None);
        // At the start, where the loop crosses the line.
        assert_eq!(crossings(&loop_, 0, 1.0, TAU), Some(1));
    }

    #[test]
    fn the_seam_moves_out_of_a_notch_and_a_hole() {
        let hole: Vec<Vec2> = [(4.0, 1.0), (4.5, 1.0), (4.5, 2.0), (4.0, 2.0), (4.0, 1.0)]
            .map(|(u, v)| Vec2::new(u, v))
            .to_vec();
        let polylines = [(notched(), true), (hole, false)];
        assert_eq!(
            seam_position(1.0, &polylines, 0, TAU),
            1.0,
            "the preferred line is a seam"
        );
        let a = seam_position(2.7, &polylines, 0, TAU);
        assert!(
            polylines
                .iter()
                .all(|(p, w)| crossings(p, 0, a, TAU) == Some(usize::from(*w))),
            "{a}"
        );
        assert!(!(2.0..=3.0).contains(&a) && !(4.0..=4.5).contains(&a));
    }
}
