//! The tessellation of one face, in the parameter plane of its surface:
//!
//! 1. The edges of the lanes are sampled into polylines (deviation of the chords at most `chord`, tangents of
//!    neighbouring points at most `angle` apart); vertices are always points, and samples next to a vertex that lie in
//!    its ball or on another edge there are left out (the vertex is their point; two edges touch at a vertex). Where
//!    the polygons of two loops of a face cross because the loops lie closer than the chord, the face samples its
//!    boundary at half the chord, and so on until they do not; a strip gets a sample of every loop at every place
//!    where its seam crosses it (step 2). The face alone decides that ([`PlaneRegion::new`], the region of the mass
//!    properties); for a mesh the samples of every edge are decided once for all faces at it, with the finest chord
//!    they ask for and all their samples on seams ([`Boundaries`](crate::boundary::Boundaries)), and every face is
//!    built from those ([`PlaneRegion::shared`]), so that the meshes meet at the edge.
//! 2. The chain of each loop in the parameter plane, run so that the face lies left, gives a polygon. A loop that winds
//!    around a periodic surface (the circles of a cylinder mantle) is open in the plane; the meshes cut the strip open
//!    along a line u = a, the seam ([`seam_line`]): every loop it crosses (a winding loop an odd number of times, a
//!    closed one an even number) is cut at every crossing, its pieces are moved into the band between u = a and
//!    u = a + P, and the band is the polygons they form joined by sides on both lines, where the points occur twice
//!    ([`sew_runs`]); where no loop closes the strip, a side along the end of the surface does. A loop that passes a
//!    pole (the apex of a cone, the pole of a sphere) leaves one lane there at another value of the coordinate that
//!    contracts than it enters the next; the polygon follows it along the pole with a side the refinement may split. A
//!    face without a loop that bounds it (a sphere, a torus, a sphere with holes) gets the rectangle of the domain as
//!    its outer polygon, its sides along a period in quarters.
//! 3. The constrained Delaunay triangulation of the polygons in the conformal chart of the surface ([`chart_of`]), in
//!    which the Delaunay criterion and the angles are those of the surface, then refinement ([`refine`]): a triangle
//!    whose image deviates from the surface by more than `chord` (at its centre and at the middles of its splittable
//!    sides, measured to the surface) or whose normals differ by more than `angle` (those of the surface at its corners
//!    against the one at its centre, only if it is at least `chord` long in space, and that of its facet against it,
//!    only if it is at least `chord` wide) gets its side that misses the quality most split at its middle, or else a
//!    point at the centre of its circle in the chart, as a triangle too thin in the chart does (Delaunay refinement):
//!    where that centre would crowd a side of a polygon, the side is split instead if it may be (a seam, a pole,
//!    together with its copy on the other side of the seam), and a lane is left as it is. The longest side in space
//!    goes first, on equal length the triangle with the smaller number, so that the mesh is deterministic.
//! 4. Every point gets the point and the normal of the face at its (u, v), every lane its polyline with the tangent
//!    and the curvature of the curve, in the direction of travel of the lane.
//!
//! Steps 3 and 4 also mesh a rectangle of a surface without a face ([`mesh_patch`]), for drawing a surface in the
//! trace: the same refinement with the normal of the surface instead of that of a face. Steps 1 and 2 and the
//! triangulation of step 3 also serve the mass properties ([`PlaneRegion`]).

use std::cmp::{Ordering, Reverse};
use std::collections::{BTreeMap, BTreeSet, BinaryHeap};
use std::f64::consts::TAU;
use std::sync::Arc;

use pm_arena::PersistentMap;
use pm_errors::{Bug, BugKind};
use pm_geometric_algorithms::prelude::*;
use pm_geometric_algorithms::{Polygon, Side, Triangulation, TriangulationError, Walk};
use pm_geometry::{
    Chart, CurveEval, PCurve, PCurveEval, ParameterAxis, ParameterScales, Surface, SurfaceEval, periods_between,
    periods_from, representative_from,
};
use pm_numerics::{
    Box2, Comparison, LINEAR_RESOLUTION, MIN_FEATURE_FACTOR, Roots, SolveError, TARGET_DIVISOR, Vec2, Vec3, classify,
    compare_exact, equal_exact, larger_exact, largest_exact, part_bounds, same_parameter, smaller_exact,
    smallest_exact, sqrt, total_order_key,
};
use pm_oriented_geometry::prelude::*;
use pm_topology::{EdgeId, EdgeRef, FaceRef, LaneId, LaneRef, VertexId, VertexRef, World};
use pm_trace::Module;

use crate::mesh::{BoundaryMesh, FaceMesh, MeshEdge, MeshQuality, MeshVertex};
use pm_trace::map_slots;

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

/// Where along a side of the polygon of a lane its face is measured ([`with_lane_samples`]), as fractions of the side:
/// the middle, next to which the centre of a triangle on the side lies, and the quarters, which catch a surface that
/// bends away and back twice along the side (the middle alone would find it where it started). As the probes of the
/// deviation of a curve from its chords, and for the same reason.
const LANE_PROBES: [f64; 3] = [0.25, 0.5, 0.75];

/// The finest chord at which a face samples its boundary so that the polygons of its loops do not cross: half the
/// minimum size of a feature at the linear resolution. Two loops of a valid face lie at least the minimum size apart,
/// so their polylines, each within the chord of its curve, cannot cross below half of it; a face whose polygons still
/// cross there is not valid. Depends on [`MIN_FEATURE_FACTOR`] and [`LINEAR_RESOLUTION`].
pub const FINEST_BOUNDARY_CHORD: f64 = MIN_FEATURE_FACTOR * LINEAR_RESOLUTION / 2.0;

/// The chord at which a boundary is sampled again whose polygons crossed when it was sampled at `chord`, because two of
/// its loops lie closer than the chord: half of it. None at or below [`FINEST_BOUNDARY_CHORD`], where the loops of a
/// valid face do not cross, so that a crossing there is a bug of whoever made the face. The angle of the samples stays:
/// two loops closer than the chord come apart with the chord.
///
/// # Cost
/// O(1).
///
/// # Examples
/// ```
/// use pm_analysis::{FINEST_BOUNDARY_CHORD, finer_boundary_chord};
///
/// assert_eq!(finer_boundary_chord(0.1), Some(0.05));
/// assert_eq!(finer_boundary_chord(FINEST_BOUNDARY_CHORD), None);
/// ```
pub fn finer_boundary_chord(chord: f64) -> Option<f64> {
    let finest = compare_exact(
        chord,
        FINEST_BOUNDARY_CHORD,
        "a chord halved from the quality against the finest one, which is the bound of the halving: a chord at it is \
         not halved again",
    ) != Ordering::Greater;
    (!finest).then_some(chord / 2.0)
}

/// The plane the triangulation runs in: the conformal chart of the surface over `region` ([`Chart::conformal`]), in
/// which a circle on the surface is a circle, so that the Delaunay criterion of the plane is that of the surface and
/// a triangle well shaped in the chart is well shaped on the surface; stretched where the parameter lines are lines
/// of curvature, so that a triangle well shaped in the chart is as long in each direction as the curvature there
/// allows.
///
/// Towards a pole a conformal chart shrinks the surface without end (the Mercator chart of a sphere), and triangles of
/// one size in the chart become rings that shrink into the pole, a dense spot of points. The chart takes every
/// parameter line shorter across the region than 2π steps of the quality as that long: around a pole of a whole
/// turn about six triangles of the size of a step, as around a vertex of a mesh of equilateral triangles, and inside
/// that circle the chart no longer shrinks, so that the triangles fan into the pole. The step is that of the larger of
/// the two normal curvatures along the parameter lines at the middle of the region ([`step_for`]), away from a pole,
/// where the curvature of a cone grows without bound; where the surface has no normal there, the largest over the
/// region ([`SurfaceEval::parameter_scales`]).
///
/// Where the parameter lines over the region are lines of curvature ([`SurfaceEval::has_principal_parameter_lines`]:
/// a plane, a cylinder, a cone, a sphere, a torus, an extrusion straight out of its plane), the curvature of the u
/// lines bounds the normal curvature of every direction near u and that of the v lines every direction near v. Each
/// direction then gets the step of the largest curvature of its lines over the region, and the chart is stretched by
/// the ratio of the shorter step to its own: a circle of the chart is an ellipse on the surface, as long in each
/// direction as its step. On a cylinder the step along the axis is the size of the face, and the mesh a strip of
/// triangles from one rim to the other; on a torus with a thin tube the triangles are longer around the axis than
/// around the tube. The refinement still measures every triangle in space against the quality, so the stretch decides
/// the shape of the triangles, never whether they meet it. The construction and the refinement use the same chart.
///
/// # Preconditions
/// As for [`SurfaceEval::parameter_scales`]; `region` has an extent in both directions.
///
/// # Cost
/// As [`SurfaceEval::parameter_scales`], [`SurfaceEval::conformal_chart`] and
/// [`SurfaceEval::has_principal_parameter_lines`], and one evaluation of the second derivatives.
fn chart_of(surface: &Surface, region: Box2, quality: MeshQuality) -> Chart {
    let ParameterScales { lengths, curvatures } = surface.parameter_scales(region);
    let size = larger_exact(
        (region.max.x - region.min.x) * lengths.x,
        (region.max.y - region.min.y) * lengths.y,
        "lengths of the region along its two directions, the larger of which is its size; a tie changes nothing",
    );
    let middle = (region.min + region.max) * 0.5;
    let curvature = surface.derivatives(middle.x, middle.y, 2).fundamental_forms().map_or(
        larger_exact(
            curvatures.x,
            curvatures.y,
            "curvatures along the parameter lines, the larger of which bounds the step; a tie changes nothing",
        ),
        |f| {
            larger_exact(
                f.l.abs() / f.e,
                f.n.abs() / f.g,
                "curvatures along the parameter lines, the larger of which bounds the step; a tie changes nothing",
            )
        },
    );
    let step = step_for(curvature, quality, size);
    let shortest = TAU * step;
    assert!(
        shortest.is_finite()
            && compare_exact(shortest, 0.0, "a step as computed, checked as the precondition") == Ordering::Greater,
        "a region with an extent has a finite step, got {step} over {region:?}"
    );
    let chart = surface.conformal_chart(region, shortest);
    if !surface.has_principal_parameter_lines(region) {
        return chart;
    }
    let (along_u, along_v) = (
        step_for(curvatures.x, quality, size),
        step_for(curvatures.y, quality, size),
    );
    let shorter = smaller_exact(
        along_u,
        along_v,
        "steps of the two directions, the shorter of which keeps its length in the chart; a tie changes nothing",
    );
    chart.stretched(Vec2::new(shorter / along_u, shorter / along_v))
}

/// The step along a direction of normal curvature `curvature` over a region of `size` in space: the chord whose
/// sagitta h²·κ / 8 is the chord of `quality`, and whose ends' normals differ by at most its angle, h = min(√(8·chord /
/// κ), angle / κ), at most `size`; `size` for a curvature of zero.
///
/// # Preconditions
/// `curvature` is not negative; `size` is positive.
fn step_for(curvature: f64, quality: MeshQuality, size: f64) -> f64 {
    // A curvature of zero has no step of its own. Any positive one has, bounded by the size, which a curvature near
    // zero reaches: both branches give the same step there, so the comparison is exact.
    match compare_exact(
        curvature,
        0.0,
        "a curvature that is not negative, whose step tends to the size as it goes to zero",
    ) {
        Ordering::Greater => {
            let by_chord = sqrt(8.0 * quality.chord() / curvature);
            smaller_exact(
                smaller_exact(
                    by_chord,
                    quality.angle() / curvature,
                    "steps the quality allows, the shortest of which holds; a tie changes nothing",
                ),
                size,
                "steps the quality allows, the shortest of which holds; a tie changes nothing",
            )
        }
        Ordering::Less | Ordering::Equal => size,
    }
}

/// The triangulation of `polygons` (in (u, v)) in `chart`, and the (u, v) of its vertices: those of the polygons as
/// given, not taken back from the chart, so that the points on the boundary are exactly those of the lanes.
///
/// # Errors
/// As for [`Triangulation::new`].
fn triangulate(polygons: &[Polygon], chart: &Chart) -> Result<(Triangulation, Vec<Vec2>), TriangulationError> {
    let scaled: Vec<Polygon> = polygons
        .iter()
        .map(|p| Polygon {
            points: p.points.iter().map(|&uv| chart.to_plane(uv)).collect(),
            splittable: p.splittable.clone(),
        })
        .collect();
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
    /// The surface.
    fn surface(&self) -> &Surface;
    /// True if counterclockwise in (u, v) is clockwise seen from the side [`Meshed::normal`] points to.
    fn uv_mirrored(&self) -> bool;
}

impl Meshed for FaceRef<'_> {
    fn point(&self, uv: Vec2) -> Vec3 {
        OrientedFaceRef::point(*self, uv)
    }

    fn normal(&self, uv: Vec2) -> Vec3 {
        OrientedFaceRef::normal(*self, uv)
    }

    fn surface(&self) -> &Surface {
        FaceRef::surface(*self)
    }

    fn uv_mirrored(&self) -> bool {
        OrientedFaceRef::is_uv_mirrored(self)
    }
}

impl Meshed for Surface {
    fn point(&self, uv: Vec2) -> Vec3 {
        self.eval(uv.x, uv.y)
    }

    fn normal(&self, uv: Vec2) -> Vec3 {
        SurfaceEval::normal(self, uv.x, uv.y)
    }

    fn surface(&self) -> &Surface {
        self
    }

    fn uv_mirrored(&self) -> bool {
        // The normal of a surface is S_u × S_v: counterclockwise in (u, v) is counterclockwise seen from it.
        false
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
        uv.is_finite()
            && compare_exact(
                uv.area(),
                0.0,
                "the area of a rectangle as given, checked as the precondition"
            ) == Ordering::Greater,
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
    let chart = chart_of(surface, uv, quality);
    let (mut tri, mut uvs) = triangulate(&[rectangle], &chart).expect("a rectangle does not cross itself");
    let mut points: Vec<Vec3> = uvs.iter().map(|&p| Meshed::point(surface, p)).collect();
    let mut normals: Vec<Vec3> = uvs.iter().map(|&p| Meshed::normal(surface, p)).collect();
    // A patch is drawn as far as it is refined.
    refine(
        surface,
        quality,
        &chart,
        &[],
        &mut tri,
        &mut uvs,
        &mut points,
        &mut normals,
    );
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

/// What the samples of an edge make of the spans of its curve.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum SpanSamples {
    /// A point at every boundary of a span ([`GeometricAlgorithmsCurve::sample`]) and wherever a side of the polygon of
    /// a lane misses the quality on its face ([`with_lane_samples`]): for a mesh, whose refinement relies on boundaries
    /// no coarser than the spans and leaves every lane as it is.
    Every,
    /// Only the points the chord and the angle ask for ([`GeometricAlgorithmsCurve::sample_runs`]): for the region of
    /// the mass properties, which needs nothing but a polygon that does not cross itself.
    AsNeeded,
}

/// The parameters at which the faces of `edge` sample it (step 1): chords deviating at most `chord`, tangents at most
/// `angle` apart, at the boundaries of the spans as `spans` says (with [`SpanSamples::Every`] also where a side of a lane
/// misses the quality on its face, see [`with_lane_samples`]), ascending from t0 to t1, without the samples next
/// to a vertex that lie on another edge there.
///
/// # Cost
/// O(samples) evaluations, plus the projections of [`without_corner_samples`]; with [`SpanSamples::Every`] the
/// measures of [`with_lane_samples`].
pub(crate) fn edge_samples(edge: EdgeRef<'_>, chord: f64, angle: f64, spans: SpanSamples) -> Vec<f64> {
    let mut ts = match spans {
        SpanSamples::Every => {
            let ts = edge.curve().sample(edge.t0(), edge.t1(), chord, Some(angle));
            with_lane_samples(edge, chord, angle, &ts)
        }
        SpanSamples::AsNeeded => edge.curve().sample_runs(edge.t0(), edge.t1(), chord, Some(angle)),
    };
    without_corner_samples(edge, &mut ts);
    ts
}

/// The samples of edges for a mesh ([`edge_samples`] with [`SpanSamples::Every`]) at the angle of one quality, each
/// edge sampled once per chord: the regions of the faces alone and the samples the faces of an edge share ask for the
/// same edge at the same chord, two faces and the edge itself, three samplings of which the measures of
/// [`with_lane_samples`] made the larger part of the time of the boundaries. The samples are decided ahead for the
/// chords asked, in parallel over the edges, and read by the faces.
///
/// Invariant: every entry holds [`edge_samples`] of its edge at its chord and `angle` with [`SpanSamples::Every`].
/// Established by [`EdgeSamples::new`].
///
/// # Cost
/// The samples of each pair of an edge and a chord asked for, once; 8 bytes per sample and an entry per pair.
pub(crate) struct EdgeSamples {
    angle: f64,
    at: BTreeMap<(EdgeId, i64), Arc<[f64]>>,
}

impl EdgeSamples {
    /// The samples of every edge of `wanted` at its chord, each pair once, sampled in parallel slots.
    ///
    /// # Preconditions
    /// Every edge of `wanted` lives in `world`; `angle` is the angle of the quality of the mesh.
    ///
    /// # Cost
    /// [`edge_samples`] per distinct pair of `wanted`, spread over the threads.
    pub(crate) fn new(world: &World, wanted: &[(EdgeId, f64)], angle: f64) -> EdgeSamples {
        let mut pairs: Vec<(EdgeId, f64)> = Vec::with_capacity(wanted.len());
        let mut seen = BTreeSet::new();
        for &(e, chord) in wanted {
            if seen.insert((e, total_order_key(chord))) {
                pairs.push((e, chord));
            }
        }
        let sampled = map_slots(Module::Analysis, &pairs, |&(e, chord)| {
            Arc::<[f64]>::from(edge_samples(world.edge(e), chord, angle, SpanSamples::Every))
        });
        EdgeSamples {
            angle,
            at: pairs
                .iter()
                .zip(sampled)
                .map(|(&(e, chord), ts)| ((e, total_order_key(chord)), ts))
                .collect(),
        }
    }

    /// The samples of `edge` at `chord` for a mesh: those decided ahead if the pair was asked for, else sampled now.
    ///
    /// # Cost
    /// A lookup and a copy of the samples, or [`edge_samples`].
    pub(crate) fn of(&self, edge: EdgeRef<'_>, chord: f64) -> Vec<f64> {
        match self.at.get(&(edge.id(), total_order_key(chord))) {
            Some(ts) => ts.to_vec(),
            None => edge_samples(edge, chord, self.angle, SpanSamples::Every),
        }
    }
}

/// The samples `ts` of `edge` (ascending along its curve) with more points where a side of the polygon of a lane of
/// the edge does not meet the quality of the mesh on its face: such a piece gets a point at its middle in the
/// parameter, and so on until every piece is fine. The polygon of a lane joins its samples by straight sides in
/// (u, v); the refinement places its points in (u, v) and measures its triangles in space. A piece is fine if it is no
/// longer than the chord in space, or if for every lane of the edge, at each of [`LANE_PROBES`] along the side:
///
/// - the surface over the side in (u, v) lies within the chord of the chord of the piece in space, so that a corner
///   the refinement puts beside the side in (u, v) lies beside the edge in space as well;
/// - the point of the chord in space deviates from the surface by at most the chord, and the normal at its foot
///   ([`foot`] and [`normal_at_foot`], as the refinement measures the centre of a triangle and the middle of a side)
///   lies within the angle of the normals at both ends of the piece, as does the normal of the surface over the side
///   in (u, v). An end on a pole of the surface, where the normal depends on the direction from which it is
///   approached, does not count for the angle.
///
/// A piece whose middle is no other parameter than its ends stays as it is.
///
/// The refinement leaves a lane as it is, taking it as sampled to the quality; these samples let a side on a lane meet
/// the same measures the refinement applies to a triangle.
///
/// # Preconditions
/// `ts` ascends and has at least two samples; `chord` and `angle` are positive.
///
/// # Cost
/// Per piece that is longer than `chord` in space and per lane of the edge per probe a point and a normal of the
/// surface over the side and a measure of the chord ([`foot`], [`normal_at_foot`]), two normals at the ends and two
/// points of the curve. O(samples) allocation for the result and the stack of the halving.
fn with_lane_samples(edge: EdgeRef<'_>, chord: f64, angle: f64, ts: &[f64]) -> Vec<f64> {
    assert!(ts.len() >= 2, "an edge has samples at both ends, got {}", ts.len());
    if edge.lanes().next().is_none() {
        return ts.to_vec();
    }
    let quality = MeshQuality::new(chord, angle);
    let fine = |x: f64, y: f64| -> bool {
        let (px, py) = (edge.curve().eval(x), edge.curve().eval(y));
        if !beyond_chord(px.dist(py), quality) {
            return true;
        }
        edge.lanes().all(|lane| {
            let face = lane.face();
            let (a, b) = (lane.pcurve().eval(x), lane.pcurve().eval(y));
            let normal = |uv: Vec2| match face.surface().pole_axis(uv, LINEAR_RESOLUTION) {
                Some(_) => None,
                None => Some(Meshed::normal(&face, uv)),
            };
            let ends = [normal(a), normal(b)];
            let turns_within = |n: Vec3| ends.iter().flatten().all(|&end| !beyond_angle(n, end, quality));
            LANE_PROBES.iter().all(|&s| {
                let side = a + (b - a) * s;
                let over = Meshed::point(&face, side);
                if beyond_chord(over.dist_to_segment(px, py), quality) || !normal(side).is_none_or(turns_within) {
                    return false;
                }
                let p = px + (py - px) * s;
                let found = foot(&face, quality, p, side);
                !beyond_chord(found.deviation, quality) && turns_within(normal_at_foot(&face, quality, p, &found))
            })
        })
    };
    let mut out = Vec::with_capacity(ts.len());
    out.push(ts[0]);
    let mut pieces = Vec::new();
    for w in ts.windows(2) {
        pieces.push((w[0], w[1]));
        while let Some((x, y)) = pieces.pop() {
            let m = (x + y) * 0.5;
            if same_parameter(m, x) || same_parameter(m, y) || fine(x, y) {
                out.push(y);
            } else {
                // The later half goes below the earlier one, so that the pieces come out in ascending order.
                pieces.push((m, y));
                pieces.push((x, m));
            }
        }
    }
    out
}

/// Leaves out the inner samples of the edge next to a vertex that are no points of their own there:
///
/// - **At the vertex:** a sample at a place of the edge that is its vertex ([`EdgeRef::vertex_at`]: within the
///   tolerances of the edge and the vertex together) is the vertex, which the polygon has as one point. The curves of
///   the lanes at a vertex end anywhere in its ball, so a sample inside it (e.g. at a knot a hair from the end of an
///   edge read from a file) can lie across the next lane, and the polygon of the face would cross itself.
/// - **On another edge:** a sample that lies on another edge at that vertex with which the edge bounds a face, within
///   the sum of the tolerances of both edges ([`GeometricAlgorithmsCurve::leading_on`]): where two edges of a face
///   touch at a vertex, the face between them has no width there, and a sample a hair from the vertex (e.g. where the
///   sampling breaks a circle at a quadrant point) can lie across the other edge.
///
/// Decided per edge against its vertices and all edges there that bound a face with it, not per face against the
/// neighbouring lane, so that every face of the edge keeps the same samples and the meshes meet at it. `ts` ascends
/// along the curve.
///
/// # Cost
/// Per vertex an evaluation of the curve per sample up to the first one off it, and per other edge of a common face a
/// projection per sample up to the first one off it, usually one each.
fn without_corner_samples(edge: EdgeRef<'_>, ts: &mut Vec<f64>) {
    let n = ts.len();
    if n <= 2 {
        return;
    }
    let run = |vertex: Option<VertexRef<'_>>, inner: &[f64], backwards: bool| -> usize {
        let Some(vertex) = vertex else {
            return 0;
        };
        let at_vertex = |t: &&f64| edge.vertex_at(**t) == Some(vertex.id());
        let own = if backwards {
            inner.iter().rev().take_while(at_vertex).count()
        } else {
            inner.iter().take_while(at_vertex).count()
        };
        vertex
            .edges()
            .filter(|other| other.id() != edge.id() && other.faces().any(|f| edge.lane_in(f.id()).is_some()))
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
            .map_or(own, |touching| own.max(touching))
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
    /// Where the seam of the strip crosses this closed loop ([`cut_at_seam`]), the pieces between its crossings as the
    /// first and the last chain index of each, in order, each piece ending where the next begins one period away;
    /// empty for a chain the seam does not cross.
    pieces: Vec<(usize, usize)>,
}

impl Chain {
    /// Where `surface` ends across the strip of this winding chain, in the direction `o` across its seam, below the
    /// chain if `below`, else above it: the side of a band that no chain closes. ±∞ where the surface goes on.
    ///
    /// Asked of the domain over the window from the box of the chain open on that side only, in which the surface
    /// ends where its whole domain does (the domain is canonical): along the seam the window spans the chain, which
    /// the band spans as well, and the side away from the band stays closed. A blend surface whose seam runs around
    /// its cross section ends there at the end of its data on the side of the band.
    ///
    /// # Preconditions
    /// The chain has points on `surface`.
    fn surface_end_across(&self, surface: &Surface, o: usize, below: bool) -> f64 {
        let chain = Box2::from_points(self.points.iter().map(|q| q.uv));
        let window = if below {
            Box2::new(chain.min.with_component(o, f64::NEG_INFINITY), chain.max)
        } else {
            Box2::new(chain.min, chain.max.with_component(o, f64::INFINITY))
        };
        let range = surface.domain_around(window).range;
        if below { range.min } else { range.max }.component(o)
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
/// `chart`, and `uvs` holds the (u, v) of each of its vertices; `twins` are pairs of sides of `tri`, or of single
/// vertices where a loop touches the seam; the samples of `request`
/// on the seam are samples of their lanes. Established by [`PlaneRegion::new`], [`PlaneRegion::own`] and
/// [`PlaneRegion::shared`].
pub(crate) struct PlaneRegion<'w> {
    face: FaceRef<'w>,
    lanes: Vec<LanePoints<'w>>,
    chains: Vec<Chain>,
    places: Vec<Vec<(usize, usize)>>,
    chart: Chart,
    tri: Triangulation,
    uvs: Vec<Vec2>,
    twins: Twins,
    request: BoundaryRequest,
}

/// What the boundary of a face asks of the samples of its edges, decided from the face alone: the chord at which
/// its edges are sampled so that the polygons of its loops do not cross, and on a strip the line where its mesh
/// closes, with a sample of every loop at every place where it crosses that line. Every face of an edge samples it with
/// the finest chord its faces ask for and with all their samples on seams, so that the meshes meet at the edge.
///
/// Invariant: `crossings` has one entry per loop of the face, in the order of its loops: where the seam crosses the
/// loop ([`SeamCrossing`]), in the order of the loop, an odd number of places for a winding loop and an even number
/// for a closed one; empty without `seam`, which is (direction, coordinate, period) as in [`seam_line`], and for a
/// loop the seam does not cross. Established by [`PlaneRegion::own`].
#[derive(Clone, Debug, PartialEq)]
pub(crate) struct BoundaryRequest {
    chord: f64,
    seam: Option<SeamLine>,
    crossings: Vec<Vec<SeamCrossing>>,
}

/// Where the seam of its strip crosses a loop of a face, as the request of the face records it.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) enum SeamCrossing {
    /// At the parameter on the curve of the edge of the lane: a sample of the lane, which every face of the edge takes.
    Lane(LaneId, f64),
    /// On the side along a pole after the lane, from its end to the start of the next lane: at the pole, a point of no
    /// edge.
    Pole(LaneId),
}

/// The seam of a strip as a region decides it: the line, and per loop of the face the places where the seam crosses it
/// ([`Cut`]), in the order of the loop.
type SeamOfFace = (Option<SeamLine>, Vec<Vec<Cut>>);

/// A place where the seam crosses a loop, by the index into the lanes of the face ([`SeamCrossing`]).
#[derive(Clone, Copy, Debug, PartialEq)]
enum Cut {
    /// The sample of the lane at the parameter (the lane, the parameter, one of its samples).
    Sample(usize, f64),
    /// The side along a pole after the lane.
    Pole(usize),
}

impl BoundaryRequest {
    /// The chord at which the face samples its edges.
    pub(crate) fn chord(&self) -> f64 {
        self.chord
    }

    /// The parameters on the curve of `edge` where the seam of the face crosses it, in the order of its loops.
    pub(crate) fn seam_samples(&self, world: &World, edge: EdgeId) -> impl Iterator<Item = f64> {
        let on_edge = move |lane: LaneId| world.lane(lane).edge().id() == edge;
        self.crossings.iter().flatten().filter_map(move |c| match *c {
            SeamCrossing::Lane(lane, t) if on_edge(lane) => Some(t),
            SeamCrossing::Lane(..) | SeamCrossing::Pole(_) => None,
        })
    }
}

/// The line where the mesh of a strip closes in the parameter plane: the direction d (0 for u, 1 for v), the
/// coordinate a along it and the period p, the line being where the coordinate d is a modulo p.
type SeamLine = (usize, f64, f64);

/// The direction in d (+1 or −1) in which the lower boundary of a band of a strip with its seam across d runs, from the
/// seam at a to its copy one period on: counterclockwise around the band, along its bottom (+u) when d is u, the
/// direction v then lying above it, and along its left side (−v) when d is v. A band spans [a, a + p] in u, but
/// [a − p, a] in v.
fn lower_direction(d: usize) -> f64 {
    if d == 0 { 1.0 } else { -1.0 }
}

/// Where the samples of the lanes of a [`PlaneRegion`] come from.
#[derive(Clone, Copy)]
enum Sampling<'a> {
    /// The face alone: every edge sampled at this chord with these points at the spans, the seam decided from these
    /// samples; with [`SpanSamples::Every`] the samples from these, where they hold the edge at the chord.
    Own(f64, SpanSamples, Option<&'a EdgeSamples>),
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
    /// The region of `face` alone, its lanes sampled to `quality` with only the points the chord and the angle ask for
    /// ([`SpanSamples::AsNeeded`]); where the polygons of two loops cross because the loops lie closer than the chord,
    /// the boundary is sampled finer until they do not. Its [`BoundaryRequest`] is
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
        PlaneRegion::alone(face, quality, quality.chord(), SpanSamples::AsNeeded, None)
    }

    /// The region of `face` alone as for [`PlaneRegion::new`], its lanes sampled with chords of at most `chord`
    /// (at most the chord of `quality`) and a point at every boundary of a span ([`SpanSamples::Every`], as a mesh
    /// needs), halved until the polygons of its loops do not cross; the samples from `samples` where they hold an edge
    /// at the chord.
    ///
    /// # Preconditions
    /// As for [`PlaneRegion::new`]; `chord` is positive; `samples` are at the angle of `quality`.
    ///
    /// # Cost
    /// As for [`PlaneRegion::new`], less the sampling of the edges `samples` holds.
    pub(crate) fn own(face: FaceRef<'w>, quality: MeshQuality, chord: f64, samples: &EdgeSamples) -> PlaneRegion<'w> {
        PlaneRegion::alone(face, quality, chord, SpanSamples::Every, Some(samples))
    }

    /// [`PlaneRegion::own`] with the points at the spans of its edges as `spans` says, from `samples` if given.
    fn alone(
        face: FaceRef<'w>,
        quality: MeshQuality,
        chord: f64,
        spans: SpanSamples,
        samples: Option<&EdgeSamples>,
    ) -> PlaneRegion<'w> {
        let mut chord = chord;
        loop {
            match PlaneRegion::attempt(face, quality, Sampling::Own(chord, spans, samples)) {
                Ok(region) => return region,
                Err(TriangulationError::Crossing) => {
                    // The polylines of two loops cross because the loops lie closer than the chord: sample the
                    // boundary finer.
                    chord = finer_boundary_chord(chord)
                        .unwrap_or_else(|| invalid_face(face, format!("its loops cross at a chord of {chord}")));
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
            if is_descending(s, t) {
                lp.ts.len() == shared.len()
                    && lp.ts.iter().rev().zip(shared.iter()).all(|(&a, &b)| {
                        equal_exact(
                            &a,
                            &b,
                            "samples of one edge, copied from one list and not computed again",
                        )
                    })
            } else {
                equal_exact(
                    &lp.ts[..],
                    &shared[..],
                    "samples of one edge, copied from one list and not computed again",
                )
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
                    Sampling::Own(chord, SpanSamples::Every, Some(samples)) => samples.of(lane.edge(), chord),
                    Sampling::Own(chord, spans, _) => edge_samples(lane.edge(), chord, quality.angle(), spans),
                    Sampling::Shared(samples, _) => samples
                        .get(&lane.edge().id())
                        .expect("every edge of the face has shared samples")
                        .to_vec(),
                };
                let (s, t) = lane.uv_range();
                if is_descending(s, t) {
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
        // Per loop the places where the seam crosses it.
        let (seam, cuts): SeamOfFace = match sampling {
            Sampling::Own(..) => {
                let polylines: Vec<LoopLine> = loops
                    .iter()
                    .zip(&windings)
                    .map(|(l, &w)| {
                        let closing = closing_point(&lanes, l, turned(periods, w));
                        // Every loop may pass a pole from its last lane back to where it closes.
                        let next_start = |k: usize| match l.get(k + 1) {
                            Some(&next) => start_of(&lanes[next]),
                            None => closing,
                        };
                        LoopLine {
                            lanes: l
                                .iter()
                                .map(|&i| {
                                    let lane = &lanes[i];
                                    lane.ts.iter().map(|&t| lane.lane.pcurve().eval(t)).collect()
                                })
                                .collect(),
                            winding: w != (0, 0),
                            poles: (0..l.len()).map(|k| passes_pole(&lanes[l[k]], next_start(k))).collect(),
                            closing,
                        }
                    })
                    .collect();
                let seam = strip.map(|d| {
                    let first = winding_loops().next().expect("a winding loop")[0];
                    let uv = lanes[first].lane.pcurve().eval(lanes[first].ts[0]);
                    let p = period(periods, d);
                    let (a, _) = seam_line(uv.component(d), &polylines, d, p).expect(
                        "a line between the coordinates of the samples crosses every loop of a strip by parity",
                    );
                    (d, a, p)
                });
                let cuts = match seam {
                    Some((d, a, p)) => loops
                        .iter()
                        .zip(&polylines)
                        .map(|(l, line)| put_cuts_on_seam(&mut lanes, l, line, d, a, p))
                        .collect(),
                    None => vec![Vec::new(); loops.len()],
                };
                (seam, cuts)
            }
            Sampling::Shared(_, request) => {
                assert_eq!(
                    request.seam.map(|s| s.0),
                    strip,
                    "the request of {:?} belongs to its loops",
                    face.id()
                );
                let cuts = loops
                    .iter()
                    .zip(&request.crossings)
                    .map(|(l, crossings)| {
                        crossings
                            .iter()
                            .map(|crossing| {
                                let lane = match *crossing {
                                    SeamCrossing::Lane(lane, _) | SeamCrossing::Pole(lane) => lane,
                                };
                                let i = *l
                                    .iter()
                                    .find(|&&i| lanes[i].lane.id() == lane)
                                    .expect("a crossing of the seam lies on a lane of its loop or after it");
                                match *crossing {
                                    SeamCrossing::Lane(_, t) => Cut::Sample(i, t),
                                    SeamCrossing::Pole(_) => Cut::Pole(i),
                                }
                            })
                            .collect()
                    })
                    .collect();
                (request.seam, cuts)
            }
        };
        let request = match sampling {
            Sampling::Own(chord, ..) => BoundaryRequest {
                chord,
                seam,
                crossings: cuts
                    .iter()
                    .map(|cut| {
                        cut.iter()
                            .map(|&c| match c {
                                Cut::Sample(i, t) => SeamCrossing::Lane(lanes[i].lane.id(), t),
                                Cut::Pole(i) => SeamCrossing::Pole(lanes[i].lane.id()),
                            })
                            .collect()
                    })
                    .collect(),
            },
            Sampling::Shared(_, request) => request.clone(),
        };
        let mut chains: Vec<Chain> = loops
            .iter()
            .zip(&windings)
            .map(|(l, &w)| {
                chain(
                    &lanes,
                    l,
                    strip.map_or(0, |d| if d == 0 { w.0 } else { w.1 }),
                    turned(periods, w),
                )
            })
            .collect();
        one_point_per_vertex(&mut chains, &lanes, surface);
        let layout = face.uv_layout();
        let outer = face.outer_loop();
        place_chains(&mut chains, &layout.shifts, outer, periods, seam);
        if let Some((d, a, p)) = seam {
            for (c, cut) in chains.iter_mut().zip(&cuts).filter(|(_, cut)| !cut.is_empty()) {
                cut_at_seam(c, &lanes, cut, d, a, p);
            }
        }
        let (polygons, places, copies) = polygons(face, &chains, outer, seam)?;
        let chart = chart_of(surface, layout.range, quality);
        let (tri, uvs) = triangulate(&polygons, &chart)?;
        let vertex = |(polygon, position): (usize, usize)| tri.input_vertices()[polygon][position];
        let twins = copies
            .iter()
            .map(|&[(p, a, b), (q, c, d)]| [(vertex((p, a)), vertex((p, b))), (vertex((q, c)), vertex((q, d)))])
            .collect();
        Ok(PlaneRegion {
            face,
            lanes,
            chains,
            places,
            chart,
            tri,
            uvs,
            twins,
            request,
        })
    }

    /// The triangulation of the boundary as a mesh of its own ([`BoundaryMesh`]).
    pub(crate) fn boundary_mesh(&self) -> BoundaryMesh {
        let mirrored = self.face.is_uv_mirrored();
        BoundaryMesh {
            uvs: self.uvs.clone(),
            triangles: self
                .tri
                .triangles()
                .flat_map(|t| seen_from_outside(self.tri.corners(t), mirrored))
                .collect(),
        }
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
    /// that regions decided together can be meshed in parallel from a shared list. A face on a plane is not refined:
    /// every triangle of its boundary lies in it and has its normal, so that it meets every quality, and the
    /// refinement would only add points for the shape of the triangles.
    ///
    /// The mesh records what its points sample: per point of a lane the position of its parameter among the samples
    /// of the lanes ([`MeshEdge::samples`]), and the points that are further copies of a point of the face
    /// ([`FaceMesh::copies`]).
    ///
    /// # Cost
    /// O(points · log points); the copy of the triangulation is O(boundary points); on a plane O(boundary points).
    /// The copies O(points), the samples O(boundary points).
    pub(crate) fn mesh(&self, quality: MeshQuality) -> FaceMesh {
        let PlaneRegion {
            face,
            lanes,
            chains,
            places,
            chart,
            tri,
            uvs,
            twins,
            ..
        } = self;
        let face = *face;
        let (mut tri, mut uvs) = (tri.clone(), uvs.clone());
        let mirrored = face.is_uv_mirrored();
        let mut points: Vec<Vec3> = uvs.iter().map(|&uv| face.point(uv)).collect();
        let mut normals: Vec<Vec3> = uvs.iter().map(|&uv| face.normal(uv)).collect();
        let refined = match face.surface() {
            Surface::Plane(_) => Refined {
                complete: true,
                twin_points: Vec::new(),
                poles: uvs
                    .iter()
                    .map(|&uv| face.surface().pole_at(uv, LINEAR_RESOLUTION).map(|(index, _)| index))
                    .collect(),
            },
            _ => refine(
                &face,
                quality,
                chart,
                twins,
                &mut tri,
                &mut uvs,
                &mut points,
                &mut normals,
            ),
        };
        let copies = point_copies(uvs.len(), twins, &refined.twin_points, &refined.poles);
        let vertex_of = |chain: usize, index: usize| vertex_of(&tri, places, chain, index);
        let middles = side_middle_normals(&face, &tri, &uvs);
        let mut triangles = Vec::new();
        let mut side_normals = Vec::new();
        for (t, middle) in tri.triangles().zip(&middles) {
            let c = tri.corners(t);
            let corners = seen_from_outside(c, mirrored);
            for i in 0..3 {
                // The side from corners[i] to the next lies opposite the third corner.
                let third = corners[(i + 2) % 3];
                let opposite = c.iter().position(|&v| v == third).expect("a corner of the triangle");
                side_normals.push(middle[opposite]);
            }
            triangles.extend_from_slice(&corners);
        }
        let mut edges = Vec::with_capacity(lanes.len());
        let mut vertices = Vec::new();
        let mut seen = BTreeSet::new();
        for (k, chain) in chains.iter().enumerate() {
            for (lane_index, params) in &chain.places {
                let lp = &lanes[*lane_index];
                // The parameters of the lane are the samples of its edge, ascending along the curve, reversed where
                // the chain runs the curve backwards.
                let (s, t) = lp.lane.uv_range();
                let n = lp.ts.len();
                let sample = |j: usize| (if is_descending(s, t) { n - 1 - j } else { j }) as u32;
                let mut flat: Vec<(u32, f64, u32)> = Vec::new();
                for (j, list) in params.iter().enumerate() {
                    for &index in list {
                        flat.push((vertex_of(k, index), lp.ts[j], sample(j)));
                    }
                }
                let (start, _) = lp.lane.range();
                let reversed = compare_exact(
                    s,
                    start,
                    "the start of the range in the direction of travel, one of the ends of the range itself: equal \
                     exactly where the lane runs along its edge",
                ) != Ordering::Equal;
                if reversed {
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
            complete: refined.complete,
            copies,
        }
    }
}

/// The corners `corners` of a triangle, counterclockwise in the parameter plane, counterclockwise seen from outside a
/// face that is mirrored against its parameter plane where `mirrored`.
fn seen_from_outside([a, b, c]: [u32; 3], mirrored: bool) -> [u32; 3] {
    if mirrored { [a, c, b] } else { [a, b, c] }
}

/// The normal of `face` at the middle (in (u, v)) of every side of every triangle of `tri`, in the order of
/// [`Triangulation::triangles`] and per triangle in the order of its sides (side i opposite corner i): each inner side
/// once, its triangles sharing the normal, which is the same from both since the middle is.
///
/// # Cost
/// One normal per side, about one and a half per triangle instead of three; an index per triangle number.
fn side_middle_normals<S: Meshed>(face: &S, tri: &Triangulation, uvs: &[Vec2]) -> Vec<[Vec3; 3]> {
    let order: Vec<u32> = tri.triangles().collect();
    let mut position: Vec<Option<usize>> = vec![None; order.last().map_or(0, |&t| t as usize + 1)];
    let mut middles: Vec<[Vec3; 3]> = Vec::with_capacity(order.len());
    for (k, &t) in order.iter().enumerate() {
        let c = tri.corners(t);
        let normals = [0, 1, 2].map(|i| {
            let seen = tri
                .across(t, i)
                .and_then(|(n, j)| position[n as usize].map(|p| middles[p][j]));
            seen.unwrap_or_else(|| {
                let (x, y) = Triangulation::side_ends(c, i);
                face.normal((uvs[x as usize] + uvs[y as usize]) * 0.5)
            })
        });
        position[t as usize] = Some(k);
        middles.push(normals);
    }
    middles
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

/// True if the range (s, t) of a lane in its direction of travel runs against its edge: s > t. The ends of the range
/// of an edge, which are distinct, compare exactly.
fn is_descending(s: f64, t: f64) -> bool {
    compare_exact(
        s,
        t,
        "the ends of the range of an edge, distinct, in the order of travel",
    ) == Ordering::Greater
}

/// The period along `d`.
fn period(periods: (Option<f64>, Option<f64>), d: usize) -> f64 {
    let p = if d == 0 { periods.0 } else { periods.1 };
    p.expect("a loop winds only in a periodic direction")
}

/// How often the polyline `points` of a loop crosses the lines where the coordinate `d` is a + k · p; empty if it
/// touches one of them at a point without crossing, or runs along one unless `along` allows it (a run along a line
/// then counts as one point of it). The polyline ends where it began, a whole number of periods on for a winding loop;
/// it is read as a cycle, its first point continuing its last. A point within the parameter resolution of a line lies
/// on it; it crosses there if its neighbours lie on both sides.
fn crossings(points: &[Vec2], d: usize, a: f64, p: f64, along: bool) -> Option<usize> {
    // The coordinates in periods from the line a, snapped onto a line within the parameter resolution, and without
    // repeated points (the shared ends of lanes).
    let snapped = |x: f64| {
        let k = periods_between(a, x, p);
        if same_parameter(x, a + k * p) { k } else { (x - a) / p }
    };
    let mut ts: Vec<f64> = Vec::with_capacity(points.len());
    let mut previous: Option<Vec2> = None;
    for q in points {
        let t = snapped(q.component(d));
        let repeated = ts.last().is_some_and(|&last| {
            compare_exact(
                last,
                t,
                "coordinates of the polylines as built, which the triangulation takes exactly",
            ) == Ordering::Equal
        });
        if repeated {
            // Two points apart on one line, beyond the rounding of the ends of two lanes at a vertex: the polyline
            // runs along it (the step of a notch on the seam).
            let o = 1 - d;
            if !along && on_line(t) && previous.is_some_and(|p| !same_parameter(p.component(o), q.component(o))) {
                return None;
            }
        } else {
            ts.push(t);
        }
        previous = Some(*q);
    }
    let n = ts.len() - 1;
    let shift = (ts[n] - ts[0]).round();
    let mut count = 0;
    for i in 0..n {
        let (t0, t1) = (ts[i], ts[i + 1]);
        let (lo, hi) = (
            smaller_exact(
                t0,
                t1,
                "coordinates of the polylines as built, which the triangulation takes exactly",
            ),
            larger_exact(
                t0,
                t1,
                "coordinates of the polylines as built, which the triangulation takes exactly",
            ),
        );
        // The lines strictly inside the segment.
        let first = if on_line(lo) { lo + 1.0 } else { lo.ceil() };
        let last = if on_line(hi) { hi - 1.0 } else { hi.floor() };
        if compare_exact(
            last,
            first,
            "coordinates of the polylines as built, which the triangulation takes exactly",
        ) != Ordering::Less
        {
            count += (last - first) as usize + 1;
        }
        // The point at its start, if it lies on a line: its neighbours on both sides, the one before it read across
        // the end of the cycle. Neither lies on the line (a point snapped onto it is the same point and was left out),
        // so the product is not zero.
        if on_line(t0) {
            let before = if i == 0 { ts[n - 1] - shift } else { ts[i - 1] };
            if compare_exact(
                (before - t0) * (t1 - t0),
                0.0,
                "coordinates of the polylines as built, which the triangulation takes exactly",
            ) != Ordering::Less
            {
                return None;
            }
            count += 1;
        }
    }
    Some(count)
}

/// True if the coordinate `t`, in periods from a line of [`crossings`], lies on a line: a whole number, as a
/// coordinate snapped onto a line is.
fn on_line(t: f64) -> bool {
    compare_exact(
        t,
        t.round(),
        "coordinates of the polylines as built, which the triangulation takes exactly",
    ) == Ordering::Equal
}

/// The polyline of a loop in the parameter plane.
struct LoopLine {
    /// The polylines of its lanes in its order.
    lanes: Vec<Vec<Vec2>>,
    /// Whether it winds.
    winding: bool,
    /// Per lane whether the loop passes a pole from its end to the start of the next lane ([`passes_pole`]), where
    /// a side along the pole lies between their polylines; after the last lane the next start is `closing`.
    poles: Vec<bool>,
    /// Where the loop closes ([`closing_point`]): the start of its first lane, moved by its winding along the periods
    /// of the surface (not at all for a closed loop).
    closing: Vec2,
}

/// The seam of a strip, the line where the coordinate `d` is a (modulo the period `p`), and the number of places where
/// it crosses `polylines`: a line that crosses every winding polyline an odd number of times and every closed one an
/// even number of times, never in a gap between two lanes that is no side along a pole ([`crosses_gap`]); of those the
/// one with the fewest crossings in all, and on equal counts the first of `preferred`, the middles of the gaps between
/// the coordinates of the points (the widest first) and the coordinates themselves. A line that runs along a lane
/// ([`crossings`] with `along`) only where no other line serves. The search ends at a line that crosses every winding
/// polyline once and no closed one, the fewest there are.
///
/// Without a winding polyline (a face without a strip and an outer loop) the line that crosses no closed polyline is
/// the one with no crossing, if there is one.
///
/// # Returns
/// The coordinate a and the number of crossings; none where no line serves, which on a strip of a valid face does not
/// happen: a line between the coordinates of all points crosses every polyline at chords only, an odd number of times
/// where it winds once and an even number where it is closed.
///
/// # Cost
/// O(points) per line tried; O(points²) for a face where no line crosses every winding polyline once and no closed one.
fn seam_line(preferred: f64, polylines: &[LoopLine], d: usize, p: f64) -> Option<(f64, usize)> {
    let joined = joined_polylines(polylines);
    let fewest = polylines.iter().filter(|l| l.winding).count();
    let count = |a: f64, along: bool| -> Option<usize> {
        joined.iter().zip(polylines).try_fold(0, |total, (points, line)| {
            let n = crossings(points, d, a, p, along)?;
            (n % 2 == usize::from(line.winding) && !crosses_gap(line, d, a, p)).then_some(total + n)
        })
    };
    let (middles, xs) = seam_candidates(preferred, &joined, d, p);
    // After the middles of the gaps the lines through the points, along which a lane may run.
    let candidates: Vec<f64> = std::iter::once(preferred)
        .chain(middles)
        .chain(xs.iter().copied())
        .collect();
    [false, true].into_iter().find_map(|along| {
        let mut best: Option<(f64, usize)> = None;
        for &a in &candidates {
            if let Some(n) = count(a, along)
                && best.is_none_or(|(_, least)| n < least)
            {
                best = Some((a, n));
                if n == fewest {
                    break;
                }
            }
        }
        best
    })
}

/// The points of the polyline of every loop in one list per loop, and where the loop passes a pole after its last
/// lane, the point where it closes ([`LoopLine::closing`]): the side along the pole is the last side of the polyline,
/// which so ends where it began, a whole number of periods on for a winding loop.
fn joined_polylines(polylines: &[LoopLine]) -> Vec<Vec<Vec2>> {
    polylines
        .iter()
        .map(|l| {
            let closes_at_pole = l.poles.last().copied().unwrap_or(false);
            l.lanes
                .iter()
                .flatten()
                .copied()
                .chain(closes_at_pole.then_some(l.closing))
                .collect()
        })
        .collect()
}

/// Whether the line a (modulo the period p) passes strictly between the end of a lane of `line` and the start of the
/// next where they lie apart and the loop does not pass a pole there ([`LoopLine::poles`]): a gap that no lane and no
/// side along a pole covers, where the seam would cross the loop at no place of it. Within the parameter resolution of
/// an end the line lies at that end, on the lane.
fn crosses_gap(line: &LoopLine, d: usize, a: f64, p: f64) -> bool {
    let n = line.lanes.len();
    (0..n).any(|k| {
        let next = match (k + 1 < n, line.winding) {
            (true, _) => k + 1,
            (false, false) => 0,
            (false, true) => return false,
        };
        let from = line.lanes[k].last().expect("a polyline has points").component(d);
        let to = line.lanes[next][0].component(d);
        if line.poles[k] || same_parameter(from, to) {
            return false;
        }
        let (lo, hi) = (
            smaller_exact(
                from,
                to,
                "coordinates of the polylines as built, which the triangulation takes exactly",
            ),
            larger_exact(
                from,
                to,
                "coordinates of the polylines as built, which the triangulation takes exactly",
            ),
        );
        let first = representative_from(a, lo, p);
        !same_parameter(first, lo)
            && !same_parameter(first, hi)
            && compare_exact(
                first,
                hi,
                "coordinates of the polylines as built, which the triangulation takes exactly",
            ) == Ordering::Less
    })
}

/// The parameter between the samples `ta` and `tb` of a lane at which its pcurve reaches the coordinate `target` in the
/// component d, where the chord between them does.
fn seam_on_chord(pcurve: &PCurve, ta: f64, tb: f64, d: usize, target: f64) -> f64 {
    let (lo, hi) = (
        smaller_exact(ta, tb, "samples of one lane, ordered as given; a tie changes nothing"),
        larger_exact(ta, tb, "samples of one lane, ordered as given; a tie changes nothing"),
    );
    let f = |t: f64| {
        let dv = pcurve.derivatives(t, 1);
        (dv.at(0).component(d) - target, dv.at(1).component(d))
    };
    Roots::find_in(f, lo, hi, 0.0).expect("the curve of a lane is continuous across the seam")
}

/// The lines a seam may take: the middles of the gaps between the coordinates of the points, the widest first and the
/// first of equal gaps first, and the coordinates of the points themselves, ascending from `preferred`.
fn seam_candidates(preferred: f64, joined: &[Vec<Vec2>], d: usize, p: f64) -> (Vec<f64>, Vec<f64>) {
    let mut xs: Vec<f64> = joined
        .iter()
        .flat_map(|points| points.iter().map(|q| representative_from(q.component(d), preferred, p)))
        .collect();
    xs.sort_by(|x, y| {
        compare_exact(
            *x,
            *y,
            "coordinates of the polylines as built, which the triangulation takes exactly",
        )
    });
    xs.dedup();
    let mut gaps: Vec<(f64, f64)> = (0..xs.len())
        .map(|i| {
            let next = xs.get(i + 1).copied().unwrap_or(xs[0] + p);
            (next - xs[i], (xs[i] + next) / 2.0)
        })
        .collect();
    // Widest first; the sort is stable, so the first of equal gaps stays first.
    gaps.sort_by(|x, y| {
        compare_exact(
            y.0,
            x.0,
            "coordinates of the polylines as built, which the triangulation takes exactly",
        )
    });
    (gaps.into_iter().map(|(_, m)| m).collect(), xs)
}

/// Moves the chains into the copy of the parameter plane the polygons use. First by the shifts of the layout of the
/// face ([`OrientedFaceRef::uv_layout`], one per loop and chain), where the topology fixes the copy: across a strip
/// above the chain that bounds the face from below, and the holes of a disc in the copy of its outer loop. Then where
/// it leaves the copy open: along a strip the closed chains go between its seams, into the period its bands span
/// ([`lower_direction`]; the pieces of the chains the seam cuts go there as they are cut, [`cut_at_seam`]); without a
/// strip and an outer loop (`outer`, the index of the loop the face lies inside), beyond the line that cuts no loop.
///
/// # Preconditions
/// A face without a strip and an outer loop leaves a line around its surface free of its holes.
fn place_chains(
    chains: &mut [Chain],
    shifts: &[Vec2],
    outer: Option<usize>,
    periods: (Option<f64>, Option<f64>),
    seam: Option<SeamLine>,
) {
    for (c, &by) in chains.iter_mut().zip(shifts) {
        if !equal_exact(
            &by,
            &Vec2::ZERO,
            "a shift by whole periods, exactly 0 where there is none",
        ) {
            c.shift(by);
        }
    }
    let lowest = |c: &Chain, d: usize| {
        smallest_exact(
            c.points.iter().map(|q| q.uv.component(d)),
            f64::INFINITY,
            "coordinates of the polylines as built, which the triangulation takes exactly",
        )
    };
    for d in 0..2 {
        let Some(p) = (if d == 0 { periods.0 } else { periods.1 }) else {
            continue;
        };
        let reference = match seam {
            Some((sd, a, _)) if sd == d => smaller_exact(
                a,
                a + lower_direction(d) * p,
                "coordinates of the polylines as built, which the triangulation takes exactly",
            ),
            Some(_) => continue,
            None => {
                if outer.is_some() {
                    continue;
                }
                let closed: Vec<&Chain> = chains.iter().filter(|c| c.winding == 0).collect();
                let Some(first) = closed.first() else {
                    continue;
                };
                let polylines: Vec<LoopLine> = closed
                    .iter()
                    .map(|c| LoopLine {
                        lanes: vec![c.points.iter().map(|q| q.uv).collect()],
                        winding: false,
                        poles: vec![false],
                        closing: c.points[0].uv,
                    })
                    .collect();
                // Without a seam to cut them the closed chains are placed beyond a line that crosses none of them.
                seam_line(lowest(first, d), &polylines, d, p)
                    .filter(|&(_, crossed)| crossed == 0)
                    .map(|(a, _)| a)
                    .expect("a line around the surface crosses no hole of a face whose holes leave one free")
            }
        };
        for c in chains.iter_mut().filter(|c| c.winding == 0) {
            let k = periods_from(lowest(c, d), reference, p);
            c.shift(Vec2::ZERO.with_component(d, k * p));
        }
    }
}

/// Puts a sample on every place where the seam a (modulo the period p) crosses the loop `indices` (its polyline
/// `line`), and returns those places in the order of the loop: one per crossing, as [`crossings`] counts them. A chord
/// of a lane crosses every line after its start up to and with its end, so that a polyline that reaches a line at a
/// sample is cut there once and one that runs along it once, at its first sample there; the coordinates are snapped
/// onto a line within the parameter resolution, as there. Where the chord crosses a line strictly inside, the parameter
/// of the curve of its lane on the line is found and inserted; a sample within the resolution of that parameter is
/// taken instead, so that no two samples of a lane lie closer than the resolution. A side along a pole between two
/// lanes ([`LoopLine::poles`]) that the line crosses strictly inside is a place of its own ([`Cut::Pole`]). A cut at
/// the end of a lane that the next one begins at is that start, so that a vertex is one place.
///
/// Decided here once, not again from the coordinates: the parameter found is on the seam within the resolution of the
/// parameter of the lane, which on a long curve (e.g. an intersection curve parametrized by its length) is coarser than
/// the resolution of the coordinate of the seam.
///
/// # Preconditions
/// The line crosses the loop on its lanes and sides along poles only, and runs along no lane but where [`seam_line`]
/// let it.
fn put_cuts_on_seam(
    lanes: &mut [LanePoints<'_>],
    indices: &[usize],
    line: &LoopLine,
    d: usize,
    a: f64,
    p: f64,
) -> Vec<Cut> {
    // The coordinate in periods from the line a, snapped onto a line within the parameter resolution, as in
    // `crossings`.
    let snapped = |uv: Vec2| {
        let x = uv.component(d);
        let k = periods_between(a, x, p);
        if same_parameter(x, a + k * p) { k } else { (x - a) / p }
    };
    // The first line after `from` up to and with `to`, in the direction from one to the other, in periods.
    let next_line = |from: f64, to: f64| -> Option<f64> {
        match compare_exact(
            to,
            from,
            "coordinates of the polylines as built, which the triangulation takes exactly",
        ) {
            Ordering::Greater => {
                let k = if on_line(from) { from + 1.0 } else { from.ceil() };
                let within = compare_exact(
                    k,
                    to,
                    "coordinates of the polylines as built, which the triangulation takes exactly",
                ) != Ordering::Greater;
                within.then_some(k)
            }
            Ordering::Less => {
                let k = if on_line(from) { from - 1.0 } else { from.floor() };
                let within = compare_exact(
                    k,
                    to,
                    "coordinates of the polylines as built, which the triangulation takes exactly",
                ) != Ordering::Less;
                within.then_some(k)
            }
            Ordering::Equal => None,
        }
    };
    let n = indices.len();
    // The lane after lane k of the loop, where its start is the end of lane k or a side along a pole leads to it.
    let after = |k: usize| match (k + 1 < n, line.winding) {
        (true, _) => Some(k + 1),
        (false, false) => Some(0),
        (false, true) => (!line.poles[k]).then_some(0),
    };
    let mut cuts: Vec<Cut> = Vec::new();
    let put = |cuts: &mut Vec<Cut>, cut: Cut| {
        if !cuts.contains(&cut) {
            cuts.push(cut);
        }
    };
    let first_point = |lanes: &[LanePoints<'_>], i: usize| lanes[i].lane.pcurve().eval(lanes[i].ts[0]);
    let first = snapped(first_point(lanes, indices[0]));
    // The loop closes where it began, a whole number of periods on (none for a closed loop), as in `crossings`: the
    // end of its last lane is its first point there, whatever the rounding at that vertex, or a side along a pole
    // leads there from that end.
    let closing = first + (snapped(line.closing) - first).round();
    let mut start = first;
    for (k, &i) in indices.iter().enumerate() {
        // The sample j of the lane; its last is the start of the next lane unless a side along a pole lies between.
        let sample = |lanes: &[LanePoints<'_>], j: usize| match after(k) {
            Some(next) if !line.poles[k] && j + 1 == lanes[i].ts.len() => {
                Cut::Sample(indices[next], lanes[indices[next]].ts[0])
            }
            Some(_) | None => Cut::Sample(i, lanes[i].ts[j]),
        };
        let pcurve = lanes[i].lane.pcurve();
        let mut j = 0;
        while j + 1 < lanes[i].ts.len() {
            let (ta, tb) = (lanes[i].ts[j], lanes[i].ts[j + 1]);
            let closes = k + 1 == n && j + 2 == lanes[i].ts.len() && !line.poles[k];
            let end = if closes { closing } else { snapped(pcurve.eval(tb)) };
            let Some(target) = next_line(start, end) else {
                start = end;
                j += 1;
                continue;
            };
            if on_line(end)
                && compare_exact(
                    target,
                    end,
                    "lines in whole periods, the same where the end of the chord lies on the line",
                ) == Ordering::Equal
            {
                let cut = sample(lanes, j + 1);
                put(&mut cuts, cut);
                start = end;
                j += 1;
                continue;
            }
            let t = seam_on_chord(pcurve, ta, tb, d, a + target * p);
            start = target;
            if same_parameter(t, ta) {
                // The chord is looked at again from the line on, for a further one.
                let cut = Cut::Sample(i, ta);
                put(&mut cuts, cut);
            } else if same_parameter(t, tb) {
                let cut = sample(lanes, j + 1);
                put(&mut cuts, cut);
                j += 1;
            } else {
                lanes[i].ts.insert(j + 1, t);
                put(&mut cuts, Cut::Sample(i, t));
                j += 1;
            }
        }
        if line.poles[k] {
            let (next, end) = if k + 1 < n {
                (indices[k + 1], snapped(first_point(lanes, indices[k + 1])))
            } else {
                (indices[0], closing)
            };
            if let Some(target) = next_line(start, end) {
                let inside = !(on_line(end)
                    && compare_exact(
                        target,
                        end,
                        "lines in whole periods, the same where the start of the next lane lies on the line",
                    ) == Ordering::Equal);
                let cut = if inside {
                    Cut::Pole(i)
                } else {
                    Cut::Sample(next, lanes[next].ts[0])
                };
                put(&mut cuts, cut);
            }
            start = end;
        }
    }
    let crossed = cuts.len() % 2 == 1;
    assert!(
        crossed == line.winding,
        "the seam crosses a winding loop an odd and a closed one an even number of times, got {} for a winding {}",
        cuts.len(),
        line.winding
    );
    cuts
}

/// Cuts a chain at the places `cut` where the seam a (modulo the period p) crosses it: a sample of one of its lanes, or
/// a point put on a side along a pole at the line of the seam at or after its lower end ([`Cut::Pole`]). Its pieces
/// between them, each moved by whole periods into the band between the seam and its copy, follow each other in the
/// chain, which is then no polygon of its own but boundary of the band ([`polygons`]). A piece goes into the period
/// into which it leaves the line its cut lies on, read from its first side that ends off that line within the
/// parameter resolution: a cut lies on the line within it, and so may the sample after it. A place on the seam occurs
/// twice, at the end of one piece and at the start of the next, one period apart; inside a lane it has both chain
/// indices.
///
/// # Preconditions
/// `cut` holds places of the chain, at least one, an even number on a closed chain; the chain is placed
/// ([`place_chains`]); a side along a pole in `cut` follows a lane whose last point says so.
fn cut_at_seam(c: &mut Chain, lanes: &[LanePoints<'_>], cut: &[Cut], d: usize, a: f64, p: f64) {
    // The chain index of the last point of a lane, where its side along a pole begins.
    let last_of = |c: &Chain, lane: usize| {
        c.places
            .iter()
            .find(|(i, _)| *i == lane)
            .map(|(_, params)| params[params.len() - 1][0])
            .expect("a cut lies on a lane of its chain")
    };
    // The points on the sides along poles first: they move the indices after them.
    for &place in cut {
        let Cut::Pole(lane) = place else {
            continue;
        };
        let end = last_of(c, lane);
        assert!(c.points[end].pole_side, "the side after the lane lies along a pole");
        let (from, to) = (c.points[end].uv, c.points[end + 1].uv);
        let low = smaller_exact(
            from.component(d),
            to.component(d),
            "coordinates of the polylines as built, which the triangulation takes exactly",
        );
        let at = from.with_component(d, representative_from(a, low, p));
        c.points.insert(
            end + 1,
            ChainPoint {
                uv: at,
                pole_side: true,
            },
        );
        for (_, params) in &mut c.places {
            for list in params.iter_mut() {
                for q in list.iter_mut().filter(|q| **q > end) {
                    *q += 1;
                }
            }
        }
    }
    let m = c.points.len() - 1;
    let at: Vec<usize> = cut
        .iter()
        .map(|&place| match place {
            Cut::Pole(lane) => last_of(c, lane) + 1,
            Cut::Sample(lane, t) => {
                let j = lanes[lane]
                    .ts
                    .iter()
                    .position(|&s| {
                        compare_exact(
                            s,
                            t,
                            "samples of one edge, found again by their values: equal values are the same sample",
                        ) == Ordering::Equal
                    })
                    .expect("the shared samples hold the samples on the seams");
                let (_, params) = c
                    .places
                    .iter()
                    .find(|(i, _)| *i == lane)
                    .expect("a cut lies on a lane of its chain");
                params[j][0] % m
            }
        })
        .collect();
    cut_chain(c, at, d, a, p);
}

/// [`cut_at_seam`] at the chain indices `at`.
fn cut_chain(c: &mut Chain, mut at: Vec<usize>, d: usize, a: f64, p: f64) {
    let m = c.points.len() - 1;
    at.sort_unstable();
    at.dedup();
    let reference = smaller_exact(
        a,
        a + lower_direction(d) * p,
        "coordinates of the polylines as built, which the triangulation takes exactly",
    );
    let mut points = Vec::with_capacity(m + at.len() + 1);
    let mut pieces = Vec::with_capacity(at.len());
    // Per old index the first and the last of its new indices.
    let mut arrive = vec![0; m];
    let mut depart = vec![0; m];
    // The point i of the chain, also beyond its end, where a winding chain goes on a period further per turn.
    let turn = f64::from(c.winding) * p;
    let old = |i: usize| {
        let q = c.points[i % m];
        ChainPoint {
            uv: q.uv.with_component(d, q.uv.component(d) + (i / m) as f64 * turn),
            ..q
        }
    };
    for (k, &from) in at.iter().enumerate() {
        let to = at.get(k + 1).copied().unwrap_or(at[0] + m);
        // The piece lies in the period into which it leaves the line of the seam its cut lies on, within the parameter
        // resolution by which the cut was put there: the side to its first point off that line lies in it.
        let line = a + periods_between(a, old(from).uv.component(d), p) * p;
        let leaves = (from + 1..=to)
            .find(|&i| !same_parameter(old(i).uv.component(d), line))
            .unwrap_or(to);
        let middle = (old(leaves - 1).uv.component(d) + old(leaves).uv.component(d)) / 2.0;
        let by = -((middle - reference) / p).floor() * p;
        let first = points.len();
        depart[from] = first;
        for i in from..=to {
            let q = old(i);
            if i > from && i < to {
                arrive[i % m] = points.len();
                depart[i % m] = points.len();
            }
            points.push(ChainPoint {
                uv: q.uv.with_component(d, q.uv.component(d) + by),
                ..q
            });
        }
        arrive[to % m] = points.len() - 1;
        pieces.push((first, points.len() - 1));
    }
    for (_, params) in &mut c.places {
        let n = params.len();
        for (j, list) in params.iter_mut().enumerate() {
            let old = list[0] % m;
            *list = if at.binary_search(&old).is_ok() {
                match (j == 0, j + 1 == n) {
                    (true, _) => vec![depart[old]],
                    (false, true) => vec![arrive[old]],
                    (false, false) => vec![arrive[old], depart[old]],
                }
            } else {
                vec![depart[old]]
            };
        }
    }
    c.points = points;
    c.pieces = pieces;
}

/// True if a loop passes a pole from the end of the lane `from` to `next`, the start of the next lane or the point
/// where the loop closes after its last lane ([`closing_point`]): they lie apart in the parameter plane, on a pole of
/// the surface within the linear resolution.
fn passes_pole(from: &LanePoints<'_>, next: Vec2) -> bool {
    let end = from.lane.pcurve().eval(*from.ts.last().expect("a polyline has points"));
    !(same_parameter(end.x, next.x) && same_parameter(end.y, next.y))
        && from.lane.face().surface().is_pole(end, LINEAR_RESOLUTION)
}

/// The first point of the lane `lane` in the parameter plane, where the chain begins it.
fn start_of(lane: &LanePoints<'_>) -> Vec2 {
    lane.lane.pcurve().eval(lane.ts[0])
}

/// The move from where a loop of the winding `turns` (per direction of the parameter plane, as
/// [`OrientedLoopRef::uv_winding`] gives it) begins to where it closes: its turns times the periods of the surface,
/// `periods`; none in a direction that is not periodic, in which a loop does not turn.
fn turned(periods: (Option<f64>, Option<f64>), turns: (i32, i32)) -> Vec2 {
    let along = |p: Option<f64>, k: i32| p.map_or(0.0, |p| f64::from(k) * p);
    Vec2::new(along(periods.0, turns.0), along(periods.1, turns.1))
}

/// Where the loop of the lanes `indices` closes: the start of its first lane moved by `shift`, the move of its winding
/// ([`turned`]). The end of its last lane lies there within the rounding at its vertex, unless a side along a pole
/// leads from that end to this point ([`passes_pole`]): the loop then passes the pole there, a closed loop back to its
/// start, a winding one on to its start a whole number of periods on.
fn closing_point(lanes: &[LanePoints<'_>], indices: &[usize], shift: Vec2) -> Vec2 {
    start_of(&lanes[indices[0]]) + shift
}

/// The chain of the loop: every lane contributes its points except the last, which is the first of the next lane;
/// the last lane contributes its last point as well. For a closed loop that point coincides with the first and is
/// dropped from the polygon later.
///
/// Where the loop passes a pole (the end of a lane and the start of the next lie apart in the parameter plane, on a
/// pole of the surface within the linear resolution), the lane keeps its last point, and the side from it to the
/// start of the next lane runs along the pole (see [`ChainPoint::pole_side`]). After the last lane that side leads to
/// where the loop closes, its first point moved by `shift` ([`closing_point`]), which is then the last point: for a
/// closed loop the first point repeated for the polygon to drop, for a winding one the first point a whole number of
/// periods on.
fn chain(lanes: &[LanePoints<'_>], indices: &[usize], winding: i32, shift: Vec2) -> Chain {
    let last_uv = |lp: &LanePoints<'_>| lp.lane.pcurve().eval(*lp.ts.last().expect("a polyline has points"));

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
        let own = k + 1 < indices.len() && passes_pole(lp, start_of(&lanes[indices[k + 1]]));
        own_ends.push(own.then_some(points.len()));
        if own {
            points.push(ChainPoint {
                uv: last_uv(lp),
                pole_side: true,
            });
        }
    }
    let last = &lanes[indices[indices.len() - 1]];
    let closes_at = closing_point(lanes, indices, shift);
    let closing = passes_pole(last, closes_at);
    points.push(ChainPoint {
        uv: last_uv(last),
        pole_side: closing,
    });
    let final_index = points.len() - 1;
    if closing {
        points.push(ChainPoint {
            uv: closes_at,
            pole_side: false,
        });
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
        pieces: Vec::new(),
    }
}

/// Gives every lane that begins at a vertex in its chain the same point there: the start of the first such lane of the
/// face at the same place ([`SurfaceEval::is_same_place`], within the minimum size of the tolerance of the vertex),
/// moved by periods next to the start of the lane. A chain takes the point of a vertex from the lane that
/// begins there (in the direction of the chain, which on a face mirrored in the parameter plane runs the loop
/// backwards), and the curves of two lanes meet at their vertex only up to rounding; where a vertex begins one lane
/// of the face, that is the only point the polygons have there. A vertex at which two lanes begin (the root of a slit,
/// whose loop runs out along it and back, or two loops touching at a vertex) would otherwise get two corners a
/// rounding apart, and the sides at them would cross or pass through a corner, which no valid face does. The last
/// point of a chain, where it closes, becomes its first point moved by periods next to it: a closed polygon drops it,
/// and in a winding chain it is the first a period on, also where the curve of the last lane ends a rounding off the
/// start of the first. Where the loop meets its vertex there at an angle of 0 (an edge of a cut through a fillet
/// leaves the vertex on the tangent edge of the fillet along the edge of the cut through the face beside it), the
/// last side would otherwise cross the first one.
///
/// A vertex on an edge along which a face meets itself (the side face of a twisted sweep on both rims of one side
/// edge) lies at two places of the face, each a corner of its own: moved onto the first, the polygon jumped across
/// the face from the other one.
///
/// # Cost
/// O(lanes · log vertices); one map of the vertices; two evaluations of the surface per further lane at a vertex.
fn one_point_per_vertex(chains: &mut [Chain], lanes: &[LanePoints<'_>], surface: &Surface) {
    let periods = surface.periods();
    let shift = |from: f64, to: f64, p: Option<f64>| p.map_or(0.0, |p| periods_between(from, to, p) * p);
    let mut first: BTreeMap<VertexId, Vec<Vec2>> = BTreeMap::new();
    for chain in chains.iter_mut() {
        for (i, params) in &chain.places {
            // The chain runs the lane from its first sample, the start of its edge if they ascend.
            let lp = &lanes[*i];
            let edge = lp.lane.edge();
            let ascending = compare_exact(
                lp.ts[0],
                lp.ts[lp.ts.len() - 1],
                "the first and the last sample of a lane, its ends, distinct and ordered as the chain runs",
            ) != Ordering::Greater;
            let at_first = if ascending { edge.start() } else { edge.end() };
            let Some(vertex) = at_first else {
                continue;
            };
            let point = &mut chain.points[params[0][0]];
            let here = point.uv;
            let reach = MIN_FEATURE_FACTOR * vertex.tolerance();
            let places = first.entry(vertex.id()).or_default();
            let uv = match places.iter().find(|&&place| surface.is_same_place(place, here, reach)) {
                Some(&place) => place,
                None => {
                    places.push(here);
                    here
                }
            };
            point.uv = uv + Vec2::new(shift(uv.x, here.x, periods.0), shift(uv.y, here.y, periods.1));
        }
        let (start, last) = (chain.points[0].uv, chain.points.len() - 1);
        let here = chain.points[last].uv;
        chain.points[last].uv = start + Vec2::new(shift(start.x, here.x, periods.0), shift(start.y, here.y, periods.1));
    }
}

/// The sides of the polygons that are one line on the surface, in pairs as (polygon, position of the start, position of
/// the end), the second the copy of the first end to end (see [`Twins`]).
type PolygonTwins = Vec<[(usize, usize, usize); 2]>;

/// Per chain and chain index the polygon and the position of the point in it.
type Places = Vec<Vec<(usize, usize)>>;

/// The polygons of the face, per chain and chain index the polygon and the position of the point, and the sides that
/// are copies of each other. `outer` is the index of the loop the face lies inside ([`OrientedFaceRef::outer_loop`]);
/// without one the face reaches over the domain around its holes.
///
/// The domain of the surface is asked only where a polygon reaches an end of it: across the seam of a strip on the side
/// of a band that no chain closes ([`Chain::surface_end_across`]), and for a face without an outer loop (the whole
/// domain). Every other face lies inside its loops.
fn polygons(
    face: FaceRef<'_>,
    chains: &[Chain],
    outer: Option<usize>,
    seam: Option<SeamLine>,
) -> Result<(Vec<Polygon>, Places, PolygonTwins), TriangulationError> {
    let mut polygons: Vec<Polygon> = Vec::new();
    let mut twins: PolygonTwins = Vec::new();
    let mut places: Places = chains.iter().map(|c| vec![(0, 0); c.points.len()]).collect();
    let mut holes = pm_numerics::Box2::empty();
    for (k, c) in chains
        .iter()
        .enumerate()
        .filter(|(_, c)| c.winding == 0 && c.pieces.is_empty())
    {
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
    if let Some((d, a, p)) = seam {
        let mut runs = cut_runs(chains, 0);
        let ends = strip_ends(face, surface, chains, &runs, d, a, p);
        runs.extend(ends);
        sew_runs(&runs, d, a, p, &mut polygons, &mut places, &mut twins)?;
    } else if outer.is_none() {
        // The face reaches over the whole surface around its holes: its rectangle is the whole domain in each
        // direction that is not periodic, which no window smaller than the plane gives.
        let domain = surface.domain(Box2::unbounded()).range;
        let (pu, pv) = surface.periods();
        let range = |lo: f64, hi: f64, p: Option<f64>, hole_lo: f64, hole_hi: f64| match p {
            Some(p)
                if compare_exact(
                    hole_lo,
                    hole_hi,
                    "the bounds of the box of the holes, reversed where there is none",
                ) != Ordering::Greater =>
            {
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
            points.extend(part_bounds(0.0, 1.0, n).take(n).map(|s| from + (to - from) * s));
        }
        // The bottom, the right side, the top and the left side, in that order: along a periodic direction the
        // opposite sides are copies, piece by piece, the second run backwards.
        let n = points.len();
        let index = polygons.len();
        if pv.is_some() {
            for k in 0..nu {
                twins.push([(index, k, k + 1), (index, (2 * nu + nv - k) % n, 2 * nu + nv - k - 1)]);
            }
        }
        if pu.is_some() {
            for m in 0..nv {
                twins.push([(index, nu + m, nu + m + 1), (index, (n - m) % n, n - m - 1)]);
            }
        }
        polygons.push(Polygon {
            splittable: vec![true; points.len()],
            points,
        });
    }
    Ok((polygons, places, twins))
}

/// A stretch of the boundary of a strip from a line of its seam to a line of its seam ([`polygons`]): a piece of a
/// chain the seam cuts, or a side along an end of the surface where no chain closes the strip ([`strip_ends`]).
struct SeamRun {
    points: Vec<Vec2>,
    /// Per point whether the side from it may be split; the last says so for the side along the seam after the run.
    splittable: Vec<bool>,
    /// The chain the points belong to and the chain index of the first, if they belong to one.
    chain: Option<(usize, usize)>,
    /// The number of the point of the seam at which the run begins and at which it ends, the same number on both lines
    /// of the seam for the same point.
    from: usize,
    to: usize,
}

/// A side of a polygon along a line of the seam, between two runs.
struct SeamSide {
    /// Whether it lies on the seam itself, not on its copy.
    at_start: bool,
    /// The numbers of the points of the seam at its ends ([`SeamRun`]), in its direction.
    numbers: (usize, usize),
    /// Its polygon and the positions of its ends there.
    place: (usize, usize, usize),
}

/// The runs of the pieces of the chains cut by the seam ([`cut_at_seam`]): their places on the seam are numbered from
/// `first`, in the order of the chains, a place the same number at the end of one piece and the start of the next.
fn cut_runs(chains: &[Chain], first: usize) -> Vec<SeamRun> {
    let mut runs = Vec::new();
    let mut number = first;
    for (k, c) in chains.iter().enumerate().filter(|(_, c)| !c.pieces.is_empty()) {
        let n = c.pieces.len();
        for (i, &(start, end)) in c.pieces.iter().enumerate() {
            let piece = &c.points[start..=end];
            runs.push(SeamRun {
                points: piece.iter().map(|q| q.uv).collect(),
                splittable: piece
                    .iter()
                    .enumerate()
                    .map(|(j, q)| j + 1 == piece.len() || q.pole_side)
                    .collect(),
                chain: Some((k, start)),
                from: number + i,
                to: number + (i + 1) % n,
            });
        }
        number += n;
    }
    runs
}

/// An end of a run on a line of the seam: (coordinate across the strip, departs there, run).
type SeamEnd = (f64, bool, usize);

/// The ends of the runs on a line of the seam, the seam at a if `at_start`, else its copy one period on, as
/// (coordinate across the strip, departs there, run), in the order in which the boundary of the strip passes them with
/// the face on its left: downwards on the seam, upwards on its copy. Passing them, the boundary arrives along a run and
/// departs along the next, so arrivals and departures alternate, an arrival first; ends on one place are taken in the
/// order that keeps them alternating. E.g. a slit across the seam departs into the strip and arrives back at one
/// place, which the boundary reaches along the line after an arrival: its departure comes first.
fn seam_ends(runs: &[SeamRun], d: usize, a: f64, p: f64, at_start: bool) -> Vec<SeamEnd> {
    let o = 1 - d;
    let on_start = |q: Vec2| ((q.component(d) - a) / p).round() as i64 == 0;
    let mut along: Vec<SeamEnd> = Vec::with_capacity(2 * runs.len());
    for (r, run) in runs.iter().enumerate() {
        let (first, last) = (run.points[0], *run.points.last().expect("a run has points"));
        if on_start(last) == at_start {
            along.push((last.component(o), false, r));
        }
        if on_start(first) == at_start {
            along.push((first.component(o), true, r));
        }
    }
    let order = |x: f64, y: f64| {
        let by = compare_exact(
            x,
            y,
            "coordinates of the polylines as built, which the triangulation takes exactly",
        );
        if at_start { by.reverse() } else { by }
    };
    along.sort_by(|x, y| order(x.0, y.0).then(x.1.cmp(&y.1)).then(x.2.cmp(&y.2)));
    let mut alternating = Vec::with_capacity(along.len());
    let mut departs_next = false;
    for place in along.chunk_by(|x, y| order(x.0, y.0) == Ordering::Equal) {
        let (mut departures, mut arrivals): (Vec<SeamEnd>, Vec<SeamEnd>) = place.iter().partition(|end| end.1);
        departures.reverse();
        arrivals.reverse();
        while let Some(end) = match departs_next {
            true => departures.pop().or_else(|| arrivals.pop()),
            false => arrivals.pop().or_else(|| departures.pop()),
        } {
            departs_next = !end.1;
            alternating.push(end);
        }
    }
    alternating
}

/// The sides along the ends of the surface that close a strip where no loop does, as runs numbered after `runs`: where
/// the last end on the seam (the lowest across the strip) is a run arriving there, the band below it reaches the lower
/// end of the surface, which a run along it closes from the seam to its copy; where the last end on the copy (the
/// highest) is a run arriving there, the band above it reaches the upper end, which a run along it closes back to the
/// seam. Each end is where the surface ends across the strip beside the chain of that run
/// ([`Chain::surface_end_across`]).
///
/// # Cost
/// O(runs · log runs) for the ends on both lines.
fn strip_ends(
    face: FaceRef<'_>,
    surface: &Surface,
    chains: &[Chain],
    runs: &[SeamRun],
    d: usize,
    a: f64,
    p: f64,
) -> Vec<SeamRun> {
    let o = 1 - d;
    let copy = a + lower_direction(d) * p;
    let mut ends = Vec::new();
    let mut number = runs.iter().map(|r| r.from.max(r.to) + 1).max().unwrap_or(0);
    for at_start in [true, false] {
        let Some(&(_, false, r)) = seam_ends(runs, d, a, p, at_start).last() else {
            continue;
        };
        let (k, _) = runs[r]
            .chain
            .expect("the runs of a strip before its ends are pieces of its chains");
        let across = chains[k].surface_end_across(surface, o, at_start);
        if !across.is_finite() {
            let side = if at_start { "below" } else { "above" };
            invalid_face(face, format!("it is unbounded {side} in its strip"));
        }
        let at = |x: f64| Vec2::ZERO.with_component(o, across).with_component(d, x);
        let points = if at_start {
            vec![at(a), at(copy)]
        } else {
            vec![at(copy), at(a)]
        };
        ends.push(SeamRun {
            points,
            splittable: vec![true, true],
            chain: None,
            from: number,
            to: number,
        });
        number += 1;
    }
    ends
}

/// Joins the runs of a strip into polygons along the two lines of its seam, a and its copy a period on, and records the
/// sides along the seam as copies of each other. Going around the band with the face on the left, a run that arrives
/// at the copy goes on to the next point of the seam above it across the strip, one that arrives at a to the next
/// below it, which is where the next run begins ([`seam_ends`]): the line is in the face from there to there and in a
/// hole beyond. A band between two loops the seam crosses once each is one polygon, its lower chain and its upper
/// chain.
///
/// # Errors
/// [`TriangulationError::Crossing`] if arrivals and departures do not alternate along a line, because polylines of two
/// loops cross it in the wrong order.
fn sew_runs(
    runs: &[SeamRun],
    d: usize,
    a: f64,
    p: f64,
    polygons: &mut Vec<Polygon>,
    places: &mut Places,
    twins: &mut PolygonTwins,
) -> Result<(), TriangulationError> {
    let on_start = |q: Vec2| ((q.component(d) - a) / p).round() as i64 == 0;
    let mut next: Vec<Option<usize>> = vec![None; runs.len()];
    for at_start in [true, false] {
        let along = seam_ends(runs, d, a, p, at_start);
        for pair in along.chunks(2) {
            match *pair {
                [(_, false, arrival), (_, true, departure)] => next[arrival] = Some(departure),
                _ => return Err(TriangulationError::Crossing),
            }
        }
    }
    let mut sides: Vec<SeamSide> = Vec::new();
    let mut done = vec![false; runs.len()];
    for begin in 0..runs.len() {
        if done[begin] {
            continue;
        }
        let index = polygons.len();
        let mut pts: Vec<Vec2> = Vec::new();
        let mut splittable: Vec<bool> = Vec::new();
        let mut r = begin;
        let mut starts: Vec<usize> = Vec::new();
        let mut order: Vec<usize> = Vec::new();
        while !done[r] {
            done[r] = true;
            let run = &runs[r];
            order.push(r);
            starts.push(pts.len());
            if let Some((k, first)) = run.chain {
                for i in 0..run.points.len() {
                    places[k][first + i] = (index, pts.len() + i);
                }
            }
            pts.extend_from_slice(&run.points);
            splittable.extend_from_slice(&run.splittable);
            r = next[r].ok_or(TriangulationError::Crossing)?;
        }
        if r != begin {
            return Err(TriangulationError::Crossing);
        }
        for (i, &r) in order.iter().enumerate() {
            let following = (i + 1) % order.len();
            let last = *runs[r].points.last().expect("a run has points");
            sides.push(SeamSide {
                at_start: on_start(last),
                numbers: (runs[r].to, runs[order[following]].from),
                place: (index, starts[i] + runs[r].points.len() - 1, starts[following]),
            });
        }
        polygons.push(Polygon {
            points: pts,
            splittable,
        });
    }
    for side in sides.iter().filter(|s| !s.at_start) {
        let (x, y) = side.numbers;
        let copy = sides
            .iter()
            .find(|s| s.at_start && s.numbers == (y, x))
            .ok_or(TriangulationError::Crossing)?;
        // The copy runs the other way along the line.
        twins.push([side.place, (copy.place.0, copy.place.2, copy.place.1)]);
    }
    Ok(())
}

/// A triangle waiting in the queue of the refinement: the longest side in space first, then the smaller number.
///
/// Ordered by its fields in their order, all integers, so that the heap compares without floating point.
///
/// Invariant: `length` is the [`total_order_key`] of the longest side in space, which is neither negative nor a NaN
/// ([`longest_side`]), so that the keys order as the lengths. Established by [`Queued::new`].
#[derive(PartialEq, Eq, PartialOrd, Ord)]
struct Queued {
    length: i64,
    triangle: Reverse<u32>,
    version: u32,
}

impl Queued {
    /// Triangle `t` of `tri` as it is now, with the points of its vertices.
    ///
    /// # Preconditions
    /// `t` lies in the region of `tri`; `points` has one point per vertex.
    ///
    /// # Cost
    /// The lengths of the three sides.
    fn new(tri: &Triangulation, points: &[Vec3], t: u32) -> Queued {
        Queued {
            length: total_order_key(longest_side(tri, points, t)),
            triangle: Reverse(t),
            version: tri.version(t),
        }
    }
}

/// One look of the refinement at a triangle, with the state of the mesh it saw.
///
/// An insertion can write the same number twice (a flip reuses the numbers it frees), and the triangle then stands in
/// the queue twice with its current version, equal in everything. A look is a function of the triangle and the mesh, and
/// the mesh only ever changes by a new point, so a second look with the same triangle and as many points comes to the
/// same end: nothing, or it would have added a point. It is left out at the look, not dropped from the queue, and
/// spares the measures.
#[derive(Clone, Copy, PartialEq)]
struct Look {
    triangle: u32,
    version: u32,
    points: usize,
}

impl Look {
    /// True if this look is the same as `last`, which it then replaces.
    fn repeats(self, last: &mut Option<Look>) -> bool {
        last.replace(self) == Some(self)
    }
}

/// The square of the largest ratio of the radius of the circle of a triangle to its shortest side that the refinement
/// leaves: √2, the bound of Delaunay refinement (Ruppert), for which it ends and every triangle it makes has angles of
/// at least arcsin(1 / (2√2)) ≈ 20.7°. A smaller bound gives better angles but may not end. Depends on nothing else.
const SHAPE_BOUND_SQUARED: f64 = 2.0;

/// The pairs of sides of the polygons that are one line on the surface (the two copies of the seam of a strip, the
/// opposite sides of the rectangle of a face around a torus), each as its ends `[from, to]`, the second the copy of
/// the first end to end. The refinement splits both at once, so that the mesh has the same points on both copies. A
/// pair whose ends are one vertex each (a loop touching the seam) is no pair of sides of the triangulation, but its two
/// vertices are copies of each other all the same.
type Twins = Vec<[(u32, u32); 2]>;

/// What a refinement ([`refine`]) leaves besides the triangulation and its (u, v), points and normals.
struct Refined {
    /// False if the refinement stopped at the most points a mesh may have with a triangle still too coarse.
    complete: bool,
    /// The vertices put at the middles of twin sides, in pairs of copies of each other.
    twin_points: Vec<(u32, u32)>,
    /// Per vertex the pole of the surface it lies on ([`Surface::pole_at`]), as the index of the pole.
    poles: Vec<Option<usize>>,
}

/// The copies of points of the mesh of a face ([`FaceMesh::copies`]) among its `n` points: the ends of every pair of
/// `twins` (the start of one side and the start of its copy, the end and the end), the pairs `twin_points` the
/// refinement put on twin sides, and all points on one pole (`poles`, per point), each a class with every point
/// linked to the others; per point that is not the smallest of its class, the point and the smallest, in ascending
/// order of the points.
///
/// # Cost
/// O(n + pairs), an index per point.
fn point_copies(n: usize, twins: &Twins, twin_points: &[(u32, u32)], poles: &[Option<usize>]) -> Vec<(u32, u32)> {
    let mut first: Vec<u32> = (0..n as u32).collect();
    fn root(first: &mut [u32], mut v: u32) -> u32 {
        while first[v as usize] != v {
            let up = first[first[v as usize] as usize];
            first[v as usize] = up;
            v = up;
        }
        v
    }
    let link = |first: &mut [u32], a: u32, b: u32| {
        let (x, y) = (root(first, a), root(first, b));
        first[x.max(y) as usize] = x.min(y);
    };
    for &[(x, y), (a, b)] in twins {
        link(&mut first, x, a);
        link(&mut first, y, b);
    }
    for &(m, n) in twin_points {
        link(&mut first, m, n);
    }
    let mut on_pole: BTreeMap<usize, u32> = BTreeMap::new();
    for (v, pole) in poles.iter().enumerate() {
        if let Some(pole) = pole {
            let one = *on_pole.entry(*pole).or_insert(v as u32);
            link(&mut first, one, v as u32);
        }
    }
    (0..n as u32)
        .filter_map(|v| {
            let r = root(&mut first, v);
            (r != v).then_some((v, r))
        })
        .collect()
}

/// A side kept by [`SideErrors`]: the vertex at its older end, its error, and the index of the side kept before it with
/// the same newer end.
struct KeptSide {
    older: u32,
    error: f64,
    next: Option<u32>,
}

/// The errors of the sides a refinement has measured ([`Measured::side_error`]), by the vertices at their ends, so that
/// a side is measured once, whichever of its triangles looks at it first and however often one looks again.
///
/// The error of a side depends on its ends alone: their (u, v), points and normals, which a vertex keeps as long as the
/// mesh lives, besides the face and the quality of the refinement; from either end it is the same in every bit. Not so
/// a side with an end on a pole, whose (u, v) and normal there are taken from the rest of its triangle
/// ([`Refinement::measure`]): such a side is not kept.
///
/// Invariant: at most one entry of `sides` per pair of vertices; the entries whose newer end (the larger number) is v
/// form a chain through [`KeptSide::next`] that begins at `newest[v]`. Established by [`SideErrors::keep`].
///
/// # Cost
/// Per side kept one entry, per vertex up to the newest of them an index. A lookup follows the chain of the newer end, a
/// few entries, without allocation.
#[derive(Default)]
struct SideErrors {
    newest: Vec<Option<u32>>,
    sides: Vec<KeptSide>,
}

impl SideErrors {
    /// The error kept for the side between the vertices `x` and `y`, either way round; none if none is kept.
    fn get(&self, x: u32, y: u32) -> Option<f64> {
        let (older, newer) = (x.min(y), x.max(y));
        let mut next = self.newest.get(newer as usize).copied().flatten();
        while let Some(k) = next {
            let side = &self.sides[k as usize];
            if side.older == older {
                return Some(side.error);
            }
            next = side.next;
        }
        None
    }

    /// Keeps `error` for the side between the vertices `x` and `y`; an error kept for it before stays.
    fn keep(&mut self, x: u32, y: u32, error: f64) {
        if self.get(x, y).is_some() {
            return;
        }
        let (older, newer) = (x.min(y), x.max(y) as usize);
        if self.newest.len() <= newer {
            self.newest.resize(newer + 1, None);
        }
        let next = self.newest[newer].replace(self.sides.len() as u32);
        self.sides.push(KeptSide { older, error, next });
    }
}

/// The refinement of a triangulation in a chart: the triangulation with (u, v), points and normals of its vertices,
/// which of them lie on a side of a polygon, the twin sides, the errors of the sides measured, and the queue of
/// triangles to look at.
///
/// Invariant: `uvs`, `points`, `normals`, `rim` and `poles` have one entry per vertex of `tri`, and an entry once
/// there stays; `twins` maps a split side in both directions to its copy (the ends in the same order), and
/// `twin_points` holds the two middles of every pair of twin sides split; `sides` holds errors of sides with neither
/// end on a pole; every triangle changed since it was queued is queued again. Established by [`refine`].
struct Refinement<'a, S: Meshed> {
    face: &'a S,
    chart: &'a Chart,
    tri: &'a mut Triangulation,
    uvs: &'a mut Vec<Vec2>,
    points: &'a mut Vec<Vec3>,
    normals: &'a mut Vec<Vec3>,
    /// Per vertex: a corner of a polygon or a point on one of its sides.
    rim: Vec<bool>,
    /// Per vertex on a pole: the pole, as its index among the poles of the surface, and the coordinate that says
    /// nothing there ([`Surface::pole_at`]).
    poles: Vec<Option<(usize, ParameterAxis)>>,
    twins: BTreeMap<(u32, u32), (u32, u32)>,
    /// The vertices put at the middles of twin sides, in pairs of copies of each other, in the order put.
    twin_points: Vec<(u32, u32)>,
    sides: SideErrors,
    queue: BinaryHeap<Queued>,
    /// The buffer of the search for an encroached side ([`Triangulation::encroached`]).
    cavity: Vec<u32>,
}

impl<S: Meshed> Refinement<'_, S> {
    /// Takes the vertex `v` just made by the triangulation: its (u, v) from the chart, its point and normal, and
    /// queues the triangles the insertion changed.
    fn take(&mut self, v: u32, on_rim: bool) {
        assert_eq!(
            v as usize,
            self.uvs.len(),
            "the triangulation numbers its vertices in order"
        );
        let uv = self.chart.to_uv(self.tri.point(v));
        self.uvs.push(uv);
        self.points.push(self.face.point(uv));
        self.normals.push(self.face.normal(uv));
        self.rim.push(on_rim);
        self.poles.push(self.face.surface().pole_at(uv, LINEAR_RESOLUTION));
        self.queue_changed();
    }

    /// Queues the triangles of the last insertion that are still there.
    fn queue_changed(&mut self) {
        for k in 0..self.tri.changed().len() {
            let n = self.tri.changed()[k];
            if self.tri.contains(n) {
                self.queue.push(Queued::new(self.tri, self.points, n));
            }
        }
    }

    /// Queues triangle `t` again if it is still there as it was at `version`: the point put for it went elsewhere (the
    /// side of a polygon its centre encroached upon, split instead), so that it may still miss the quality or be thin,
    /// and nothing else queues it, since only changed triangles are queued. It comes back after the point put, so a
    /// look at it is never repeated without a new point, and the refinement ends with the points ([`MESH_MAX_POINTS`]).
    fn queue_again(&mut self, t: u32, version: u32) {
        if self.tri.contains(t) && self.tri.version(t) == version {
            self.queue.push(Queued::new(self.tri, self.points, t));
        }
    }

    /// Splits side `i` of triangle `t` at its middle in the chart, and a side of a polygon that has a twin with it.
    fn split(&mut self, t: u32, i: usize) {
        let on_rim = self.tri.side(t, i) != Side::Interior;
        let (x, y) = Triangulation::side_ends(self.tri.corners(t), i);
        let m = self.tri.split_side(t, i);
        self.take(m, on_rim);
        let Some((a, b)) = self.twins.get(&(x, y)).copied() else {
            return;
        };
        // The copy runs the other way round its own triangle, the region lying on the other side of the seam.
        let (k, j) = self
            .tri
            .side_between(b, a)
            .or_else(|| self.tri.side_between(a, b))
            .expect("the twin of a side of a polygon is a side of the region");
        let n = self.tri.split_side(k, j);
        self.take(n, true);
        self.twin_points.push((m, n));
        // The halves pair up by their ends, x with a and y with b, whichever way the copy runs in its triangle.
        for (from, to) in [((x, y), (a, b)), ((y, x), (b, a)), ((a, b), (x, y)), ((b, a), (y, x))] {
            self.twins.remove(&from);
            self.twins.remove(&to);
        }
        for (one, other) in [((x, m), (a, n)), ((m, y), (n, b))] {
            self.twins.insert(one, other);
            self.twins.insert((one.1, one.0), (other.1, other.0));
            self.twins.insert(other, one);
            self.twins.insert((other.1, other.0), (one.1, one.0));
        }
    }

    /// Puts a point at the centre of the circle of triangle `t` in the chart (Ruppert): where that lies across a
    /// side of a polygon or inside the circle over one that it would see ([`Triangulation::encroached`]; it would make
    /// a sliver there), that side is split instead if it may be, and nothing is done if it is a lane. True if a point
    /// was put.
    fn put_centre(&mut self, t: u32) -> bool {
        let [a, b, c] = self.tri.corners(t).map(|v| self.tri.point(v));
        let Some(centre) = Vec2::circumcentre(a, b, c) else {
            return false;
        };
        let at = match self.tri.walk(t, centre) {
            Walk::Blocked(k, i) => return self.split_rim(k, i),
            Walk::Reached(k) => k,
        };
        if let Some((k, i)) = self.tri.encroached(at, centre, &mut self.cavity) {
            return self.split_rim(k, i);
        }
        match self.tri.insert_in(at, centre) {
            Some(v) => {
                self.take(v, false);
                true
            }
            None => false,
        }
    }

    /// Splits side `i` of triangle `t`, a side of a polygon, if it may be split and its middle is another point in
    /// (u, v). True if it was split.
    fn split_rim(&mut self, t: u32, i: usize) -> bool {
        let splits = self.tri.side(t, i) == Side::Splittable && self.has_middle(t, i);
        if splits {
            self.split(t, i);
        }
        splits
    }

    /// True if the middle of side `i` of triangle `t` is another point than its ends in (u, v), beyond the parameter
    /// resolution.
    fn has_middle(&self, t: u32, i: usize) -> bool {
        let (a, b) = Triangulation::side_ends(self.tri.corners(t), i);
        let (a, b) = (self.uvs[a as usize], self.uvs[b as usize]);
        let m = (a + b) * 0.5;
        !(same_parameter(m.x, a.x) && same_parameter(m.y, a.y))
    }

    /// Triangle `t` as the quality measures it: the (u, v), points and normals of its corners, a corner on a pole
    /// moved along the pole to the mean of the coordinate of the others that says nothing there, with the normal
    /// there. A pole is one point for every value of that coordinate; the triangle at it lies along the others, and
    /// measured at the value it was made with (the end of a side along the pole), its middle in (u, v) lay far beside
    /// the triangle in space, which the refinement took for a deviation and split towards the pole without end. With
    /// the errors of its sides that are kept ([`Refinement::keep`]).
    fn measure(&self, t: u32) -> Measured {
        let c = self.tri.corners(t).map(|v| v as usize);
        let mut uv = c.map(|k| self.uvs[k]);
        let mut normal = c.map(|k| self.normals[k]);
        for k in 0..3 {
            let Some((_, axis)) = self.poles[c[k]] else {
                continue;
            };
            let d = axis.index();
            let others: Vec<f64> = (0..3)
                .filter(|&j| self.poles[c[j]].is_none())
                .map(|j| uv[j].component(d))
                .collect();
            if !others.is_empty() {
                uv[k] = uv[k].with_component(d, others.iter().sum::<f64>() / others.len() as f64);
                normal[k] = self.face.normal(uv[k]);
            }
        }
        Measured {
            uv,
            point: c.map(|k| self.points[k]),
            normal,
            fixed: [0, 1, 2].map(|i| self.tri.side(t, i) == Side::Fixed),
            side_errors: [0, 1, 2].map(|i| {
                let (x, y) = Triangulation::side_ends(self.tri.corners(t), i);
                self.off_poles(x, y).then(|| self.sides.get(x, y)).flatten()
            }),
        }
    }

    /// True if neither of the vertices `x` and `y` lies on a pole.
    fn off_poles(&self, x: u32, y: u32) -> bool {
        self.poles[x as usize].is_none() && self.poles[y as usize].is_none()
    }

    /// Keeps the errors of the sides of triangle `t` that `measured` holds, of those with neither end on a pole.
    ///
    /// # Preconditions
    /// `measured` is triangle `t` as [`Refinement::measure`] took it, and the triangulation has not changed since.
    fn keep(&mut self, t: u32, measured: &Measured) {
        let c = self.tri.corners(t);
        for (i, &error) in measured.side_errors.iter().enumerate() {
            let (x, y) = Triangulation::side_ends(c, i);
            if let Some(error) = error
                && self.off_poles(x, y)
            {
                self.sides.keep(x, y, error);
            }
        }
    }

    /// True if triangle `t` is too thin in the chart (see [`SHAPE_BOUND_SQUARED`]). Not where its shortest side runs
    /// inside the region between two points on the rim, across from one side of a polygon to another (two lanes that
    /// meet at a small angle): there the polygons decide the shape, and refining towards their corner would not end
    /// (Shewchuk's terminator). A shortest side on the rim (two samples of a lane) is refined from: the centre of the
    /// circle lies away from it.
    fn is_thin(&self, t: u32) -> bool {
        let c = self.tri.corners(t);
        let [a, b, d] = c.map(|v| self.tri.point(v));
        let Some(centre) = Vec2::circumcentre(a, b, d) else {
            return false;
        };
        let sides = [0, 1, 2].map(|i| {
            let (x, y) = Triangulation::side_ends(c, i);
            let e = self.tri.point(y) - self.tri.point(x);
            (e.dot(e), x, y)
        });
        let i = (1..3).fold(0, |m, i| {
            if compare_exact(
                sides[i].0,
                sides[m].0,
                "measures of the sides of one triangle, of which the largest is chosen; a tie keeps the first",
            ) == Ordering::Less
            {
                i
            } else {
                m
            }
        });
        let (shortest, x, y) = sides[i];
        let across = self.rim[x as usize] && self.rim[y as usize] && self.tri.side(t, i) == Side::Interior;
        let r = centre - a;
        let beyond = compare_exact(
            r.dot(r),
            SHAPE_BOUND_SQUARED * shortest,
            "a ratio of the shape against the bound of Delaunay refinement, which is the decision: a triangle at the \
             bound is well shaped",
        ) == Ordering::Greater;
        beyond && !across
    }
}

/// The length in space of the longest side of triangle `t`: not negative, and not a NaN, which the choice of the
/// largest does not take.
fn longest_side(tri: &Triangulation, points: &[Vec3], t: u32) -> f64 {
    let c = tri.corners(t);
    largest_exact(
        (0..3).map(|i| {
            let (a, b) = Triangulation::side_ends(c, i);
            points[a as usize].dist(points[b as usize])
        }),
        0.0,
        "measures of the sides of one triangle, of which the largest is chosen; a tie keeps the first",
    )
}

/// Refines the triangulation in `chart` until every triangle meets the quality and is well shaped in the chart (or
/// the mesh has [`MESH_MAX_POINTS`] points), keeping (u, v), points and normals of the new vertices; `twins` as
/// [`Twins`]. Not complete ([`Refined::complete`]) if it stopped at the limit with a triangle still too coarse;
/// complete otherwise, also where a triangle too coarse has no point to split it at (sides shorter than the parameter
/// resolution). With the points put on twin sides and the poles of all points.
///
/// The triangles are taken longest side in space first, on equal length the one with the smaller number, so that the
/// mesh is deterministic. A triangle too coarse and well shaped gets its side that misses the quality most split at
/// its middle if a side misses it; otherwise, and always for a thin one, a point at the centre of its circle
/// ([`Refinement::put_centre`]); where that point is refused, a coarse triangle has its longest side that may be split
/// split.
///
/// # Cost
/// O(points · log points); per point a few evaluations of the surface.
#[allow(clippy::too_many_arguments)]
fn refine<S: Meshed>(
    face: &S,
    quality: MeshQuality,
    chart: &Chart,
    twins: &[[(u32, u32); 2]],
    tri: &mut Triangulation,
    uvs: &mut Vec<Vec2>,
    points: &mut Vec<Vec3>,
    normals: &mut Vec<Vec3>,
) -> Refined {
    let mut copies = BTreeMap::new();
    // A pair of single vertices (a loop touching the seam) has no side to split.
    for &[one, other] in twins.iter().filter(|[one, other]| one.0 != one.1 && other.0 != other.1) {
        copies.insert(one, other);
        copies.insert((one.1, one.0), (other.1, other.0));
        copies.insert(other, one);
        copies.insert((other.1, other.0), (one.1, one.0));
    }
    let mut queue = BinaryHeap::new();
    for t in tri.triangles() {
        queue.push(Queued::new(tri, points, t));
    }
    let rim = vec![true; uvs.len()];
    let poles = uvs
        .iter()
        .map(|&uv| face.surface().pole_at(uv, LINEAR_RESOLUTION))
        .collect();
    let mut r = Refinement {
        face,
        chart,
        tri,
        uvs,
        points,
        normals,
        rim,
        poles,
        twins: copies,
        twin_points: Vec::new(),
        sides: SideErrors::default(),
        queue,
        cavity: Vec::new(),
    };
    let mut last_look = None;
    let mut complete = true;
    while let Some(Queued {
        triangle: Reverse(t),
        version,
        ..
    }) = r.queue.pop()
    {
        if !r.tri.contains(t) || r.tri.version(t) != version {
            continue;
        }
        let look = Look {
            triangle: t,
            version,
            points: r.points.len(),
        };
        if look.repeats(&mut last_look) {
            continue;
        }
        let mut measured = r.measure(t);
        let coarse = measured.is_coarse(face, quality);
        r.keep(t, &measured);
        let thin = r.is_thin(t);
        if !coarse && !thin {
            continue;
        }
        if r.points.len() >= MESH_MAX_POINTS {
            if coarse {
                complete = false;
                break;
            }
            continue;
        }
        let c = r.tri.corners(t);
        let can_split = [0, 1, 2].map(|i| r.tri.side(t, i) != Side::Fixed && r.has_middle(t, i));
        if coarse && !thin {
            // The splittable side that misses the quality most, the first of equal ones; a thin triangle gets the
            // centre of its circle below.
            let errors = [0, 1, 2].map(|i| {
                if can_split[i] {
                    measured.side_error(face, quality, i)
                } else {
                    0.0
                }
            });
            r.keep(t, &measured);
            let worst = (1..3).fold(0, |w, i| {
                if compare_exact(
                    errors[i],
                    errors[w],
                    "measures of the sides of one triangle, of which the largest is chosen; a tie keeps the first",
                ) == Ordering::Greater
                {
                    i
                } else {
                    w
                }
            });
            if misses_quality(errors[worst]) {
                r.split(t, worst);
                continue;
            }
        }
        if r.put_centre(t) {
            r.queue_again(t, version);
            continue;
        }
        if !coarse {
            continue;
        }
        let length = |i: usize| {
            let (a, b) = Triangulation::side_ends(c, i);
            r.points[a as usize].dist(r.points[b as usize])
        };
        let longest = (0..3).filter(|&i| can_split[i]).max_by(|&x, &y| {
            compare_exact(
                length(x),
                length(y),
                "measures of the sides of one triangle, of which the largest is chosen; a tie keeps the first",
            )
            .then(y.cmp(&x))
        });
        if let Some(i) = longest {
            r.split(t, i);
        }
    }
    Refined {
        complete,
        twin_points: r.twin_points,
        poles: r.poles.iter().map(|p| p.map(|(index, _)| index)).collect(),
    }
}

/// What [`foot`] found for a point of the mesh: a place of the surface and how far the point deviates from it.
///
/// Invariant: `point` is the point of the surface at `uv`, and `deviation` the distance of the point of the mesh from
/// it. Established by [`foot`].
struct Measure {
    uv: Vec2,
    point: Vec3,
    deviation: f64,
}

/// The accuracy of a foot sought for `quality`: a distance along the surface, a fraction of the chord, so that the foot
/// is found as finely as the deviation it serves is judged.
fn foot_accuracy(quality: MeshQuality) -> f64 {
    quality.chord() / TARGET_DIVISOR
}

/// How far the point `p` of the mesh deviates from the surface of `face`, and a place of the surface that stands for
/// its foot, sought from `near` (the middle in (u, v) of the corners whose chord `p` lies on).
///
/// First the coarse bound: the point at `near` lies on the surface, so its distance from `p` is an upper bound of the
/// distance from the surface. Within the chord of `quality` that settles the question: the deviation meets the quality
/// whatever the foot is, and on the usual triangle, whose middle in (u, v) lies beside the chord by far less than the
/// chord, a foot is not sought at all. Only beyond the chord is the foot sought, and then the distance is that from it.
///
/// The limit: a chord that is long against a tube of the surface may find its foot on another sheet of it, across the
/// tube, and seem finer than it is. The triangle is still refined by its other sides and the centre of its circle, so
/// that only a triangle all of whose measures find other sheets stays coarse. On an analytic surface the foot is the
/// nearest point of the whole surface ([`Surface::foot`]), so that a sheet nearer than the own one always counts.
///
/// # Parameters
/// - `face`: the face or surface the mesh approximates.
/// - `quality`: its chord decides whether the coarse bound suffices, and a fraction of it is the accuracy of the foot.
/// - `p`: the point of the mesh, in space.
/// - `near`: the (u, v) of the middle of the corners whose chord `p` lies on.
///
/// # Returns
/// A place on the surface and the distance of its point from `p`: within the chord an upper bound of the deviation,
/// at `near`; beyond it the deviation from the foot, or from the point at `near` if none is found.
///
/// # Cost
/// One evaluation of the point. Beyond the chord also a foot ([`Surface::foot`]) and the point there.
fn foot<S: Meshed>(face: &S, quality: MeshQuality, p: Vec3, near: Vec2) -> Measure {
    let point = face.point(near);
    let bound = Measure {
        uv: near,
        point,
        deviation: point.dist(p),
    };
    if !beyond_chord(bound.deviation, quality) {
        return bound;
    }
    match surface_foot(face, quality, p, near) {
        Ok(uv) => {
            let point = face.point(uv);
            Measure {
                uv,
                point,
                deviation: point.dist(p),
            }
        }
        Err(_) => bound,
    }
}

/// The normal of `face` at the foot of `p`, from what [`foot`] found: there if the place lies over `p`, along the
/// surface within the accuracy of a foot, as nearly always; otherwise at the foot, sought now.
///
/// # Cost
/// One evaluation of the normal. Where the place lies beside `p` also a foot and the normal there.
fn normal_at_foot<S: Meshed>(face: &S, quality: MeshQuality, p: Vec3, found: &Measure) -> Vec3 {
    let normal = face.normal(found.uv);
    let offset = p - found.point;
    let along = offset - normal * offset.dot(normal);
    match classify(along.length(), foot_accuracy(quality)) {
        Comparison::Less | Comparison::Within => normal,
        Comparison::Greater => surface_foot(face, quality, p, found.uv).map_or(normal, |uv| face.normal(uv)),
    }
}

/// The foot of `p` on the surface of `face`, sought from `near` to the accuracy of `quality` ([`foot_accuracy`]) over
/// the whole parameter plane but for the ends beyond which the surface is not evaluated ([`Surface::held_at_ends`]:
/// a pole of a NURBS surface, an end of the data of a blend surface).
///
/// # Errors
/// Those of [`Surface::foot`]; [`SolveError::Beyond`] where the foot lies beyond such an end, on which Newton stops
/// (or [`SolveError::NotConverged`] where it stops there before it has converged along the end): the surface has no
/// point nearer to `p` there than those it has data for.
///
/// # Cost
/// That of [`Surface::foot`], and O(1) for its region.
fn surface_foot<S: Meshed>(face: &S, quality: MeshQuality, p: Vec3, near: Vec2) -> Result<Vec2, SolveError> {
    let surface = face.surface();
    surface.foot(p, near, surface.held_at_ends(Box2::unbounded()), foot_accuracy(quality))
}

/// A triangle as the quality measures it ([`Refinement::measure`]): per corner (u, v), point and normal, per side
/// whether it lies on a lane, and the errors of the sides measured so far, in this look or an earlier one at either
/// triangle of the side. A coarse triangle ranks its sides by these measures.
///
/// Invariant: the corners run counterclockwise in (u, v), as those of the triangulation do; `side_errors[i]`, where
/// present, is [`Measured::side_error`] of side i. Established by [`Refinement::measure`] and
/// [`Measured::side_error`].
struct Measured {
    uv: [Vec2; 3],
    point: [Vec3; 3],
    normal: [Vec3; 3],
    fixed: [bool; 3],
    side_errors: [Option<f64>; 3],
}

impl Measured {
    /// True if the triangle does not meet the quality: its image deviates from the surface by more than the chord at
    /// its centre or at the middle of a side that may be split, or the normals of the triangle differ by more than the
    /// angle: those of the surface at its corners and its centre (between corners only across sides that may be split;
    /// a lane is already sampled to the quality), and that of its facet, the plane through its three points facing
    /// as the face, against the one at its centre. The facet is what is drawn: a triangle whose points lie on the
    /// surface can still be tilted against it or turned over where the map from (u, v) to space bends across it (a
    /// long triangle on a flat surface whose parameter lines curve, which deviates nowhere from it), and then covers
    /// its neighbours.
    ///
    /// The angle counts only for a triangle or a side at least as long in space as the chord. Where the normal jumps,
    /// at the apex of a cone (whose normal there depends on the direction from which it is approached), no triangle at
    /// the apex meets the angle however small it is, and the refinement would split towards the apex without end; a
    /// smaller triangle deviates from the surface by less than the chord anyway, so that a mesh of the quality needs
    /// no more. For the same reason the facet counts only for a triangle at least as wide in space as the chord (its
    /// height over its longest side): a narrower one lies within the chord of that side whichever way it faces. A
    /// triangle on a lane whose third corner lies within the sagitta of the chord of the lane is turned over wherever
    /// the lane bends away from the face, and no point put beside the lane, which is left as it is, can right it; it is
    /// no wider than the sagitta, which is within the chord. A facet without area has the angle 0 against every
    /// normal ([`Vec3::angle`]).
    ///
    /// # Cost
    /// One measure on the surface ([`foot`]) for the centre and one per side that may be split, up to the first that
    /// misses the quality; the normal at the foot of the centre ([`normal_at_foot`]), which costs as much as several of
    /// them, only where no side misses. The sides it measures are kept for the choice of the side to split.
    fn is_coarse<S: Meshed>(&mut self, face: &S, quality: MeshQuality) -> bool {
        let centre = (self.point[0] + self.point[1] + self.point[2]) * (1.0 / 3.0);
        let found = foot(
            face,
            quality,
            centre,
            (self.uv[0] + self.uv[1] + self.uv[2]) * (1.0 / 3.0),
        );
        if beyond_chord(found.deviation, quality) {
            return true;
        }
        if (0..3).any(|i| !self.fixed[i] && misses_quality(self.side_error(face, quality, i))) {
            return true;
        }
        let longest = largest_exact(
            (0..3).map(|i| self.point[i].dist(self.point[(i + 1) % 3])),
            0.0,
            "measures of the sides of one triangle, of which the largest is chosen; a tie keeps the first",
        );
        beyond_chord(longest, quality) && {
            let n_centre = normal_at_foot(face, quality, centre, &found);
            let facet = self.facet(face.uv_mirrored());
            // Twice the area over the longest side: the height of the triangle, its width across that side.
            let wide = beyond_chord(2.0 * facet.length() / longest, quality);
            self.normal.iter().any(|&n| beyond_angle(n, n_centre, quality))
                || (wide && beyond_angle(facet, n_centre, quality))
        }
    }

    /// The area vector of the facet, the plane through the three points: normal to it, as long as its area, towards
    /// the side from which the corners run counterclockwise in (u, v), or the other side if `mirrored`
    /// ([`Meshed::uv_mirrored`]), so that it points where the normal of the face does on a triangle that is not
    /// turned over. Zero where the points lie on a line.
    fn facet(&self, mirrored: bool) -> Vec3 {
        let area = Vec3::area_vector(self.point);
        if mirrored { -area } else { area }
    }

    /// How far side `i` (opposite corner i) misses the quality, as a multiple of it: the larger of the deviation of
    /// the middle of its chord from the surface over the chord, and of the angle between the normals at its ends over
    /// the angle, the angle only for a side at least as long in space as the chord (see [`Measured::is_coarse`]).
    /// Above 1 the side is too coarse.
    ///
    /// # Cost
    /// One measure on the surface ([`foot`]) where the error is not at hand, nothing otherwise.
    fn side_error<S: Meshed>(&mut self, face: &S, quality: MeshQuality, i: usize) -> f64 {
        if let Some(error) = self.side_errors[i] {
            return error;
        }
        let error = self.measure_side(face, quality, i);
        self.side_errors[i] = Some(error);
        error
    }

    /// The error of side i as [`Measured::side_error`] describes it, measured.
    fn measure_side<S: Meshed>(&self, face: &S, quality: MeshQuality, i: usize) -> f64 {
        let (x, y) = ((i + 1) % 3, (i + 2) % 3);
        let middle = (self.point[x] + self.point[y]) * 0.5;
        let deviation = foot(face, quality, middle, (self.uv[x] + self.uv[y]) * 0.5).deviation / quality.chord();
        if !beyond_chord(self.point[x].dist(self.point[y]), quality) {
            return deviation;
        }
        larger_exact(
            deviation,
            self.normal[x].angle(self.normal[y]) / quality.angle(),
            "multiples of the quality, the larger of which is the error of the side; a tie changes nothing",
        )
    }
}

/// True if the length or deviation `value` in space exceeds the chord of `quality`: [`classify`] against the chord,
/// the tolerance of the tessellation. Within the chord it meets the quality: a deviation as large as the chord is
/// allowed, and a side no longer than the chord deviates from the surface by less than it however its normals turn,
/// so the angle does not count for it (see [`Measured::is_coarse`]). Lengths and deviations are not negative.
fn beyond_chord(value: f64, quality: MeshQuality) -> bool {
    match classify(value, quality.chord()) {
        Comparison::Greater => true,
        Comparison::Less | Comparison::Within => false,
    }
}

/// True if the normals `a` and `b` differ by more than the angle of `quality`, its tolerance as for
/// [`beyond_chord`]: at the angle they meet it.
fn beyond_angle(a: Vec3, b: Vec3, quality: MeshQuality) -> bool {
    match classify(a.angle(b), quality.angle()) {
        Comparison::Greater => true,
        Comparison::Less | Comparison::Within => false,
    }
}

/// True if the error of a side, a multiple of the quality ([`Measured::side_error`]), misses the quality: above 1.
/// The quality is the bound and the decision, a side at it meets it, so the multiple compares exactly.
fn misses_quality(error: f64) -> bool {
    compare_exact(
        error,
        1.0,
        "a multiple of the quality against 1, the bound: a side at the bound meets the quality",
    ) == Ordering::Greater
}

/// The polyline of a lane from its points (mesh index, parameter and the position of the parameter among the samples of
/// the edge) in the direction of travel.
fn mesh_edge(lane: LaneRef<'_>, flat: &[(u32, f64, u32)]) -> MeshEdge {
    let edge = lane.edge();
    let mut tangents = Vec::with_capacity(flat.len());
    let mut curvatures = Vec::with_capacity(flat.len());
    for &(_, t, _) in flat {
        tangents.push(lane.tangent(t).normalized().unwrap_or(Vec3::ZERO));
        let d = edge.curve().derivatives(t, 2);
        curvatures.push(d.curvature().unwrap_or(Vec3::ZERO));
    }
    MeshEdge {
        edge: edge.id(),
        indices: flat.iter().map(|&(i, _, _)| i).collect(),
        samples: flat.iter().map(|&(_, _, k)| k).collect(),
        tangents,
        curvatures,
    }
}

#[cfg(test)]
mod tests {
    use std::f64::consts::{FRAC_1_SQRT_2, FRAC_PI_2, TAU};

    use pm_geometry::{Cone, Cylinder, Frame, KnotVector, NurbsSurface, Sphere, Torus};
    use pm_numerics::{Newton, parameter_resolution_at};

    use super::*;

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

    /// The general measure the coarse bound spares: the foot by Newton from `near`, or `near` where none is found.
    fn deviation_by_newton(surface: &Surface, quality: MeshQuality, p: Vec3, near: Vec2) -> f64 {
        let first = surface.derivatives(near.x, near.y, 1);
        let scale = first.at(1, 0).length().max(first.at(0, 1).length());
        let solved = Newton::solve(
            |x: &[f64; 2]| surface.derivatives(x[0], x[1], 2).squared_distance_derivatives(p),
            [near.x, near.y],
            [f64::NEG_INFINITY; 2],
            [f64::INFINITY; 2],
            scale * foot_accuracy(quality),
        );
        let at = solved.map_or(near, |x| Vec2::new(x[0], x[1]));
        surface.eval(at.x, at.y).dist(p)
    }

    #[test]
    fn the_queue_takes_the_longest_side_first_and_of_equal_ones_the_smaller_number() {
        // A square of side 2 and one of side 1 apart from it: two triangles with a diagonal each.
        let square = |at: f64, size: f64| Polygon {
            points: [(0.0, 0.0), (size, 0.0), (size, size), (0.0, size)]
                .map(|(x, y)| Vec2::new(at + x, y))
                .to_vec(),
            splittable: vec![true; 4],
        };
        let tri = Triangulation::new(&[square(0.0, 2.0), square(5.0, 1.0)]).expect("apart");
        let points: Vec<Vec3> = tri.points().iter().map(|p| Vec3::new(p.x, p.y, 0.0)).collect();
        let mut queue: BinaryHeap<Queued> = tri.triangles().map(|t| Queued::new(&tri, &points, t)).collect();
        let mut taken = Vec::new();
        while let Some(q) = queue.pop() {
            taken.push((longest_side(&tri, &points, q.triangle.0), q.triangle.0));
        }
        // The general comparison on the lengths themselves.
        let mut expected: Vec<(f64, u32)> = tri.triangles().map(|t| (longest_side(&tri, &points, t), t)).collect();
        expected.sort_by(|a, b| b.0.total_cmp(&a.0).then(a.1.cmp(&b.1)));
        assert_eq!(taken, expected);
        assert_eq!(taken.len(), 4);
        assert!(taken[0].0 > taken[2].0);
    }

    /// The triangle with the corners `uv` on `surface`, no side on a lane, nothing measured yet.
    fn measured(surface: &Surface, uv: [Vec2; 3]) -> Measured {
        Measured {
            uv,
            point: uv.map(|p| Meshed::point(surface, p)),
            normal: uv.map(|p| Meshed::normal(surface, p)),
            fixed: [false; 3],
            side_errors: [None; 3],
        }
    }

    /// Triangles over `measured_surfaces`, from fine to several steps of the quality, both ways round.
    fn measured_triangles() -> Vec<(Surface, [Vec2; 3])> {
        let mut triangles = Vec::new();
        for (surface, region) in measured_surfaces() {
            let across = (region.max - region.min) * (1.0 / 8.0);
            for i in 0..8 {
                for j in 0..8 {
                    let a = region.min + Vec2::new(across.x * i as f64, across.y * j as f64);
                    for span in [0.02, 0.1, 0.4, 1.2] {
                        let b = region.held(a + Vec2::new(span, 0.1 * span));
                        let c = region.held(a + Vec2::new(0.3 * span, span));
                        triangles.push((surface.clone(), [a, b, c]));
                        triangles.push((surface.clone(), [a, c, b]));
                    }
                }
            }
        }
        triangles
    }

    #[test]
    fn a_triangle_is_coarse_if_its_centre_a_side_the_normal_at_its_centre_or_its_facet_misses() {
        let quality = MeshQuality::new(0.0625, 0.2);
        let mut seen = [0; 2];
        for (surface, uv) in measured_triangles() {
            let mut triangle = measured(&surface, uv);
            // The general case: every criterion evaluated, none spared by another.
            let centre = (triangle.point[0] + triangle.point[1] + triangle.point[2]) * (1.0 / 3.0);
            let found = foot(&surface, quality, centre, (uv[0] + uv[1] + uv[2]) * (1.0 / 3.0));
            let off = beyond_chord(found.deviation, quality);
            let sides = [0, 1, 2].map(|i| misses_quality(triangle.measure_side(&surface, quality, i)));
            let n_centre = normal_at_foot(&surface, quality, centre, &found);
            let long = (0..3).any(|i| beyond_chord(triangle.point[i].dist(triangle.point[(i + 1) % 3]), quality));
            let [a, b, c] = triangle.point;
            let facet = (b - a).cross(c - a);
            let longest = [a.dist(b), b.dist(c), c.dist(a)].into_iter().fold(0.0, f64::max);
            let wide = beyond_chord(facet.length() / longest, quality);
            let bent = long
                && (triangle.normal.iter().any(|&n| beyond_angle(n, n_centre, quality))
                    || (wide && beyond_angle(facet, n_centre, quality)));
            let coarse = off || sides.contains(&true) || bent;
            assert_eq!(triangle.is_coarse(&surface, quality), coarse, "{uv:?} on {surface:?}");
            seen[usize::from(coarse)] += 1;
        }
        assert!(seen[0] > 0 && seen[1] > 0, "both outcomes occur: {seen:?}");
    }

    /// A flat quarter of an annulus around the z axis from radius 1 (v = 0) to 10 (v = 1), u along the quarter turn
    /// from the x axis to the y axis: rational quadratic in u, linear in v. Its parameter lines in u are arcs, so a
    /// triangle long in u has its points on the surface and its facet in its plane, but not the shape it has in (u, v).
    fn flat_annulus() -> Surface {
        let u = Arc::new(KnotVector::new(2, vec![0.0, 0.0, 0.0, 1.0, 1.0, 1.0], false).expect("one quadratic span"));
        let v = Arc::new(KnotVector::new(1, vec![0.0, 0.0, 1.0, 1.0], false).expect("one linear span"));
        let mut points = Vec::new();
        let mut weights = Vec::new();
        for (corner, weight) in [((1.0, 0.0), 1.0), ((1.0, 1.0), FRAC_1_SQRT_2), ((0.0, 1.0), 1.0)] {
            for radius in [1.0, 10.0] {
                points.push(Vec3::new(corner.0 * radius, corner.1 * radius, 0.0));
                weights.push(weight);
            }
        }
        Surface::Nurbs(Arc::new(
            NurbsSurface::new(u, v, points, weights).expect("a regular quarter annulus"),
        ))
    }

    #[test]
    fn a_triangle_whose_facet_turns_over_against_the_surface_is_coarse_though_it_lies_in_it() {
        let quality = MeshQuality::new(0.03125, 0.2);
        let surface = flat_annulus();
        // Two corners on the inner arc, a lane between them, and the third a little way out at the end of the quarter
        // turn: counterclockwise in (u, v), but the inner arc bends so far between them that the third corner lies on
        // the other side of the line through the first two in space.
        let inner = [Vec2::new(0.0, 0.0), Vec2::new(0.3, 0.0)];
        let over = measured(&surface, [inner[0], inner[1], Vec2::new(1.0, 0.15)]);
        // The same two corners with the third straight out from them: the triangle the right way round.
        let along = measured(&surface, [inner[0], inner[1], Vec2::new(0.15, 0.5)]);
        for (mut triangle, turned) in [(over, true), (along, false)] {
            triangle.fixed[2] = true;
            let uv = triangle.uv;
            let [a, b, c] = triangle.point;
            let facet = (b - a).cross(c - a);
            let n = Meshed::normal(&surface, uv[0]);
            assert_eq!(facet.dot(n) < 0.0, turned, "{uv:?}");
            let longest = [a.dist(b), b.dist(c), c.dist(a)].into_iter().fold(0.0, f64::max);
            assert!(
                beyond_chord(facet.length() / longest, quality),
                "wider than the chord: {uv:?}"
            );
            // Every measure but the facet is met: the centre and the middles of the sides off the lane lie in the
            // plane of the surface, all its normals are one.
            let centre = (a + b + c) * (1.0 / 3.0);
            let found = foot(&surface, quality, centre, (uv[0] + uv[1] + uv[2]) * (1.0 / 3.0));
            assert!(!beyond_chord(found.deviation, quality), "{uv:?}");
            for i in 0..2 {
                assert!(!misses_quality(triangle.measure_side(&surface, quality, i)), "{uv:?}");
            }
            for normal in triangle.normal {
                assert!(!beyond_angle(normal, n, quality), "{uv:?}");
            }
            assert_eq!(triangle.is_coarse(&surface, quality), turned, "{uv:?}");
        }
    }

    #[test]
    fn a_side_has_the_same_error_from_both_its_triangles_in_every_bit() {
        // The side from b to c of one triangle runs from c to b in the other, which has another corner across.
        let quality = MeshQuality::new(0.0625, 0.2);
        for (surface, [a, b, c]) in measured_triangles() {
            let one = measured(&surface, [a, b, c]).measure_side(&surface, quality, 0);
            let across = b + c - a;
            let other = measured(&surface, [across, c, b]).measure_side(&surface, quality, 0);
            assert_eq!(one.to_bits(), other.to_bits(), "{b:?} to {c:?} on {surface:?}");
        }
    }

    #[test]
    fn a_side_error_is_kept_once_and_found_from_either_end() {
        let mut sides = SideErrors::default();
        assert_eq!(sides.get(0, 1), None);
        // Several sides with one newer end, and one beyond it.
        for (x, y, error) in [(0, 5, 0.5), (5, 3, 1.5), (4, 5, 2.5), (9, 1, 3.5)] {
            sides.keep(x, y, error);
        }
        sides.keep(5, 0, 7.0);
        for (x, y, error) in [(0, 5, 0.5), (3, 5, 1.5), (5, 4, 2.5), (1, 9, 3.5)] {
            assert_eq!(sides.get(x, y), Some(error));
            assert_eq!(sides.get(y, x), Some(error));
        }
        for (x, y) in [(1, 5), (0, 9), (0, 3), (2, 100)] {
            assert_eq!(sides.get(x, y), None);
        }
        assert_eq!(sides.sides.len(), 4);
    }

    /// Surfaces with what the bound has to get right: a pole, an apex, a tube.
    fn measured_surfaces() -> Vec<(Surface, Box2)> {
        let frame = Frame::new(Vec3::new(1.0, -2.0, 0.5), Vec3::new(0.2, 0.3, 1.0), Vec3::X).expect("not parallel");
        let cone = Cone::new(frame, 1.0, 0.5);
        let around = |v0: f64, v1: f64| Box2::new(Vec2::new(0.3, v0), Vec2::new(0.3 + TAU, v1));
        vec![
            (Surface::Sphere(Sphere::new(frame, 10.0)), around(-FRAC_PI_2, FRAC_PI_2)),
            (Surface::Cone(cone), around(cone.apex_v(), 4.0)),
            (Surface::Torus(Torus::new(frame, 12.0, 2.0)), around(-3.0, 3.0)),
            (Surface::Cylinder(Cylinder::new(frame, 3.0)), around(-2.0, 2.0)),
        ]
    }

    #[test]
    fn the_coarse_bound_decides_as_the_foot_does_and_never_below_it() {
        let quality = MeshQuality::new(0.0625, 0.2);
        // Chords from fine to several steps of the quality, at every height, down to the pole and the apex.
        let spans = [0.02, 0.1, 0.4, 1.2];
        let (mut spared, mut sought) = (0, 0);
        for (surface, region) in measured_surfaces() {
            for i in 0..=20 {
                for j in 0..=20 {
                    let across = (region.max - region.min) * (1.0 / 20.0);
                    let a = region.min + Vec2::new(across.x * i as f64, across.y * j as f64);
                    for span in spans {
                        for along in [Vec2::new(span, 0.0), Vec2::new(0.0, span), Vec2::new(span, span)] {
                            let b = region.held(a + along);
                            let p = (surface.eval(a.x, a.y) + surface.eval(b.x, b.y)) * 0.5;
                            let near = (a + b) * 0.5;
                            let bound = foot(&surface, quality, p, near).deviation;
                            let general = deviation_by_newton(&surface, quality, p, near);
                            assert_eq!(
                                beyond_chord(bound, quality),
                                beyond_chord(general, quality),
                                "{bound} against {general} at {near:?} on {surface:?}"
                            );
                            let at_near = surface.eval(near.x, near.y).dist(p);
                            if beyond_chord(at_near, quality) {
                                sought += 1;
                            } else {
                                spared += 1;
                                assert!(bound >= general - 1e-9, "{bound} below {general} at {near:?}");
                            }
                        }
                    }
                }
            }
        }
        assert!(
            spared > 0 && sought > 0,
            "both ways are taken: {spared} spared, {sought} sought"
        );
    }

    #[test]
    fn the_normal_at_the_foot_does_not_depend_on_the_place_the_bound_took() {
        let quality = MeshQuality::new(0.0625, 0.2);
        let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
        let sphere = Surface::Sphere(Sphere::new(frame, 10.0));
        // A place within the chord of the point: over it, its own normal stands; beside it by more than the accuracy of
        // a foot, the normal is that at the foot, as the foot that is sought gives it.
        let at = Vec2::new(0.4, 0.3);
        let over = sphere.eval(at.x, at.y) + SurfaceEval::normal(&sphere, at.x, at.y) * (0.5 * quality.chord());
        let beside = Vec2::new(at.x + 0.005, at.y);
        assert!(sphere.eval(beside.x, beside.y).dist(over) < quality.chord());
        let n = SurfaceEval::normal(&sphere, at.x, at.y);
        for place in [at, beside] {
            let found = foot(&sphere, quality, over, place);
            assert_eq!(found.uv, place, "the bound accepts both places");
            let normal = normal_at_foot(&sphere, quality, over, &found);
            assert!(normal.angle(n) < 1e-3, "{normal:?} against {n:?}");
        }
        // The place itself would be off by more than the accuracy of the normal above.
        assert!(SurfaceEval::normal(&sphere, beside.x, beside.y).angle(n) > 3e-3);
    }

    #[test]
    fn a_foot_beyond_the_end_of_the_data_of_a_blend_surface_is_not_found_and_nothing_is_evaluated_there() {
        // The round of a box edge over [0, 10], its data ending there: a point of the mesh 5 beyond the end along the
        // edge, sought from a place 0.1 before it. The first step of Newton leaves the data, where the surface has no
        // points; held at the end it finds no foot, and the place it started from stands for it, as wherever a foot is
        // not found. On the surface extended over the point, the foot lies beyond that end, where the point is.
        use crate::tests::box_round;
        let quality = MeshQuality::new(0.0625, 0.2);
        let round = box_round();
        let Surface::Blend(data) = &round else {
            unreachable!("the round of a box edge is a blend surface")
        };
        let extended = Surface::Blend(Arc::new(data.extended(0.0, 20.0)));
        let near = Vec2::new(9.9, 0.3);
        let p = round.eval(10.0, near.y) + Vec3::X * 5.0;
        assert_eq!(
            surface_foot(&round, quality, p, near),
            Err(SolveError::Beyond),
            "no foot within the data"
        );
        let held = foot(&round, quality, p, near);
        assert_eq!(held.uv, near, "the place of the start stands for the foot");
        assert_eq!(held.deviation, round.eval(near.x, near.y).dist(p));
        let free = foot(&extended, quality, p, near);
        assert!((free.uv.x - 15.0).abs() < foot_accuracy(quality), "{:?}", free.uv);
        assert!(free.deviation < foot_accuracy(quality));
        // The normal at the foot is sought the same way, and is that of the place where no foot is found.
        let normal = normal_at_foot(&round, quality, p, &held);
        assert_eq!(normal, SurfaceEval::normal(&round, near.x, near.y));
    }

    #[test]
    fn a_mesh_up_to_a_pole_and_an_apex_stays_within_the_chord() {
        let quality = MeshQuality::new(0.0625, 0.2);
        for (surface, region) in measured_surfaces() {
            let patch = mesh_patch(&surface, region, quality);
            for corners in patch.triangles.as_chunks::<3>().0 {
                let [a, b, c] = corners.map(|i| patch.points[i as usize]);
                for p in [(a + b + c) * (1.0 / 3.0), (a + b) * 0.5, (b + c) * 0.5, (c + a) * 0.5] {
                    let near = surface.uv_of(p, Vec2::ZERO).expect("analytic");
                    let deviation = surface.eval(near.x, near.y).dist(p);
                    assert!(deviation <= quality.chord(), "{deviation} at {p:?} on {surface:?}");
                }
            }
        }
    }

    #[test]
    fn a_look_repeats_only_with_the_same_triangle_version_and_points() {
        let first = Look {
            triangle: 4,
            version: 2,
            points: 10,
        };
        let mut last = None;
        assert!(!first.repeats(&mut last), "the first look is new");
        assert!(first.repeats(&mut last), "nothing changed since");
        let others = [
            Look { triangle: 5, ..first },
            Look { version: 3, ..first },
            Look { points: 11, ..first },
        ];
        for other in others {
            assert!(!other.repeats(&mut last), "{} points", other.points);
            assert!(!first.repeats(&mut last), "the last look is the one that counts");
        }
    }

    #[test]
    fn a_line_crosses_a_winding_loop_once_beside_its_notch_and_thrice_through_it() {
        let loop_ = notched();
        assert_eq!(crossings(&loop_, 0, 5.0, TAU, false), Some(1));
        assert_eq!(crossings(&loop_, 0, 2.7, TAU, false), Some(3));
        // Along the lane at u = 3, and through the corner at u = 2 where the loop turns back: neither is a seam.
        assert_eq!(crossings(&loop_, 0, 3.0, TAU, false), None);
        assert_eq!(crossings(&loop_, 0, 2.0, TAU, false), None);
        // At the start, where the loop crosses the line.
        assert_eq!(crossings(&loop_, 0, 1.0, TAU, false), Some(1));
    }

    #[test]
    fn a_step_along_the_line_at_the_end_of_the_cycle_is_no_crossing_unless_allowed() {
        // Along the rim from u = 0.9 to 2π + 0.9 and down a step at its end: the step lies on the line u = 0.9, its
        // two ends merge into one coordinate.
        let stepped: Vec<Vec2> = [
            (0.9, 0.0),
            (3.0, 0.0),
            (TAU, 0.0),
            (TAU, 20.0),
            (TAU + 0.9, 20.0),
            (TAU + 0.9, 0.0),
        ]
        .map(|(u, v)| Vec2::new(u, v))
        .to_vec();
        assert_eq!(crossings(&stepped, 0, 0.9, TAU, false), None);
        assert_eq!(crossings(&stepped, 0, 0.9, TAU, true), Some(1));
        assert_eq!(crossings(&stepped, 0, 2.0, TAU, false), Some(1));
    }

    #[test]
    fn the_seam_moves_out_of_a_notch_and_a_hole() {
        let hole: Vec<Vec2> = [(4.0, 1.0), (4.5, 1.0), (4.5, 2.0), (4.0, 2.0), (4.0, 1.0)]
            .map(|(u, v)| Vec2::new(u, v))
            .to_vec();
        let polylines: [LoopLine; 2] = [line(vec![notched()], true), line(vec![hole], false)];
        assert_eq!(
            seam_line(1.0, &polylines, 0, TAU),
            Some((1.0, 1)),
            "the preferred line is a seam"
        );
        let (a, crossed) = seam_line(2.7, &polylines, 0, TAU).expect("a seam");
        assert_eq!(crossed, 1, "the winding loop once, the hole not");
        assert!(
            polylines
                .iter()
                .all(|l| crossings(&l.lanes[0], 0, a, TAU, false) == Some(usize::from(l.winding))),
            "{a}"
        );
        assert!(!(2.0..=3.0).contains(&a) && !(4.0..=4.5).contains(&a));
    }

    #[test]
    fn a_lune_crossed_only_along_its_poles_has_its_seam_along_a_meridian() {
        // Down the meridian u = 0 and up u = 4, joined along the poles, where the polylines do not say that a side
        // between them lies on a pole: every line between crosses it only where no lane is.
        let half = std::f64::consts::FRAC_PI_2;
        let down = vec![Vec2::new(0.0, half), Vec2::new(0.0, 0.0), Vec2::new(0.0, -half)];
        let up = vec![Vec2::new(4.0, -half), Vec2::new(4.0, 0.0), Vec2::new(4.0, half)];
        let polylines: [LoopLine; 1] = [line(vec![down, up], true)];
        let (a, _) = seam_line(2.0, &polylines, 0, TAU).expect("a seam along a meridian");
        let line = a.rem_euclid(TAU);
        assert!(
            same_parameter(line, 0.0) || same_parameter(line, TAU) || line == 4.0,
            "{a}"
        );
    }

    #[test]
    fn a_winding_loop_that_closes_along_a_pole_is_crossed_there_as_along_a_lane() {
        // Up from the south pole at u = 1, along the equator to u = 2 and down to the pole again: the lanes cover a
        // sixth of the turn, and the loop closes along the pole from u = 2 to 1 + 2π. The general case writes that side
        // as points of a lane.
        let half = std::f64::consts::FRAC_PI_2;
        let lanes = vec![
            vec![Vec2::new(1.0, -half), Vec2::new(1.0, 0.0)],
            vec![Vec2::new(1.0, 0.0), Vec2::new(2.0, 0.0)],
            vec![Vec2::new(2.0, 0.0), Vec2::new(2.0, -half)],
        ];
        let closing = Vec2::new(1.0 + TAU, -half);
        let at_pole = LoopLine {
            lanes: lanes.clone(),
            winding: true,
            poles: vec![false, false, true],
            closing,
        };
        let mut written = lanes;
        written[2].push(closing);
        let lines = [at_pole, line(written, true)];
        let joined = joined_polylines(&lines);
        for a in [1.5, 4.0, 1.0, 2.0] {
            assert_eq!(
                crossings(&joined[0], 0, a, TAU, false),
                crossings(&joined[1], 0, a, TAU, false),
                "the line at {a}"
            );
        }
        assert_eq!(crossings(&joined[0], 0, 4.0, TAU, false), Some(1));
        assert_eq!(
            seam_line(4.0, &lines[..1], 0, TAU),
            Some((4.0, 1)),
            "the side along the pole is crossed once"
        );
    }

    #[test]
    fn a_band_between_two_loops_through_the_poles_has_its_seam_across_a_side_along_a_pole() {
        // The band of a sphere between a loop through the south pole, whose lanes cover u in [1, 4] and which runs
        // along the pole from 4 on to 1 + 2π, and one through the north pole, whose lanes cover [4, 1 + 2π]: no line
        // meets both on a lane, the line at 5 meets the lower one on its side along the south pole.
        let half = std::f64::consts::FRAC_PI_2;
        let lower = LoopLine {
            lanes: vec![
                vec![Vec2::new(1.0, -0.4), Vec2::new(2.5, -1.0), Vec2::new(4.0, -half)],
                vec![Vec2::new(1.0 + TAU, -half), Vec2::new(1.0 + TAU, -0.4)],
            ],
            winding: true,
            poles: vec![true, false],
            closing: Vec2::new(1.0 + TAU, -0.4),
        };
        let upper = LoopLine {
            lanes: vec![
                vec![Vec2::new(1.0 + TAU, 0.4), Vec2::new(5.0, 1.0), Vec2::new(4.0, half)],
                vec![Vec2::new(1.0, half), Vec2::new(1.0, 0.4)],
            ],
            winding: true,
            poles: vec![true, false],
            closing: Vec2::new(1.0, 0.4),
        };
        let polylines = [lower, upper];
        let (a, _) = seam_line(5.0, &polylines, 0, TAU).expect("a seam");
        assert_eq!(
            a, 5.0,
            "the preferred line crosses the lower loop along the pole, the upper on a lane"
        );
        let without: [LoopLine; 2] = polylines.map(|l| LoopLine {
            poles: vec![false, false],
            ..l
        });
        let (along, _) = seam_line(5.0, &without, 0, TAU).expect("a seam through a pole");
        let along = along.rem_euclid(TAU);
        assert!(
            same_parameter(along, 1.0) || same_parameter(along, 4.0),
            "only through a pole: {along}"
        );
    }

    #[test]
    fn a_seam_crosses_the_windows_that_cover_the_whole_turn() {
        let window = |u0: f64, u1: f64, v0: f64, v1: f64| {
            let corners = [(u0, v0), (u1, v0), (u1, v1), (u0, v1), (u0, v0)].map(|(u, v)| Vec2::new(u, v));
            line(vec![corners.to_vec()], false)
        };
        let border = |v: f64| {
            let points = (0..=8).map(|k| Vec2::new(0.1 + f64::from(k) * TAU / 8.0, v)).collect();
            line(vec![points], true)
        };
        // Two rows, each covering more than half of the turn, overlapping at both of its ends.
        let polylines = [
            border(0.0),
            border(10.0),
            window(0.5, 3.5, 2.0, 4.0),
            window(3.0, 6.0, 6.0, 8.0),
            window(5.5, 7.0, 2.0, 4.0),
        ];
        // No line is free: the fewest crossings are both borders once and one window twice.
        let (a, crossed) = seam_line(0.5, &polylines, 0, TAU).expect("a line through one window");
        assert_eq!(crossed, 4);
        let closed: usize = polylines[2..]
            .iter()
            .map(|l| crossings(&l.lanes[0], 0, a, TAU, false).expect("no point on the line"))
            .sum();
        assert_eq!(closed, 2, "the line {a} crosses one window, twice");
        let free = [border(0.0), border(10.0), window(1.0, 2.0, 2.0, 4.0)];
        assert_eq!(seam_line(0.5, &free, 0, TAU), Some((0.5, 2)));
    }

    #[test]
    fn a_winding_loop_that_every_line_crosses_three_times_gets_a_seam_through_it() {
        // The upper loop of a band on a cylinder whose groove runs out across it: along the top from u = 6 back to 3,
        // down a turn and a half of a helix forwards, and back up across more than a turn to where it began a period
        // before. It winds once backwards, and every line across the strip crosses it three or five times.
        let lower = line(
            vec![
                (0..=8)
                    .map(|k| Vec2::new(0.1 + f64::from(k) * TAU / 8.0, 0.0))
                    .collect(),
            ],
            true,
        );
        let groove: Vec<Vec2> = [
            (6.0, 10.0),
            (3.0, 10.0),
            (3.0 + 0.5 * TAU, 8.0),
            (3.0 + TAU, 6.0),
            (3.0 + 1.5 * TAU, 4.0),
            (3.5 + 1.5 * TAU, 4.0),
            (4.0 + 0.5 * TAU, 7.0),
            (5.0, 9.0),
            (6.0 - TAU, 10.0),
        ]
        .map(|(u, v)| Vec2::new(u, v))
        .to_vec();
        let polylines = [lower, line(vec![groove.clone()], true)];
        for preferred in [0.5, 2.0, 4.5] {
            let (a, crossed) = seam_line(preferred, &polylines, 0, TAU).expect("a seam");
            let through = crossings(&groove, 0, a, TAU, false).expect("no point on the line");
            assert_eq!(through % 2, 1, "an odd number of times, at {a}");
            assert!(through >= 3, "no line crosses the groove once: {through} at {a}");
            assert_eq!(crossed, 1 + through, "the lower loop once");
        }
    }

    /// A run of `points` between the points of the seam `from` and `to`, belonging to no chain.
    fn run(points: &[(f64, f64)], from: usize, to: usize) -> SeamRun {
        SeamRun {
            points: points.iter().map(|&(u, v)| Vec2::new(u, v)).collect(),
            splittable: vec![false; points.len()],
            chain: None,
            from,
            to,
        }
    }

    #[test]
    fn the_runs_of_a_band_join_across_the_seam_around_a_window() {
        let p = 10.0;
        // Along u (seam at u = 0 and its copy at u = 10): the bottom, the top and a window cut by the seam at v = 1 and
        // v = 2, which reaches from the copy down to u = 8 and from the seam up to u = 1.
        let runs = [
            run(&[(0.0, 0.0), (10.0, 0.0)], 0, 0),
            run(&[(10.0, 3.0), (0.0, 3.0)], 1, 1),
            run(&[(0.0, 2.0), (1.0, 2.0), (1.0, 1.0), (0.0, 1.0)], 2, 3),
            run(&[(10.0, 1.0), (8.0, 1.0), (8.0, 2.0), (10.0, 2.0)], 3, 2),
        ];
        let mut polygons = Vec::new();
        let mut places = Vec::new();
        let mut twins = Vec::new();
        sew_runs(&runs, 0, 0.0, p, &mut polygons, &mut places, &mut twins).expect("the runs alternate");
        assert_eq!(polygons.len(), 1, "the window is part of the boundary");
        let expected = [
            (0.0, 0.0),
            (10.0, 0.0),
            (10.0, 1.0),
            (8.0, 1.0),
            (8.0, 2.0),
            (10.0, 2.0),
            (10.0, 3.0),
            (0.0, 3.0),
            (0.0, 2.0),
            (1.0, 2.0),
            (1.0, 1.0),
            (0.0, 1.0),
        ]
        .map(|(u, v)| Vec2::new(u, v));
        assert_eq!(polygons[0].points, expected);
        // Below and above the window the sides along the copy are those along the seam.
        assert_eq!(twins.len(), 2);
        for [(_, a, b), (_, c, e)] in &twins {
            let points = &polygons[0].points;
            assert_eq!(points[*a].x, 10.0);
            assert_eq!(points[*c].x, 0.0);
            assert_eq!(points[*a].y, points[*c].y, "{a} is a copy of {c}");
            assert_eq!(points[*b].y, points[*e].y, "{b} is a copy of {e}");
        }
    }

    #[test]
    fn the_runs_of_a_band_across_v_run_the_other_way_along_the_seam() {
        // A band across v, with its seam at v = 0 and its copy at v = -10: the same window in the other direction.
        let runs = [
            run(&[(0.0, 0.0), (0.0, -10.0)], 0, 0),
            run(&[(3.0, -10.0), (3.0, 0.0)], 1, 1),
            run(&[(2.0, 0.0), (2.0, -1.0), (1.0, -1.0), (1.0, 0.0)], 3, 2),
            run(&[(1.0, -10.0), (1.0, -8.0), (2.0, -8.0), (2.0, -10.0)], 2, 3),
        ];
        let mut polygons = Vec::new();
        let mut twins = Vec::new();
        sew_runs(&runs, 1, 0.0, 10.0, &mut polygons, &mut Vec::new(), &mut twins).expect("the runs alternate");
        assert_eq!(polygons.len(), 1);
        assert_eq!(polygons[0].points.len(), 12);
        assert_eq!(twins.len(), 2);
    }

    #[test]
    fn a_slit_across_the_seam_departs_from_it_and_arrives_back_at_one_place_after_the_band_below() {
        // A band along u (seam at u = 0, its copy at u = 10) with a slit wider than the period: cut at the seam, it
        // runs from the copy at v = 1.5 in to u = 3 and back, and from the seam at v = 1.5 in to u = 8 and back. Each
        // departs and arrives at one place, which the boundary reaches along the seam after the band below.
        let runs = [
            run(&[(0.0, 0.0), (10.0, 0.0)], 0, 0),
            run(&[(10.0, 3.0), (0.0, 3.0)], 1, 1),
            run(&[(10.0, 1.5), (3.0, 1.0), (10.0, 1.5)], 2, 2),
            run(&[(0.0, 1.5), (8.0, 2.2), (0.0, 1.5)], 2, 2),
        ];
        let mut polygons = Vec::new();
        let mut twins = Vec::new();
        sew_runs(&runs, 0, 0.0, 10.0, &mut polygons, &mut Vec::new(), &mut twins).expect("the runs alternate");
        assert_eq!(polygons.len(), 1);
        let expected = [
            (0.0, 0.0),
            (10.0, 0.0),
            (10.0, 1.5),
            (3.0, 1.0),
            (10.0, 1.5),
            (10.0, 3.0),
            (0.0, 3.0),
            (0.0, 1.5),
            (8.0, 2.2),
            (0.0, 1.5),
        ]
        .map(|(u, v)| Vec2::new(u, v));
        assert_eq!(polygons[0].points, expected);
        // Below and above the slit the sides along the copy are those along the seam.
        assert_eq!(twins.len(), 2);
    }

    #[test]
    fn arrivals_and_departures_out_of_order_are_a_crossing() {
        // The window's crossings of the copy lie apart from those of the seam, so a departure follows a departure.
        let runs = [
            run(&[(0.0, 0.0), (10.0, 0.0)], 0, 0),
            run(&[(10.0, 3.0), (0.0, 3.0)], 1, 1),
            run(&[(10.0, 1.0), (0.0, 2.0)], 2, 3),
        ];
        let result = sew_runs(&runs, 0, 0.0, 10.0, &mut Vec::new(), &mut Vec::new(), &mut Vec::new());
        assert_eq!(result, Err(TriangulationError::Crossing));
    }

    #[test]
    fn a_piece_goes_into_the_period_it_leaves_its_line_into_also_past_a_sample_beside_the_line() {
        // A chain once around a strip of the period 10 whose seam lies at u = δ, a tenth of the parameter resolution
        // at the line: a sample on the line at its start and at its copy, and in the special case one more sample
        // just before the copy, at u = 10, on which the cut lies within the resolution. The side from it to the copy
        // lies within the resolution of the line, and the piece goes into the period it leaves the line into: the
        // same as the general case, the chain without that sample cut at its start.
        let delta = parameter_resolution_at(10.0) / 10.0;
        let at = |u: f64| ChainPoint {
            uv: Vec2::new(u, 1.0),
            pole_side: false,
        };
        let chain_of = |us: &[f64]| Chain {
            points: us.iter().map(|&u| at(u)).collect(),
            places: vec![(0, (0..us.len()).map(|i| vec![i]).collect())],
            winding: 1,
            pieces: Vec::new(),
        };
        let mut special = chain_of(&[delta, 3.0, 6.0, 10.0, 10.0 + delta]);
        cut_chain(&mut special, vec![3], 0, delta, 10.0);
        let mut general = chain_of(&[delta, 3.0, 6.0, 10.0 + delta]);
        cut_chain(&mut general, vec![0], 0, delta, 10.0);
        let us = |c: &Chain| c.points.iter().map(|q| q.uv.x).collect::<Vec<f64>>();
        assert_eq!(us(&general), vec![delta, 3.0, 6.0, 10.0 + delta]);
        let expected = [0.0, delta, 3.0, 6.0, 10.0];
        assert!(
            us(&special).len() == expected.len()
                && us(&special).iter().zip(expected).all(|(&u, e)| (u - e).abs() < 1e-14),
            "{:?}",
            us(&special)
        );
        // Both lie in the period of the strip, up to the resolution at its lines.
        let resolution = parameter_resolution_at(10.0);
        for c in [&special, &general] {
            assert!(
                us(c)
                    .iter()
                    .all(|&u| (delta - resolution..=10.0 + delta + resolution).contains(&u)),
                "{:?} lies in the period of the strip",
                us(c)
            );
        }
    }

    #[test]
    fn a_closed_chain_is_cut_into_pieces_on_both_sides_of_the_seam() {
        // A square window around the seam line u = 0, placed from u = 9 to u = 11 with the period 10, sampled so that
        // the samples 1 and 5 (of the chain 9, 10, 11 on v = 1 and back on v = 2) lie on the seam.
        let at = |u: f64, v: f64| ChainPoint {
            uv: Vec2::new(u, v),
            pole_side: false,
        };
        let points = vec![
            at(9.0, 1.0),
            at(10.0, 1.0),
            at(11.0, 1.0),
            at(11.0, 2.0),
            at(10.0, 2.0),
            at(9.0, 2.0),
            at(9.0, 1.0),
        ];
        let mut chain = Chain {
            points,
            places: vec![(0, (0..7).map(|i| vec![i]).collect())],
            winding: 0,
            pieces: Vec::new(),
        };
        cut_chain(&mut chain, vec![1, 4], 0, 0.0, 10.0);
        assert_eq!(chain.pieces, vec![(0, 3), (4, 7)]);
        let uv: Vec<(f64, f64)> = chain.points.iter().map(|q| (q.uv.x, q.uv.y)).collect();
        assert_eq!(
            uv,
            vec![
                (0.0, 1.0),
                (1.0, 1.0),
                (1.0, 2.0),
                (0.0, 2.0),
                (10.0, 2.0),
                (9.0, 2.0),
                (9.0, 1.0),
                (10.0, 1.0),
            ]
        );
        let (_, params) = &chain.places[0];
        assert_eq!(params[1], vec![7, 0], "the sample on the seam has both of its places");
        assert_eq!(params[4], vec![3, 4]);
        assert_eq!(params[0], vec![6], "the end of the chain is its start");
    }

    /// The polyline of a loop of the polylines of `lanes`, winding or not, that runs along no pole: it closes at the
    /// end of its last lane, for a closed loop its start.
    fn line(lanes: Vec<Vec<Vec2>>, winding: bool) -> LoopLine {
        let poles = vec![false; lanes.len()];
        let closing = *lanes[lanes.len() - 1].last().expect("a lane has points");
        LoopLine {
            lanes,
            winding,
            poles,
            closing,
        }
    }

    /// A chain winding once along the direction `d` at the coordinate `at` across it.
    fn winding_chain(d: usize, at: f64) -> Chain {
        let point = |s: f64| ChainPoint {
            uv: Vec2::ZERO.with_component(d, s).with_component(1 - d, at),
            pole_side: false,
        };
        Chain {
            points: vec![point(0.0), point(TAU / 2.0), point(TAU)],
            places: Vec::new(),
            winding: 1,
            pieces: Vec::new(),
        }
    }

    #[test]
    fn the_end_of_a_surface_across_a_strip_is_that_of_its_whole_domain() {
        let frame = pm_geometry::Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("a frame");
        let sphere = Surface::Sphere(pm_geometry::Sphere::new(frame, 2.0));
        let plane = Surface::Plane(pm_geometry::Plane::new(frame));
        for surface in [sphere, plane] {
            let whole = surface.domain(Box2::unbounded()).range;
            let chain = winding_chain(0, 0.3);
            assert_eq!(chain.surface_end_across(&surface, 1, true), whole.min.y);
            assert_eq!(chain.surface_end_across(&surface, 1, false), whole.max.y);
        }
    }

    #[test]
    fn a_band_open_on_one_side_ends_at_the_end_of_the_data_of_a_blend_on_that_side_and_fits_nothing() {
        // A strip around the cross section of the round of a box edge over [0, 10], extended over [−3, 14], whose data
        // end with the chunks that hold that window, at −7.5 and 17.5: the end below the chain at u = 5 is that of the
        // data before the edge, the end above that of the data after it; the fit is data, so asking for either fits
        // nothing.
        use crate::tests::{box_round, fits_of};
        let Surface::Blend(round) = box_round() else {
            unreachable!("the round of a box edge is a blend surface")
        };
        let round = Surface::Blend(Arc::new(round.extended(-3.0, 14.0)));
        let whole = round.domain(Box2::unbounded()).range;
        assert_eq!((whole.min.x, whole.max.x), (-7.5, 17.5));
        let chain = winding_chain(1, 5.0);
        let ((below, above), fits) = fits_of(|| {
            (
                chain.surface_end_across(&round, 0, true),
                chain.surface_end_across(&round, 0, false),
            )
        });
        assert_eq!((below, above, fits), (whole.min.x, whole.max.x, 0));
    }
}
