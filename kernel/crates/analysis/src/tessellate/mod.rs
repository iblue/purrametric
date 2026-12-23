//! The tessellation of faces, each in the parameter plane of its surface, so that the meshes of two faces meet at
//! their edge point by point.
//!
//! The rule: the quality gives every face its steps. A face is the constrained Delaunay triangulation, in its chart,
//! of its rim and of the points of its lattice, refined until every triangle meets the quality. A side of the rim is
//! treated as any other side, with one difference: where the refinement would put a point on it, the side is halved;
//! a side of the mesh at once, a side on a lane through its edge, for every face at that edge. A surface that closes
//! around a period is triangulated as it closes: the triangulation has no side and the edges have no sample for a
//! seam.
//!
//! The stages, each a module:
//!
//! 1. [`edges`]: the samples of an edge by its curve (deviation of the chords at most the chord, tangents of
//!    neighbouring samples at most the angle apart, a sample at every boundary of a span), without the samples next to
//!    a vertex that are no points of their own there. The halvings its faces ask for come on top ([`rounds`]), and
//!    where two lanes of a face lie closer than the chord, so that their polygons cross, samples at matching places
//!    of both ([`beside`]).
//! 2. [`rim`]: the chain of every loop in (u, v), run so that the face lies left, with one point per vertex; a side
//!    along a pole where a loop passes one, and a ring of sides along the end of the surface where no loop closes the
//!    face. A loop that winds around a period closes one period on; nothing is cut.
//! 3. [`handler`]: what the types of surface differ in: what it means for a side and a triangle to meet the quality,
//!    and the lattice. [`lay`] holds the chart of a face and its steps.
//! 4. The triangulation ([`pm_geometric_algorithms::Triangulation`]), which closes with the surface.
//! 5. [`refine`]: the points for the quality and the halvings of the rim.
//! 6. [`rounds`]: the halvings of the edges, taken by every face at them, round by round; the groups of faces that
//!    halvings join, and the update of a tessellation by groups.
//! 7. [`unroll`]: the mesh of a face from its triangulation, with one (u, v) per point: where the surface closes, the
//!    triangles that reach across the end of the period take copies of their corners one period on.
//!
//! [`region`] is the face before any refinement, for the mass properties: stages 2 and 4 on samples of its own.
//! Stages 3 to 5 also mesh a rectangle of a surface without a face ([`mesh_patch`]), for drawing a surface in the
//! trace: its four sides are sides of the mesh, so it needs no round.

mod beside;
mod edges;
mod handler;
mod lattice;
mod lay;
mod refine;
mod region;
mod rim;
mod rounds;
mod unroll;

use std::cmp::Ordering;

use pm_errors::{Bug, BugKind};
use pm_geometry::{Surface, SurfaceDerivatives, SurfaceEval};
use pm_numerics::{
    Box2, Comparison, LINEAR_RESOLUTION, MIN_FEATURE_FACTOR, Vec2, Vec3, classify, compare_exact, largest_exact,
    same_parameter,
};
use pm_oriented_geometry::prelude::*;
use pm_topology::FaceRef;
use pm_trace::Module;

use crate::mesh::MeshQuality;

pub(crate) use edges::{SpanSamples, edge_samples};
pub(crate) use region::{PlaneRegion, regions_among};
pub(crate) use rim::{Outline, RimSide};
pub(crate) use rounds::{Groups, tessellate, tessellate_among, tessellate_some, update};

/// Most points of the mesh of one face. Bounds the memory of a face whose refinement does not converge (a deviation
/// the quality cannot reach, e.g. against a curve sampled with a coarser tolerance than the surface allows): about
/// 10 MB per face. A face that fills a screen of 2·10⁶ pixels at a chord of half a pixel needs a few hundred
/// thousand points at most. Depends on nothing else.
pub(crate) const MESH_MAX_POINTS: usize = 1 << 18;

/// The pieces of a ring of sides of the mesh around a period (along a pole or the end of a surface where no loop
/// closes a face), and the fewest sides around a period at all: a side that spans more than a quarter of a period
/// misses the quality whatever the chord. A quarter turn keeps the chord of a side in space within about 11 % of the
/// length of its image, so that the length of a side is a measure of what it spans (half a turn is a diameter, 57 %
/// shorter than its arc; a whole turn has no length at all). Depends on nothing else.
pub(crate) const PERIOD_PIECES: usize = 4;

/// The finest chord at which a face samples its boundary so that the polygons of its loops do not cross: half the
/// minimum size of a feature at the linear resolution. Two lanes of a valid face lie at least the minimum size apart,
/// so that their polylines, each within the chord of its curve, cannot cross below half of it, or they run into a point
/// at which they touch, and beside it their samples match ([`beside`]); a face whose polygons still cross there is not
/// valid. Depends on [`MIN_FEATURE_FACTOR`] and [`LINEAR_RESOLUTION`].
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

/// What a mesh is made on: its surface and the side its normal points to. Implemented by a face (the normal out of the
/// material) and by a bare surface (its own normal); generic, so the inner loop of the refinement makes no dynamic
/// call.
pub(crate) trait Meshed: Sync {
    /// The normal at (u, v); at a pole its limit.
    fn normal(&self, uv: Vec2) -> Vec3;
    /// The surface.
    fn surface(&self) -> &Surface;
    /// True if counterclockwise in (u, v) is clockwise seen from the side [`Meshed::normal`] points to.
    fn uv_mirrored(&self) -> bool;

    /// The point and the normal at (u, v), from one evaluation of the first derivatives of the surface
    /// ([`Meshed::normal_from`]).
    ///
    /// # Cost
    /// One evaluation of the first derivatives; at a pole one of the normal as well.
    fn place(&self, uv: Vec2) -> (Vec3, Vec3) {
        let at = self.surface().derivatives(uv.x, uv.y, 1);
        (at.at(0, 0), self.normal_from(uv, &at))
    }

    /// The point and the normal of a vertex of a mesh at (u, v), which lies on a pole of the surface within its
    /// resolution (`on_pole`) or on none: off a pole as [`Meshed::place`]; on a pole the normal is the limit
    /// [`Meshed::normal`] gives. Within the resolution of a pole S_u × S_v has the direction of a rounding, and a
    /// rounding beyond the pole the opposite one of the surface.
    ///
    /// # Cost
    /// One evaluation of the first derivatives; on a pole one of the point and one of the normal.
    fn place_vertex(&self, uv: Vec2, on_pole: bool) -> (Vec3, Vec3) {
        if on_pole {
            (self.surface().eval(uv.x, uv.y), self.normal(uv))
        } else {
            self.place(uv)
        }
    }

    /// The normal at (u, v) from the first derivatives `at` of the surface there: that of S_u × S_v, turned to the
    /// side [`Meshed::normal`] points to, and [`Meshed::normal`] itself where the surface has no such normal (a pole,
    /// where it gives the limit).
    ///
    /// # Cost
    /// O(1); at a pole one evaluation of the normal.
    fn normal_from(&self, uv: Vec2, at: &SurfaceDerivatives) -> Vec3 {
        match at.normal() {
            Some(normal) => self.turned(normal),
            None => self.normal(uv),
        }
    }

    /// A normal of the surface (that of S_u × S_v, or the gradient of its distance) turned to the side
    /// [`Meshed::normal`] points to.
    fn turned(&self, normal: Vec3) -> Vec3 {
        if self.uv_mirrored() { -normal } else { normal }
    }
}

impl Meshed for FaceRef<'_> {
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

/// A corner of a side or a triangle as the quality judges it: its (u, v) on the sheet of the triangle, its point and
/// the normal there.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Corner {
    pub(crate) uv: Vec2,
    pub(crate) point: Vec3,
    pub(crate) normal: Vec3,
}

impl Corner {
    /// The corner of `on` at `uv`.
    ///
    /// # Cost
    /// One evaluation ([`Meshed::place`]).
    pub(crate) fn at<M: Meshed>(on: &M, uv: Vec2) -> Corner {
        let (point, normal) = on.place(uv);
        Corner { uv, point, normal }
    }
}

/// The mesh of a rectangle of a surface: points, normals of the surface and triangles, three indices each,
/// counterclockwise seen from the side the normal points to.
pub(crate) struct Patch {
    pub(crate) points: Vec<Vec3>,
    pub(crate) normals: Vec<Vec3>,
    pub(crate) triangles: Vec<u32>,
}

/// Meshes the rectangle `uv` of `surface` as a face is meshed whose rim is the four sides of the rectangle, all sides
/// of the mesh: its lattice and the refinement to `quality`.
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
    handler::patch(surface, uv, quality)
}

/// Raises [`BugKind::Inconsistent`] for a face whose loops do not bound a region in the parameter plane of its
/// surface, although a valid face has one: the face is named as the object, `detail` says why.
#[cold]
#[track_caller]
pub(crate) fn invalid_face(face: FaceRef<'_>, detail: String) -> ! {
    Bug::raise(
        BugKind::Inconsistent,
        Module::Analysis,
        vec![face.name().clone()],
        format!("the face {:?} bounds no region: {detail}", face.id()),
    )
}

/// True if the range (s, t) of a lane in its direction of travel runs against its edge: s > t. The ends of the range
/// of an edge, which are distinct, compare exactly.
pub(crate) fn is_descending(s: f64, t: f64) -> bool {
    compare_exact(
        s,
        t,
        "the ends of the range of an edge, distinct, in the order of travel",
    ) == Ordering::Greater
}

/// True if the length or deviation `value` in space exceeds the chord of `quality`: [`classify`] against the chord,
/// the tolerance of the tessellation. Within the chord it meets the quality: a deviation as large as the chord is
/// allowed, and a side no longer than the chord deviates from the surface by less than it however its normals turn,
/// so the angle does not count for it. Lengths and deviations are not negative.
pub(crate) fn beyond_chord(value: f64, quality: MeshQuality) -> bool {
    match classify(value, quality.chord()) {
        Comparison::Greater => true,
        Comparison::Less | Comparison::Within => false,
    }
}

/// True if the normals `a` and `b` differ by more than the angle of `quality`, its tolerance as for
/// [`beyond_chord`]: at the angle they meet it.
pub(crate) fn beyond_angle(a: Vec3, b: Vec3, quality: MeshQuality) -> bool {
    match classify(a.angle(b), quality.angle()) {
        Comparison::Greater => true,
        Comparison::Less | Comparison::Within => false,
    }
}

/// True if an error that is a multiple of the quality misses the quality: above 1. The quality is the bound and the
/// decision, a side at it meets it, so the multiple compares exactly.
pub(crate) fn misses_quality(error: f64) -> bool {
    compare_exact(
        error,
        1.0,
        "a multiple of the quality against 1, the bound: a side at the bound meets the quality",
    ) == Ordering::Greater
}

/// How the triangle `corners`, counterclockwise in (u, v), faces against the surface it stands for on `on`: by its
/// height over its longest side, seen along the mean of the normals at its corners ([`Meshed::normal`]). `Greater`: it
/// faces as the surface does. `Less`: it is turned, so that it lies folded over its neighbours. `Within` the linear
/// resolution it has no side: its points lie on one line as far as they are known.
///
/// Three points of the surface close to one line, as neighbouring samples of an edge that hardly bends in the face,
/// span a plane that may stand at any angle to the surface though each side lies within the chord of it.
///
/// # Cost
/// O(1), one square root.
pub(crate) fn facing<M: Meshed>(on: &M, corners: &[Corner; 3]) -> Comparison {
    let [a, b, c] = corners.map(|corner| corner.point);
    let longest = largest_exact(
        [a.dist(b), b.dist(c), c.dist(a)],
        0.0,
        "the sides of one triangle, of which the longest is the base of its height; a tie changes nothing",
    );
    // The side the normals of S_u × S_v point to, from which counterclockwise in (u, v) is counterclockwise in space.
    // Normals that cancel each other name no side.
    let sum = on.turned(corners[0].normal + corners[1].normal + corners[2].normal);
    let Some(up) = sum.normalized() else {
        return Comparison::Within;
    };
    // The height times the base, twice the signed area seen along the normals, against the resolution times the base.
    classify((b - a).cross(c - a).dot(up), LINEAR_RESOLUTION * longest)
}

/// True if `a` and `b` are one place of the parameter plane within the parameter resolution of each coordinate.
pub(crate) fn same_uv(a: Vec2, b: Vec2) -> bool {
    same_parameter(a.x, b.x) && same_parameter(a.y, b.y)
}

#[cfg(test)]
mod tests {
    use std::f64::consts::FRAC_PI_2;

    use pm_geometry::{Cylinder, Frame, Sphere};

    use super::*;

    #[test]
    fn a_vertex_a_rounding_beyond_a_pole_has_the_normal_of_the_surface_there() {
        let frame = Frame::new(Vec3::new(1.0, -2.0, 0.5), Vec3::Z, Vec3::X).expect("not parallel");
        let sphere = Surface::Sphere(Sphere::new(frame, 12.7));
        // A place a rounding beyond the north pole, within the linear resolution of it.
        let beyond = Vec2::new(1.57, FRAC_PI_2 + 4e-10);
        assert!(sphere.pole_at(beyond, LINEAR_RESOLUTION).is_some());
        let (point, normal) = sphere.place_vertex(beyond, true);
        assert!(point.dist(Vec3::new(1.0, -2.0, 13.2)) < LINEAR_RESOLUTION);
        assert!(normal.dot(Vec3::Z) > 1.0 - 1e-12, "{normal:?}");
        // The normal of S_u × S_v points the other way there: the parallel has turned over.
        let (_, crossed) = sphere.place(beyond);
        assert!(crossed.dot(Vec3::Z) < -1.0 + 1e-12, "{crossed:?}");
        // Off a pole the vertex is placed as any point.
        let off = Vec2::new(1.0, 0.3);
        assert_eq!(sphere.place_vertex(off, false), sphere.place(off));
    }

    #[test]
    fn a_sliver_along_a_parallel_faces_against_the_sphere_though_it_is_counterclockwise_in_the_parameters() {
        let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
        let sphere = Surface::Sphere(Sphere::new(frame, 50.0));
        let facing_of = |places: [Vec2; 3]| facing(&sphere, &places.map(|uv| Corner::at(&sphere, uv)));
        // Two places on the parallel of 45° and one between them, `height` further to the pole: counterclockwise in
        // (u, v). In space the parallel bends away from the pole, its middle by 50·cos 45°·sin 45°·(1 − cos 0.2), about
        // 0.5, from the chord: a place less than that beyond the parallel lies on the other side of the chord.
        let beyond = |height: f64| {
            let v = std::f64::consts::FRAC_PI_4;
            [Vec2::new(0.0, v), Vec2::new(0.4, v), Vec2::new(0.2, v + height / 50.0)]
        };
        assert_eq!(facing_of(beyond(2.0)), Comparison::Greater);
        assert_eq!(facing_of(beyond(0.05)), Comparison::Less);
        // The triangle the other way round is turned where that one is not.
        let [a, b, c] = beyond(2.0);
        assert_eq!(facing_of([a, c, b]), Comparison::Less);
        // Three places on the straight generator of a cylinder have no side.
        let cylinder = Surface::Cylinder(Cylinder::new(frame, 50.0));
        let along = [0.0, 1.0, 5.0].map(|v| Corner::at(&cylinder, Vec2::new(0.3, v)));
        assert_eq!(facing(&cylinder, &along), Comparison::Within);
    }
}
