//! An index of the lanes of a face: their boxes in the parameter plane and the boxes of their edges in space, so that
//! classifying many points in a face with many loops (a plate with thousands of holes) meets only the lanes near each
//! point and path instead of computing the box of every lane each time, and their curves prepared, so that the
//! projections of all points onto an edge and all their paths against a lane share what these build of the curve.

use pm_geometric_algorithms::{PreparedCurve, PreparedPCurve};
use pm_geometry::PCurveEval;
use pm_numerics::{Box2, Box3, BoxTree, Vec2, Vec3};
use pm_topology::{FaceRef, LanePos};

use crate::classify::openings;
use crate::source::FaceSource;

/// The lanes of a face with their boxes.
///
/// Invariant: `lanes`, which ascend as the face gives them, the boxes of `plane`, those of `space`, `curves` and
/// `edges` correspond by index; `curves` holds the curve of every lane in the parameter plane and `edges` the curve of
/// its edge, both over the range of the edge; `range` holds every box of `plane`; `face_range` is the range of the face
/// ([`FaceSource::uv_box`]). Established by [`LaneIndex::new`]; the face does not change while the index is used.
///
/// # Cost
/// Two boxes (48 bytes each), a place and two prepared curves (what projections and intersections build of them is
/// kept) per lane, a few hundred bytes, plus the trees.
#[derive(Clone, Debug)]
pub struct LaneIndex {
    lanes: Vec<LanePos>,
    /// The boxes of the curves of the lanes in the parameter plane over the ranges of their edges, at z = 0.
    plane: BoxTree,
    /// The boxes of the edges in space, grown by their tolerances.
    space: BoxTree,
    /// The curves of the lanes in the parameter plane, prepared for the paths of the classifications.
    curves: Vec<PreparedPCurve>,
    /// The curves of the edges of the lanes, prepared for the projections of the points near them.
    edges: Vec<PreparedCurve>,
    /// The union of the boxes in the parameter plane.
    range: Box2,
    /// The range of the face in the parameter plane, which reaches beyond its lanes where the face does (over a
    /// period, to a pole).
    face_range: Box2,
    /// The segments over the openings of the loops in the parameter plane ([`openings`]).
    openings: Vec<[Vec2; 2]>,
}

impl LaneIndex {
    /// The index over the lanes of `face`.
    ///
    /// # Cost
    /// A box per lane in the parameter plane and one per edge in space, O(lanes · log lanes) for the trees, and the
    /// range of the face ([`pm_oriented_geometry::OrientedFaceRef::uv_box`]).
    pub fn new(face: FaceRef<'_>) -> LaneIndex {
        LaneIndex::of(face)
    }

    /// The index over the lanes of `source`.
    pub(crate) fn of<'w, S: FaceSource<'w>>(source: S) -> LaneIndex {
        let lanes: Vec<LanePos> = source.lanes().collect();
        let mut range = Box2::empty();
        let mut plane = Vec::with_capacity(lanes.len());
        let mut space = Vec::with_capacity(lanes.len());
        let mut curves = Vec::with_capacity(lanes.len());
        let mut edges = Vec::with_capacity(lanes.len());
        for &lane in &lanes {
            let edge = source.lane_edge(lane);
            let (t0, t1) = (edge.t0(), edge.t1());
            curves.push(PreparedPCurve::new(source.lane_pcurve(lane).clone(), t0, t1));
            edges.push(PreparedCurve::new(edge.curve(), t0, t1));
            let b = source.lane_pcurve(lane).bounding_box(t0, t1);
            range = range.union(&b);
            plane.push(Box3::new(
                Vec3::new(b.min.x, b.min.y, 0.0),
                Vec3::new(b.max.x, b.max.y, 0.0),
            ));
            space.push(edge.space_box().expanded(edge.tolerance()));
        }
        LaneIndex {
            lanes,
            plane: BoxTree::new(plane),
            space: BoxTree::new(space),
            curves,
            edges,
            range,
            face_range: source.uv_box(),
            openings: openings(source),
        }
    }

    /// The lanes whose box in the parameter plane meets `region`, in the order of the face.
    pub(crate) fn near_in_plane(&self, region: Box2) -> impl Iterator<Item = LanePos> + '_ {
        let lifted = Box3::new(
            Vec3::new(region.min.x, region.min.y, 0.0),
            Vec3::new(region.max.x, region.max.y, 0.0),
        );
        self.plane.query(&lifted).into_iter().map(|i| self.lanes[i])
    }

    /// The lanes whose edge has a box, grown by its tolerance, that comes within `reach` of `x`, in the order of the
    /// face; for a reach of 0 those whose box contains it.
    pub(crate) fn near_in_space(&self, x: Vec3, reach: f64) -> impl Iterator<Item = LanePos> + '_ {
        self.space
            .query(&Box3::from_point(x).expanded(reach))
            .into_iter()
            .map(|i| self.lanes[i])
    }

    /// All lanes, nearest to `uv` in the parameter plane first, by the distance of their boxes (on equal distances in
    /// the order of the face), produced lazily ([`pm_numerics::BoxTree::nearest_first`]).
    ///
    /// # Cost
    /// O(log lanes) per lane taken while the nearest lie in few leaves; one allocation for the walk.
    pub(crate) fn nearest_first(&self, uv: Vec2) -> impl Iterator<Item = LanePos> + '_ {
        self.plane
            .nearest_first(Vec3::new(uv.x, uv.y, 0.0))
            .map(|i| self.lanes[i])
    }

    /// The curve of `lane` in the parameter plane over the range of its edge, prepared for intersections.
    ///
    /// # Preconditions
    /// `lane` is a lane of the face the index is built over.
    ///
    /// # Cost
    /// O(log lanes).
    pub(crate) fn curve(&self, lane: LanePos) -> &PreparedPCurve {
        &self.curves[self.position(lane)]
    }

    /// The curve of the edge of `lane` over the range of the edge, prepared for projections.
    ///
    /// # Preconditions
    /// `lane` is a lane of the face the index is built over.
    ///
    /// # Cost
    /// O(log lanes).
    pub(crate) fn edge_curve(&self, lane: LanePos) -> &PreparedCurve {
        &self.edges[self.position(lane)]
    }

    /// The box of the edge of `lane` in space, grown by its tolerance.
    ///
    /// # Preconditions
    /// `lane` is a lane of the face the index is built over.
    ///
    /// # Cost
    /// O(log lanes).
    pub(crate) fn edge_box(&self, lane: LanePos) -> &Box3 {
        self.space.bounds_of(self.position(lane))
    }

    /// The position of `lane` in the arrays of the index.
    fn position(&self, lane: LanePos) -> usize {
        self.lanes
            .binary_search(&lane)
            .expect("a lane of the face of the index")
    }

    /// The union of the boxes of the lanes in the parameter plane.
    pub(crate) fn range(&self) -> Box2 {
        self.range
    }

    /// The range of the face in the parameter plane ([`pm_oriented_geometry::OrientedFaceRef::uv_box`]), kept so that it is
    /// not computed again.
    pub fn face_range(&self) -> Box2 {
        self.face_range
    }

    /// The segments over the openings of the loops in the parameter plane ([`openings`]).
    pub(crate) fn openings(&self) -> &[[Vec2; 2]] {
        &self.openings
    }

    /// The box `region` moved by `shift`.
    pub(crate) fn moved(region: Box2, shift: Vec2) -> Box2 {
        Box2::new(region.min + shift, region.max + shift)
    }
}
