//! An index of the lanes of a face: their boxes in the parameter plane and the boxes of their edges in space, so that
//! classifying many points in a face with many loops (a plate with thousands of holes) meets only the lanes near each
//! point and path instead of computing the box of every lane each time.

use pm_geometry::CurveEval;
use pm_geometry::PCurveEval;
use pm_numerics::{Box2, Box3, BoxTree, Vec2, Vec3};
use pm_topology::{FaceRef, LanePos};

use crate::source::FaceSource;

/// The size of the first square around a point in which [`LaneIndex::nearest`] looks for lanes, as a fraction of the
/// size of the range of all lanes: a sixty-fourth holds only the lanes next to a point of a plate with a few thousand
/// holes, and each doubling costs a query.
pub const NEAREST_START_FRACTION: f64 = 1.0 / 64.0;

/// The lanes of a face with their boxes.
///
/// Invariant: `lanes`, `boxes`, the boxes of `plane` and those of `space` correspond by index; `range` holds every box of
/// `plane`. Established by [`LaneIndex::new`]; the face does not change while the index is used.
///
/// # Cost
/// Three boxes (32, 48 and 48 bytes) and a place per lane, plus the trees.
#[derive(Clone, Debug)]
pub struct LaneIndex {
    lanes: Vec<LanePos>,
    /// The boxes of the curves of the lanes in the parameter plane over the ranges of their edges.
    boxes: Vec<Box2>,
    /// The boxes of the curves of the lanes in the parameter plane over the ranges of their edges, at z = 0.
    plane: BoxTree,
    /// The boxes of the edges in space, grown by their tolerances.
    space: BoxTree,
    /// The union of the boxes in the parameter plane.
    range: Box2,
}

impl LaneIndex {
    /// The index over the lanes of `face`.
    ///
    /// # Cost
    /// A box per lane in the parameter plane and one per edge in space, O(lanes · log lanes) for the trees.
    pub fn new(face: FaceRef<'_>) -> LaneIndex {
        LaneIndex::of(face)
    }

    /// The index over the lanes of `source`.
    pub(crate) fn of<'w, S: FaceSource<'w>>(source: S) -> LaneIndex {
        let lanes: Vec<LanePos> = source.lanes().collect();
        let mut range = Box2::empty();
        let mut boxes = Vec::with_capacity(lanes.len());
        let mut plane = Vec::with_capacity(lanes.len());
        let mut space = Vec::with_capacity(lanes.len());
        for &lane in &lanes {
            let edge = source.lane_edge(lane);
            let (t0, t1) = (edge.t0(), edge.t1());
            let b = source.lane_pcurve(lane).bounding_box(t0, t1);
            range = range.union(&b);
            boxes.push(b);
            plane.push(Box3::new(
                Vec3::new(b.min.x, b.min.y, 0.0),
                Vec3::new(b.max.x, b.max.y, 0.0),
            ));
            space.push(edge.curve().bounding_box(t0, t1).expanded(edge.tolerance()));
        }
        LaneIndex {
            lanes,
            boxes,
            plane: BoxTree::new(plane),
            space: BoxTree::new(space),
            range,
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

    /// The lanes whose edge has a box, grown by its tolerance, that contains `x`, in the order of the face.
    pub(crate) fn near_in_space(&self, x: Vec3) -> impl Iterator<Item = LanePos> + '_ {
        self.space
            .query(&Box3::from_point(x))
            .into_iter()
            .map(|i| self.lanes[i])
    }

    /// The lanes nearest to `uv` in the parameter plane, by the distance of their boxes (on equal distances in the order
    /// of the face): those within a square around `uv` that doubles from [`NEAREST_START_FRACTION`] of the size of
    /// the range until it holds a lane. Empty without lanes.
    ///
    /// # Cost
    /// O(log(range / start)) queries of the tree, and a sort of the lanes found.
    pub(crate) fn nearest(&self, uv: Vec2) -> Vec<LanePos> {
        if self.lanes.is_empty() {
            return Vec::new();
        }
        let size = (self.range.max - self.range.min).length();
        let far = size + self.range.distance_to(uv);
        let mut half = size * NEAREST_START_FRACTION;
        loop {
            let square = Box2::new(uv - Vec2::new(half, half), uv + Vec2::new(half, half));
            let lifted = Box3::new(
                Vec3::new(square.min.x, square.min.y, 0.0),
                Vec3::new(square.max.x, square.max.y, 0.0),
            );
            let mut found = self.plane.query(&lifted);
            if !found.is_empty() || half >= far {
                let distance = |i: usize| self.boxes[i].distance_to(uv);
                found.sort_by(|&a, &b| distance(a).total_cmp(&distance(b)).then(a.cmp(&b)));
                return found.into_iter().map(|i| self.lanes[i]).collect();
            }
            half *= 2.0;
        }
    }

    /// The union of the boxes of the lanes in the parameter plane.
    pub(crate) fn range(&self) -> Box2 {
        self.range
    }

    /// The box `region` moved by `shift`.
    pub(crate) fn moved(region: Box2, shift: Vec2) -> Box2 {
        Box2::new(region.min + shift, region.max + shift)
    }
}
