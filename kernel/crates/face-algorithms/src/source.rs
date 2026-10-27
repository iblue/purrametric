//! Reading a face through an interface, so that every algorithm of the layer exists once: for a created face, and for
//! the loops planned for a created face before it is split. Lanes are named by their place (`LanePos`), because
//! planned loops have no IDs. Generic, without a dynamic call in the loops over the lanes.

use pm_geometry::{PCurve, Surface};
use pm_numerics::{Box2, Vec2};
use pm_oriented_geometry::prelude::*;
use pm_topology::{EdgeRef, FaceRef, LanePos, LaneRef, LoopSpec};

/// What the face algorithms read from a face: the surface and the facing of a created face, and lanes by their place.
pub(crate) trait FaceSource<'w>: Copy {
    /// The created face whose surface, facing and name hold.
    fn face(self) -> FaceRef<'w>;

    /// The number of loops.
    fn loop_count(self) -> usize;

    /// The number of lanes of a loop.
    fn lane_count(self, r#loop: usize) -> usize;

    /// The edge of a lane.
    fn lane_edge(self, lane: LanePos) -> EdgeRef<'w>;

    /// The curve of a lane in the parameter plane, in the parameter of its edge.
    fn lane_pcurve(self, lane: LanePos) -> &'w PCurve;

    /// The tangent in the parameter plane with the face on the left, as the oriented geometry gives it.
    fn uv_tangent(self, lane: LanePos, t: f64) -> Vec2;

    /// The signed curvature in the parameter plane in the direction of [`FaceSource::uv_tangent`], positive bending
    /// towards the face, as the oriented geometry gives it; empty where the tangent vanishes.
    fn uv_curvature(self, lane: LanePos, t: f64) -> Option<f64>;

    /// The range in the parameter plane of a loop.
    fn loop_uv_box(self, r#loop: usize) -> Box2;

    /// The range in the parameter plane of the face; without loops the domain of the surface.
    fn uv_box(self) -> Box2;

    /// The surface.
    fn surface(self) -> &'w Surface {
        self.face().surface()
    }

    /// The places of all lanes, loop by loop.
    fn lanes(self) -> impl Iterator<Item = LanePos> {
        (0..self.loop_count())
            .flat_map(move |r#loop| (0..self.lane_count(r#loop)).map(move |index| LanePos { r#loop, index }))
    }
}

/// The lane of a created face at a place.
pub(crate) fn lane_at<'w>(face: FaceRef<'w>, lane: LanePos) -> LaneRef<'w> {
    let world = face.world();
    let r#loop = face.data().loops()[lane.r#loop];
    world.lane(world.r#loop(r#loop).data().lanes()[lane.index])
}

impl<'w> FaceSource<'w> for FaceRef<'w> {
    fn face(self) -> FaceRef<'w> {
        self
    }

    fn loop_count(self) -> usize {
        self.data().loops().len()
    }

    fn lane_count(self, r#loop: usize) -> usize {
        self.world().r#loop(self.data().loops()[r#loop]).data().lanes().len()
    }

    fn lane_edge(self, lane: LanePos) -> EdgeRef<'w> {
        lane_at(self, lane).edge()
    }

    fn lane_pcurve(self, lane: LanePos) -> &'w PCurve {
        lane_at(self, lane).pcurve()
    }

    fn uv_tangent(self, lane: LanePos, t: f64) -> Vec2 {
        lane_at(self, lane).uv_tangent(t)
    }

    fn uv_curvature(self, lane: LanePos, t: f64) -> Option<f64> {
        lane_at(self, lane).uv_curvature(t)
    }

    fn loop_uv_box(self, r#loop: usize) -> Box2 {
        self.world().r#loop(self.data().loops()[r#loop]).uv_box()
    }

    fn uv_box(self) -> Box2 {
        OrientedFaceRef::uv_box(self)
    }
}

/// The loops planned for a created face: the region they would bound on its surface with its facing, read without
/// copying the loops.
#[derive(Clone, Copy)]
pub(crate) struct Against<'w> {
    face: FaceRef<'w>,
    loops: &'w [LoopSpec],
}

impl<'w> Against<'w> {
    /// The planned loops `loops` on `face`.
    pub(crate) fn new(face: FaceRef<'w>, loops: &'w [LoopSpec]) -> Against<'w> {
        Against { face, loops }
    }
}

impl<'w> FaceSource<'w> for Against<'w> {
    fn face(self) -> FaceRef<'w> {
        self.face
    }

    fn loop_count(self) -> usize {
        self.loops.len()
    }

    fn lane_count(self, r#loop: usize) -> usize {
        self.loops[r#loop].lanes.len()
    }

    fn lane_edge(self, lane: LanePos) -> EdgeRef<'w> {
        self.face.world().edge(self.loops[lane.r#loop].lanes[lane.index].edge)
    }

    fn lane_pcurve(self, lane: LanePos) -> &'w PCurve {
        &self.loops[lane.r#loop].lanes[lane.index].pcurve
    }

    fn uv_tangent(self, lane: LanePos, t: f64) -> Vec2 {
        self.face.spec_uv_tangent(&self.loops[lane.r#loop].lanes[lane.index], t)
    }

    fn uv_curvature(self, lane: LanePos, t: f64) -> Option<f64> {
        self.face
            .spec_uv_curvature(&self.loops[lane.r#loop].lanes[lane.index], t)
    }

    fn loop_uv_box(self, r#loop: usize) -> Box2 {
        self.face.spec_uv_box(&self.loops[r#loop..=r#loop])
    }

    fn uv_box(self) -> Box2 {
        self.face.spec_uv_box(self.loops)
    }
}
