//! Reading a face through an interface, so that every algorithm of the layer exists once: for a created face, and for
//! the loops planned for a created face before it is split. Lanes are named by their place (`LanePos`), because
//! planned loops have no IDs. Generic, without a dynamic call in the loops over the lanes.

use pm_geometry::{PCurve, Surface};
use pm_naming::Name;
use pm_numerics::{Box2, Vec2};
use pm_oriented_geometry::PlannedFace;
use pm_oriented_geometry::prelude::*;
use pm_topology::{Direction, EdgeRef, FaceRef, Facing, LanePos, LoopSpec};

/// What the face algorithms read from a face: the surface and the facing of a created face, and lanes by their place.
pub(crate) trait FaceSource<'w>: Copy {
    /// The name of a created face, absent before the face is inserted.
    fn name(self) -> Option<&'w Name>;

    /// The surface of the face.
    fn surface(self) -> &'w Surface;

    /// On which side of the surface the outside of the face lies: along the loops the face lies on the left in the
    /// parameter plane where it is outward, and on the right where it is inward.
    fn facing(self) -> Facing;

    /// The number of loops.
    fn loop_count(self) -> usize;

    /// The number of lanes of a loop.
    fn lane_count(self, r#loop: usize) -> usize;

    /// The edge of a lane.
    fn lane_edge(self, lane: LanePos) -> EdgeRef<'w>;

    /// The direction in which a lane runs along its edge.
    fn lane_direction(self, lane: LanePos) -> Direction;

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

    /// The places of all lanes, loop by loop.
    fn lanes(self) -> impl Iterator<Item = LanePos> {
        (0..self.loop_count())
            .flat_map(move |r#loop| (0..self.lane_count(r#loop)).map(move |index| LanePos { r#loop, index }))
    }
}

impl<'w> FaceSource<'w> for FaceRef<'w> {
    fn name(self) -> Option<&'w Name> {
        Some(self.name())
    }

    fn surface(self) -> &'w Surface {
        self.surface()
    }

    fn facing(self) -> Facing {
        self.facing()
    }

    fn loop_count(self) -> usize {
        self.data().loops().len()
    }

    fn lane_count(self, r#loop: usize) -> usize {
        self.loop_at(r#loop).data().lanes().len()
    }

    fn lane_edge(self, lane: LanePos) -> EdgeRef<'w> {
        self.lane_at(lane).edge()
    }

    fn lane_direction(self, lane: LanePos) -> Direction {
        self.lane_at(lane).direction()
    }

    fn lane_pcurve(self, lane: LanePos) -> &'w PCurve {
        self.lane_at(lane).pcurve()
    }

    fn uv_tangent(self, lane: LanePos, t: f64) -> Vec2 {
        self.lane_at(lane).uv_tangent(t)
    }

    fn uv_curvature(self, lane: LanePos, t: f64) -> Option<f64> {
        self.lane_at(lane).uv_curvature(t)
    }

    fn loop_uv_box(self, r#loop: usize) -> Box2 {
        self.loop_at(r#loop).uv_box()
    }

    fn uv_box(self) -> Box2 {
        OrientedFaceRef::uv_box(self)
    }
}

/// A planned boundary with the name of the source face when one already exists, for bug diagnostics.
#[derive(Clone, Copy)]
pub(crate) struct Against<'w> {
    plan: PlannedFace<'w>,
    name: Option<&'w Name>,
}

impl<'w> Against<'w> {
    /// The planned loops `loops` on the geometry of `face`, keeping its name for diagnostics.
    pub(crate) fn new(face: FaceRef<'w>, loops: &'w [LoopSpec]) -> Self {
        Self {
            plan: PlannedFace::new(face.world(), face.surface(), face.facing(), loops),
            name: Some(face.name()),
        }
    }

    /// A plan whose face has not been inserted yet.
    pub(crate) fn planned(plan: PlannedFace<'w>) -> Self {
        Self { plan, name: None }
    }
}

impl<'w> FaceSource<'w> for Against<'w> {
    fn name(self) -> Option<&'w Name> {
        self.name
    }
    fn surface(self) -> &'w Surface {
        self.plan.surface()
    }
    fn facing(self) -> Facing {
        self.plan.facing()
    }
    fn loop_count(self) -> usize {
        self.plan.loops().len()
    }
    fn lane_count(self, r#loop: usize) -> usize {
        self.plan.loops()[r#loop].lanes.len()
    }
    fn lane_edge(self, lane: LanePos) -> EdgeRef<'w> {
        self.plan
            .world()
            .edge(self.plan.loops()[lane.r#loop].lanes[lane.index].edge)
    }
    fn lane_direction(self, lane: LanePos) -> Direction {
        self.plan.loops()[lane.r#loop].lanes[lane.index].direction
    }
    fn lane_pcurve(self, lane: LanePos) -> &'w PCurve {
        &self.plan.loops()[lane.r#loop].lanes[lane.index].pcurve
    }
    fn uv_tangent(self, lane: LanePos, t: f64) -> Vec2 {
        self.plan
            .uv_tangent(&self.plan.loops()[lane.r#loop].lanes[lane.index], t)
    }
    fn uv_curvature(self, lane: LanePos, t: f64) -> Option<f64> {
        self.plan
            .uv_curvature(&self.plan.loops()[lane.r#loop].lanes[lane.index], t)
    }
    fn loop_uv_box(self, r#loop: usize) -> Box2 {
        PlannedFace::new(
            self.plan.world(),
            self.plan.surface(),
            self.plan.facing(),
            &self.plan.loops()[r#loop..=r#loop],
        )
        .uv_box()
    }
    fn uv_box(self) -> Box2 {
        self.plan.uv_box()
    }
}
