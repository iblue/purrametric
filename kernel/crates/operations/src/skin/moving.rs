//! A face of a skin before its image is a surface ([`Moving`]): what the points of its new edges and vertices are
//! sought on, by its base surface and its distance alone.

use pm_geometric_algorithms::prelude::*;
use pm_geometric_algorithms::{AtDistance, BisectorCurve, LiftedCurve};
use pm_geometry::{Carrier, Curve, PCurve, PCurveEval, Surface, SurfaceCurve, SurfaceEval};
use pm_numerics::{Box2, Comparison, LINEAR_RESOLUTION, Vec2, Vec3, classify, compare_exact, larger_exact};
use pm_oriented_geometry::prelude::*;
use pm_topology::{FaceId, FaceRef, Facing, LaneRef};
use std::cmp::Ordering;
use std::collections::BTreeMap;
use std::sync::Arc;

use super::SkinError;
use super::drawn::MeetingSide;
use super::gap::Gaps;
use super::image::{Carry, FaceImage};
use super::needed::Needed;
use super::plan::FacePlan;
use super::planned::Stop;

/// A face of a skin before its image is a surface: what the points of its new vertices and edges are sought on. Its
/// image is the set of the points at its distance from its base surface ([`AtDistance`]), which needs no region and no
/// surface of its own; a place (u, v) of the face lies there at μ(u, v) ([`FaceImage`]).
pub(super) struct Moving {
    /// The base surface of the image, run on straight beside the image of the box of the face
    /// ([`Surface::straight_beyond`]), so that images of faces that are tangent where they meet part beyond and meet
    /// what they grow towards.
    pub(super) surface: Surface,
    /// The surface of the face itself.
    original: Surface,
    /// Whether the base surface is the surface of the face, with its parameters.
    pub(super) on_own: bool,
    /// Whether the base surface is regular wherever the surface of the face is: that surface itself, or its image
    /// under a similarity with its parameters ([`FaceImage::moved`]).
    pub(super) regular_as_own: bool,
    /// μ.
    pub(super) carry: Carry,
    /// The distance along the normal of the face, as given.
    pub(super) distance: f64,
    /// The distance along the normal of the base surface.
    pub(super) signed: f64,
    /// How the image faces its base surface.
    pub(super) facing: Facing,
    /// The image of the box of the face in the parameter plane of its surface.
    pub(super) own: Box2,
    /// Whether the image is the identity.
    pub(super) identity: bool,
    /// The image as given.
    pub(super) image: FaceImage,
}

/// The largest distance one of the images `moving` goes; 0 without any.
pub(super) fn largest_distance<'m>(moving: impl IntoIterator<Item = &'m Moving>) -> f64 {
    moving.into_iter().fold(0.0, |most, moving| {
        larger_exact(most, moving.distance.abs(), "distances as given; a tie changes nothing")
    })
}

impl Moving {
    /// A lens between a planar boundary and a round carried by the lens.
    /// Both displaced sides must lie strictly outside the image of the plane. The normal cone excludes
    /// interior extrema of height on the regular offset, so the entire patch has passed.
    ///
    /// # Cost
    /// Constant work to exclude other boundaries. For a lens, two indexed lookups, a normal
    /// cone and the projected extents of the two lifted PCurves over their spans.
    pub(super) fn passed_opening(
        &self,
        face: FaceRef<'_>,
        plan: &FacePlan,
        index: &BTreeMap<FaceId, usize>,
        moving: &[Moving],
    ) -> Option<FaceId> {
        if self.identity || !self.on_own || classify(self.distance, LINEAR_RESOLUTION) != Comparison::Less {
            return None;
        }
        let mut lanes = face.lanes();
        let (Some(a), Some(b), None) = (lanes.next(), lanes.next(), lanes.next()) else {
            return None;
        };
        if face.loops().count() != 1 || !face.has_simple_boundary() || a.start_vertex()?.id() == b.start_vertex()?.id()
        {
            return None;
        }
        let across = [a.partner()?, b.partner()?];
        let supports = [
            &moving[*index.get(&across[0].face().id())?],
            &moving[*index.get(&across[1].face().id())?],
        ];
        let (cap, round) = MeetingSide::at_opening(across, supports)?;
        if !self.shares_offset(supports[round]) {
            return None;
        }
        let Surface::Plane(plane) = &supports[cap].surface else {
            return None;
        };
        let normal = plane.frame().z() * supports[cap].facing.normal_sign();
        let contact = across[round].edge();
        let initial = (contact.middle() - plane.frame().origin()).dot(normal);
        if classify(initial, contact.tolerance() + across[cap].edge().tolerance()) != Comparison::Less {
            return None;
        }
        let cone = face.surface().normal_cone(face.uv_box());
        if cone.contains(normal) || cone.contains(-normal) {
            return None;
        }
        for lane in [a, b] {
            let edge = lane.edge();
            let curve = Curve::Surface(Arc::new(SurfaceCurve::new(
                plan.surface.clone(),
                plan.carried(lane.pcurve()),
            )));
            let part = pm_geometry::CurvePart {
                curve: &curve,
                t0: edge.t0(),
                t1: edge.t1(),
                tol: edge.tolerance() + plan.deviation,
            };
            if !part.lies_beyond(supports[cap].image_of(Vec2::ZERO), normal) {
                return None;
            }
        }
        Some(face.id())
    }

    /// Whether both original Faces undergo the same offset, with their parameters unchanged.
    pub(super) fn shares_offset(&self, other: &Moving) -> bool {
        self.on_own && other.on_own && self.image.is_same_as(&other.image)
    }

    /// Whether both images are offsets of the faces on their own surfaces and this one goes less far than `other`, to
    /// whichever side. Not told of other images: false.
    pub(super) fn goes_less_far_than(&self, other: &Moving) -> bool {
        self.on_own
            && other.on_own
            && compare_exact(
                self.distance.abs(),
                other.distance.abs(),
                "distances as given: equal ones are the same number",
            ) == Ordering::Less
    }

    /// Whether this face and `other` are one face of the image where they meet: both on one surface, facing one side,
    /// under one image ([`FaceImage::is_same_as`]).
    pub(super) fn is_one_with(&self, other: &Moving) -> bool {
        self.original == other.original && self.facing == other.facing && self.image.is_same_as(&other.image)
    }

    /// The face `face` under the image `image`.
    pub(super) fn of(face: FaceRef<'_>, image: &FaceImage) -> Moving {
        let own = image.carry.region(face.uv_box());
        let base = image.base.as_ref().unwrap_or(face.surface());
        let facing = if image.carry.mirrors() {
            face.facing().reversed()
        } else {
            face.facing()
        };
        Moving {
            surface: base.straight_beyond(own),
            original: face.surface().clone(),
            on_own: image.base.is_none() && image.carry.is_identity(),
            regular_as_own: image.similar || (image.base.is_none() && image.carry.is_identity()),
            carry: image.carry,
            distance: image.distance,
            signed: image.distance * facing.normal_sign(),
            facing,
            own,
            identity: image.is_identity(),
            image: image.clone(),
        }
    }

    /// Whether a point of the face can be followed while the image moves out: the image is the offset of the surface of
    /// the face, which holds the point at the distance 0. Not on the band of a blend, which exists over its sections only.
    pub(super) fn is_followed(&self) -> bool {
        self.on_own && !matches!(self.surface, Surface::Blend(_))
    }

    /// The offset of a cone that runs up to its apex, or is trimmed at its narrow end by a planar disc: the image runs
    /// up to its own apex, whichever side of the old one that lies on. At a disc the sharp ring is the
    /// intersection of the images. Its old feet may lie beyond the new apex. Only the wide end
    /// has to survive for the cone to carry the new ring or close over the disc.
    ///
    /// Returns no plan for other boundaries or changes of support. A cap at or beyond the
    /// apex vanishes and its ring closes on the cone through the ordinary gap construction.
    ///
    /// # Cost
    /// For a cone the disc test of its Loops and [`Moving::up_to_apex`]. Other images take constant time.
    pub(super) fn capped_cone(
        &self,
        face: FaceRef<'_>,
        needed: &Needed,
        index: &BTreeMap<FaceId, usize>,
        moving: &[Moving],
        gaps: &Gaps,
    ) -> Result<Option<FacePlan>, Stop> {
        if !matches!(self.surface, Surface::Cone(_)) {
            return Ok(None);
        }
        // Along v a cone widens.
        if self.surface.is_pole(self.own.min, LINEAR_RESOLUTION) {
            return Ok(self.up_to_apex(needed));
        }
        let discs = face.disc_loops();
        let Some(lane) = face
            .loops()
            .enumerate()
            .find(|(i, rim)| rim.winding().0 != 0 && discs.contains(i))
            .and_then(|(_, rim)| rim.lanes().next())
        else {
            return Ok(None);
        };
        let Some(cap) = lane.partner().map(|other| other.face()) else {
            return Ok(None);
        };
        if !lane.edge().is_ring() || cap.lanes().count() != 1 || !matches!(cap.surface(), Surface::Plane(_)) {
            return Ok(None);
        }
        let Some(plan) = self.up_to_apex(needed) else {
            return Ok(None);
        };
        let Surface::Cone(cone) = &plan.surface else {
            return Ok(None);
        };
        if !gaps.closes(lane.edge().id()) {
            let Some(&k) = index.get(&cap.id()) else {
                return Ok(None);
            };
            let plane = &moving[k];
            if !plane.on_own {
                return Ok(None);
            }
            // A plane cutting a closed ring crosses every generator on the same side of the apex.
            // Its parallel translate does so exactly while the axis meets it ahead of the apex.
            let normal = plane.surface.normal(0.0, 0.0);
            let d = normal.dot(plane.surface.eval(0.0, 0.0) - cone.apex()) + plane.signed;
            let reach = (self.own.max.y - self.own.min.y).abs();
            let gap = match normal.side_within(cone.frame().z(), reach, lane.edge().tolerance()) {
                Comparison::Greater => d,
                Comparison::Less => -d,
                Comparison::Within => return Ok(None),
            };
            match classify(gap, lane.edge().tolerance()) {
                Comparison::Greater => {}
                Comparison::Within | Comparison::Less => {
                    return Err(Stop::Gone(
                        vec![cap.id()],
                        Vec::new(),
                        SkinError::Collapses(lane.edge().id()),
                    ));
                }
            }
        }
        Ok(Some(plan))
    }

    /// The image of a cone over what is needed of it, with the room, as far as the image has it: up to its own apex,
    /// beyond which the image of the cone is turned inside out. None for a face on any other surface or moved to
    /// another one, and where the apex lies beyond the wide end of what is needed.
    ///
    /// # Cost
    /// One closed-form offset and the parameter reach of the planned region.
    pub(super) fn up_to_apex(&self, needed: &Needed) -> Option<FacePlan> {
        if !self.on_own || !matches!(self.surface, Surface::Cone(_)) {
            return None;
        }
        // Along v a cone widens.
        let widest = Box2::from_point(needed.region.max);
        let found = self.surface.offset(self.signed, widest).ok()?;
        let room = needed.widened(&self.surface, needed.room).translated(found.shift);
        let region = found.surface.domain(room).range;
        Some(FacePlan::over(self, found, region))
    }

    /// The image of the face as the points at its distance from its base surface, for one whose foot lies near `near`,
    /// a place of the base surface.
    pub(super) fn side(&self, near: Vec2) -> AtDistance<'_> {
        AtDistance {
            surface: &self.surface,
            distance: self.signed,
            near,
        }
    }

    /// [`Moving::side`] for one whose foot lies near the image of the place `uv` of the face.
    pub(super) fn side_at(&self, uv: Vec2) -> AtDistance<'_> {
        self.side(self.carry.point(uv))
    }

    /// The image of the place `uv` of the face: its point on the base surface at μ(`uv`), moved by the distance along
    /// the normal.
    pub(super) fn image_of(&self, uv: Vec2) -> Vec3 {
        let at = self.carry.point(uv);
        self.surface.eval(at.x, at.y) + self.surface.normal(at.x, at.y) * self.signed
    }

    /// The image of the curve of the face over `pcurve`, a curve in the parameter plane of its surface: at every
    /// parameter the image of the place there ([`Moving::image_of`]).
    pub(super) fn lifted(&self, pcurve: &PCurve) -> LiftedCurve<'_> {
        LiftedCurve {
            carrier: Carrier {
                surface: &self.surface,
                pcurve: self.carry.pcurve(pcurve),
            },
            lift: self.signed,
        }
    }

    /// The curve between the images of one edge under the faces of `pair`, whose curves in the parameter planes of the
    /// two faces are `pcurves` ([`BisectorCurve`]).
    ///
    /// # Preconditions
    /// Both faces are offset on their own surfaces by one distance
    /// ([`EdgeKind::Bisector`](super::kind::EdgeKind::Bisector)).
    pub(super) fn bisector<'m>(pair: [&'m Moving; 2], pcurves: [&PCurve; 2]) -> BisectorCurve<'m> {
        BisectorCurve::between([pair[0].lifted(pcurves[0]), pair[1].lifted(pcurves[1])])
    }

    /// How the image moves the point of the face at `uv`: from it to its image. For an offset on the surface of the
    /// face the distance along the normal of the face; otherwise the image less the point.
    ///
    /// # Cost
    /// A normal; for an image on another surface or with other parameters two evaluations and a normal.
    pub(super) fn displacement(&self, uv: Vec2) -> Vec3 {
        if self.identity {
            return Vec3::ZERO;
        }
        if self.on_own {
            return self.original.normal(uv.x, uv.y) * self.signed;
        }
        self.image_of(uv) - self.original.eval(uv.x, uv.y)
    }

    /// How far the image moves the point of the face at `uv` ([`Moving::displacement`]): for an offset on the surface
    /// of the face the distance as given.
    pub(super) fn moves(&self, uv: Vec2) -> f64 {
        if self.on_own {
            return self.distance.abs();
        }
        self.displacement(uv).length()
    }

    /// The unit normal of the base surface at the image of the place `uv` of the face, on the side the image faces.
    pub(super) fn normal_of(&self, uv: Vec2) -> Vec3 {
        let at = self.carry.point(uv);
        self.surface.normal(at.x, at.y) * self.facing.normal_sign()
    }

    /// The unit direction of the edge of `lane`, a lane of the face, as the image carries it at the place `t` of the
    /// edge (`uv` on the face): the tangent of the curve of the lane carried to the base surface, in the direction of
    /// the edge (not of the lane). The image of an edge under a turn is the edge turned, whatever the angle; under an
    /// offset on the surface of the face it runs as the edge does. None where the lane has no direction on the base
    /// surface there.
    ///
    /// # Cost
    /// The first derivatives of the curve of the lane and of the base surface.
    pub(super) fn carried_tangent(&self, lane: LaneRef<'_>, t: f64, uv: Vec2) -> Option<Vec3> {
        let direction = self.carry.direction(lane.pcurve().derivatives(t, 1).at(1));
        let at = self.carry.point(uv);
        let d = self.surface.derivatives(at.x, at.y, 1);
        (d.at(1, 0) * direction.x + d.at(0, 1) * direction.y).normalized()
    }
}
