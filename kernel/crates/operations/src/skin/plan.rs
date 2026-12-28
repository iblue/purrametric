//! The plan of a skin ([`Plan`]): the new geometry of every face, edge and vertex and the new edges between the points
//! of one vertex, made before the world changes and read as the body is built.

use pm_geometric_algorithms::SurfaceOffset;
use pm_geometric_algorithms::prelude::*;
use pm_geometry::{Curve, CurveEval, PCurve, PCurveEval, Surface, SurfaceEval};
use pm_numerics::{
    Box2, Comparison, MAX_LOCAL_TOL, Range, Vec2, Vec3, classify, compare_parameters, exceeds_local_tolerance,
    larger_tolerance,
};
use pm_oriented_geometry::prelude::*;
use pm_topology::{
    BlendKind, BlendSide, Direction, EdgeId, FaceId, FaceRef, Facing, LaneId, LaneRef, LoopId, VertexId,
};
use std::collections::{BTreeMap, BTreeSet};
use std::sync::Arc;

use super::SkinError;
use super::free_end::FreeEnd;
use super::gap::Gaps;
use super::image::Carry;
use super::mitre::Mitre;
use super::moving::Moving;
use super::step::StepPlan;

/// The image of a face: the offset of its base surface.
pub(super) struct FacePlan {
    /// The offset of its base surface.
    pub(super) surface: Surface,
    /// μ, from the parameters of the face to those of its base surface.
    pub(super) carry: Carry,
    /// What a point of the base surface moves by in the parameter plane to lie at its place on the offset.
    pub(super) shift: Vec2,
    /// The region of the offset the face may use.
    pub(super) region: Box2,
    /// The distance along the normal of the base surface.
    pub(super) signed: f64,
    /// How the image faces the offset.
    pub(super) facing: Facing,
    /// Whether the image is the identity: the surface of the face, with its curves.
    pub(super) identity: bool,
    /// Whether the base surface is the surface of the face, with its parameters.
    pub(super) on_own: bool,
    /// How far the offset may lie from the exact one.
    pub(super) deviation: f64,
}

impl FacePlan {
    /// The plan of an offset over `region` in the parameters of the offset.
    pub(super) fn over(moving: &Moving, found: SurfaceOffset, region: Box2) -> FacePlan {
        FacePlan {
            region,
            surface: found.surface,
            carry: moving.carry,
            shift: found.shift,
            signed: moving.signed,
            facing: moving.facing,
            identity: moving.identity,
            on_own: moving.on_own,
            deviation: found.deviation,
        }
    }

    /// What the image of `old` records of its blend. A parallel Surface of a round has the same centres. It remains
    /// a round where the images of both contacts still join the same Faces. A step at a contact breaks that relation.
    /// On a stationary Surface the section left when a support vanishes keeps its shape as an ordinary Face.
    /// For a moved Face, `contact` tests that the Lane survives on the image of its Edge between the images
    /// of its two Faces.
    ///
    /// # Cost
    /// O(Lanes), with one lookup among the vanished Faces per contact on a stationary section.
    /// One section allocation for a new radius.
    pub(super) fn blend(
        &self,
        old: FaceRef<'_>,
        gaps: &Gaps,
        contact: impl Fn(LaneRef<'_>) -> bool,
    ) -> Option<BlendKind> {
        let blend = old.blend()?;
        if self.identity {
            let vanished = |side| {
                let mut contacts = old.lanes().filter(|lane| lane.blend_side() == Some(side)).peekable();
                contacts.peek().is_some()
                    && contacts.all(|lane| lane.partner().is_some_and(|p| gaps.holds_face(p.face().id())))
            };
            if matches!(blend, BlendKind::Section(..)) && (vanished(BlendSide::Left) || vanished(BlendSide::Right)) {
                return None;
            }
            return Some(blend.clone());
        }
        if !self.on_own {
            return None;
        }
        let radius = self.surface.tube_radius()?;
        match blend {
            BlendKind::Section(section, edge) => {
                if !section.is_ball_arc() {
                    return None;
                }
                let mut left = false;
                let mut right = false;
                for lane in old.lanes() {
                    let Some(side) = lane.blend_side() else { continue };
                    if !contact(lane) {
                        return None;
                    }
                    match side {
                        BlendSide::Left => left = true,
                        BlendSide::Right => right = true,
                    }
                }
                (left && right).then(|| BlendKind::Section(Arc::new(section.with_ball_radius(radius)), edge.clone()))
            }
            BlendKind::Corner | BlendKind::End => old.lanes().all(contact).then(|| blend.clone()),
        }
    }

    /// The curve `pcurve` of the face in its parameter plane where it lies on the offset: under μ, then moved by the
    /// shift.
    pub(super) fn carried(&self, pcurve: &PCurve) -> PCurve {
        self.carry.pcurve(pcurve).shifted(self.shift)
    }

    /// The unit normal of the offset at `uv`, a place of it, on the side the image faces.
    pub(super) fn normal(&self, uv: Vec2) -> Vec3 {
        self.surface.normal(uv.x, uv.y) * self.facing.normal_sign()
    }

    /// The largest magnitude of a normal curvature of the offset at `uv`, a place of it
    /// ([`pm_geometry::Principal::largest_magnitude`]); 0 where it has no normal there.
    ///
    /// # Cost
    /// The second derivatives of the offset.
    pub(super) fn bend_at(&self, uv: Vec2) -> f64 {
        self.surface
            .derivatives(uv.x, uv.y, 2)
            .fundamental_forms()
            .map_or(0.0, |forms| forms.principal().largest_magnitude())
    }
}

/// The new geometry of an edge.
pub(super) struct EdgePlan {
    /// Its new curve.
    pub(super) curve: Curve,
    /// The parameters of the new curve near which the old start and the old end of the edge lie.
    pub(super) at: [f64; 2],
    /// Per lane of the edge in the faces given, its curve on the offset of its face.
    pub(super) lanes: Vec<(LaneId, PCurve)>,
    /// Whether the new curve runs against the old one.
    pub(super) reversed: bool,
    /// The range of the new curve over which it is the branch of the intersection of the offsets of its two faces that
    /// continues the edge; none for an image, which runs on as its curve does.
    pub(super) span: Option<(f64, f64)>,
    /// For a branch that closes while the edge does not: the parameter of the known point the branch was followed
    /// from, which lies between the ends of the edge. The branch runs over one period, and an end of the edge has
    /// its parameter in the turn in which the edge reaches it from that point ([`EdgePlan::in_turn`]).
    pub(super) around: Option<f64>,
    /// Whether the whole branch exceeds the storage limit. In that case the input tolerance
    /// governs placement and both Lanes need a proof over the retained interval.
    pub(super) verify_trim: bool,
    /// The tolerance of the new Edge, provisional until the ends are placed.
    pub(super) tol: f64,
}

impl EdgePlan {
    /// The parameter of the end `end` of the edge (0 its start, 1 its end) on its new curve where that is an image,
    /// which keeps the parameters of the edge; none on a branch.
    pub(super) fn own_end(&self, end: usize) -> Option<f64> {
        self.span.is_none().then_some(self.at[end])
    }

    /// The interval between the proposed parameters of the old start and end, in Curve order.
    /// A closed intersection branch can wrap through one period. An unresolved or reversed
    /// interval leaves no Edge.
    pub(super) fn ordered_range(&self, ends: (f64, f64)) -> Option<(f64, f64)> {
        let (lo, hi) = if self.reversed { (ends.1, ends.0) } else { ends };
        // On a branch that closes while the edge does not, the edge runs less than one turn. The turns of its ends are
        // those in which the old edge reaches them from the known point it was followed from ([`EdgePlan::in_turn`]);
        // where the new edge no longer runs through that point (it keeps a short part of the old one, beside the
        // point), its ends lie whole turns too far apart, and its end is taken back by those turns.
        let hi = match (self.span, self.around) {
            (Some((t0, t1)), Some(_)) if compare_parameters(lo, hi) == Comparison::Less => {
                let period = t1 - t0;
                hi - period * ((hi - lo) / period).floor()
            }
            _ => hi,
        };
        match compare_parameters(lo, hi) {
            Comparison::Less => Some((lo, hi)),
            Comparison::Within | Comparison::Greater => None,
        }
    }

    /// One turn of the new curve from the parameter `from`, ascending, for a branch that closes while the edge does not
    /// ([`EdgePlan::around`]); none for any other curve.
    pub(super) fn once_around(&self, from: f64) -> Option<(f64, f64)> {
        let ((lo, hi), _) = self.span.zip(self.around)?;
        Some((from, from + (hi - lo)))
    }

    /// The tolerance of the intersection between its final ends. The error of a fitted branch is
    /// measured against its guide. On a trimmed span the distance between its Curve and a PCurve
    /// lifted onto the Face can exceed that estimate. In that case bound the distance over the
    /// entire interval. None if it cannot be held within the local tolerance limit.
    ///
    /// # Cost
    /// One deviation measurement per fitted Lane. An excess on a Lane requires an interval
    /// check there. An excess on the full branch requires one on both Lanes.
    pub(super) fn trimmed_tolerance<'a>(
        &self,
        (lo, hi): (f64, f64),
        surface_of: impl Fn(LaneId) -> &'a Surface,
    ) -> Option<f64> {
        let mut tol = self.tol;
        let [(first, a), (second, b)] = &self.lanes[..] else {
            unreachable!("an intersection has a Lane on each of its two Faces");
        };
        if !self.verify_trim
            && !matches!(self.curve, Curve::Nurbs(_))
            && !matches!(a, PCurve::Nurbs2(_))
            && !matches!(b, PCurve::Nurbs2(_))
        {
            return Some(tol);
        }
        let sides = [(surface_of(*first), a), (surface_of(*second), b)];
        let measured = self.curve.deviations_on_surfaces(sides, lo, hi);
        for ((surface, pcurve), deviation) in sides.into_iter().zip(measured) {
            if self.verify_trim || pm_numerics::exceeds_stored_tolerance(deviation, self.tol) {
                if exceeds_local_tolerance(deviation) {
                    return None;
                }
                let allowed = Range::new(deviation, MAX_LOCAL_TOL);
                let bound = self.curve.verified_on_surface(surface, pcurve, lo, hi, allowed).ok()?;
                tol = larger_tolerance(tol, bound);
            }
        }
        Some(tol)
    }

    /// The parameter `t` of the new curve as that of the end `end` of the edge (0 its start, 1 its end). On a branch
    /// that closes while the edge does not, a point has a parameter per turn; the edge runs from its start through
    /// the known point it was followed from to its end within one turn, so the parameter of an end is the one before
    /// that point for the end the curve runs from, and the one after it for the other. Any other curve keeps `t`.
    ///
    /// # Preconditions
    /// On a branch, `t` lies in its range.
    pub(super) fn in_turn(&self, end: usize, t: f64) -> f64 {
        let (Some((lo, hi)), Some(from)) = (self.span, self.around) else {
            return t;
        };
        let period = hi - lo;
        // The curve runs from the start of the edge to its end, or against it.
        let before = (end == 0) != self.reversed;
        match (compare_parameters(t, from), before) {
            (Comparison::Greater, true) => t - period,
            (Comparison::Less, false) => t + period,
            (Comparison::Less | Comparison::Within, true) | (Comparison::Greater | Comparison::Within, false) => t,
        }
    }
}

/// What a new edge of a skin is the image of.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub(super) enum Image {
    /// An edge of the faces given, with one new curve.
    Of(EdgeId),
    /// A step edge on the offset of one of its faces: a step has an image on each.
    Step(EdgeId, FaceId),
}

impl Image {
    /// The image of the edge of `lane` on the offset of the face of the lane.
    pub(super) fn of_lane(lane: LaneRef<'_>, steps: &BTreeSet<EdgeId>) -> Image {
        let edge = lane.edge().id();
        if steps.contains(&edge) {
            Image::Step(edge, lane.face().id())
        } else {
            Image::Of(edge)
        }
    }

    /// The edge of the faces given.
    pub(super) fn edge(self) -> EdgeId {
        match self {
            Image::Of(edge) | Image::Step(edge, _) => edge,
        }
    }
}

/// The new points of a vertex: one, or several where it lies at a step
/// ([`step_vertex_plan`](super::step::step_vertex_plan)), where nothing goes on beyond an edge whose faces part
/// ([`super::mitre`]) or its edges do not meet in one point ([`super::split`]), with the point and the parameter of
/// every new edge that ends at it, per end of the edge (0 its start, 1 its end), and the edges between its points.
pub(super) struct VertexPlan {
    /// The points with their tolerances.
    pub(super) points: Vec<(Vec3, f64)>,
    pub(super) on: BTreeMap<(Image, usize), (usize, f64)>,
    pub(super) corners: Vec<CornerPlan>,
    /// The mitres over the edges between faces that part there, in the order of the fan of its corners
    /// ([`super::mitre`]).
    pub(super) mitres: Vec<Mitre>,
    /// What stands free at a vertex of the boundary where the wall over one face of an edge ends before the other
    /// ([`super::free_end`]); none anywhere else.
    pub(super) free_end: Option<FreeEnd>,
}

impl VertexPlan {
    /// The new edges `rest` between its points (each by its number among [`VertexPlan::corners`], with a curve on a
    /// face) in the order of a path from the point `at`, each from where the one before it ended, with its direction
    /// along the path; those the path does not reach are left out.
    ///
    /// # Cost
    /// O(edges²) for the edges of `rest`.
    pub(super) fn path<'p>(
        &self,
        mut at: usize,
        mut rest: Vec<(usize, &'p PCurve)>,
    ) -> Vec<(usize, Direction, &'p PCurve)> {
        let mut path = Vec::with_capacity(rest.len());
        while let Some(next) = rest.iter().position(|(k, _)| self.corners[*k].ends.contains(&at)) {
            let (k, pcurve) = rest.swap_remove(next);
            let ends = self.corners[k].ends;
            let (direction, to) = if at == ends[0] {
                (Direction::Along, ends[1])
            } else {
                (Direction::Against, ends[0])
            };
            path.push((k, direction, pcurve));
            at = to;
        }
        path
    }
}

/// A new edge between two points of a vertex: the end of a step face, shared with a face whose corner it splits, with
/// another step face or with a mitre; the edge between two faces that become neighbours; an edge of a face beside a
/// mitre; or a free edge of a face or of a step face at the boundary.
///
/// Invariant: `ends` are two different points of the vertex; the curve runs from the first to the second over `range`.
/// It has two faces in `faces` and `steps` together, or one, with a mitre beside it or as a free edge. Established by
/// [`step_vertex_plan`](super::step::step_vertex_plan), [`split_vertex_plan`](super::split::split_vertex_plan),
/// [`mitred_plan`](super::mitre::mitred_plan) and [`free_end_plan`](super::free_end::free_end_plan).
pub(super) struct CornerPlan {
    pub(super) ends: [usize; 2],
    pub(super) curve: Curve,
    pub(super) range: (f64, f64),
    /// The faces of the skin it bounds: the face, where it hangs in a loop of the face, and its curve on the offset of
    /// the face.
    pub(super) faces: Vec<(FaceId, Hang, PCurve)>,
    /// The step edges whose step faces it closes.
    pub(super) steps: Vec<EdgeId>,
    pub(super) tol: f64,
}

/// Where a new edge between two points of a vertex hangs in a loop of one of its faces.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub(super) enum Hang {
    /// After this lane into the vertex, alone or with further new edges of that corner of the face.
    After(LaneId),
    /// In the loop that replaces this loop of the face, all of whose lanes lie on edges of a gap (the loop of an inner
    /// face of an annulus, [`super::split`]): a loop of new edges only.
    Around(LoopId),
}

/// The plan of a skin: the new geometry of every object, in the order of [`super::Skin`], with the range of every new
/// edge between its new vertices in the direction of its new curve.
///
/// Invariant: a plan that exists can be built: every edge keeps a length, every curve is defined over its range, and
/// every tolerance of an edge and of a point of a vertex is within the bound of the world. A plan without faces has
/// no edges, vertices or steps either, and at least one gap. Established by [`planned`](super::planned::planned).
pub(crate) struct Plan {
    pub(super) faces: Vec<(FaceId, FacePlan)>,
    pub(super) edges: Vec<(Image, EdgePlan)>,
    /// Per node, by the vertex that names it.
    pub(super) vertices: Vec<(VertexId, VertexPlan)>,
    pub(super) ranges: Vec<(f64, f64)>,
    pub(super) steps: Vec<StepPlan>,
    /// The faces that vanish, with their edges and the vertices they draw together: they have no plan.
    pub(super) gaps: Gaps,
}

impl Plan {
    /// The plan in which every face vanishes, into `gaps`: nothing is left of the faces.
    ///
    /// # Preconditions
    /// `gaps` holds a face.
    pub(super) fn nothing(gaps: Gaps) -> Plan {
        assert!(
            gaps.first_cause().is_some(),
            "nothing is left of faces only where they vanish"
        );
        Plan {
            faces: Vec::new(),
            edges: Vec::new(),
            vertices: Vec::new(),
            ranges: Vec::new(),
            steps: Vec::new(),
            gaps,
        }
    }

    /// The vertex that names the node the plan draws `vertex` into: the one of the lowest ID among the vertices its
    /// gaps draw together with it, or the vertex itself ([`super::gap`]). The edges between the points of a node are
    /// those of [`super::Skin::corners`] under that vertex.
    ///
    /// # Cost
    /// O(log vertices of the gaps).
    pub(crate) fn node_of(&self, vertex: VertexId) -> VertexId {
        self.gaps.node_of(vertex)
    }

    /// Where every face of the plan vanishes, so that nothing is left of them, the failure that showed the first gap
    /// (the gap of the lowest face ID); none where a face is left.
    pub(crate) fn nothing_left(&self) -> Option<SkinError> {
        if self.faces.is_empty() {
            self.gaps.first_cause()
        } else {
            None
        }
    }

    /// The new curve of the edge `edge` of the faces of the plan, its range on it, and whether it runs against the
    /// old curve. None where a gap draws the edge into a point ([`super::gap`]).
    ///
    /// # Preconditions
    /// The edge is one of the faces the plan was made for, and no step: the faces on its sides move by one distance.
    pub(crate) fn edge(&self, edge: EdgeId) -> Option<(&Curve, (f64, f64), bool)> {
        let at = self.edges.iter().position(|(image, _)| *image == Image::Of(edge))?;
        Some((&self.edges[at].1.curve, self.ranges[at], self.edges[at].1.reversed))
    }

    /// The point of the vertex `vertex` at which the image of the edge `edge` ends at its end `end` (0 its start, 1 its
    /// end): its index among the points of the vertex and the point.
    ///
    /// # Preconditions
    /// The vertex is one of the faces the plan was made for, and the edge, no step, ends there at `end`.
    pub(crate) fn end_point(&self, vertex: VertexId, edge: EdgeId, end: usize) -> (usize, Vec3) {
        let plan = self.vertex_plan(vertex);
        let (k, _) = plan.on[&(Image::Of(edge), end)];
        (k, plan.points[k].0)
    }

    /// The mitres at the vertex `vertex` of the boundary of the faces, over the edges between faces that part there, in
    /// the order of the faces around it from the one whose lane along the boundary ends at the vertex; none where the
    /// sides over its two boundary edges meet in a line.
    ///
    /// # Preconditions
    /// The vertex is one of the faces the plan was made for.
    pub(crate) fn mitres(&self, vertex: VertexId) -> &[Mitre] {
        &self.vertex_plan(vertex).mitres
    }

    /// What stands free at the vertex `vertex` of the boundary of the faces, where the wall over one face of an edge
    /// ends before that over the other ([`FreeEnd`]); none anywhere else.
    ///
    /// # Preconditions
    /// The vertex is one of the faces the plan was made for.
    pub(crate) fn free_end(&self, vertex: VertexId) -> Option<&FreeEnd> {
        self.vertex_plan(vertex).free_end.as_ref()
    }

    /// The first vertex of the plan at which the wall of the skin has a flap ([`super::free_end::Flap`]): a part of the
    /// offset of a face beyond the skin the plan builds, which only a wall holds. None where the skin is the whole
    /// offset.
    pub(crate) fn flap(&self) -> Option<VertexId> {
        let has_flap = |plan: &VertexPlan| plan.free_end.as_ref().is_some_and(|free| free.flap.is_some());
        self.vertices.iter().find(|(_, plan)| has_flap(plan)).map(|&(id, _)| id)
    }

    /// The new edge `corner` between two points of the vertex `vertex`: its two points, by their indices, in the
    /// direction of its curve, the curve and its range.
    ///
    /// # Preconditions
    /// The vertex is one of the faces the plan was made for, and the edge one of its new edges.
    pub(crate) fn corner(&self, vertex: VertexId, corner: usize) -> ([usize; 2], &Curve, (f64, f64)) {
        let corner = &self.vertex_plan(vertex).corners[corner];
        (corner.ends, &corner.curve, corner.range)
    }

    /// The point `point` of the vertex `vertex`.
    ///
    /// # Preconditions
    /// The vertex is one of the faces the plan was made for, and the point one of its points.
    pub(crate) fn point(&self, vertex: VertexId, point: usize) -> Vec3 {
        self.vertex_plan(vertex).points[point].0
    }

    /// The tolerance of the point `point` of the vertex `vertex`: the new edges that end there end within it.
    ///
    /// # Preconditions
    /// The vertex is one of the faces the plan was made for, and the point one of its points.
    pub(crate) fn point_tolerance(&self, vertex: VertexId, point: usize) -> f64 {
        self.vertex_plan(vertex).points[point].1
    }

    /// The plan of the vertex `vertex`.
    ///
    /// # Preconditions
    /// The vertex is one of the faces the plan was made for.
    fn vertex_plan(&self, vertex: VertexId) -> &VertexPlan {
        let node = self.gaps.node_of(vertex);
        &self
            .vertices
            .iter()
            .find(|(id, _)| *id == node)
            .expect("a vertex of the faces of the plan")
            .1
    }
}

/// The parameter of the new curve `plan` of an edge at `point`, a point the end `end` of the edge (0 its start, 1 its
/// end) is to lie at, with the distance of the point from the curve there: on a branch the foot of the point, in the
/// turn of that end ([`EdgePlan::in_turn`]); on an image `known`, the parameter of the place the point was found at.
/// None for an image without that parameter, and where the curve is not defined there.
///
/// # Cost
/// One projection onto a branch; one evaluation.
pub(super) fn at_point(plan: &EdgePlan, end: usize, point: Vec3, known: Option<f64>) -> Option<(f64, f64)> {
    let t = match (plan.span, known) {
        (Some((lo, hi)), _) => plan.in_turn(end, plan.curve.project(point, lo, hi).0),
        (None, Some(t)) => t,
        (None, None) => return None,
    };
    plan.curve.domain(t, t).range?;
    Some((t, plan.curve.eval(t).dist(point)))
}

/// Whether the new curve `plan` of an edge passes a point that lies the distance `off` from it and has the tolerance
/// `tol`: within both tolerances.
pub(super) fn passes(plan: &EdgePlan, off: f64, tol: f64) -> bool {
    match classify(off, plan.tol + tol) {
        Comparison::Less | Comparison::Within => true,
        Comparison::Greater => false,
    }
}

#[cfg(test)]
mod tests {
    use crate::skin_tests::{face_facing, lanes_between};
    use pm_geometry::Frame;
    use pm_geometry::{Circle, Line, Plane};
    use pm_numerics::LINEAR_RESOLUTION;
    use pm_numerics::sin_cos;
    use pm_topology::World;
    use std::f64::consts::TAU;

    use super::*;

    #[test]
    fn a_branch_that_closes_while_its_edge_does_not_goes_once_around_from_any_parameter() {
        assert_eq!(on_a_circle(Some(1.0), false).once_around(0.5), Some((0.5, 0.5 + TAU)));
        assert_eq!(on_a_circle(Some(1.0), true).once_around(-0.5), Some((-0.5, TAU - 0.5)));
        assert_eq!(on_a_circle(None, false).once_around(0.5), None);
    }

    /// The plan of an edge on the unit circle about z, a branch over one period from 0, followed from `around` where
    /// the branch closes while the edge does not.
    fn on_a_circle(around: Option<f64>, reversed: bool) -> EdgePlan {
        let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
        EdgePlan {
            curve: Curve::Circle(Circle::new(frame, 1.0)),
            at: [0.0, 0.0],
            lanes: Vec::new(),
            reversed,
            span: Some((0.0, TAU)),
            around,
            verify_trim: false,
            tol: LINEAR_RESOLUTION,
        }
    }

    #[test]
    fn only_a_proven_trim_can_keep_a_branch_with_an_excess_beyond_its_ends() {
        let mut world = World::new();
        let body = crate::boolean_tests::block(&mut world, 1, Vec3::ZERO, Vec3::new(2.0, 1.0, 1.0));
        let side = face_facing(&world, body, -Vec3::Y);
        let top = face_facing(&world, body, Vec3::Z);
        let [a, b] = lanes_between(&world, side, top).map(|lane| lane.id());
        let plane = |normal| {
            Surface::Plane(Plane::new(
                Frame::new(Vec3::ZERO, normal, Vec3::X).expect("perpendicular axes"),
            ))
        };
        let planes = [plane(Vec3::Z), plane(-Vec3::Y)];
        let surface = |lane| &planes[usize::from(lane == b)];
        let path = |slope| PCurve::Line2(pm_geometry::Line2::new(Vec2::ZERO, Vec2::new(1.0, slope)));
        let mut plan = EdgePlan {
            curve: Curve::Line(Line::new(Vec3::ZERO, Vec3::X)),
            at: [0.0, 2.0],
            lanes: vec![(a, path(0.0)), (b, path(MAX_LOCAL_TOL))],
            reversed: false,
            span: Some((0.0, 2.0)),
            around: None,
            verify_trim: true,
            tol: LINEAR_RESOLUTION,
        };
        for _ in 0..2 {
            let tol = plan.trimmed_tolerance((0.0, 0.5), surface).expect("both Lanes hold");
            assert!((0.5 * MAX_LOCAL_TOL..=MAX_LOCAL_TOL).contains(&tol));
            assert_eq!(plan.trimmed_tolerance((0.0, 2.0), surface), None);
            plan.lanes.swap(0, 1);
        }
    }

    #[test]
    fn an_end_of_an_edge_on_a_closed_branch_lies_in_the_turn_the_edge_reaches_it_in() {
        // An edge along the circle, followed from the parameter 2: its start lies before 2, its end after it. The
        // parameter 6 as its start is the one a turn back, the parameter 1 as its end the one a turn on.
        let along = on_a_circle(Some(2.0), false);
        assert_eq!(along.in_turn(0, 1.0), 1.0);
        assert_eq!(along.in_turn(0, 6.0), 6.0 - TAU);
        assert_eq!(along.in_turn(1, 3.0), 3.0);
        assert_eq!(along.in_turn(1, 1.0), 1.0 + TAU);
        // Against the circle its start lies after 2 and its end before it.
        let against = on_a_circle(Some(2.0), true);
        assert_eq!(against.in_turn(0, 3.0), 3.0);
        assert_eq!(against.in_turn(0, 1.0), 1.0 + TAU);
        assert_eq!(against.in_turn(1, 1.0), 1.0);
        assert_eq!(against.in_turn(1, 6.0), 6.0 - TAU);
        // A branch that does not close keeps the parameter.
        assert_eq!(on_a_circle(None, false).in_turn(0, 6.0), 6.0);
    }

    #[test]
    fn a_point_before_the_start_of_the_period_has_the_parameter_of_the_end_it_is() {
        // The point of the circle 0.3 before the start of its period: as the start of the edge it lies at −0.3, as
        // its end a turn on; on a branch that does not close it is the foot in the range.
        let (sin, cos) = sin_cos(-0.3);
        let point = Vec3::new(cos, sin, 0.0);
        let plan = on_a_circle(Some(2.0), false);
        let (start, off) = at_point(&plan, 0, point, None).expect("on the circle");
        assert!((start + 0.3).abs() < 1e-12 && off < 1e-12, "{start} {off}");
        let (end, off) = at_point(&plan, 1, point, None).expect("on the circle");
        assert!((end - (TAU - 0.3)).abs() < 1e-12 && off < 1e-12, "{end} {off}");
        let (foot, _) = at_point(&on_a_circle(None, false), 0, point, None).expect("on the circle");
        assert!((foot - (TAU - 0.3)).abs() < 1e-12, "{foot}");
    }
}
