//! Ends of circular bands on a sheet. The two sides of the removed rim interval meet at the
//! original chain Vertex. Each follows consecutive one-Lane Edges to its own exit, those of its support and of Faces
//! that go on smoothly from it for the ball: how a support is divided into Faces changes nothing about the end.
//! A contact that goes on beside its rim has no exit, and the band no end that leaves the opening as it is.

use std::collections::{BTreeMap, BTreeSet};

use pm_face_algorithms::{Crossing, FaceAlgorithmsEdgeRef, Transition};
use pm_geometry::{PCurve, PCurveEval, SurfaceEval};
use pm_numerics::{
    Comparison, MODEL_SPACING, Range, clamp_exact, classify, larger_tolerance, same_parameter, total_order_key,
};
use pm_topology::{Direction, EdgeId, FaceId, FaceRef, LaneId, LaneRef, VertexId, World};

use super::{
    BlendError, Builder, CapPoint, CapPointOn, CornerOn, PieceCap, PieceCaps, PieceEnd, SectionStop, SheetCurveKind,
    SheetUse, TracedPiece, on_support,
};

/// A contiguous stretch of the sheet rim on one side of the selected Edge. Established by walking the Loops from
/// the Lane of that Edge. The direction is that of the Lane uses relative to the walk.
struct RimArm {
    /// The one-Lane Edges of the stretch by their Lanes, with their place in the order of the walk.
    lanes: BTreeMap<LaneId, usize>,
    /// The first of them.
    first: Option<EdgeId>,
    /// The Faces the walk runs along.
    faces: BTreeSet<FaceId>,
    outward: bool,
}

impl RimArm {
    /// The one-Lane Edges accessible from `v` on the side of `lane`, the Lane of the selected Edge. Over a paired Edge
    /// that is smooth for the ball of `radius` where the walk comes to it, the walk goes on along the Face beyond. Any
    /// other paired Edge ends it, even if the same rim returns to this Face.
    ///
    /// # Cost
    /// One search for the position of the Lane per Face and O(n log n) for the n Lanes walked.
    fn from_lane(world: &World, lane: LaneRef<'_>, v: VertexId, radius: f64) -> Self {
        let outward = lane.end_vertex().is_some_and(|end| end.id() == v);
        let mut arm = Self {
            lanes: BTreeMap::new(),
            first: None,
            faces: BTreeSet::from([lane.face().id()]),
            outward,
        };
        let next = |lane: LaneRef<'_>| {
            let boundary = lane.r#loop().data().lanes();
            let step = if outward { 1 } else { boundary.len() - 1 };
            world.lane(boundary[(lane.position() + step) % boundary.len()])
        };
        let mut walked = BTreeSet::from([lane.id()]);
        let mut at = next(lane);
        while walked.insert(at.id()) {
            let edge = at.edge();
            at = match at.partner() {
                None => {
                    arm.first.get_or_insert(edge.id());
                    arm.lanes.insert(at.id(), arm.lanes.len());
                    next(at)
                }
                Some(partner) => {
                    let reached = if outward { at.range().0 } else { at.range().1 };
                    if !edge.joins_smoothly_at(reached, radius) {
                        break;
                    }
                    walked.insert(partner.id());
                    arm.faces.insert(partner.face().id());
                    next(partner)
                }
            };
        }
        arm
    }

    /// The first event reached from the chain Vertex on the old rim. Both ends of a band may
    /// meet the same contiguous interval of the rim. Walking from opposite ends then gives
    /// different events. An overlap, an unresolved order or a touch gives no transverse exit.
    ///
    /// # Cost
    /// Two passes over the event spans with one lookup per span, no allocation.
    fn first_exit<'a>(
        &self,
        face: FaceRef<'_>,
        crossings: &'a [Crossing],
        v: VertexId,
    ) -> Result<Option<&'a Crossing>, BlendError> {
        let hits = crossings.iter().enumerate().flat_map(|(i, event)| {
            event.lanes.iter().filter_map(move |span| {
                let lane = face.lane_at(span.lane);
                let &step = self.lanes.get(&lane.id())?;
                let forward = (lane.direction() == Direction::Along) == self.outward;
                let sign = if forward { 1.0 } else { -1.0 };
                let position = pm_numerics::smaller_exact(
                    sign * span.lane_t0,
                    sign * span.lane_t1,
                    "the leading bound of a single Lane span in travel order",
                );
                Some((step, position, i))
            })
        });
        let Some((first, t, i)) = hits.clone().min_by_key(|&(step, u, _)| (step, total_order_key(u))) else {
            return Ok(None);
        };
        let mut hits = hits;
        let unique = !hits.any(|(step, u, j)| step == first && i != j && same_parameter(t, u));
        let exit = &crossings[i];
        if !unique || !exit.in_a_point() {
            return Err(BlendError::NoCap(v));
        }
        Ok(Some(exit))
    }
}

/// Whether the chain of `piece` ends at its Vertex `v` on the open boundary of a sheet, with free Edges on both sides of
/// its Edge, and the Face `beyond` carries on one of its supports there up to those free Edges, over Edges that are
/// smooth for the ball. Such a Face closes nothing: the contact goes on over it until it leaves the sheet.
///
/// # Cost
/// Two rim walks.
pub(super) fn carries_on_to_the_rim(world: &World, piece: &TracedPiece, v: VertexId, beyond: FaceId) -> bool {
    let arms = || {
        world
            .edge(piece.edge)
            .lanes()
            .map(|lane| RimArm::from_lane(world, lane, v, piece.radius))
    };
    arms().all(|arm| arm.first.is_some()) && arms().any(|arm| arm.faces.contains(&beyond))
}

/// A piece of a chain in travel order from an open end. Side indices and the parameter
/// increase relative to the Edge of the piece, which may run either way along the chain.
#[derive(Clone, Copy)]
struct Step {
    piece: usize,
    end: usize,
}

impl Step {
    /// The adjacent station along the same two supports, or along the same Edge on the supports before a change. The
    /// joint can reverse both the direction of travel and the order of the contacts.
    fn next(self, pieces: &[TracedPiece], ends: &[[PieceEnd; 2]]) -> Option<Self> {
        let PieceEnd::Joint(piece, end) = ends[self.piece][1 - self.end] else {
            return None;
        };
        let next = Self { piece, end };
        let a = &pieces[self.piece];
        let b = &pieces[piece];
        let same = a.edge == b.edge || (0..2).all(|s| a.supports[s] == b.supports[self.side_on(next, s)]);
        (same && b.has_cap_contacts()).then_some(next)
    }

    /// The first station from this one on that rolls on both Faces of its Edge: behind the changes of support at the
    /// end of the chain. With the Lanes of that Edge on the two sides of the station this one is.
    ///
    /// # Cost
    /// O(1) per piece passed.
    fn at_the_edge<'w>(
        mut self,
        world: &'w World,
        pieces: &[TracedPiece],
        ends: &[[PieceEnd; 2]],
    ) -> Option<(Self, [LaneRef<'w>; 2])> {
        let start = self;
        // An open chain has no cycle of joints.
        loop {
            let piece = &pieces[self.piece];
            let edge = world.edge(piece.edge);
            if let [Some(a), Some(b)] = piece.supports.map(|f| edge.lane_in(f)) {
                let lanes = [a, b];
                return Some((self, [0, 1].map(|side| lanes[start.side_on(self, side)])));
            }
            self = self.next(pieces, ends)?;
        }
    }

    /// The side on another piece corresponding to this piece's side.
    fn side_on(self, other: Self, side: usize) -> usize {
        if self.end == other.end { side } else { 1 - side }
    }
}

impl TracedPiece {
    /// The angular place of the specified fraction of the section, measured from the left contact.
    ///
    /// # Preconditions
    /// `u` is a regular station and `share` is in the unit interval.
    ///
    /// # Cost
    /// Two evaluations of contact PCurves.
    pub(in crate::blend) fn at_fraction(&self, u: f64, share: f64) -> f64 {
        (1.0 - share) * self.rim_place(0, u) + share * self.rim_place(1, u)
    }

    /// The end of a fragment of the exposed Curve on a joint, using this piece's section.
    fn rim_joint(&self, u: f64, share: f64) -> CapPoint {
        let blend = &self.blended;
        let uv = blend.on_surface(u, self.at_fraction(u, share));
        CapPoint {
            position: blend.surface.eval(uv.x, uv.y),
            tol: larger_tolerance(self.contact_tolerance(0), self.contact_tolerance(1)),
            on: CapPointOn::Joint(share),
        }
    }
}

impl Builder<'_> {
    /// Finds the actual exit along an arm, within the given piece. A hit on another rim does not end this arm, nor
    /// does a hit at which the retained contact would lie outside the support: a rim that runs all around the sheet
    /// comes to the contact at the other end of the chain as well.
    fn arm_exit(
        &mut self,
        (step, piece): (Step, &TracedPiece),
        side: usize,
        arm: &RimArm,
        v: VertexId,
    ) -> Result<Option<(CapPoint, f64)>, BlendError> {
        let support = piece.supports[side];
        let face = self.world.face(support);
        let crossings = &self.contact_events((step.piece, piece), side)?.all;
        let Some(crossing) = arm.first_exit(face, crossings, v)? else {
            return Ok(None);
        };
        let entering = step.end == 0;
        let expected = if entering {
            Transition::Entering
        } else {
            Transition::Leaving
        };
        if crossing.kind != expected {
            return Ok(None);
        }
        let (position, tol, on) = Self::crossing_site(face, piece.contact(side), crossing, entering);
        let on = match on {
            CornerOn::Vertex(vertex) => CapPointOn::Vertex(vertex),
            CornerOn::Edge(edge, t) => CapPointOn::Edge(edge, t),
            CornerOn::Nothing => unreachable!("a crossing of the rim lies on its Edge or Vertex"),
        };
        let u = if entering { crossing.t1 } else { crossing.t0 };
        Ok(Some((CapPoint { position, tol, on }, u)))
    }

    /// Traces the unique section between two exits on the exposed boundary through `v`. False where no free Edge
    /// leaves `v` on either side of the chain.
    /// Measures the distance along the entire run before dividing the turn at its joints.
    /// The arm entering `v` gives the start of the replacement in travel order.
    ///
    /// # Errors
    /// [`BlendError::SheetOpen`] where a contact goes on over its support beside the free Edges on its side.
    /// [`BlendError::NoSection`] where it has left that support before the end of the chain already, over a rim that
    /// runs along the band: the support is narrower than the blend.
    /// [`BlendError::NoCap`] where a wall stands on one side only, for an ambiguous pair or an unsupported section.
    /// The crossing and fit failures of the contacts retain their incident Edge.
    ///
    /// # Cost
    /// Two rim walks and, per visited piece, at most two crossing queries and one fit.
    pub(super) fn rim_caps(
        &mut self,
        (pieces, ends): (&[TracedPiece], &[[PieceEnd; 2]]),
        (i, k, v): (usize, usize, VertexId),
        found: &mut PieceCaps,
    ) -> Result<bool, BlendError> {
        let world = self.world;
        let piece = &pieces[i];
        let start = Step { piece: i, end: k };
        let Some((beside, lanes)) = start.at_the_edge(world, pieces, ends) else {
            return Ok(false);
        };
        let radius = self.chains[piece.chain].radius;
        let arms = lanes.map(|lane| RimArm::from_lane(world, lane, v, radius));
        if arms.iter().all(|arm| arm.lanes.is_empty()) {
            return Ok(false);
        }
        let fail = || BlendError::NoCap(v);
        let no_exit = |side: usize| match arms[side].first {
            // A wall stands beside the support.
            None => fail(),
            Some(free) => {
                let p = &pieces[beside.piece];
                let own = start.side_on(beside, side);
                let (lo, hi) = p.edge_range(world);
                let at = clamp_exact(
                    if beside.end == 0 { lo } else { hi },
                    p.range.0,
                    p.range.1,
                    "the station of the Vertex, or the change of support before it, which is the end of the piece",
                );
                if on_support(world, (p.supports[own], p.contact(own).on_support.eval(at))) {
                    BlendError::SheetOpen(v, free)
                } else {
                    BlendError::NoSection(p.edge, SectionStop::limit(at))
                }
            }
        };
        if arms[0].outward == arms[1].outward || self.chains[piece.chain].section.constant_size().is_none() {
            return Err(fail());
        }
        let direction = if arms[0].outward {
            Direction::Against
        } else {
            Direction::Along
        };
        let mut exits = [
            self.arm_exit((start, piece), 0, &arms[0], v)?,
            self.arm_exit((start, piece), 1, &arms[1], v)?,
        ];
        let near = usize::from(exits[0].is_none());
        let far = 1 - near;
        let mut a = exits[near].as_ref().ok_or_else(|| no_exit(near))?.1;
        let mut step = start;
        let mut path = Vec::new();
        // An open chain has no cycle of joints. The first fragment starts at the outer
        // contact. Each following fragment starts at the end of the preceding section.
        let mut length = 0.0;
        loop {
            let p = &pieces[step.piece];
            let across = [p.range.0, p.range.1][1 - step.end];
            let b = exits[far].as_ref().map_or(across, |(_, u)| *u);
            let segment = p.blended.centre_length(Range::spanning(a, b)).map_err(|_| fail())?;
            path.push((step, a, b, length));
            length += segment;
            if exits[far].is_some() {
                break;
            }
            step = step.next(pieces, ends).ok_or_else(|| no_exit(far))?;
            let next = &pieces[step.piece];
            a = [next.range.0, next.range.1][step.end];
            exits[far] = self.arm_exit((step, next), start.side_on(step, far), &arms[far], v)?;
        }
        let exits = exits.map(|exit| exit.expect("the walk has reached both exits").0);
        let count = path.len();
        if count > 1 && classify(length, MODEL_SPACING) != Comparison::Greater {
            return Err(fail());
        }
        for (index, &(step, a, b, distance)) in path.iter().enumerate() {
            let p = &pieces[step.piece];
            let along = step.end == k;
            let order = |share| {
                if start.side_on(step, near) == 0 {
                    share
                } else {
                    1.0 - share
                }
            };
            let from = if index == 0 {
                exits[near].clone()
            } else {
                p.rim_joint(a, order(distance / length))
            };
            let to = match path.get(index + 1) {
                Some(next) => p.rim_joint(b, order(next.3 / length)),
                None => exits[far].clone(),
            };
            let mut bounds = [(from, a), (to, b)];
            if start.side_on(step, near) == 1 {
                bounds.reverse();
            }
            let direction = if along { direction } else { direction.reversed() };
            let cap = PieceCap::rim(p, step.end, bounds, direction)?.ok_or_else(fail)?;
            if found.insert((step.piece, step.end), cap).is_some() {
                return Err(fail());
            }
        }
        Ok(true)
    }
}

/// A retained part of a shared section. The two partners have opposite uses and share
/// the corners. The corner at `side` is on the exposed rim.
pub(super) struct RimJoint {
    corners: [usize; 2],
    used: SheetUse,
    side: usize,
}

impl TracedPiece {
    /// The affine map of places on the shared section from `source` at
    /// `t` to this piece at `u`. The two shoulders can differ by a rotation
    /// around the common centre. The sign follows from the joint.
    pub(super) fn section_map(&self, u: f64, source: &Self, t: f64, same: bool) -> (f64, f64) {
        let scale = if same { 1.0 } else { -1.0 } * self.blended.place_scale_from(&source.blended);
        let turn = self
            .blended
            .cross_circle(u)
            .zip(source.blended.cross_circle(t))
            .map_or(0.0, |(here, there)| {
                let frame = here.frame();
                frame.x().angle_about(there.frame().x(), frame.z())
            });
        (scale, turn)
    }

    /// The use of another piece's cross section at `u`, oriented from left to right on this piece.
    pub(super) fn shared_section(&self, u: f64, source: &Self, t: f64, curve: usize, same: bool) -> SheetUse {
        let PCurve::Line2(line) = self.blended.cross(u) else {
            unreachable!("a cross curve on a blend is a line of constant u")
        };
        let (scale, turn) = self.section_map(u, source, t, same);
        SheetUse {
            curve,
            direction: if same { Direction::Along } else { Direction::Against },
            pcurve: PCurve::Line2(line.reparametrized(scale, turn)),
            proven: None,
        }
    }
}

impl Builder<'_> {
    /// Forms each section intersected by the rim once, including a section whose end
    /// coincides with the exit. Its two uses may be visited in either order by the Loops.
    ///
    /// # Errors
    /// An incompatible section on either piece leaves no continuous rim.
    ///
    /// # Cost
    /// One pass over pieces and two ordered insertions and a Surface check per joint.
    pub(super) fn rim_joints(
        &mut self,
        pieces: &[TracedPiece],
        ends: &[[PieceEnd; 2]],
    ) -> Result<BTreeMap<(usize, usize), RimJoint>, BlendError> {
        let mut joints = BTreeMap::new();
        for (i, p) in pieces.iter().enumerate() {
            for k in 0..2 {
                let Some(cap) = &p.caps[k] else { continue };
                let PieceEnd::Joint(j, l) = ends[i][1 - k] else {
                    continue;
                };
                let u = [p.range.0, p.range.1][1 - k];
                let Some(s) = cap.rim_end_at(u) else { continue };
                let at = &cap.points[s];
                let mut places = [0, 1].map(|side| p.rim_place(side, u));
                let hit = if let CapPointOn::Joint(share) = at.on {
                    places[s] = p.at_fraction(u, share);
                    self.corners
                        .add(at.position, larger_tolerance(at.tol, cap.tol), CornerOn::Nothing)
                } else {
                    self.cap_corner(p, cap, s, k)
                };
                let on = self.joint_site((i, p, 1 - k), (j, &pieces[j], l), 1 - s)?;
                let contact = p.contact_point(1 - s, u);
                let at = match on {
                    CornerOn::Vertex(w) => self.world.vertex(w).point(),
                    CornerOn::Edge(..) | CornerOn::Nothing => contact,
                };
                let bound = p.contact_tolerance(1 - s) + at.dist(contact);
                let other = self.corners.add(at, bound, on);
                let mut corners = [hit, other];
                if s == 1 {
                    corners.reverse();
                }
                let curve = self.cross_part(p, u, (places[0], places[1]), corners, SheetCurveKind::Cross);
                let used = SheetUse {
                    curve,
                    direction: Direction::Along,
                    pcurve: p.blended.cross(u),
                    proven: None,
                };
                joints.insert((i, 1 - k), RimJoint { corners, used, side: s });

                let q = &pieces[j];
                let same = l == k;
                let side = if same {
                    s
                } else {
                    corners.reverse();
                    1 - s
                };
                let t = [q.range.0, q.range.1][l];
                let used = q.shared_section(t, p, u, curve, same);
                let end_at = |which| {
                    if which == side
                        && let Some(next) = &q.caps[l]
                    {
                        let corner = &next.points[1 - side];
                        (corner.position, larger_tolerance(next.tol, corner.tol))
                    } else {
                        (q.contact_point(which, t), q.contact_tolerance(which))
                    }
                };
                let proof = self.widen_to_blend(curve, q, &used.pcurve, (corners, end_at))?;
                let used = SheetUse {
                    proven: Some(proof),
                    ..used
                };
                joints.insert((j, l), RimJoint { corners, used, side });
            }
        }
        Ok(joints)
    }

    /// Closes a piece from left to right with the retained section and the contiguous
    /// part of the exposed Curve. At an end of the run only the latter is present.
    pub(super) fn rim_closing(
        &mut self,
        i: usize,
        piece: &TracedPiece,
        k: usize,
        joints: &BTreeMap<(usize, usize), RimJoint>,
    ) -> Option<([usize; 2], Vec<SheetUse>)> {
        let incoming = joints.get(&(i, k));
        let Some(cap) = piece.caps[k].as_ref().filter(|c| c.is_rim()) else {
            return incoming.map(|joint| (joint.corners, vec![joint.used.clone()]));
        };
        // This piece can meet different rims at opposite ends. A shared section
        // supplies a corner only at a station of this fragment.
        let mut shared = [None; 2];
        if let Some(j) = incoming {
            shared[1 - j.side] = Some(j.corners[j.side]);
        }
        let far = [piece.range.0, piece.range.1][1 - k];
        if let Some(s) = cap.rim_end_at(far)
            && let Some(j) = joints.get(&(i, 1 - k))
        {
            shared[s] = Some(j.corners[s]);
        }
        let mut corners = [0, 1].map(|s| shared[s].unwrap_or_else(|| self.cap_corner(piece, cap, s, k)));
        let mut used = self.cap_uses(i, cap, corners);
        if let Some(joint) = incoming {
            let at = if joint.side == 1 { 0 } else { used.len() };
            used.insert(at, joint.used.clone());
            corners[1 - joint.side] = joint.corners[1 - joint.side];
        }
        Some((corners, used))
    }
}

#[cfg(test)]
#[path = "rim_tests.rs"]
mod tests;
