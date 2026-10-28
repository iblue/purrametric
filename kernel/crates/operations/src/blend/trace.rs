//! Phase B of the blend in general: per edge the blend surface (folded or procedural, [`Surface::blend`]) over the
//! range of its piece, its contact curves traced against the loops of their supports (B2), the sheet extended beyond
//! every end of a chain that is not a joint (B4), and from that the sheet: its pieces with their loops, the curves of
//! their rims split at every crossing of a contact curve with the boundary of its support (`Contact` inside, `OnEdge`
//! along an edge, `Free` outside) and the corners there. The body is only read.
//!
//! Every surface that touches a sheet beyond its supports (the faces at the ends of a chain, the wall of a hole that
//! crosses a contact curve, the face behind an overflowed edge, another sheet) is cut against it in phase C; here only
//! the places are fixed where the contact curves leave their supports, which become corners of the sheet and the hints
//! of those cuts.
//!
//! Deviation: a corner face (B5) is built only by the closed form of the blend ([`super::sheet`]); a vertex where
//! three blends meet that the closed form does not take, a change of support inside a piece (a contact curve crossing
//! a smooth edge), a cliff edge and a ring edge whose contact curve crosses the boundary of its support or the contact
//! curve of another piece fail here with [`BlendError::Unsupported`]. At a joint the support may change across the
//! smooth edge through the vertex; the corners of the shared cross curve then lie on that edge. The piece of a ring
//! edge is an annulus between its two closed contact curves. The overflow over a sharp edge resolved by a notch needs
//! nothing of its own: the contact curve becomes `Free` beyond the edge and the face behind it is cut in phase C, like
//! a cap.

use std::collections::BTreeMap;
use std::f64::consts::PI;
use std::sync::Arc;

use pm_face_algorithms::prelude::*;
use pm_face_algorithms::{Containment, Convexity, Crossing};
use pm_geometric_algorithms::prelude::*;
use pm_geometry::{
    BlendSupport, BlendSurfaceError, Blended, ContactCurve, Curve, CurveEval, DomainLimit, Line2, PCurve, PCurveEval,
    SupportSide, Surface, SurfaceCurve, SurfaceEval, SurfaceSide,
};
use pm_numerics::{Box2, LINEAR_RESOLUTION, Vec2, Vec3, same_parameter};
use pm_oriented_geometry::prelude::*;
use pm_topology::{BlendKind, Direction, EdgeId, EdgeRef, FaceId, Facing, LaneId, LaneRef, VertexId, World};

use super::definition::Chain;
use super::sheet::{
    CornerOn, Sheet, SheetCorner, SheetCurve, SheetCurveKind, SheetPiece, SheetUse, align_uses, centre_side,
    param_reach, reversed,
};
use super::{BLEND_EXTENSION_LIMIT, BlendCell, BlendError, BlendOptions, BlendUnsupported, ExtendTarget};

/// The blend of an edge between the faces of its lanes: its surface with its contact and cross curves, and which face
/// is the left and the right support.
pub(super) struct EdgeBlended {
    /// The blend surface over the edge, folded where the types allow it.
    pub blended: Blended,
    /// The faces left and right of the blend, see [`SupportSide`].
    pub faces: [FaceId; 2],
    /// The lanes of the edge in these faces.
    pub lanes: [LaneId; 2],
}

/// The blend of one edge of a chain, B1: [`Surface::blend`] with the faces of the edge as supports, the edge, the
/// cross section of the chain and `on_supports`, the seeds from the curves of the edge on both faces. The face of the
/// lane along the edge is the right support of a convex blend and the left one of a concave blend: it lies left of its
/// lane seen from outside, and v grows on the blend towards e × T, which points out of a convex edge and into a concave
/// one. The side of the centre of each support follows from the convexity and the facing of its face.
///
/// # Errors
/// [`BlendError::TooBig`] where there is no cross section, or where a contact curve runs backwards along the edge.
///
/// # Cost
/// Folded O(1); otherwise the fit of the blend surface over the edge and its check for running backwards.
pub(super) fn blend_of_edge(world: &World, edge: EdgeId, chain: &Chain) -> Result<EdgeBlended, BlendError> {
    let e = world.edge(edge);
    let mut along = None;
    let mut against = None;
    for lane in e.lanes() {
        match lane.direction() {
            Direction::Along => along = Some(lane),
            Direction::Against => against = Some(lane),
        }
    }
    let (Some(along), Some(against)) = (along, against) else {
        panic!("an edge checked by phase A has a lane in each direction");
    };
    let (left, right) = if chain.convex {
        (against, along)
    } else {
        (along, against)
    };
    let support = |lane: LaneRef<'_>| {
        BlendSupport::Surface(
            lane.face().surface().clone(),
            centre_side(lane.face().facing(), chain.convex),
        )
    };
    let blended = Surface::blend(
        &support(left),
        &support(right),
        &chain.section,
        e.curve(),
        e.t0(),
        e.t1(),
        true,
        [left.pcurve().eval(e.t0()), right.pcurve().eval(e.t0())],
    )
    .map_err(|BlendSurfaceError::NoSection(t)| BlendError::TooBig(edge, t))?;
    if let Some(t) = blended.contact_reverses(e.t0(), e.t1()) {
        return Err(BlendError::TooBig(edge, t));
    }
    Ok(EdgeBlended {
        blended,
        faces: [left.face().id(), right.face().id()],
        lanes: [left.id(), right.id()],
    })
}

/// A piece of the sheet as phase C needs it besides its loops: what it blends, where it lies on its blend surface,
/// and how far the faces that cut it may lie from it.
pub(super) struct TracedPiece {
    /// The blended edge.
    pub edge: EdgeId,
    /// The index of its chain.
    pub chain: usize,
    /// The blend surface with its contact and cross curves.
    pub blended: Blended,
    /// The range of u of the piece on its blend: the edge, extended beyond every end that is not a joint.
    pub range: (f64, f64),
    /// The faces left and right of the blend.
    pub supports: [FaceId; 2],
    /// The width of the strip, the largest over the piece: the measure of every extension.
    pub width: f64,
    /// The blend is convex: the ball lies in the material.
    pub convex: bool,
    /// The contact curves over its range, left and right; none on a side whose contact point is a pole (only on a
    /// ring piece, see [`Blended::pole`]).
    pub contacts: [Option<ContactCurve>; 2],
}

impl TracedPiece {
    /// Whether the point of the blend surface at the parameters `uv` (of the surface) lies inside the piece: between its
    /// cross curves in u and between its contact curves in v. The piece is the band of its blend between them before
    /// phase C splits it, so the question needs only its place on the blend.
    pub fn contains(&self, uv: Vec2) -> bool {
        let place = self.blended.place_of(uv, (self.range.0 + self.range.1) / 2.0);
        let (a, b) = self.range;
        if !(a < place.x && place.x < b) || same_parameter(place.x, a) || same_parameter(place.x, b) {
            return false;
        }
        let (pole_left, pole_right) = self.blended.contact_places();
        let v = |side: usize| match &self.contacts[side] {
            Some(c) => {
                let on = c.on_blend.eval(place.x);
                self.blended.place_of(on, place.x).y
            }
            None => [pole_left, pole_right][side],
        };
        v(0) < place.y && place.y < v(1)
    }

    /// The contact curve `side`.
    ///
    /// # Preconditions
    /// The side has a contact curve: the piece is not a ring piece with a pole there.
    pub fn contact(&self, side: usize) -> &ContactCurve {
        self.contacts[side]
            .as_ref()
            .expect("only the side of a ring piece whose contact point is a pole has no contact curve")
    }
}

/// The result of phase B in general: the sheet and its pieces.
pub(super) struct Traced {
    /// The sheet: pieces, curves, corners.
    pub sheet: Sheet,
    /// Per piece of the sheet, in the same order.
    pub pieces: Vec<TracedPiece>,
}

/// The meetings of B6: per piece and side the parameters on its contact curve with their corners.
type Meets = BTreeMap<(usize, usize), Vec<(f64, usize)>>;

/// What lies at an end of a piece.
#[derive(Clone, Copy, Debug)]
enum PieceEnd {
    /// The chain continues into the end `.1` of the piece `.0`.
    Joint(usize, usize),
    /// The chain ends at the vertex: the piece reaches beyond it and ends with a free cross curve.
    Open(VertexId),
    /// The edge is a ring: the piece closes on itself, its end is its start.
    Around,
}

/// The corners of the sheet while it is built, each place once.
struct Corners {
    corners: Vec<SheetCorner>,
}

impl Corners {
    /// The corner at `position` on `on`, with at least the tolerance `tol`: a corner on the same vertex, or on the
    /// same edge or on nothing within both tolerances, is the same corner (three contact curves crossing in one point
    /// meet there pairwise, B6, and make one corner).
    fn add(&mut self, position: pm_numerics::Vec3, tol: f64, on: CornerOn) -> usize {
        let tol = tol.max(LINEAR_RESOLUTION);
        let known = self.corners.iter().position(|c| match (c.on, on) {
            (CornerOn::Vertex(a), CornerOn::Vertex(b)) => a == b,
            (CornerOn::Edge(x, _), CornerOn::Edge(y, _)) => x == y && c.position.dist(position) <= c.tol + tol,
            (CornerOn::Nothing, CornerOn::Nothing) => c.position.dist(position) <= c.tol + tol,
            _ => false,
        });
        if let Some(i) = known {
            let corner = &mut self.corners[i];
            corner.tol = corner.tol.max(tol).max(corner.position.dist(position));
            return i;
        }
        self.corners.push(SheetCorner { position, tol, on });
        self.corners.len() - 1
    }
}

/// The phase B of the chains in general, see the module.
///
/// # Errors
/// [`BlendError::TooBig`]; [`BlendError::NoCap`] where a contact curve does not leave its support within the
/// extension beyond the end of its chain; [`BlendError::CannotExtend`] where a blend surface ends before the extension;
/// [`BlendError::Overflow`] where the options allow no resolution of an overflow; [`BlendError::IntersectionFailed`]
/// where a crossing fails; [`BlendError::Unsupported`] for what this path does not resolve (see the module).
///
/// # Cost
/// Per edge B1, two contact curves over its piece and their crossings with the loops of their supports.
pub(super) fn trace(world: &World, chains: &[Chain], options: &BlendOptions) -> Result<Traced, BlendError> {
    let mut edges: Vec<(usize, EdgeId)> = Vec::new();
    for (c, chain) in chains.iter().enumerate() {
        for &edge in &chain.edges {
            edges.push((c, edge));
        }
    }
    let index_of: BTreeMap<EdgeId, usize> = edges.iter().enumerate().map(|(i, &(_, e))| (e, i)).collect();
    let mut blends = Vec::with_capacity(edges.len());
    for &(c, edge) in &edges {
        blends.push(blend_of_edge(world, edge, &chains[c])?);
    }
    let mut ends: Vec<[PieceEnd; 2]> = Vec::with_capacity(edges.len());
    for &(c, edge) in &edges {
        let e = world.edge(edge);
        if e.is_ring() {
            ends.push([PieceEnd::Around; 2]);
            continue;
        }
        let mut at = [None, None];
        for joint in &chains[c].joints {
            let [first, second] = joint.ends;
            for (mine, other) in [(first, second), (second, first)] {
                if mine.0 == edge {
                    at[usize::from(mine.1)] = Some(PieceEnd::Joint(index_of[&other.0], usize::from(other.1)));
                }
            }
        }
        let vertex = |k: usize| {
            if k == 0 { e.start() } else { e.end() }
                .expect("an edge that is no ring has vertices")
                .id()
        };
        ends.push([0, 1].map(|k| at[k].unwrap_or(PieceEnd::Open(vertex(k)))));
    }
    for (i, end) in ends.iter().enumerate() {
        for &k in end {
            if let PieceEnd::Open(v) = k {
                check_end(world, &edges, &ends, i, v, chains, options)?;
            }
        }
    }
    let mut builder = Builder {
        world,
        options,
        chains,
        corners: Corners { corners: Vec::new() },
        curves: Vec::new(),
    };
    let mut traced: Vec<TracedPiece> = Vec::with_capacity(edges.len());
    for (i, &(c, edge)) in edges.iter().enumerate() {
        traced.push(builder.piece(edge, c, &blends[i], ends[i])?);
    }
    let meets = builder.meets(&traced)?;
    let mut joints: BTreeMap<(usize, usize), usize> = BTreeMap::new();
    let mut pieces = Vec::with_capacity(traced.len());
    for (i, piece) in traced.iter().enumerate() {
        if matches!(ends[i][0], PieceEnd::Around) {
            pieces.push(builder.ring_loops((i, piece), &meets)?);
            continue;
        }
        let mut corners = [[0usize; 2]; 2];
        let mut closings: [SheetUse; 2] = std::array::from_fn(|_| SheetUse {
            curve: 0,
            direction: Direction::Along,
            pcurve: PCurve::Line2(pm_geometry::Line2::new(Vec2::ZERO, Vec2::new(1.0, 0.0))),
        });
        for k in 0..2 {
            let u = if k == 0 { piece.range.0 } else { piece.range.1 };
            let shared = match ends[i][k] {
                PieceEnd::Joint(j, kj) => joints.get(&(j, kj)).map(|&curve| (curve, j, kj)),
                PieceEnd::Open(_) | PieceEnd::Around => None,
            };
            if let Some((curve, j, kj)) = shared {
                // Both ends at their start or both at their end: the edges run against each other, and v of one
                // blend is −v of the other along the cross curve they share.
                let same = k != kj;
                let c = &builder.curves[curve];
                let (start, end) = (c.start.expect("a corner"), c.end.expect("a corner"));
                corners[k] = if same { [start, end] } else { [end, start] };
                for (side, &corner) in corners[k].iter().enumerate() {
                    let other = if same { side } else { 1 - side };
                    let on_edge = !matches!(builder.corners.corners[corner].on, CornerOn::Nothing);
                    if traced[j].supports[other] != piece.supports[side] && !on_edge {
                        return Err(BlendError::Unsupported(BlendUnsupported::Support(
                            piece.edge,
                            traced[j].edge,
                        )));
                    }
                }
                let PCurve::Line2(line) = piece.blended.cross(u) else {
                    unreachable!("a cross curve on a blend is a line of constant u")
                };
                let sigma = if same { 1.0 } else { -1.0 };
                closings[k] = SheetUse {
                    curve,
                    direction: if same { Direction::Along } else { Direction::Against },
                    pcurve: PCurve::Line2(line.reparametrized(sigma, 0.0)),
                };
                continue;
            }
            for (side, corner) in corners[k].iter_mut().enumerate() {
                let p = piece.contact(side).curve.eval(u);
                let tol = piece.contact(side).deviation.max(LINEAR_RESOLUTION);
                let on = match ends[i][k] {
                    PieceEnd::Joint(j, kj) => {
                        let other = if k != kj { side } else { 1 - side };
                        support_change(world, piece.supports[side], traced[j].supports[other], p, tol).ok_or(
                            BlendError::Unsupported(BlendUnsupported::Support(piece.edge, traced[j].edge)),
                        )?
                    }
                    PieceEnd::Open(_) | PieceEnd::Around => CornerOn::Nothing,
                };
                let at = match on {
                    CornerOn::Vertex(v) => world.vertex(v).point(),
                    CornerOn::Edge(..) | CornerOn::Nothing => p,
                };
                *corner = builder.corners.add(at, tol + at.dist(p), on);
            }
            let kind = match ends[i][k] {
                PieceEnd::Joint(..) => SheetCurveKind::Cross,
                PieceEnd::Open(_) | PieceEnd::Around => SheetCurveKind::Free,
            };
            let curve = builder.cross_curve(piece, u, corners[k], kind);
            joints.insert((i, k), curve);
            closings[k] = SheetUse {
                curve,
                direction: Direction::Along,
                pcurve: piece.blended.cross(u),
            };
        }
        pieces.push(builder.loop_of((i, piece), [corners[0], corners[1]], closings, &meets)?);
    }
    Ok(Traced {
        sheet: Sheet {
            pieces,
            curves: builder.curves,
            corners: builder.corners.corners,
            caps: Vec::new(),
            blended: edges.iter().map(|&(_, e)| e).collect(),
            consumed: Vec::new(),
            supports: {
                let mut s: Vec<FaceId> = blends.iter().flat_map(|b| b.faces).collect();
                s.sort_unstable();
                s.dedup();
                s
            },
        },
        pieces: traced,
    })
}

/// Checks the end of piece `i` at the vertex `v` where its chain ends: a corner of three or more chains whose sharp
/// edges are all blended is a corner face, which this path does not build unless the options ask for mitres;
/// chains of different convexity at the vertex need two rounds.
fn check_end(
    world: &World,
    edges: &[(usize, EdgeId)],
    ends: &[[PieceEnd; 2]],
    i: usize,
    v: VertexId,
    chains: &[Chain],
    options: &BlendOptions,
) -> Result<(), BlendError> {
    let here: Vec<usize> = (0..edges.len())
        .filter(|&j| ends[j].iter().any(|e| matches!(e, PieceEnd::Open(x) if *x == v)))
        .collect();
    let convex = chains[edges[i].0].convex;
    if here.iter().any(|&j| chains[edges[j].0].convex != convex) {
        return Err(BlendError::Unsupported(BlendUnsupported::Vertex(v)));
    }
    let blended: Vec<EdgeId> = here.iter().map(|&j| edges[j].1).collect();
    let all_sharp_blended = world.vertex(v).edges().all(|x| {
        blended.contains(&x.id()) || x.is_smooth() || {
            let t = if x.start().map(|s| s.id()) == Some(v) {
                x.t0()
            } else {
                x.t1()
            };
            x.convexity(t) == Convexity::Smooth
        }
    });
    if here.len() >= 3 && all_sharp_blended && options.corner != Some(super::CornerStyle::Mitre) {
        return Err(BlendError::Unsupported(BlendUnsupported::Vertex(v)));
    }
    Ok(())
}

/// Builds the curves and corners of the sheet.
struct Builder<'w> {
    world: &'w World,
    options: &'w BlendOptions,
    chains: &'w [Chain],
    corners: Corners,
    curves: Vec<SheetCurve>,
}

/// A piece of a contact curve between two places where it meets the boundary of its support.
#[derive(Clone)]
struct Segment {
    t0: f64,
    t1: f64,
    start: usize,
    end: usize,
    kind: SheetCurveKind,
    /// For a segment on an edge: the edge and the map (α, β) from its parameter s to that of the contact, t = α·s + β.
    on_edge: Option<(EdgeId, f64, f64)>,
}

impl Builder<'_> {
    /// The piece of edge `edge` of chain `c` with its blend: its range, extended beyond every open end by
    /// [`BLEND_EXTENSION_LIMIT`] widths of the strip there, and its contact curves over it.
    fn piece(
        &self,
        edge: EdgeId,
        c: usize,
        blend: &EdgeBlended,
        ends: [PieceEnd; 2],
    ) -> Result<TracedPiece, BlendError> {
        let e = self.world.edge(edge);
        let (t0, t1) = (e.t0(), e.t1());
        let width_at = |t: f64| -> Result<f64, BlendError> {
            let p = e.curve().eval(t);
            let mut w: f64 = 0.0;
            for side in [SupportSide::Left, SupportSide::Right] {
                let c = blend
                    .blended
                    .contact_at(side, t)
                    .map_err(|BlendSurfaceError::NoSection(t)| BlendError::TooBig(edge, t))?;
                w = w.max(c.dist(p));
            }
            Ok(w)
        };
        let widths = [width_at(t0)?, width_at(t1)?];
        let mut range = (t0, t1);
        for (k, end) in ends.iter().enumerate() {
            if let PieceEnd::Open(_) = end {
                let t = if k == 0 { t0 } else { t1 };
                let reach = param_reach(e.curve(), t, BLEND_EXTENSION_LIMIT * widths[k]);
                if k == 0 {
                    range.0 = t0 - reach;
                } else {
                    range.1 = t1 + reach;
                }
            }
        }
        let domain = blend
            .blended
            .surface
            .domain(Box2::new(Vec2::new(range.0, -PI), Vec2::new(range.1, PI)));
        for side in [SurfaceSide::UMin, SurfaceSide::UMax] {
            if let Some(limit) = domain.limit(side) {
                return Err(BlendError::CannotExtend(ExtendTarget::Edge(edge), limit));
            }
        }
        let ring = matches!(ends[0], PieceEnd::Around);
        let contact = |side| {
            if blend.blended.pole(side).is_some() {
                // A pole only closes a ring piece; at an open end it would be a corner of the cross curves.
                return if ring {
                    Ok(None)
                } else {
                    Err(BlendError::Unsupported(BlendUnsupported::Surface(edge)))
                };
            }
            blend
                .blended
                .contact(side, range.0, range.1)
                .map(Some)
                .map_err(|_| BlendError::CannotExtend(ExtendTarget::Edge(edge), DomainLimit::NoSection))
        };
        Ok(TracedPiece {
            edge,
            chain: c,
            blended: blend.blended.clone(),
            range,
            supports: blend.faces,
            width: widths[0].max(widths[1]),
            convex: self.chains[c].convex,
            contacts: [contact(SupportSide::Left)?, contact(SupportSide::Right)?],
        })
    }

    /// B6, the meeting of the chains: the contact curves of different pieces on the same support intersected, every
    /// crossing inside the support a corner of both (the strips overlap there, and the cut of the two sheets begins
    /// there). Per piece and side the parameters on its contact curve with their corners. Meetings at the ends of
    /// both ranges are joints and corners already.
    ///
    /// # Errors
    /// [`BlendError::IntersectionFailed`]; [`BlendUnsupported::Strip`] where two contact curves lie on each other in
    /// the support (a full round), which the closed form resolves.
    ///
    /// # Cost
    /// One intersection of curves per pair of contact curves on a common support.
    fn meets(&mut self, pieces: &[TracedPiece]) -> Result<Meets, BlendError> {
        let mut out: Meets = BTreeMap::new();
        for i in 0..pieces.len() {
            for j in i + 1..pieces.len() {
                for si in 0..2 {
                    for sj in 0..2 {
                        let (a, b) = (&pieces[i], &pieces[j]);
                        let support = a.supports[si];
                        if support != b.supports[sj] {
                            continue;
                        }
                        let (Some(ca), Some(cb)) = (&a.contacts[si], &b.contacts[sj]) else {
                            continue;
                        };
                        let tol = ca.deviation.max(cb.deviation).max(LINEAR_RESOLUTION);
                        let x = ca
                            .curve
                            .intersect_curve(&cb.curve, a.range.0, a.range.1, b.range.0, b.range.1, tol)
                            .map_err(|why| {
                                BlendError::IntersectionFailed(
                                    BlendCell::Blend(a.edge),
                                    super::SewPartner::Sheet(BlendCell::Blend(b.edge)),
                                    why,
                                )
                            })?;
                        if !x.overlaps.is_empty() {
                            return Err(BlendError::Unsupported(BlendUnsupported::Strip(support)));
                        }
                        let face = self.world.face(support);
                        for p in x.points {
                            let interior = |t: f64, (lo, hi): (f64, f64)| {
                                lo < t && t < hi && !same_parameter(t, lo) && !same_parameter(t, hi)
                            };
                            if !interior(p.t, a.range) || !interior(p.s, b.range) {
                                continue;
                            }
                            if face.classify(ca.on_support.eval(p.t)) != Containment::Inside {
                                continue;
                            }
                            let corner = self.corners.add(p.position, tol, CornerOn::Nothing);
                            out.entry((i, si)).or_default().push((p.t, corner));
                            out.entry((j, sj)).or_default().push((p.s, corner));
                        }
                    }
                }
            }
        }
        Ok(out)
    }

    /// A cross curve of a piece at u from the left contact point to the right one.
    fn cross_curve(&mut self, piece: &TracedPiece, u: f64, corners: [usize; 2], kind: SheetCurveKind) -> usize {
        let v = |side: usize| {
            let on = piece.contact(side).on_blend.eval(u);
            piece.blended.place_of(on, u).y
        };
        self.curves.push(SheetCurve {
            curve: piece.blended.cross_curve(u),
            t0: v(0),
            t1: v(1),
            start: Some(corners[0]),
            end: Some(corners[1]),
            tol: piece
                .contact(0)
                .deviation
                .max(piece.contact(1).deviation)
                .max(LINEAR_RESOLUTION),
            kind,
        });
        self.curves.len() - 1
    }

    /// The corner where a contact curve meets the boundary of its support at the parameter `t`, from the first lane
    /// it meets there: a vertex at an end of the edge of the lane, otherwise a place inside the edge.
    fn crossing_corner(&mut self, support: FaceId, contact: &ContactCurve, crossing: &Crossing, at_end: bool) -> usize {
        let face = self.world.face(support);
        let span = if at_end {
            *crossing.lanes.last().expect("a crossing meets a lane")
        } else {
            crossing.lanes[0]
        };
        let lane = face.lane_at(span.lane);
        let edge = lane.edge();
        let (t, s) = if at_end {
            (crossing.t1, span.lane_t1)
        } else {
            (crossing.t0, span.lane_t0)
        };
        let position = contact.curve.eval(t);
        let tol = contact.deviation.max(edge.tolerance());
        let on = match vertex_at(edge, s) {
            Some(v) => CornerOn::Vertex(v),
            None => CornerOn::Edge(edge.id(), s),
        };
        let at = match on {
            CornerOn::Vertex(v) => self.world.vertex(v).point(),
            _ => position,
        };
        self.corners.add(at, tol + at.dist(position), on)
    }

    /// The segments of the contact curve `side` of a piece between the corners at its ends: split at every crossing
    /// with the boundary of its support, each `Contact` inside, `OnEdge` where it lies along an edge, `Free` outside.
    /// Checks the overflows and the ends of the chain.
    #[allow(
        clippy::too_many_lines,
        reason = "the walk along the crossings of one contact curve with its decisions at each"
    )]
    fn segments(
        &mut self,
        piece: &TracedPiece,
        side: usize,
        ends: [usize; 2],
        meets: &[(f64, usize)],
    ) -> Result<Vec<Segment>, BlendError> {
        let support = piece.supports[side];
        let contact = piece.contact(side);
        let (a, b) = piece.range;
        let tol = contact.deviation.max(LINEAR_RESOLUTION);
        let face = self.world.face(support);
        let crossings = face
            .crossings(&contact.curve, &contact.on_support, a, b, tol)
            .map_err(|why| {
                BlendError::IntersectionFailed(BlendCell::Blend(piece.edge), super::SewPartner::Face(support), why)
            })?;
        let e = self.world.edge(piece.edge);
        let (t0, t1) = (e.t0(), e.t1());
        let chain = &self.chains[piece.chain];
        let chain_ends: Vec<VertexId> = chain_end_vertices(self.world, chain);
        // Per place: its range on the contact curve, its corners, and the crossing it comes from (none for a meeting
        // with the contact curve of another blend, B6).
        let mut places: Vec<(f64, f64, usize, usize, Option<&Crossing>)> =
            meets.iter().map(|&(t, corner)| (t, t, corner, corner, None)).collect();
        for crossing in &crossings {
            if same_parameter(crossing.t0, a) || same_parameter(crossing.t1, b) || crossing.t1 <= a || crossing.t0 >= b
            {
                continue;
            }
            let lane = face.lane_at(crossing.lanes[0].lane);
            let crossed = lane.edge();
            if crossed.is_smooth() {
                return Err(BlendError::Unsupported(BlendUnsupported::Support(
                    piece.edge,
                    crossed.id(),
                )));
            }
            let at_chain_end =
                crossed.vertices().any(|v| chain_ends.contains(&v.id())) || crossing.t1 < t0 || crossing.t0 > t1;
            self.overflow(piece, chain, crossed, at_chain_end)?;
            let first = self.crossing_corner(support, contact, crossing, false);
            let last = if crossing.t1 > crossing.t0 {
                self.crossing_corner(support, contact, crossing, true)
            } else {
                first
            };
            places.push((crossing.t0, crossing.t1, first, last, Some(crossing)));
        }
        places.sort_by(|p, q| p.0.total_cmp(&q.0));
        let mut out = Vec::new();
        let mut from = (a, ends[0]);
        for &(c0, c1, first, last, crossing) in &places {
            if c0 > from.0 && first != from.1 {
                out.push(self.inside_or_free(face, contact, from, (c0, first)));
            }
            if let Some(crossing) = crossing
                && c1 > c0
                && first != last
            {
                out.push(self.along_edge(face, piece, contact, crossing, (c0, first), (c1, last))?);
            }
            from = (c1, last);
        }
        if b > from.0 {
            out.push(self.inside_or_free(face, contact, from, (b, ends[1])));
        }
        // A contact curve outside its support beside the edge itself without a crossing where it left (it never lay
        // on the support there): the strip overflows the edge of the support between the blended edge and it.
        for segment in &out {
            let (lo, hi) = (segment.t0.max(t0), segment.t1.min(t1));
            let unbounded = same_parameter(segment.t0, a) || same_parameter(segment.t1, b);
            if !matches!(segment.kind, SheetCurveKind::Free) || !unbounded || lo >= hi {
                continue;
            }
            if let Some(crossed) = self.strip_crossing(piece, side, (lo + hi) / 2.0)? {
                let crossed = self.world.edge(crossed);
                let at_chain_end = crossed.vertices().any(|v| chain_ends.contains(&v.id()));
                self.overflow(piece, chain, crossed, at_chain_end)?;
            }
        }
        for k in 0..2 {
            let end = if k == 0 { out.first() } else { out.last() };
            let Some(v) = self.end_kind(piece, k) else {
                continue;
            };
            if !end.is_some_and(|s| matches!(s.kind, SheetCurveKind::Contact(..))) {
                continue;
            }
            // The contact curve stays on its support beyond the end of the chain: the continuation of the edge of
            // the support at the vertex ends it there (Beyond), and the face beyond that edge grows up to the sheet.
            let at = if k == 0 { 0 } else { out.len() - 1 };
            let Some((t, corner)) = self.continuation(piece, side, v, k, (out[at].t0, out[at].t1))? else {
                return Err(BlendError::NoCap(v));
            };
            let s = out.remove(at);
            let (inner, outer) = if k == 0 {
                (
                    Segment {
                        t0: t,
                        start: corner,
                        ..s.clone()
                    },
                    Segment {
                        t1: t,
                        end: corner,
                        kind: SheetCurveKind::Free,
                        ..s
                    },
                )
            } else {
                (
                    Segment {
                        t1: t,
                        end: corner,
                        ..s.clone()
                    },
                    Segment {
                        t0: t,
                        start: corner,
                        kind: SheetCurveKind::Free,
                        ..s
                    },
                )
            };
            if k == 0 {
                out.splice(0..0, [outer, inner]);
            } else {
                out.extend([inner, outer]);
            }
        }
        Ok(out)
    }

    /// The edge of the support `side` of a piece that its strip crosses at u: the first crossing of the boundary of
    /// the support by the straight line in its parameter plane from the blended edge to the contact curve, or none
    /// if the line stays inside.
    ///
    /// # Errors
    /// [`BlendError::IntersectionFailed`] if the crossings fail.
    fn strip_crossing(&self, piece: &TracedPiece, side: usize, u: f64) -> Result<Option<EdgeId>, BlendError> {
        let support = piece.supports[side];
        let face = self.world.face(support);
        let lane = self
            .world
            .edge(piece.edge)
            .lanes()
            .find(|l| l.face().id() == support)
            .expect("the blended edge has a lane in each of its supports");
        let from = lane.pcurve().eval(u);
        let to = piece.contact(side).on_support.eval(u);
        let line = PCurve::Line2(Line2::new(from, to - from));
        let curve = Curve::Surface(Arc::new(SurfaceCurve::new(face.surface().clone(), line.clone())));
        let tol = piece.contact(side).deviation.max(LINEAR_RESOLUTION);
        let crossings = face.crossings(&curve, &line, 0.0, 1.0, tol).map_err(|why| {
            BlendError::IntersectionFailed(BlendCell::Blend(piece.edge), super::SewPartner::Face(support), why)
        })?;
        Ok(crossings
            .iter()
            .flat_map(|c| c.lanes.iter())
            .map(|span| face.lane_at(span.lane).edge().id())
            .find(|&e| e != piece.edge))
    }

    /// The piece of a ring edge: per side its closed contact curve, `Contact` inside its support or `Free` beyond it
    /// (an overflow, checked as for an open piece), as a loop of its own, none at a pole inside the support; the two loops run as the sides of an open
    /// piece do, the left one along the edge and the right one against it, both reversed for a concave blend.
    ///
    /// # Errors
    /// [`BlendError::IntersectionFailed`]; [`BlendError::Overflow`]; [`BlendUnsupported::Ring`] where a contact curve
    /// crosses the boundary of its support or meets the contact curve of another piece, which would split the closed
    /// curve at corners.
    fn ring_loops(&mut self, (index, piece): (usize, &TracedPiece), meets: &Meets) -> Result<SheetPiece, BlendError> {
        let (a, b) = piece.range;
        let chain = &self.chains[piece.chain];
        let mut loops = Vec::with_capacity(2);
        for side in 0..2 {
            let support = piece.supports[side];
            let face = self.world.face(support);
            let Some(contact) = &piece.contacts[side] else {
                // A pole: the ball touches the support in one point, which lies inside it, and the whole support is
                // the strip; the piece has no loop there.
                let side = [SupportSide::Left, SupportSide::Right][side];
                let pole = piece
                    .blended
                    .pole(side)
                    .expect("a side without a contact curve has a pole");
                let (uv, _) = face.surface().project(pole, face.uv_box());
                if face.classify(uv) != Containment::Inside {
                    return Err(BlendError::Unsupported(BlendUnsupported::Ring(piece.edge)));
                }
                continue;
            };
            let tol = contact.deviation.max(LINEAR_RESOLUTION);
            let crossings = face
                .crossings(&contact.curve, &contact.on_support, a, b, tol)
                .map_err(|why| {
                    BlendError::IntersectionFailed(BlendCell::Blend(piece.edge), super::SewPartner::Face(support), why)
                })?;
            if !crossings.is_empty() || meets.contains_key(&(index, side)) {
                return Err(BlendError::Unsupported(BlendUnsupported::Ring(piece.edge)));
            }
            let kind = match face.classify(contact.on_support.eval((a + b) / 2.0)) {
                Containment::Outside => {
                    if let Some(crossed) = self.strip_crossing(piece, side, (a + b) / 2.0)? {
                        self.overflow(piece, chain, self.world.edge(crossed), false)?;
                    }
                    SheetCurveKind::Free
                }
                Containment::Inside | Containment::Boundary(..) => {
                    SheetCurveKind::Contact(support, contact.on_support.clone())
                }
            };
            self.curves.push(SheetCurve {
                curve: contact.curve.clone(),
                t0: a,
                t1: b,
                start: None,
                end: None,
                tol,
                kind,
            });
            let used = SheetUse {
                curve: self.curves.len() - 1,
                direction: Direction::Along,
                pcurve: contact.on_blend.clone(),
            };
            let mut uses = if side == 0 { vec![used] } else { reversed(&[used]) };
            if !chain.convex {
                uses = reversed(&uses);
            }
            loops.push(align_uses(&piece.blended.surface, &uses, &self.curves));
        }
        Ok(SheetPiece {
            cell: BlendCell::Blend(piece.edge),
            surface: piece.blended.surface.clone(),
            facing: if chain.convex != piece.blended.normal_reversed {
                Facing::Outward
            } else {
                Facing::Inward
            },
            blend: BlendKind::Section(chain.section_of(self.world, piece.edge)),
            loops,
        })
    }

    /// The continuation of the edge of the support `side` at the vertex `v` where the chain ends (end `k` of the
    /// piece), beyond v up to the contact curve: the edge of the loop of the support at v other than the blended one,
    /// its curve intersected with the contact curve in the extension of the piece, within [`BLEND_EXTENSION_LIMIT`]
    /// widths of the strip from v. The crossing nearest to the end of the chain becomes a corner (the point `Beyond`),
    /// and the continuation from v to it a curve of the sheet ([`SheetCurveKind::Extension`]), on the support and on
    /// the face beyond the edge, which grows along it. Returns the parameter of the crossing on the contact curve and
    /// its corner; none if the contact curve does not meet the continuation within the reach and inside the segment
    /// `within` at that end.
    ///
    /// # Errors
    /// [`BlendError::IntersectionFailed`] if the intersection of the curves fails.
    fn continuation(
        &mut self,
        piece: &TracedPiece,
        side: usize,
        v: VertexId,
        k: usize,
        within: (f64, f64),
    ) -> Result<Option<(f64, usize)>, BlendError> {
        let support = piece.supports[side];
        let face = self.world.face(support);
        let Some(lane) = face
            .lanes()
            .find(|l| l.edge().id() != piece.edge && l.edge().vertices().any(|x| x.id() == v) && !l.edge().is_ring())
        else {
            return Ok(None);
        };
        let e = lane.edge();
        let at_start = e.start().is_some_and(|x| x.id() == v);
        let s_v = if at_start { e.t0() } else { e.t1() };
        let reach = param_reach(e.curve(), s_v, BLEND_EXTENSION_LIMIT * piece.width);
        let (s0, s1) = if at_start {
            (s_v - reach, s_v)
        } else {
            (s_v, s_v + reach)
        };
        let edge = self.world.edge(piece.edge);
        let (c0, c1) = if k == 0 {
            (within.0, edge.t0().min(within.1))
        } else {
            (edge.t1().max(within.0), within.1)
        };
        if c0 >= c1 {
            return Ok(None);
        }
        let contact = piece.contact(side);
        let tol = contact.deviation.max(e.tolerance()).max(LINEAR_RESOLUTION);
        let x = contact
            .curve
            .intersect_curve(e.curve(), c0, c1, s0, s1, tol)
            .map_err(|why| {
                BlendError::IntersectionFailed(BlendCell::Blend(piece.edge), super::SewPartner::Edge(e.id()), why)
            })?;
        let beyond = |s: f64| if at_start { s < s_v } else { s > s_v } && !same_parameter(s, s_v);
        // Strictly inside the segment, and in the extension or at the end of the edge (a cap across the edge).
        let inside = |t: f64| {
            let (w0, w1) = within;
            let in_segment = w0 < t && t < w1 && !same_parameter(t, w0) && !same_parameter(t, w1);
            let beyond_end = if k == 0 {
                t <= edge.t0() || same_parameter(t, edge.t0())
            } else {
                t >= edge.t1() || same_parameter(t, edge.t1())
            };
            in_segment && beyond_end
        };
        let nearest = x.points.iter().filter(|p| beyond(p.s) && inside(p.t)).min_by(|p, q| {
            let end = if k == 0 { c1 } else { c0 };
            (p.t - end).abs().total_cmp(&(q.t - end).abs())
        });
        let Some(p) = nearest else {
            return Ok(None);
        };
        let corner = self.corners.add(p.position, tol, CornerOn::Nothing);
        let vertex = self.world.vertex(v);
        let at_v = self
            .corners
            .add(vertex.point(), vertex.tolerance(), CornerOn::Vertex(v));
        let (t0, t1, start, end) = if p.s > s_v {
            (s_v, p.s, at_v, corner)
        } else {
            (p.s, s_v, corner, at_v)
        };
        self.curves.push(SheetCurve {
            curve: e.curve().clone(),
            t0,
            t1,
            start: Some(start),
            end: Some(end),
            tol: e.tolerance().max(LINEAR_RESOLUTION),
            kind: SheetCurveKind::Extension(e.id()),
        });
        Ok(Some((p.t, corner)))
    }

    /// The vertex at the end `k` of a piece if its chain ends there (the piece is extended), empty at a joint.
    fn end_kind(&self, piece: &TracedPiece, k: usize) -> Option<VertexId> {
        let e = self.world.edge(piece.edge);
        let extended = if k == 0 {
            piece.range.0 < e.t0()
        } else {
            piece.range.1 > e.t1()
        };
        if !extended {
            return None;
        }
        if k == 0 { e.start() } else { e.end() }.map(|v| v.id())
    }

    /// The resolution of a contact curve that crosses the sharp edge `crossed` of its support, after the table of
    /// overflows: at the end of the chain (the edge meets the vertex where the chain ends, or the crossing lies in the
    /// extension) a notch, which is a cap, unless the edge is a cliff edge; in the middle of the chain a cliff edge if
    /// the convexities are opposite and the options allow it, else a notch if they allow it, else a cliff edge if the
    /// edge is named one.
    ///
    /// # Errors
    /// [`BlendError::Overflow`] if no resolution is allowed; [`BlendUnsupported::Overflow`] where the resolution is a
    /// cliff edge, which needs the support by a curve.
    fn overflow(
        &self,
        piece: &TracedPiece,
        chain: &Chain,
        crossed: EdgeRef<'_>,
        at_chain_end: bool,
    ) -> Result<(), BlendError> {
        let named = self.options.cliff_edges.contains(&crossed.id());
        let cliff = || {
            Err(BlendError::Unsupported(BlendUnsupported::Overflow(
                piece.edge,
                crossed.id(),
            )))
        };
        if at_chain_end {
            return if named { cliff() } else { Ok(()) };
        }
        let t = (crossed.t0() + crossed.t1()) / 2.0;
        let opposite = match crossed.convexity(t) {
            Convexity::Convex(_) => !chain.convex,
            Convexity::Concave(_) => chain.convex,
            Convexity::Smooth => false,
        };
        let policy = self.options.overflow;
        if opposite && policy.cliff {
            cliff()
        } else if policy.notch {
            Ok(())
        } else if named {
            cliff()
        } else {
            Err(BlendError::Overflow(piece.edge, crossed.id()))
        }
    }

    /// The segment from `from` to `to` (parameter and corner) inside or outside the support, by the side of its
    /// middle.
    fn inside_or_free(
        &self,
        face: pm_topology::FaceRef<'_>,
        contact: &ContactCurve,
        from: (f64, usize),
        to: (f64, usize),
    ) -> Segment {
        let middle = (from.0 + to.0) / 2.0;
        let kind = match face.classify(contact.on_support.eval(middle)) {
            Containment::Outside => SheetCurveKind::Free,
            Containment::Inside | Containment::Boundary(..) => {
                SheetCurveKind::Contact(face.id(), contact.on_support.clone())
            }
        };
        Segment {
            t0: from.0,
            t1: to.0,
            start: from.1,
            end: to.1,
            kind,
            on_edge: None,
        }
    }

    /// The segment where the contact curve lies along an edge of its support: that edge between the corners, with the
    /// map from its parameter to that of the contact curve.
    ///
    /// # Errors
    /// [`BlendUnsupported::Overflow`] if it lies along more than one edge, or the parameters are not related affinely.
    fn along_edge(
        &self,
        face: pm_topology::FaceRef<'_>,
        piece: &TracedPiece,
        contact: &ContactCurve,
        crossing: &Crossing,
        from: (f64, usize),
        to: (f64, usize),
    ) -> Result<Segment, BlendError> {
        let edge = face.lane_at(crossing.lanes[0].lane).edge();
        let unsupported = BlendError::Unsupported(BlendUnsupported::Overflow(piece.edge, edge.id()));
        if crossing.lanes.len() != 1 || !matches!(contact.on_blend, PCurve::Line2(_)) {
            return Err(unsupported);
        }
        let span = crossing.lanes[0];
        let (alpha, beta) = contact
            .curve
            .parameter_map(
                from.0,
                to.0,
                edge.curve(),
                span.lane_t0.min(span.lane_t1),
                span.lane_t0.max(span.lane_t1),
                edge.tolerance() + contact.deviation.max(LINEAR_RESOLUTION),
            )
            .ok_or(unsupported)?;
        Ok(Segment {
            t0: from.0,
            t1: to.0,
            start: from.1,
            end: to.1,
            kind: SheetCurveKind::OnEdge(edge.id()),
            on_edge: Some((edge.id(), alpha, beta)),
        })
    }

    /// The loop of a piece, in the direction of travel with the piece on the left seen from its normal: the left
    /// contact curve forwards, the closing at its end, the right contact curve backwards, the closing at its start
    /// backwards; reversed for a concave blend, whose material lies on the side of the edge. `corners` per end of the
    /// piece the corners of the left and the right contact curve, `closings` per end the cross curve from left to
    /// right.
    fn loop_of(
        &mut self,
        (index, piece): (usize, &TracedPiece),
        corners: [[usize; 2]; 2],
        closings: [SheetUse; 2],
        meets: &Meets,
    ) -> Result<SheetPiece, BlendError> {
        let mut sides: [Vec<SheetUse>; 2] = [Vec::new(), Vec::new()];
        for (side, uses) in sides.iter_mut().enumerate() {
            let empty = Vec::new();
            let meets = meets.get(&(index, side)).unwrap_or(&empty);
            for s in self.segments(piece, side, [corners[0][side], corners[1][side]], meets)? {
                uses.push(self.contact_use(piece, side, s)?);
            }
        }
        let [start, end] = closings;
        let mut uses = sides[0].clone();
        uses.push(end);
        uses.extend(reversed(&sides[1]));
        uses.extend(reversed(&[start]));
        let chain = &self.chains[piece.chain];
        if !chain.convex {
            uses = reversed(&uses);
        }
        Ok(SheetPiece {
            cell: BlendCell::Blend(piece.edge),
            surface: piece.blended.surface.clone(),
            facing: if chain.convex != piece.blended.normal_reversed {
                Facing::Outward
            } else {
                Facing::Inward
            },
            blend: BlendKind::Section(chain.section_of(self.world, piece.edge)),
            loops: vec![align_uses(&piece.blended.surface, &uses, &self.curves)],
        })
    }
    /// The use of a segment of a contact curve in the loop of its piece, forwards, adding its curve: the contact curve
    /// itself over the segment, or the edge it lies on with the curve of the contact on the blend mapped to the
    /// parameter of the edge.
    fn contact_use(&mut self, piece: &TracedPiece, side: usize, s: Segment) -> Result<SheetUse, BlendError> {
        let contact = piece.contact(side);
        if let Some((edge, alpha, beta)) = s.on_edge {
            let e = self.world.edge(edge);
            let known = self
                .curves
                .iter()
                .position(|c| matches!(c.kind, SheetCurveKind::OnEdge(x) if x == edge));
            let (s0, s1) = ((s.t0 - beta) / alpha, (s.t1 - beta) / alpha);
            let curve = known.unwrap_or_else(|| {
                self.curves.push(SheetCurve {
                    curve: e.curve().clone(),
                    t0: s0.min(s1),
                    t1: s0.max(s1),
                    start: Some(if alpha > 0.0 { s.start } else { s.end }),
                    end: Some(if alpha > 0.0 { s.end } else { s.start }),
                    tol: e.tolerance().max(LINEAR_RESOLUTION),
                    kind: s.kind.clone(),
                });
                self.curves.len() - 1
            });
            let PCurve::Line2(line) = &contact.on_blend else {
                unreachable!("only a folded contact curve is mapped onto an edge, checked by the caller")
            };
            return Ok(SheetUse {
                curve,
                direction: if alpha > 0.0 {
                    Direction::Along
                } else {
                    Direction::Against
                },
                pcurve: PCurve::Line2(line.reparametrized(alpha, beta)),
            });
        }
        self.curves.push(SheetCurve {
            curve: contact.curve.clone(),
            t0: s.t0,
            t1: s.t1,
            start: Some(s.start),
            end: Some(s.end),
            tol: contact.deviation.max(LINEAR_RESOLUTION),
            kind: s.kind,
        });
        Ok(SheetUse {
            curve: self.curves.len() - 1,
            direction: Direction::Along,
            pcurve: contact.on_blend.clone(),
        })
    }
}

/// The vertex at the end of `edge` whose parameter is s, empty inside the edge.
fn vertex_at(edge: EdgeRef<'_>, s: f64) -> Option<VertexId> {
    if same_parameter(s, edge.t0()) {
        edge.start().map(|v| v.id())
    } else if same_parameter(s, edge.t1()) {
        edge.end().map(|v| v.id())
    } else {
        None
    }
}

/// Where the contact curves of two joined pieces meet at their shared cross curve, at the point p: inside the face if
/// both lie on the same support; on the smooth edge between their supports if the support changes there (the arcs
/// and lines of a rounded rim, whose faces continue each other tangentially at the vertex of the joint), a vertex at
/// an end of that edge; none if the supports differ without such an edge through p, a change of support the sheet
/// does not resolve.
fn support_change(world: &World, a: FaceId, b: FaceId, p: Vec3, tol: f64) -> Option<CornerOn> {
    if a == b {
        return Some(CornerOn::Nothing);
    }
    world.face(a).lanes().find_map(|lane| {
        let e = lane.edge();
        let between = e.lanes().any(|o| o.face().id() == b);
        let smooth = e.is_smooth() || e.convexity((e.t0() + e.t1()) / 2.0) == Convexity::Smooth;
        if !between || !smooth {
            return None;
        }
        let (t, d) = e.curve().project(p, e.t0(), e.t1());
        (d <= tol + e.tolerance()).then(|| match vertex_at(e, t) {
            Some(v) => CornerOn::Vertex(v),
            None => CornerOn::Edge(e.id(), t),
        })
    })
}

/// The vertices where a chain ends, empty for a closed chain.
fn chain_end_vertices(world: &World, chain: &Chain) -> Vec<VertexId> {
    let mut count: BTreeMap<VertexId, usize> = BTreeMap::new();
    for &e in &chain.edges {
        for v in world.edge(e).vertices() {
            *count.entry(v.id()).or_default() += 1;
        }
    }
    count.into_iter().filter(|&(_, n)| n == 1).map(|(v, _)| v).collect()
}
