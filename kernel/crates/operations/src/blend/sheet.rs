//! Phase B of the blend, the geometry: per edge the folded blend surface with its contact curves, per vertex where
//! the sheet ends (a cap, a mitre, a sphere) or goes on (a joint inside a chain), and from that the sheet: its pieces
//! with their loops, the curves of their rims and the corners where the curves end. The body is only read.
//!
//! Deviation: the documentation extends every sheet beyond the ends of its chain and leaves its cuts with the faces
//! at the ends and with other sheets to phase C, which asks every candidate pair. Here the configuration at each vertex
//! decides which surfaces cut the sheet there, and the cut is computed with the sheet, through the points where the
//! contact curves reach the rims of their supports; the cuts become curves of the sheet (`Cut`, `Mitre`) and the
//! continuations of edges up to a growing face (`Extension`), which the documentation keeps in the table of sewing.

use std::collections::BTreeMap;
use std::f64::consts::PI;
use std::sync::Arc;

use pm_face_algorithms::prelude::*;
use pm_face_algorithms::{Convexity, Transition};
use pm_geometric_algorithms::prelude::*;
use pm_geometric_algorithms::{
    BranchEnds, CurvePoint, Hints, IntersectionBranch, IntersectionError, LoopPiece, SearchRegion,
};
use pm_geometry::{
    BlendSection, Blended, ContactCurve, Curve, CurveEval, Frame, Line2, NormalSide, PCurve, PCurveEval, Sphere,
    SupportSide, Surface, SurfaceEval,
};
use pm_numerics::{Box2, Box3, LINEAR_RESOLUTION, MAX_LOCAL_TOL, Vec2, Vec3, same_parameter};
use pm_oriented_geometry::prelude::*;
use pm_topology::{BlendKind, Direction, EdgeId, FaceId, Facing, LaneId, VertexId, World};

use super::definition::{Chain, End};
use super::trace::blend_of_edge;
use super::{BLEND_EXTENSION_LIMIT, BlendCell, BlendError, BlendUnsupported, STRIP_SAMPLES, SewPartner};

/// The sheet of one call: all pieces of all chains with the curves of their rims, before they are in the body.
///
/// Invariant: every use of a curve in a loop names an index into `curves`, every end of a curve an index into
/// `corners`; the loops are chained by the corners and run with the piece on their left, seen from the side of its
/// outward normal. Established by [`build`].
#[derive(Clone, Debug)]
pub(super) struct Sheet {
    /// The pieces of every edge, chain by chain, then the corner faces.
    pub pieces: Vec<SheetPiece>,
    /// The curves of the rims of all pieces, each once.
    pub curves: Vec<SheetCurve>,
    /// The ends of the curves, each place once.
    pub corners: Vec<SheetCorner>,
    /// The faces that cap a blend at a vertex and are rerouted up to it.
    pub caps: Vec<Cap>,
    /// The edges the blend rounds; they go with their strips.
    pub blended: Vec<EdgeId>,
    /// Edges of the body split at a corner whose piece at the vertex lies in the strips and goes with them.
    pub consumed: Vec<(EdgeId, VertexId)>,
    /// The faces the blends touch along their contact curves, each once, ascending.
    pub supports: Vec<FaceId>,
}

/// A piece of the sheet: the blend surface of an edge or a corner face, with its loops.
#[derive(Clone, Debug)]
pub(super) struct SheetPiece {
    /// What it arises from.
    pub cell: BlendCell,
    /// The surface.
    pub surface: Surface,
    /// The orientation of its normal to the material.
    pub facing: Facing,
    /// The attribute of the face.
    pub blend: BlendKind,
    /// The rim, in the direction of travel.
    pub loops: Vec<Vec<SheetUse>>,
}

/// A curve in a loop of a piece, or in a path a face is rerouted along.
#[derive(Clone, Debug)]
pub(super) struct SheetUse {
    /// Index into the curves of the sheet.
    pub curve: usize,
    /// Along: the loop runs through the curve in the direction of its parameter.
    pub direction: Direction,
    /// The curve on the surface of the piece, in the parameter of the curve.
    pub pcurve: PCurve,
}

/// A curve of the rim of the sheet.
#[derive(Clone, Debug)]
pub(super) struct SheetCurve {
    /// The curve.
    pub curve: Curve,
    /// Start of its range.
    pub t0: f64,
    /// End of its range.
    pub t1: f64,
    /// The corner at the start; both empty for a closed curve without corners.
    pub start: Option<usize>,
    /// The corner at the end.
    pub end: Option<usize>,
    /// The largest deviation of the curve from its curves on the surfaces, at least the linear resolution.
    pub tol: f64,
    /// What the curve is.
    pub kind: SheetCurveKind,
}

/// What a curve of the sheet is.
#[derive(Clone, Debug)]
pub(super) enum SheetCurveKind {
    /// The blend touches the face along it tangentially: on that face with its curve there.
    Contact(FaceId, PCurve),
    /// A cross section of a blend: between two blends of a chain, or between a blend and a corner face.
    Cross,
    /// The cut of a blend with the face that caps it at a vertex (see [`Cap`]), with its curve on that face.
    Cut(PCurve),
    /// The cut of two blends that end at a vertex.
    Mitre,
    /// An edge of the body on which a contact curve lies: the blend meets the face beyond it along the edge, and the
    /// support vanishes in the strip.
    OnEdge(EdgeId),
    /// The continuation of an edge of the body beyond its vertex up to the sheet, on the curve of the edge.
    Extension(EdgeId),
    /// A rim that borders no face of the body: the end of a sheet beyond a cap or a mitre, and the piece of a contact
    /// curve beyond the place where the mitre of its blend begins. A piece at such a rim never stays. Only the general
    /// path builds it.
    Free,
    /// The piece of a contact curve where it has left its support: on the surface of that face, outside the face, with
    /// its curve there. It borders no face of the body, unless that face grows over it as a crossing face of another
    /// blend: at a mitre of two blends on different supports, the face beyond the edge between those supports grows
    /// up to the sheet of the other blend, and the contact curve of its own blend beyond that edge bounds the growth.
    /// A piece at such a rim stays only where the face borders it. Only the general path builds it.
    Off(FaceId, PCurve),
    /// The cross section of a blend at the end of its chain where no face of the body caps it: the edge between the
    /// blend and the planar end face that closes it there, sharp. Only the general path builds it.
    Section,
    /// The rim of an end face on a support of its blend, a line from the vertex where the chain ends to the contact
    /// curve: on that face with its curve there, it ends the strip on it; sharp. Only the general path builds it.
    EndOn(FaceId, PCurve),
}

impl SheetCurve {
    /// The curve on `surface` of this continuation of an edge ([`SheetCurveKind::Extension`]), from `lane`, the curve
    /// of the lane of that edge (or of a piece of it) in a face on `surface`: continued over the range of the
    /// continuation from its end at the vertex of the edge, its corner on that vertex in `corners`
    /// ([`GeometricAlgorithmsCurve::continued_pcurve`] within the tolerance of the continuation). The curve of a lane
    /// holds beyond its edge only where it is exact; a fitted one is fitted again over the continuation.
    ///
    /// # Preconditions
    /// The curve is a continuation, with a corner on the vertex of its edge at one end.
    ///
    /// # Errors
    /// [`IntersectionError::NotConverged`] if the curve has to be fitted and the fit fails.
    ///
    /// # Cost
    /// That of [`GeometricAlgorithmsCurve::continued_pcurve`].
    pub(super) fn continued_lane(
        &self,
        corners: &[SheetCorner],
        surface: &Surface,
        lane: &PCurve,
    ) -> Result<PCurve, IntersectionError> {
        assert!(
            matches!(self.kind, SheetCurveKind::Extension(_)),
            "only a continuation of an edge continues the curve of its lane"
        );
        let at_vertex = |corner: Option<usize>| corner.is_some_and(|k| matches!(corners[k].on, CornerOn::Vertex(_)));
        let at = if at_vertex(self.start) {
            self.t0
        } else {
            assert!(
                at_vertex(self.end),
                "a continuation starts or ends at the vertex of its edge"
            );
            self.t1
        };
        self.curve
            .continued_pcurve(surface, lane, (self.t0, self.t1), at, self.tol)
            .map(|(pcurve, _)| pcurve)
    }
}

impl SheetCurveKind {
    /// The face of the body on whose surface the curve lies, where it is known: the support of a contact curve, inside
    /// it or beyond it, and the support on which the rim of an end face lies.
    pub(super) fn surface_of(&self) -> Option<FaceId> {
        match self {
            SheetCurveKind::Contact(f, _) | SheetCurveKind::Off(f, _) | SheetCurveKind::EndOn(f, _) => Some(*f),
            SheetCurveKind::Cross
            | SheetCurveKind::Cut(_)
            | SheetCurveKind::Mitre
            | SheetCurveKind::OnEdge(_)
            | SheetCurveKind::Extension(_)
            | SheetCurveKind::Free
            | SheetCurveKind::Section => None,
        }
    }
}

/// Where a corner of the sheet lies on the body.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(super) enum CornerOn {
    /// In the interior of a face, or beyond the body.
    Nothing,
    /// At a vertex of the body.
    Vertex(VertexId),
    /// In the interior of an edge of the body, at its parameter.
    Edge(EdgeId, f64),
}

/// An end of curves of the sheet.
#[derive(Clone, Copy, Debug)]
pub(super) struct SheetCorner {
    /// The point.
    pub position: Vec3,
    /// The deviation of the curves that end here, at least the linear resolution.
    pub tol: f64,
    /// Where it lies on the body.
    pub on: CornerOn,
}

/// A face that caps a blend at a vertex: its lanes from the corner on one of its edges at the vertex over the vertex to
/// the corner on the other are replaced by the cut with the blend, and where a corner lies beyond the vertex on the
/// continuation of the edge, by that continuation too.
#[derive(Clone, Debug)]
pub(super) struct Cap {
    /// The vertex where the blend ends.
    pub vertex: VertexId,
    /// The face, before anything is imprinted.
    pub face: FaceId,
    /// Per edge of the cap at the vertex.
    pub sides: [CapSide; 2],
    /// Index of the cut in the curves of the sheet.
    pub cut: usize,
}

/// One of the two edges of a cap at its vertex.
#[derive(Clone, Copy, Debug)]
pub(super) struct CapSide {
    /// The edge of the body.
    pub edge: EdgeId,
    /// Index of the corner where the contact curve meets it or its continuation.
    pub corner: usize,
    /// The parameter of that corner on the curve of the edge.
    pub at: f64,
    /// Index of the continuation up to the corner beyond the vertex, if the face grows there.
    pub extension: Option<usize>,
}

/// The blend of one edge while the sheet is built.
struct EdgeBlend {
    edge: EdgeId,
    /// The faces left and right of the blend, see [`SupportSide`].
    faces: [FaceId; 2],
    /// The lanes of the edge in these faces.
    lanes: [LaneId; 2],
    blended: Blended,
    contacts: [ContactCurve; 2],
    convex: bool,
    radius: f64,
    section: Arc<BlendSection>,
    /// Per end (at t0, at t1) and side: where the contact curve ends, its parameter and corner.
    ends: [[Option<(f64, usize)>; 2]; 2],
    /// Per end: the curves from the corner of the left contact to that of the right, with their curves on the blend.
    closings: [Vec<SheetUse>; 2],
}

/// A contact curve of the sheet on its support, for the check that the strips stay apart.
struct StripRim {
    face: FaceId,
    /// The index of the blend.
    blend: usize,
    /// The index of the curve in the sheet.
    curve: usize,
}

/// The corner face at a vertex where three blends meet: a piece of a sphere and the cross curves that bound it.
struct CornerPiece {
    vertex: VertexId,
    sphere: Surface,
    convex: bool,
    /// The cross curves with their curves on the sphere.
    arcs: Vec<(usize, PCurve)>,
}

/// Builds the sheet of the chains.
///
/// # Errors
/// [`BlendError::TooBig`] where no ball fits; [`BlendError::NoCap`] where a contact curve does not reach the rim of
/// its support near a vertex or a cap does not cut the blend; [`BlendError::IntersectionFailed`];
/// [`BlendError::Unsupported`] for what the sheet does not resolve (see the module of the blend).
///
/// # Cost
/// Per edge a folded surface in O(1); per vertex a few intersections of curves and one of two surfaces, in closed form
/// for planes, cylinders, cones and tori in the positions of extrusions and revolutions; per contact curve its
/// crossings with the loops of its support.
pub(super) fn build(world: &World, chains: &[Chain]) -> Result<Sheet, BlendError> {
    let mut b = Builder {
        world,
        blends: Vec::new(),
        corners: Vec::new(),
        curves: Vec::new(),
        caps: Vec::new(),
        consumed: Vec::new(),
        corner_pieces: Vec::new(),
    };
    let mut of_edge: BTreeMap<EdgeId, usize> = BTreeMap::new();
    for chain in chains {
        for &edge in &chain.edges {
            of_edge.insert(edge, b.blends.len());
            b.blends.push(edge_blend(world, edge, chain)?);
        }
    }
    let at = |end: End| (of_edge[&end.0], usize::from(end.1));
    let mut joined: Vec<(usize, usize)> = Vec::new();
    for chain in chains {
        for joint in &chain.joints {
            b.joint(joint.vertex, at(joint.ends[0]), at(joint.ends[1]))?;
            joined.extend([at(joint.ends[0]), at(joint.ends[1])]);
        }
    }
    let mut at_vertex: BTreeMap<VertexId, Vec<(usize, usize)>> = BTreeMap::new();
    for (i, blend) in b.blends.iter().enumerate() {
        let edge = world.edge(blend.edge);
        for (k, v) in [(0, edge.start()), (1, edge.end())] {
            if let Some(v) = v
                && !joined.contains(&(i, k))
            {
                at_vertex.entry(v.id()).or_default().push((i, k));
            }
        }
    }
    for (&v, ends) in &at_vertex {
        if joined
            .iter()
            .any(|&(i, k)| vertex_at(world, b.blends[i].edge, k) == Some(v))
        {
            return Err(unsupported_vertex(v));
        }
        match ends[..] {
            [one] => b.cap(v, one)?,
            [first, second] => b.mitre(v, first, second)?,
            [first, second, third] => b.corner(v, [first, second, third])?,
            _ => return Err(unsupported_vertex(v)),
        }
    }
    b.finish()
}

/// The vertex of the edge at its end `k` (0 at t0, 1 at t1).
fn vertex_at(world: &World, edge: EdgeId, k: usize) -> Option<VertexId> {
    let e = world.edge(edge);
    if k == 0 { e.start() } else { e.end() }.map(|v| v.id())
}

/// The failure for a configuration at `v` the sewing does not resolve.
fn unsupported_vertex(v: VertexId) -> BlendError {
    BlendError::Unsupported(BlendUnsupported::Vertex(v))
}

/// The side of the normal of the surface of `facing` on which the centre lies: in the material for a convex blend,
/// in the air for a concave one.
pub(super) fn centre_side(facing: Facing, convex: bool) -> NormalSide {
    match (facing, convex) {
        (Facing::Outward, true) | (Facing::Inward, false) => NormalSide::Negative,
        (Facing::Inward, true) | (Facing::Outward, false) => NormalSide::Positive,
    }
}

/// The folded blend of one edge of a chain, from B1 of the general path ([`super::trace::blend_of_edge`]).
///
/// # Errors
/// Those of B1; [`BlendUnsupported::Surface`] for a blend that does not fold, a cross section that is not constant or a
/// contact curve that collapses to a pole, which the closed form does not resolve.
fn edge_blend(world: &World, edge: EdgeId, chain: &Chain) -> Result<EdgeBlend, BlendError> {
    let not_folded = BlendError::Unsupported(BlendUnsupported::Surface(edge));
    if chain.section.constant_size().is_none() {
        return Err(not_folded);
    }
    let b = blend_of_edge(world, edge, chain)?;
    let pole = [SupportSide::Left, SupportSide::Right]
        .into_iter()
        .any(|side| b.blended.pole(side).is_some());
    if b.blended.symmetry.is_none() || pole {
        return Err(not_folded);
    }
    let e = world.edge(edge);
    let folded = |side| {
        b.blended
            .contact(side, e.t0(), e.t1())
            .expect("the contact curves of a folded blend are exact")
    };
    let contacts = [folded(SupportSide::Left), folded(SupportSide::Right)];
    Ok(EdgeBlend {
        edge,
        faces: b.faces,
        lanes: b.lanes,
        blended: b.blended,
        contacts,
        convex: chain.convex,
        radius: chain.radius,
        section: chain.section.clone(),
        ends: [[None; 2]; 2],
        closings: [Vec::new(), Vec::new()],
    })
}

/// A point where two curves meet near a place, with the parameters on both.
#[derive(Clone, Copy, Debug)]
struct Meet {
    t: f64,
    s: f64,
    position: Vec3,
}

/// What became of a contact curve where it reaches an edge of its support at a vertex.
enum Reach {
    /// It meets the edge inside: the corner lies on the edge, the piece at the vertex goes.
    Inside(f64),
    /// It meets the edge in its far vertex, at the parameter of that end: the corner is that vertex, and the whole
    /// edge lies in the strip and goes. A radius equal to the length of the edge, which designers choose on purpose.
    AtVertex(VertexId, f64),
    /// It meets the continuation of the edge beyond the vertex: the edge grows to it.
    Beyond(f64),
}

impl Reach {
    /// The parameter of the meeting on the curve of the edge.
    fn at(&self) -> f64 {
        match *self {
            Reach::Inside(s) | Reach::AtVertex(_, s) | Reach::Beyond(s) => s,
        }
    }
}

struct Builder<'w> {
    world: &'w World,
    blends: Vec<EdgeBlend>,
    corners: Vec<SheetCorner>,
    curves: Vec<SheetCurve>,
    caps: Vec<Cap>,
    consumed: Vec<(EdgeId, VertexId)>,
    corner_pieces: Vec<CornerPiece>,
}

impl Builder<'_> {
    /// The parameter of the blend `b` at its end `k`.
    fn param(&self, b: usize, k: usize) -> f64 {
        let e = self.world.edge(self.blends[b].edge);
        if k == 0 { e.t0() } else { e.t1() }
    }

    /// The width of the strip of the blend `b` at t: the larger distance of the contact points from the edge.
    fn width(&self, b: usize, t: f64) -> f64 {
        let blend = &self.blends[b];
        let e = self.world.edge(blend.edge).curve().eval(t);
        blend
            .contacts
            .iter()
            .map(|c| c.curve.eval(t).dist(e))
            .fold(0.0, f64::max)
    }

    /// How far the search reaches beyond the end `k` of the blend `b`: [`BLEND_EXTENSION_LIMIT`] widths of its strip.
    fn reach(&self, b: usize, k: usize) -> f64 {
        BLEND_EXTENSION_LIMIT * self.width(b, self.param(b, k))
    }

    /// The corner at `position` on `on`, with at least the tolerance `tol`: a corner already there on the same vertex,
    /// or on the same edge within both tolerances, is the same corner (every place once), e.g. where the contact
    /// curves of two blends meet an edge in the same point; otherwise a new one.
    fn add_corner(&mut self, position: Vec3, tol: f64, on: CornerOn) -> usize {
        let tol = tol.max(LINEAR_RESOLUTION);
        let known = self.corners.iter().position(|c| match (c.on, on) {
            (CornerOn::Vertex(a), CornerOn::Vertex(b)) => a == b,
            (CornerOn::Edge(x, _), CornerOn::Edge(y, _)) => x == y && c.position.dist(position) <= c.tol + tol,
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

    /// The corner at the vertex `w` of the body, met by a curve of the sheet at `meeting`: its tolerance covers
    /// both.
    fn add_vertex_corner(&mut self, w: VertexId, meeting: Vec3) -> usize {
        let point = self.world.vertex(w).point();
        self.add_corner(point, point.dist(meeting), CornerOn::Vertex(w))
    }

    fn add_curve(&mut self, curve: SheetCurve) -> usize {
        self.curves.push(curve);
        self.curves.len() - 1
    }

    /// The edges at `v` other than `except`, each with two lanes in different faces and not smooth; empty otherwise.
    fn sharp_others(&self, v: VertexId, except: &[EdgeId]) -> Option<Vec<EdgeId>> {
        let mut others = Vec::new();
        for edge in self.world.vertex(v).edges() {
            if except.contains(&edge.id()) {
                continue;
            }
            if edge.lanes().count() != 2 || edge.is_slit() || edge.is_smooth() {
                return None;
            }
            let t = if edge.start().map(|s| s.id()) == Some(v) {
                edge.t0()
            } else {
                edge.t1()
            };
            if edge.convexity(t) == Convexity::Smooth {
                return None;
            }
            others.push(edge.id());
        }
        Some(others)
    }

    /// The faces of an edge with two lanes.
    fn faces(&self, edge: EdgeId) -> [FaceId; 2] {
        let mut lanes = self.world.edge(edge).lanes().map(|l| l.face().id());
        match (lanes.next(), lanes.next()) {
            (Some(a), Some(b)) => [a, b],
            _ => panic!("an edge at a blended vertex has two lanes, checked before"),
        }
    }

    /// The joint at `v` between the end `first` of one blend and the end `second` of the next in the chain: the
    /// contact curves on a common face meet in a corner inside it, those on faces that change across a smooth edge
    /// at `v` in a corner on that edge; the cross section at `v` closes both blends and joins them smoothly.
    fn joint(&mut self, v: VertexId, first: (usize, usize), second: (usize, usize)) -> Result<(), BlendError> {
        let (b1, k1) = first;
        let (b2, k2) = second;
        let (t1, t2) = (self.param(b1, k1), self.param(b2, k2));
        let blended = [self.blends[b1].edge, self.blends[b2].edge];
        let others = self.smooth_others(v, &blended).ok_or_else(|| unsupported_vertex(v))?;
        let (f1, f2) = (self.blends[b1].faces, self.blends[b2].faces);
        // The side of the second blend that lies on the same or the continuing face as each side of the first.
        let partner = match (f2.iter().position(|&f| f == f1[0]), f2.iter().position(|&f| f == f1[1])) {
            (Some(a), Some(b)) => [a, b],
            (Some(a), None) => [a, 1 - a],
            (None, Some(b)) => [1 - b, b],
            (None, None) => return Err(unsupported_vertex(v)),
        };
        let mut corners = [0usize; 2];
        for s1 in 0..2 {
            let p1 = self.blends[b1].contacts[s1].curve.eval(t1);
            let p2 = self.blends[b2].contacts[partner[s1]].curve.eval(t2);
            let gap = p1.dist(p2);
            if gap > LINEAR_RESOLUTION {
                return Err(unsupported_vertex(v));
            }
            let (face, next) = (f1[s1], f2[partner[s1]]);
            let on = if face == next {
                CornerOn::Nothing
            } else {
                let smooth = others
                    .iter()
                    .copied()
                    .find(|&x| {
                        let f = self.faces(x);
                        f.contains(&face) && f.contains(&next)
                    })
                    .ok_or_else(|| unsupported_vertex(v))?;
                let x = self.world.edge(smooth);
                let at_start = x.start().map(|s| s.id()) == Some(v);
                let reach = param_reach(x.curve(), if at_start { x.t0() } else { x.t1() }, self.reach(b1, k1));
                let (t, d) = x.curve().project(p1, x.t0() - reach, x.t1() + reach);
                if d > x.tolerance() + LINEAR_RESOLUTION || !inside(x.t0(), x.t1(), t) {
                    return Err(BlendError::Unsupported(BlendUnsupported::Overflow(
                        self.blends[b1].edge,
                        smooth,
                    )));
                }
                self.consumed.push((smooth, v));
                CornerOn::Edge(smooth, t)
            };
            corners[s1] = self.add_corner(p1, gap, on);
        }
        let curve = self.blends[b1].blended.cross_curve(t1);
        let (vl, vr) = self.blends[b1].blended.contact_places();
        let cross = self.add_curve(SheetCurve {
            curve,
            t0: vl,
            t1: vr,
            start: Some(corners[0]),
            end: Some(corners[1]),
            tol: LINEAR_RESOLUTION,
            kind: SheetCurveKind::Cross,
        });
        // The place on the cross section of the second blend grows with that of the first where the edges run the
        // same way through the vertex, against it otherwise.
        let tangent = |b: usize, t: f64| self.world.edge(self.blends[b].edge).curve().derivative(t);
        let sigma = if tangent(b1, t1).dot(tangent(b2, t2)) > 0.0 {
            1.0
        } else {
            -1.0
        };
        let on_second = {
            let blended = &self.blends[b2].blended;
            let start = blended.on_surface(t2, 0.0);
            PCurve::Line2(Line2::new(start, blended.on_surface(t2, sigma) - start))
        };
        for s1 in 0..2 {
            self.blends[b1].ends[k1][s1] = Some((t1, corners[s1]));
            self.blends[b2].ends[k2][partner[s1]] = Some((t2, corners[s1]));
        }
        self.blends[b1].closings[k1] = vec![SheetUse {
            curve: cross,
            direction: Direction::Along,
            pcurve: self.blends[b1].blended.cross(t1),
        }];
        self.blends[b2].closings[k2] = vec![SheetUse {
            curve: cross,
            direction: if partner[0] == 0 {
                Direction::Along
            } else {
                Direction::Against
            },
            pcurve: on_second,
        }];
        Ok(())
    }

    /// The edges at `v` other than `except`, at most one, with two lanes in different faces: at a joint the chain
    /// links only across smooth edges, and a change of both supports at once is not resolved.
    fn smooth_others(&self, v: VertexId, except: &[EdgeId]) -> Option<Vec<EdgeId>> {
        let others: Vec<EdgeId> = self
            .world
            .vertex(v)
            .edges()
            .map(|e| e.id())
            .filter(|e| !except.contains(e))
            .collect();
        (others.len() <= 1
            && others.iter().all(|&x| {
                let e = self.world.edge(x);
                e.lanes().count() == 2 && !e.is_slit()
            }))
        .then_some(others)
    }

    /// Where the contact curve `side` of the blend `b` meets the edge `x` at the end `k` at vertex `v`: within the
    /// reach of the search on both, the meeting nearest to the vertex; inside the edge, or beyond the vertex on its
    /// continuation.
    ///
    /// # Errors
    /// [`BlendError::NoCap`] if they do not meet; [`BlendUnsupported::Overflow`] if they meet beyond the far end of
    /// the edge; [`BlendError::IntersectionFailed`].
    fn reach_edge(&self, b: usize, k: usize, side: usize, x: EdgeId, v: VertexId) -> Result<(Meet, Reach), BlendError> {
        let blend = &self.blends[b];
        let t = self.param(b, k);
        let ext = self.reach(b, k);
        let contact = &blend.contacts[side].curve;
        let dt = param_reach(contact, t, ext);
        let edge = self.world.edge(x);
        let at_start = edge.start().map(|s| s.id()) == Some(v);
        let tv = if at_start { edge.t0() } else { edge.t1() };
        let ds = param_reach(edge.curve(), tv, ext);
        let (s0, s1) = if at_start {
            (edge.t0() - ds, edge.t1())
        } else {
            (edge.t0(), edge.t1() + ds)
        };
        let tol = edge.tolerance() + LINEAR_RESOLUTION;
        let near = self.world.vertex(v).point();
        let meet = nearest(contact, (t - dt, t + dt), edge.curve(), (s0, s1), tol, near)
            .map_err(|why| BlendError::IntersectionFailed(BlendCell::Blend(blend.edge), SewPartner::Edge(x), why))?
            .ok_or(BlendError::NoCap(v))?;
        let far = if at_start { edge.end() } else { edge.start() };
        let reach = if inside(edge.t0(), edge.t1(), meet.s) {
            Reach::Inside(meet.s)
        } else if let Some(w) = far
            && meet.position.dist(w.point()) <= w.tolerance().max(LINEAR_RESOLUTION) + tol
        {
            Reach::AtVertex(w.id(), if at_start { edge.t1() } else { edge.t0() })
        } else if (at_start && meet.s < edge.t0()) || (!at_start && meet.s > edge.t1()) {
            Reach::Beyond(meet.s)
        } else {
            return Err(BlendError::Unsupported(BlendUnsupported::Overflow(blend.edge, x)));
        };
        Ok((meet, reach))
    }

    /// A blend that ends at `v`, a vertex of three edges, where the third face caps it: the contact curves end where
    /// they meet the edges of the cap at `v` (inside them, the cap shrinks; on their continuations, it grows), and
    /// the cut of the cap with the blend between these corners closes the blend.
    fn cap(&mut self, v: VertexId, (b, k): (usize, usize)) -> Result<(), BlendError> {
        let edge = self.blends[b].edge;
        let others = self.sharp_others(v, &[edge]).ok_or_else(|| unsupported_vertex(v))?;
        let [x0, x1] = others[..] else {
            return Err(unsupported_vertex(v));
        };
        let faces = self.blends[b].faces;
        let mut sides = [x0, x1];
        if !self.faces(x0).contains(&faces[0]) {
            sides = [x1, x0];
        }
        let cap_face = |x: EdgeId, support: FaceId| {
            let f = self.faces(x);
            if f[0] == support { f[1] } else { f[0] }
        };
        if !self.faces(sides[0]).contains(&faces[0]) || !self.faces(sides[1]).contains(&faces[1]) {
            return Err(unsupported_vertex(v));
        }
        let face = cap_face(sides[0], faces[0]);
        if face != cap_face(sides[1], faces[1]) || faces.contains(&face) {
            return Err(unsupported_vertex(v));
        }
        let mut cap_sides = Vec::new();
        let mut points = Vec::new();
        let mut grows = 0;
        for (side, &x) in sides.iter().enumerate() {
            let (meet, reach) = self.reach_edge(b, k, side, x, v)?;
            let at = reach.at();
            let (corner, extension) = match reach {
                Reach::Inside(s) => {
                    self.consumed.push((x, v));
                    (self.add_corner(meet.position, 0.0, CornerOn::Edge(x, s)), None)
                }
                Reach::AtVertex(w, _) => {
                    self.consumed.push((x, v));
                    (self.add_vertex_corner(w, meet.position), None)
                }
                Reach::Beyond(s) => {
                    grows += 1;
                    let corner = self.add_corner(meet.position, 0.0, CornerOn::Nothing);
                    let at_vertex = self.add_corner(self.world.vertex(v).point(), 0.0, CornerOn::Vertex(v));
                    let e = self.world.edge(x);
                    let tv = if e.start().map(|s| s.id()) == Some(v) {
                        e.t0()
                    } else {
                        e.t1()
                    };
                    let (lo, hi, start, end) = if s < tv {
                        (s, tv, corner, at_vertex)
                    } else {
                        (tv, s, at_vertex, corner)
                    };
                    let extension = self.add_curve(SheetCurve {
                        curve: e.curve().clone(),
                        t0: lo,
                        t1: hi,
                        start: Some(start),
                        end: Some(end),
                        tol: e.tolerance(),
                        kind: SheetCurveKind::Extension(x),
                    });
                    (corner, Some(extension))
                }
            };
            self.blends[b].ends[k][side] = Some((meet.t, corner));
            points.push(meet.position);
            cap_sides.push(CapSide {
                edge: x,
                corner,
                at,
                extension,
            });
        }
        if grows == 2 {
            return Err(unsupported_vertex(v));
        }
        let t = self.param(b, k);
        let ext = self.reach(b, k);
        let blend = &self.blends[b];
        let cs = self.world.face(face);
        let region = SearchRegion {
            uv_a: blend_region(&blend.blended, t, param_reach(&blend.contacts[0].curve, t, ext)),
            uv_b: cs.surface().principal_region(cs.uv_box().expanded(ext)),
            space: Box3::from_points(points.iter().copied().chain([blend.blended.centre_at(t)])).expanded(ext),
        };
        let tol = LINEAR_RESOLUTION
            + sides
                .iter()
                .map(|&x| self.world.edge(x).tolerance())
                .fold(0.0, f64::max);
        let partner = SewPartner::Face(face);
        let branch = cut_between(&blend.blended, cs.surface(), &region, &points, tol, |p| {
            inside_strip(&blend.blended, p, t)
        })
        .map_err(|why| BlendError::IntersectionFailed(BlendCell::Blend(blend.edge), partner, why))?
        .ok_or(BlendError::NoCap(v))?;
        let (from_left, cut) = self.cut_curve(&branch, [cap_sides[0].corner, cap_sides[1].corner], |b| {
            SheetCurveKind::Cut(b.pcurve_b.clone())
        });
        let anchor_side = if from_left { 0 } else { 1 };
        let anchor = self.uv_on_face(sides[anchor_side], face, cap_sides[anchor_side].at);
        if let SheetCurveKind::Cut(pcurve) = &mut self.curves[cut].kind {
            *pcurve = aligned(cs.surface(), pcurve, branch.t0, branch.t1, !from_left, anchor);
        }
        self.blends[b].closings[k] = vec![SheetUse {
            curve: cut,
            direction: if from_left {
                Direction::Along
            } else {
                Direction::Against
            },
            pcurve: branch.pcurve_a.clone(),
        }];
        self.caps.push(Cap {
            vertex: v,
            face,
            sides: [cap_sides[0], cap_sides[1]],
            cut,
        });
        Ok(())
    }

    /// The curve of a branch between two corners as a curve of the sheet, and whether the branch runs from the first
    /// corner to the second.
    fn cut_curve(
        &mut self,
        branch: &IntersectionBranch,
        corners: [usize; 2],
        kind: impl Fn(&IntersectionBranch) -> SheetCurveKind,
    ) -> (bool, usize) {
        let start = branch.curve.eval(branch.t0);
        let forward = start.dist(self.corners[corners[0]].position) <= start.dist(self.corners[corners[1]].position);
        let (s, e) = if forward {
            (corners[0], corners[1])
        } else {
            (corners[1], corners[0])
        };
        let tol = branch.deviation.max(LINEAR_RESOLUTION);
        for c in [s, e] {
            self.corners[c].tol = self.corners[c].tol.max(tol);
        }
        let index = self.add_curve(SheetCurve {
            curve: branch.curve.clone(),
            t0: branch.t0,
            t1: branch.t1,
            start: Some(s),
            end: Some(e),
            tol,
            kind: kind(branch),
        });
        (forward, index)
    }

    /// The (u, v) on the face `face` of the point at the parameter `t` of the edge `x` or its continuation: on the
    /// curve of the lane of `x` in that face, which holds over the whole curve of the edge.
    fn uv_on_face(&self, x: EdgeId, face: FaceId, t: f64) -> Vec2 {
        self.world
            .edge(x)
            .lanes()
            .find(|l| l.face().id() == face)
            .expect("the edge lies in the face")
            .pcurve()
            .eval(t)
    }

    /// Two blends of the same convexity and radius that end at `v`, a vertex of three edges, where they share a face:
    /// their contact curves on it meet inside it, those on the other faces meet the third edge in the same point, and
    /// the blends cut each other between both corners.
    fn mitre(&mut self, v: VertexId, first: (usize, usize), second: (usize, usize)) -> Result<(), BlendError> {
        let ((b1, k1), (b2, k2)) = (first, second);
        let (e1, e2) = (self.blends[b1].edge, self.blends[b2].edge);
        if b1 == b2
            || self.blends[b1].convex != self.blends[b2].convex
            || self.blends[b1].radius != self.blends[b2].radius
        {
            return Err(unsupported_vertex(v));
        }
        let others = self.sharp_others(v, &[e1, e2]).ok_or_else(|| unsupported_vertex(v))?;
        let [g] = others[..] else {
            return Err(unsupported_vertex(v));
        };
        let common: Vec<FaceId> = self.blends[b1]
            .faces
            .iter()
            .copied()
            .filter(|f| self.blends[b2].faces.contains(f))
            .collect();
        let [face] = common[..] else {
            return Err(unsupported_vertex(v));
        };
        let s1 = usize::from(self.blends[b1].faces[1] == face);
        let s2 = usize::from(self.blends[b2].faces[1] == face);
        let g_faces = self.faces(g);
        if !g_faces.contains(&self.blends[b1].faces[1 - s1]) || !g_faces.contains(&self.blends[b2].faces[1 - s2]) {
            return Err(unsupported_vertex(v));
        }
        let (t1, t2) = (self.param(b1, k1), self.param(b2, k2));
        let ext = self.reach(b1, k1).max(self.reach(b2, k2));
        let c1 = &self.blends[b1].contacts[s1].curve;
        let c2 = &self.blends[b2].contacts[s2].curve;
        let near = self.world.vertex(v).point();
        let all = meets(
            c1,
            (t1 - param_reach(c1, t1, ext), t1 + param_reach(c1, t1, ext)),
            c2,
            (t2 - param_reach(c2, t2, ext), t2 + param_reach(c2, t2, ext)),
            LINEAR_RESOLUTION,
        )
        .map_err(|why| {
            BlendError::IntersectionFailed(BlendCell::Blend(e1), SewPartner::Sheet(BlendCell::Blend(e2)), why)
        })?;
        let x = *all
            .iter()
            .min_by(|p, q| p.position.dist(near).total_cmp(&q.position.dist(near)))
            .ok_or_else(|| unsupported_vertex(v))?;
        // Per blend its range about the vertex for the cut: the reach of the extension, beyond the end of the chain
        // up to the limit of a mitre ([`mitre_limit`]).
        let sign = |k: usize| if k == 0 { -1.0 } else { 1.0 };
        let limits = [
            mitre_limit(t1, sign(k1), x.t, all.iter().map(|m| m.t)),
            mitre_limit(t2, sign(k2), x.s, all.iter().map(|m| m.s)),
        ];
        let (q1, r1) = self.reach_edge(b1, k1, 1 - s1, g, v)?;
        let (q2, r2) = self.reach_edge(b2, k2, 1 - s2, g, v)?;
        let gap = q1.position.dist(q2.position);
        if gap > LINEAR_RESOLUTION + self.world.edge(g).tolerance() {
            return Err(unsupported_vertex(v));
        }
        let cq = match (r1, r2) {
            (Reach::Inside(sg), Reach::Inside(_)) => self.add_corner(q1.position, gap, CornerOn::Edge(g, sg)),
            (Reach::AtVertex(w, _), Reach::AtVertex(..)) => self.add_vertex_corner(w, q1.position),
            _ => return Err(unsupported_vertex(v)),
        };
        self.consumed.push((g, v));
        let cx = self.add_corner(x.position, 0.0, CornerOn::Nothing);
        self.blends[b1].ends[k1][s1] = Some((x.t, cx));
        self.blends[b2].ends[k2][s2] = Some((x.s, cx));
        self.blends[b1].ends[k1][1 - s1] = Some((q1.t, cq));
        self.blends[b2].ends[k2][1 - s2] = Some((q2.t, cq));
        let (a, b) = (&self.blends[b1].blended, &self.blends[b2].blended);
        let points = [x.position, q1.position];
        let band = |blend: &EdgeBlend, t: f64, k: usize, limit: Option<f64>| {
            let dt = param_reach(&blend.contacts[0].curve, t, ext);
            let (mut lo, mut hi) = (t - dt, t + dt);
            match (k, limit) {
                (0, Some(l)) => lo = lo.max(l),
                (_, Some(l)) => hi = hi.min(l),
                (_, None) => {}
            }
            band_region(
                &blend.blended,
                [&blend.contacts[0].on_blend, &blend.contacts[1].on_blend],
                (lo, hi),
            )
        };
        let region = SearchRegion {
            uv_a: band(&self.blends[b1], t1, k1, limits[0]),
            uv_b: band(&self.blends[b2], t2, k2, limits[1]),
            space: Box3::from_points(points.iter().copied().chain([a.centre_at(t1), b.centre_at(t2)])).expanded(ext),
        };
        let partner = SewPartner::Sheet(BlendCell::Blend(e2));
        let branch = cut_between(a, &b.surface, &region, &points, LINEAR_RESOLUTION, |p| {
            inside_strip(a, p, t1) && inside_strip(b, p, t2)
        })
        .map_err(|why| BlendError::IntersectionFailed(BlendCell::Blend(e1), partner, why))?
        .ok_or(BlendError::IntersectionFailed(
            BlendCell::Blend(e1),
            partner,
            IntersectionError::NotConverged(near),
        ))?;
        let (from_x, mitre) = self.cut_curve(&branch, [cx, cq], |_| SheetCurveKind::Mitre);
        // The closing of each blend runs from its left corner to its right one: from X if the common face is left.
        let along = |s: usize| {
            if (s == 0) == from_x {
                Direction::Along
            } else {
                Direction::Against
            }
        };
        self.blends[b1].closings[k1] = vec![SheetUse {
            curve: mitre,
            direction: along(s1),
            pcurve: branch.pcurve_a.clone(),
        }];
        self.blends[b2].closings[k2] = vec![SheetUse {
            curve: mitre,
            direction: along(s2),
            pcurve: branch.pcurve_b.clone(),
        }];
        Ok(())
    }

    /// Three blends of the same convexity and radius that meet at `v`, a vertex of three edges, all blended: the
    /// sphere about the point where their spines meet touches the three faces; each blend ends at the cross section
    /// through that point, a great circle of the sphere, and the contact curves of neighbouring blends end in the
    /// point where the sphere touches their common face.
    fn corner(&mut self, v: VertexId, ends: [(usize, usize); 3]) -> Result<(), BlendError> {
        let bs = ends.map(|(b, _)| b);
        let first = &self.blends[bs[0]];
        if bs
            .iter()
            .any(|&b| self.blends[b].convex != first.convex || self.blends[b].radius != first.radius)
        {
            return Err(unsupported_vertex(v));
        }
        let edges = bs.map(|b| self.blends[b].edge);
        if self.sharp_others(v, &edges).is_none_or(|o| !o.is_empty()) {
            return Err(unsupported_vertex(v));
        }
        let ts = ends.map(|(b, k)| self.param(b, k));
        let spines: Vec<Curve> = bs
            .iter()
            .map(|&b| self.blends[b].blended.spine())
            .collect::<Option<Vec<Curve>>>()
            .ok_or_else(|| unsupported_vertex(v))?;
        let ext = (0..3).map(|i| self.reach(ends[i].0, ends[i].1)).fold(0.0, f64::max);
        let range = |i: usize| {
            let d = param_reach(&spines[i], ts[i], ext);
            (ts[i] - d, ts[i] + d)
        };
        let centre_near = self.blends[bs[0]].blended.centre_at(ts[0]);
        let m = nearest(
            &spines[0],
            range(0),
            &spines[1],
            range(1),
            LINEAR_RESOLUTION,
            centre_near,
        )
        .map_err(|why| {
            BlendError::IntersectionFailed(BlendCell::Corner(v), SewPartner::Sheet(BlendCell::Blend(edges[1])), why)
        })?
        .ok_or_else(|| unsupported_vertex(v))?;
        let (r0, r1) = range(2);
        let (t3, d3) = spines[2].project(m.position, r0, r1);
        if d3 > LINEAR_RESOLUTION {
            return Err(unsupported_vertex(v));
        }
        let at = [m.t, m.s, t3];
        let mut touch: BTreeMap<FaceId, usize> = BTreeMap::new();
        for i in 0..3 {
            for s in 0..2 {
                let face = self.blends[bs[i]].faces[s];
                let p = self.blends[bs[i]].contacts[s].curve.eval(at[i]);
                match touch.get(&face) {
                    Some(&c) => {
                        let gap = self.corners[c].position.dist(p);
                        if gap > LINEAR_RESOLUTION {
                            return Err(unsupported_vertex(v));
                        }
                        self.corners[c].tol = self.corners[c].tol.max(gap);
                    }
                    None => {
                        let c = self.add_corner(p, 0.0, CornerOn::Nothing);
                        touch.insert(face, c);
                    }
                }
            }
        }
        if touch.len() != 3 {
            return Err(unsupported_vertex(v));
        }
        let radius = self.blends[bs[0]].radius;
        let mean = touch
            .values()
            .map(|&c| (self.corners[c].position - m.position).normalized())
            .try_fold(Vec3::ZERO, |sum, d| d.map(|d| sum + d))
            .and_then(|sum| sum.normalized())
            .ok_or_else(|| unsupported_vertex(v))?;
        let frame = Frame::new(m.position, mean.any_perpendicular(), mean).ok_or_else(|| unsupported_vertex(v))?;
        let sphere = Surface::Sphere(Sphere::new(frame, radius));
        let mut arcs = Vec::new();
        for i in 0..3 {
            let (b, k) = ends[i];
            let blend = &self.blends[b];
            let curve = blend.blended.cross_curve(at[i]);
            let (vl, vr) = blend.blended.contact_places();
            let corners = [touch[&blend.faces[0]], touch[&blend.faces[1]]];
            let (on_sphere, deviation) = curve.pcurve_on(&sphere, vl, vr, false).map_err(|why| {
                BlendError::IntersectionFailed(
                    BlendCell::Corner(v),
                    SewPartner::Sheet(BlendCell::Blend(blend.edge)),
                    why,
                )
            })?;
            let tol = deviation.max(LINEAR_RESOLUTION);
            let pcurve = blend.blended.cross(at[i]);
            let arc = self.add_curve(SheetCurve {
                curve,
                t0: vl,
                t1: vr,
                start: Some(corners[0]),
                end: Some(corners[1]),
                tol,
                kind: SheetCurveKind::Cross,
            });
            for c in corners {
                self.corners[c].tol = self.corners[c].tol.max(tol);
            }
            for (s, &c) in corners.iter().enumerate() {
                self.blends[b].ends[k][s] = Some((at[i], c));
            }
            self.blends[b].closings[k] = vec![SheetUse {
                curve: arc,
                direction: Direction::Along,
                pcurve,
            }];
            arcs.push((arc, on_sphere));
        }
        self.corner_pieces.push(CornerPiece {
            vertex: v,
            sphere,
            convex: self.blends[bs[0]].convex,
            arcs,
        });
        Ok(())
    }

    /// The contact curves as curves of the sheet, their crossings with the loops of their supports checked, and the
    /// pieces with their loops.
    fn finish(mut self) -> Result<Sheet, BlendError> {
        let mut pieces = Vec::new();
        let mut uses_of_arc: BTreeMap<usize, SheetUse> = BTreeMap::new();
        let mut contact_curves: Vec<StripRim> = Vec::with_capacity(2 * self.blends.len());
        for b in 0..self.blends.len() {
            let mut rims = [ContactRim::default(); 2];
            let ring = self.world.edge(self.blends[b].edge).is_ring();
            for (s, rim) in rims.iter_mut().enumerate() {
                let blend = &self.blends[b];
                let (t0, t1, start, end) = if ring {
                    let e = self.world.edge(blend.edge);
                    (e.t0(), e.t1(), None, None)
                } else {
                    let (Some((t0, start)), Some((t1, end))) = (blend.ends[0][s], blend.ends[1][s]) else {
                        panic!("every end of an open chain is a joint, a cap, a mitre or a corner");
                    };
                    (t0, t1, Some(start), Some(end))
                };
                if t0 >= t1 || same_parameter(t0, t1) {
                    let v = vertex_at(self.world, blend.edge, 0).expect("an open edge has vertices");
                    return Err(unsupported_vertex(v));
                }
                *rim = self.contact_rim(b, s, (t0, t1), [start, end])?;
                if let SheetCurveKind::Contact(face, _) = self.curves[rim.curve].kind {
                    contact_curves.push(StripRim {
                        face,
                        blend: b,
                        curve: rim.curve,
                    });
                }
            }
            let blend = &self.blends[b];
            let contact_use = |s: usize, forward: bool| {
                let rim = rims[s];
                let PCurve::Line2(line) = &blend.contacts[s].on_blend else {
                    unreachable!("a contact curve on a folded blend is a line of constant place");
                };
                SheetUse {
                    curve: rim.curve,
                    direction: if (rim.map.0 > 0.0) == forward {
                        Direction::Along
                    } else {
                        Direction::Against
                    },
                    pcurve: PCurve::Line2(line.reparametrized(rim.map.0, rim.map.1)),
                }
            };
            let (left, right) = (contact_use(0, true), contact_use(1, false));
            let mut loops = if ring {
                vec![vec![left], vec![right]]
            } else {
                let mut uses = vec![left];
                uses.extend(blend.closings[1].iter().cloned());
                uses.push(right);
                uses.extend(reversed(&blend.closings[0]));
                vec![uses]
            };
            if !blend.convex {
                loops = loops.iter().map(|uses| reversed(uses)).collect();
            }
            for uses in &loops {
                for u in uses {
                    if matches!(self.curves[u.curve].kind, SheetCurveKind::Cross) {
                        uses_of_arc.insert(u.curve, u.clone());
                    }
                }
            }
            let loops = loops
                .iter()
                .map(|uses| align_uses(&blend.blended.surface, uses, &self.curves))
                .collect();
            pieces.push(SheetPiece {
                cell: BlendCell::Blend(blend.edge),
                surface: blend.blended.surface.clone(),
                facing: if blend.convex != blend.blended.normal_reversed {
                    Facing::Outward
                } else {
                    Facing::Inward
                },
                blend: BlendKind::Section(blend.section.clone()),
                loops,
            });
        }
        for corner in &self.corner_pieces {
            let mut uses: Vec<SheetUse> = corner
                .arcs
                .iter()
                .map(|(arc, on_sphere)| SheetUse {
                    curve: *arc,
                    direction: uses_of_arc[arc].direction.reversed(),
                    pcurve: on_sphere.clone(),
                })
                .collect();
            chain_uses(&mut uses, &self.curves);
            pieces.push(SheetPiece {
                cell: BlendCell::Corner(corner.vertex),
                surface: corner.sphere.clone(),
                facing: if corner.convex { Facing::Outward } else { Facing::Inward },
                blend: BlendKind::Corner,
                loops: vec![align_uses(&corner.sphere, &uses, &self.curves)],
            });
        }
        self.check_strips_apart(&contact_curves)?;
        let mut supports: Vec<FaceId> = self.blends.iter().flat_map(|b| b.faces).collect();
        supports.sort_unstable();
        supports.dedup();
        let mut consumed = self.consumed;
        consumed.sort_unstable();
        consumed.dedup();
        Ok(Sheet {
            pieces,
            blended: self.blends.iter().map(|b| b.edge).collect(),
            curves: self.curves,
            corners: self.corners,
            caps: self.caps,
            consumed,
            supports,
        })
    }

    /// The curve of the sheet for the contact curve `side` of the blend `b` over [t0, t1] between its `corners`, with
    /// the map from the parameter of that curve to the parameter of the contact curve:
    ///
    /// - **On an edge.** A contact curve that lies on an edge of its support over its whole range is that edge: the
    ///   radius equals the width of the face, which vanishes in the strip without a sliver of width zero. Its ends are
    ///   the vertices of the edge.
    /// - **Shared.** A contact curve that lies on the contact curve of another blend on the same support between the
    ///   same corners shares its curve: two rounds whose radii add up to the width of the face between them (a full
    ///   round); the face vanishes in their strips, and the blends meet tangentially along the curve.
    /// - Otherwise the contact curve itself, a new curve of the sheet.
    ///
    /// # Errors
    /// Those of [`Builder::check_crossings`]; [`BlendUnsupported::Overflow`] for a contact curve on an edge whose
    /// ends are not those of the edge.
    fn contact_rim(
        &mut self,
        b: usize,
        side: usize,
        (t0, t1): (f64, f64),
        corners: [Option<usize>; 2],
    ) -> Result<ContactRim, BlendError> {
        let face = self.blends[b].faces[side];
        let on_face = self.on_support(b, side, (t0 + t1) / 2.0);
        if let Some(edge) = self.check_crossings(b, side, &on_face, (t0, t1), corners)? {
            return self.on_edge(b, side, edge, (t0, t1), corners);
        }
        let contact = &self.blends[b].contacts[side].curve;
        let mut ends = corners;
        ends.sort_unstable();
        let shared = self.curves.iter().enumerate().find_map(|(i, c)| {
            let mut other = [c.start, c.end];
            other.sort_unstable();
            match c.kind {
                SheetCurveKind::Contact(f, _) if f == face && other == ends => contact
                    .parameter_map(t0, t1, &c.curve, c.t0, c.t1, c.tol + LINEAR_RESOLUTION)
                    .map(|map| ContactRim { curve: i, map }),
                _ => None,
            }
        });
        if let Some(rim) = shared {
            return Ok(rim);
        }
        let curve = self.add_curve(SheetCurve {
            curve: contact.clone(),
            t0,
            t1,
            start: corners[0],
            end: corners[1],
            tol: LINEAR_RESOLUTION,
            kind: SheetCurveKind::Contact(face, on_face),
        });
        Ok(ContactRim {
            curve,
            map: IDENTITY_MAP,
        })
    }

    /// The edge `edge` of the support as the curve of the contact curve `side` of the blend `b` over [t0, t1], which
    /// lies on it: once for all blends, with the corners at its vertices.
    ///
    /// # Errors
    /// [`BlendUnsupported::Overflow`] if the ends of the contact curve are not the vertices of the edge (it lies on
    /// the edge for a part only) or the parameters of both are not related affinely.
    fn on_edge(
        &mut self,
        b: usize,
        side: usize,
        edge: EdgeId,
        (t0, t1): (f64, f64),
        corners: [Option<usize>; 2],
    ) -> Result<ContactRim, BlendError> {
        let overflow = BlendError::Unsupported(BlendUnsupported::Overflow(self.blends[b].edge, edge));
        let e = self.world.edge(edge);
        let at = |v: Option<pm_topology::VertexRef<'_>>| match v {
            None => Ok(None),
            Some(v) => corners
                .iter()
                .flatten()
                .copied()
                .find(|&c| self.corners[c].on == CornerOn::Vertex(v.id()))
                .map(Some)
                .ok_or(overflow.clone()),
        };
        let (start, end) = (at(e.start())?, at(e.end())?);
        if [start, end].iter().flatten().count() != corners.iter().flatten().count() {
            return Err(overflow);
        }
        let map = self.blends[b].contacts[side]
            .curve
            .parameter_map(t0, t1, e.curve(), e.t0(), e.t1(), e.tolerance() + LINEAR_RESOLUTION)
            .ok_or(overflow)?;
        let known = self
            .curves
            .iter()
            .position(|c| matches!(c.kind, SheetCurveKind::OnEdge(x) if x == edge));
        let curve = match known {
            Some(i) => i,
            None => self.add_curve(SheetCurve {
                curve: e.curve().clone(),
                t0: e.t0(),
                t1: e.t1(),
                start,
                end,
                tol: e.tolerance().max(LINEAR_RESOLUTION),
                kind: SheetCurveKind::OnEdge(edge),
            }),
        };
        Ok(ContactRim { curve, map })
    }

    /// Checks that the strips of different blends stay apart: two contact curves on one support meet only at a corner
    /// they share (a joint, a mitre, a sphere), neither runs inside the strip of the other, and two corners on one
    /// edge of the body lie apart. Otherwise one strip holds the rim of the other, e.g. two rounds whose radii add up
    /// to more than the width of the face between them, which would consume the face.
    ///
    /// Inside the strip of a blend lies a point of its support whose cross section of the blend meets the blend
    /// within its range, and which lies nearer to the edge than the contact point of that cross section; tested at
    /// [`STRIP_SAMPLES`] points of the other contact curve.
    ///
    /// # Errors
    /// [`BlendUnsupported::Strip`] with the support, or with a face of the edge.
    ///
    /// # Cost
    /// Per support with k contact curves k² / 2 intersections of curves, in closed form for lines and circles, and
    /// k² evaluations at the samples; the corners on edges sorted once.
    fn check_strips_apart(&self, rims: &[StripRim]) -> Result<(), BlendError> {
        for (k, a) in rims.iter().enumerate() {
            let face = a.face;
            let strip = || BlendError::Unsupported(BlendUnsupported::Strip(face));
            for b in &rims[k + 1..] {
                if b.face != face || b.blend == a.blend || b.curve == a.curve {
                    continue;
                }
                if self.runs_inside(a, b) || self.runs_inside(b, a) {
                    return Err(strip());
                }
                let (i, j) = (a.curve, b.curve);
                let (a, b) = (&self.curves[i], &self.curves[j]);
                let tol = a.tol.max(b.tol);
                let x = a
                    .curve
                    .intersect_curve(&b.curve, a.t0, a.t1, b.t0, b.t1, tol)
                    .map_err(|_| strip())?;
                let shared = |p: &CurvePoint| {
                    [a.start, a.end].into_iter().flatten().any(|c| {
                        (b.start == Some(c) || b.end == Some(c))
                            && self.corners[c].position.dist(p.position) <= self.corners[c].tol + tol
                    })
                };
                if !x.overlaps.is_empty() || !x.points.iter().all(shared) {
                    return Err(strip());
                }
            }
        }
        let mut on_edges: Vec<(EdgeId, f64, usize)> = self
            .corners
            .iter()
            .enumerate()
            .filter_map(|(c, corner)| match corner.on {
                CornerOn::Edge(edge, t) => Some((edge, t, c)),
                CornerOn::Nothing | CornerOn::Vertex(_) => None,
            })
            .collect();
        on_edges.sort_by(|a, b| a.0.cmp(&b.0).then(a.1.total_cmp(&b.1)));
        for pair in on_edges.windows(2) {
            let [(edge, _, c), (other, _, d)] = pair else {
                continue;
            };
            let (p, q) = (&self.corners[*c], &self.corners[*d]);
            if edge == other && p.position.dist(q.position) <= p.tol + q.tol {
                return Err(BlendError::Unsupported(BlendUnsupported::Strip(self.faces(*edge)[0])));
            }
        }
        Ok(())
    }

    /// True if the contact curve `rim` runs inside the strip of the blend of `of` on the same support, at one of
    /// [`STRIP_SAMPLES`] points.
    fn runs_inside(&self, rim: &StripRim, of: &StripRim) -> bool {
        let blend = &self.blends[of.blend];
        let (c, r) = (&self.curves[of.curve], &self.curves[rim.curve]);
        let edge = self.world.edge(blend.edge).curve();
        let middle = (c.t0 + c.t1) / 2.0;
        (1..=STRIP_SAMPLES).any(|i| {
            let t = r.t0 + (r.t1 - r.t0) * i as f64 / (STRIP_SAMPLES + 1) as f64;
            let p = r.curve.eval(t);
            let u = blend
                .blended
                .section_through(p, middle)
                .expect("the blends of the closed form fold, with their cross sections in closed form");
            if !inside(c.t0, c.t1, u) {
                return false;
            }
            let e = edge.eval(u);
            p.dist(e) < c.curve.eval(u).dist(e) - c.tol - r.tol
        })
    }

    /// The curve of the contact curve `side` of the blend `b` on its support, moved by whole periods so that it lies
    /// next to the lane of the blended edge in that face at t.
    fn on_support(&self, b: usize, side: usize, t: f64) -> PCurve {
        let blend = &self.blends[b];
        let lane = self.world.lane(blend.lanes[side]);
        let surface = lane.face().surface();
        let p = blend.contacts[side].curve.eval(t);
        let near = lane.pcurve().eval(t);
        let anchor = surface.uv_of(p, near).unwrap_or(near);
        aligned(surface, &blend.contacts[side].on_support, t, t, false, anchor)
    }

    /// Checks that the contact curve `side` of the blend `b` meets the loops of the face only at its ends where
    /// they lie on the rim of the face, or lies on one edge of it over its whole range; returns that edge.
    ///
    /// # Errors
    /// [`BlendUnsupported::Overflow`] for a crossing elsewhere, with the edge it crosses; [`BlendUnsupported::Strip`]
    /// if the crossings cannot be decided.
    fn check_crossings(
        &self,
        b: usize,
        side: usize,
        pcurve: &PCurve,
        (t0, t1): (f64, f64),
        corners: [Option<usize>; 2],
    ) -> Result<Option<EdgeId>, BlendError> {
        let blend = &self.blends[b];
        let face = blend.faces[side];
        let curve = &blend.contacts[side].curve;
        let f = self.world.face(face);
        let crossings = f
            .crossings(curve, pcurve, t0, t1, LINEAR_RESOLUTION)
            .map_err(|_| BlendError::Unsupported(BlendUnsupported::Strip(face)))?;
        let whole = |a: f64, b: f64| same_parameter(a, t0) && same_parameter(b, t1);
        if let [crossing] = &crossings[..]
            && crossing.kind == Transition::Touching
            && whole(crossing.t0, crossing.t1)
            && let Some(lane) = crossing.lanes.iter().find(|l| whole(l.t0, l.t1))
        {
            return Ok(Some(f.lane_at(lane.lane).edge().id()));
        }
        let at_rim = |c: Option<usize>, t: f64, place: f64| {
            c.is_some_and(|c| {
                let corner = &self.corners[c];
                !matches!(corner.on, CornerOn::Nothing)
                    && curve.eval(place).dist(curve.eval(t)) <= corner.tol + LINEAR_RESOLUTION
            })
        };
        for crossing in crossings {
            let point = curve.eval(crossing.t0).dist(curve.eval(crossing.t1)) <= LINEAR_RESOLUTION;
            if point && (at_rim(corners[0], t0, crossing.t0) || at_rim(corners[1], t1, crossing.t1)) {
                continue;
            }
            let crossed = crossing
                .lanes
                .first()
                .map(|l| f.lane_at(l.lane).edge().id())
                .unwrap_or(blend.edge);
            return Err(BlendError::Unsupported(BlendUnsupported::Overflow(blend.edge, crossed)));
        }
        Ok(None)
    }
}

/// A contact curve of a blend as a curve of the sheet: the index of the curve and the map (a, b) from its parameter s
/// to the parameter t = a·s + b of the contact curve, for the curve of the contact on the blend.
#[derive(Clone, Copy, Debug)]
struct ContactRim {
    curve: usize,
    map: (f64, f64),
}

impl Default for ContactRim {
    fn default() -> ContactRim {
        ContactRim {
            curve: 0,
            map: IDENTITY_MAP,
        }
    }
}

/// The map of a parameter onto itself, t = 1·s + 0.
const IDENTITY_MAP: (f64, f64) = (1.0, 0.0);

/// True if t lies inside (t0, t1), beyond the parameter resolution from both ends.
pub(super) fn inside(t0: f64, t1: f64, t: f64) -> bool {
    t0 < t && t < t1 && !same_parameter(t, t0) && !same_parameter(t, t1)
}

/// The change of the parameter of `curve` at t that covers the length `length`, from the speed there; for a closed
/// curve at most half a period, so that a range about t does not wind.
pub(super) fn param_reach(curve: &Curve, t: f64, length: f64) -> f64 {
    let speed = curve.derivative(t).length();
    let d = if speed > 0.0 { length / speed } else { length };
    match curve.period() {
        Some(p) => d.min(p / 2.0),
        None => d,
    }
}

/// The point where `a` over `ta` and `b` over `tb` cross or touch within `tol`, nearest to `near`. A section where
/// they lie on each other is no such point: a contact curve along an edge of its support is an overflow.
///
/// # Errors
/// Those of the intersection of the curves.
fn nearest(
    a: &Curve,
    ta: (f64, f64),
    b: &Curve,
    tb: (f64, f64),
    tol: f64,
    near: Vec3,
) -> Result<Option<Meet>, IntersectionError> {
    Ok(meets(a, ta, b, tb, tol)?
        .into_iter()
        .min_by(|p, q| p.position.dist(near).total_cmp(&q.position.dist(near))))
}

/// Every point where `a` over `ta` and `b` over `tb` cross or touch within `tol`, see [`nearest`].
///
/// # Errors
/// Those of the intersection of the curves.
fn meets(a: &Curve, ta: (f64, f64), b: &Curve, tb: (f64, f64), tol: f64) -> Result<Vec<Meet>, IntersectionError> {
    let x = a.intersect_curve(b, ta.0, ta.1, tb.0, tb.1, tol)?;
    Ok(x.points
        .iter()
        .map(|p: &CurvePoint| Meet {
            t: p.t,
            s: p.s,
            position: p.position,
        })
        .collect())
}

/// How far the range of a blend reaches beyond the end of its chain at a mitre: halfway between the meeting `first`
/// of its contact curve with that of the other blend of the mitre, where the mitre begins, and the next meeting of the
/// same two curves beyond it among `others` (parameters on its contact curve), but not short of the end `end` of the
/// chain; `sign` is +1 beyond the end at t1, −1 beyond the end at t0. None if no meeting lies beyond `first`: then
/// nothing bounds the range there but the extension of B4.
///
/// Between the two meetings the contact curve runs outside the strip of the other blend, where its sheet lies beyond
/// the mitre; at the next meeting it would enter that strip again, and its sheet would cut that of the other blend
/// once more, in a cut that is no mitre (a blend along a curved edge that turns back on its extension: the arc of a
/// D-shaped boss whose lines meet it at a kink). The mitre, from `first` to the corner where the other contact curves
/// leave their supports at the vertex, lies inside the range.
pub(super) fn mitre_limit(end: f64, sign: f64, first: f64, others: impl IntoIterator<Item = f64>) -> Option<f64> {
    let next = others
        .into_iter()
        .filter(|&t| sign * (t - first) > 0.0 && !same_parameter(t, first))
        .min_by(|p, q| (sign * p).total_cmp(&(sign * q)))?;
    let halfway = (first + next) / 2.0;
    Some(if sign * (halfway - end) < 0.0 { end } else { halfway })
}

/// The range in the parameters of the surface of a blend over [t − dt, t + dt] along the edge and a whole turn about
/// the shoulder point.
fn blend_region(blended: &Blended, t: f64, dt: f64) -> Box2 {
    Box2::from_points([
        blended.on_surface(t - dt, -PI),
        blended.on_surface(t + dt, PI),
        blended.on_surface(t - dt, PI),
        blended.on_surface(t + dt, -PI),
    ])
}

/// The margin of the band of a blend in the region of its cut with another sheet, on each side as a fraction of the
/// width of the band in the place v across the blend (see [`band_region`]). One half: the meeting of two contact curves
/// on a common support, where the cut of the two sheets begins in a crossing of both surfaces, lies on the rim of both
/// bands, and with the margin the half branches of that crossing leave the region a quarter of the band away from it,
/// where they cut across, not through the crossing itself, where no point of exit can be found; while the opposite
/// side of the tube of a circular blend, half a turn from the middle of a band of a quarter turn, stays outside.
/// Depends on nothing else.
const BAND_MARGIN: f64 = 0.5;

/// The range in the parameters of the surface of `blended` that holds its band between the contact curves `on_blend`
/// (left and right, on the blend) over [u0, u1], with a margin of [`BAND_MARGIN`] times its width in the place v
/// across the blend on both sides: the region of a cut of the band with another sheet. The parts of a cut outside the
/// band go anyway, and beyond its contact curves two blends of the same radius on a common support touch again where
/// their spines cross (on the opposite side of the tubes of a mitre), points whose search would cost pairs of the
/// subdivision for nothing.
pub(super) fn band_region(blended: &Blended, on_blend: [&PCurve; 2], (u0, u1): (f64, f64)) -> Box2 {
    let rims = on_blend[0]
        .bounding_box(u0, u1)
        .union(&on_blend[1].bounding_box(u0, u1));
    let middle = (u0 + u1) / 2.0;
    let across = [
        rims.min,
        rims.max,
        Vec2::new(rims.min.x, rims.max.y),
        Vec2::new(rims.max.x, rims.min.y),
    ]
    .map(|s| blended.place_of(s, middle).y);
    let (v0, v1) = across.iter().fold((f64::INFINITY, f64::NEG_INFINITY), |(lo, hi), &v| {
        (lo.min(v), hi.max(v))
    });
    let margin = BAND_MARGIN * (v1 - v0);
    let (v0, v1) = (v0 - margin, v1 + margin);
    Box2::from_points([
        blended.on_surface(u0, v0),
        blended.on_surface(u0, v1),
        blended.on_surface(u1, v0),
        blended.on_surface(u1, v1),
    ])
}

/// True if the point `p` of the surface of the blend lies between its contact curves.
fn inside_strip(blended: &Blended, p: Vec3, near_u: f64) -> bool {
    let (vl, vr) = blended.contact_places();
    let v = blended.place(p, near_u).y;
    vl < v && v < vr
}

/// The branch of the intersection of the blend with `other` that runs between the two `points` and whose middle
/// satisfies `keep`.
///
/// # Errors
/// Those of the intersection of the surfaces; [`IntersectionError::NotConverged`] at the middle of the branch if its
/// deviation exceeds [`MAX_LOCAL_TOL`]: it cannot become an edge, whose tolerance is bounded so (e.g. the cut of a
/// spindle torus near its self-intersection, where the tracer does not reach its accuracy).
fn cut_between(
    blended: &Blended,
    other: &Surface,
    region: &SearchRegion,
    points: &[Vec3],
    tol: f64,
    keep: impl Fn(Vec3) -> bool,
) -> Result<Option<IntersectionBranch>, IntersectionError> {
    let hints = Hints {
        through: points.to_vec(),
        known: Vec::new(),
    };
    let x = blended.surface.intersect(other, region, &hints, tol)?;
    let found = x.branches.into_iter().find(|branch| {
        let BranchEnds::Open(i, j) = branch.ends else {
            return false;
        };
        let hints = (x.points[i].hint, x.points[j].hint);
        matches!(hints, (Some(0), Some(1)) | (Some(1), Some(0)))
            && keep(branch.curve.eval((branch.t0 + branch.t1) / 2.0))
    });
    match found {
        Some(branch) if branch.deviation > MAX_LOCAL_TOL => Err(IntersectionError::NotConverged(
            branch.curve.eval((branch.t0 + branch.t1) / 2.0),
        )),
        found => Ok(found),
    }
}

/// `pcurve` moved by whole periods of `surface` so that its point at the start of travel (t1 if `reversed`, else t0)
/// lies at `anchor` up to whole periods.
fn aligned(surface: &Surface, pcurve: &PCurve, t0: f64, t1: f64, reversed: bool, anchor: Vec2) -> PCurve {
    let piece = LoopPiece {
        pcurve: pcurve.clone(),
        t0,
        t1,
        reversed,
    };
    surface
        .align_loop(&[piece], Some(anchor))
        .pop()
        .expect("one piece aligned is one curve")
}

/// The uses in the opposite direction of travel: reversed in order and direction.
pub(super) fn reversed(uses: &[SheetUse]) -> Vec<SheetUse> {
    uses.iter()
        .rev()
        .map(|u| SheetUse {
            direction: u.direction.reversed(),
            ..u.clone()
        })
        .collect()
}

/// The corners where a use begins and ends in its direction of travel.
fn use_ends(u: &SheetUse, curves: &[SheetCurve]) -> (Option<usize>, Option<usize>) {
    let c = &curves[u.curve];
    match u.direction {
        Direction::Along => (c.start, c.end),
        Direction::Against => (c.end, c.start),
    }
}

/// Orders the uses of a loop so that each begins where the one before ends.
fn chain_uses(uses: &mut [SheetUse], curves: &[SheetCurve]) {
    for i in 1..uses.len() {
        let (_, end) = use_ends(&uses[i - 1], curves);
        if let Some(j) = (i..uses.len()).find(|&j| use_ends(&uses[j], curves).0 == end) {
            uses.swap(i, j);
        }
    }
}

/// The curves of the uses of a loop on `surface` moved by whole periods so that they form a chain, the first left as
/// it is.
pub(super) fn align_uses(surface: &Surface, uses: &[SheetUse], curves: &[SheetCurve]) -> Vec<SheetUse> {
    let pieces: Vec<LoopPiece> = uses
        .iter()
        .map(|u| LoopPiece {
            pcurve: u.pcurve.clone(),
            t0: curves[u.curve].t0,
            t1: curves[u.curve].t1,
            reversed: u.direction == Direction::Against,
        })
        .collect();
    let first = &pieces[0];
    let anchor = first.pcurve.eval(if first.reversed { first.t1 } else { first.t0 });
    surface
        .align_loop(&pieces, Some(anchor))
        .into_iter()
        .zip(uses)
        .map(|(pcurve, u)| SheetUse { pcurve, ..u.clone() })
        .collect()
}

#[cfg(test)]
mod tests {
    use super::mitre_limit;

    #[test]
    fn a_mitre_reaches_halfway_to_the_next_meeting_beyond_the_first() {
        // The chain ends at t = 10, the mitre begins at 11; the meetings at 7 and 11 lie behind or at the first.
        assert_eq!(mitre_limit(10.0, 1.0, 11.0, [7.0, 11.0, 15.0, 19.0]), Some(13.0));
        // The same beyond the end at t0, the order of the meetings reversed.
        assert_eq!(
            mitre_limit(-10.0, -1.0, -11.0, [-19.0, -15.0, -11.0, -7.0]),
            Some(-13.0)
        );
    }

    #[test]
    fn a_mitre_reaches_at_least_to_the_end_of_the_chain() {
        // The first meeting lies before the end of the chain, the next one just beyond it: halfway is short of it.
        assert_eq!(mitre_limit(10.0, 1.0, 8.0, [8.0, 11.0]), Some(10.0));
        assert_eq!(mitre_limit(-10.0, -1.0, -8.0, [-11.0, -8.0]), Some(-10.0));
    }

    #[test]
    fn a_mitre_without_a_second_meeting_is_not_bounded() {
        assert_eq!(mitre_limit(10.0, 1.0, 11.0, [11.0, 3.0]), None);
        assert_eq!(mitre_limit(10.0, 1.0, 11.0, []), None);
    }
}
