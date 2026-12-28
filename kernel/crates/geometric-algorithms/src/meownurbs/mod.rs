//! meowNURBS: the fairest NURBS surface through closed chains of curves, joining the surfaces beside them with the
//! continuity asked for per piece (G0 to G3).
//!
//! The chain is projected onto its best-fit plane: that plane's coordinates are the fill's parameters, and the
//! projected chain bounds its domain (a chain with four corners is mapped onto a rectangle instead, by length along
//! its sides; the two chains of a ring the plane does not hold onto the band between them, a cylinder closed round u,
//! see `band`). The fill is one tensor-product B-spline over the domain's bounding rectangle, trimmed by the chain
//! (over a band periodic round it and not trimmed). Its control points minimize the energy of the third derivatives
//! (the variation of curvature) with a share of the second's (the plate) over the domain, a trace of it outside, of
//! what the fill adds to the surface its sides span (over a plane, where the chain is no line of the grid, of the fill
//! itself), subject to rows at samples along each piece: G0 S(uv) = C(t); G1 the derivative across in the tangent plane
//! of the face beside; G2 its normal curvature; G3 the rate of it. The orders are met one after another, each order's
//! derivatives across laid from the fill of the order before (see `meow`). The grid is refined until the fill meets its
//! pieces within the tolerance.
//!
//! The solver knows no topology: its input is a [`MeowSource`], the curves of the pieces with the surface beside each
//! and its curve in the parameter plane of that surface; its output is the surface, which the caller trims.
//!
//! This module is a port of an earlier implementation, to be brought to the rules of this kernel.

#![cfg_attr(
    dylint_lib = "float_comparison",
    allow(
        float_comparison,
        reason = "ported solver, to be brought to the three-valued comparisons"
    )
)]
#![allow(
    clippy::neg_cmp_op_on_partial_ord,
    clippy::needless_range_loop,
    clippy::type_complexity,
    clippy::too_many_arguments,
    clippy::manual_is_multiple_of,
    reason = "ported solver as it was, to be brought to the style of this kernel"
)]

mod band;
mod bends;
mod border;
mod closed;
mod course;
mod domain;
mod dome;
mod light;
mod meow;
mod plate;
mod policy;
mod profiles;
mod spanned;
mod spline_ls;
mod support;

use std::cmp::Ordering;
use std::sync::Arc;

use pm_geometry::{
    CONTINUITY_CURVATURE_FLOOR, ChainPiece, Continuity, Curve, CurveEval, GRADED_RATIO, JointKind, KnotVector,
    NurbsError, NurbsSurface, PCurve, Place, Surface, SurfaceEval,
};
use pm_numerics::{
    Box2, LINEAR_RESOLUTION, Placement, Range, Vec2, Vec3, asin, compare_exact, equal_exact, exceeds_local_tolerance,
    larger_exact, same_parameter, smaller_exact, sqrt,
};

use band::Band;
use bends::Bends;
use closed::Closed;
use domain::{chain_order, fill_plane, four_sides, kinks_of, polys_of, ring_steepness, ring_width, table_at};
use dome::dome_walls;
use policy::Policy;
use spline_ls::Grid;
use support::{Loops2, V2, V3, v2};

/// Why meowNURBS builds no fill.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum MeowFailure {
    /// The boundary folds over every plane it could be filled over, or the two chains of a ring lie on each other.
    NoDomain,
    /// The system of the fill is singular.
    Singular,
    /// The fill cannot meet its boundary with the continuity asked for (it would fold, run far off its edges, run
    /// back between walls it is to be tangent to, or miss the tangency).
    ContinuityNotMet,
    /// The fill folds over itself (with position only asked for).
    Folds,
    /// The surface or the curves of the pieces on it could not be built.
    Surface,
    /// The fill is not a valid face.
    Invalid,
    /// The fill lies farther from its boundary than the largest tolerance an edge of the model may have.
    OffEdges,
}

/// The surface beside an edge of a fill's source: the one face the edge bounds there.
#[derive(Clone, Debug)]
pub struct MeowBeside {
    /// The face, by an index of the caller's: two pieces beside the same face have the same index.
    pub face: usize,
    /// Its surface.
    pub surface: Surface,
    /// Whether the face faces along the normal of its surface.
    pub outward: bool,
    /// The edge's curve in the parameter plane of the surface, over the edge's parameter.
    pub pcurve: PCurve,
    /// Whether the face's loop runs along the edge's curve (the face to its left, seen from its normal).
    pub along: bool,
    /// The tolerance of the edge: how far `pcurve` may lie from the line of the surface the face ends on.
    pub tol: f64,
}

impl MeowBeside {
    /// The place on the surface beside the edge at its parameter t whose derivatives up to `order` are those the face
    /// has on its own side of the edge ([`Surface::beside_curve`]): what a fill takes from the face it takes there.
    ///
    /// # Preconditions
    /// t lies in the range of the edge; `order` ≥ 1.
    ///
    /// # Cost
    /// That of [`Surface::beside_curve`].
    pub fn place(&self, t: f64, order: usize) -> Vec2 {
        self.surface
            .beside_curve(&self.pcurve, t, self.along == self.outward, self.tol, order)
    }

    /// The face's unit normal at the parameters uv (zero where the surface is singular).
    pub fn normal(&self, uv: Vec2) -> Vec3 {
        let d = self.surface.derivatives(uv.x, uv.y, 1);
        let n = d.at(1, 0).cross(d.at(0, 1)).normalize();
        if self.outward { n } else { -n }
    }
}

/// What an edge of a fill's source is: a piece the caller chose, or one added to close the boundary between two chosen
/// pieces. An added piece bounds the fill like any other, but it is none of the sides the caller asked for: it is as
/// short as the gap it closes.
#[derive(Clone, Debug)]
pub enum MeowEdgeKind {
    /// A chosen piece, with the face beside it where it has exactly one.
    Chosen {
        /// The face beside.
        beside: Option<MeowBeside>,
    },
    /// Added along the free rim of a body, from one chosen piece to the next.
    Rim {
        /// The face beside.
        beside: Option<MeowBeside>,
    },
    /// Added as the straight line between the ends of two chosen pieces; no face lies beside it.
    Line,
}

impl MeowEdgeKind {
    /// The face beside, where the edge has exactly one.
    pub fn beside(&self) -> Option<&MeowBeside> {
        match self {
            MeowEdgeKind::Chosen { beside } | MeowEdgeKind::Rim { beside } => beside.as_ref(),
            MeowEdgeKind::Line => None,
        }
    }

    /// Whether the edge was added to close the boundary.
    pub fn is_added(&self) -> bool {
        match self {
            MeowEdgeKind::Chosen { .. } => false,
            MeowEdgeKind::Rim { .. } | MeowEdgeKind::Line => true,
        }
    }
}

/// An edge of a fill's source: a range of a curve, and what it is.
///
/// Invariant: `t0` < `t1`. Established by the caller.
#[derive(Clone, Debug)]
pub struct MeowEdge {
    /// The curve.
    pub curve: Curve,
    /// Start of the range.
    pub t0: f64,
    /// End of the range.
    pub t1: f64,
    /// Whether it was chosen or closes the boundary, with the face beside.
    pub kind: MeowEdgeKind,
}

/// What a fill is made from: the edges its pieces name.
#[derive(Clone, Debug, Default)]
pub struct MeowSource {
    /// The edges.
    pub edges: Vec<MeowEdge>,
}

impl MeowSource {
    /// The curve of edge e.
    fn curve(&self, e: usize) -> &Curve {
        &self.edges[e].curve
    }

    /// The range of edge e as a piece of a chain, run the way of `fe`.
    fn chain_piece(&self, fe: &FillEdge) -> ChainPiece {
        let edge = &self.edges[fe.edge];
        ChainPiece::new(edge.curve.clone(), edge.t0, edge.t1, !fe.forward)
    }

    /// How the chain meets at the joint where `after` starts and `before` ends: the kernel's rule for pieces of a
    /// chain, within the tolerance of that joint.
    fn joint(&self, before: &FillEdge, after: &FillEdge) -> JointKind {
        self.chain_piece(before)
            .joint_with(&self.chain_piece(after), after.joint_tolerance)
    }

    /// The face beside edge e.
    fn beside(&self, e: usize) -> Option<&MeowBeside> {
        self.edges[e].kind.beside()
    }

    /// Whether the piece is held beyond position: asked for G1 or more, with a face beside.
    fn holds(&self, fe: &FillEdge) -> bool {
        fe.continuity > Continuity::G0 && self.beside(fe.edge).is_some()
    }

    /// The surface beside edge e.
    ///
    /// # Preconditions
    /// The edge has a face beside.
    fn surface_of(&self, e: usize) -> &Surface {
        &self.beside(e).expect("an edge asked for its face has one").surface
    }

    /// The caller's index of the face beside edge e.
    fn face_index(&self, e: usize) -> Option<usize> {
        self.beside(e).map(|b| b.face)
    }

    /// The tangent of the edge's curve at t.
    fn tangent(&self, e: usize, t: f64) -> Vec3 {
        self.curve(e).derivatives(t, 1).at(1)
    }

    /// The direction into the face beside edge e at t: square to the edge, in the face's tangent plane, toward the
    /// face (zero without a face).
    fn toward_face(&self, e: usize, t: f64) -> Vec3 {
        let Some(b) = self.beside(e) else { return Vec3::ZERO };
        let n = b.normal(b.place(t, 1));
        let tangent = self.tangent(e, t) * if b.along { 1.0 } else { -1.0 };
        n.cross(tangent).normalize()
    }

    /// The length of a piece.
    fn whole_length(&self, fe: &FillEdge) -> f64 {
        let (a, b) = range(self, fe);
        self.length(fe.edge, a, b)
    }

    /// The length of edge e between two of its parameters, in either order.
    fn length(&self, e: usize, a: f64, b: f64) -> f64 {
        let ed = &self.edges[e];
        ed.curve.length(a.min(b), a.max(b)).unwrap_or_else(|_| {
            let n = CHAIN_SAMPLES;
            (0..n)
                .map(|k| {
                    let (s, t) = (
                        a + (b - a) * k as f64 / n as f64,
                        a + (b - a) * (k + 1) as f64 / n as f64,
                    );
                    ed.curve.eval(s).dist3(ed.curve.eval(t))
                })
                .sum()
        })
    }
}

/// A piece of a fill's chain: an edge of the source, its direction, its continuity, whether the fill is joined
/// to the face beside there (its outward side then must agree with that face's across the edge: folding back over
/// the face is refused; a fill left apart may lie over it, tangent either way), and the tolerance of the joint it
/// starts at.
///
/// Invariant: `joint_tolerance` > 0. Established by the caller.
#[derive(Clone, Copy, Debug)]
pub struct FillEdge {
    /// The edge, an index into [`MeowSource::edges`].
    pub edge: usize,
    /// Whether the chain runs along the edge's curve.
    pub forward: bool,
    /// The continuity asked for with the face beside.
    pub continuity: Continuity,
    /// Whether the fill is joined to the face beside.
    pub joins: bool,
    /// The tolerance of the joint where the piece starts, in the chain's direction: that of the vertex there. It
    /// decides whether the chain runs on smoothly there or has a corner.
    pub joint_tolerance: f64,
}

/// A guide of a fill: a range of a curve.
#[derive(Clone, Debug)]
pub struct GuideCurve {
    /// The curve.
    pub curve: Curve,
    /// Start of the range.
    pub t0: f64,
    /// End of the range.
    pub t1: f64,
}

/// A fill's guides and how strongly they draw it: 0 (not at all) to 1 (all the way, capped a little short of it).
#[derive(Clone, Copy, Debug)]
pub struct Guides<'a> {
    /// The curves.
    pub curves: &'a [GuideCurve],
    /// The strength.
    pub strength: f64,
}

impl Guides<'_> {
    /// No guides.
    pub const NONE: Guides<'static> = Guides {
        curves: &[],
        strength: 0.0,
    };

    /// Whether there is anything to be drawn toward.
    pub fn any(&self) -> bool {
        !self.curves.is_empty() && self.strength > 0.0
    }
}

/// A solved fill: its surface, how far it lies from its pieces at most, and the tolerance it was solved to.
#[derive(Clone, Debug)]
pub struct MeowFill {
    /// The surface, to be trimmed by the chains.
    pub surface: NurbsSurface,
    /// The largest distance of a piece from the surface.
    pub deviation: f64,
    /// The tolerance the fill meets its pieces within, where it can.
    pub tolerance: f64,
    /// Whether the fill's outward side is that of the surface's normal S_u × S_v: its chains run with the fill on
    /// their left about that normal.
    pub outward: bool,
}

/// The fill bounded by one or two closed chains (two: the ring between them), each running with the fill on its left
/// about the fill's outward side, drawn toward `guides`.
///
/// # Errors
/// [`MeowFailure`] where no fill is built.
///
/// # Cost
/// Per grid the refinement tries, one banded factorization per order of continuity and per round of the guides, of
/// up to about 6000 unknowns in a band of up to about 600. A position-only fill still outside the
/// maximum local tolerance may repeat the refinement once with twice the position corrections.
/// A reflex corner on a single projected boundary can add a scalar height fit before the spatial fit.
/// Its projected coordinates are fixed, so one factorization handles all orders together.
/// Of a chain with four corners and no guides a net of a few control points takes the place of the fill where it is as
/// good ([`Setup::light_net`]): at most 31 of them, with at most 147 unknowns each.
pub fn meow_fill(src: &MeowSource, loops: &[Vec<FillEdge>], guides: &Guides) -> Result<MeowFill, MeowFailure> {
    assert!(
        !loops.is_empty() && loops.iter().all(|l| !l.is_empty()),
        "a fill is bounded by chains of at least one piece each"
    );
    let s = Setup::new(src, loops)?;
    let fill = refined_fill(&s, guides)?;
    if guides.any() {
        return Ok(fill);
    }
    Ok(s.light_net(&fill).unwrap_or(fill))
}

/// The fill of `s` on a grid that is refined until it meets its pieces.
///
/// # Errors
/// [`MeowFailure`] where no fill is built.
fn refined_fill(s: &Setup, guides: &Guides) -> Result<MeowFill, MeowFailure> {
    if s.turns_outward()
        && let Ok(fill) = refine(s, guides, POSITION_ROUNDS, true)
        && !exceeds_local_tolerance(fill.deviation)
    {
        return Ok(fill);
    }
    let fill = refine(s, guides, POSITION_ROUNDS, false)?;
    if s.top == Continuity::G0 && exceeds_local_tolerance(fill.deviation) {
        // Position residuals determine which spans to halve. Correct them further before marking
        // on every grid, including the first one, and keep only a fit inside the model limit.
        if let Ok(corrected) = refine(s, guides, POSITION_ROUNDS + POSITION_ROUNDS, false)
            && !exceeds_local_tolerance(corrected.deviation)
        {
            return Ok(corrected);
        }
    }
    Ok(fill)
}

/// What a fill is faired by.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Hash)]
pub enum Fairing {
    /// meowNURBS: the variation of curvature with a share of the plate, the continuity laid order by order
    /// ([`meow_fill`]); the default of a new fill.
    #[default]
    MeowNurbs,
    /// The thin plate, the default fairing of the earlier application's fill: of one chain the fill of least bending
    /// through it, of a ring the band of profiles from rim to rim ([`thin_plate_fill`]).
    ThinPlate,
}

/// The fill by the thin plate bounded by one or two closed chains, each running with the fill on its left about the
/// fill's outward side: of two chains (a ring) the band of profiles from rim to rim (see `profiles`), of one chain the
/// fill of least bending (see `plate`). It takes no guides.
///
/// # Preconditions
/// One or two chains of at least one piece each.
///
/// # Errors
/// [`MeowFailure`] where no fill is built.
///
/// # Cost
/// Of a ring the fit of its profiles round the ring; of one chain as [`meow_fill`], one factorization per round of
/// its rows on each grid it refines through.
pub fn thin_plate_fill(src: &MeowSource, loops: &[Vec<FillEdge>]) -> Result<MeowFill, MeowFailure> {
    assert!(
        matches!(loops.len(), 1 | 2) && loops.iter().all(|l| !l.is_empty()),
        "a fill is bounded by one or two chains of at least one piece each"
    );
    let (chain, _, _) = chain_order(loops);
    match loops {
        [a, _] => profiles::profile_band(src, &chain, a.len()),
        _ => plate::plate_fill(src, loops),
    }
}

/// Spans along the domain's longer side at first. [`SPANS_MAX`] is the number of spans each way of the largest square
/// grid: no grid takes more work to solve than that one ([`Grid::solve_work`]), and a first grid has at most twice
/// as many along the longer side.
const SPANS_START: usize = 16;
const SPANS_MAX: usize = 72;

/// A band's ordinary refinement floor divides its width by this count. Each chain is a line of the band's grid, so
/// a tight round of a chain asks for short spans round the ring where its curvature jumps; the energy is of the
/// parameters, and a few spans much shorter than the band's width outweigh the rest of the band, which then runs off
/// along the round's line. At a kink the tangent jumps and the two sides can take one more bisection.
const BAND_SPANS_FINEST: f64 = 400.0;

/// A boundary sample.
struct Sample {
    /// Domain point, the edge's point, the domain direction into the fill.
    uv: Vec2,
    p: Vec3,
    d: Vec2,
    g: Continuity,
    /// The face beside: the edge, the point's parameters there, its normal.
    nb: Option<(usize, Vec2, Vec3)>,
    /// +1 where the fill, joined to the face beside, uses the edge opposite to it (their outward sides then agree),
    /// −1 where the same way; 0 for a fill left apart (tangent either way).
    sigma: f64,
    piece: usize,
}

/// The plane coordinates: origin, axes (e1 × e2: the fill's outward side).
#[derive(Clone, Copy)]
struct Domain {
    o: Vec3,
    e1: Vec3,
    e2: Vec3,
}

impl Domain {
    fn at(&self, p: Vec3) -> Vec2 {
        let q = p - self.o;
        v2(q.dot(self.e1), q.dot(self.e2))
    }

    /// The unit direction over the plane of the direction t in space (zero where t stands square to the plane).
    fn direction(&self, t: Vec3) -> Vec2 {
        let q = self.at(self.o + t) - self.at(self.o);
        q * (1.0 / q.length().max(1e-300))
    }
}

/// A four-sided chain mapped onto the rectangle [0, w] × [0, h] by length along each side (side 0 along +u at v = 0,
/// then counter-clockwise).
struct Sides {
    w: f64,
    h: f64,
    /// Per piece: its side, where it starts and ends along the side (0..1), and its parameter against its share of
    /// its length (t, 0..1).
    side: Vec<usize>,
    along: Vec<(f64, f64)>,
    table: Vec<Vec<(f64, f64)>>,
}

impl Sides {
    fn uv(&self, pi: usize, t: f64) -> Vec2 {
        let x = table_at(&self.table[pi], t);
        let (s0, s1) = self.along[pi];
        let f = s0 + (s1 - s0) * x;
        let (w, h) = (self.w, self.h);
        match self.side[pi] {
            0 => v2(w * f, 0.0),
            1 => v2(w, h * f),
            2 => v2(w * (1.0 - f), h),
            _ => v2(0.0, h * (1.0 - f)),
        }
    }
}

/// The axis of the domain (0: u, 1: v) along which a curve with the direction `tangent` over the domain mainly runs:
/// the axis whose knot intervals its points are told apart by.
fn axis_of(tangent: Vec2) -> usize {
    usize::from(tangent.x.abs() <= tangent.y.abs())
}

/// The coordinate of a point of the domain by the axis (0: u, 1: v).
fn coordinate(q: Vec2, axis: usize) -> f64 {
    if axis == 0 { q.x } else { q.y }
}

/// The knot intervals of a fill's grid as its refinement divides them: those of the first grid, halved where the fill
/// misses and where one is much wider than the one beside it, so that the control points lie evenly towards a narrow
/// one ([`Place::graded`]).
///
/// Beside a joint line they are as narrow as the jump of the curvature there asks for from the start
/// ([`JointLine::widest`]), and beside the short sides of a strip as narrow as its width asks for ([`Setup::ends`]).
///
/// Invariant: per axis `places` starts with one span per interval of the first grid and is graded, and `ends` are the
/// parameters of its places. Established by [`Spans::new`], kept by [`Spans::halve`].
struct Spans {
    /// Per axis the span of the first grid.
    base: [f64; 2],
    /// Per axis the knots of the first grid over its range, each once.
    breaks: [Vec<f64>; 2],
    /// Per axis the ends of the intervals, as places between those knots.
    places: [Vec<Place>; 2],
    /// Per axis the parameters of the places.
    ends: [Vec<f64>; 2],
    /// Whether the first axis is closed.
    closed: bool,
    /// Where the rim has a bend that is taken out of it ([`Bends::joints`]).
    bent: Vec<BentAt>,
}

/// A bend of the rim that is taken out of it, for the grid.
#[derive(Clone, Copy)]
struct BentAt {
    /// Its point of the domain.
    at: Vec2,
    /// The width over which the bend raises the rim by no more than the tolerance: an interval up to that width need
    /// not follow it.
    slight: f64,
}

/// A knot line through a joint of the chain, where the curvature of the boundary jumps.
#[derive(Clone, Copy, Debug)]
struct JointLine {
    /// Its place on the axis it is a knot of.
    at: f64,
    /// The jump of the second derivative of the boundary by the coordinate of that axis.
    jump: f64,
}

/// How far a quintic spline whose curvature is continuous stays from a curve whose second derivative jumps by 1 at a
/// knot, between two intervals of length 1 on either side of it and longer ones beyond: by least squares, rounded up.
/// Between intervals of the length h it is h² times that; a spline of a higher degree comes closer.
const JOINT_MISS: f64 = 0.0052;

/// How many widths of a strip long the interval beside its short side is at most. Longer ones spread what the long
/// sides give way there over a length that grows with that of the strip. With one width the fill has to give way within
/// less than its width and swings beside the end.
const END_WIDTHS: f64 = 2.0;

/// For the start and the end of an axis the widest interval there, where there is one ([`Setup::ends`]).
type Ends = [Option<f64>; 2];

impl JointLine {
    /// The widest interval beside the line for which the fill can meet the boundary within `tol`: it stays off by the
    /// jump times the square of the width, times [`JOINT_MISS`]. The miss fades over the intervals beyond, so none of
    /// these has to be narrow for it.
    fn widest(&self, tol: f64) -> f64 {
        sqrt(tol / (JOINT_MISS * self.jump))
    }
}

impl Spans {
    /// The intervals of the grid `first`, those beside each of its joint `lines` (per axis) narrow enough to meet the
    /// boundary there within `tol`, those at the start and at the end of an axis no wider than `ends` says, where it
    /// does, and graded. `base`: per axis the span of the grid.
    ///
    /// # Preconditions
    /// Every line is a knot of the grid inside its range.
    fn new(base: [f64; 2], first: &Grid, lines: &[Vec<JointLine>; 2], ends: [Ends; 2], tol: f64) -> Spans {
        let breaks = [0, 1].map(|axis| {
            let mut knots = first.range_knots(axis).to_vec();
            knots.dedup_by(|a, b| equal_exact(a, b, "the equal knots of one line"));
            knots
        });
        let places = [0, 1].map(|axis| (0..breaks[axis].len()).map(Place::start).collect());
        let mut spans = Spans {
            base,
            breaks,
            places,
            ends: [Vec::new(), Vec::new()],
            closed: first.period.is_some(),
            bent: Vec::new(),
        };
        spans.grade();
        for (axis, lines) in lines.iter().enumerate() {
            for line in lines {
                spans.narrow(axis, line.widest(tol), |spans| {
                    let after = spans.holding(axis, line.at);
                    assert!(after > 0, "a joint line inside the range");
                    [after - 1, after]
                });
            }
        }
        for (axis, [start, end]) in ends.into_iter().enumerate() {
            if let Some(widest) = start {
                spans.narrow(axis, widest, |_| [0; 2]);
            }
            if let Some(widest) = end {
                spans.narrow(axis, widest, |spans| [spans.ends[axis].len() - 2; 2]);
            }
        }
        spans
    }

    /// These intervals, with the bends of the rim that they may be too wide for ([`Spans::uneven`]).
    fn with_bends(mut self, bent: Vec<BentAt>) -> Spans {
        self.bent = bent;
        self
    }

    /// The intervals of the axis that x touches, by their indices: the same twice inside one, the two beside a knot.
    fn touching(&self, axis: usize, x: f64) -> [usize; 2] {
        let index = self.holding(axis, x);
        let at_start = index > 0 && same_parameter(self.ends[axis][index], x);
        [if at_start { index - 1 } else { index }, index]
    }

    /// The width of the narrower one of the intervals of the axis that the point q touches.
    fn narrowest(&self, axis: usize, q: Vec2) -> f64 {
        let widths = self.touching(axis, coordinate(q, axis)).map(|index| {
            let (a, b) = self.interval(axis, index);
            b - a
        });
        smaller_exact(widths[0], widths[1], "the narrower one of two intervals")
    }

    /// The widest interval of the axis admitted at a bend of the rim: [`BEND_ASPECT`] times the other axis's there, or
    /// one that need not follow the bend.
    fn widest_at(&self, bend: &BentAt, axis: usize) -> f64 {
        let beside = BEND_ASPECT * self.narrowest(1 - axis, bend.at);
        larger_exact(beside, bend.slight, "two widths that each admit the interval")
    }

    /// How many times too wide an interval at a bend of the rim is that is the most so ([`Spans::widest_at`]); 0 where
    /// none is.
    fn uneven(&self) -> f64 {
        let excess = |bend: &BentAt| {
            [0, 1].map(|axis| {
                let widths = self.touching(axis, coordinate(bend.at, axis)).map(|index| {
                    let (a, b) = self.interval(axis, index);
                    b - a
                });
                larger_exact(widths[0], widths[1], "the wider one of two intervals") / self.widest_at(bend, axis)
            })
        };
        self.bent
            .iter()
            .flat_map(excess)
            .filter(|&by| compare_exact(by, 1.0, "a width against the widest one admitted").is_gt())
            .fold(0.0, |a, b| larger_exact(a, b, "the worst of the widths"))
    }

    /// Halve intervals until none at a bend of the rim is too wide ([`Spans::uneven`]).
    fn even(&mut self) {
        // (an interval halved is no narrower than the one of the other axis it is halved for, so that the rounds end)
        while self.uneven() > 0.0 {
            for bend in self.bent.clone() {
                for axis in 0..2 {
                    self.narrow(axis, self.widest_at(&bend, axis), |spans| {
                        spans.touching(axis, coordinate(bend.at, axis))
                    });
                }
            }
        }
    }

    /// Halve the intervals whose indices `which` gives until none of them is wider than `widest`, and grade the rest
    /// towards them. `which` is asked again after every halving.
    fn narrow(&mut self, axis: usize, widest: f64, which: impl Fn(&Spans) -> [usize; 2]) {
        loop {
            let (indices, ends) = (which(self), &self.ends[axis]);
            let wide = |index: usize| {
                let reason =
                    "an interval against the widest one admitted there; both sides of the bound are admissible";
                indices.contains(&index)
                    && compare_exact(ends[index + 1] - ends[index], widest, reason) == Ordering::Greater
            };
            if !indices.into_iter().any(wide) {
                return;
            }
            self.places[axis] = Place::halved(&self.places[axis], wide);
            self.grade();
        }
    }

    /// Establish that no interval is much wider than the one beside it.
    fn grade(&mut self) {
        for axis in 0..2 {
            let breaks = &self.breaks[axis];
            self.places[axis] = Place::graded(&self.places[axis], breaks, self.closed && axis == 0);
            self.ends[axis] = self.places[axis].iter().map(|place| place.t(breaks)).collect();
        }
    }

    /// The interval of the axis that holds x, by its index: the last one for x at the end of the range, x of a closed
    /// axis taken in its period.
    fn holding(&self, axis: usize, x: f64) -> usize {
        let ends = &self.ends[axis];
        let last = ends.len() - 1;
        let x = if self.closed && axis == 0 {
            ends[0] + (x - ends[0]).rem_euclid(ends[last] - ends[0])
        } else {
            x
        };
        ends.partition_point(|&end| end <= x).clamp(1, last) - 1
    }

    /// The interval of an index.
    fn interval(&self, axis: usize, index: usize) -> (f64, f64) {
        (self.ends[axis][index], self.ends[axis][index + 1])
    }

    /// The share of an interval of the first grid that the one that holds x takes: halved by every halving.
    fn share(&self, axis: usize, x: f64) -> f64 {
        let (index, places) = (self.holding(axis, x), &self.places[axis]);
        places[index].share(places[index + 1])
    }

    /// The span at the point q of the domain for what runs along the axis.
    fn at(&self, q: Vec2, axis: usize) -> f64 {
        self.base[axis] * self.share(axis, if axis == 0 { q.x } else { q.y })
    }

    /// The span of the first grid along the axis with the shorter ones.
    fn shorter_base(&self) -> f64 {
        self.base[0].min(self.base[1])
    }

    /// Halve the intervals that hold one of the points of the domain where the fill `missed`, each along its axis,
    /// where one may be (`may`, asked with the axis and the interval) and the miss is its own, and grade the rest
    /// towards them. Whether any was halved.
    ///
    /// The miss of an interval is not its own where it is no more than what a worse one spreads there
    /// ([`MISS_SPREADS`]): it waits until that one is halved. The worst of those that may be halved never waits, so
    /// every call halves one as long as one of them misses.
    fn halve(&mut self, missed: &[Miss], may: impl Fn(usize, (f64, f64)) -> bool) -> bool {
        let mut worst = [0, 1].map(|axis| vec![0.0; self.places[axis].len() - 1]);
        for miss in missed {
            let index = self.holding(miss.axis, if miss.axis == 0 { miss.at.x } else { miss.at.y });
            if may(miss.axis, self.interval(miss.axis, index)) {
                let worst = &mut worst[miss.axis][index];
                *worst = larger_exact(*worst, miss.by, "the worst of the measured misses of one interval");
            }
        }
        let marked = [0, 1].map(|axis| own_misses(&worst[axis], self.closed && axis == 0));
        if !marked.iter().any(|axis| axis.contains(&true)) {
            return false;
        }
        for (places, marked) in self.places.iter_mut().zip(&marked) {
            *places = Place::halved(places, |index| marked[index]);
        }
        self.grade();
        true
    }

    /// The grid `first` with the knots of the halvings.
    fn grid(&self, first: Grid) -> Grid {
        let new = [0, 1].map(|axis| -> Vec<f64> {
            let halved = self.places[axis].iter().zip(&self.ends[axis]);
            halved
                .filter(|(place, _)| !place.is_break())
                .map(|(_, &end)| end)
                .collect()
        });
        first.with_knots(&new[0], &new[1])
    }
}

/// How many times as wide an interval of the one axis is at most as one of the other where the rim has a bend that is
/// taken out of it. A bend fades into the fill over the same length across the rim as along it; where the grid follows
/// it along the rim only, it fades across from one wide interval to the next, swinging to the other side in each. Two is
/// the least ratio that halving can establish: half of an interval more than twice as wide as another one is still no
/// narrower than that.
const BEND_ASPECT: f64 = 2.0;

/// The most of an interval's miss that reaches the one beside it. In a quintic spline through given values over even
/// intervals a disturbance fades to 0.43 of itself from one interval to the next. In a fill it fades less, as its
/// energy takes part: beside a bend that its grid does not follow to between 0.67 and 0.8 per interval, over even
/// intervals too. With a share below what reaches the next interval, every interval beside the bend counts as missing
/// by itself, and the knots go there instead of to the bend.
const MISS_SPREADS: f64 = 0.8;

/// A point of the domain where the fill misses what it is held to.
struct Miss {
    at: Vec2,
    /// The axis its edge mainly runs along ([`axis_of`]).
    axis: usize,
    /// The miss as a multiple of what is accepted, above 1.
    by: f64,
}

/// Which of the intervals in a row miss by themselves, given the worst miss of each (0 where it meets what it is held
/// to): those whose miss is more than what any other one spreads to it, [`MISS_SPREADS`] of its miss per interval
/// between them. `closed`: the last one lies beside the first.
fn own_misses(worst: &[f64], closed: bool) -> Vec<bool> {
    let n = worst.len();
    let mut spread = vec![0.0; n];
    let reason = "one miss against what another one spreads; a tie is spread";
    let rounds = if closed { 2 * n } else { n };
    for backward in [false, true] {
        let mut reaches = 0.0;
        for step in 0..rounds {
            let i = if backward { n - 1 - step % n } else { step % n };
            spread[i] = larger_exact(spread[i], reaches, reason);
            reaches = MISS_SPREADS * larger_exact(reaches, worst[i], reason);
        }
    }
    (0..n)
        .map(|i| compare_exact(worst[i], spread[i], reason) == Ordering::Greater)
        .collect()
}

/// Values below this are no length, no determinant: far below every quantity of the model space.
const TINY: f64 = 1e-12;

/// v's part in the plane of normal n (unit).
fn tan(v: Vec3, n: Vec3) -> Vec3 {
    v - n * v.dot(n)
}

/// A face's height above its tangent plane at a point, along a curve on it with velocity w (tangent) and tangential
/// acceleration a: its second and third derivatives (normal n).
fn height_jet(s: &Surface, uv: Vec2, w: Vec3, a: Vec3, n: Vec3) -> (f64, f64) {
    let d = s.derivatives(uv.x, uv.y, 3);
    let (du, dv) = (d.at(1, 0), d.at(0, 1));
    let (duu, duv, dvv) = (d.at(2, 0), d.at(1, 1), d.at(0, 2));
    // (u', v') from w = Su u' + Sv v'
    let (g11, g12, g22) = (du.dot(du), du.dot(dv), dv.dot(dv));
    let det = g11 * g22 - g12 * g12;
    if !(det.abs() > Policy::DEFAULT.metric_min) {
        return (0.0, 0.0);
    }
    let solve = |r: Vec3| -> (f64, f64) {
        let (b1, b2) = (du.dot(r), dv.dot(r));
        ((g22 * b1 - g12 * b2) / det, (g11 * b2 - g12 * b1) / det)
    };
    let (u1, v1) = solve(w);
    let q = duu * (u1 * u1) + duv * (2.0 * u1 * v1) + dvv * (v1 * v1);
    let z2 = q.dot(n);
    // (u'', v'') from the tangential acceleration
    let (u2, v2) = solve(tan(a, n) - tan(q, n));
    let third = d.at(3, 0) * (u1 * u1 * u1)
        + d.at(2, 1) * (3.0 * u1 * u1 * v1)
        + d.at(1, 2) * (3.0 * u1 * v1 * v1)
        + d.at(0, 3) * (v1 * v1 * v1);
    let mixed = duu * (3.0 * u1 * u2) + duv * (3.0 * (u1 * v2 + u2 * v1)) + dvv * (3.0 * v1 * v2);
    (z2, (third + mixed).dot(n))
}

/// Position corrections per block. Ten corrections settle ordinary positions before refinement.
/// The meowNURBS pass can spend a second block where the first still exceeds the model limit.
const POSITION_ROUNDS: usize = 10;

/// The share of its tolerance ([`tol_of`]) to which the multipliers meet a fill's positions: far enough below it that
/// the fill's deviation from its edges between the samples stays within the tolerance.
const POSITION_GOAL: f64 = 0.05;

/// The tolerance a fill of this size meets its edges within.
fn tol_of(size: f64) -> f64 {
    (size * Policy::DEFAULT.fit_rel).max(LINEAR_RESOLUTION)
}

/// What a fill's parameters are: the coordinates of the plane its chains are projected onto, the rectangle whose sides
/// are a four-sided chain's sides, or the band of a ring the plane does not hold.
enum Over {
    Plane,
    Rectangle(Sides),
    Band(Band),
}

/// A fill's setup: its chains' pieces in a row (each with its neighbours in its chain), points along them
/// (`CHAIN_SAMPLES` per piece), its size and tolerance; the domain (a plane, the rectangle of a four-sided chain, or
/// the band of a ring), the chains over it, the grid's rectangle; the corners, the kinks, the pieces' starts; the
/// degree.
///
/// Invariant: over a plane, a ring lies on the plane more than it stands on it and, held beyond position, is wide
/// enough for a grid over it ([`Setup::holds_ring`]). Established by [`Setup::new`].
struct Setup<'a> {
    src: &'a MeowSource,
    loops: &'a [Vec<FillEdge>],
    chain: Vec<FillEdge>,
    next: Vec<usize>,
    closed: Closed,
    bends: Bends,
    pts: Vec<Vec3>,
    size: f64,
    tol: f64,
    dm: Domain,
    over: Over,
    poly: Loops2,
    lo: Vec2,
    hi: Vec2,
    top: Continuity,
    p: usize,
    kinks: Vec<Vec2>,
}

impl<'a> Setup<'a> {
    fn new(src: &'a MeowSource, loops: &'a [Vec<FillEdge>]) -> Result<Setup<'a>, MeowFailure> {
        let (chain, prev, next) = chain_order(loops);
        // dense boundary points: the plane, the size
        let pts: Vec<Vec3> = chain
            .iter()
            .flat_map(|fe| {
                let (a, b) = range(src, fe);
                let c = src.curve(fe.edge);
                (0..CHAIN_SAMPLES).map(move |k| c.eval(a + (b - a) * k as f64 / CHAIN_SAMPLES as f64))
            })
            .collect();
        let size = diagonal(&pts).max(LINEAR_RESOLUTION);
        let tol = tol_of(size);
        let top = top_of(&chain);
        let sides = four_sides(src, &chain, &prev, loops.len());
        let (domain, _) = fill_plane(src, loops, &chain, &prev, &next, &pts, sides.is_some());
        // (over a rectangle or a band: the plane only for the origin)
        let centre = pts.iter().fold(Vec3::ZERO, |s, &p| s + p) * (1.0 / pts.len() as f64);
        let free = Domain {
            o: centre,
            e1: Vec3::X,
            e2: Vec3::Y,
        };
        let (over, dm) = match (sides, domain) {
            (Some(sd), d) => (Over::Rectangle(sd), d.unwrap_or(free)),
            (None, Some(d)) => (Over::Plane, d),
            (None, None) if loops.len() == 2 => (Over::Band(Band::new(src, &chain, loops[0].len())?), free),
            (None, None) => return Err(MeowFailure::NoDomain),
        };
        // the degree: the third derivatives' energy, so degree 5; over a plane the edges run oblique to the grid,
        // and the curvature and its rate need a degree more each to be carried along them
        let p = match (&over, top) {
            (Over::Plane, Continuity::G2) => 6,
            (Over::Plane, Continuity::G3) => 7,
            _ => 5,
        };
        let poly: Loops2 = match &over {
            Over::Rectangle(sd) => Loops2::new(vec![vec![v2(0.0, 0.0), v2(sd.w, 0.0), v2(sd.w, sd.h), v2(0.0, sd.h)]]),
            Over::Band(band) => Loops2::band(band.l, band.w),
            Over::Plane => polys_of(loops, &pts.iter().map(|&q| dm.at(q)).collect::<Vec<_>>()),
        };
        let mut s = Setup {
            src,
            loops,
            closed: Closed::new(src, &chain, &next),
            bends: Bends::NONE,
            chain,
            next,
            pts,
            size,
            tol,
            dm,
            over,
            poly,
            lo: Vec2::ZERO,
            hi: Vec2::ZERO,
            top,
            p,
            kinks: Vec::new(),
        };
        s.place(&prev);
        // (a ring its plane does not hold: its band)
        if loops.len() == 2 && matches!(s.over, Over::Plane) && !s.holds_ring() {
            let band = Band::new(src, &s.chain, loops[0].len())?;
            s.poly = Loops2::band(band.l, band.w);
            (s.over, s.dm, s.p) = (Over::Band(band), free, 5);
            s.place(&prev);
        }
        if matches!(s.over, Over::Plane) {
            s.bends = Bends::new(src, &s.chain, &s.next, &s.dm);
        }
        Ok(s)
    }

    /// Whether the plane holds the ring of the two chains: the ring lies on the plane more than it stands on it (see
    /// `ring_steepness`), and, held beyond position, the largest grid over the plane gives its narrowest width as many
    /// spans as one of the fill's functions covers (see `ring_width`).
    ///
    /// # Preconditions
    /// Two chains over a plane.
    fn holds_ring(&self) -> bool {
        let n0 = self.loops[0].len() * CHAIN_SAMPLES;
        ring_steepness(&self.dm, &self.pts[..n0], &self.pts[n0..]) <= Policy::DEFAULT.ring_steep
            && (self.top == Continuity::G0 || self.ring_spans(self.base_spans()).is_some())
    }

    /// The kinks over the domain and the grid's rectangle.
    fn place(&mut self, prev: &[usize]) {
        let (mut lo, mut hi) = (v2(f64::MAX, f64::MAX), v2(f64::MIN, f64::MIN));
        for q in self.poly.loops().iter().flatten() {
            lo = v2(lo.x.min(q.x), lo.y.min(q.y));
            hi = v2(hi.x.max(q.x), hi.y.max(q.y));
        }
        let pad = match self.over {
            Over::Plane => (hi - lo) * Policy::DEFAULT.pad + v2(self.tol, self.tol),
            Over::Rectangle(_) | Over::Band(_) => v2(0.0, 0.0),
        };
        let dm = self.dm;
        self.kinks = match &self.over {
            Over::Plane => kinks_of(self.src, &self.chain, prev, &|_, t| dm.direction(t), &|_, v| dm.at(v)),
            Over::Rectangle(_) => Vec::new(),
            // (over the band a chain runs straight along its line: every corner of it is a kink)
            Over::Band(band) => kinks_of(
                self.src,
                &self.chain,
                prev,
                &|pi, _| v2(if band.of_b(pi) { -1.0 } else { 1.0 }, 0.0),
                &|pi, _| band.uv(pi, range(self.src, &self.chain[pi]).0),
            ),
        };
        (self.lo, self.hi) = (lo - pad, hi + pad);
    }

    /// The unit tangent along the chain and the curvature vector at the start of a piece or at its end; none where the
    /// curve stands still.
    fn bend(&self, piece: usize, at_end: bool) -> Option<(Vec3, Vec3)> {
        let (a, b) = range(self.src, &self.chain[piece]);
        let curve = self.src.curve(self.chain[piece].edge);
        let d = curve.derivatives(if at_end { b } else { a }, 2);
        let (d1, d2) = (d.at(1), d.at(2));
        let tg = (d1 * if b >= a { 1.0 } else { -1.0 }).try_normalize()?;
        Some((tg, (d2 - tg * d2.dot(tg)) * (1.0 / d1.len2().max(1e-300))))
    }

    /// The knot lines through the joints of the chain for a grid of spans `base` along each axis: the u lines (u = x)
    /// and the v lines (v = y), each ascending. A joint is a vertex where the chain runs on (it turns by at most
    /// `Policy::joint_turn`) while its curvature jumps by more than the grid shows within the tolerance (|Δκ| times the
    /// square of the span along the chain above it). No smooth surface tangent to the faces beside such a chain holds
    /// it there (its curvature along a direction cannot jump at a point): held to both, the fill needs freedom about
    /// the joint that the uniform grid gives it only at its finest. A joint's line runs across the chain: the u line
    /// where the chain runs more along u over the domain, else the v line. Lines of an axis within
    /// `Policy::joint_merge` spans of each other are one, at their middle, with the larger jump. The jump of the second
    /// derivative by the coordinate is that of the curvature times the square of the length along the chain per
    /// coordinate.
    ///
    /// # Cost
    /// Per piece two second derivatives of its curve, two points of it and two over the domain; sorting the lines.
    fn joint_lines(&self, base: [f64; 2]) -> [Vec<JointLine>; 2] {
        let (_, prev, _) = chain_order(self.loops);
        let (mut us, mut vs) = (Vec::new(), Vec::new());
        for j in 0..self.chain.len() {
            if matches!(&self.over, Over::Rectangle(sides) if sides.side[prev[j]] != sides.side[j]) {
                continue;
            }
            let (Some((t_in, k_in)), Some((t_out, k_out))) = (self.bend(prev[j], true), self.bend(j, false)) else {
                continue;
            };
            if t_in.angle_to(t_out) > Policy::DEFAULT.joint_turn {
                continue;
            }
            // (its direction over the domain: a step into the piece, inside its range)
            let (a, b) = range(self.src, &self.chain[j]);
            let (at, step) = (self.uv_at(j, a), a + (b - a) * DIRECTION_STEP);
            let d = self.uv_at(j, step) - at;
            let hs = base[usize::from(d.x.abs() <= d.y.abs())];
            if (k_out - k_in).len() * hs * hs <= self.tol {
                continue;
            }
            let curve = self.src.curve(self.chain[j].edge);
            let length = (curve.eval(step) - curve.eval(a)).len();
            let jump = |along: f64| (k_out - k_in).len() * (length / along) * (length / along);
            if d.x.abs() > d.y.abs() {
                us.push(JointLine {
                    at: at.x,
                    jump: jump(d.x),
                })
            } else {
                vs.push(JointLine {
                    at: at.y,
                    jump: jump(d.y),
                })
            }
        }
        [(us, base[0]), (vs, base[1])].map(|(mut lines, hs)| {
            lines.sort_by(|a, b| a.at.total_cmp(&b.at));
            let mut out: Vec<(f64, usize, f64)> = Vec::new();
            for JointLine { at, jump } in lines {
                match out.last_mut() {
                    Some((sum, n, largest)) if at - *sum / *n as f64 <= Policy::DEFAULT.joint_merge * hs => {
                        *sum += at;
                        *n += 1;
                        *largest = largest.max(jump);
                    }
                    _ => out.push((at, 1, jump)),
                }
            }
            let line = |(sum, n, jump)| JointLine {
                at: sum / n as f64,
                jump,
            };
            out.into_iter().map(line).collect()
        })
    }

    /// Per axis how wide the intervals at its two ends may be, for a grid of spans `base` along each.
    ///
    /// The spans along a strip do not know how narrow it is ([`side_dims`]), but what happens at its short sides fades
    /// over its width. So the first interval beside a short side is no longer than [`END_WIDTHS`] times the width:
    /// there the long sides give way where an edge they meet at the corner does not agree with the faces beside them.
    /// Beside a short side that is held to a face itself it is no more than [`GRADED_RATIO`] times as long as the spans
    /// across, as no interval is beside its neighbour. Over a plane the spans are square, and round a band the first
    /// axis has no ends.
    ///
    /// # Cost
    /// O(pieces).
    fn ends(&self, base: [f64; 2]) -> [Ends; 2] {
        let extent = [self.hi.x - self.lo.x, self.hi.y - self.lo.y];
        let long = usize::from(extent[0] <= extent[1]);
        // the pieces at the start and at the end of the longer axis
        let is_at = |piece: usize, end: usize| match &self.over {
            Over::Plane => false,
            Over::Band(band) => band.of_b(piece) == (end == 1),
            Over::Rectangle(sides) => sides.side[piece] == [[3, 1], [0, 2]][long][end],
        };
        let mut ends = [[None; 2]; 2];
        if matches!((&self.over, long), (Over::Plane, _) | (Over::Band(_), 0)) {
            return ends;
        }
        ends[long] = [0, 1].map(|end| {
            let mut held = self
                .chain
                .iter()
                .enumerate()
                .filter(|(_, fe)| fe.continuity > Continuity::G0);
            Some(if held.any(|(piece, _)| is_at(piece, end)) {
                GRADED_RATIO * base[1 - long]
            } else {
                END_WIDTHS * extent[1 - long]
            })
        });
        ends
    }

    /// Piece pi's point at its parameter t over the domain.
    fn uv_at(&self, pi: usize, t: f64) -> Vec2 {
        match &self.over {
            Over::Rectangle(sd) => sd.uv(pi, t),
            Over::Band(band) => band.uv(pi, t),
            Over::Plane => self.dm.at(self.point(pi, t)),
        }
    }

    /// Piece pi's point at its parameter t: that of the closed chain ([`Closed`]).
    fn point(&self, pi: usize, t: f64) -> Vec3 {
        self.closed.point(self.src, &self.chain, pi, t)
    }

    /// The grid for a span count along the longer side: over a rectangle and a band, whose sides are lines of the grid,
    /// each way its own ([`side_dims`]), over a plane, whose edges run oblique to the grid, of square spans
    /// ([`grid_dims`]).
    fn dims(&self, spans: usize) -> (usize, usize) {
        let (w, h) = (self.hi.x - self.lo.x, self.hi.y - self.lo.y);
        match self.over {
            Over::Plane => grid_dims(w, h, spans),
            Over::Rectangle(_) | Over::Band(_) => side_dims(w, h, spans),
        }
    }

    /// Per axis the span of the grid of nu × nv spans: over a plane both the longer one, since an edge takes them
    /// oblique.
    fn base(&self, (nu, nv): (usize, usize)) -> [f64; 2] {
        let (u, v) = ((self.hi.x - self.lo.x) / nu as f64, (self.hi.y - self.lo.y) / nv as f64);
        match self.over {
            Over::Plane => [u.max(v); 2],
            Over::Rectangle(_) | Over::Band(_) => [u, v],
        }
    }

    /// The spans along the longer side for a domain: over a plane, curvature and up, about a dozen spans per edge at
    /// the least.
    fn base_spans(&self) -> usize {
        match (&self.over, self.top >= Continuity::G2) {
            (Over::Plane, true) => SPANS_START * 3 / 2,
            _ => SPANS_START,
        }
    }

    /// The spans to start from: [`Setup::base_spans`], and for a ring held to its faces beyond position over the plane
    /// the first grid that gives its width as many spans as one of the fill's functions covers ([`Setup::ring_spans`]).
    fn first_spans(&self) -> usize {
        let spans = self.base_spans();
        match self.over {
            Over::Plane if self.loops.len() == 2 && self.top > Continuity::G0 => self
                .ring_spans(spans)
                .expect("a ring held beyond position over its plane is wide enough for its grid, see `Setup::new`"),
            _ => spans,
        }
    }

    /// The spans along the longer side, from `spans` on, at which the grid over the plane gives the ring's narrowest
    /// width (see `ring_width`) as many spans as one of the fill's functions covers; None where no grid up to the
    /// largest does.
    fn ring_spans(&self, mut spans: usize) -> Option<usize> {
        let (w, h) = (self.hi.x - self.lo.x, self.hi.y - self.lo.y);
        let n0 = self.loops[0].len() * CHAIN_SAMPLES;
        let width = ring_width(&self.dm, &self.pts[..n0], &self.pts[n0..]);
        let across = |spans: usize| {
            let (nu, nv) = self.dims(spans);
            width / (w / nu as f64).max(h / nv as f64)
        };
        let next = |spans: usize| (spans as f64 * Policy::DEFAULT.spans_grow).round() as usize;
        while across(spans) < (self.p + 1) as f64
            && next(spans) <= SPANS_MAX
            && self.dims(next(spans)) != self.dims(spans)
        {
            spans = next(spans);
        }
        (across(spans) >= (self.p + 1) as f64).then_some(spans)
    }

    /// Where the rim has a bend that is taken out of it.
    fn bent_at(&self) -> Vec<BentAt> {
        let bent = |(piece, by): (usize, f64)| {
            let fe = &self.chain[piece];
            BentAt {
                at: self.dm.at(self.src.curve(fe.edge).eval(range(self.src, fe).1)),
                slight: self.tol / by.abs(),
            }
        };
        self.bends.joints().map(bent).collect()
    }

    /// Where the period of a band's grid starts: in the middle of the widest gap round the ring between the knot lines
    /// `us` of its joints, at 0 without any; None for a domain that is not closed.
    fn seam(&self, us: &[f64]) -> Option<f64> {
        let Over::Band(band) = &self.over else { return None };
        let mut xs: Vec<f64> = us.iter().map(|&x| x.rem_euclid(band.l)).collect();
        xs.sort_by(f64::total_cmp);
        let widest = (0..xs.len())
            .map(|i| {
                let next = if i + 1 < xs.len() { xs[i + 1] } else { xs[0] + band.l };
                (next - xs[i], 0.5 * (xs[i] + next))
            })
            .max_by(|a, b| a.0.total_cmp(&b.0));
        Some(widest.map_or(0.0, |(_, middle)| middle.rem_euclid(band.l)))
    }

    /// Whether a marked interval can be bisected. Round a band, stop when the halves would fall below
    /// the width divided by [`BAND_SPANS_FINEST`]. A kink in the interval or within one span of either
    /// end allows one more bisection on both sides of the turn, including across the periodic seam.
    fn halves(&self, grid: &Grid, axis: usize, (a, b): (f64, f64)) -> bool {
        let (Over::Band(band), 0) = (&self.over, axis) else {
            return true;
        };
        let span = b - a;
        let floor = band.w / BAND_SPANS_FINEST;
        let fits = |length| {
            compare_exact(
                length,
                floor,
                "grid spacing against its subdivision limit, a tie admits the span",
            ) != Ordering::Less
        };
        if fits(0.5 * span) {
            return true;
        }
        let vicinity = Range::new(a - span, b + span);
        fits(span)
            && self
                .kinks
                .iter()
                .any(|q| vicinity.holds(grid.unwrap_near(q.x, 0.5 * (a + b))) == Placement::Within)
    }

    /// The first grid of nu × nv spans with the knot lines `us` and `vs` of the joints: over a band closed round u,
    /// its period starting at `seam`.
    fn first_grid(&self, nu: usize, nv: usize, us: &[f64], vs: &[f64], seam: Option<f64>) -> Grid {
        let grid = match (&self.over, seam) {
            (Over::Band(band), Some(start)) => {
                Grid::closed_u(self.p, (start, start + band.l), (0.0, band.w), nu.max(self.p + 1), nv)
            }
            _ => Grid::new(self.p, (self.lo.x, self.hi.x), (self.lo.y, self.hi.y), nu, nv),
        };
        grid.with_lines(us, vs, self.p - 2)
    }

    /// Between walls standing round the gap, all of them leaving it the plane's way: whether the fill runs back
    /// between them, past the plane (each wall's round, tangent to it, turns over within the wall's own size, and the
    /// fill, which changes its curvature as little as it can, goes on turning).
    fn dives(&self, grid: &Grid, x: &[f64]) -> bool {
        let nrm = self.dm.e1.cross(self.dm.e2);
        if !(self.loops.len() == 1 && matches!(self.over, Over::Plane) && dome_walls(self.src, &self.chain, nrm)) {
            return false;
        }
        let (w, h) = (self.hi.x - self.lo.x, self.hi.y - self.lo.y);
        let floor = self
            .pts
            .iter()
            .map(|&q| (q - self.dm.o).dot(nrm))
            .fold(f64::MAX, f64::min)
            - Policy::DEFAULT.dive * self.size;
        (0..=DIVE_SAMPLES).any(|i| {
            (0..=DIVE_SAMPLES).any(|j| {
                let q = v2(
                    self.lo.x + w * i as f64 / DIVE_SAMPLES as f64,
                    self.lo.y + h * j as f64 / DIVE_SAMPLES as f64,
                );
                self.poly.contains(q) && grid.point(x, &grid.at(q, 0), 0, 0).dot(nrm) < floor
            })
        })
    }
}

/// Points per side of the net a fill is looked through for running back between its walls.
const DIVE_SAMPLES: usize = 40;

/// The spans along u and along v of a grid over a rectangle w × h for a span count along its longer side: the longer
/// side's spans, and across the shorter side a share of them (`Policy::spans_across`), each span no shorter than the
/// longer side over twice [`SPANS_MAX`]; at least two each way.
fn grid_dims(w: f64, h: f64, spans: usize) -> (usize, usize) {
    let hs = (w.max(h) / spans as f64)
        .min(w.min(h) * SPANS_START as f64 / (Policy::DEFAULT.spans_across * spans as f64))
        .max(w.max(h) / (2.0 * SPANS_MAX as f64));
    (((w / hs).ceil() as usize).max(2), ((h / hs).ceil() as usize).max(2))
}

/// The spans along u and along v of a grid over a rectangle w × h whose sides are lines of the grid, for a span count
/// along its longer side: `spans` along that, and across the shorter side as many as spans of the same length take, a
/// share of `spans` at the least (`Policy::spans_across`), at least two.
///
/// So the number of spans along a strip does not grow with how narrow it is: where its sides ask for more, the
/// refinement adds them.
fn side_dims(w: f64, h: f64, spans: usize) -> (usize, usize) {
    let least = Policy::DEFAULT.spans_across * spans as f64 / SPANS_START as f64;
    let count = |side: f64| ((spans as f64 * side / w.max(h)).max(least).ceil() as usize).max(2);
    (count(w), count(h))
}

/// The diagonal of the box of points.
fn diagonal(pts: &[Vec3]) -> f64 {
    let (mut lo, mut hi) = (
        Vec3::new(f64::MAX, f64::MAX, f64::MAX),
        Vec3::new(f64::MIN, f64::MIN, f64::MIN),
    );
    for p in pts {
        lo = Vec3::new(lo.x.min(p.x), lo.y.min(p.y), lo.z.min(p.z));
        hi = Vec3::new(hi.x.max(p.x), hi.y.max(p.y), hi.z.max(p.z));
    }
    if pts.is_empty() { 0.0 } else { (hi - lo).len() }
}

/// The place of a grid among those tried, the smaller the better, compared from the first number on: how far its fill
/// `miss`es what is accepted, as a multiple of that, where every fill that is accepted counts the same; then how many
/// times too wide its `widest` interval beside a rate of the curvature or at a bend of the rim is; then the miss
/// itself. So a narrower interval never outranks a fill that meets its edges.
fn rank(miss: f64, widest: f64) -> [f64; 3] {
    [miss.max(1.0), widest, miss]
}

/// Refined where the fill misses until it misses nowhere, the next grid would take more work to solve than the largest
/// square grid of [`SPANS_MAX`] spans, or its system is singular: the best grid's fill, checked and built.
///
/// The first grid has even spans, the knot lines of the joints ([`Setup::joint_lines`]) and beside these spans as
/// narrow as the jumps there ask for ([`JointLine::widest`]). After each solve, every knot interval that holds a point
/// of an edge farther from the fill than the tolerance, or a sample where the fill is not tangent as asked
/// ([`finish`]), is halved along the axis the edge mainly runs along there ([`axis_of`]), where it may be
/// ([`Setup::halves`]). An interval much wider than the one beside it is halved with it ([`Spans`]), on the first grid
/// too, where a joint line lies close to an end of the range or to another one. An interval beside a side held to a
/// rate of the curvature is halved while it is too wide for that rate ([`Solved::widest`]). Once the fill misses
/// nowhere, the intervals at the bends of the rim are halved until they are as wide one way as the other
/// ([`Spans::even`]): not before, as a grid that is still to meet its edges needs its knots for that. The best grid is
/// the first by [`rank`].
fn refine(s: &Setup, guides: &Guides, position_rounds: usize, height: bool) -> Result<MeowFill, MeowFailure> {
    let (nu, nv) = s.dims(s.first_spans());
    let base = s.base((nu, nv));
    let lines = s.joint_lines(base);
    let [us, vs] = lines
        .each_ref()
        .map(|lines| lines.iter().map(|line| line.at).collect::<Vec<f64>>());
    let seam = s.seam(&us);
    let first = || s.first_grid(nu, nv, &us, &vs, seam);
    let mut spans = Spans::new(base, &first(), &lines, s.ends(base), s.tol).with_bends(s.bent_at());
    let largest = Grid::new(s.p, (0.0, 1.0), (0.0, 1.0), SPANS_MAX, SPANS_MAX).solve_work();
    let mut grid = spans.grid(first());
    let mut best: Option<([f64; 3], Grid, Solved)> = None;
    loop {
        let out = match s.solve(&grid, &spans, guides, position_rounds, height) {
            Ok(out) => out,
            // a finer grid whose system cannot be solved ends the refinement; the first one is the fill's failure
            Err(MeowFailure::Singular) if best.is_some() => break,
            Err(failure) => return Err(failure),
        };
        if s.dives(&grid, &out.x) {
            return Err(MeowFailure::ContinuityNotMet);
        }
        // (the worst miss against what is accepted of it)
        let miss = (out.off / s.tol).max(out.g1 / Policy::DEFAULT.g1_fail);
        let place = rank(miss, out.widest.max(spans.uneven()));
        let halved = spans.halve(&out.missed, |axis, interval| s.halves(&grid, axis, interval));
        if best.as_ref().is_none_or(|b| place < b.0) {
            best = Some((place, grid, out));
        }
        if !halved {
            if spans.uneven() == 0.0 {
                break;
            }
            spans.even();
        }
        grid = spans.grid(first());
        if grid.solve_work() > largest {
            break;
        }
    }
    let (_, grid, out) = best.expect("the first grid is solved");
    accept(s, &grid, &out)
}

/// The best grid's fill checked and built: refused where it folds over itself (its edges' continuity laid from a fill
/// before that does not bear it), or where it is far off its edges or not tangent where asked.
fn accept(s: &Setup, grid: &Grid, out: &Solved) -> Result<MeowFill, MeowFailure> {
    if folds(grid, &out.x, &s.poly) {
        return Err(folded(s.top));
    }
    if out.dev > s.size * Policy::DEFAULT.far_dev || out.g1 > Policy::DEFAULT.g1_fail {
        return Err(MeowFailure::ContinuityNotMet);
    }
    build(s.src, &s.chain, &s.dm, &s.poly, s.tol, grid, out)
}

/// A solved fill: control points, how far it lies from its edges, how far from the closed chain it is laid through
/// ([`Closed`]), the worst G1 angle, and where it misses that chain or the angle.
struct Solved {
    x: Vec<f64>,
    dev: f64,
    off: f64,
    g1: f64,
    /// How many times too wide the interval beside a side is that is the most so for what the side asks for; 0 where
    /// none is.
    widest: f64,
    missed: Vec<Miss>,
}

/// Rounds of a foot's search at most.
const FOOT_ROUNDS: usize = 12;

/// The foot of p on the fill (control points x, relative to origin o), from `start`: Gauss-Newton on the distance,
/// kept in the grid's rectangle (round a closed u free), at most [`FOOT_ROUNDS`] steps; the best point found.
fn foot(grid: &Grid, x: &[f64], o: Vec3, p: Vec3, start: Vec2) -> Vec2 {
    let [(u0, u1), (v0, v1)] = grid.rectangle();
    let mut q = start;
    let mut best = (f64::INFINITY, start);
    for _ in 0..FOOT_ROUNDS {
        let at = grid.at(q, 1);
        let (s, su, sv) = (
            grid.point(x, &at, 0, 0) + o,
            grid.point(x, &at, 1, 0),
            grid.point(x, &at, 0, 1),
        );
        let r = s - p;
        let d2 = r.len2();
        if d2 < best.0 {
            best = (d2, q);
        }
        let (a, b, c) = (su.dot(su), su.dot(sv), sv.dot(sv));
        let det = a * c - b * b;
        if !(det.abs() > 0.0) {
            break;
        }
        let (gu, gv) = (su.dot(r), sv.dot(r));
        let step = v2((c * gu - b * gv) / det, (a * gv - b * gu) / det);
        let u = match grid.period {
            Some(_) => q.x - step.x,
            None => (q.x - step.x).clamp(u0, u1),
        };
        let next = v2(u, (q.y - step.y).clamp(v0, v1));
        if next.dist(q) <= (u1 - u0).max(v1 - v0) * 1e-14 {
            q = next;
            break;
        }
        q = next;
    }
    let at = grid.at(q, 0);
    let d2 = (grid.point(x, &at, 0, 0) + o - p).len2();
    if d2 < best.0 { q } else { best.1 }
}

/// The step, as a share of a piece's range, of the difference that gives the direction of the piece over the
/// domain at a sample.
const DIRECTION_STEP: f64 = 1e-4;

/// Points per chain piece for the plane and the domain's outline.
const CHAIN_SAMPLES: usize = 32;

/// Samples to a span, each way, at which a fill is looked through for running far off its edges
/// (`Policy::far_off`, see `build`).
const FAR_PER_SPAN: usize = 2;

/// Points to a span along which a fill is looked through for folds (see `regularity`).
const FOLD_SAMPLES: usize = 3;

/// What a fill's rows are fitted with: the source, the samples, the grid and the domain, a span and the fill's size.
struct Fit<'a> {
    src: &'a MeowSource,
    samples: &'a [Sample],
    grid: &'a Grid,
    dm: &'a Domain,
    spans: &'a Spans,
    /// Per sample the span where it lies.
    hs: &'a [f64],
    /// Per sample the share of the first grid's span that the one where it lies takes.
    shares: &'a [f64],
    size: f64,
    /// What a fill of that size meets its edges within ([`tol_of`]).
    tol: f64,
    /// Maximum number of position corrections with the same factorization.
    position_rounds: usize,
    /// Whether every edge runs along a line of the grid: over a rectangle or a band.
    aligned: bool,
}

/// What a fill that folds over itself is refused as, by the highest continuity asked for along its boundary: held
/// beyond position it is the continuity that its boundary does not bear.
fn folded(top: Continuity) -> MeowFailure {
    if top > Continuity::G0 {
        MeowFailure::ContinuityNotMet
    } else {
        MeowFailure::Folds
    }
}

/// Whether the fill folds over itself inside the domain ([`regularity`]).
fn folds(grid: &Grid, x: &[f64], poly: &Loops2) -> bool {
    regularity(grid, x, poly) < 0.0
}

/// How far the fill is from folding over itself inside the domain: over neighbouring points of a grid ([`FOLD_SAMPLES`]
/// to a span; closed round u, the last row beside the first) the least of N · N' / √(|N| |N'|), with N = S_u × S_v, as
/// a share of the mean |N|.
///
/// About 1 where the parameters run evenly over a flat fill. It falls where the parameters crowd and where the normal
/// turns, reaches 0 where they collapse or the normal turns by a quarter within a step, and is negative across a fold:
/// there the parameters' sense turns over and the normal with it, a half turn within a step, while a sound fill's turns
/// a few degrees from one point to the next. It changes continuously with the net.
fn regularity(grid: &Grid, x: &[f64], poly: &Loops2) -> f64 {
    let (us, vs) = (
        grid.within_intervals(0, FOLD_SAMPLES),
        grid.within_intervals(1, FOLD_SAMPLES),
    );
    let element = |u: f64, v: f64| -> Option<Vec3> {
        let q = v2(u, v);
        poly.contains(q).then(|| {
            let at = grid.at(q, 1);
            grid.point(x, &at, 1, 0).cross(grid.point(x, &at, 0, 1))
        })
    };
    let agreement = |a: Option<Vec3>, b: Option<Vec3>| match (a, b) {
        (Some(a), Some(b)) => {
            let size = sqrt(a.len() * b.len());
            if size > 0.0 { a.dot(b) / size } else { 0.0 }
        }
        _ => f64::INFINITY,
    };
    let (mut least, mut area, mut count) = (f64::INFINITY, 0.0, 0usize);
    // (each point against the one before it in its row and in its column)
    let mut row: Vec<Option<Vec3>> = vec![None; vs.len()];
    let mut first: Vec<Option<Vec3>> = Vec::new();
    for (i, &u) in us.iter().enumerate() {
        let mut before: Option<Vec3> = None;
        for (&v, beside) in vs.iter().zip(row.iter_mut()) {
            let n = element(u, v);
            if let Some(n) = n {
                area += n.len();
                count += 1;
            }
            least = least.min(agreement(before, n)).min(agreement(*beside, n));
            before = n;
            *beside = n;
        }
        if i == 0 {
            first.clone_from(&row);
        }
    }
    if grid.period.is_some() {
        for (&last, &n) in row.iter().zip(&first) {
            least = least.min(agreement(last, n));
        }
    }
    let mean = area / count.max(1) as f64;
    if mean > 0.0 { least / mean } else { 0.0 }
}

/// The highest continuity asked for along the chain.
fn top_of(chain: &[FillEdge]) -> Continuity {
    chain.iter().map(|fe| fe.continuity).max().unwrap_or(Continuity::G0)
}

/// A piece's parameters on its edge, the chain's way.
fn range(src: &MeowSource, fe: &FillEdge) -> (f64, f64) {
    let ed = &src.edges[fe.edge];
    if fe.forward { (ed.t0, ed.t1) } else { (ed.t1, ed.t0) }
}

/// The boundary samples along the chain (per span length), each with its edge parameter, the span where it lies and the
/// share it takes of an even stretch between two samples of the first grid. Even in each piece's parameter on the first
/// grid, at the start of a stretch each; a stretch is halved until it is halved as often as the intervals at the
/// middles of its two halves.
fn samples_of(
    src: &MeowSource,
    chain: &[FillEdge],
    closed: &Closed,
    uv_at: &dyn Fn(usize, f64) -> Vec2,
    spans: &Spans,
) -> (Vec<Sample>, Vec<f64>, Vec<f64>, Vec<f64>) {
    let mut samples: Vec<Sample> = Vec::new();
    let mut ts: Vec<f64> = Vec::new();
    let mut hs: Vec<f64> = Vec::new();
    let mut shares: Vec<f64> = Vec::new();
    for (pi, fe) in chain.iter().enumerate() {
        let (a, b) = range(src, fe);
        let len = src.length(fe.edge, a, b);
        let nb = if fe.continuity > Continuity::G0 {
            src.beside(fe.edge)
        } else {
            None
        };
        // the axis of the piece at a parameter and the point of the domain there
        let along = |t: f64| -> (Vec2, usize) {
            let step = (b - a) * DIRECTION_STEP;
            let (lo, hi) = (a.min(b), a.max(b));
            let tangent = uv_at(pi, (t + step).clamp(lo, hi)) - uv_at(pi, (t - step).clamp(lo, hi));
            (uv_at(pi, t), axis_of(tangent))
        };
        let own = spans.base[along((a + b) / 2.0).1];
        let m = ((len / own * Policy::DEFAULT.samples_per_span).ceil() as usize).max(4);
        // (the stretches still to be looked at, the next one last, each with its share of an even one)
        let mut stretches: Vec<(f64, f64)> = (0..m).rev().map(|i| (i as f64, 1.0)).collect();
        while let Some((start, part)) = stretches.pop() {
            let at = |share: f64| a + (b - a) * (start + share * part) / m as f64;
            let finer = [0.25, 0.75].into_iter().any(|middle_of_half| {
                let (q, axis) = along(at(middle_of_half));
                let reason = "powers of two";
                compare_exact(spans.share(axis, if axis == 0 { q.x } else { q.y }), part, reason) == Ordering::Less
            });
            if finer {
                stretches.extend([(start + part / 2.0, part / 2.0), (start, part / 2.0)]);
                continue;
            }
            let t = at(0.0);
            let pt = closed.point(src, chain, pi, t);
            let uv = uv_at(pi, t);
            // (along the chain, in the domain; inward: to its left)
            // (a central difference, one-sided at the piece's ends: the curve is not evaluated beyond its range)
            let dt = (b - a) * DIRECTION_STEP;
            let (lo, hi) = (a.min(b), a.max(b));
            let tg = uv_at(pi, (t + dt).clamp(lo, hi)) - uv_at(pi, (t - dt).clamp(lo, hi));
            let tg = tg * (1.0 / tg.len().max(1e-300));
            let d = v2(-tg.y, tg.x);
            let nbx = nb.map(|bs| {
                let suv = bs.place(t, fe.continuity.order());
                (fe.edge, suv, bs.normal(suv))
            });
            let sigma = match nb {
                Some(_) if !fe.joins => 0.0,
                Some(bs) if bs.along == fe.forward => -1.0,
                _ => 1.0,
            };
            let g = fe.continuity;
            samples.push(Sample {
                uv,
                p: pt,
                d,
                g,
                nb: if g > Continuity::G0 { nbx } else { None },
                sigma,
                piece: pi,
            });
            ts.push(t);
            let (q, axis) = along(t);
            hs.push(spans.at(q, axis));
            shares.push(part);
        }
    }
    (samples, ts, hs, shares)
}

/// The solved fill: how far it misses its edges and how well it meets the faces beside (G1).
fn finish(
    src: &MeowSource,
    chain: &[FillEdge],
    closed: &Closed,
    next: &[usize],
    dm: &Domain,
    grid: &Grid,
    x: Vec<f64>,
    samples: &[Sample],
    ts: &[f64],
    tol: f64,
) -> Solved {
    // the feet per piece (t, uv), and how well it holds between them
    let mut feet: Vec<Vec<(f64, Vec2)>> = vec![Vec::new(); chain.len()];
    for (s, &t) in samples.iter().zip(ts) {
        feet[s.piece].push((t, s.uv));
    }
    let mut missed = Vec::new();
    let (mut dev, mut off): (f64, f64) = (0.0, 0.0);
    for (pi, fe) in chain.iter().enumerate() {
        let (a, b) = range(src, fe);
        // four points from each sample to the next, the piece's end after the last
        let mut ends: Vec<f64> = feet[pi].iter().map(|&(t, _)| t).collect();
        ends.push(b);
        let params = ends
            .windows(2)
            .flat_map(|w| (0..4).map(move |k| w[0] + (w[1] - w[0]) * f64::from(k) / 4.0))
            .chain([b]);
        for t in params {
            let pt = closed.point(src, chain, pi, t);
            let hint = hint_at(grid, &feet, next, pi, t, a, b);
            let q = foot(grid, &x, dm.o, pt, hint);
            let on = grid.point(&x, &grid.at(q, 0), 0, 0) + dm.o;
            let d = on.dist3(pt);
            off = off.max(d);
            dev = dev.max(on.dist3(src.curve(fe.edge).eval(t)));
            if d > tol {
                // (its direction over the domain from the samples' feet)
                let step = (b - a) * DIRECTION_STEP;
                let (lo, hi) = (a.min(b), a.max(b));
                let tangent = hint_at(grid, &feet, next, pi, (t + step).clamp(lo, hi), a, b)
                    - hint_at(grid, &feet, next, pi, (t - step).clamp(lo, hi), a, b);
                missed.push(Miss {
                    at: hint,
                    axis: axis_of(tangent),
                    by: d / tol,
                });
            }
        }
    }
    let mut g1: f64 = 0.0;
    for s in samples {
        let Some((_, _, nn)) = s.nb else { continue };
        let at = grid.at(s.uv, 1);
        let (su, sv) = (grid.point(&x, &at, 1, 0), grid.point(&x, &at, 0, 1));
        // (signed: the fill's outward side against the face's across the edge; folding back over the face is a half
        // turn, not tangent)
        if let Some(m) = su.cross(sv).try_normalize() {
            let angle = if s.sigma == 0.0 {
                asin(m.cross(nn).len().min(1.0))
            } else {
                m.angle_to(nn * s.sigma)
            };
            g1 = g1.max(angle);
            if angle > Policy::DEFAULT.g1_fail {
                // (the edge runs square to the direction across it)
                missed.push(Miss {
                    at: s.uv,
                    axis: axis_of(v2(s.d.y, -s.d.x)),
                    by: angle / Policy::DEFAULT.g1_fail,
                });
            }
        }
    }
    Solved {
        x,
        dev,
        off,
        g1,
        widest: 0.0,
        missed,
    }
}

/// A domain point near the foot of piece pi's point at t (in [a, b]): the samples' feet interpolated (the next
/// piece's first after the last; round a closed u the shorter way).
fn hint_at(grid: &Grid, feet: &[Vec<(f64, Vec2)>], next: &[usize], pi: usize, t: f64, a: f64, b: f64) -> Vec2 {
    let f = &feet[pi];
    let next = feet[next[pi]].first().map(|x| (b, x.1));
    // (in the direction of the piece: x from a to b)
    let x = |t: f64| (t - a) / (b - a);
    let xt = x(t);
    let between = |from: (f64, Vec2), to: (f64, Vec2)| {
        let to = (to.0, v2(grid.unwrap_near(to.1.x, from.1.x), to.1.y));
        let (x0, x1) = (x(from.0), x(to.0));
        (xt >= x0 && xt <= x1).then(|| from.1 + (to.1 - from.1) * if x1 > x0 { (xt - x0) / (x1 - x0) } else { 0.0 })
    };
    // (the feet, and the next piece's first after the last)
    if let Some(found) = f.windows(2).find_map(|w| between(w[0], w[1])) {
        return found;
    }
    if let (Some(&last), Some(nx)) = (f.last(), next)
        && let Some(found) = between(last, nx)
    {
        return found;
    }
    next.or(f.last().copied()).map(|p| p.1).unwrap_or(v2(0.0, 0.0))
}

/// The fill's surface, refused where it runs far off its edges' box (continuity it cannot meet, e.g. tangent to
/// walls standing round the gap): the control points `out.x` of `grid` relative to the origin of `dm`, the fill
/// trimmed by `poly` over the domain, solved to the tolerance `tol`. The surface spans the rectangle of a fill over a
/// plane, the box of `poly` widened by `Policy::pad` of its extent and `tol`, within the grid's range
/// ([`NurbsSurface::new_over`]): the grid of a rectangle, a band or a fill over a plane in full, of a dome all but the
/// room it takes for its solve beyond, whose regularity is no part of the fill.
fn build(
    src: &MeowSource,
    chain: &[FillEdge],
    dm: &Domain,
    poly: &Loops2,
    tol: f64,
    grid: &Grid,
    out: &Solved,
) -> Result<MeowFill, MeowFailure> {
    // (closed round u, the surface's control point i is the grid's function i + p, whose support starts at the knot
    // k_i of the period)
    let shift = if grid.period.is_some() { grid.p } else { 0 };
    let mut ctrl: Vec<Vec3> = Vec::with_capacity(grid.scalar_count());
    for iu in 0..grid.functions_u() {
        for iv in 0..grid.cv {
            let i = grid.idx(iu + shift, iv, 0);
            ctrl.push(Vec3::new(out.x[i], out.x[i + 1], out.x[i + 2]) + dm.o);
        }
    }
    let edge_pts: Vec<Vec3> = chain
        .iter()
        .flat_map(|fe| {
            let ed = &src.edges[fe.edge];
            (0..=BOX_SAMPLES).map(move |i| ed.curve.eval(ed.t0 + (ed.t1 - ed.t0) * i as f64 / BOX_SAMPLES as f64))
        })
        .collect();
    let (mut lo, mut hi) = (
        Vec3::new(f64::MAX, f64::MAX, f64::MAX),
        Vec3::new(f64::MIN, f64::MIN, f64::MIN),
    );
    for p in &edge_pts {
        lo = Vec3::new(lo.x.min(p.x), lo.y.min(p.y), lo.z.min(p.z));
        hi = Vec3::new(hi.x.max(p.x), hi.y.max(p.y), hi.z.max(p.z));
    }
    let grow = (hi - lo).len() * Policy::DEFAULT.far_off;
    let reach = (lo - Vec3::new(grow, grow, grow), hi + Vec3::new(grow, grow, grow));
    let inside = |p: Vec3| {
        p.x >= reach.0.x
            && p.y >= reach.0.y
            && p.z >= reach.0.z
            && p.x <= reach.1.x
            && p.y <= reach.1.y
            && p.z <= reach.1.z
    };
    // (sampled span by span: a coarser net saw none of what ran out within a span)
    let vs = grid.within_intervals(1, FAR_PER_SPAN);
    let far = grid.within_intervals(0, FAR_PER_SPAN).into_iter().any(|u| {
        vs.iter().any(|&v| {
            let q = v2(u, v);
            poly.contains(q) && !inside(grid.point(&out.x, &grid.at(q, 0), 0, 0) + dm.o)
        })
    });
    if far {
        return Err(MeowFailure::ContinuityNotMet);
    }
    let knots = |k: &[f64], periodic: bool| KnotVector::new(grid.p, k.to_vec(), periodic).map(Arc::new);
    let ku = match grid.period {
        Some(_) => knots(grid.range_knots(0), true),
        None => knots(&grid.ku, false),
    };
    let (ku, kv) = (
        ku.map_err(|_| MeowFailure::Surface)?,
        knots(&grid.kv, false).map_err(|_| MeowFailure::Surface)?,
    );
    let (mut box_lo, mut box_hi) = (v2(f64::MAX, f64::MAX), v2(f64::MIN, f64::MIN));
    for q in poly.loops().iter().flatten() {
        box_lo = v2(box_lo.x.min(q.x), box_lo.y.min(q.y));
        box_hi = v2(box_hi.x.max(q.x), box_hi.y.max(q.y));
    }
    let margin = (box_hi - box_lo) * Policy::DEFAULT.pad + v2(tol, tol);
    let (u0, u1) = (grid.ku[grid.p], grid.ku[grid.ku.len() - 1 - grid.p]);
    let (v0, v1) = (grid.kv[grid.p], grid.kv[grid.kv.len() - 1 - grid.p]);
    let region = Box2::new(
        v2((box_lo.x - margin.x).max(u0), (box_lo.y - margin.y).max(v0)),
        v2((box_hi.x + margin.x).min(u1), (box_hi.y + margin.y).min(v1)),
    );
    let surface = NurbsSurface::new_over(ku, kv, ctrl, Vec::new(), region).map_err(|error| match error {
        // (its parameters collapse between the points looked at for folds)
        NurbsError::Singular(_) => folded(top_of(chain)),
        _ => MeowFailure::Surface,
    })?;
    Ok(MeowFill {
        surface,
        deviation: out.dev,
        tolerance: tol,
        outward: poly.area() >= 0.0,
    })
}

/// Points along each edge for the box the fill must stay near.
const BOX_SAMPLES: usize = 16;

#[cfg(test)]
mod bends_tests;
#[cfg(test)]
mod closed_tests;
#[cfg(test)]
mod light_tests;
#[cfg(test)]
mod place_tests;
#[cfg(test)]
mod spanned_tests;
#[cfg(test)]
mod tests;
