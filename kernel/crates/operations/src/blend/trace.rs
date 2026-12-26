//! Phase B of the blend in general: per edge the blend surface (folded or procedural, [`Surface::blend`]) over the
//! range of its piece, its contact curves traced against the loops of their supports (B2), the sheet extended beyond
//! every end of a chain that is not a joint as far as the geometry at its vertex asks (B4, [`cap_reach`]) or, where no
//! face caps it there, ended at its cross section ([`SectionEnd`]), and from that the sheet: its pieces with their
//! loops, the curves of their rims split at every
//! crossing of a contact curve with the boundary of its support (`Contact` inside, `OnEdge` along an edge, `Off`
//! outside) and the corners there. The body is only read.
//!
//! At an open end of a chain the face beyond both supports at its vertex caps the blend (B4, [`super::cap`]): where
//! every open end of the sheet has its cap, each piece ends at its cap edge, the cut of the blend with that face from
//! one cap point to the other, its contact curves end at the cap points, and nothing reaches beyond the end
//! ([`PieceEnd::Cap`], [`Builder::capped_ends`]). Otherwise every end reaches beyond its vertex as described above.
//!
//! Every surface that touches a sheet beyond its supports (the faces at the ends of a chain, the wall of a hole that
//! crosses a contact curve, the face behind an overflowed edge, another sheet) is cut against it in phase C; here only
//! the places are fixed where the contact curves leave their supports, which become corners of the sheet and the hints
//! of those cuts.
//!
//! At a closed corner of one constant radius, each new band ends at a cross section through an exposed ball
//! (B5, [`SphereCorner`]). A ridge connects consecutive balls on two offsets. Two earlier cylindrical rounds
//! (straight rounds of that radius) are included when the last edge completes their corner: the sphere touches their
//! axes and replaces their mitre with its two exact contact arcs, imprinted and sewn as the contact curves of new
//! rounds are. The same sphere ends blends at edges of a chain on an earlier round of that radius, over which the ball
//! stands still and which have no cross section ([`standing_corner`]).
//!
//! A contact curve that leaves its support over an edge the table of overflows gives as a cliff edge turns into a
//! piece on that edge ([`BlendSupport::Curve`], [`cliff_at`]), up to where the ball rolls back onto the support, or
//! reaches the face beyond the edge where the piece it is joined to ahead stands on that face ([`cliff_end`]);
//! everywhere else the ball keeps the face beyond and rolls along the edge to the end of the piece. Where it passes a
//! vertex of the edge on the blended edge and the support goes on along another cliff edge there, it rolls on along
//! that edge ([`cliff_passage`]). The contact curve of that piece is the edge itself, and free beyond a vertex of the
//! edge otherwise, where a piece that rolls along the edge over the whole chain reaches beyond the ends of the chain
//! for the faces there to cut it ([`Builder::cliff_segments`]).
//!
//! A corner where no sphere fits (the setback patch), a cliff edge at the end of a piece and a ring edge whose contact
//! curve runs along the boundary of its support fail here with [`BlendError::Unsupported`]. A ring piece whose support
//! changes along it (its contact curve crosses a smooth edge, or a cliff edge: the round of the foot of a boss near the
//! rim of a block, which rolls along the rim) is opened at a change ([`open_ring`]) and split as an open piece whose
//! ends are joined to each other. A touch of the boundary of a support is no overflow: the contact curve stays on the
//! support, with a corner on the edge it touches. A contact curve that crosses a smooth edge, on the edge or beyond the
//! end of the chain, changes the support of its piece there ([`change_supports`]), and so does one that crosses the
//! loop of its support in a vertex whose edges on its way are smooth ([`through_vertex`]); beyond the end of the chain
//! not into a face at its vertex that the extension meets, which caps the blend instead ([`caps_beyond_end`]). An
//! extension split into parts so is ended per side on the first part, from the end of the chain outwards, that ends
//! its contact curve ([`Builder::ends_of_extensions`]), and the continuation of the edge at the vertex that caps it
//! there follows a smooth edge onto the support of that part ([`Across`]). At a joint the support may change across
//! the edge between both supports through the contact point (a smooth edge, or the cliff edge where the ball reaches
//! the face beyond it); the corners of the shared cross curve then lie on that edge. The piece of a
//! ring edge is an annulus between its two closed contact curves. The overflow over a sharp edge resolved by a notch
//! needs nothing of its own: the contact curve becomes `Off` beyond the edge and the face behind it is cut in phase C,
//! like a cap.
//!
//! A band that folds beyond the axis of its folded blend between two joints (an arc of the chain more tightly curved
//! than the blend is wide on one support) is trimmed at its apex, where its cross curves meet as at a pole; the blends
//! beside it meet each other beyond the apex, up to the crossing of their contact curves on the support of the fold
//! ([`trimmed_folds`]).

mod rim;

use pm_geometry::{SectionRejection, SectionStop};
use std::borrow::Cow;
use std::cell::{Cell, RefCell};
use std::cmp::Ordering;
use std::collections::{BTreeMap, BTreeSet};
use std::f64::consts::TAU;
use std::ops::Bound;
use std::sync::Arc;

use pm_face_algorithms::prelude::*;
use pm_face_algorithms::{Containment, Convexity, Crossing, LaneSpan, Transition, settle_uncertain};
use pm_geometric_algorithms::prelude::*;
use pm_geometric_algorithms::{
    BLEND_MARCH_HALVINGS, BallAlong, BlendRidge, BranchEnds, Contact, CurveOverlap, CurvePoint, Hints,
    IntersectionBranch, IntersectionError, PreparedCurve, Room, SearchRegion, SupportSearch, SurfaceIntersection,
};
use pm_geometry::{
    BandApex, BlendRunOuts, BlendSection, BlendStart, BlendSupport, BlendSurface, BlendSurfaceError, Blended, Carrier,
    Circle, ContactCurve, Continuation, Curve, CurveEval, CurvePlane, CurveSupport, DomainLimit, Frame, Law, Line,
    Line2, PCurve, PCurveEval, Plane, RunOutEnd, RunOutStart, Sphere, StandingBall, SupportSide, Surface, SurfaceCurve,
    SurfaceEval, Symmetry, Touch, circle_across, covers_period, periods_between, representative_from, rest_of_period,
};
use pm_numerics::{
    ANGULAR_RESOLUTION, Box2, Box3, CORRECTOR_TARGET, Comparison, LINEAR_RESOLUTION, MAX_LOCAL_TOL, MIN_CUT_SINE,
    MIN_FEATURE_FACTOR, Placement, Range, Roots, Vec2, Vec3, atan2, clamp_exact, classify, compare_exact,
    compare_parameters, compare_with_tolerance, equal_exact, exceeds_local_tolerance, floored_tolerance, is_sliver,
    larger_exact, larger_tolerance, largest_exact, largest_tolerance, parameter_step, part_bound, part_bounds,
    same_parameter, second_order_reach, smaller_exact, smallest_exact, touch_zone,
};
use pm_oriented_geometry::prelude::*;
use pm_topology::{
    BlendEdge, BlendKind, BlendSide, Direction, EdgeId, EdgeRef, FaceId, FaceRef, Facing, LaneId, LaneRef, VertexId,
    VertexRef, World,
};
use pm_trace::{Module, Span, Trace};

use super::cap::{
    BlendAtEnd, CapAgainst, CapCut, CapEnd, CapPoint, CapPointOn, CapSeam, CapSegment, EdgeCrossing, MitreEnd,
    PieceCap, SideWay, UnitedFaces, cap_points, side_way, walks_to_contacts,
};
use super::chord::{leads_out, refusal};
use super::definition::{Chain, End, RunOut, ends_in_a_crease, opens_within, smooth_for_ball};
use super::sheet::{
    AcrossTheData, CornerOn, Proof, RimUses, Sheet, SheetCorner, SheetCurve, SheetCurveKind, SheetPiece, SheetUse,
    align_uses, band_region, centre_side, inside, mitre_limit, reversed, tight_band_region, widened_band_region,
};
use super::{
    BLEND_EXTENSION_LIMIT, BlendCell, BlendError, BlendOptions, BlendUnsupported, ExtendTarget, beyond_on_a_support,
};

/// Rolling balls drawn along an edge.
const BALLS: usize = 5;

/// At how many places, both ends included, the distance of the cross curve of a blend that runs out with one contact
/// curve on its edge from the support it lies on is measured ([`Builder::run_out_curve`]): 8. The arc leaves the
/// support by the second order of their curvatures from its contact point there, most at its other end on the edge,
/// one of the samples; the places between bound the fit of its curve on the support.
const RUN_OUT_CURVE_SAMPLES: usize = 8;

/// Into how many parts along its edge the tight band of a piece is given as what a cut of two pieces asks about
/// ([`TracedPiece::tight_band_parts`]): 8. A band swings across its blend with the opening of its two supports along
/// the edge; over an eighth of a piece it holds little beside itself where the box of the whole piece holds a
/// multiple of its width (the round of r = 18 on a revolved part with a long cut: 0.74 rad at the joint of two pieces,
/// 3.45 rad over the piece).
const BAND_PARTS: usize = 8;

/// How many smaller balls [`fits_nowhere`] asks, each half as large as the one before: the last has a thousandth of the
/// radius of the round. The contacts of a ball lie across the rim of a wall everywhere from about the radius of
/// curvature of the wall downwards, so this reaches them where the round is up to a thousand times as large.
const SMALLER_BALLS: usize = 10;

/// Into how many parts an edge is divided to ask at the places between them, its ends included, why its blend failed
/// all along it ([`failing_places`]): 8. The surfaces beside the edge are the same everywhere, but not where their faces
/// end, so that a contact point may be missing on a part of the edge only. A choice between how short a part is found
/// and nine walks over the body.
const ASKED_PARTS: usize = 8;

/// The roles of the curves of a sheet in a walkthrough.
fn curve_role(kind: &SheetCurveKind) -> &'static str {
    match kind {
        SheetCurveKind::Contact(..) => "sheet.contact",
        SheetCurveKind::Cross => "sheet.cross",
        SheetCurveKind::OnEdge(_) => "sheet.on-edge",
        SheetCurveKind::Extension(_) | SheetCurveKind::ExtensionAcross(..) | SheetCurveKind::Seam(_) => {
            "sheet.extension"
        }
        SheetCurveKind::Free => "sheet.free",
        SheetCurveKind::Rim(_) => "sheet.rim",
        SheetCurveKind::Off(..) => "sheet.off",
        SheetCurveKind::Section | SheetCurveKind::EndOn(..) | SheetCurveKind::RunOut(..) => "sheet.end",
        SheetCurveKind::Cap(..) | SheetCurveKind::Mitre => "sheet.cap",
    }
}

/// The step that shows a sheet: its curves by what they are, and its corners.
pub(super) fn step_sheet(traced: &Traced) {
    use pm_trace::{Module, Tagged, Trace, TraceValue};
    Trace::step(Module::Operations, "blend.B6", || {
        let mut values: Vec<Arc<dyn TraceValue>> = Vec::new();
        for p in &traced.pieces {
            values.push(Tagged::value(
                "piece",
                pm_analysis::TracedSurface::new(p.blended.surface.clone(), p.band()),
            ));
        }
        for c in &traced.sheet.curves {
            values.push(Tagged::value(
                curve_role(&c.kind),
                pm_geometric_algorithms::TracedCurve::new(c.curve.clone(), c.t0, c.t1),
            ));
        }
        values.push(Tagged::value(
            "corner",
            pm_numerics::TracedPoints::new(traced.sheet.corners.iter().map(|c| c.position).collect()),
        ));
        (
            format!(
                "{} pieces, {} curves, {} corners, supports {:?}",
                traced.sheet.pieces.len(),
                traced.sheet.curves.len(),
                traced.sheet.corners.len(),
                traced.sheet.supports
            ),
            values,
        )
    });
}

/// The step that shows the blend of one edge before anything is extended: the band over the edge, its contact curves
/// and the ball at some places along the edge.
fn step_blend_surface(world: &World, edge: EdgeId, piece: &TracedPiece) {
    use pm_trace::{Module, Tagged, Trace, TraceValue};
    Trace::step(Module::Operations, "blend.B1", || {
        let e = world.edge(edge);
        let (t0, t1) = (e.t0(), e.t1());
        let mut values: Vec<Arc<dyn TraceValue>> = Vec::new();
        if let [Some(a), Some(b)] = &piece.contacts {
            let band = super::sheet::band_region(&piece.blended, [&a.on_blend, &b.on_blend], (t0, t1));
            values.push(Tagged::value(
                "blend-surface",
                pm_analysis::TracedSurface::new(piece.blended.surface.clone(), band),
            ));
            for c in [a, b] {
                values.push(Tagged::value(
                    "contact",
                    pm_geometric_algorithms::TracedCurve::new(c.curve.clone(), t0, t1),
                ));
            }
        }
        let mut centres = Vec::new();
        for i in 0..BALLS {
            let u = t0 + (t1 - t0) * (i as f64 + 0.5) / BALLS as f64;
            let (v0, v1) = piece.blended.contact_places_at(u);
            values.push(Tagged::value(
                "ball",
                pm_geometric_algorithms::TracedCurve::new(piece.blended.cross_curve(u), v0, v1),
            ));
            centres.push(piece.blended.centre_at(u));
        }
        values.push(Tagged::value("centre", pm_numerics::TracedPoints::new(centres)));
        (
            format!(
                "{}: normal_reversed {}, radius {}, width {:.4}",
                piece.blended.surface, piece.blended.normal_reversed, piece.radius, piece.width
            ),
            values,
        )
    });
}

/// The step that shows the contact curves of the pieces over their ranges with their crossings with the boundaries of
/// their supports.
fn step_contacts(traced: &[TracedPiece], crossings: &BTreeMap<(usize, usize), ContactEvents>) {
    use pm_trace::{Module, Tagged, Trace, TraceValue};
    Trace::step(Module::Operations, "blend.B2", || {
        let mut values: Vec<Arc<dyn TraceValue>> = Vec::new();
        let mut points = Vec::new();
        let mut lines = Vec::new();
        for (i, p) in traced.iter().enumerate() {
            for side in 0..2 {
                let Some(c) = &p.contacts[side] else { continue };
                values.push(Tagged::value(
                    "contact",
                    pm_geometric_algorithms::TracedCurve::new(c.curve.clone(), p.range.0, p.range.1),
                ));
                if let Some(events) = crossings.get(&(i, side)) {
                    let list = &events.all;
                    for x in list {
                        points.push(c.curve.eval(x.t0));
                        points.push(c.curve.eval(x.t1));
                    }
                    let kinds: Vec<String> = list.iter().map(|x| format!("{:?}", x.kind)).collect();
                    lines.push(format!(
                        "piece {i} side {side} on {:?}: [{}]",
                        p.supports[side],
                        kinds.join(", ")
                    ));
                }
            }
        }
        values.push(Tagged::value("crossing", pm_numerics::TracedPoints::new(points)));
        (lines.join("; "), values)
    });
}

/// The step that shows how far the pieces reach beyond the ends of their chains.
fn step_extended(world: &World, traced: &[TracedPiece]) {
    use pm_trace::{Module, Tagged, Trace, TraceValue};
    Trace::step(Module::Operations, "blend.B4", || {
        let mut values: Vec<Arc<dyn TraceValue>> = Vec::new();
        let mut lines = Vec::new();
        for p in traced {
            let e = world.edge(p.edge);
            lines.push(format!(
                "edge over [{:.3}, {:.3}], piece over [{:.3}, {:.3}]",
                e.t0(),
                e.t1(),
                p.range.0,
                p.range.1
            ));
            values.push(Tagged::value(
                "extended",
                pm_analysis::TracedSurface::new(p.blended.surface.clone(), p.band()),
            ));
            values.push(Tagged::value(
                "blended-edge",
                pm_geometric_algorithms::TracedCurve::new(e.curve().clone(), e.t0(), e.t1()),
            ));
        }
        (lines.join("; "), values)
    });
}

/// The one end of an edge that a blend started elsewhere on it has yet to reach: seeded from the opposite joint, or
/// stood on a face beyond the rim of a support that the ball clears as a whole.
/// Established by [`seeded_at`] and [`cliff_from_start`] and retained by the piece that holds this end through
/// each change of support. Only a shortened blend allocates the record.
#[derive(Debug)]
struct UnreachedEnd {
    upper: bool,
    stop: SectionStop,
}

/// The blend of an edge: its surface with its contact and cross curves, which face of the edge is the left and the right
/// one, and the faces the ball stands on.
///
/// Invariant: `supports` are `faces` and `passed` is empty, except where the blend on the faces of the edge has no
/// cross section and the ball stands on the faces its neighbour at a joint gives it ([`seeded_blend_of_edge`]): there a
/// side whose support is another face passes the faces of the way from the face of the edge to that support. Established
/// by [`blend_of_edge`] and [`seeded_blend_of_edge`].
#[derive(Clone)]
pub(super) struct EdgeBlended {
    /// The blend surface over the edge, folded where the types allow it.
    pub blended: Blended,
    /// The faces of the edge left and right of the blend, see [`SupportSide`].
    pub faces: [FaceId; 2],
    /// The lanes of the edge in these faces.
    pub lanes: [LaneId; 2],
    /// The faces the ball rolls on, left and right: the surfaces of `blended`.
    pub supports: [FaceId; 2],
    /// Per side the faces the ball passes without standing on them, in the order of the way from the face of the edge
    /// to its support ([`TracedPiece::passed`]).
    pub passed: [Vec<FaceId>; 2],
    /// Where the band crosses the axis of its folded blend, beyond which it folds: the band is trimmed there where
    /// the chain goes on at both ends of the edge ([`trimmed_folds`]).
    pub apex: Option<BandApex>,
    /// The two preimages of an internal ridge of a closed ring, if the band rolls back over itself.
    ridge: Option<Arc<BlendRidge>>,
    /// Per end of the edge, how the blend runs out there ([`Chain::run_outs`]), none where it does not.
    pub run_outs: [Option<RunOut>; 2],
    /// The end that a change of support must carry the blend to ([`walk_beyond`]),
    /// with the available extent and the original rejection.
    ends_before: Option<Arc<UnreachedEnd>>,
    /// The places of the shared sections at resolved changes of support.
    terminal: [Option<f64>; 2],
}

impl EdgeBlended {
    /// The part of the Edge `e` between the resolved end sections.
    /// The available extent bounds a section not yet reached.
    ///
    /// # Preconditions
    /// `e` is the edge of the blend.
    pub fn holds(&self, e: EdgeRef<'_>) -> (f64, f64) {
        let mut range = [e.t0(), e.t1()];
        if let Some(end) = &self.ends_before {
            range[usize::from(end.upper)] = end.stop.at;
        }
        (
            self.terminal[0].unwrap_or(range[0]),
            self.terminal[1].unwrap_or(range[1]),
        )
    }
}

/// The blend of one edge of a chain, B1: [`Surface::blend`] with the faces of the edge as supports, the edge, the
/// cross section of the chain and `on_supports`, the seeds from the curves of the edge on both faces. The face of the
/// lane along the edge is the right support of a convex blend and the left one of a concave blend: it lies left of its
/// lane seen from outside, and v grows on the blend towards e × T, which points out of a convex edge and into a concave
/// one. The side of the centre of each support follows from the convexity and the facing of its face.
///
/// A band that folds is no blend of the edge, unless it folds beyond the axis of its folded blend, which it crosses
/// once ([`Blended::apex`]): the blend of an arc more tightly curved than its contact on one support is far, whose band
/// up to the axis is kept with the apex; whether it may be trimmed there decides [`trimmed_folds`], which knows the
/// ends of the piece.
///
/// # Errors
/// [`Unblended::NoSection`] with [`BlendError::NoSection`] where there is no cross section on the faces of the edge, or
/// with [`BlendUnsupported::RunOut`] where the blend runs out at an end; [`Unblended::Fails`] where the band between the
/// contact curves folds ([`Blended::band_folds`]) other than beyond the axis it crosses once, as [`edge_blended`] says,
/// and with the other failures of the surface.
///
/// # Cost
/// Folded O(1); otherwise the fit of the blend surface over the edge and its check for running backwards.
pub(super) fn blend_of_edge(
    world: &World,
    edge: EdgeId,
    chain: &Chain,
    along: &Continuations,
) -> Result<EdgeBlended, Unblended> {
    let e = world.edge(edge);
    let faces = support_lanes(e, chain.convex).map(|lane| lane.face().id());
    let run_outs = chain.run_outs[&edge];
    let range = (e.t0(), e.t1());
    let section = chain.section_along(edge);
    let (blended, ends) =
        edge_blend(world, edge, range, &section, chain.convex, run_outs, along).map_err(|why| match why {
            BlendSurfaceError::NoSection(_) if run_outs.iter().any(Option::is_some) => {
                Unblended::NoSection(BlendError::Unsupported(BlendUnsupported::RunOut(edge)))
            }
            BlendSurfaceError::NoSection(_) => Unblended::NoSection(surface_failure(edge, why)),
            BlendSurfaceError::TooNarrow(_) | BlendSurfaceError::Unsupported => {
                Unblended::Fails(surface_failure(edge, why))
            }
        })?;
    edge_blended(
        world,
        (edge, chain),
        blended,
        ends,
        (faces, [Vec::new(), Vec::new()]),
        None,
    )
    .map_err(Unblended::Fails)
}

/// Why the blend of an edge on the faces of the edge failed ([`blend_of_edge`]).
#[derive(Debug)]
pub(super) enum Unblended {
    /// The blend has no cross section on the faces of the edge somewhere along it: the ball may stand on the faces its
    /// neighbour at a joint gives it ([`seeded_blend_of_edge`]).
    NoSection(BlendError),
    /// Any other failure.
    Fails(BlendError),
}

impl Unblended {
    /// The failure of the operation.
    pub(super) fn failure(self) -> BlendError {
        match self {
            Unblended::NoSection(failure) | Unblended::Fails(failure) => failure,
        }
    }
}

/// The blend of `edge` of `chain` with its solved ends `run_outs`, standing on `supports` and passing `passed`
/// ([`EdgeBlended::supports`], [`EdgeBlended::passed`]) and ending before the ends of the edge as `ends_before` says
/// ([`EdgeBlended::ends_before`]), with the apex of its band where it folds beyond the axis of its folded blend.
///
/// # Errors
/// Where the band between the contact curves folds ([`Blended::band_folds`]) over the part of the edge the blend holds
/// over, other than beyond the axis it crosses once: [`BlendError::NoSection`] where the fold leaves nothing of the
/// contact curve on a face ([`takes_a_face_whole`]), and [`BlendUnsupported::Fold`] elsewhere.
///
/// # Cost
/// The check of the blend over that part for running backwards.
fn edge_blended(
    world: &World,
    (edge, chain): (EdgeId, &Chain),
    blended: Blended,
    run_outs: [Option<RunOut>; 2],
    (supports, passed): ([FaceId; 2], [Vec<FaceId>; 2]),
    ends_before: Option<Arc<UnreachedEnd>>,
) -> Result<EdgeBlended, BlendError> {
    let e = world.edge(edge);
    let [left, right] = support_lanes(e, chain.convex);
    let mut edge_blended = EdgeBlended {
        blended,
        faces: [left.face().id(), right.face().id()],
        lanes: [left.id(), right.id()],
        supports,
        passed,
        apex: None,
        ridge: None,
        run_outs,
        ends_before,
        terminal: [None; 2],
    };
    let (t0, t1) = edge_blended.holds(e);
    if let Some(t) = edge_blended.blended.band_folds(t0, t1) {
        if let Some(apex) = edge_blended.blended.apex() {
            edge_blended.apex = Some(apex);
        } else if e.is_ring()
            && let Surface::Blend(b) = &edge_blended.blended.surface
            && let Some(ridge) = b.inner_ridge()
        {
            edge_blended.ridge = Some(Arc::new(ridge));
        } else if takes_a_face_whole(world, (edge, chain), &edge_blended.blended, supports) {
            return Err(BlendError::NoSection(edge, SectionStop::limit(t)));
        } else {
            return Err(BlendError::Unsupported(BlendUnsupported::Fold(edge)));
        }
    }
    Ok(edge_blended)
}

/// Whether the fold of the blend `blended` of the edge `edge` of `chain`, which stands on `supports`, is a limit of the
/// size: the edge is a ring, alone in its chain, it bounds one of its faces alone ([`bounded_by`]), and the contact
/// point on that face goes forward nowhere on it ([`Blended::contact_runs_back_throughout`]). From every point of the
/// face the nearest one of the ring is then no farther than the contact point there, so the cross sections take the
/// whole face away together, and nothing is left of the contact curve on it.
///
/// Elsewhere a fold says nothing of the size. On an edge with ends a blend of the chain beyond them can close the band,
/// or a face that stands across the edge there can end it before it folds, and on a ring another loop of the face can.
///
/// # Cost
/// The lanes of both faces, and for a face that the ring bounds alone [`Blended::contact_runs_back_throughout`].
fn takes_a_face_whole(
    world: &World,
    (edge, chain): (EdgeId, &Chain),
    blended: &Blended,
    supports: [FaceId; 2],
) -> bool {
    let e = world.edge(edge);
    [SupportSide::Left, SupportSide::Right].into_iter().any(|side| {
        encloses(world, (edge, chain), side).is_some_and(|face| face == supports[side.index()])
            && blended.contact_runs_back_throughout(side, e.t0(), e.t1())
    })
}

/// The face on the side `side` of the edge `edge` of `chain` where that edge is a ring that bounds it alone.
///
/// # Cost
/// That of [`bounded_by`].
fn encloses(world: &World, (edge, chain): (EdgeId, &Chain), side: SupportSide) -> Option<FaceId> {
    let e = world.edge(edge);
    let face = support_lanes(e, chain.convex)[side.index()].face();
    (e.is_ring() && bounded_by(face, chain)).then(|| face.id())
}

/// Whether nothing bounds `face` but edges of `chain`.
///
/// # Cost
/// O(lanes of the face · edges of the chain).
fn bounded_by(face: FaceRef<'_>, chain: &Chain) -> bool {
    face.lanes().all(|lane| chain.edges.contains(&lane.edge().id()))
}

/// What a failure of the surface of the blend along `edge` means for the operation.
fn surface_failure(edge: EdgeId, why: BlendSurfaceError) -> BlendError {
    match why {
        BlendSurfaceError::NoSection(stop) => BlendError::NoSection(edge, stop),
        BlendSurfaceError::TooNarrow(_) => BlendError::TooSmall(edge),
        BlendSurfaceError::Unsupported => BlendError::Unsupported(BlendUnsupported::Surface(edge)),
    }
}

/// The surface of the blend of `edge` over `range` of its parameter with the cross section `section`
/// ([`blend_of_edge`]), which runs out at the ends `run_outs` of that range: over the whole edge for its blend, over a
/// part of it for phase A, which asks whether the blend of a part up to a place where it runs out fits before it splits
/// the edge there. Where the supports become tangent at an end ([`RunOut::Tangent`]) the surface takes the limit of its
/// cross section there; where a contact curve meets the edge at an end while they still open, its cross section there
/// is solved as anywhere ([`RunOutEnd::Meets`]). Returns the band and the ends it actually reaches. If the march
/// cannot reach a tangent end and the limiting ball crosses a support there, an open band can instead be trimmed by
/// the adjacent Faces. Its first section still grows from the interior where the supports open.
///
/// # Preconditions
/// `range` lies in that of the edge, and that part passed the checks of phase A, which found its opening and
/// `run_outs`.
///
/// # Errors
/// [`BlendSurfaceError::NoSection`] where there is no cross section.
///
/// # Cost
/// Folded O(1); otherwise the fit of the blend surface over the range.
pub(super) fn edge_blend(
    world: &World,
    edge: EdgeId,
    (t0, t1): (f64, f64),
    section: &Arc<BlendSection>,
    convex: bool,
    run_outs: [Option<RunOut>; 2],
    along: &Continuations,
) -> Result<(Blended, [Option<RunOut>; 2]), BlendSurfaceError> {
    let e = world.edge(edge);
    let [left, right] = support_lanes(e, convex);
    let support = |lane: LaneRef<'_>| edge_support(lane, convex);
    let seeds = |t: f64| [left.pcurve().eval(t), right.pcurve().eval(t)];
    let grow = |ends| {
        let middle = (t0 + t1) / 2.0;
        BlendStart::RunOuts(BlendRunOuts {
            start: RunOutStart::Grown(middle, seeds(middle)),
            ends: run_out_ends(ends, seeds, (t0, t1)),
        })
    };
    let build = |start| {
        Surface::blend_opening(
            &support(left),
            &support(right),
            section,
            e.curve(),
            (t0, t1),
            true,
            start,
            Some(left.inward(t0) + right.inward(t0)),
            along.of(e),
        )
    };
    let mut ends = run_outs;
    let mut start = if ends.iter().all(Option::is_none) {
        BlendStart::Edge(seeds(t0))
    } else {
        grow(ends)
    };
    loop {
        let (stop, at) = match build(start) {
            Ok(band) => return Ok((band, ends)),
            Err(
                why @ BlendSurfaceError::NoSection(SectionStop {
                    at,
                    rejection:
                        Some(
                            SectionRejection::Spine { settled: true, .. }
                            | SectionRejection::March { settled: true, .. },
                        ),
                }),
            ) => (why, at),
            Err(why) => return Err(why),
        };
        let Some(k) = [t0, t1].into_iter().position(|end| same_parameter(end, at)) else {
            return Err(stop);
        };
        if ends[k] != Some(RunOut::Tangent)
            || !section.constant_size().is_some_and(|r| {
                [left, right]
                    .into_iter()
                    .any(|lane| ball_crosses(lane.face(), lane.pcurve().eval(at), convex, r))
            })
        {
            return Err(stop);
        }
        ends[k] = None;
        start = grow(ends);
    }
}

/// Whether the ball of the radius `radius` that touches `face` at `uv`, on the side of a blend of the convexity
/// `convex`, crosses it there: it lies beyond a centre of curvature, and in that principal direction the Surface
/// enters the ball, as a round smaller than the ball does from inside. A singular chart or an unresolved curvature
/// gives no proof.
///
/// # Cost
/// The second derivatives of the Surface.
pub(super) fn ball_crosses(face: FaceRef<'_>, uv: Vec2, convex: bool, radius: f64) -> bool {
    let surface = face.surface();
    let derivatives = surface.derivatives(uv.x, uv.y, 2);
    let (Some(normal), Some(forms)) = (derivatives.normal(), derivatives.fundamental_forms()) else {
        return false;
    };
    let distance = centre_side(face.facing(), convex).sign() * radius * surface.normal(uv.x, uv.y).dot(normal);
    match forms.principal().side_of_centre(distance) {
        Comparison::Less => true,
        Comparison::Within | Comparison::Greater => false,
    }
}

/// How the blend of an edge over (t0, t1) ends at its ends where it runs out there (`run_outs`, by phase A): where the
/// supports become tangent ([`RunOut::Tangent`]) in the limit of its cross section, whose system is seeded by `seeds` at
/// that end, the places of the edge on the faces whose touch it is; where a contact curve meets the edge while they still
/// open, at the cross section solved there ([`RunOutEnd::Meets`]).
///
/// # Cost
/// O(1) and `seeds` at an end that becomes tangent.
fn run_out_ends(
    run_outs: [Option<RunOut>; 2],
    seeds: impl Fn(f64) -> [Vec2; 2],
    (t0, t1): (f64, f64),
) -> [Option<RunOutEnd>; 2] {
    let end = |k: usize, t: f64| {
        run_outs[k].map(|how| match how {
            RunOut::Tangent => RunOutEnd::Tangent(seeds(t)),
            RunOut::Point | RunOut::Section(_) => RunOutEnd::Meets,
        })
    };
    [end(0, t0), end(1, t1)]
}

/// The support of the blend of an edge in the face of `lane`, one of its [`support_lanes`]: the surface of the face
/// with the side of the centre that follows from the convexity and the facing of the face.
pub(super) fn edge_support(lane: LaneRef<'_>, convex: bool) -> BlendSupport {
    BlendSupport::Surface(lane.face().surface().clone(), centre_side(lane.face().facing(), convex))
}

/// Where the contact points of the ball of radius `radius` of the blend of `edge` of the convexity `convex` lie at t
/// from the edge, left and right ([`GeometricAlgorithmsBlendSurface::contact_offsets`]), with the supports of its blend
/// ([`edge_blend`]): signed lengths along the circle of the ball from its shoulder point, negative on the left and
/// positive on the right where each contact point lies on its side of the edge.
///
/// # Preconditions
/// The edge has a lane in each direction, t lies in its range.
///
/// # Errors
/// [`BlendSurfaceError::NoSection`] where no ball touches both supports at t (they are tangent at the edge there).
///
/// # Cost
/// That of [`GeometricAlgorithmsBlendSurface::contact_offsets`], about a dozen Newton solves.
pub(super) fn contact_offsets_at(
    e: EdgeRef<'_>,
    t: f64,
    radius: f64,
    convex: bool,
) -> Result<[f64; 2], BlendSurfaceError> {
    let [left, right] = support_lanes(e, convex);
    BlendSurface::contact_offsets(
        edge_support(left, convex),
        edge_support(right, convex),
        Arc::new(BlendSection::circular(Law::Constant(radius))),
        e.curve().clone(),
        (e.t0(), e.t1()),
        t,
        [left.pcurve().eval(t), right.pcurve().eval(t)],
    )
}

/// The contact points of the cross section `section` of the blend of `edge` of the convexity `convex` at t, left and
/// right ([`GeometricAlgorithmsBlendSurface::contact_points`]), with the supports of its blend ([`edge_blend`]).
///
/// # Preconditions
/// As for [`contact_offsets_at`].
///
/// # Errors
/// As for [`contact_offsets_at`].
///
/// # Cost
/// As for [`contact_offsets_at`].
pub(super) fn contact_points_at(
    e: EdgeRef<'_>,
    t: f64,
    section: Arc<BlendSection>,
    convex: bool,
) -> Result<[Vec3; 2], BlendSurfaceError> {
    let [left, right] = support_lanes(e, convex);
    BlendSurface::contact_points(
        edge_support(left, convex),
        edge_support(right, convex),
        section,
        e.curve().clone(),
        (e.t0(), e.t1()),
        t,
        [left.pcurve().eval(t), right.pcurve().eval(t)],
    )
}

/// The continuations of the edges beyond the ends of the data of their curves
/// ([`FaceAlgorithmsEdgeRef::continuation`]), one per edge for the whole trace of a round, made as they are first
/// asked for: every blend surface and every support of a ball along an edge holds the same one, which traces its
/// branch once ([`pm_geometric_algorithms::IntersectionContinuation`]).
///
/// Besides, whether the trace met a smooth edge to an older round of the opposite convexity
/// ([`rolls_onto_opposite_round`]), the one question that reads [`super::OverflowPolicy::keep_before_rounds`]: a
/// trace that never met one runs the same with that option set or not, which tells the caller whether trying it is
/// worth a run. And whether the trace sent a ball along the edge of a support it never stood on, which the table of
/// overflows keeps there only where the blend can be built with it ([`OverflowPlace::Beyond`]): a blend that fails
/// after that runs again with the notch there ([`super::BlendOptions::notch_beyond`]). A transfer onto the Face
/// across a smooth rim is recorded separately since it permits a notch only if the sheet cannot be sewn.
///
/// Invariant: each entry is the continuation of its edge in the World the trace reads, which does not change while
/// the trace runs. Established by [`Continuations::of`].
///
/// # Cost
/// A map entry per edge asked for, and what its continuation traces.
pub(super) struct Continuations {
    of_edge: RefCell<BTreeMap<EdgeId, Option<Arc<dyn Continuation>>>>,
    met_opposite_round: Cell<bool>,
    kept_beyond: Cell<bool>,
    rolled_beyond: Cell<bool>,
}

impl Continuations {
    /// None asked for yet, no older round met and no edge of a support the ball never stood on kept.
    pub(super) fn new() -> Continuations {
        Continuations {
            of_edge: RefCell::new(BTreeMap::new()),
            met_opposite_round: Cell::new(false),
            kept_beyond: Cell::new(false),
            rolled_beyond: Cell::new(false),
        }
    }

    /// Whether the trace sent a ball along the edge of a support it never stood on, where the table of overflows keeps
    /// that Edge only where the blend can be built with it ([`OverflowPlace::Beyond`]).
    pub(super) fn kept_beyond(&self) -> bool {
        self.kept_beyond.get()
    }

    /// Whether a ball stood beyond a whole support on the Face across a smooth Edge where a notch is allowed.
    pub(super) fn rolled_beyond(&self) -> bool {
        self.rolled_beyond.get()
    }

    /// Whether the trace met a smooth edge to an older round of the opposite convexity where edges are kept, the only
    /// place where [`super::OverflowPolicy::keep_before_rounds`] is read ([`rolls_onto_opposite_round`]). False: the
    /// trace ran as it would have with that option flipped.
    pub(super) fn met_opposite_round(&self) -> bool {
        self.met_opposite_round.get()
    }

    /// What continues the edge `e` beyond the ends of the data of its curve, for an object built along it there;
    /// empty where the curve goes on as it is. The same for every question about the same edge.
    ///
    /// # Cost
    /// A map lookup; the continuation made once per edge.
    fn of(&self, e: EdgeRef<'_>) -> Option<Arc<dyn Continuation>> {
        self.of_edge
            .borrow_mut()
            .entry(e.id())
            .or_insert_with(|| e.continuation())
            .clone()
    }
}

/// The lanes of the blended edge `e` in its supports, left and right ([`SupportSide`]): the face of the lane along the
/// edge is the right support of a convex blend and the left one of a concave blend (see [`blend_of_edge`]).
///
/// # Preconditions
/// The edge has a lane in each direction, as phase A checks for every blended edge.
pub(super) fn support_lanes(e: EdgeRef<'_>, convex: bool) -> [LaneRef<'_>; 2] {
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
    if convex { [against, along] } else { [along, against] }
}

/// Part of a contact that the Face beyond a smooth rim trims as a wall. Established on a whole piece by
/// [`whole_overflows`] and continued to the next crossing by [`continue_walls`]. The range is on the original
/// Edge, so splitting the blend does not move it.
#[derive(Clone, Copy, Debug)]
struct ContactWall {
    support: FaceId,
    beyond: FaceId,
    range: Range,
}

impl ContactWall {
    /// Whether no centre of a cross section lies at the distance `offsets[0]` from the other support, that of `kept`,
    /// and at the distance `offsets[1]` from any point of `beyond`: twice the radius of a ball, the two offsets of a
    /// chamfer. For a convex signed distance, the tangent plane at p with outward normal n bounds it below.
    /// Hence any centre x on its inward offset d satisfies n · (x − p) + d ≤ 0. Sum the two inequalities
    /// and bound the linear part over all possible centres. A positive lower bound excludes the entire pair.
    /// Witnesses on the rim can prove exclusion, never feasibility.
    ///
    /// # Preconditions
    /// The Edge lies on the support that stays. Tangency requires regular offsets on both Faces.
    ///
    /// # Cost
    /// One pass over both rims and at most one tangent plane per Lane of the Face beyond.
    fn excludes_centre(piece: &TracedPiece, kept: LaneRef<'_>, beyond: FaceRef<'_>, offsets: [f64; 2], u: f64) -> bool {
        let outward = |face: FaceRef<'_>| {
            let surface = face.surface();
            let sign = -centre_side(face.facing(), piece.convex).sign();
            let convex = surface.implicit()?.convex_sign()?;
            (matches!(surface, Surface::Plane(_))
                || equal_exact(&sign, &convex, "orientation signs are exactly plus or minus one"))
            .then_some(sign)
        };
        let face = kept.face();
        let (Some(a), Some(b)) = (outward(face), outward(beyond)) else {
            return false;
        };
        let uv = kept.pcurve().eval(u);
        let p = face.surface().eval(uv.x, uv.y);
        let n = face.surface().normal(uv.x, uv.y) * a;
        let bounds = beyond.surface().bounding_box(beyond.uv_box()).expanded(offsets[1]);
        let relative = Box3::new(bounds.min - p, bounds.max - p);
        let tol = face.intersection_tolerance(beyond);
        beyond.lanes().any(|lane| {
            let edge = lane.edge();
            let uv = lane.pcurve().eval((edge.t0() + edge.t1()) / 2.0);
            let q = beyond.surface().eval(uv.x, uv.y);
            let m = beyond.surface().normal(uv.x, uv.y) * b;
            let gap = relative.extent_along(n + m).0 + m.dot(p - q) + offsets[0] + offsets[1];
            match classify(gap, tol) {
                Comparison::Greater => true,
                Comparison::Less | Comparison::Within => false,
            }
        })
    }
}

/// Carry a wall across a joint or a mitre on the same support. Only the interval outside the support adjacent
/// to the shared end participates. The wall applies to a crossing only when it enters that very Face.
///
/// # Errors
/// Those of [`parts_on_support`] if the contact cannot be split at the rim.
///
/// # Cost
/// With a wall, O(N log N) to index N ends and the crossings of the contacts reached. Otherwise a single scan.
fn continue_walls(world: &World, pieces: &mut [TracedPiece], ends: &[[PieceEnd; 2]]) -> Result<(), BlendError> {
    let mut pending = Vec::new();
    for (i, piece) in pieces.iter().enumerate() {
        for &wall in &piece.walls {
            for k in 0..2 {
                pending.push((i, k, wall));
            }
        }
    }
    if pending.is_empty() {
        return Ok(());
    }
    let mut at = BTreeMap::<VertexId, Vec<(usize, usize)>>::new();
    for (i, pair) in ends.iter().enumerate() {
        for (k, end) in pair.iter().enumerate() {
            if let PieceEnd::Open(v) = end {
                at.entry(*v).or_default().push((i, k));
            }
        }
    }
    let mut visited = BTreeSet::new();
    while let Some((i, k, wall)) = pending.pop() {
        let next = match ends[i][k] {
            PieceEnd::Open(v) => at[&v].as_slice(),
            PieceEnd::Joint(j, l) => &[(j, l)],
            _ => continue,
        };
        for &(j, l) in next {
            if i == j || !visited.insert((j, l, wall.support, wall.beyond)) {
                continue;
            }
            let piece = &mut pieces[j];
            let Some(side) = piece.supports.iter().position(|&s| s == wall.support) else {
                continue;
            };
            let (a, b) = piece.range;
            if piece.trimmed_at(side, wall.beyond, [a, b][l]) {
                continue;
            }
            let held = parts_on_support(world, piece, side, Range::new(a, b))?;
            let range = if l == 0 {
                Range::new(a, held.first().copied().map_or(b, Range::lo))
            } else {
                Range::new(held.last().copied().map_or(a, Range::hi), b)
            };
            if is_sliver(range.lo(), range.hi()) {
                continue;
            }
            let extended = ContactWall { range, ..wall };
            piece.walls.push(extended);
            if held.is_empty() {
                pending.push((j, 1 - l, extended));
            }
        }
    }
    Ok(())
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
    /// How far the sheet reaches beyond an end of the chain of the piece, as a length: the larger of its two ends
    /// ([`cap_reach`], with what a later attempt added), at least [`BLEND_EXTENSION_LIMIT`] widths of the strip. A face
    /// that grows up to the piece is searched that far beyond itself, as the continuations of the edges at the end of
    /// the chain are ([`Builder::continued`]).
    pub reach: f64,
    /// The largest radius of the cross section along its chain ([`Chain::radius`]).
    pub radius: f64,
    /// The blend is convex: the ball lies in the material.
    /// Per side the edge the ball rolls along (a cliff edge), an edge of the support of that side; empty where it
    /// rolls on the support.
    pub rolls_on: [Option<EdgeId>; 2],
    /// Per side the faces that the ball passes without standing on them, where it stands from the start on a face
    /// beyond smooth edges of the face of the blended edge ([`cliff_from_start`], [`Advanced`]): that face and every face
    /// between it and the support, in this order. Beside the edge each lies wholly in the strip, though it is no support,
    /// and is lost with it; where it goes on beyond an end of the edge, the end face there divides it
    /// ([`Builder::faces_passed`]).
    pub passed: [Vec<FaceId>; 2],
    pub convex: bool,
    /// The contact curves of `blended` over at least its range, left and right, as it gives them ([`Blended::contact`],
    /// also for a part of a piece whose contacts it keeps); none on a side whose contact point is a pole (a ring piece,
    /// or a piece joined to its chain at both ends, see [`Blended::touch`]), nor on the side of an apex. On a fitted
    /// curvature strip each is proven over the range it was made for, and so over every part of it.
    pub contacts: [Option<ContactCurve>; 2],
    /// For a fitted curvature strip, both wall certificates after tracing
    /// the retained contacts and before intersection with the Body.
    zones: Option<Arc<[pm_geometric_algorithms::SpringZone; 2]>>,
    /// Where the band is trimmed at the axis of its folded blend, a piece joined to its chain at both ends
    /// ([`trimmed_folds`]): the band ends at the apex on its side, which has no contact curve, and its cross curves
    /// meet there as at a pole.
    pub apex: Option<BandApex>,
    /// The two preimages of an internal ridge of a closed ring, if the band rolls back over itself.
    ridge: Option<Arc<BlendRidge>>,
    /// Per end of the range (0 at its start, 1 at its end) the cap that ends the piece there ([`PieceEnd::Cap`]):
    /// the piece lies behind the face of the cap, and the contact curve of each side ends at its cap point.
    pub caps: [Option<PieceCap>; 2],
    /// The end this piece must still reach ([`EdgeBlended::ends_before`]).
    /// If no change of support carries it on, its original stop is reported.
    unreached: Option<Arc<UnreachedEnd>>,
    /// For each smooth excursion resolved as a wall, its partner and the interval to it.
    walls: Vec<ContactWall>,
    /// Per end of the blended edge (0 at t0, 1 at t1), whether the chain ends there although an edge goes on tangentially
    /// beyond that was left out by choice: no contact curve changes its support at that end or past it, since the ball
    /// would only roll on along the edge left out.
    square: [bool; 2],
}

/// A curve of the rim of a piece before phase C splits it (see [`TracedPiece::locate`]).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) enum PieceRim {
    /// The contact curve of a side, 0 left, 1 right.
    Contact(usize),
    /// The cross curve at an end of the range, 0 at its start, 1 at its end.
    End(usize),
}

/// Where a point of the blend surface lies relative to a piece (see [`TracedPiece::locate`]).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) enum PiecePlace {
    /// Inside the band of the piece, farther from its rim than the tolerances.
    Inside,
    /// On a curve of its rim within the tolerances: the place belongs to that curve.
    OnRim(PieceRim),
    /// Outside the band, farther from its rim than the tolerances.
    Outside,
}

impl TracedPiece {
    /// Limit an open end at a cylindrical boss to the near half of the chord cut out of its guide.
    /// One straight contact meets the boss along the generator through the Vertex. The other
    /// misses the cylinder or touches it at the limit. For either turn of the guide, a search
    /// beyond the nearest station to the axis can pick up the far wall of the same support or
    /// the round on the other side. Neither can cap this end.
    ///
    /// # Preconditions
    /// `v` is the Vertex at end `k` of the original guide. The piece has its initial contact Curves.
    ///
    /// # Cost
    /// One pass over the incident Faces and constant work on lines.
    fn limit_at_boss(&mut self, world: &World, k: usize, v: VertexId) {
        if self
            .supports
            .iter()
            .any(|&id| !matches!(world.face(id).surface(), Surface::Plane(_)))
        {
            return;
        }
        let edge = world.edge(self.edge);
        let Curve::Line(guide) = edge.curve() else { return };
        let vertex = world.vertex(v);
        let mut walls = vertex.faces().filter(|f| !self.supports.contains(&f.id()));
        let Some(wall) = walls.next() else { return };
        if walls.next().is_some() || wall.facing() != Facing::Outward {
            return;
        }
        let Surface::Cylinder(boss) = wall.surface() else {
            return;
        };
        let axis = Line::new(boss.frame().origin(), boss.frame().z());
        let Some((middle, _)) = guide.closest_parameters(&axis) else {
            return;
        };
        let (u, extension) = if k == 0 {
            (edge.t0(), (self.range.0, edge.t0()))
        } else {
            (edge.t1(), (edge.t1(), self.range.1))
        };
        if !inside(extension.0, extension.1, middle) {
            return;
        }
        let (mut meets, mut bounded) = (false, false);
        for contact in self.contacts.iter().flatten() {
            let Curve::Line(line) = &contact.curve else { return };
            let point = line.eval(u);
            let tol = contact.tolerance() + vertex.tolerance();
            if point.coincides(point.nearest_on_line(vertex.point(), axis.direction()), tol) {
                meets = true;
            } else if let Some((s, t)) = line.closest_parameters(&axis) {
                let distance = (line.eval(s) - axis.eval(t)).length();
                match compare_with_tolerance(distance, boss.radius(), tol) {
                    Comparison::Less => return,
                    // A tangent contact still has the nearest station available as its end.
                    Comparison::Within => {
                        if !guide.eval(s).coincides(guide.eval(middle), tol) {
                            return;
                        }
                        bounded = true;
                    }
                    Comparison::Greater => bounded = true,
                }
            }
        }
        if meets && bounded {
            if k == 0 {
                self.range.0 = middle;
            } else {
                self.range.1 = middle;
            }
        }
    }

    /// The two distinct Edges separating the supports at the Vertex, ordered by side of this piece.
    /// No such pair exists when the pieces already share a support.
    fn creases_to(&self, world: &World, other: &Self, v: VertexId) -> Option<[EdgeId; 2]> {
        if self.supports.iter().any(|f| other.supports.contains(f)) {
            return None;
        }
        let crease = |own: FaceId| {
            let mut candidates = world.vertex(v).edges().filter(|x| {
                x.id() != self.edge
                    && x.id() != other.edge
                    && x.faces().any(|f| f.id() == own)
                    && x.faces().any(|f| other.supports.contains(&f.id()))
            });
            let one = candidates.next()?;
            candidates.next().is_none().then_some(one.id())
        };
        let [Some(a), Some(b)] = self.supports.map(crease) else {
            return None;
        };
        (a != b).then_some([a, b])
    }

    /// The walk along the outer support of this piece up to its cap point. Each support must have
    /// a Lane of one of the two runs at the Vertex. A change of support can put the contact on the
    /// Face of the other Edge before the bands meet.
    fn mitre_side(
        &self,
        world: &World,
        chain: &Chain,
        along: &Continuations,
        (k, peer): (usize, EdgeId),
        other: &Self,
        common: usize,
    ) -> Option<MitreSide> {
        let section = chain.section_along(self.edge);
        if !walks_to_contacts(&section) {
            return None;
        }
        let lane = |face| {
            world
                .edge(self.edge)
                .lane_in(face)
                .or_else(|| world.edge(peer).lane_in(face))
                .map(|l| l.id())
        };
        let [Some(a), Some(b)] = self.supports.map(lane) else {
            return None;
        };
        let at_end = BlendAtEnd {
            supports: self.supports,
            lanes: [a, b],
            blended: &self.blended,
            section: &section,
            convex: chain.convex,
        };
        let outer = side_way(world, self.edge, k, at_end, along, 1 - common)?;
        let opposite = outer.faces.first()?;
        (*opposite != self.supports[common] && other.supports.contains(opposite)).then_some(MitreSide { common, outer })
    }

    /// Whether the band still has two complete contact Curves on its supports, as a cap requires.
    fn has_cap_contacts(&self) -> bool {
        self.contacts.iter().all(Option::is_some)
            && self.rolls_on.iter().all(Option::is_none)
            && self.passed.iter().all(Vec::is_empty)
            && self.apex.is_none()
    }

    /// Whether the place `t` along the piece, where a contact curve crosses the boundary of its support, lies at the end
    /// `k` (0 at t0, 1 at t1) of its edge or past it. The place is measured on the contact curve and the end is a
    /// vertex: a place before the end is at it where the edge covers no more from there to the vertex than the tolerance
    /// of the vertex and that of the contact curves together.
    ///
    /// # Cost
    /// O(1); before the end by more than the parameter resolution a derivative of the curve of the edge.
    fn is_at_or_past_end(&self, world: &World, k: usize, t: f64) -> bool {
        let edge = world.edge(self.edge);
        let (end, vertex, before) = if k == 0 {
            (edge.t0(), edge.start(), Comparison::Greater)
        } else {
            (edge.t1(), edge.end(), Comparison::Less)
        };
        if compare_parameters(t, end) != before {
            return true;
        }
        vertex.is_some_and(|v| {
            let tol = v.tolerance() + larger_tolerance(self.contact_tolerance(0), self.contact_tolerance(1));
            let joint = edge.curve().parameter_reach(end, tol);
            compare_with_tolerance(t, end, joint) == Comparison::Within
        })
    }

    /// Whether the contact on this side at t belongs to an excursion trimmed by the Face beyond.
    fn trimmed_at(&self, side: usize, beyond: FaceId, t: f64) -> bool {
        self.walls.iter().any(|wall| {
            wall.support == self.supports[side] && wall.beyond == beyond && wall.range.holds(t) == Placement::Within
        })
    }

    /// How far the point `x` of the blend at the place `u` along it lies from the contact curve `side` beyond the
    /// tolerance of that curve: its distance in space from the point of the curve on the cross section at `u`, clamped
    /// to the range of the curve, less that tolerance; negative within it. The nearest point of the curve to second
    /// order, since the contact curves cross the cross sections at right angles up to the fit of the blend. None for a
    /// side without a contact curve.
    ///
    /// # Cost
    /// One evaluation of the contact curve.
    pub fn beyond_contact(&self, side: usize, u: f64, x: Vec3) -> Option<f64> {
        let c = self.contacts[side].as_ref()?;
        let (lo, hi) = self.side_range(side);
        let u = clamp_exact(
            u,
            lo,
            hi,
            "a place on the blend clamped to the range of a contact curve, whose ends are its corners",
        );
        Some(x.dist(c.curve.eval(u)) - c.tolerance())
    }

    /// Certify the fitted strip on the final supporting Face of the side `side` and the actual retained interval, after
    /// all changes of support. The springs of its contact curves are proven over the retained intervals with the curves
    /// ([`TracedPiece::contacts`]); here the wall of the support beside one of them. None for a blend that is not a
    /// fitted curvature strip.
    ///
    /// # Errors
    /// A failed support proof retains the Edge and interval.
    ///
    /// # Cost
    /// One wall check ([`GeometricAlgorithmsCurvatureStrip::verified_support_side`]).
    fn spring_zone(
        &self,
        world: &World,
        side: SupportSide,
    ) -> Option<Result<pm_geometric_algorithms::SpringZone, BlendError>> {
        let (definition, strip, _) = self.blended.curvature()?;
        let i = side.index();
        let wall = world.face(self.supports[i]);
        let support = definition.support_at(i).surface();
        let search = if definition.reframes(i) {
            support.principal_region(Box2::unbounded())
        } else {
            support.domain(wall.uv_box()).range
        };
        let shared = self.supports[0] == self.supports[1]
            && definition.reframes(0) == definition.reframes(1)
            && support == definition.support_at(1 - i).surface();
        let (search, tolerance) = if shared {
            let both = larger_tolerance(self.contact(0).tolerance(), self.contact(1).tolerance());
            (SupportSearch::Shared(search), both)
        } else {
            (SupportSearch::Separate(search), self.contact(i).tolerance())
        };
        let distance = LINEAR_RESOLUTION + wall.largest_edge_tolerance() + tolerance;
        let zone = strip
            .verified_support_side(
                definition,
                side,
                search,
                Range::new(self.range.0, self.range.1),
                pm_numerics::FIT_ACCURACY,
                distance,
            )
            .map_err(|miss| {
                let why = SectionRejection::Departure {
                    side,
                    region: miss.region,
                    bounds: miss.bounds,
                };
                BlendError::NoSection(self.edge, SectionStop::unresolved(miss.region.min.x, why))
            });
        Some(zone)
    }

    /// A search limit for the distance from a contact curve. On a
    /// fitted curvature strip both incident walls contribute a bound
    /// over all stations. Other profiles use the estimated reach of the
    /// touch, the flattest along the chain. The larger of the reach of the second order of the largest radius of the
    /// chain, √(2 · r · tol) ([`second_order_reach`] of the curvature 1/r: the blend leaves a flat support by δ²/(2r)
    /// at the distance δ from the contact curve), and the reach of the section at the reference
    /// ([`pm_geometry::Blended::touch_reach`]), which differs from that of the ball on a conic and on a
    /// curvature-continuous section. The support is taken as flat across the contact curve; one that bends along with
    /// the ball stays nearer to it, over a wider zone. None for a section that crosses its supports (a chamfer): it
    /// leaves them at the first order.
    ///
    /// # Preconditions
    /// `tol` > 0.
    ///
    /// # Cost
    /// O(1).
    pub fn touch_reach(&self, tol: f64) -> Option<f64> {
        if let Some(zones) = self.zones.as_deref() {
            return Some(zones[0].search_reach(tol).larger(zones[1].search_reach(tol)).value());
        }
        let section = self.blended.touch_reach(tol)?;
        Some(larger_exact(
            second_order_reach(1.0 / self.radius, tol),
            section,
            "two reaches of the touch of the section, the larger of which is the flattest; a tie changes nothing",
        ))
    }

    /// Whether the point `x`, on the surface `surface` of the support of `side` at the place `place` of it where that is
    /// given, lies where the blend touches that surface along the contact curve of the side: within the zone of the touch
    /// of the curve over the range of the piece ([`TracedPiece::touch_reach`], the tolerance for a chamfer), at the
    /// place of the curve on the surface ([`SurfaceEval::is_same_place`]). There the blend and the surface lie within
    /// `tol` of each other by the construction of the blend, and the point is the touch. Not at another place of a
    /// surface that meets itself, as the side of a profile twisted onto the side of its neighbour does along its side
    /// edge, where the same point of space lies on the surface at an angle to the blend. Both the contact curve and the
    /// sheet go on beyond the end of the chain, and so does the touch. False for a side without a contact curve.
    ///
    /// # Preconditions
    /// `surface` is the surface of the support of `side`; `place`, where given, is a place of it within `tol` of `x`;
    /// `tol` > 0.
    ///
    /// # Cost
    /// A projection onto the contact curve; with a place two evaluations of the surface.
    pub fn touches_along_contact(
        &self,
        side: usize,
        surface: &Surface,
        (x, place): (Vec3, Option<Vec2>),
        tol: f64,
    ) -> bool {
        let Some(c) = &self.contacts[side] else {
            return false;
        };
        let tol = tol + c.tolerance();
        let (t, distance) = c.curve.project(x, self.range.0, self.range.1);
        if let Some(zones) = self.zones.as_deref() {
            let reach = zones[side].search_reach(tol).value();
            if compare_with_tolerance(distance, reach, tol) == Comparison::Greater {
                return false;
            }
            // The zone only bounds the search. Require a point of the
            // actual strip and the same branch of the supporting Surface.
            let region = self.blended.surface_region(self.range, self.blended.section_range());
            let (_, gap) = self.blended.surface.project(x, region);
            return classify(gap, tol) == Comparison::Within
                && place.is_none_or(|uv| surface.is_same_place(uv, c.on_support.eval(t), distance + tol));
        }
        let zone = self.touch_reach(tol).unwrap_or(0.0);
        let near = match compare_with_tolerance(distance, zone, tol) {
            // Within the tolerance of the rim of the zone the blend lies within it of the surface still: the touch.
            Comparison::Less | Comparison::Within => true,
            Comparison::Greater => false,
        };
        near && place.is_none_or(|uv| surface.is_same_place(uv, c.on_support.eval(t), zone + tol))
    }

    /// Where the point `x` of the blend surface at the parameters `uv` (of the surface), with the tolerance `tol`, lies
    /// relative to the piece: on a curve of its rim where its distance in space from that curve is at most the
    /// tolerance of the curve plus `tol`, the two objects falling together; otherwise inside where it lies between the
    /// cross curves in u and between the contact curves in v, outside elsewhere. The piece is the band of its blend
    /// between them before phase C splits it, so the question needs only its place on the blend. The distance to a
    /// curve of the rim is that to its point on the cross section through the point (a contact curve) or at the same
    /// place v (a cross curve), each clamped to the range of the curve: the nearest point to second order, since both
    /// families of lines cross at right angles on the blend up to its fit. A ring piece has no cross curves, a side
    /// whose contact point is a pole or that ends at an apex no contact curve. At a capped end ([`TracedPiece::caps`])
    /// the rim is the cap edge instead of the cross curve, each contact curve ends at its cap point, and a point inside
    /// lies behind the face of the cap as well ([`PieceCap::side_of`]).
    ///
    /// # Preconditions
    /// `x` is the point of the surface of the blend at `uv`, within the tolerance; `tol` ≥ 0.
    ///
    /// # Cost
    /// Two evaluations of the contact curves, two of the surface at the ends, and six of the curves on the blend.
    pub fn locate(&self, uv: Vec2, x: Vec3, tol: f64) -> PiecePlace {
        let (a, b) = self.range;
        let place = self.blended.place_of(uv, (a + b) / 2.0);
        let at = |u: f64, v: f64| {
            let s = self.blended.on_surface(u, v);
            self.blended.surface.eval(s.x, s.y)
        };
        let mut nearest: Option<(f64, PieceRim)> = None;
        let mut near = |d: f64, rim: PieceRim| {
            let nearer = nearest.is_none_or(|(least, _)| {
                compare_exact(
                    d,
                    least,
                    "distances of a point beyond the curves of the rim, the nearest of which wins; on a tie the first \
                     stays",
                ) == Ordering::Less
            });
            if nearer {
                nearest = Some((d, rim));
            }
        };
        let u = clamp_exact(
            place.x,
            a,
            b,
            "a place on the blend clamped to the range of the piece, whose ends are those of its curves",
        );
        for side in 0..2 {
            if let Some(d) = self.beyond_contact(side, u, x) {
                near(d, PieceRim::Contact(side));
            }
        }
        for (end, cap) in self.caps.iter().enumerate() {
            if let Some(cap) = cap {
                near(cap.distance(x), PieceRim::End(end));
            }
        }
        if !self.is_ring() {
            for (end, ue) in [(0, a), (1, b)] {
                if self.caps[end].is_some() {
                    continue;
                }
                // At a run-out both contact points lie at the shoulder, and their fits in either order.
                let (vl, vr) = (self.rim_place(0, ue), self.rim_place(1, ue));
                let v = clamp_exact(
                    place.y,
                    smaller_exact(
                        vl,
                        vr,
                        "the places of two contact points, the left one below by the invariant",
                    ),
                    larger_exact(
                        vl,
                        vr,
                        "the places of two contact points, the right one above by the invariant",
                    ),
                    "a place on the cross section clamped between its contact points",
                );
                near(x.dist(at(ue, v)) - LINEAR_RESOLUTION, PieceRim::End(end));
            }
        }
        if let Some((d, rim)) = nearest {
            // The distance beyond the tolerance of the nearest curve against `tol`: within it the point lies on the
            // curve, and one nearer than the tolerance of the curve by more than `tol` lies on it all the more.
            match classify(d, tol) {
                Comparison::Less | Comparison::Within => return PiecePlace::OnRim(rim),
                Comparison::Greater => {}
            }
        }
        // The point lies off the rim in space by more than the tolerances, so its parameters lie off those of the rim
        // by far more than their resolution: the sides are decided.
        let between = |lo: f64, t: f64, hi: f64| {
            compare_exact(
                lo,
                t,
                "a place off the rim by more than the tolerances, against the rim",
            ) == Ordering::Less
                && compare_exact(
                    t,
                    hi,
                    "a place off the rim by more than the tolerances, against the rim",
                ) == Ordering::Less
        };
        // A capped piece lies behind the faces of its caps; a point on the surface of one of them off the cap edge lies
        // on another cut of that surface with the blend, beyond the cap.
        let behind_caps = || {
            self.caps.iter().flatten().all(
                |cap| match cap.side_of(&self.blended.surface, x, place.x, cap.tol + tol) {
                    Comparison::Less => true,
                    Comparison::Within | Comparison::Greater => false,
                },
            )
        };
        if (self.is_ring() || between(a, place.x, b))
            && between(self.rim_place(0, place.x), place.y, self.rim_place(1, place.x))
            && behind_caps()
        {
            PiecePlace::Inside
        } else {
            PiecePlace::Outside
        }
    }

    /// The range of u over which the contact curve of `side` bounds the piece: its range, but up to the cap point of
    /// that side at a capped end ([`TracedPiece::caps`]).
    ///
    /// # Cost
    /// O(1).
    pub fn side_range(&self, side: usize) -> (f64, f64) {
        self.contact_ends(side).over(self.range)
    }

    /// The two bounds of the retained contact, wherever a cap has been traced.
    fn contact_ends(&self, side: usize) -> ContactEnds<'_> {
        ContactEnds::of(self.caps.each_ref().map(Option::as_ref), side)
    }

    /// The places where the contact curve of `side` crosses a single Edge of the boundary of its support, over its
    /// range ([`TracedPiece::side_range`]), in the order of the curve: per place the Edge and its parameter there, the
    /// parameter of the contact curve and its point, with the tolerance of both curves. A crossing at a Vertex of the
    /// boundary, where the curve meets two Edges, is none; nor a stretch along an Edge. Empty where the side has no
    /// contact curve.
    ///
    /// # Errors
    /// [`BlendError::IntersectionFailed`] where the crossings of the contact curve with the boundary fail.
    ///
    /// # Cost
    /// The crossings of the contact curve with the loops of its support, and one projection onto an Edge per crossing.
    pub fn edge_crossings(&self, world: &World, side: usize) -> Result<Vec<EdgeCrossing>, BlendError> {
        let Some(contact) = &self.contacts[side] else {
            return Ok(Vec::new());
        };
        let support = self.supports[side];
        let face = world.face(support);
        let (lo, hi) = self.side_range(side);
        let tol = contact.tolerance();
        let crossings = face
            .crossings(&contact.curve, &contact.on_support, lo, hi, tol)
            .map_err(|why| {
                BlendError::IntersectionFailed(BlendCell::Blend(self.edge), super::SewPartner::Face(support), why)
            })?;
        Ok(crossings
            .iter()
            .filter(|c| same_parameter(c.t0, c.t1))
            .filter_map(|c| {
                let mut edges = c.lanes.iter().map(|span| face.lane_at(span.lane).edge().id());
                let edge = edges.next()?;
                if edges.any(|other| other != edge) {
                    return None;
                }
                let position = contact.curve.eval(c.t0);
                let e = world.edge(edge);
                let (t, _) = e.curve().project(position, e.t0(), e.t1());
                Some(EdgeCrossing {
                    edge,
                    t,
                    u: c.t0,
                    position,
                    tol: larger_tolerance(floored_tolerance(tol), e.tolerance()),
                })
            })
            .collect())
    }

    /// The direction of length 1 on the blend at the point `x` of the contact curve of `side` (at the parameters `uv`
    /// of its surface) across that curve into the band of the piece: in the tangent plane of the blend, perpendicular
    /// to the contact curve, towards the contact point of the other side at the same place along the edge. None where
    /// the tangent of the contact curve lies along the normal there or the other contact point lies along the contact
    /// curve within its tolerance, which a band between two contact curves has nowhere.
    ///
    /// # Preconditions
    /// The side has a contact curve; `x` lies on it within its tolerance, at `uv` on the surface of the blend.
    ///
    /// # Cost
    /// The tangent of the contact curve, the normal of the blend and the other contact point, one evaluation each.
    pub fn across_into_band(&self, side: usize, uv: Vec2, x: Vec3) -> Option<Vec3> {
        let (a, b) = self.range;
        let u = clamp_exact(
            self.blended.place_of(uv, (a + b) / 2.0).x,
            a,
            b,
            "a place on the blend clamped to the range of the piece, whose ends are those of its curves",
        );
        let contact = self.contact(side);
        let across = self
            .blended
            .surface
            .normal(uv.x, uv.y)
            .cross(contact.curve.derivative(u))
            .normalized()?;
        match classify(across.dot(self.contact_point(1 - side, u) - x), contact.tolerance()) {
            Comparison::Greater => Some(across),
            Comparison::Less => Some(-across),
            Comparison::Within => None,
        }
    }

    /// Whether the piece is a ring, closed on itself along its edge: its range covers a period of its blend along
    /// the edge ([`Blended::u_period`], [`covers_period`]), and it has no cross curves.
    pub fn is_ring(&self) -> bool {
        self.blended
            .u_period()
            .is_some_and(|p| covers_period(self.range.0, self.range.1, p))
    }

    /// The range in the parameters of its surface that holds the band of the piece between its contact curves over
    /// its range ([`band_region`]); on a side whose contact point is a pole, or that ends at an apex, the line of that
    /// point on the blend instead.
    pub fn band(&self) -> Box2 {
        self.band_over(self.range)
    }

    /// The band over a subrange of the traced contacts, including any part under an oblique end.
    fn band_over(&self, range: (f64, f64)) -> Box2 {
        let [left, right] = self.rims_on_blend();
        band_region(&self.blended, [&left, &right], range)
    }

    /// The smallest range in the parameters of its surface that holds the band of the piece, without the margin of
    /// [`TracedPiece::band`] ([`tight_band_region`]): every point inside the piece or on its rim lies in it.
    ///
    /// # Cost
    /// That of [`TracedPiece::band`].
    pub fn tight_band(&self) -> Box2 {
        let [left, right] = self.rims_on_blend();
        tight_band_region(&self.blended, [&left, &right], self.range)
    }

    /// Prove clearance on the untrimmed band by bounding its rational
    /// pieces, or on one section under a motion preserving signed distance
    /// to the wall, or on the ball of a section where every section lies on
    /// that ball (a ball that stands still, [`Blended::standing_ball`]). A
    /// failed bound establishes nothing about the trim.
    /// For a folded rolling Edge the
    /// motion carries the whole circular Edge along itself. Test invariance
    /// on the wall incident on that circle as for a direct support.
    ///
    /// # Preconditions
    /// `index` locates `wall` in the two supports of this piece and
    /// `level` is the signed distance to its Surface.
    ///
    /// # Cost
    /// One level per rational piece and its subdivisions on a fitted band.
    /// Under symmetry, constant work when the enclosing ball suffices,
    /// one Curve proof on a section otherwise.
    pub(super) fn whole_clearance(
        &self,
        index: usize,
        wall: FaceRef<'_>,
        level: pm_geometry::Implicit<'_>,
        minimum: f64,
    ) -> bool {
        let side = super::sheet::centre_side(wall.facing(), self.convex);
        let Some(motion) = self.blended.symmetry else {
            return self
                .blended
                .procedural()
                .is_some_and(|fit| fit.clearance_spans(self.tight_band(), level, side, minimum).is_ok());
        };
        let on_wall = match self.rolls_on[index] {
            None => motion,
            Some(edge) => Symmetry::of(wall.world().edge(edge).curve())
                .expect("a folded rolling Edge is a circle about the axis of the motion"),
        };
        // What holds on the reference section holds on every section where the motion carries it there and keeps the
        // distance to the wall; what holds on the ball of the reference section holds on every section where all lie
        // on that ball.
        let carried = self.blended.carried_by_symmetry() && wall.surface().invariant_under(&on_wall);
        let one_ball = self.blended.standing_ball().is_some();
        if !carried && !one_ball {
            return false;
        }
        if let Some(radius) = self.blended.radius() {
            // Signed distance is 1-Lipschitz. The whole circle lies in
            // the closed ball about the reference centre.
            let p = self.blended.reference_centre();
            let gap = level.signed_distance_of(Range::coordinates_of(p)).scaled(side.sign());
            let lower = gap.minus(Range::point(radius)).lo();
            if compare_exact(lower, minimum, "a lower bound on every clearance in the ball") != std::cmp::Ordering::Less
            {
                return true;
            }
        }
        if !carried {
            return false;
        }
        let u = (self.range.0 + self.range.1) / 2.0;
        let v = (self.rim_place(0, u), self.rim_place(1, u));
        self.blended
            .cross_curve(u)
            .proves_clearance(Range::new(v.0, v.1), level, side, minimum)
    }

    /// The range in the parameters of its surface in which a cut of the piece is traced from an event: its tight band
    /// ([`TracedPiece::tight_band`]) widened across the blend by the share of its width that twice the largest local
    /// tolerance takes of the width of its strip ([`widened_band_region`]). An event on a contact curve lies on the
    /// rim of the tight band, within its tolerance on either side of it; with that room it lies inside the range, and
    /// the cut is traced from it into the piece and no farther beyond the rim than the room.
    ///
    /// # Cost
    /// That of [`TracedPiece::band`].
    pub fn traced_band(&self) -> Box2 {
        let [left, right] = self.rims_on_blend();
        widened_band_region(
            &self.blended,
            [&left, &right],
            self.range,
            2.0 * MAX_LOCAL_TOL / self.width,
        )
    }

    /// The tight band of the piece in [`BAND_PARTS`] parts along its edge, each the smallest range in the parameters of
    /// its surface that holds the band over its part of the range of the piece ([`tight_band_region`]). Together they
    /// hold every point inside the piece or on its rim, as [`TracedPiece::tight_band`] does, and less of the blend
    /// beside the band where it swings across the blend along the edge: what the piece asks about in a cut with
    /// another ([`pm_geometric_algorithms::Hints::asked`]).
    ///
    /// # Cost
    /// [`BAND_PARTS`] times that of [`TracedPiece::tight_band`].
    pub fn tight_band_parts(&self) -> Vec<Box2> {
        let [left, right] = self.rims_on_blend();
        let bounds: Vec<f64> = part_bounds(self.range.0, self.range.1, BAND_PARTS).collect();
        bounds
            .windows(2)
            .map(|w| tight_band_region(&self.blended, [&left, &right], (w[0], w[1])))
            .collect()
    }

    /// The rims of the band along the edge on the surface of its blend, left and right: the contact curve of a side, or
    /// the line of the place of its point where it has none (a pole, an apex).
    fn rims_on_blend(&self) -> [PCurve; 2] {
        [0, 1].map(|side| match &self.contacts[side] {
            Some(c) => c.on_blend.clone(),
            None => {
                let v = self.point_place(side);
                let origin = self.blended.on_surface(0.0, v);
                PCurve::Line2(Line2::new(origin, self.blended.on_surface(1.0, v) - origin))
            }
        })
    }

    /// Whether the band in `box_on_band` leaves a common Vertex strictly away from the entire Face.
    /// Only a procedural band uses the guide parameter and the place across the section directly. Both
    /// rims must close at the same place there. An inward direction of the Face supplies a separating
    /// plane only if the whole trimmed Surface lies on its inward side.
    pub(super) fn leaves_face(&self, face: FaceRef<'_>, box_on_band: Box2, tol: f64) -> bool {
        if self.blended.procedural().is_none() {
            return false;
        }
        let edge = face.world().edge(self.edge);
        let (a, b) = (box_on_band.min.x, box_on_band.max.x);
        let (tip, vertex, sign) = if same_parameter(a, self.range.0) && same_parameter(a, edge.t0()) {
            (self.range.0, edge.start(), 1.0)
        } else if same_parameter(b, self.range.1) && same_parameter(b, edge.t1()) {
            (self.range.1, edge.end(), -1.0)
        } else {
            return false;
        };
        let Some(vertex) = vertex else { return false };
        if compare_parameters(a, self.range.0) == Comparison::Less
            || compare_parameters(b, self.range.1) == Comparison::Greater
        {
            return false;
        }
        let [left, right] = self.rims_on_blend();
        if !same_parameter(left.eval(tip).y, right.eval(tip).y)
            || !self.contact_point(0, tip).coincides(vertex.point(), tol)
        {
            return false;
        }
        let region = tight_band_region(&self.blended, [&left, &right], (a, b));
        let surface = &self.blended.surface;
        let (Some(slope), Some([uu, uv, _]), Some(l), Some(r)) = (
            surface.derivative_bounds(region),
            surface.second_partial_bounds(region, None),
            left.derivative_bound(a, b),
            right.derivative_bound(a, b),
        ) else {
            return false;
        };
        // At each fixed fraction across a section, v' is a convex combination of the rim rates.
        // Bound S_u about the centre by S_uu and S_uv, then add the bound of S_v v'.
        let radius = (region.max - region.min) * 0.5;
        let variation = uu.value() * radius.x + uv.value() * radius.y;
        let rate = larger_exact(
            l.y,
            r.y,
            "the larger bound covers both rims and every fraction between them",
        );
        let center = region.center();
        let along = surface.derivatives(center.x, center.y, 1).at(1, 0) * sign;
        face.lanes().any(|lane| {
            if lane.start_vertex().is_none_or(|v| v.id() != vertex.id()) {
                return false;
            }
            let edge = lane.edge();
            let start = lane.direction().ordered(edge.t0(), edge.t1()).0;
            let Some(n) = lane.inward(start).normalized() else {
                return false;
            };
            let distance = face.surface().extent_along(face.uv_box(), n).0 - n.dot(vertex.point());
            classify(distance, tol) == Comparison::Within
                && classify((along.dot(n) + variation + slope.y * rate) * (b - a), tol) == Comparison::Less
        })
    }

    /// The range of u over which the piece lies beside its blended edge, as far as it reaches: that of the edge, or
    /// the range of the piece itself on a ring edge, which closes over a period from any parameter and has no end (a
    /// piece of an opened ring reaches past the end of the range of the edge, [`open_ring`]).
    pub fn edge_range(&self, world: &World) -> (f64, f64) {
        let e = world.edge(self.edge);
        if e.is_ring() { self.range } else { (e.t0(), e.t1()) }
    }

    /// Moves the piece to `range` of its blend, with its contact curves over it where a side has one.
    ///
    /// # Errors
    /// [`BlendError::CannotExtend`] where the blend surface ends before the range or a contact curve cannot be fitted
    /// over it.
    ///
    /// # Cost
    /// The domain of the blend surface over the range and the fits of the contact curves.
    pub fn refit(&mut self, range: (f64, f64)) -> Result<(), BlendError> {
        if let Some((limit, _)) = self.blended.ends_within(range).into_iter().flatten().next() {
            return Err(BlendError::CannotExtend(ExtendTarget::Edge(self.edge), limit));
        }
        self.range = range;
        for (side, slot) in [SupportSide::Left, SupportSide::Right]
            .into_iter()
            .zip(self.contacts.iter_mut())
        {
            if slot.is_some() {
                *slot =
                    Some(self.blended.contact(side, range.0, range.1).map_err(|_| {
                        BlendError::CannotExtend(ExtendTarget::Edge(self.edge), DomainLimit::NoSection)
                    })?);
            }
        }
        Ok(())
    }

    /// Whether a cap leaves both contacts a positive length up to the opposite cap or station.
    /// Two caps must also be disjoint.
    ///
    /// # Errors
    /// [`BlendError::IntersectionFailed`] if the cuts cannot be intersected.
    fn room_for_cap(
        &self,
        cap: &PieceCap,
        k: usize,
        other: Option<&PieceCap>,
        end: PieceEnd,
    ) -> Result<bool, BlendError> {
        let (far, order) = if k == 0 {
            (self.range.1, Comparison::Less)
        } else {
            (self.range.0, Comparison::Greater)
        };
        let Some(other) = other else {
            let at_joint = matches!(end, PieceEnd::Joint(..)) && cap.rim_end_at(far).is_some();
            return Ok(at_joint || compare_parameters(cap.inner, far) == order);
        };
        let crossing = cap.crosses(other).map_err(|why| {
            let cell = BlendCell::Blend(self.edge);
            BlendError::IntersectionFailed(cell, super::SewPartner::Sheet(cell), why)
        })?;
        Ok(!crossing && (0..2).all(|s| compare_parameters(cap.places[s], other.places[s]) == order))
    }

    /// Ends the piece at `range` of its blend, as its caps bound it, within its blend surface: the reach of a cap is
    /// its farthest place with a margin of one step between its samples, and beyond the end of the blend surface
    /// (where a band that closes on itself ends, [`Blended::ends_within`]) the margin covers nothing, so the piece ends
    /// there. Its contact curves cover the range where it lies within the one they were fitted over; where an end lies
    /// beyond that, farther than the parameter resolution (within which a curve is evaluated as at its end), they are
    /// fitted over the range ([`Self::refit`]): a cap traced in the strip grown beyond the band of the piece may reach
    /// past its range, and the piece reaches as far as its cap.
    ///
    /// # Errors
    /// Those of [`Self::refit`] where the contact curves are fitted again.
    ///
    /// # Cost
    /// The domain of the blend surface over `range`; the fits of [`Self::refit`] where the range grows.
    pub fn end_at(&mut self, range: (f64, f64)) -> Result<(), BlendError> {
        let [lo, hi] = self.blended.ends_within(range);
        let range = (lo.map_or(range.0, |(_, at)| at), hi.map_or(range.1, |(_, at)| at));
        let beyond = compare_parameters(range.0, self.range.0) == Comparison::Less
            || compare_parameters(range.1, self.range.1) == Comparison::Greater;
        if beyond {
            return self.refit(range);
        }
        self.range = range;
        Ok(())
    }

    /// Whether the part of the piece between the parameters `a` and `b` is not certainly longer than the minimum size:
    /// one of its contact curves is not, its length between both against [`MIN_FEATURE_FACTOR`] times its tolerance,
    /// three-valued with that tolerance (`Within` is not certainly longer). An Edge of the result, as the contact curve
    /// of the part becomes, shorter than that is refused by the check of the Body. The chord between both points, a
    /// lower bound of the length, decides where it is certainly longer; the length of the curve is asked only where
    /// it is not, so that changes far apart cost two evaluations. A contact curve whose length does not converge
    /// says nothing, and a side without a contact curve (a pole) has none to ask.
    ///
    /// # Preconditions
    /// `a` and `b` lie in the range of the piece.
    ///
    /// # Cost
    /// Two evaluations of a curve per side, and for a side whose chord is not certainly longer its length: closed form
    /// on a line and a circle, a quadrature on a fit.
    pub fn is_within_minimum_size(&self, a: f64, b: f64) -> bool {
        let (lo, hi) = (
            smaller_exact(
                a,
                b,
                "the ends of a part in either order, ordered for its length; a tie changes nothing",
            ),
            larger_exact(
                a,
                b,
                "the ends of a part in either order, ordered for its length; a tie changes nothing",
            ),
        );
        self.contacts
            .iter()
            .flatten()
            .any(|contact| short_contact(contact, lo, hi))
    }

    /// The contact curve `side`.
    ///
    /// # Preconditions
    /// The side has a contact curve: its contact point is no pole, and the band does not end at an apex there.
    pub fn contact(&self, side: usize) -> &ContactCurve {
        self.contacts[side]
            .as_ref()
            .expect("only a side whose contact point is a pole, or that ends at an apex, has no contact curve")
    }

    /// The way of the contact point of the side `side` over the piece.
    ///
    /// # Preconditions
    /// As for [`Self::contact`].
    fn contact_on(&self, side: usize) -> ContactOn<'_> {
        ContactOn {
            support: self.supports[side],
            curve: &self.contact(side).curve,
            range: self.range,
            width: self.width,
        }
    }

    /// Whether the side `side` has a contact point at u ([`Self::contact_point`]): false beyond an end of the data of
    /// its contact curve, where no section of the blend stands.
    ///
    /// # Cost
    /// O(1).
    pub fn has_contact_at(&self, side: usize, u: f64) -> bool {
        self.contacts[side].as_ref().is_none_or(|c| c.curve.evaluated_at(u))
    }

    /// The contact point of the side `side` at u: on its contact curve, or the pole; at an apex, where the band ends
    /// on that side, the apex.
    ///
    /// # Preconditions
    /// The side has one at u ([`Self::has_contact_at`]).
    pub fn contact_point(&self, side: usize, u: f64) -> Vec3 {
        match (&self.contacts[side], self.apex_on(side)) {
            (Some(c), _) => c.curve.eval(u),
            (None, Some(apex)) => apex.position,
            (None, None) => self.blended.contact_ref[side].position,
        }
    }

    /// The apex of the piece if its band ends there on the side `side` ([`TracedPiece::apex`]).
    pub fn apex_on(&self, side: usize) -> Option<BandApex> {
        self.apex.filter(|a| a.side.index() == side)
    }

    /// The place across the section at `u` of the contact or its limit at a pole or an apex.
    pub(super) fn rim_place(&self, side: usize, u: f64) -> f64 {
        match &self.contacts[side] {
            Some(c) => self.blended.place_of(c.on_blend.eval(u), u).y,
            None => self.point_place(side),
        }
    }

    /// The place v on the cross sections of the rim of a side without a contact curve, a point: the apex where the band
    /// ends there, otherwise the pole.
    ///
    /// # Preconditions
    /// The side has no contact curve.
    pub fn point_place(&self, side: usize) -> f64 {
        assert!(
            self.contacts[side].is_none(),
            "only a side without a contact curve has its rim in a point"
        );
        match self.apex_on(side) {
            Some(apex) => apex.v,
            None => [self.blended.contact_places().0, self.blended.contact_places().1][side],
        }
    }

    /// How far the contact point of the side `side` may lie off its place: the tolerance of its contact curve, the
    /// linear resolution at a pole, where the blend meets its support in a point known in closed form.
    pub fn contact_tolerance(&self, side: usize) -> f64 {
        self.contacts[side]
            .as_ref()
            .map_or(LINEAR_RESOLUTION, ContactCurve::tolerance)
    }

    /// The rim crossed beside a joint and the ridge to continue, if any. The two supports
    /// beside the wall meet only at the guide Vertex. Both pieces must reach the same
    /// opposite contact, either on one tangent wall or on a ridge between two walls.
    ///
    /// # Preconditions
    /// The pieces meet at ends `k` and `h`, each 0 at the start or 1 at the end.
    ///
    /// # Cost
    /// A walk over the Edges at the guide Vertex and one projection on a continuation.
    fn wall_at_joint(
        &self,
        world: &World,
        k: usize,
        (peer, h): (&Self, usize),
        along: &Continuations,
    ) -> Option<(EdgeId, Option<Pierced>)> {
        if self.edge == peer.edge
            || self.apex.is_some()
            || peer.apex.is_some()
            || self.rolls_on != [None; 2]
            || peer.rolls_on != [None; 2]
        {
            return None;
        }
        let peer_side = |s: usize| if h == k { 1 - s } else { s };
        let common = (0..2).find(|&s| self.supports[s] == peer.supports[peer_side(s)])?;
        let sides = [self.supports[1 - common], peer.supports[peer_side(1 - common)]];
        if sides[0] == sides[1] {
            return None;
        }
        let end = |piece: &Self, index: usize| {
            let guide = world.edge(piece.edge);
            let u = [piece.range.0, piece.range.1][index];
            let (station, vertex) = if index == 0 {
                (guide.t0(), guide.start())
            } else {
                (guide.t1(), guide.end())
            };
            same_parameter(u, station).then_some((vertex?.id(), u))
        };
        let (v, t) = end(self, k)?;
        let (w, u) = end(peer, h)?;
        if v != w {
            return None;
        }
        let vertex = world.vertex(v);
        let rim = |f| {
            let mut candidates = vertex
                .edges()
                .filter(|e| e.id() != self.edge && e.id() != peer.edge && e.lane_in(f).is_some());
            let e = candidates.next()?;
            if candidates.next().is_some() {
                return None;
            }
            let wall = e.faces().find(|g| g.id() != f)?.id();
            Some((e.id(), wall))
        };
        let (crossed, a) = rim(sides[0])?;
        let (other, b) = rim(sides[1])?;
        if crossed == other || [a, b].iter().any(|f| sides.contains(f) || *f == self.supports[common]) {
            return None;
        }
        let p = self.contact_point(common, t);
        let q = peer.contact_point(peer_side(common), u);
        let target = (p + q) * 0.5;
        let reach = vertex.point().dist(target);
        let meets = |position, tol: f64| {
            p.coincides(position, tol + self.contact_tolerance(common))
                && q.coincides(position, tol + peer.contact_tolerance(peer_side(common)))
        };
        if a == b {
            let face = world.face(a);
            let surface = face.surface();
            let uv = surface.project(target, surface.grown_range(face.uv_box(), reach)).0;
            let tol = face.largest_edge_tolerance();
            if !meets(face.point(uv), tol)
                || target.coincides(vertex.point(), vertex.tolerance() + tol)
                || face.try_classify(uv) != Some(Containment::Outside)
            {
                return None;
            }
            let support = world.face(self.supports[common]);
            let normal = support.normal(self.contact_at_end(common, k).1);
            return normal
                .is_same_direction_within(face.normal(uv), reach, tol)
                .then_some((crossed, None));
        }
        let mut ridges = vertex
            .edges()
            .filter(|e| e.lane_in(a).is_some() && e.lane_in(b).is_some());
        let x = ridges.next()?;
        if ridges.next().is_some() || x.is_ring() {
            return None;
        }

        let at_start = x.start()?.id() == v;
        let s_v = if at_start { x.t0() } else { x.t1() };
        let length = BLEND_EXTENSION_LIMIT * reach;
        if target.coincides(vertex.point(), vertex.tolerance() + x.tolerance()) {
            return None;
        }
        let beyond = beyond_vertex(x, s_v, length, at_start, along)?;
        let (s, _) = beyond.curve.project(target, beyond.range.0, beyond.range.1);
        let position = beyond.curve.eval(s);
        let tol = floored_tolerance(x.tolerance());
        if !meets(position, tol) || position.coincides(vertex.point(), tol + vertex.tolerance()) {
            return None;
        }
        Some((
            crossed,
            Some(Pierced {
                edge: x.id(),
                s_v,
                s,
                curve: beyond.curve,
                beyond_data: beyond.across,
                position,
                tol,
                on: CornerOn::Nothing,
            }),
        ))
    }

    /// The support `side` and the place of the contact point on it at the end `k` (0 the start, 1 the end) of the
    /// range: where the piece meets the next of its chain at a joint ([`support_change`]).
    ///
    /// # Preconditions
    /// The band does not end at an apex on the side, where it touches the support nowhere.
    pub fn contact_at_end(&self, side: usize, k: usize) -> (FaceId, Vec2) {
        assert!(
            self.apex_on(side).is_none(),
            "a side that ends at an apex has no contact point on its support"
        );
        let u = if k == 0 { self.range.0 } else { self.range.1 };
        let place = match &self.contacts[side] {
            Some(c) => c.on_support.eval(u),
            None => self.blended.contact_ref[side].uv,
        };
        (self.supports[side], place)
    }
}

/// The result of phase B: the sheet and its pieces.
///
/// Invariant: the sheet lists the bands of selected Edges, the corner ridges,
/// the spherical Faces and finally the end Faces. Established by [`trace`].
pub(super) struct Traced {
    /// The sheet: pieces, curves, corners.
    pub sheet: Sheet,
    /// The oriented uses and verified continuations in the order of the Curves of the sheet.
    pub rims: Vec<RimUses>,
    /// Per piece of the sheet that is a blend, in the same order.
    pub pieces: Vec<TracedPiece>,
    /// Per piece what lies at the start and the end of its range.
    pub ends: Vec<[PieceEnd; 2]>,
    /// First rejection before an extension of the sheet or a change to the path of a contact.
    /// If sewing fails, this error identifies the original contact.
    pub first_rejection: Option<BlendError>,
    /// Limits encountered while continuing the ends, keyed by selected Edge and end.
    bounded: ReachLimits,
    /// Per spherical Face, in the order of the sheet after any ridges.
    pub corners: Vec<SphereCorner>,
    /// Per end face, in the order of the pieces of the sheet after the corner faces.
    pub end_faces: Vec<EndFace>,
    /// The corners of the sheet inside a piece, each with that piece (index of the piece, index of the corner),
    /// ascending: the far ends of the continuations of edges that leave a vertex in the strip of a notch and pierce
    /// the piece ([`Builder::grow_beyond`]). Like the corners of its rim, they lie on the piece and are hints of its
    /// cuts.
    pub inner: Vec<(usize, usize)>,
}

impl Traced {
    /// One splice per section with its anchors on different Faces of a
    /// common oriented wall. A cap carries the splice of its walk. At an
    /// excursion in the middle of a run the two strip rims meet at the
    /// same Vertex, just as at a cap.
    ///
    /// # Errors
    /// An overlapping splice or a separate attachment to the Face that
    /// would be removed leaves the wall unclosed.
    ///
    /// # Cost
    /// Linear in rim uses plus the incident Lanes of candidate walls.
    /// Each splice needs a check of the attached Faces of the sheet.
    pub(super) fn united_walls(&self, world: &World) -> Result<Vec<UnitedFaces>, BlendError> {
        let mut walls = Vec::new();
        for (piece, band) in self.pieces.iter().zip(&self.sheet.pieces) {
            walls.extend(piece.caps.iter().flatten().filter_map(|cap| cap.unites));
            for rim in &band.loops {
                let anchors = rim
                    .iter()
                    .enumerate()
                    .filter(|(_, l)| self.sheet.curves[l.curve].kind.on_support());
                for ((i, a), (j, b)) in anchors.clone().zip(anchors.cycle().skip(1)) {
                    let left = self.wall_exit(world, piece, a, &rim[(i + 1) % rim.len()], false);
                    let right = self.wall_exit(world, piece, b, &rim[(j + rim.len() - 1) % rim.len()], true);
                    if let (Some((v, f)), Some((w, g))) = (left, right)
                        && v == w
                        && let Some(join) = UnitedFaces::at(world, v, [f, g])
                    {
                        walls.push(join);
                    }
                }
            }
        }
        let mut joined = BTreeSet::new();
        for u in &walls {
            if !joined.insert(u.keep)
                || !joined.insert(u.with)
                || self.sheet.supports.binary_search(&u.with).is_ok()
                || self.sheet.curves.iter().any(|c| c.kind.lies_on_any(world, &[u.with]))
                || self.end_faces.iter().any(|end| match end.attachment {
                    EndAttachment::Wall { face, .. } => face == u.with,
                    EndAttachment::Section(faces) => faces.contains(&Some(u.with)),
                })
            {
                return Err(BlendError::Unclosed(u.with, None));
            }
        }
        Ok(walls)
    }

    /// Trace the exposed strip from the contact to the Vertex on departure
    /// and back from it on return, in sheet Lane order. The wall across
    /// that strip has to continue in the sector occupied by the band.
    ///
    /// # Cost
    /// Two incident Lanes and a local convexity test at a crossing.
    fn wall_exit(
        &self,
        world: &World,
        piece: &TracedPiece,
        contact: &SheetUse,
        beyond: &SheetUse,
        returning: bool,
    ) -> Option<(VertexId, FaceId)> {
        let SheetCurveKind::Off(support, _) = self.sheet.curves[beyond.curve].kind else {
            return None;
        };
        let curve = &self.sheet.curves[contact.curve];
        let (start, end) = contact.direction.ordered(curve.start, curve.end);
        let at = if returning { start } else { end }?;
        let CornerOn::Edge(e, _) = self.sheet.corners[at].on else {
            return None;
        };
        let edge = world.edge(e);
        let lane = edge.lane_in(support)?;
        let (beside, v) = if returning {
            (lane.previous(), lane.start_vertex()?)
        } else {
            (lane.next(), lane.end_vertex()?)
        };
        let wall = lane.partner()?.face();
        (beside.edge().id() == piece.edge && growing_band(edge) == Some(piece.convex)).then_some((v.id(), wall.id()))
    }

    /// The reason the continuation stopped at this end of a band, if bounded.
    pub(super) fn limit(&self, edge: EdgeId, k: usize) -> Option<BlendError> {
        self.bounded
            .get(&(edge, k))
            .map(|&limit| BlendError::CannotExtend(ExtendTarget::Edge(edge), limit))
    }

    /// The blend whose strips the rims of the piece `p` of the sheet bound: the piece itself for a blend, the blend it
    /// closes for an end Face. A corner has no selected Edge of its own.
    ///
    /// # Preconditions
    /// `p` is a piece of the sheet.
    pub fn blend_of(&self, p: usize) -> Option<usize> {
        let blends = self.pieces.len();
        let corners = self.sheet.pieces.len() - self.end_faces.len();
        assert!(p < self.sheet.pieces.len(), "the piece {p} is a piece of the sheet");
        if p < blends {
            Some(p)
        } else if p < corners {
            None
        } else {
            Some(self.end_faces[p - corners].piece)
        }
    }

    /// The end face that the piece `p` of the sheet is, if it is one.
    pub fn end_face(&self, p: usize) -> Option<&EndFace> {
        p.checked_sub(self.sheet.pieces.len() - self.end_faces.len())
            .map(|e| &self.end_faces[e])
    }

    /// The failure of the round if this sheet cannot be verified or sewn, where one says more than that of the step that
    /// fails: an end Face that stands in front of a wall ([`EndFace::refusal`]), before the first rejection of the trace
    /// ([`Self::first_rejection`]).
    ///
    /// # Cost
    /// O(end Faces).
    pub fn known_failure(&self) -> Option<BlendError> {
        let refused = self.end_faces.iter().find_map(EndFace::refusal);
        refused.or_else(|| self.first_rejection.clone())
    }
}

impl SphereCorner {
    /// The point where the sphere touches `face`.
    ///
    /// # Preconditions
    /// The face is a support of a blend that ends at the corner.
    pub fn touch(&self, face: FaceId) -> Vec3 {
        self.touch_on(face)
            .expect("the sphere touches every support of the blends at its corner")
    }

    /// The point where the sphere touches `face`, empty where it touches other faces only: a piece of a blend that went
    /// over to another face on its way to the corner does not reach it on the support the corner was found with.
    ///
    /// # Cost
    /// The faces the sphere touches.
    pub fn touch_on(&self, face: FaceId) -> Option<Vec3> {
        self.touches.iter().find(|&&(f, _)| f == face).map(|&(_, p)| p)
    }
}

/// An end Face with the attachment traced for it. A section at the chain Vertex can grow a neighbouring Face.
/// A section across a wall exit takes the specified stretch of the wall boundary. Established in phase B.
#[derive(Clone, Copy, Debug)]
pub(super) struct EndFace {
    /// The index of the piece it closes.
    pub piece: usize,
    /// How this end Face meets the Body.
    pub attachment: EndAttachment,
    /// The Faces that close the band around the Vertex of its section ([`Builder::wall_beyond`]). It is wrong there in a
    /// finished Body. The sheet may hold it all the same: the sewing cuts it away with what lies behind a wall that
    /// crosses the band before it, and a later round of the same blend can take it.
    pub wall_beyond: Option<WallBeyond>,
}

impl EndFace {
    /// The failure of a blend whose finished Body holds this end Face, where a wall lies beyond it.
    pub fn refusal(&self) -> Option<BlendError> {
        let wall = self.wall_beyond?;
        Some(BlendError::WallBeyondEnd(wall.vertex, wall.face, wall.contacts))
    }
}

/// The uses of the old boundary assigned to an end Face, before splitting the sheet Curves.
#[derive(Clone, Copy, Debug)]
pub(super) enum EndAttachment {
    /// Faces beyond the two rims in the section plane, the first still bordering the retained end grows over it.
    Section([Option<FaceId>; 2]),
    /// The end Face replaces the Lane of the wall on this sheet Curve. The opposite Lane stays.
    Wall { face: FaceId, rim: usize },
}

/// The meetings of B6: per piece and side the places on its contact curve where the contact curve of another piece
/// meets it.
type Meets = BTreeMap<(usize, usize), Vec<Meeting>>;

/// Per blended edge and vertex where its chain ends at a cap of its own, the end of the edge there (0 at t0, 1 at t1)
/// and the cap ([`cap_points`]).
type CapEnds = BTreeMap<(EdgeId, VertexId), (usize, CapEnd)>;

/// Per blended edge and end (0 at t0, 1 at t1), why its blend ends before the reach there ([`Builder::bounded`]).
type ReachLimits = BTreeMap<(EdgeId, usize), DomainLimit>;

/// Blended edges, each with an edge at the foot of a wall that ends its chain ([`Builder::wall_feet`]).
type WallFeet = BTreeSet<(EdgeId, EdgeId)>;

/// The walls at the open ends of the chains of a round, asked where a contact curve would roll along the foot of one
/// ([`EndWalls::at`]). Views of what [`trace`] established before it traced the pieces.
struct EndWalls<'a> {
    world: &'a World,
    chains: &'a [Chain],
    /// The blended edges with their chains.
    edges: &'a [(usize, EdgeId)],
    /// The blend of each of these edges.
    blends: &'a [EdgeBlended],
    /// The faces of all blended edges.
    supports: &'a BTreeSet<FaceId>,
    /// The ends with a cap of their own.
    caps: &'a CapEnds,
    along: &'a Continuations,
}

impl EndWalls<'_> {
    /// The way over the faces at the end `k` of the blended `edge` at its vertex `v`, an open end of its chain: that of
    /// the cap where the end has one. Beside an edge that is blended too, in this round or a later one, no cap is
    /// built; the sheet reaches beyond the end and the faces there cut it, but the way over them is the same. None
    /// where the way does not close or a face of it supports a blend of the round.
    ///
    /// # Preconditions
    /// `edge` is one of the blended edges.
    ///
    /// # Cost
    /// A lookup for an end with a cap, otherwise that of [`cap_points`].
    fn at(&self, edge: EdgeId, v: VertexId, k: usize) -> Option<Cow<'_, CapEnd>> {
        if let Some((_, cap)) = self.caps.get(&(edge, v)) {
            return Some(Cow::Borrowed(cap));
        }
        let i = self.edges.iter().position(|&(_, e)| e == edge)?;
        let chain = &self.chains[self.edges[i].0];
        let section = chain.section_along(edge);
        cap_points(
            self.world,
            edge,
            k,
            (&self.blends[i], &section, chain.convex),
            self.along,
        )
        .filter(|cap| cap.faces.iter().all(|f| !self.supports.contains(f)))
        .map(Cow::Owned)
    }
}

/// Candidate caps by piece and end. Only a complete set that passes the checks of the band takes effect.
type PieceCaps = BTreeMap<(usize, usize), PieceCap>;

/// The two cap points on one contact Curve. Each point replaces the corresponding end of the chain
/// on that side. Established by `of` for both candidate caps and caps of the completed piece. A pair
/// in reverse order leaves no retained contact and cannot be accepted by the cap check.
struct ContactEnds<'a>([Option<(&'a CapPoint, f64)>; 2]);

impl<'a> ContactEnds<'a> {
    /// Takes the point and its place on the same side of both caps.
    fn of(caps: [Option<&'a PieceCap>; 2], side: usize) -> Self {
        Self(caps.map(|end| end.map(|cap| (&cap.points[side], cap.places[side]))))
    }

    /// The range on the contact Curve. Each uncapped end keeps the limit given by `range`.
    fn over(&self, range: (f64, f64)) -> (f64, f64) {
        (self.0[0].map_or(range.0, |p| p.1), self.0[1].map_or(range.1, |p| p.1))
    }

    /// Whether a crossing has a part on the retained contact away from either cap point. A run
    /// along an Edge into the retained interval stays, a hit at the cap point is the end itself.
    fn retains(&self, contact: &ContactCurve, range: (f64, f64), crossing: &Crossing) -> bool {
        let (a, b) = self.over(range);
        if compare_parameters(crossing.t0, b) != Comparison::Less
            || compare_parameters(crossing.t1, a) != Comparison::Greater
        {
            return false;
        }
        let within = |t| clamp_exact(t, a, b, "a parameter of a crossing held to the range of the side");
        self.0.iter().flatten().all(|(point, _)| {
            let at_point = |t| {
                contact
                    .curve
                    .eval(within(t))
                    .coincides(point.position, point.tol + contact.tolerance())
            };
            !(at_point(crossing.t0) && at_point(crossing.t1))
        })
    }
}

/// The other blended Edge at each end where two runs can meet. Established before extending the runs.
/// The pieces carrying the mitre are known only after intersecting their contact Curves.
type MitreEnds = BTreeMap<(EdgeId, VertexId), EdgeId>;

/// Per end of a piece that meets another part of its blend in a mitre across a crease (`PieceEnd::Mitre`), that end
/// ([`CreaseMitre`]).
type CreaseMitres = BTreeMap<(usize, usize), CreaseMitre>;

/// An end of a piece that meets another part of its blend in a mitre across a crease (`PieceEnd::Mitre`): where the
/// chain of the part ends, and its side of the mitre.
struct CreaseMitre {
    /// The parameter of u where the contact curve of the part before the crease crosses it, the place where the chain
    /// of either part ends ([`mitre_extensions`]).
    at: f64,
    /// The side of the mitre ([`MitreSide`]).
    side: MitreSide,
}

/// The four crossings of two distinct creases, ordered by side of the first band.
/// `Self::between` pairs each side of the first with exactly one side of the second.
struct CreaseContacts {
    first: [EdgeCrossing; 2],
    second: [EdgeCrossing; 2],
    sides: [usize; 2],
}

impl CreaseContacts {
    /// Each contact of each band must cross its crease exactly once.
    ///
    /// # Errors
    /// The intersection errors of `TracedPiece::edge_crossings`.
    fn between(
        world: &World,
        a: &TracedPiece,
        b: &TracedPiece,
        creases: [EdgeId; 2],
    ) -> Result<Option<Self>, BlendError> {
        let on = |e| (0..2).find(|&side| world.edge(e).faces().any(|f| f.id() == b.supports[side]));
        let [Some(u), Some(v)] = creases.map(on) else {
            return Ok(None);
        };
        if u == v {
            return Ok(None);
        }
        let (Some(a0), Some(a1), Some(b0), Some(b1)) = (
            crease_meeting(world, a, 0, creases[0])?,
            crease_meeting(world, a, 1, creases[1])?,
            crease_meeting(world, b, u, creases[0])?,
            crease_meeting(world, b, v, creases[1])?,
        ) else {
            return Ok(None);
        };
        Ok(Some(Self {
            first: [a0, a1],
            second: [b0, b1],
            sides: [u, v],
        }))
    }

    /// The band supplying the section, when only one crosses at a single station.
    /// Two such bands require coincident contacts and the direct intersection.
    fn section_owner(&self) -> Option<usize> {
        match self.per_piece().map(|[a, b]| same_parameter(a.u, b.u)) {
            [true, false] => Some(0),
            [false, true] => Some(1),
            [true, true] | [false, false] => None,
        }
    }

    /// The two crossings on each piece ordered by its own supports.
    fn per_piece(&self) -> [[EdgeCrossing; 2]; 2] {
        [self.first, self.sides.map(|s| self.second[s])]
    }

    /// The two cap points on each band, in that band's own order, if both contacts
    /// on each crease coincide. Otherwise a direct cut cannot close both bands.
    fn shared(&self) -> Option<[[EdgeCrossing; 2]; 2]> {
        self.first
            .iter()
            .zip(&self.second)
            .all(|(a, b)| a.position.coincides(b.position, a.tol + b.tol))
            .then(|| self.per_piece())
    }
}

/// One side of a mitre on a common support. The outer way begins on the opposite support of the other
/// piece. Established by `TracedPiece::mitre_side`.
struct MitreSide {
    /// The side of the blend on the support common with the other blend.
    common: usize,
    /// The way of the other side from the vertex up to its cap point ([`side_way`]).
    outer: SideWay,
}

/// A place where the contact curve of another piece meets the contact curve of a piece on their common support (B6).
#[derive(Clone, Copy, Debug)]
struct Meeting {
    /// The parameter on the contact curve of the piece.
    t: f64,
    /// Its corner.
    corner: usize,
    /// The index of the other piece.
    partner: usize,
    /// The end of the piece at the vertex where the chains of both pieces end, if they do: the meeting begins the
    /// mitre of the two blends there.
    mitre: Option<usize>,
}

/// Retained contact crossings, common stretches and their endpoints.
type MeetingPlaces = (Vec<Crossed>, Vec<Overlap>, Vec<Crossed>);

/// Two pieces (indices, the smaller first) whose contact curves lie on each other on a common support (a full round).
type Overlap = (usize, usize, FaceId);

/// A crossing of the contact curves of two pieces on a common support inside it, before it becomes a meeting.
#[derive(Clone, Copy, Debug)]
struct Crossed {
    /// Per piece its index, the side of its contact curve and the parameter on it.
    at: [(usize, usize, f64); 2],
    /// For a mitre, the outward end of each run, across subdivisions.
    outward: Option<[usize; 2]>,
    position: Vec3,
    tol: f64,
}

impl Meeting {
    /// The meeting nearest to the end of the chain on this side of the piece.
    /// Its station bounds the continuation of either kind of contact.
    fn nearest(meets: &[Self], (a, b): (f64, f64), k: usize, end: f64) -> Option<&Self> {
        meets
            .iter()
            .filter(|m| m.mitre == Some(k) && inside(a, b, m.t))
            .min_by(|p, q| {
                compare_exact(
                    (p.t - end).abs(),
                    (q.t - end).abs(),
                    "distances on one contact from the same chain end, equal at a shared station",
                )
            })
    }
}

impl Crossed {
    /// Ends facing the common Vertex. Follow both Edges over their support
    /// changes. A crease joins its two pieces directly. Two Edges closing a
    /// loop have two common ends, one on either side of the run.
    fn outward(pieces: &[TracedPiece], ends: &[[PieceEnd; 2]], i: usize, j: usize, t: f64) -> Option<[usize; 2]> {
        let (a, b) = pieces[i].range;
        let across = ends[i].iter().enumerate().find_map(|(k, e)| match *e {
            PieceEnd::Mitre(p, l, _) if p == j => Some([k, l]),
            _ => None,
        });
        across.or_else(|| {
            let first = edge_ends(pieces, ends, i);
            let second = edge_ends(pieces, ends, j);
            mitre_ends(&first, &second)
                .min_by(|p, q| {
                    compare_exact(
                        ([a, b][p.0] - t).abs(),
                        ([a, b][q.0] - t).abs(),
                        "distances on one run to its two ends, equal at the middle where either is as close",
                    )
                })
                .map(|(k, l)| [k, l])
        })
    }

    /// The piece toward the interior owns the station at a subdivision.
    /// Test both ranges again after the extensions have been shortened.
    fn retained_by(&self, pieces: &[TracedPiece], ends: &[[PieceEnd; 2]]) -> bool {
        self.at.iter().enumerate().all(|(which, &(p, _, u))| {
            let (a, b) = pieces[p].range;
            inside(a, b, u)
                || self.outward.is_some_and(|pair| {
                    let k = pair[which];
                    matches!(ends[p][k], PieceEnd::Joint(q, _) if pieces[p].edge == pieces[q].edge)
                        && same_parameter(u, [a, b][k])
                })
        })
    }
}

impl EdgeBlended {
    /// Larger distance from the Edge to the two contacts at a regular station on the retained guide.
    /// A missing section gives [`BlendError::NoSection`]. One section solve.
    fn width_at(&self, edge: EdgeRef<'_>, t: f64) -> Result<f64, BlendError> {
        let p = edge.curve().eval(t);
        let (_, contacts) = self
            .blended
            .ball_and_contacts(t)
            .map_err(|why| surface_failure(edge.id(), why))?;
        Ok(larger_exact(
            contacts[0].dist(p),
            contacts[1].dist(p),
            "the larger of the two contact distances measures the strip on both sides",
        ))
    }
}

/// The widths of the strip at the two ends of the retained part of the Edge ([`EdgeBlended::holds`]).
/// At a tangent end both contacts meet the Vertex. An earlier stop or a trimmed end
/// still needs the actual section at the new station.
///
/// # Errors
/// [`BlendError::NoSection`] where the blend has no cross section at a regular end.
fn end_widths(world: &World, edge: EdgeId, blend: &EdgeBlended) -> Result<[f64; 2], BlendError> {
    let e = world.edge(edge);
    let at = |k: usize, t: f64| {
        if blend.run_outs[k] == Some(RunOut::Tangent) && same_parameter(t, [e.t0(), e.t1()][k]) {
            Ok(0.0)
        } else {
            blend.width_at(e, t)
        }
    };
    let (t0, t1) = blend.holds(e);
    Ok([at(0, t0)?, at(1, t1)?])
}

/// How far the section through the terminal Vertex may move from the Edge end.
/// The contact walk supplies the retained range and the plane tolerance of a free end.
enum SectionSearch {
    /// A closing contact can trim the original interval only. A closing Edge needs its
    /// near spring at the Vertex even when the remaining trim is below the minimum Edge length.
    RunOut { section: bool },
    /// Two free contacts can reach the Vertex on the trace or close by an oblique cut at a data limit.
    Free { range: (f64, f64), tolerance: f64 },
}

/// The station of the cross section through `vertex` near end `k` of the Edge (0 at its start,
/// 1 at its end). The plane of the ball is perpendicular to its motion. Where the ball follows
/// the intersection of the supports at an angle to the Edge, this plane can miss the Vertex
/// at the parameter of the Edge end. Search along the motion towards the Vertex within the
/// nearer half of the Edge and any permitted continuation. Bisect its signed plane distance.
///
/// # Errors
/// [`BlendUnsupported::RunOut`] for a folded blend, an unresolved plane or a missing bracket.
///
/// # Cost
/// One evaluation per step. The search doubles the minimum feature length to find a bracket,
/// then bisects to parameter resolution.
fn closing_place(
    e: EdgeRef<'_>,
    blended: &Blended,
    k: usize,
    vertex: Vec3,
    search: SectionSearch,
) -> Result<f64, BlendError> {
    let unsupported = || BlendError::Unsupported(BlendUnsupported::RunOut(e.id()));
    let surface = blended.procedural().ok_or_else(unsupported)?;
    let (end, inwards) = if k == 0 { (e.t0(), 1.0) } else { (e.t1(), -1.0) };
    let ahead = |u: f64| {
        let c = surface.circle(u);
        (
            c.motion().map_or(f64::NAN, |a| (vertex - c.centre).dot(a) * inwards),
            0.0,
        )
    };
    let tol = e.tolerance();
    let at_end = ahead(end).0;
    if !at_end.is_finite() {
        return Err(unsupported());
    }
    let half = (e.t1() - e.t0()) / 2.0;
    let (forward, reach) = match search {
        SectionSearch::RunOut { section: true } if classify(at_end, tol) == Comparison::Greater => (true, half),
        SectionSearch::RunOut { .. } => {
            let largest = e.largest_tolerance();
            match compare_with_tolerance(at_end.abs(), MIN_FEATURE_FACTOR * largest, largest) {
                Comparison::Less | Comparison::Within => return Ok(end),
                Comparison::Greater => {}
            }
            match classify(at_end, tol) {
                Comparison::Greater => (true, half),
                Comparison::Less | Comparison::Within => return Err(unsupported()),
            }
        }
        SectionSearch::Free { range, tolerance } => {
            let forward = match classify(at_end, tolerance) {
                Comparison::Within => return Ok(end),
                Comparison::Less => false,
                Comparison::Greater => true,
            };
            if !forward && same_parameter([range.0, range.1][k], end) {
                // With no trace beyond the Vertex, set the contacts back by the missed
                // plane distance. The oblique cut may bow back towards the original station.
                let step = e.curve().parameter_reach(end, at_end.abs());
                let station = end + inwards * step;
                if compare_parameters(step, half) == Comparison::Less && inside(range.0, range.1, station) {
                    return Ok(station);
                }
                return Err(unsupported());
            }
            let span = if (k == 0) == forward {
                range.1 - end
            } else {
                end - range.0
            };
            (
                forward,
                smaller_exact(span, half, "the search is limited by the trace and half the Edge range"),
            )
        }
    };
    let direction = if forward { inwards } else { -inwards };
    let mut length = MIN_FEATURE_FACTOR * tol;
    loop {
        let step = e.curve().parameter_reach(end, length);
        let reached = compare_exact(step, reach, "a constructed parameter step against the remaining range");
        let u = end + direction * smaller_exact(step, reach, "the step is limited by the search range");
        let at_u = ahead(u).0;
        if !at_u.is_finite() {
            return Err(unsupported());
        }
        let bracket = match classify(at_u, tol) {
            Comparison::Less => forward,
            Comparison::Greater => !forward,
            Comparison::Within => false,
        };
        if bracket {
            let (a, b) = ((end, (at_end, 0.0)), (u, (at_u, 0.0)));
            let found = if (k == 0) == forward {
                Roots::find_in_from(ahead, a, b, 0.0)
            } else {
                Roots::find_in_from(ahead, b, a, 0.0)
            };
            return found.map_err(|_| unsupported());
        }
        if reached != Ordering::Less {
            return Err(unsupported());
        }
        length *= 2.0;
    }
}

/// Where the rim of an end Face leaves a Face across a smooth Edge: the point, its tolerance and its place on the Edge.
type RimExit = (Vec3, f64, CornerOn);

/// Where the continuation of an edge at the vertex where a chain ends is sought ([`Builder::continuation_point`]).
struct ContinuationSearch<'a> {
    /// The contact curve it may end.
    contact: &'a ContactCurve,
    /// The range of the contact curve searched: the segment `within` at the end, up to the middle of the edge.
    on_contact: (f64, f64),
    /// The segment at the end of the chain the crossing lies strictly inside.
    within: (f64, f64),
    /// The parameter of the blended edge at the end of the chain.
    end: f64,
    /// The edge continued.
    edge: EdgeRef<'a>,
    /// Its curve beyond the vertex over `on_edge` ([`beyond_vertex`]): the curve of the edge, extended across the end
    /// of its data where they end before.
    curve: Curve,
    /// Where `curve` extends the edge across the end of its data: that extension ([`EdgeBeyond::across`]).
    beyond_data: Option<AcrossTheData>,
    /// Its parameter at the vertex.
    s_v: f64,
    /// The range of its curve searched: from the vertex as far as the sheet reaches, beyond the vertex.
    on_edge: (f64, f64),
    /// The side of `s_v` on which the parameters beyond the vertex lie: below it where the edge starts at the vertex.
    outwards: Comparison,
    /// How far the sheet reaches beyond the end of the chain, as a length ([`cap_reach`]).
    length: f64,
}

impl<'a> ContinuationSearch<'a> {
    /// The tolerance of a meeting of the contact curve with the continuation: the larger of theirs.
    fn tol(&self) -> f64 {
        larger_tolerance(self.contact.tolerance(), self.edge.tolerance())
    }

    /// Whether the parameter `s` of the curve of the edge lies beyond the vertex by more than the parameter
    /// resolution; within it, it lies at the vertex.
    fn beyond(&self, s: f64) -> bool {
        compare_parameters(s, self.s_v) == self.outwards
    }

    /// Of `found`, places on the contact curve (its parameter, the place), the one nearest to the end of the chain
    /// strictly inside the segment `within`.
    fn nearest<T>(&self, found: impl Iterator<Item = (f64, T)>) -> Option<T> {
        found
            .filter(|&(t, _)| inside(self.within.0, self.within.1, t))
            .min_by(|(p, _), (q, _)| {
                compare_exact(
                    (p - self.end).abs(),
                    (q - self.end).abs(),
                    "distances in u from the end of the chain, the nearest of which ends the contact curve; a tie \
                     keeps the first",
                )
            })
            .map(|(_, place)| place)
    }

    /// The continuation of the edge across a smooth edge of its face `origin` onto the support `onto` of the contact
    /// curve ([`Across`]): where the curve of the edge beyond the vertex crosses a smooth edge between both faces, the
    /// one nearest to the vertex; where the contact curve meets the surface of the face of the edge that grows (its
    /// other face) inside `onto`, the one nearest to the end of the chain ([`ContinuationSearch::nearest`]); and the
    /// cut of that surface with `onto` between both points ([`branch_between`]). None where one of them is missing.
    ///
    /// The surface of the face that grows is searched over its face grown by the reach of the sheet
    /// ([`Surface::grown_range`]): the cap lies within that reach of the vertex.
    ///
    /// # Errors
    /// The partner and the failure of an intersection that fails.
    ///
    /// # Cost
    /// Per smooth edge between both faces an intersection of two curves; an intersection of the contact curve with a
    /// surface; an intersection of two surfaces.
    fn across(
        &self,
        origin: FaceRef<'a>,
        onto: FaceRef<'a>,
    ) -> Result<Option<Continued>, (super::SewPartner, IntersectionError)> {
        let Some(grows) = self.edge.faces().find(|f| f.id() != origin.id()) else {
            return Ok(None);
        };
        let mut crossing: Option<(EdgeId, CurvePoint, f64)> = None;
        for lane in origin.lanes() {
            let smooth = lane.edge();
            if !smooth.is_smooth() || lane.partner().is_none_or(|o| o.face().id() != onto.id()) {
                continue;
            }
            let tol = larger_tolerance(self.edge.tolerance(), smooth.tolerance());
            let (s0, s1) = self.on_edge;
            let x = self
                .curve
                .intersect_curve(smooth.curve(), s0, s1, smooth.t0(), smooth.t1(), tol)
                .map_err(|why| (super::SewPartner::Edge(smooth.id()), why))?;
            for p in x.points.into_iter().filter(|p| self.beyond(p.t)) {
                let nearer = crossing.as_ref().is_none_or(|(_, q, _)| {
                    compare_exact(
                        (p.t - self.s_v).abs(),
                        (q.t - self.s_v).abs(),
                        "distances in the parameter of the edge from its vertex, the nearest of which is the \
                         crossing; a tie keeps the first",
                    ) == Ordering::Less
                });
                if nearer {
                    crossing = Some((smooth.id(), p, tol));
                }
            }
        }
        let Some((smooth, at, crossing_tol)) = crossing else {
            return Ok(None);
        };
        let start = CutStart {
            on: CornerOn::Edge(smooth, at.s),
            position: at.position,
            tol: crossing_tol,
            s: at.t,
        };
        self.cut_onto(grows, onto, start)
    }

    /// The cut of the surface of `grows` with `onto`, the support of the contact curve, from `start` up to where the
    /// contact curve meets the surface of `grows` inside `onto`, the place nearest to the end of the chain
    /// ([`ContinuationSearch::nearest`]): the continuation along which `grows` grows onto `onto` up to the sheet
    /// ([`Across`]). None where the contact curve does not meet that surface inside `onto` or no branch of the cut runs
    /// between both places ([`branch_between`]).
    ///
    /// The surface of `grows` is searched over its face grown by the reach of the sheet ([`Surface::grown_range`]): the
    /// cap lies within that reach of the vertex.
    ///
    /// # Errors
    /// The partner and the failure of an intersection that fails.
    ///
    /// # Cost
    /// An intersection of the contact curve with a surface; an intersection of two surfaces.
    fn cut_onto(
        &self,
        grows: FaceRef<'a>,
        onto: FaceRef<'a>,
        start: CutStart,
    ) -> Result<Option<Continued>, (super::SewPartner, IntersectionError)> {
        let region = grows.surface().grown_range(grows.uv_box(), self.length);
        let tol = self.tol();
        let (c0, c1) = self.on_contact;
        let hits = self
            .contact
            .curve
            .intersect_surface(grows.surface(), c0, c1, region, tol)
            .map_err(|why| (super::SewPartner::Face(grows.id()), why))?;
        let inside_onto = |t: f64| onto.classify(self.contact.on_support.eval(t)) != Containment::Outside;
        let Some(hit) = self.nearest(hits.points.iter().filter(|p| inside_onto(p.t)).map(|p| (p.t, p))) else {
            return Ok(None);
        };
        // The cut bulges by less than its chord: neither surface is curved like the blend.
        let chord = hit.position.dist(start.position);
        let search = SearchRegion {
            uv_a: region,
            uv_b: onto.uv_box(),
            space: Box3::from_points([start.position, hit.position]).expanded(chord),
        };
        let hints = Hints {
            through: vec![start.position, hit.position],
            known: Vec::new(),
            touching: Vec::new(),
            ..Hints::default()
        };
        let cut_tol = larger_tolerance(tol, start.tol);
        let x = grows
            .surface()
            .intersect(onto.surface(), &search, &hints, cut_tol)
            .map_err(|why| (super::SewPartner::Face(onto.id()), why))?;
        let Some((k, forward)) = branch_between(&x) else {
            return Ok(None);
        };
        // The face that grows is searched beyond itself on purpose; the rule for the undecided regions holds against
        // the face it grows onto.
        settle_uncertain(&x, [None, Some(onto)], cut_tol, |i| i == k)
            .map_err(|why| (super::SewPartner::Face(onto.id()), why))?;
        let cut = x.branches[k].clone();
        Ok(Some(Continued {
            t: hit.t,
            s: start.s,
            s_v: self.s_v,
            position: hit.position,
            edge: self.edge.id(),
            curve: self.curve.clone(),
            beyond_data: self.beyond_data.clone(),
            tol: larger_tolerance(tol, cut.tolerance()),
            across: Some(Box::new(Across {
                from: start.on,
                position: start.position,
                tol: start.tol,
                onto: onto.id(),
                grows: grows.id(),
                cut,
                forward,
            })),
        }))
    }
}

/// The curve of an edge beyond its vertex as far as an operation asks along it ([`beyond_vertex`]).
///
/// Invariant: `curve` is defined over `range`, which starts or ends at the vertex; where `across` is given, `curve` is
/// its joined curve. Established by [`beyond_vertex`].
#[derive(Clone, Debug)]
pub(super) struct EdgeBeyond {
    /// The curve: that of the edge, or joined with its continuation across the end of its data.
    pub curve: Curve,
    /// The range of the parameter from the vertex outwards, in ascending order.
    pub range: (f64, f64),
    /// Where the curve is extended across the end of the data of the edge: the extension, with the curves of the lanes
    /// over the range. Empty where the curve of the edge goes on as it is: a curve of a lane holds beyond the edge only
    /// where it is exact, and whoever needs one there continues it
    /// ([`pm_geometric_algorithms::GeometricAlgorithmsCurve::continued_pcurve`]).
    pub across: Option<AcrossTheData>,
    /// Why `range` ends before the length asked for (the continuation of the edge or its curve ends nearer): a failure
    /// for want of that length names this reason. Empty where it reaches.
    pub short: Option<DomainLimit>,
}

/// The curve of the edge `e` beyond its vertex at `s_v` (its start where `at_start`) over the arc length `length`
/// ([`EdgeBeyond`]): the curve of the edge where its domain reaches that far; extended across the end of its data where
/// they end before, along the continuation of the edge in `along` ([`FaceAlgorithmsEdgeRef::extended_beyond`]); where
/// the edge cannot be continued that far (its branch ends nearer behind the vertex: the surfaces part, or one of them
/// ends; its curve ends for another reason), as far as its domain reaches, with the reason. None if nothing lies
/// beyond the vertex. Each edge has one continuation for the whole operation ([`Continuations`]), traced once.
///
/// # Preconditions
/// `s_v` is an end of the range of `e`; `length` ≥ 0.
///
/// # Cost
/// One evaluation of the first derivative and the domain of the curve; where the data end within the reach, the
/// continuation of the edge up to it (traced once per edge and end in `along`) and the joins.
pub(super) fn beyond_vertex(
    e: EdgeRef<'_>,
    s_v: f64,
    length: f64,
    at_start: bool,
    along: &Continuations,
) -> Option<EdgeBeyond> {
    let reach = e.curve().parameter_reach(s_v, length);
    let target = if at_start { s_v - reach } else { s_v + reach };
    let (lo, hi) = if at_start { (target, s_v) } else { (s_v, target) };
    let domain = e.curve().domain(lo, hi);
    let defined = domain.range?;
    // The domain ends before the target by more than the parameter resolution; within it, it reaches.
    let short = if at_start {
        compare_parameters(defined.lo(), target) == Comparison::Greater
    } else {
        compare_parameters(defined.hi(), target) == Comparison::Less
    };
    let own = |why: Option<DomainLimit>| EdgeBeyond {
        curve: e.curve().clone(),
        range: (defined.lo(), defined.hi()),
        across: None,
        short: why,
    };
    if !short {
        return Some(own(None));
    }
    let why = if at_start { domain.start } else { domain.end };
    let why = why.expect("a domain that ends before the request names its reason");
    let Some(continuation) = along.of(e) else {
        return Some(own(Some(why)));
    };
    match e.extended_beyond(continuation.as_ref(), usize::from(!at_start), target, None) {
        Ok(extended) => Some(EdgeBeyond {
            curve: extended.joined.curve.clone(),
            range: (lo, hi),
            across: Some(AcrossTheData { extended, continuation }),
            short: None,
        }),
        Err(limit) => Some(own(Some(limit))),
    }
}

/// The index of the first branch of the intersection `x` of two surfaces, sought with the two points of its hints,
/// that runs between both, with whether it runs from the first to the second ([`branches_between`]). None if no
/// branch does.
///
/// # Cost
/// O(branches).
pub(super) fn branch_between(x: &SurfaceIntersection) -> Option<(usize, bool)> {
    branches_between(x).next()
}

/// The indices of the branches of the intersection `x` of two surfaces, sought with the two points of its hints, that
/// run between both, each with whether it runs from the first to the second, in the order of the branches. A closed
/// cut through both points has two, its two arcs between them.
///
/// # Cost
/// O(branches).
pub(super) fn branches_between(x: &SurfaceIntersection) -> impl Iterator<Item = (usize, bool)> + '_ {
    let points = &x.points;
    x.branches.iter().enumerate().filter_map(|(k, b)| {
        let BranchEnds::Open(start, end) = b.ends else {
            return None;
        };
        let forward = match [points[start].hint, points[end].hint] {
            [Some(0), Some(1)] => true,
            [Some(1), Some(0)] => false,
            _ => return None,
        };
        Some((k, forward))
    })
}

/// Per point of an intersection reached by [`chain_between`]: the number of branches to it, the number of chains of
/// that many, and the branch it was reached by, with its direction and the point before.
type Reached = BTreeMap<usize, (usize, usize, Option<(usize, bool, usize)>)>;

/// The chain of branches of the intersection `x` of two surfaces, sought with the two points of its hints, that runs
/// from the first to the second, each branch with whether it runs that way: a single branch between both
/// ([`branches_between`]), or branches that meet at points of the intersection between them, where the two surfaces
/// touch and their cut crosses itself: two rounds of one radius whose axes meet at a corner touch on top of it, and
/// their mitre passes there. None where no chain runs between them or more than one of the fewest branches does.
///
/// # Cost
/// O(points · branches), a search over the points of the intersection.
pub(super) fn chain_between(x: &SurfaceIntersection) -> Option<Vec<(usize, bool)>> {
    let open: Vec<(usize, usize, usize)> = x
        .branches
        .iter()
        .enumerate()
        .filter_map(|(k, b)| match b.ends {
            BranchEnds::Open(start, end) => Some((k, start, end)),
            BranchEnds::Closed => None,
        })
        .collect();
    let hinted = |h: usize| (0..x.points.len()).filter(move |&p| x.points[p].hint == Some(h));
    let mut reached: Reached = BTreeMap::new();
    let mut queue: std::collections::VecDeque<usize> = std::collections::VecDeque::new();
    for p in hinted(0) {
        reached.insert(p, (0, 1, None));
        queue.push_back(p);
    }
    while let Some(p) = queue.pop_front() {
        let (depth, ways, _) = reached[&p];
        // A chain passes no other point of a hint: it ends at the second one.
        if x.points[p].hint == Some(1) {
            continue;
        }
        for &(k, start, end) in &open {
            let next = match (start == p, end == p) {
                (true, false) => (end, true),
                (false, true) => (start, false),
                (true, true) | (false, false) => continue,
            };
            match reached.get_mut(&next.0) {
                None => {
                    reached.insert(next.0, (depth + 1, ways, Some((k, next.1, p))));
                    queue.push_back(next.0);
                }
                Some((d, w, _)) if *d == depth + 1 => *w += ways,
                Some(_) => {}
            }
        }
    }
    let target = hinted(1)
        .filter(|p| reached.contains_key(p))
        .min_by_key(|p| reached[p].0)?;
    let (_, ways, _) = reached[&target];
    if ways != 1 {
        return None;
    }
    let mut chain = Vec::new();
    let mut at = target;
    while let Some((_, _, Some((k, forward, before)))) = reached.get(&at).copied() {
        chain.push((k, forward));
        at = before;
    }
    chain.reverse();
    Some(chain)
}

/// The range of a contact curve searched for the place where something beyond the end `k` (0 at the start, 1 at the
/// end) of the blended `edge` ends it: the segment `within` at that end, cut at the middle of the edge. None where
/// that range is not longer than the parameter resolution, a sliver (`is_sliver`) that nothing crosses strictly inside.
///
/// # Cost
/// Constant.
fn search_on_contact(edge: EdgeRef<'_>, k: usize, within: (f64, f64)) -> Option<(f64, f64)> {
    let middle = (edge.t0() + edge.t1()) / 2.0;
    let on_contact = if k == 0 {
        (
            within.0,
            smaller_exact(
                middle,
                within.1,
                "bounds of the search on the contact curve, the inner of which bounds it; a tie changes nothing",
            ),
        )
    } else {
        (
            larger_exact(
                middle,
                within.0,
                "bounds of the search on the contact curve, the inner of which bounds it; a tie changes nothing",
            ),
            within.1,
        )
    };
    match compare_parameters(on_contact.0, on_contact.1) {
        Comparison::Less => Some(on_contact),
        Comparison::Within | Comparison::Greater => None,
    }
}

/// Distances beyond a chain end, in model units. The search along both contacts covers at least the
/// required distance and at most the reach of the sheet. Set by [`trace_reaching`], zero at a joined end.
#[derive(Clone, Copy, Default)]
struct SheetReach {
    /// Minimum distance to the farthest cap, also used to check the available part of a period.
    need: f64,
    /// Distance over which the contacts must be followed to find the cap.
    search: f64,
    /// Total reach including clearance along the Edge.
    reach: f64,
}

/// How far the sheet of an edge reaches beyond an end of its chain, and which edges at the vertex cap nothing there
/// ([`cap_reach`]).
#[derive(Clone, Debug)]
struct CapReach {
    /// The farthest place where a face caps the blend, as a length along the edge beyond the vertex.
    need: f64,
    /// The reach of the sheet: one width beyond `need`, at least [`BLEND_EXTENSION_LIMIT`] widths.
    reach: f64,
    /// The edges x of the supports at the vertex whose line lies almost along the extension of the chain, the sine of
    /// their angle to it below [`MIN_CUT_SINE`]: neither they nor their continuations cap the blend.
    tangent: Vec<EdgeId>,
}

/// How far the sheet of `edge` reaches beyond the end `k` of its chain (0 at t0, 1 at t1) at its vertex v, as a length
/// along the edge (B4): from the geometry at v, not a fixed multiple of the width. The farthest place where a face caps
/// the blend, and the reach of the sheet one width beyond it, at least the least reach; with the edges at v that cap
/// nothing.
///
/// Derivation: the face that caps the blend is the one that crosses the band of the sheet between both contact curves
/// completely; its cut ends on each contact curve where that curve leaves its support across an edge x of the support
/// at v, or where the continuation of x beyond v ends it (the cap grows there). Seen in the tangent plane of a support
/// at v, the contact curve runs parallel to the extension d of the chain at the width w of the strip on that side, and
/// the half line of x (or of its continuation) that points to the side of the contact curve meets it at the distance
/// w / sin γ from v along that line, γ its angle to d, which is w · cot γ along the chain beyond v; behind v (γ ≥ 90°)
/// it meets it at the end of the chain, a cap across the edge, which needs no length beyond v. A rounded arc that runs
/// into a line at a kink of 25° so has its cap point at w / sin 25° ≈ 2.4 widths along the line, 2.1 widths beyond the
/// end of the arc. Where x ends before it reaches the side of the contact curve (its far vertex lies nearer to the
/// chain), the cap runs over the faces beyond: the walk goes on along the loop of the support, chord by chord, to where
/// the loop reaches the contact curve. Beyond the farthest of these places the sheet reaches one more width (of the
/// widest strip at v, `widest`, for a mitre): everything a sheet meets lies within one width of the strip from it, so
/// the cut across the band lies inside the sheet and not on its rim. At least [`BLEND_EXTENSION_LIMIT`] widths, the
/// reach of a cap across the edge. On a closed edge the piece bounds both by the rest of the period
/// ([`Builder::piece`]). A smooth x counts as a sharp one: beyond the end of the chain the face beyond it caps the
/// blend ([`caps_beyond_end`]). An x that leaves along the chain but bends towards the contact curve (an arc tangent to
/// the chain) asks for the place where it reaches that side ([`tangent_edge_reach`]).
///
/// The estimate is that of planes; a support or an edge that curves away from the contact curve may never meet it
/// (the arc of a D-shaped boss: the contact curve on its top, the arc moved inwards, turns away from the line), and
/// then no face caps the blend, which the segments find ([`BlendError::NoCap`]).
///
/// An edge x whose line lies almost along d (the sine of its angle to d below [`MIN_CUT_SINE`], whichever way x
/// points) caps nothing through x: the estimate has no answer there, and the end is left to the segments, which see
/// where the contact curve leaves its support before the end of the chain (an overflow, B2), where the other side is
/// capped, or, failing both, the end at the cross section; only then `NoCap`. Neither x nor its continuation is asked
/// for a cap there ([`Builder::continued`]).
///
/// # Errors
/// [`BlendError::NoSection`] where the blend has no cross section at the end of the edge.
///
/// # Cost
/// Per side a contact point and a walk along the loop of the support, O(lanes of the loop).
fn cap_reach<'w>(
    world: &'w World,
    edge: EdgeId,
    k: usize,
    blend: &EdgeBlended,
    widest: f64,
) -> Result<CapReach, BlendError> {
    let e = world.edge(edge);
    let v = if k == 0 { e.start() } else { e.end() }
        .expect("an open end of a chain lies at a vertex")
        .id();
    let (t, into) = e.direction_at(v);
    let Some(d) = into.map(|into| -into) else {
        return Ok(CapReach {
            need: 0.0,
            reach: BLEND_EXTENSION_LIMIT * widest,
            tangent: Vec::new(),
        });
    };
    let origin = world.vertex(v).point();
    let mut need: f64 = 0.0;
    let mut tangent_edges = Vec::new();
    for side in 0..2 {
        let at = blend
            .blended
            .contact_at([SupportSide::Left, SupportSide::Right][side], t)
            .map_err(|why| surface_failure(edge, why))?;
        let lateral = at - e.curve().eval(t);
        let across = lateral - d * lateral.dot(d);
        let w = across.length();
        let Some(c) = across.normalized() else {
            continue;
        };
        // The place in the plane of d and c, from v.
        let local = |p: Vec3| ((p - origin).dot(d), (p - origin).dot(c));
        let lane = world.lane(blend.lanes[side]);
        let forward = lane.end_vertex().is_some_and(|x| x.id() == v);
        let x = if forward { lane.next() } else { lane.previous() };
        if x.edge().id() == edge {
            continue;
        }
        let (_, Some(tangent)) = x.edge().direction_at(v) else {
            continue;
        };
        // The side of x against the contact curve, in three values: within the sine MIN_CUT_SINE of its angle to d
        // the line of x lies along d, x caps nothing and the segments decide the end; outside it the sign of x · c is
        // far from the noise and says whether x itself or its continuation points to the contact curve.
        let towards = tangent.dot(c);
        let on_edge = match classify(towards, MIN_CUT_SINE * Vec2::new(tangent.dot(d), towards).length()) {
            Comparison::Within => {
                tangent_edges.push(x.edge().id());
                if let Some(a) = tangent_edge_reach(world, x, forward, (blend.faces, origin, d), (c, w)) {
                    need = larger_exact(
                        need,
                        a,
                        "places along the chain where a face caps the blend, the farthest of which the sheet needs; \
                         a tie changes nothing",
                    );
                }
                continue;
            }
            Comparison::Greater => true,
            Comparison::Less => false,
        };
        let h = if on_edge { tangent } else { -tangent };
        let (ha, hb) = (h.dot(d), h.dot(c));
        // The cap meets the contact curve w · cot γ beyond v along the chain, about w · (h · d): within the linear
        // resolution of v, x is perpendicular to d (γ = 90°, the edge at the corner of a box). That is the case
        // "behind v" of the derivation (γ ≥ 90°).
        let behind = match h.side_within(d, w, LINEAR_RESOLUTION) {
            Comparison::Less | Comparison::Within => true,
            Comparison::Greater => false,
        };
        if behind {
            // Behind v: the contact curve meets x or its continuation at the end of the chain, which needs no length
            // beyond it.
            continue;
        }
        let mut found = w * ha / hb;
        if on_edge {
            // Where x ends before the side of the contact curve, the walk along the loop of the support beyond it,
            // over the faces beyond its edges.
            let far = |l: LaneRef<'w>| if forward { l.end_vertex() } else { l.start_vertex() };
            let mut from = (0.0, 0.0);
            let mut l = x;
            for _ in 0..world.face(blend.faces[side]).lanes().count() {
                // The face beyond the lane is the next face of the cap; a support of the blend, or a face on the
                // surface of one (a support cut in two by a hole), caps nothing at the place where the sheet touches
                // it along the contact curve, and beyond it the loop runs along the strip.
                if l.partner().is_none() || beyond_on_a_support(world, &blend.faces, l) {
                    break;
                }
                let Some(q) = far(l) else {
                    break;
                };
                let to = local(q.point());
                // Where the loop reaches the side of the contact curve: a far vertex within its tolerance of that side
                // lies on it, and the place is that of the vertex; one beyond it, the place where the chord to it
                // crosses the side.
                let reached = match compare_with_tolerance(to.1, w, q.tolerance()) {
                    Comparison::Less => None,
                    Comparison::Within => Some(to.0),
                    Comparison::Greater => {
                        let f = (w - from.1) / (to.1 - from.1);
                        Some(from.0 + f * (to.0 - from.0))
                    }
                };
                if let Some(a) = reached {
                    if l.id() != x.id() {
                        found = larger_exact(
                            found,
                            a,
                            "places along the chain where a face caps the blend, the farthest of which the sheet \
                             needs; a tie changes nothing",
                        );
                    }
                    break;
                }
                if q.id() == v {
                    break;
                }
                from = to;
                l = if forward { l.next() } else { l.previous() };
            }
        }
        need = larger_exact(
            need,
            found,
            "places along the chain where a face caps the blend, the farthest of which the sheet needs; a tie changes \
             nothing",
        );
    }
    Ok(CapReach {
        need,
        reach: larger_exact(
            BLEND_EXTENSION_LIMIT * widest,
            need + widest,
            "reaches of the sheet, the larger of which it needs; a tie changes nothing",
        ),
        tangent: tangent_edges,
    })
}

/// How far along the chain, from its end at `origin` in the direction `d`, the edge `x` of a support that leaves the
/// end along the chain reaches the side of the contact curve, `w` from the chain in the direction `c`: where the
/// contact curve leaves its support. None if `x` does not reach that side (a line that goes on along the chain) or the
/// face beyond it is a support at its place ([`beyond_on_a_support`]). The place is where the edge itself crosses that
/// side, not its chord.
///
/// # Cost
/// One intersection of a curve with a plane.
fn tangent_edge_reach(
    world: &World,
    x: LaneRef<'_>,
    forward: bool,
    (supports, origin, d): ([FaceId; 2], Vec3, Vec3),
    (c, w): (Vec3, f64),
) -> Option<f64> {
    if x.partner().is_none() || beyond_on_a_support(world, &supports, x) {
        return None;
    }
    let far = if forward { x.end_vertex() } else { x.start_vertex() }?;
    match compare_with_tolerance((far.point() - origin).dot(c), w, far.tolerance()) {
        Comparison::Less => None,
        Comparison::Within => Some((far.point() - origin).dot(d)),
        Comparison::Greater => {
            let e = x.edge();
            let size = (far.point() - origin).length() + w;
            let region = Box2::new(Vec2::new(-size, -size), Vec2::new(size, size));
            let side = Plane::new(Frame::new(origin + c * w, c, d)?);
            let hits = e
                .intersect_surface(&Surface::Plane(side), e.t0(), e.t1(), region, far.tolerance())
                .ok()?;
            hits.points.iter().map(|p| (p.position - origin).dot(d)).reduce(|a, b| {
                smaller_exact(
                    a,
                    b,
                    "places along the chain where an edge crosses a side, the first of which is the crossing; a tie \
                     changes nothing",
                )
            })
        }
    }
}

/// What lies at an end of a piece.
#[derive(Clone, Copy, Debug)]
pub(super) enum PieceEnd {
    /// The chain continues into the end `.1` of the piece `.0`.
    Joint(usize, usize),
    /// The chain ends at the vertex: the piece reaches beyond it and ends with a free cross curve.
    Open(VertexId),
    /// The chain ends at a vertex, and the face beyond both supports there caps the blend: the piece ends at its cap
    /// edge ([`TracedPiece::caps`]), and the contact curves at the cap points.
    Cap,
    /// The chain ends at the vertex, and no face of the body caps the blend there: the piece ends at its cross
    /// section at the vertex, and a planar end face closes it ([`SectionEnd`]).
    Section,
    /// The chain ends at the vertex of the corner (index into [`Traced::corners`]): the piece ends at its cross
    /// section through the centre of the sphere there, a great circle of the sphere, which it shares with the corner
    /// face; no extension beyond it.
    Corner(usize),
    /// The chain goes on over a crease of a support at the vertex `.2`: the piece meets the end `.1` of the piece `.0`,
    /// the part of the same blend on the other side of its change of support across that crease, in a mitre
    /// ([`rounds_between`], [`PieceCap::mitred`]). Both reach one width beyond the place where the contact curve
    /// crosses the crease ([`CreaseMitre`]); their caps end them there ([`Builder::capped_ends`]), or the blend is
    /// refused.
    Mitre(usize, usize, VertexId),
    /// The blend runs out at the vertex at this end of the edge ([`RunOut`]): a contact curve meets the edge there, and
    /// the piece reaches no further than the cross section through the vertex. Without a side the cross section
    /// closes the band in a point at the vertex (the supports become tangent there, or the other contact point lies
    /// within the minimum size), and the piece has no cross curve there; with a side it is the cross curve from the
    /// vertex to the contact point of that side, an edge of the blend on the support of that side
    /// ([`SheetCurveKind::RunOut`]).
    RunOut(VertexId, Option<usize>),
    /// The edge is a ring: the piece closes on itself, its end is its start.
    Around,
}

/// B1 at a fold: the blends whose bands fold beyond the axis they cross ([`EdgeBlended::apex`]), checked to be trimmed
/// there. Such a band belongs to an arc of the chain that is more tightly curved than the blend is wide on one support:
/// the bottom edge of a block around a vertical edge rounded with less than the radius, where the ball rolls on the
/// bottom and the round of the vertical edge, which it cannot follow, or where a chamfer reaches farther on the bottom
/// than the axis of that round. The contact curve of the arc on the bottom lies beyond the axis and runs backwards, and
/// the sheet of the chain crosses itself there in a swallowtail: the blends beside the arc and the part of the band of
/// the arc beyond the axis lie in a loop that closes where the blends beside it cut each other. The blend is the
/// boundary of what the cross sections at all places of the chain take away together, and that loop lies inside it. The
/// part of the band of the arc from its contact curve on the round up to the axis stays, a piece of the lemon torus or
/// of the cone up to its pole, the apex, where its cross curves meet; the rest of the loop goes: the blends beside it
/// meet each other in a sharp edge from the apex to the crossing of their contact curves on the bottom (B6), beyond
/// which those contact curves are free ([`Builder::segments`]), as is the part of their cross section at the joint
/// beyond the apex ([`Builder::loops`]). Phase C cuts the two blends against each other and drops the parts at those
/// free rims; the round of the vertical edge ends at the contact curve of the arc, as for a smaller blend. As the size
/// grows through the radius of the arc, the pole of the blend at equal radii opens into the apex and the crossing, and
/// the body changes continuously.
///
/// A piece that folds without a joint at an end (its chain ends at a vertex of the edge, or the edge is a ring) has no
/// blend beside it to take over beyond the apex. Its fold may still belong to the continuation of a support only: a
/// concave round of the floor of a pocket whose wall is shorter than the radius, where the ball rolls along the rim of
/// the wall and its centre stays on this side of the axis. Such a piece is returned instead of failed, and the change
/// of supports rolls it along that cliff edge ([`change_supports`]); where it still folds after that, the ball does not
/// fit around the arc ([`unfitted_fold`]).
///
/// # Errors
/// [`BlendUnsupported::Fold`] where the blends beside it are one blend, fold themselves, or touch another support on
/// the side of the fold, and where the contact point beyond the axis lies there by no more than the minimum size: its
/// curve runs backwards on a circle below it, so that the corners of the trim fall into one. That the contact curves of
/// the blends beside it cross on the common support is checked where their segments are built.
///
/// # Cost
/// O(pieces).
fn trimmed_folds(
    edges: &[(usize, EdgeId)],
    blends: &[EdgeBlended],
    ends: &[[PieceEnd; 2]],
) -> Result<Vec<EdgeId>, BlendError> {
    let mut unjoined = Vec::new();
    for (i, blend) in blends.iter().enumerate() {
        let Some(apex) = blend.apex else {
            continue;
        };
        let edge = edges[i].1;
        let [PieceEnd::Joint(p, kp), PieceEnd::Joint(q, kq)] = ends[i] else {
            unjoined.push(edge);
            continue;
        };
        let unsupported = BlendError::Unsupported(BlendUnsupported::Fold(edge));
        if p == i || q == i || p == q || blends[p].apex.is_some() || blends[q].apex.is_some() {
            return Err(unsupported);
        }
        match classify(apex.beyond, MIN_FEATURE_FACTOR * LINEAR_RESOLUTION) {
            Comparison::Greater => {}
            Comparison::Less | Comparison::Within => return Err(unsupported),
        }
        let side = apex.side.index();
        for (k, (j, kj)) in [(p, kp), (q, kq)].into_iter().enumerate() {
            let other = if k != kj { side } else { 1 - side };
            if blends[j].faces[other] != blend.faces[side] {
                return Err(unsupported);
            }
        }
    }
    Ok(unjoined)
}

/// The failure of a piece that folds without a joint at an end ([`trimmed_folds`]) and still folds once the change of
/// supports has rolled it along the cliff edges it overflows: the blend does not fit around the arc, which is a limit of
/// the size where it takes a face whole ([`takes_a_face_whole`]), else a fold that is not trimmed. None where every such
/// piece lost its fold.
///
/// # Cost
/// O(pieces · unjoined + joints of the chain).
fn unfitted_fold(world: &World, chains: &[Chain], traced: &[TracedPiece], unjoined: &[EdgeId]) -> Option<BlendError> {
    let piece = traced
        .iter()
        .find(|piece| piece.apex.is_some() && unjoined.contains(&piece.edge))?;
    let edge = piece.edge;
    Some(
        if takes_a_face_whole(world, (edge, &chains[piece.chain]), &piece.blended, piece.supports) {
            BlendError::NoSection(edge, SectionStop::limit(world.edge(edge).t0()))
        } else {
            BlendError::Unsupported(BlendUnsupported::Fold(edge))
        },
    )
}

/// Where a piece meets a piece trimmed at its apex across a joint ([`trimmed_folds`]), seen from the first piece.
#[derive(Clone, Copy, Debug)]
struct FoldAt {
    /// The trimmed piece.
    trimmed: usize,
    /// The piece beyond it, at the other end of the trimmed piece, whose blend this one meets.
    beyond: usize,
    /// The side of this piece on the support beyond whose axis the band folds.
    side: usize,
    /// The place of the apex on the cross section of this piece at the joint.
    v: f64,
    /// The apex.
    position: Vec3,
}

/// The fold at the end `k` of the piece `i`, where its chain goes on into a piece trimmed at its apex; none elsewhere,
/// also at the ends of the trimmed piece itself.
///
/// The place of the apex is expressed in the receiving piece's frame at the joint.
fn fold_at(pieces: &[TracedPiece], ends: &[[PieceEnd; 2]], i: usize, k: usize) -> Option<FoldAt> {
    let PieceEnd::Joint(j, kj) = ends[i][k] else {
        return None;
    };
    let apex = pieces[j].apex?;
    let PieceEnd::Joint(beyond, _) = ends[j][1 - kj] else {
        unreachable!("a trimmed piece is joined to its chain at both ends, checked by `trimmed_folds`")
    };
    let same = k != kj;
    let u = [pieces[i].range.0, pieces[i].range.1][k];
    let t = [pieces[j].range.0, pieces[j].range.1][kj];
    let (scale, turn) = pieces[i].section_map(u, &pieces[j], t, same);
    Some(FoldAt {
        trimmed: j,
        beyond,
        side: if same { apex.side.index() } else { 1 - apex.side.index() },
        v: scale * apex.v + turn,
        position: apex.position,
    })
}

/// The corner face at a vertex where the chains of three or more blends of one convexity and one constant radius end
/// and every sharp edge is blended (B5, case 1): a piece of a sphere of that radius about the point at the radius
/// from every face at the vertex. Each blend ends at its cross section through that point, a great circle of the
/// sphere; the contact curves of neighbouring blends end where the sphere touches their common face.
///
/// Invariant: `touches` holds every original support once with its touch point at the sphere's radius from the
/// centre within the linear resolution. New rounds end at their cross section through the centre. Earlier rounds,
/// when `inherited` is set, touch the sphere along great-circle arcs. Established by [`rolling_corner`].
#[derive(Clone, Debug)]
pub(super) struct SphereCorner {
    /// The vertex.
    pub vertex: VertexId,
    /// The sphere, its axis across the corner so that the face lies away from its poles.
    pub sphere: Sphere,
    /// The blends are convex: the ball lies in the material.
    pub convex: bool,
    /// Per face the sphere touches: the face and the point.
    pub touches: Vec<(FaceId, Vec3)>,
    /// A mitre between earlier blends completed by this corner. Its two contact arcs bound strips on those faces.
    pub inherited: Option<InheritedCorner>,
    /// The edges whose blends have no extent because they end at this corner at both ends
    /// ([`merge_corners_of_vanished_blends`]), or because the corner takes them whole ([`Advanced`]). They and their
    /// faces lie in the strips of the blends left.
    pub vanished: Vec<EdgeId>,
    /// The side of the corner where no blend goes on.
    pub flat: Option<FlatEnd>,
}

/// Where the rounds of an [`InheritedCorner`] end away from the blends at the corner.
#[derive(Clone, Debug)]
pub(super) enum FarEnd {
    /// At the blends: the contact arc on each round runs between two ends of cross curves.
    Blends,
    /// At this vertex, where the sphere touches a third support: the arcs on the rounds meet there.
    Touch(VertexId),
    /// At a plane that cuts the sphere: the arc on each round ends on the edge given per round between it and the
    /// plane, and the rim of the sphere on the plane joins those ends. `vertex` is the end of the sharp edge between
    /// the rounds on that plane, which goes with the corner.
    Cut {
        /// The face of the plane.
        plane: FaceId,
        /// The vertex that the rim cuts off.
        vertex: VertexId,
        /// Per round the edge between it and the plane at the vertex.
        rims: Vec<(FaceId, EdgeId)>,
    },
}

/// Earlier rounds of the same circular section as the new one that the corner replaces in part. Either two of them
/// meet in a sharp mitre that the remaining edge ends on ([`inherited_corner`]), or the ball of the chain stands still
/// over edges on them ([`standing_corner`]). `far` tells how they end away from the blends.
///
/// Invariant: every face carries the same circular section as the new round, and a cross circle of it runs about the
/// corner's centre ([`cross_circle_about`]). A vertex of `far` lies on the sphere and its third support, or beyond the
/// plane that cuts the sphere. Established by [`inherited_corner`] and [`standing_corner`]. Stored only while this
/// operation is traced and sewn: a small vector of face IDs and one of edge IDs per corner, with one allocation each.
#[derive(Clone, Debug)]
pub(super) struct InheritedCorner {
    /// The earlier blend faces.
    pub faces: Vec<FaceId>,
    /// The sharp edges on them, replaced by the corner: their mitre, or the edges the ball stands still over.
    pub edges: Vec<EdgeId>,
    /// How the rounds end away from the blends.
    pub far: FarEnd,
}

impl InheritedCorner {
    /// The faces whose boundary the corner changes: the rounds, and a plane that cuts the sphere.
    pub fn bordered(&self) -> impl Iterator<Item = FaceId> + '_ {
        let plane = match self.far {
            FarEnd::Cut { plane, .. } => Some(plane),
            FarEnd::Blends | FarEnd::Touch(_) => None,
        };
        self.faces.iter().copied().chain(plane)
    }

    /// The edges of the body across which the strip of the corner runs: those it replaces and the rims on a plane that
    /// cuts the sphere, of which the part beyond the cut lies in the strip.
    pub fn crossed(&self) -> impl Iterator<Item = EdgeId> + '_ {
        let rims: &[(FaceId, EdgeId)] = match &self.far {
            FarEnd::Cut { rims, .. } => rims,
            FarEnd::Blends | FarEnd::Touch(_) => &[],
        };
        self.edges.iter().copied().chain(rims.iter().map(|&(_, rim)| rim))
    }
}

mod advance;
mod end_surface;
mod envelope;
mod terminal;
mod wall_ahead;
use advance::{Advanced, CornerInputs, FlatEnd};
use end_surface::EndSurface;
use envelope::{Envelope, Ridge, Supports};
use wall_ahead::WallBeyond;

/// The face as a support of the ball of a corner, with a place near its touch and the bounds the surface puts on the
/// feet near that place: the centre lies at the radius from the vertex, whose foot on the face lies near the vertex,
/// and an end of the surface beyond the window of the search binds no such foot, while the whole domain of a face of an
/// earlier blend costs the fits of all its chunks up to the extent of the model.
fn support_near(world: &World, face: FaceId, near: Vec2, convex: bool) -> (BlendSupport, Vec2, Box2) {
    let face = world.face(face);
    let support = BlendSupport::Surface(face.surface().clone(), centre_side(face.facing(), convex));
    (support, near, face.surface().search_bounds(near))
}

/// The corner of the blends that end at a vertex, with the pieces it changes.
struct RolledCorner {
    /// The ends of blends at the corner as (piece, end): of those that end at the vertex, or of the next piece of the
    /// chain where the corner takes one whole.
    here: Vec<(usize, usize)>,
    /// The balls and the rolls between them, their ends in the order of `here`.
    envelope: Envelope,
    /// The pieces the corner takes whole.
    consumed: Vec<usize>,
    /// The blends that stand on another face than before, by their piece.
    moved: BTreeMap<usize, EdgeBlended>,
}

impl RolledCorner {
    /// The corner of the blends that end at the vertex on the faces they stand on.
    fn of(here: &[(usize, usize)], envelope: Envelope) -> Self {
        Self {
            here: here.to_vec(),
            envelope,
            consumed: Vec::new(),
            moved: BTreeMap::new(),
        }
    }
}

/// The band `blended` of `edge` with data up to its parameter `u` at the end `k` (0 at t0, 1 at t1): the ball of a
/// corner can stand past the end of its edge, where the data of the band can end, and there the band goes on only along
/// the continuation of the edge.
///
/// # Errors
/// [`BlendError::CannotExtend`] where the band ends before `u`, with the reason.
///
/// # Cost
/// That of extending the band ([`GeometricAlgorithmsBlended::extended`]) where `u` lies beyond the edge.
fn reaching(world: &World, edge: EdgeId, blended: &Blended, (u, k): (f64, usize)) -> Result<Blended, BlendError> {
    let e = world.edge(edge);
    let run = Range::new(e.t0(), e.t1()).union(Range::point(u)).ends();
    let band = blended.extended(run.0, run.1);
    match band.ends_within(run)[k] {
        Some((limit, _)) => Err(BlendError::CannotExtend(ExtendTarget::Edge(edge), limit)),
        None => Ok(band),
    }
}

/// The connected corner at a closed fan of equal circular sections. Each incoming
/// band ends at the ball on its two offsets. A corner completed from earlier
/// rounds supplies a single station. Open and mixed fans keep their other ends.
/// At a fan of three, a ball wider than a face there stands on the face across its smooth edge ([`Advanced`]).
///
/// # Errors
/// A required ball cannot be reached on its band, the offset boundary is unresolved,
/// or a terminal section reaches the opposite end of its Edge.
///
/// # Cost
/// One triple solve at a single station, otherwise up to one per triple of
/// supports with a distance check on each remaining support per solution.
fn rolling_corner(
    world: &World,
    v: VertexId,
    here: &[(usize, usize)],
    edges: &[(usize, EdgeId)],
    blends: &[EdgeBlended],
    chains: &[Chain],
    (options, along): (&BlendOptions, &Continuations),
) -> Result<Option<RolledCorner>, BlendError> {
    if here.len() < CORNER_MIN_CHAINS || options.corner == Some(super::CornerStyle::Mitre) {
        return if options.corner == Some(super::CornerStyle::Mitre) {
            Ok(None)
        } else {
            inherited_corner(world, v, here, edges, blends, chains)
                .map(|corner| corner.map(|found| RolledCorner::of(here, Envelope::single(found))))
        };
    }
    let chain_of = |i: usize| &chains[edges[i].0];
    // A chord has no sphere: its mitre goes first, and [`super::chamfer_corner`] cuts its apex off. A conic has no
    // sphere either and no flat corner: where its chains close the corner, they have no constant radius below and the
    // corner needs the setback patch.
    if chain_of(here[0].0).section.is_chord() {
        return Ok(None);
    }
    let convex = chain_of(here[0].0).convex;
    if here.iter().any(|&(i, _)| chain_of(i).convex != convex) {
        return Ok(None);
    }
    let blended: Vec<EdgeId> = here.iter().map(|&(i, _)| edges[i].1).collect();
    if !all_sharp_blended(world, v, &blended) {
        return Ok(None);
    }
    let unsupported = || BlendError::Unsupported(BlendUnsupported::Vertex(v));
    // The ball of each piece at the vertex: one constant radius on every piece, or none.
    let size_of = |i: usize| chain_of(i).sections[&edges[i].1].constant_size();
    let radius = size_of(here[0].0).ok_or_else(unsupported)?;
    if here.iter().any(|&(i, _)| {
        !equal_exact(
            &size_of(i),
            &Some(radius),
            "radii as the feature gives them: the same radius is the same number",
        )
    }) {
        return Err(unsupported());
    }
    let end_of = |(i, k): (usize, usize)| {
        let e = world.edge(edges[i].1);
        if k == 0 { e.t0() } else { e.t1() }
    };
    // Per face at the vertex its support, the place of the vertex on it the start of the search for the foot.
    let mut faces = Supports::new();
    for &(i, k) in here {
        for side in 0..2 {
            let face = blends[i].faces[side];
            faces.entry(face).or_insert_with(|| {
                let near = world.lane(blends[i].lanes[side]).pcurve().eval(end_of((i, k)));
                support_near(world, face, near, convex)
            });
        }
    }
    let start = blends[here[0].0].blended.centre_at(end_of(here[0]));
    let advanced = if here.len() == CORNER_MIN_CHAINS && faces.len() == CORNER_MIN_CHAINS {
        let inputs = CornerInputs {
            world,
            edges,
            blends,
            options,
            chains,
            along,
        };
        Advanced::across_smooth_edges(inputs, here, faces.clone(), (radius, start))?
    } else {
        None
    };
    let (known, faces) = match &advanced {
        Some(found) => (Some(found.centre), found.supports.clone()),
        None => (None, faces),
    };
    let (here, consumed, moved, flat) = advanced.map_or_else(
        || (here.to_vec(), Vec::new(), BTreeMap::new(), None),
        |found| (found.here, found.consumed, found.moved, found.flat),
    );
    let blend_of = |i: usize| moved.get(&i).unwrap_or(&blends[i]);
    let section = |index: usize, station: &SphereCorner| {
        let (i, k) = here[index];
        let centre = station.sphere.frame().origin();
        let blend = blend_of(i);
        let blended = &blend.blended;
        let u = blended
            .ball_through(centre, end_of((i, k)))
            .map_err(|_| unsupported())?;
        let e = world.edge(edges[i].1);
        let band = reaching(world, edges[i].1, blended, (u, k))?;
        if !station.receives(&band, blend.supports, u, k) {
            return Err(unsupported());
        }
        // The terminal ball can stand past this Vertex on the continuation of the guide.
        // It must still leave a run towards the opposite end.
        let ordered = if k == 0 { (u, e.t1()) } else { (e.t0(), u) };
        if compare_parameters(ordered.0, ordered.1) != Comparison::Less {
            return Err(BlendError::CornerFailed(v));
        }
        Ok(u)
    };
    if convex && known.is_none() && faces.len() > CORNER_MIN_CHAINS {
        let incoming = here.iter().map(|&(i, _)| blends[i].faces);
        let envelope = Envelope::trace(v, &faces, radius, start, incoming, section)?;
        return Ok(Some(RolledCorner::of(&here, envelope)));
    }
    let centre = match known {
        Some(centre) => centre,
        None => {
            let list: Vec<_> = faces.values().collect();
            let [a, b, c, ..] = list[..] else {
                return Err(unsupported());
            };
            let three = [a, b, c].map(|(support, near, region)| (support, *near, *region));
            BlendSupport::centre_touching(three, radius, start).map_err(|_| unsupported())?
        }
    };
    let mut station = SphereCorner::feasible(v, &faces, radius, centre, convex)?.ok_or_else(unsupported)?;
    station.flat = flat;
    let at = (0..here.len())
        .map(|i| section(i, &station))
        .collect::<Result<_, _>>()?;
    Ok(Some(RolledCorner {
        here,
        envelope: Envelope::single((station, at)),
        consumed,
        moved,
    }))
}

/// The parts of each cross curve whose ends stand for it on the rim of a corner face where its sphere gets new poles
/// ([`Sphere::with_poles_off`]): 8, about 11° each on a quarter circle, finer than the 15° between the directions tried
/// for the axis, so that an axis through the rim shows as one with a sample next to its pole. Depends on
/// `POLE_AXIS_DIRECTIONS` of the sphere.
const CORNER_RIM_PARTS: usize = 8;

/// Resolves the blends that end at a corner at both ends without room between the corners. Where both spheres of such
/// a blend have one centre (an edge of twice the radius, its two faces at the vertices rounded away from it as well:
/// the rim of a plate rounded with half its thickness), the blend has no extent: the two spheres are one, and its edge
/// lies wholly in the strips of the other blends there. The blend is taken out of the pieces, with its entries in
/// `edges`, `blends`, `ends` and `corner_at`, and its two corners become one corner face, a lune around the centre
/// bounded by the cross curves of the blends left; contact curves on the two faces of the edge then meet in the touch
/// points of that one sphere and lie on each other ([`Builder::shared_contact`]). The corner keeps the edges taken out.
/// The pieces `consumed`, which a corner takes whole on its way across a smooth edge ([`Advanced`]), are taken out of
/// the tables with them; their ends name that corner.
///
/// # Errors
/// [`BlendError::CornerFailed`] where a blend ends at both corners before it reaches the other (their setbacks
/// overlap, the centres apart), where a corner completes earlier rounds, and where no blend is left at a merged
/// corner or its touch points balance around the centre (the whole of a sphere).
///
/// # Cost
/// O(pieces + corners) with per merged corner the touches of its sphere; no geometry beyond comparing the centres.
fn merge_corners_of_vanished_blends(
    edges: &mut Vec<(usize, EdgeId)>,
    blends: &mut Vec<EdgeBlended>,
    ends: &mut Vec<[PieceEnd; 2]>,
    spheres: &mut Vec<SphereCorner>,
    corner_at: &mut BTreeMap<(usize, usize), f64>,
    ridges: &mut [Ridge],
    consumed: &BTreeSet<usize>,
) -> Result<(), BlendError> {
    let mut root: Vec<usize> = (0..spheres.len()).collect();
    let find = |root: &[usize], mut c: usize| {
        while root[c] != c {
            c = root[c];
        }
        c
    };
    let mut gone: Vec<bool> = (0..edges.len()).map(|i| consumed.contains(&i)).collect();
    for (i, end) in ends.iter().enumerate() {
        let (Some(&a), Some(&b)) = (corner_at.get(&(i, 0)), corner_at.get(&(i, 1))) else {
            continue;
        };
        let [PieceEnd::Corner(first), PieceEnd::Corner(second)] = *end else {
            unreachable!("an end with a parameter at a corner ends there")
        };
        // A closed edge with one vertex has both ends at one sphere, which is no blend between two corners.
        let one_centre = first != second
            && spheres[first]
                .sphere
                .frame()
                .origin()
                .coincides(spheres[second].sphere.frame().origin(), LINEAR_RESOLUTION);
        if one_centre {
            if spheres[first].inherited.is_some() || spheres[second].inherited.is_some() {
                return Err(BlendError::CornerFailed(spheres[first].vertex));
            }
            let (x, y) = (find(&root, first), find(&root, second));
            root[x.max(y)] = x.min(y);
            gone[i] = true;
            continue;
        }
        // Where the cross section of the corner at the start lies at that of the corner at the end within the
        // parameter resolution, the piece between them has no length: it ends at both corners as well.
        match compare_parameters(a, b) {
            Comparison::Less => {}
            // The blend of the edge ends at both corners before it reaches the other: their setbacks overlap.
            Comparison::Within | Comparison::Greater => return Err(BlendError::CornerFailed(spheres[second].vertex)),
        }
    }
    if !gone.contains(&true) {
        return Ok(());
    }
    let mut merged: Vec<SphereCorner> = Vec::with_capacity(spheres.len());
    let mut new_index = vec![0; spheres.len()];
    for c in 0..spheres.len() {
        let r = find(&root, c);
        if r == c {
            new_index[c] = merged.len();
            merged.push(spheres[c].clone());
        } else {
            new_index[c] = new_index[r];
            let into = &mut merged[new_index[r]];
            for &(face, point) in &spheres[c].touches {
                if into.touches.iter().all(|&(f, _)| f != face) {
                    into.touches.push((face, point));
                }
            }
        }
    }
    let order = PieceOrder::retaining(&gone);
    for (i, _) in gone.iter().enumerate().filter(|&(_, &g)| g) {
        let PieceEnd::Corner(c) = ends[i][0] else {
            unreachable!("a vanished blend ends at corners")
        };
        merged[new_index[c]].vanished.push(edges[i].1);
    }
    order.compact(edges);
    order.compact(blends);
    order.compact(ends);
    order.renumber(ends);
    for end in ends.iter_mut().flatten() {
        if let PieceEnd::Corner(c) = end {
            *c = new_index[*c];
        }
    }
    *corner_at = corner_at
        .iter()
        .filter(|&(&(i, _), _)| !gone[i])
        .map(|(&(i, k), &u)| ((order.kept(i), k), u))
        .collect();
    for (c, corner) in merged.iter_mut().enumerate() {
        if new_index.iter().filter(|&&n| n == c).count() < 2 {
            continue;
        }
        // The cross curves of the blends left are the rim of the face; the touch points tell where it lies, also those
        // on faces that vanish with it (the tip of a tooth inside a hemisphere).
        let mut rim = Vec::new();
        for (&(i, k), &u) in corner_at.iter() {
            if matches!(ends[i][k], PieceEnd::Corner(x) if x == c) {
                let blended = &blends[i].blended;
                let (v0, v1) = blended.contact_places_at(u);
                rim.extend(part_bounds(v0, v1, CORNER_RIM_PARTS).map(|v| {
                    let place = blended.on_surface(u, v);
                    blended.surface.eval(place.x, place.y)
                }));
            }
        }
        if rim.is_empty() {
            return Err(BlendError::CornerFailed(corner.vertex));
        }
        let centre = corner.sphere.frame().origin();
        let towards = corner
            .touches
            .iter()
            .fold(Vec3::ZERO, |sum, &(_, p)| sum + (p - centre));
        corner.sphere = corner
            .sphere
            .with_poles_off(towards, &rim)
            .ok_or(BlendError::CornerFailed(corner.vertex))?;
    }
    for ridge in ridges {
        ridge.ends = ridge.ends.map(|n| new_index[n]);
    }
    *spheres = merged;
    Ok(())
}

/// The cross circle about `centre` of a face that is a round of `radius`: the path of the centre of its ball, onto
/// which the offset of the face by the radius collapses ([`Surface::offset_spine`]), passes through `centre`, and the
/// ball there touches the face along the circle across that path ([`circle_across`]) at the foot of the centre on it.
/// Empty for a surface whose offset does not collapse or where the centre lies off the path.
///
/// # Cost
/// That of the path ([`Surface::offset_spine`]) and the foot of the centre on it: a closed form on a line or a circle.
fn cross_circle_about(surface: &Surface, centre: Vec3, radius: f64) -> Option<Circle> {
    let (spine, _) = surface.offset_spine(radius)?;
    let (t0, t1) = spine.defined_range(0.0);
    circle_across(&spine, spine.project(centre, t0, t1).0, centre, radius)
}

/// Whether `face`, a round of `radius`, is convex: its ball lies in the material, so that its normal out of the
/// material points away from the path of the centre of its ball ([`Surface::offset_spine`]). Read at one place of the
/// face, where its first lane starts: a round bends one way everywhere. Empty for a face that is no such round. Decided
/// from the normal of the face against its path, not from its facing: the image of a round under a reflection keeps
/// its parameters and turns the normal of its surface around, so a convex round of a mirrored body faces `Inward`.
///
/// # Cost
/// One evaluation of the surface and its normal, the path ([`Surface::offset_spine`]) and a foot on it: a closed form on
/// a line or a circle.
fn round_is_convex(face: FaceRef<'_>, radius: f64) -> Option<bool> {
    let (spine, _) = face.surface().offset_spine(radius)?;
    let lane = face.lanes().next()?;
    let uv = lane.start_uv();
    let point = face.surface().eval(uv.x, uv.y);
    let (t0, t1) = spine.defined_range(0.0);
    let foot = spine.eval(spine.project(point, t0, t1).0);
    let away = compare_exact(
        (point - foot).dot(face.normal(uv)),
        0.0,
        "a point of a round against the path of its ball, a radius away along its normal or against it: ±r, far \
         from the rounding",
    );
    Some(away == Ordering::Greater)
}

/// The curve of the arc `curve` over [0, `angle`] on a round `surface` ([`cross_circle_about`]), which lies
/// across its axis about `centre`, starting at the direction `start` from it, with the deviation: on a blend surface,
/// which has no inverse, exactly the line u = const of the cross section with that centre
/// ([`BlendSurface::spine_foot`]); otherwise fitted.
fn arc_on_round(
    surface: &Surface,
    curve: &Curve,
    (centre, axis, start): (Vec3, Vec3, Vec3),
    angle: f64,
) -> Result<(PCurve, f64), IntersectionError> {
    let Surface::Blend(blend) = surface else {
        return curve.pcurve_on(surface, 0.0, angle, false);
    };
    let (u0, u1) = blend.data_range();
    let (u, _) = blend.spine_foot(centre, Range::new(u0, u1), CORRECTOR_TARGET);
    let circle = blend.circle(u);
    let v0 = atan2(start.dot(circle.y), start.dot(circle.x));
    let along = match compare_exact(
        circle.x.cross(circle.y).dot(axis),
        0.0,
        "the sense of a cross section about the axis of its round, ±r², far from the rounding",
    ) {
        Ordering::Less => -1.0,
        Ordering::Greater | Ordering::Equal => 1.0,
    };
    Ok((PCurve::Line2(Line2::new(Vec2::new(u, v0), Vec2::new(0.0, along))), 0.0))
}

/// Completes the spherical corner when the last edge reaches the mitre of two earlier circular rounds of the same
/// section. The centre of the new round must lie on both cylinder axes; the far end of their mitre must be the
/// sphere's touch point on a third planar support. These are geometric incidence tests, independent of feature
/// names, edge order, placement and the number of earlier calls. The old mitre becomes part of the removed strip.
///
/// A different section stays an ordinary cap. An equal-section mitre whose incidences do not admit this sphere
/// fails as an unsupported corner rather than retaining a sharp transition in an otherwise completed round.
///
/// # Cost
/// O(edges at the vertex), then a constant number of projections. No body geometry is changed.
fn inherited_corner(
    world: &World,
    vertex: VertexId,
    here: &[(usize, usize)],
    edges: &[(usize, EdgeId)],
    blends: &[EdgeBlended],
    chains: &[Chain],
) -> Result<Option<(SphereCorner, Vec<f64>)>, BlendError> {
    let [(i, end)] = *here else { return Ok(None) };
    let chain = &chains[edges[i].0];
    // The section of the piece that ends at the vertex: a ball of one radius.
    let own = &chain.sections[&edges[i].1];
    let Some(radius) = own.constant_size() else {
        return Ok(None);
    };
    let candidates: Vec<_> = world
        .vertex(vertex)
        .edges()
        .filter(|e| {
            e.id() != edges[i].1
                && !e.is_smooth()
                && e.faces().count() == 2
                && e.faces()
                    .all(|f| matches!(f.blend(), Some(BlendKind::Section(section, _)) if section == own))
        })
        .collect();
    let [mitre] = candidates.as_slice() else {
        return Ok(None);
    };
    let unsupported = || BlendError::Unsupported(BlendUnsupported::Vertex(vertex));
    if world
        .vertex(vertex)
        .edges()
        .any(|e| e.id() != edges[i].1 && e.id() != mitre.id() && !e.is_smooth())
    {
        return Err(unsupported());
    }
    let e = world.edge(edges[i].1);
    let u = if end == 0 { e.t0() } else { e.t1() };
    let centre = blends[i].blended.centre_at(u);
    let old: Vec<_> = mitre.faces().collect();
    // Rounds of the other convexity at the mitre leave no corner for a sphere: the ball of the new round lies on the
    // other side of the faces and touches both tangentially, with no curve to cap it at; the corner needs a patch of
    // its own, a three-sided surface between the three rounds.
    for face in &old {
        if round_is_convex(*face, radius) != Some(chain.convex)
            || cross_circle_about(face.surface(), centre, radius).is_none()
        {
            return Err(unsupported());
        }
    }
    let far = mitre.vertices().find(|v| v.id() != vertex).ok_or_else(unsupported)?;
    let third = far
        .faces()
        .find(|f| {
            if f.blend().is_some() {
                return false;
            }
            let Surface::Plane(plane) = f.surface() else {
                return false;
            };
            let local = plane.frame().local(centre);
            let projected = plane.eval(local.x, local.y);
            projected.coincides(far.point(), LINEAR_RESOLUTION)
        })
        .ok_or_else(unsupported)?;
    match compare_with_tolerance(centre.dist(far.point()), radius, LINEAR_RESOLUTION) {
        Comparison::Within => {}
        Comparison::Less | Comparison::Greater => return Err(unsupported()),
    }
    let mut touches = Vec::with_capacity(CORNER_MIN_CHAINS);
    for (side, &face) in blends[i].faces.iter().enumerate() {
        let point = blends[i]
            .blended
            .contact_at(
                if side == 0 {
                    SupportSide::Left
                } else {
                    SupportSide::Right
                },
                u,
            )
            .map_err(|_| unsupported())?;
        touches.push((face, point));
    }
    touches.push((third.id(), far.point()));
    let mean = touches
        .iter()
        .map(|&(_, p)| p - centre)
        .fold(Vec3::ZERO, |s, d| s + d)
        .normalized()
        .ok_or_else(unsupported)?;
    let frame = Frame::new(centre, mean.any_perpendicular(), mean).ok_or_else(unsupported)?;
    Ok(Some((
        SphereCorner {
            vertex,
            sphere: Sphere::new(frame, radius),
            convex: chain.convex,
            touches,
            vanished: Vec::new(),
            flat: None,
            inherited: Some(InheritedCorner {
                faces: vec![old[0].id(), old[1].id()],
                edges: vec![mitre.id()],
                far: FarEnd::Touch(far.id()),
            }),
        },
        vec![u],
    )))
}

/// The earlier rounds among the faces of `edge` on which the ball of `chain` stands still: rounds of its section, one
/// constant circle over the whole chain ([`Chain::constant_section`]), convex as the chain is ([`round_is_convex`]).
/// On such a round the offset of the support by the radius is the path of the centre of its ball
/// ([`Surface::offset_spine`]), and every ball of the chain that touches the round lies on that path; if the other
/// support meets it in a point, no ball rolls along the edge, which has no cross section ([`surface_failure`]).
///
/// # Cost
/// O(1), the two faces of the edge.
fn rounds_under_a_standing_ball(world: &World, edge: EdgeId, chain: &Chain) -> Vec<FaceId> {
    let Some((own, radius)) = chain.constant_section().and_then(|s| Some((s, s.constant_size()?))) else {
        return Vec::new();
    };
    world
        .edge(edge)
        .faces()
        .filter(|f| {
            matches!(f.blend(), Some(BlendKind::Section(section, _)) if section == own)
                && round_is_convex(*f, radius) == Some(chain.convex)
        })
        .map(|f| f.id())
        .collect()
}

/// The run of edges of `chain` joined to `edge` one after the other over which a ball stands still, `edge` first, as
/// `stands` tells for every other edge, and the ends of the other edges of the chain joined to the run: the edge and
/// whether it is its upper end.
///
/// # Cost
/// O(edges of the run · joints of the chain).
fn standing_run(chain: &Chain, edge: EdgeId, stands: impl Fn(EdgeId) -> bool) -> (Vec<EdgeId>, Vec<(EdgeId, bool)>) {
    let mut run = vec![edge];
    let mut joined = Vec::new();
    let mut next = 0;
    while next < run.len() {
        let at = run[next];
        next += 1;
        for joint in &chain.joints {
            let [first, second] = joint.ends;
            for (mine, other) in [(first, second), (second, first)] {
                if mine.0 != at {
                    continue;
                }
                if !stands(other.0) {
                    joined.push(other);
                } else if !run.contains(&other.0) {
                    run.push(other.0);
                }
            }
        }
    }
    (run, joined)
}

/// The ball that stands still over the edges `run`, in one chain, on earlier rounds of its radius
/// ([`where_the_ball_stands`]), at the ends `here` (piece, end) of the blends joined to the run. With per end of `here`
/// the parameter u of its blend at which it ends: its ball with that centre ([`Blended::ball_through`]), before or
/// beyond the vertex of its edge. None where no ball stands there, its centre is no centre of every blend, or nothing
/// at an end of the run closes the sphere: the failure of the edge stands then.
///
/// The sphere touches each round along a cross circle, and the supports of the blends in a point each. Its boundary:
/// the cross curves of the blends through the centre, the arc of that circle on each round, and, at an end of the run
/// away from any blend ([`FarEnd`]), what ends them there. The run goes on over a mitre of two rounds about the centre
/// at such an end; beyond it the sphere touches a third support in the vertex, or a plane cuts it. This is the shape of
/// three rounds of one radius at a sharp corner whichever went first, which a blend of the third edge alone does not
/// reach, since a piece of a blend has a ball that moves along its edge. A plane across the axis of a cylinder folds to
/// a sphere with a pole along the same edge ([`Surface::blend`]), the special case of this one.
///
/// The sphere is a corner face of the sheet about the standing ball, not a piece along the edge: the blends beside it
/// end at their cross sections through the centre, the edges under the ball go, and the circle cuts the round as the
/// contact curve of a new round does.
///
/// # Cost
/// That of [`where_the_ball_stands`]; O(edges at the ends of the run); per end of `here` the place of the ball with the
/// centre; [`CORNER_RIM_PARTS`] points per cross curve and two times that per round for the frame of the sphere.
fn standing_corner(
    world: &World,
    run: Vec<EdgeId>,
    here: &[(usize, usize)],
    edges: &[(usize, EdgeId)],
    blends: &[EdgeBlended],
    chain: &Chain,
) -> Option<(SphereCorner, Vec<f64>)> {
    let radius = chain.constant_section()?.constant_size()?;
    let end_of = |(i, k): (usize, usize)| {
        let e = world.edge(edges[i].1);
        if k == 0 { e.t0() } else { e.t1() }
    };
    let centre = where_the_ball_stands(world, run[0], chain, radius)?;
    let about_centre = |f: FaceId| cross_circle_about(world.face(f).surface(), centre, radius).is_some();
    // From the ends of the run away from any blend on, over the mitres of the rounds, to where the sphere touches a
    // third support.
    let mut run = run;
    let mut far = FarEnd::Blends;
    let mut next = 0;
    while next < run.len() {
        let e = world.edge(run[next]);
        next += 1;
        for (k, vertex) in [e.start(), e.end()].into_iter().enumerate() {
            let vertex = vertex?;
            let joined = chain
                .joints
                .iter()
                .any(|j| j.ends.iter().any(|&(x, end)| x == e.id() && usize::from(end) == k));
            let of_the_run = |&x: &EdgeId| {
                let x = world.edge(x);
                [x.start(), x.end()]
                    .into_iter()
                    .flatten()
                    .any(|v| v.id() == vertex.id())
            };
            if joined || run.iter().filter(|x| of_the_run(x)).count() > 1 {
                continue;
            }
            let mitre = vertex.edges().find(|m| {
                !run.contains(&m.id()) && !m.is_smooth() && {
                    let rounds = rounds_under_a_standing_ball(world, m.id(), chain);
                    rounds.len() == 2 && rounds.iter().all(|&f| about_centre(f))
                }
            });
            if let Some(mitre) = mitre {
                run.push(mitre.id());
                continue;
            }
            if !matches!(far, FarEnd::Blends) {
                return None;
            }
            far = match compare_with_tolerance(centre.dist(vertex.point()), radius, LINEAR_RESOLUTION) {
                Comparison::Within => FarEnd::Touch(vertex.id()),
                Comparison::Less | Comparison::Greater => cut_by_a_plane(world, vertex, &run, chain, centre, radius)?,
            };
        }
    }
    let mut rounds: Vec<FaceId> = run
        .iter()
        .flat_map(|&e| rounds_under_a_standing_ball(world, e, chain))
        .collect();
    rounds.sort_unstable();
    rounds.dedup();
    if !rounds.iter().all(|&f| about_centre(f)) {
        return None;
    }
    let mut touches = Vec::new();
    let mut at = Vec::with_capacity(here.len());
    for &(i, k) in here {
        let blended = &blends[i].blended;
        let u = blended.ball_through(centre, end_of((i, k))).ok()?;
        let blended = reaching(world, edges[i].1, blended, (u, k)).ok()?;
        let (ball, contacts) = blended.ball_and_contacts(u).ok()?;
        if !ball.coincides(centre, LINEAR_RESOLUTION) {
            return None;
        }
        at.push(u);
        for (face, contact) in blends[i].faces.into_iter().zip(contacts) {
            if touches.iter().all(|&(f, _)| f != face) {
                touches.push((face, contact));
            }
        }
    }
    let towards = touches
        .iter()
        .fold(Vec3::ZERO, |sum, &(_, p): &(FaceId, Vec3)| sum + (p - centre));
    let mean = towards.normalized()?;
    let frame = Frame::new(centre, mean.any_perpendicular(), mean)?;
    let mut rim = Vec::new();
    for (&(i, k), &u) in here.iter().zip(&at) {
        let blended = reaching(world, edges[i].1, &blends[i].blended, (u, k)).ok()?;
        let (v0, v1) = blended.contact_places_at(u);
        rim.extend(part_bounds(v0, v1, CORNER_RIM_PARTS).map(|v| {
            let place = blended.on_surface(u, v);
            blended.surface.eval(place.x, place.y)
        }));
    }
    for &f in &rounds {
        let circle = cross_circle_about(world.face(f).surface(), centre, radius)?;
        rim.extend(part_bounds(0.0, TAU, 2 * CORNER_RIM_PARTS).map(|t| circle.eval(t)));
    }
    let vertex = world.edge(run[0]).start()?.id();
    Some((
        SphereCorner {
            vertex,
            sphere: Sphere::new(frame, radius).with_poles_off(towards, &rim)?,
            convex: chain.convex,
            touches,
            vanished: Vec::new(),
            flat: None,
            inherited: Some(InheritedCorner {
                faces: rounds,
                edges: run,
                far,
            }),
        },
        at,
    ))
}

/// The plane at `vertex`, the free end of the edges `run` of the chain under a standing ball, that cuts the sphere
/// about `centre` where the rounds there end on it: the only face at the vertex that is no round of those edges, a
/// plane nearer to the centre than the radius, with an edge to each round. None otherwise.
///
/// # Cost
/// O(edges at the vertex).
fn cut_by_a_plane(
    world: &World,
    vertex: VertexRef<'_>,
    run: &[EdgeId],
    chain: &Chain,
    centre: Vec3,
    radius: f64,
) -> Option<FarEnd> {
    let on_the_run = run
        .iter()
        .find(|&&e| {
            let e = world.edge(e);
            [e.start(), e.end()]
                .into_iter()
                .flatten()
                .any(|v| v.id() == vertex.id())
        })
        .copied()?;
    let rounds = rounds_under_a_standing_ball(world, on_the_run, chain);
    let others: Vec<FaceRef<'_>> = vertex.faces().filter(|f| !rounds.contains(&f.id())).collect();
    let [face] = others[..] else {
        return None;
    };
    let Surface::Plane(plane) = face.surface() else {
        return None;
    };
    let height = plane.frame().local(centre).z;
    if compare_with_tolerance(height.abs(), radius, LINEAR_RESOLUTION) != Comparison::Less {
        return None;
    }
    let mut rims = Vec::with_capacity(rounds.len());
    for &round in &rounds {
        let rim = vertex
            .edges()
            .find(|e| e.faces().any(|f| f.id() == round) && e.faces().any(|f| f.id() == face.id()))?;
        rims.push((round, rim.id()));
    }
    Some(FarEnd::Cut {
        plane: face.id(),
        vertex: vertex.id(),
        rims,
    })
}

/// The centre of the ball of `radius` that stands still over `edge` of `chain`, on an earlier round of its radius beside
/// the edge ([`StandingBall::between`]), sought from the middle of the edge. Empty where none stands there.
///
/// # Cost
/// A few steps of Newton along the path of the ball of the round, each a foot on the other face.
fn where_the_ball_stands(world: &World, edge: EdgeId, chain: &Chain, radius: f64) -> Option<Vec3> {
    let e = world.edge(edge);
    let lanes = support_lanes(e, chain.convex);
    let [left, right] = lanes.map(|lane| {
        let face = lane.face();
        BlendSupport::Surface(face.surface().clone(), centre_side(face.facing(), chain.convex))
    });
    let middle = (e.t0() + e.t1()) / 2.0;
    let seeds = lanes.map(|lane| lane.pcurve().eval(middle));
    Some(StandingBall::between(&left, &right, radius, seeds)?.centre)
}

/// Intervals per lane of the rim of a support at which [`Builder::closed_around`] asks whether the rim lies in the
/// strip of the ring: the rim runs between the blended edge and the contact curve, a line or an arc across the strip,
/// so that the ends and the middle of four intervals show on which side of the contact curve a lane lies.
const RIM_PROBES: usize = 4;

/// How much farther the extension of a sheet beyond the end of its chain reaches, as a share of that extension, where a
/// contact curve would lie along an edge of its support up to the free end ([`run_to_free_end`]): the free cross curve
/// that ends the sheet borders nothing, and its corners lie off the boundaries. A quarter moves the end clearly off the
/// vertex where the run ends; the reach of the search grows by as much, still within the room of
/// [`BLEND_EXTENSION_LIMIT`] for oblique caps.
const EXTENSION_CLEARANCE: f64 = 0.25;

/// The window of u over which the blend surface of a piece over `range` of its edge `curve` (over `edge_range`) holds
/// its data ([`Blended::extended`]): the range; beyond each end of the edge the share [`EXTENSION_CLEARANCE`] of the
/// extension more, by which [`clear_free_end`] may move the end on; and beyond both one width of the strip, `width`,
/// along the edge at the speed of its ends. The data of the surface reach that window or beyond it, to the end of the
/// chunk that holds it. Phases B and C ask the surface of a piece only within it: the range of the piece holds its
/// extension beyond the vertices (the reach of its caps, [`cap_reach`]), every later range of the piece lies within
/// that range or within its clearance, and whatever meets the sheet lies within a width of the strip from it, as every
/// curve on the sheet does within its tolerance, which a cut along an end of the range leaves beyond the range by up
/// to that tolerance. The window is fixed before anything asks the surface beyond the edge, so that the surface is
/// data and the same for every question.
///
/// # Cost
/// Two evaluations of the first derivative of the edge.
fn sheet_window(curve: &Curve, edge_range: (f64, f64), range: (f64, f64), width: f64) -> (f64, f64) {
    let beyond = |extension: f64| {
        EXTENSION_CLEARANCE
            * larger_exact(
                extension,
                0.0,
                "an extension beyond the end of the edge, none where the range ends inside it; a tie changes nothing",
            )
    };
    let (lo, hi) = (
        range.0 - beyond(edge_range.0 - range.0),
        range.1 + beyond(range.1 - edge_range.1),
    );
    // The width as a change of the parameter from the speed of the edge at its ends, where the curve of an edge is
    // defined; beyond them it may not be (a branch of an intersection curve ends at its reach).
    (
        lo - curve.parameter_reach(edge_range.0, width),
        hi + curve.parameter_reach(edge_range.1, width),
    )
}

/// The parts of a curved rim at whose ends an end face on it is tested ([`Builder::stands_on_rim`]). A rim from the
/// Vertex to the contact is about as long as the blend is wide, and the round, conic or fitted Curves of real rims turn
/// one way over such a length, by less than half a turn: four parts see its lean and its opening change by an eighth of
/// a turn at most from one place to the next, the margin of the largest lean to the edge itself. A rim that turns more
/// in between fails later, where the sheet is cut with it.
const RIM_PARTS: usize = 4;

/// The fewest chains that end at a corner face: three, the corner of a box. Two chains of the same convexity that end
/// at a vertex without continuing each other meet in a mitre; with only two faces between them no sphere touches more
/// than their common faces.
const CORNER_MIN_CHAINS: usize = 3;

/// Whether every sharp edge at `v` is one of `blended`: every other edge there is smooth, stored so or by its opening
/// at `v`. A corner face needs that: its rim runs over the cross curves of the blends and would be broken by an edge
/// left sharp.
pub(super) fn all_sharp_blended(world: &World, v: VertexId, blended: &[EdgeId]) -> bool {
    world
        .vertex(v)
        .edges()
        .all(|x| blended.contains(&x.id()) || x.joins_smoothly_at(x.leaving(v).0))
}

/// An end Face through the terminal Vertex and the two contacts, planar where no curved rim bounds it
/// ([`EndSurface`]). Its boundary consists of the cut of its Surface with the band and two rims from the Vertex to the
/// contacts. Each rim follows an existing Edge (`OnEdge`) or the intersection with the support (`EndOn`). A wall
/// coplanar with the end and facing the same way grows over it during stitching.
///
/// The contacts must reach both rims on their respective supports. A contact leaving across
/// a rim ends there even when the other contact leaves farther along the extension. Without
/// a bounding rim the search for a cap runs first.
#[derive(Clone, Debug)]
struct SectionEnd {
    /// The available band before the contact Curves are trimmed to this section.
    trace_range: (f64, f64),
    /// Station of the end on a free section or at a rim.
    station: f64,
    /// The contact parameters where the section follows a crease, a tangent plane or a curved rim and cuts the band.
    /// Otherwise the band ends at the station.
    places: Option<[f64; 2]>,
    /// The vertex where the chain ends.
    vertex: VertexId,
    /// Per side, where the contact point at the end lies: inside the support (`Nothing`), or on the edge of the
    /// support through the vertex that the contact curve leaves there (its interior or its far vertex).
    on: [CornerOn; 2],
    /// Per side, that edge, along which the end face meets the support; none where the contact curve stays on its
    /// support, which the end face meets along the cut of its Surface with the support.
    along: [Option<EdgeId>; 2],
    /// The Surface through the Vertex and both contacts.
    surface: EndSurface,
    /// The orientation of the normal of the Surface to the material of the body after the blend.
    facing: Facing,
    /// The face beyond an edge in `along` that lies in the plane, with its normal on the same side: it grows over the
    /// end face (the face of a wall that rises flush with the cross section, the cap that grows at the inner corner
    /// of an L), which adds no face of its own then; per edge of `along`, the first still bordering the retained end does.
    grows: [Option<FaceId>; 2],
}

/// A free end and, when both rolls share the terminal section, its mate.
/// The end search verifies both sections before either piece is trimmed.
struct FreeClosure {
    section: SectionEnd,
    mate: Option<(usize, usize, SectionEnd)>,
}

impl SectionEnd {
    /// Whether two free sections on the same pair of supports meet at their common Vertex. The
    /// outward normals must oppose each other and both pairs of contacts must coincide.
    /// The two Lanes of the resulting shared Curve still need verification on both blends.
    fn matches(
        &self,
        (piece, k): (&TracedPiece, usize),
        mate: &Self,
        (other, l): (&TracedPiece, usize),
        tol: f64,
    ) -> bool {
        if self.along.iter().chain(&mate.along).any(Option::is_some) || piece.convex != other.convex {
            return false;
        }
        let normal = |s: &Self| s.surface.normal() * s.facing.normal_sign();
        if !normal(self).is_same_direction_within(
            -normal(mate),
            larger_exact(
                piece.width,
                other.width,
                "the longer lever bounds both angular displacements",
            ),
            tol,
        ) {
            return false;
        }
        (0..2).all(|side| {
            let partner = if k == l { 1 - side } else { side };
            piece.contact_point(side, self.station).coincides(
                other.contact_point(partner, mate.station),
                piece.contact_tolerance(side) + other.contact_tolerance(partner),
            )
        })
    }

    /// End the retained strip at the chosen station or cut it by its end Surface.
    ///
    /// # Errors
    /// Those of [`Self::cap_by_cut`] where the end cuts the band.
    fn close(&self, piece: &mut TracedPiece, ends: &mut [PieceEnd; 2], k: usize) -> Result<(), BlendError> {
        if let Some(places) = self.places {
            self.cap_by_cut(piece, k, places, ends[1 - k])?;
        } else if k == 0 {
            piece.range.0 = self.station;
        } else {
            piece.range.1 = self.station;
        }
        ends[k] = PieceEnd::Section;
        Ok(())
    }

    /// The cut of the band by this end in order from the left contact to the right.
    ///
    /// # Errors
    /// [`BlendError::IntersectionFailed`] if no cut connects the contacts.
    fn cut(&self, piece: &TracedPiece, places: [f64; 2], tol: f64) -> Result<CapSegment, BlendError> {
        let ends = [0, 1].map(|side| piece.contact_point(side, places[side]));
        let cut = self
            .surface
            .cut(
                &piece.blended.surface,
                piece.band_over(self.trace_range),
                None,
                ends,
                tol,
            )
            .map_err(|why| {
                BlendError::IntersectionFailed(
                    BlendCell::End(piece.edge, self.vertex),
                    super::SewPartner::Sheet(BlendCell::Blend(piece.edge)),
                    why,
                )
            })?;
        let (curve, a, b, pcurve) = if cut.forward {
            (cut.curve, cut.t0, cut.t1, cut.on_support)
        } else {
            (cut.curve.reversed(), -cut.t1, -cut.t0, cut.on_support.reversed())
        };
        Ok(CapSegment {
            against: CapAgainst::Section,
            curve,
            t0: a,
            t1: b,
            forward: true,
            on_blend: pcurve,
            on_face: None,
            tol: larger_tolerance(tol, cut.deviation),
        })
    }

    /// Bound the piece by the end Surface through the Vertex and the two contacts at their individual stations.
    /// The cut between them can reach farther along the band than either one.
    ///
    /// # Preconditions
    /// Both contacts lie on the Surface. The other end has its current cap or station.
    ///
    /// # Errors
    /// [`BlendError::NoCap`] if the cut runs along a contact or leaves no room at the opposite end,
    /// the errors of [`Self::cut`] and [`TracedPiece::end_at`] otherwise.
    fn cap_by_cut(&self, piece: &mut TracedPiece, k: usize, places: [f64; 2], far: PieceEnd) -> Result<(), BlendError> {
        let tol = larger_tolerance(piece.contact_tolerance(0), piece.contact_tolerance(1));
        let segment = self.cut(piece, places, tol)?;
        let points = [0, 1].map(|side| CapPoint {
            on: match self.on[side] {
                CornerOn::Edge(edge, t) => CapPointOn::Edge(edge, t),
                CornerOn::Vertex(v) => CapPointOn::Vertex(v),
                CornerOn::Nothing => CapPointOn::Interior,
            },
            position: piece.contact_point(side, places[side]),
            tol,
        });
        let place = |uv| piece.blended.place_of(uv, (places[0] + places[1]) / 2.0).x;
        let mut cap = PieceCap::assembled(
            (vec![segment], Vec::new()),
            points,
            (&piece.blended.surface, piece.width),
            (place, &piece.contact(0).curve),
            k,
        )
        .ok_or(BlendError::NoCap(self.vertex))?;
        cap.places = places;
        if !piece.room_for_cap(&cap, k, piece.caps[1 - k].as_ref(), far)? {
            return Err(BlendError::NoCap(self.vertex));
        }
        let range = if k == 0 {
            (cap.reach, piece.range.1)
        } else {
            (piece.range.0, cap.reach)
        };
        piece.caps[k] = Some(cap);
        piece.end_at(range)
    }

    /// True if a face flush with the cross section grows over this end face beside a rim of it, and no one face lies
    /// beyond both rims. A face beyond both (the side of a block whose top edge is rounded up to the corner) caps the
    /// blend as any face at the vertex does, and the search for a cap finds it; a face flush beside one rim only cuts
    /// the blend in its cross section, which ends the band there whatever lies beyond the other rim.
    fn grows_beside_a_rim_of_another_face(&self) -> bool {
        self.grows.iter().any(Option::is_some) && !matches!(self.grows, [Some(a), Some(b)] if a == b)
    }

    /// True if this end on a rim ([`Builder::rim_end`]) does not end the `piece`
    /// because another blend of the operation takes part at it: an edge of a chain through its vertex (the wall itself
    /// is rounded there, also by a later round of the operation), or the contact curve on the support it stays on lying
    /// on that of another piece (two rounds share the whole face between them and leave nothing for the rim). Such an
    /// end is decided by the search for a cap, whose sheets cut each other as at any meeting of two blends.
    ///
    /// # Cost
    /// O(edges of the chains + overlapping pairs).
    fn stands_beside_a_blend(
        &self,
        world: &World,
        chains: &[Chain],
        index: usize,
        piece: &TracedPiece,
        overlapping: &[Overlap],
    ) -> bool {
        let Some(stays) = self.along.iter().position(Option::is_none) else {
            return false;
        };
        let at_vertex = chains
            .iter()
            .flat_map(|chain| &chain.edges)
            .any(|&edge| edge != piece.edge && world.edge(edge).vertices().any(|w| w.id() == self.vertex));
        let support = piece.supports[stays];
        at_vertex
            || overlapping
                .iter()
                .any(|&(a, b, face)| face == support && (a == index || b == index))
    }
}

/// The ends at a cross section decided before the loops whose rims run along one edge from its two ends and pass each
/// other there: the balls of the two blends overlap on that edge, the strips cut each other in the air in front of the
/// wall, and neither cross section is an end of its blend. Such ends stay open for the search for a cap, whose sheets
/// cut each other as at any other meeting of two blends.
///
/// # Cost
/// Quadratic in the ends at a cross section, which are few per fillet; a sorted map keeps the result deterministic.
fn rims_passing_each_other(world: &World, sections: &BTreeMap<(usize, usize), SectionEnd>) -> BTreeSet<(usize, usize)> {
    let rim = |section: &SectionEnd, side: usize| {
        let x = world.edge(section.along[side]?);
        let at_vertex = if x.start().is_some_and(|w| w.id() == section.vertex) {
            x.t0()
        } else {
            x.t1()
        };
        let corner = match section.on[side] {
            CornerOn::Edge(_, s) => s,
            CornerOn::Vertex(_) => x.t0() + x.t1() - at_vertex,
            CornerOn::Nothing => return None,
        };
        Some((x.id(), at_vertex, corner))
    };
    let mut crossing = BTreeSet::new();
    for (&a, first) in sections {
        for (&b, second) in sections.range((Bound::Excluded(a), Bound::Unbounded)) {
            for (p, q) in (0..2).flat_map(|p| (0..2).map(move |q| (p, q))) {
                let (Some(r), Some(s)) = (rim(first, p), rim(second, q)) else {
                    continue;
                };
                let away = compare_parameters(r.1, s.1);
                let passes = r.0 == s.0
                    && match away {
                        Comparison::Within => false,
                        // The rim from the lower end against the rim from the higher one.
                        Comparison::Less => compare_parameters(s.2, r.2) == Comparison::Less,
                        Comparison::Greater => compare_parameters(r.2, s.2) == Comparison::Less,
                    };
                if passes {
                    crossing.insert(a);
                    crossing.insert(b);
                }
            }
        }
    }
    crossing
}

/// Which end at a cross section [`Builder::end_at_cross_section`] is asked for.
#[derive(Clone, Copy, PartialEq, Eq)]
enum SectionAsked {
    /// After the search for a cap found none: a contact curve stays on its support up to the end of the sheet.
    Fallback {
        /// The Vertex has no competing end or the incident pair can share a section.
        can_move: bool,
    },
    /// A contact reaches a rim at the terminal station, independently of any later crossing.
    AtRim,
    /// Both contacts leave across rims through the Vertex, each at its own station.
    AtCrease,
}

/// The corners of the sheet while it is built, each place once, on the objects of `world`.
struct Corners<'w> {
    world: &'w World,
    corners: Vec<SheetCorner>,
}

impl Corners<'_> {
    /// The corner at `position` on `on`, with at least the tolerance `tol` of the curves of the sheet that end there.
    /// A corner is a place: a known corner within both tolerances is the same corner, whatever each was found on
    /// (three contact curves crossing in one point meet there pairwise, B6, and make one corner), unless both lie on
    /// different objects of the body that do not meet there: two vertices, two edges, or an edge and a vertex that is
    /// none of its ends. The corner keeps the most specific of the two carriers ([`CornerOn::merged`]) and, where that
    /// is the new one, its position; its tolerance encloses both. A corner whose tolerance exceeds the local tolerance
    /// of the model is no place to join (the sewing fails it with `ToleranceExceeded`): it joins only a corner on the
    /// same vertex or edge. So a place found once on an edge of the body and once on nothing is one corner.
    ///
    /// The tolerance encloses every curve that ends there, those of the body too ([`Corners::enclosing`]).
    ///
    /// # Preconditions
    /// The vertex or edge of `on` is an object of the world; `tol` ≥ 0.
    ///
    /// # Cost
    /// O(corners) per corner added, an evaluation of an edge.
    fn add(&mut self, position: pm_numerics::Vec3, tol: f64, on: CornerOn) -> usize {
        let tol = self.enclosing(position, tol, on);
        let world = self.world;
        // A tolerance beyond the model makes no place: such a corner fails the sewing (C1), and it swallows no other.
        let modelled = |t: f64| !exceeds_local_tolerance(t);
        let known = self.corners.iter().position(|c| {
            c.on.merged(on, world).is_some()
                && match (c.on, on) {
                    (CornerOn::Vertex(a), CornerOn::Vertex(b)) => a == b,
                    // On one edge, whatever the tolerances.
                    (CornerOn::Edge(x, _), CornerOn::Edge(y, _)) if x == y => {
                        c.position.coincides(position, c.tol + tol)
                    }
                    _ if !modelled(c.tol) || !modelled(tol) => false,
                    _ => c.position.coincides(position, c.tol + tol),
                }
        });
        if let Some(i) = known {
            let corner = &mut self.corners[i];
            let merged = corner
                .on
                .merged(on, world)
                .expect("a corner found by its merged carrier has one");
            let gap = corner.position.dist(position);
            if merged == corner.on {
                corner.tol = larger_tolerance(larger_tolerance(corner.tol, tol), gap);
            } else {
                // The new carrier is the more specific one: the corner moves to its place, and its tolerance encloses
                // the curves that ended at the place before.
                corner.tol = larger_tolerance(tol, corner.tol + gap);
                corner.position = position;
                corner.on = merged;
            }
            return i;
        }
        self.corners.push(SheetCorner { position, tol, on });
        self.corners.len() - 1
    }

    /// Widens the tolerance of `corner` so that it encloses the end `position` of a curve of the sheet with the
    /// tolerance `tol` of that curve: at least the distance of the end from the corner plus `tol`. Returns the
    /// tolerance of the corner after. Where a second piece ends at a joint whose corners the piece before placed
    /// ([`Builder::widen_to_blend`]).
    ///
    /// # Preconditions
    /// `corner` is a corner of the sheet; `tol` ≥ 0.
    fn enclose(&mut self, corner: usize, position: pm_numerics::Vec3, tol: f64) -> f64 {
        assert!(
            compare_exact(tol, 0.0, "a tolerance against zero, a precondition checked as given") != Ordering::Less,
            "a tolerance is not negative, got {tol}"
        );
        let c = &mut self.corners[corner];
        c.tol = larger_tolerance(c.tol, c.position.dist(position) + tol);
        c.tol
    }

    /// The tolerance of a corner at `position` on `on` whose curves of the sheet end within `tol` of it: at a vertex
    /// of the body also the ball of the vertex, at the place t of an edge of the body also the tube of the edge there
    /// (the distance from the point of its curve at t plus its tolerance), at least the linear resolution. C1 splits
    /// the edge at t with the vertex of the corner, and both pieces end there: the vertex has to hold the end of the
    /// curve of the edge as well as the ends of the curves of the sheet. The tolerance comes from the objects of the
    /// body as well, not only from the deviation of the curves of the sheet: the corner where a contact curve crosses
    /// an edge of its support lies on the contact curve, which meets the edge only within the tolerance of the edge.
    ///
    /// # Cost
    /// One evaluation of the curve of an edge.
    fn enclosing(&self, position: pm_numerics::Vec3, tol: f64, on: CornerOn) -> f64 {
        let body = match on {
            CornerOn::Nothing => 0.0,
            CornerOn::Vertex(v) => {
                let vertex = self.world.vertex(v);
                position.dist(vertex.point()) + vertex.tolerance()
            }
            CornerOn::Edge(e, t) => {
                let edge = self.world.edge(e);
                position.dist(edge.curve().eval(t)) + edge.tolerance()
            }
        };
        floored_tolerance(larger_tolerance(tol, body))
    }
}

/// What phase B found for the chains of a round.
pub(super) enum Tracing {
    /// The sheet, ready to be sewn; boxed, the other variant is one ID.
    Traced(Box<Traced>),
    /// The strip of the blend along the edge overlaps one of different convexity (B6): the chains need two rounds,
    /// and nothing of the sheet is kept.
    Overlap(EdgeId),
}

/// Certifies the walls beside the springs of every fitted curvature strip among `pieces` ([`TracedPiece::spring_zone`]),
/// both sides of each, and keeps the two zones with the piece. The checks are independent: side by side on the threads
/// of the pool, up to the first that fails in the order of the pieces and of their sides, whose failure is that of the
/// checks one after the other.
///
/// # Errors
/// The first failed support proof, which retains the Edge and interval.
///
/// # Cost
/// Two wall checks per fitted curvature strip; the two zones of a piece share a single allocation over the lifetime of
/// the piece.
fn verify_springs(pieces: &mut [TracedPiece], world: &World) -> Result<(), BlendError> {
    let checks: Vec<(usize, SupportSide)> = pieces
        .iter()
        .enumerate()
        .filter(|(_, piece)| piece.blended.curvature().is_some())
        .flat_map(|(i, _)| [(i, SupportSide::Left), (i, SupportSide::Right)])
        .collect();
    let proven = pm_trace::map_slots_until(
        Module::Operations,
        &checks,
        |&(i, side)| {
            pieces[i]
                .spring_zone(world, side)
                .expect("only fitted curvature strips are checked")
        },
        Result::is_err,
    );
    let mut zones = Vec::with_capacity(proven.len());
    for zone in proven {
        zones.push(zone?);
    }
    let (pairs, _) = checks.as_chunks::<2>();
    let (sides, _) = zones.as_chunks::<2>();
    for ([(i, _), _], &both) in pairs.iter().zip(sides) {
        pieces[*i].zones = Some(Arc::new(both));
    }
    Ok(())
}

/// Into how many parts a stretch between two contact curves is divided to ask where its chords lead
/// ([`verify_chords`]). They leave the body first at an end of the stretch, which is asked itself, or where a support
/// bends the most; what a part between two places hides is left to the check of the material.
const CHORD_PARTS: usize = 16;

/// Checks that the chord of every chamfer measured from its edge leads from both contact points into the material, on a
/// concave edge into the air, wherever both lie on their faces. The lengths determine the two points there, one on
/// each face, and with them the chord. So where it leads out over a face, as over a hollow round whose bottom the
/// contact point has passed, there is no chamfer of these lengths: a proof, which asks nothing of the rest of the band.
/// Beyond an end of the edge the lengths ask for nothing: there the band only goes on until something closes it.
///
/// # Errors
/// - [`BlendError::NoSection`] as a geometric limit at the place of an edge where a chord leads out ([`leads_out`]) the
///   farthest, measured at the other contact point from the tangent plane of the face.
/// - [`BlendError::CannotExtend`] where chords lead out only beyond the ends of the edges, for the edge of the farthest.
///
/// # Cost
/// [`chord_out`] for the edge and for what lies beyond either end of it, per stretch between two contact curves.
fn verify_chords(traced: &Traced, world: &World) -> Result<(), BlendError> {
    let (mut on_the_edges, mut beyond_them) = (None, None);
    for (piece, rim) in traced.pieces.iter().zip(&traced.sheet.pieces) {
        if piece.blended.edge_chord().is_none() {
            continue;
        }
        // The edge is asked by itself, so that its ends are places asked.
        let edge = world.edge(piece.edge);
        let (along, beyond) = if edge.is_ring() {
            (Range::ALL, Vec::new())
        } else {
            let before = Range::new(f64::NEG_INFINITY, edge.t0());
            let behind = Range::new(edge.t1(), f64::INFINITY);
            (Range::new(edge.t0(), edge.t1()), vec![before, behind])
        };
        let on_faces = |side: BlendSide| {
            rim.contacts.iter().filter_map(move |&(c, of)| {
                let curve = &traced.sheet.curves[c];
                match &curve.kind {
                    SheetCurveKind::Contact(face, place) if of == side => Some((curve, *face, place)),
                    _ => None,
                }
            })
        };
        for left in on_faces(BlendSide::Left) {
            for right in on_faces(BlendSide::Right) {
                let out = |zone| chord_out(world, piece, [left, right], zone);
                on_the_edges = ChordOut::farther(on_the_edges, out(along));
                for &zone in &beyond {
                    beyond_them = ChordOut::farther(beyond_them, out(zone));
                }
            }
        }
    }
    match (on_the_edges, beyond_them) {
        (Some(ChordOut { edge, u, .. }), _) => Err(BlendError::NoSection(edge, SectionStop::limit(u))),
        (None, Some(ChordOut { edge, .. })) => Err(BlendError::CannotExtend(
            ExtendTarget::Edge(edge),
            DomainLimit::NoSection,
        )),
        (None, None) => Ok(()),
    }
}

/// The chord of a chamfer measured from its edge that leads out over a face ([`leads_out`]) the farthest, among those
/// at the places of `zone`, a range of the parameter of the edge, at which both `contacts` of the piece lie on their
/// faces: each its curve, its face and the curve on that face. Empty where none leads out.
///
/// # Cost
/// `CHORD_PARTS` + 1 evaluations of both curves and of the normals of both faces; where a chord rises over a tangent
/// plane by more than at the places before, [`leads_out`].
fn chord_out(
    world: &World,
    piece: &TracedPiece,
    contacts: [(&SheetCurve, FaceId, &PCurve); 2],
    zone: Range,
) -> Option<ChordOut> {
    let [left, right] = contacts.map(|(curve, ..)| Range::new(curve.t0, curve.t1));
    let stretch = left.overlap(right)?.overlap(zone)?;
    let tol = contacts[0].0.tol + contacts[1].0.tol;
    let into = if piece.convex { -1.0 } else { 1.0 };
    let mut farthest = None;
    for u in part_bounds(stretch.lo(), stretch.hi(), CHORD_PARTS) {
        let points = contacts.map(|(curve, ..)| curve.curve.eval(u));
        for (own, (_, face, place)) in contacts.into_iter().enumerate() {
            let face = world.face(face);
            let chord = (points[own], points[1 - own]);
            let depth = (chord.1 - chord.0).dot(face.normal(place.eval(u))) * into;
            let out = ChordOut {
                depth,
                edge: piece.edge,
                u,
            };
            if out.is_farther_than(farthest.as_ref()) && leads_out(face, chord, (depth, into), tol) {
                farthest = Some(out);
            }
        }
    }
    farthest
}

/// A chord of a chamfer that leads out over a face ([`verify_chords`]).
struct ChordOut {
    /// How deep the other contact point lies below the tangent plane of the face at the one the chord leaves it from,
    /// less than 0 where it lies over it.
    depth: f64,
    edge: EdgeId,
    /// The place of the chord by the parameter of the edge.
    u: f64,
}

impl ChordOut {
    /// Whether it leads out farther than `other`, or there is no other.
    fn is_farther_than(&self, other: Option<&ChordOut>) -> bool {
        other.is_none_or(|other| {
            compare_exact(
                self.depth,
                other.depth,
                "how far two chords lead out, of which the farther is reported; a tie keeps the first",
            ) == Ordering::Less
        })
    }

    /// The one of two that leads out farther, the first where both lead out as far.
    fn farther(first: Option<ChordOut>, second: Option<ChordOut>) -> Option<ChordOut> {
        match second {
            Some(second) if second.is_farther_than(first.as_ref()) => Some(second),
            _ => first,
        }
    }
}

/// The phase B of the chains in general, see the module; stops where strips of different convexity overlap. `along`
/// holds the continuations of the edges for this trace, a new one per round, and tells afterwards what it met. `later`
/// are the edges the call rounds in later rounds, on the body as it is now: an end of a chain where such an edge ends or
/// goes on takes no cap of its own ([`cap_points`]), the sheet reaches beyond it.
///
/// # Errors
/// [`BlendError::NoSection`], a geometric limit on a closed chain where the supports alone prove one ([`reported`]);
/// [`BlendError::NoCap`] where a contact curve does not leave its support within the extension beyond the end of its
/// chain; [`BlendError::CannotExtend`] where a blend surface ends before the extension; [`BlendError::Overflow`] where
/// the options allow no resolution of an overflow; [`BlendError::IntersectionFailed`] where a crossing fails;
/// [`BlendError::WallBeyondEnd`] where the sheet with a flat end Face in front of a wall cannot be finished or verified;
/// [`BlendError::Unsupported`] for what this path does not resolve (see the module).
///
/// # Cost
/// Per edge B1, two contact curves over its piece and their crossings with the loops of their supports.
pub(super) fn trace(
    world: &World,
    chains: &[Chain],
    later: &[EdgeId],
    options: &BlendOptions,
    along: &Continuations,
) -> Result<Tracing, BlendError> {
    let mut tried = EndsTried::default();
    let mut first = None;
    let mut options = options.clone();
    loop {
        match trace_reaching(world, chains, later, &options, &tried, along, &mut first) {
            Ok(Attempt::Done(mut tracing)) => {
                if let Tracing::Traced(traced) = &mut tracing {
                    verify_springs(&mut traced.pieces, world)
                        .map_err(|failure| traced.known_failure().unwrap_or(failure))?;
                    verify_chords(traced, world)?;
                    traced.first_rejection = first;
                }
                return Ok(tracing);
            }
            Ok(Attempt::Farther(end, length, failure)) => {
                first.get_or_insert(failure);
                tried.farther.insert(end, length);
            }
            Ok(Attempt::NoRoll(edge, failure)) => {
                first.get_or_insert(failure);
                options.no_roll_edges.push(edge);
            }
            Ok(Attempt::NotchBeside(edges)) => options.no_roll_edges.extend(edges),
            // The table of overflows asks for a ball along an edge, and no piece along it can be built (the contact
            // curve only touches the edge, or lies beyond it from the start): as for a ball that does not get on.
            Err(failure @ BlendError::Unsupported(BlendUnsupported::Overflow(_, crossed)))
                if options.overflow.notch
                    && !options.cliff_edges.contains(&crossed)
                    && !options.no_roll_edges.contains(&crossed) =>
            {
                first.get_or_insert(failure);
                options.no_roll_edges.push(crossed);
            }
            Err(BlendError::Unsupported(BlendUnsupported::Overflow(edge, crossed))) if keeps_or_fails(&options) => {
                return Err(reported(
                    world,
                    chains,
                    first.unwrap_or(BlendError::Overflow(edge, crossed)),
                ));
            }
            // The band is traced, and what lies beyond its flat end Face is an answer of its own.
            Err(failure @ BlendError::WallBeyondEnd(..)) => return Err(failure),
            // A sheet reaching farther or a notch is one more try: its failure says less than the first.
            Err(failure) => return Err(reported(world, chains, first.unwrap_or(failure))),
        }
    }
}

/// The failure `failure` of the round of `chains` as the operation reports it, once no construction builds the band.
/// The band of a closed chain on which the blend runs out nowhere has no end: nothing but its own run ends it. So there
/// the supports alone may prove that the round has no cross section at a place ([`ball_on`]). Where the ball fits
/// nowhere along the chain ([`fits_nowhere`]) and the chain bounds a Face alone ([`bounded_by`]), that place is the
/// geometric limit of the round: nothing of its contact curve on that Face is left. Where it fits at other places, or
/// that is not known, or the Faces have other loops, which can end the band before it comes to its contact point, the
/// round folds there ([`BlendUnsupported::Fold`]), which says nothing of the size. Any other failure is reported as it
/// is: on any other chain an end, a run-out or a neighbour may end the band before such a place, so there the unresolved
/// calculation stays.
///
/// A chamfer measured from its Edge has its contact points at every place of it, on any chain. So the places at which
/// its construction failed may prove that there is none ([`refusal`]), wherever the band ends, and where it folds as
/// well: a contact point beyond the axis is one, and the cross sections of other places take away what it leaves.
/// Around a ring that bounds a cone alone there is none as well where the contact point would lie beyond its apex, all
/// around: every point of the cone lies closer to the ring ([`takes_a_face_whole`]).
///
/// # Cost
/// O(edges of the chains), and for an unresolved [`BlendError::NoSection`] or a fold the refusal at the failing places,
/// for the former on a closed chain what is asked of the ball ([`ball_on`], [`fits_nowhere`]).
fn reported(world: &World, chains: &[Chain], failure: BlendError) -> BlendError {
    let (edge, stop) = match &failure {
        BlendError::NoSection(edge, stop) if stop.rejection.is_some() => (*edge, Some(stop)),
        BlendError::Unsupported(BlendUnsupported::Fold(edge)) => (*edge, None),
        _ => return failure,
    };
    let Some(chain) = chains.iter().find(|c| c.edges.contains(&edge)) else {
        return failure;
    };
    if let Some(SectionStop {
        at,
        rejection: Some(SectionRejection::Supports {
            ends_at_axis: Some(side),
        }),
        ..
    }) = stop
        && encloses(world, (edge, chain), *side).is_some()
    {
        return BlendError::NoSection(edge, SectionStop::limit(*at));
    }
    let section = chain.section_along(edge);
    let places = failing_places(world.edge(edge), stop);
    if let Some(refusal) = refusal(world, (edge, chain.convex), &section, places) {
        return refusal;
    }
    if stop.is_none() || !chain.closed || chain.run_outs.values().flatten().any(Option::is_some) {
        return failure;
    }
    let Some(radius) = section.constant_ball_radius() else {
        return failure;
    };
    let (Some((at, place)), room) = ball_on(world, chain, edge, radius) else {
        return failure;
    };
    let mut faces = chain.edges.iter().flat_map(|&e| world.edge(e).faces());
    if faces.any(|face| bounded_by(face, chain))
        && fits_nowhere(room, radius, |radius| ball_on(world, chain, edge, radius).1)
    {
        BlendError::NoSection(at, SectionStop::limit(place))
    } else {
        BlendError::Unsupported(BlendUnsupported::Fold(at))
    }
}

/// Whether the ball of the radius `radius` fits nowhere on a closed chain, where the walk along it tells `room`. Where
/// that is untold, smaller balls are asked, `ball` giving the room of the one of a radius ([`ball_on`]): a ball that
/// fits holds the ball of every smaller radius that touches one support where it does, and rolled from there towards the
/// Edges that one meets the other support before it comes to them, so it touches both and fits as well. So where a
/// smaller ball fits nowhere, the larger one does not either. The contacts of a ball many times larger than a rod lie so
/// far along its wall that the walk does not come around the rim, those of a ball a little larger than the rod lie
/// beside it.
///
/// # Cost
/// That of `ball` for the radii asked, none where `room` tells it: halved until a ball tells it, at most
/// [`SMALLER_BALLS`] times.
fn fits_nowhere(room: Room, radius: f64, ball: impl Fn(f64) -> Room) -> bool {
    let (mut room, mut radius) = (room, radius);
    for _ in 0..SMALLER_BALLS {
        if room != Room::Untold {
            break;
        }
        radius /= 2.0;
        room = ball(radius);
    }
    room == Room::Nowhere
}

/// What is told of the ball of the radius `radius` along the closed chain `chain`, asked of its Edge `from` first and
/// then of the others in their order ([`ball_along`]): the first place at which the supports alone prove that the round
/// has no cross section, and whether the ball fits somewhere on the chain.
///
/// # Preconditions
/// `from` is an Edge of `chain`, on which the blend runs out nowhere.
///
/// # Cost
/// That of [`ball_along`] per Edge, up to where both a place without a cross section and one where the ball fits are
/// known.
fn ball_on(world: &World, chain: &Chain, from: EdgeId, radius: f64) -> (Option<(EdgeId, f64)>, Room) {
    let first = chain
        .edges
        .iter()
        .position(|&e| e == from)
        .expect("the chain holds the Edge it was found by");
    let beside: BTreeSet<FaceId> = chain
        .edges
        .iter()
        .flat_map(|&e| world.edge(e).faces())
        .map(FaceRef::id)
        .collect();
    let (mut crossed, mut room) = (None, Room::Nowhere);
    for &e in chain.edges[first..].iter().chain(&chain.edges[..first]) {
        let ball = ball_along(world, (e, chain.convex), &beside, radius);
        crossed = crossed.or(ball.crosses_at.map(|at| (e, at)));
        room = room.with(ball.room);
        if crossed.is_some() && room == Room::Somewhere {
            break;
        }
    }
    (crossed, room)
}

/// The places in the range of `edge` to ask why the construction of its blend failed, in this order.
///
/// | It ended | The places |
/// |---|---|
/// | At `stop`, in a calculation that sought a place | That one, half the way back to the last one it had, then that one |
/// | At `stop`, in one that names no place | Where the cross sections ended |
/// | On the surfaces of the supports alone, or at a fold (without `stop`) | The ends of the edge and those between its [`ASKED_PARTS`] parts |
///
/// # Cost
/// O(1), no allocation.
fn failing_places(edge: EdgeRef<'_>, stop: Option<&SectionStop>) -> impl Iterator<Item = f64> {
    let named = stop.and_then(|stop| match stop.rejection {
        Some(SectionRejection::Solve { at, .. } | SectionRejection::Layout { at, .. }) => Some((stop.at, at)),
        Some(SectionRejection::March { from, to, .. }) => Some((from, to)),
        Some(SectionRejection::Fit { interval, .. }) => Some(interval),
        // The faces beside the edge differ from place to place, not their surfaces.
        Some(SectionRejection::Supports { .. }) => None,
        Some(
            SectionRejection::Inverse { .. }
            | SectionRejection::Spring { .. }
            | SectionRejection::Departure { .. }
            | SectionRejection::Spine { .. }
            | SectionRejection::Domain(_)
            | SectionRejection::Guide
            | SectionRejection::Interpolation(_)
            | SectionRejection::Contact(_),
        )
        | None => Some((stop.at, stop.at)),
    });
    let range = Range::new(edge.t0(), edge.t1());
    let everywhere = named.is_none().then(|| part_bounds(edge.t0(), edge.t1(), ASKED_PARTS));
    named
        .into_iter()
        .flat_map(|(had, sought)| [sought, (had + sought) / 2.0, had])
        .filter(move |&t| match range.holds(t) {
            Placement::Within => true,
            Placement::Before | Placement::Beyond => false,
        })
        .chain(everywhere.into_iter().flatten())
}

/// What the supports of the round of the radius `radius` along `edge`, on the convex or the concave side as `convex`
/// says, tell of its ball ([`BlendSurface::ball_along`]): the first place at which it has no cross section, from the
/// start of the Edge on, and whether the ball fits somewhere along the Edge, crossing none of the Faces `beside`.
///
/// # Preconditions
/// The blend runs out at neither end of `edge`, and `beside` holds the Faces of the Edge.
///
/// # Cost
/// That of [`BlendSurface::ball_along`] over the Edge, with the distances from the centre of a ball to the Faces
/// `beside` as its clearance.
fn ball_along(world: &World, (edge, convex): (EdgeId, bool), beside: &BTreeSet<FaceId>, radius: f64) -> BallAlong {
    let e = world.edge(edge);
    let [left, right] = support_lanes(e, convex);
    let range = (e.t0(), e.t1());
    BlendSurface::ball_along(
        [edge_support(left, convex), edge_support(right, convex)],
        radius,
        e.curve().clone(),
        range,
        [left.pcurve().eval(range.0), right.pcurve().eval(range.0)],
        |centre| {
            // The Faces that the ball touches lie at the radius.
            beside.iter().fold(radius, |nearest, &face| {
                world.face(face).distance_below(centre, nearest).unwrap_or(nearest)
            })
        },
    )
}

/// What the earlier passes of [`trace_reaching`] found out about the open ends of the chains, each named by its edge
/// and the end of it (0 at t0, 1 at t1).
#[derive(Default)]
struct EndsTried {
    /// The ends beyond which the sheet reaches farther than the estimate, with the length ([`Attempt::Farther`]).
    farther: BTreeMap<(EdgeId, usize), f64>,
}

/// How one pass of [`trace_reaching`] ended.
enum Attempt {
    /// With what phase B found.
    Done(Tracing),
    /// An end of a chain whose contact curve stays on its support up to the end of its extension, and that neither a
    /// cap nor the end at the cross section closes: the phase runs again with the sheet reaching this length beyond it.
    /// With the failure of the search for a cap, which stands if that fails too.
    Farther((EdgeId, usize), f64, BlendError),
    /// A ball that the table of overflows sends along this edge does not get on along it: the phase runs again, with
    /// the blend notching over it. With the failure of the ball, which stands if that fails too.
    NoRoll(EdgeId, BlendError),
    /// Balls roll along these edges of supports over which blends beside them notch ([`kept_beside_a_notch`]): the
    /// phase runs again, with all of them notching.
    NotchBeside(Vec<EdgeId>),
}

/// The longest way a contact curve can run on the supports of the piece `piece` from the vertex `v`, to where it has
/// left them for good: from `v` to the farthest corner of the boxes of the edges of its supports, and one width beyond,
/// so that the cut across the band lies inside the sheet. An estimate for a curved contact curve, as the reach itself.
///
/// # Cost
/// O(edges of the two supports).
fn support_span(world: &World, piece: &TracedPiece, v: VertexId) -> f64 {
    let origin = world.vertex(v).point();
    let far = piece
        .supports
        .iter()
        .flat_map(|&support| world.face(support).edges())
        .flat_map(|e| {
            let b = e.space_box();
            [origin.dist(b.min), origin.dist(b.max)]
        });
    largest_exact(
        far,
        0.0,
        "distances to corners of boxes, the largest of which bounds the way; a tie changes nothing",
    ) + piece.width
}

/// Independent constructions on the selected Edges. The index of
/// `rolling` is the index of its band in `blends`. The two remaining
/// groups keep the original rejection until a neighbour takes them.
#[derive(Clone)]
struct Rolls {
    rolling: Vec<(usize, EdgeId)>,
    blends: Vec<EdgeBlended>,
    standing: Vec<(usize, EdgeId, BlendError)>,
    unseeded: Vec<(usize, EdgeId, BlendError)>,
}

/// Trace with the prescribed sheet reaches. Keep each ordered guide that
/// carries its sections. A numerical rejection on a constant circular
/// chain leaves its physical joint positions to be established by the
/// contact walk. Each such chain changes coordinate at most once.
///
/// # Errors
/// Those of [`trace`]. The first rejection survives further attempts.
///
/// # Cost
/// One initial fit per Edge. Each trace uses a working copy of the
/// descriptors while a chain can still change its guide. The fitted
/// Surfaces are shared. Each chain can require one additional pass.
fn trace_reaching(
    world: &World,
    chains: &[Chain],
    later: &[EdgeId],
    options: &BlendOptions,
    tried: &EndsTried,
    along: &Continuations,
    first: &mut Option<BlendError>,
) -> Result<Attempt, BlendError> {
    let mut edges: Vec<(usize, EdgeId)> = Vec::new();
    for (c, chain) in chains.iter().enumerate() {
        for &edge in &chain.edges {
            edges.push((c, edge));
        }
    }
    let mut blends = Vec::with_capacity(edges.len());
    // The edges without a cross section whose ball stands still on an earlier round, with their failure, which stands
    // if no corner ([`standing_corner`]) takes them.
    let mut standing: Vec<(usize, EdgeId, BlendError)> = Vec::new();
    let mut rolling = Vec::with_capacity(edges.len());
    // The edges whose blend has no cross section on their faces, with that failure: the ball stands on the faces a
    // neighbour at a joint gives it, where one has a blend ([`seeded_blend_of_edge`]).
    let mut unseeded: Vec<(usize, EdgeId, BlendError)> = Vec::new();
    for &(c, edge) in &edges {
        match Trace::span(Span::BlendOfEdge, Module::Operations, || {
            blend_of_edge(world, edge, &chains[c], along)
        }) {
            Ok(blend) => {
                blends.push(blend);
                rolling.push((c, edge));
            }
            Err(unblended) => {
                let sectionless = matches!(unblended, Unblended::NoSection(_));
                let failure = unblended.failure();
                if matches!(
                    failure,
                    BlendError::NoSection(..) | BlendError::Unsupported(BlendUnsupported::RunOut(_))
                ) && !rounds_under_a_standing_ball(world, edge, &chains[c]).is_empty()
                {
                    standing.push((c, edge, failure));
                } else if sectionless {
                    unseeded.push((c, edge, failure));
                } else {
                    return Err(failure);
                }
            }
        }
    }
    let mut rolls = Rolls {
        rolling,
        blends,
        standing,
        unseeded,
    };
    let mut pending: BTreeSet<_> = chains
        .iter()
        .enumerate()
        .filter(|(_, chain)| {
            !chain.joints.is_empty() && chain.constant_section().and_then(|s| s.constant_size()).is_some()
        })
        .map(|(i, _)| i)
        .collect();
    let attempt = |bands| trace_guided(world, chains, later, options, tried, along, bands);
    while !pending.is_empty() {
        let result = attempt(rolls.clone());
        let Err(BlendError::NoSection(edge, stop)) = &result else {
            return result;
        };
        let Some(i) = chains.iter().position(|c| c.edges.contains(edge)) else {
            return result;
        };
        if stop.rejection.is_none() || !pending.remove(&i) {
            return result;
        }
        first.get_or_insert(BlendError::NoSection(*edge, *stop));
        if !rolls.resolve(world, i, &chains[i])? {
            return result;
        }
    }
    attempt(rolls)
}

/// Trace the ordered coordinates, using the physical limits of a chain
/// whose nominal planes could not carry its contact transitions.
#[allow(clippy::too_many_lines, reason = "the steps of phase B in their order")]
fn trace_guided(
    world: &World,
    chains: &[Chain],
    later: &[EdgeId],
    options: &BlendOptions,
    tried: &EndsTried,
    along: &Continuations,
    rolls: Rolls,
) -> Result<Attempt, BlendError> {
    let Rolls {
        mut rolling,
        mut blends,
        standing,
        mut unseeded,
    } = rolls;
    // A ball that stands still ends blends beside it. Where nothing joins its run there is no such blend, and the ball
    // may stand on another face as that of any edge without a cross section.
    let still: BTreeSet<EdgeId> = standing.iter().map(|&(_, e, _)| e).collect();
    let (standing, alone): (Vec<_>, Vec<_>) = standing.into_iter().partition(|&(c, edge, _)| {
        let (_, joined) = standing_run(&chains[c], edge, |e| still.contains(&e));
        !joined.is_empty()
    });
    unseeded.extend(alone);
    // An edge seeded by a neighbour is the neighbour of the next one along the chain: the seeds go round until none
    // is found.
    loop {
        let mut seeded = false;
        let mut left = Vec::with_capacity(unseeded.len());
        for (c, edge, failure) in unseeded {
            let blend = Trace::span(Span::BlendOfEdge, Module::Operations, || {
                seeded_blend_of_edge(world, options, (edge, &chains[c]), (&rolling, &blends), along)
            })?;
            match blend {
                Some(blend) => {
                    blends.push(blend);
                    rolling.push((c, edge));
                    seeded = true;
                }
                None => left.push((c, edge, failure)),
            }
        }
        unseeded = left;
        if seeded {
            continue;
        }
        // No neighbour gives the ball a place: it may stand behind a face of the edge that it clears. That blend is a
        // neighbour for the others.
        let found = unseeded.iter().enumerate().find_map(|(n, &(c, edge, _))| {
            let blend = Trace::span(Span::BlendOfEdge, Module::Operations, || {
                blend_across_a_face(world, options, (edge, &chains[c]), along)
            })?;
            Some((n, blend))
        });
        let Some((n, blend)) = found else {
            break;
        };
        let (c, edge, _) = unseeded.remove(n);
        blends.push(blend);
        rolling.push((c, edge));
    }
    if let Some((_, _, failure)) = unseeded.into_iter().next() {
        return Err(failure);
    }
    let mut edges = rolling;
    let index_of: BTreeMap<EdgeId, usize> = edges.iter().enumerate().map(|(i, &(_, e))| (e, i)).collect();
    let mut ends: Vec<[PieceEnd; 2]> = Vec::with_capacity(edges.len());
    for (i, &(c, edge)) in edges.iter().enumerate() {
        let e = world.edge(edge);
        if e.is_ring() {
            ends.push([PieceEnd::Around; 2]);
            continue;
        }
        let mut at = [None, None];
        for joint in &chains[c].joints {
            let [first, second] = joint.ends;
            for (mine, other) in [(first, second), (second, first)] {
                if mine.0 == edge
                    && let Some(&j) = index_of.get(&other.0)
                {
                    at[usize::from(mine.1)] = Some(PieceEnd::Joint(j, usize::from(other.1)));
                }
            }
        }
        let vertex = |k: usize| {
            if k == 0 { e.start() } else { e.end() }
                .expect("an edge that is no ring has vertices")
                .id()
        };
        ends.push([0, 1].map(|k| {
            at[k].unwrap_or(match blends[i].run_outs[k] {
                None => PieceEnd::Open(vertex(k)),
                Some(RunOut::Tangent | RunOut::Point) => PieceEnd::RunOut(vertex(k), None),
                Some(RunOut::Section(face)) => PieceEnd::RunOut(
                    vertex(k),
                    Some(
                        blends[i]
                            .faces
                            .iter()
                            .position(|&f| f == face)
                            .expect("phase A names a face of the edge as the support of the cross section"),
                    ),
                ),
            })
        }));
    }
    // A blend that ends on its edge before an end ([`EdgeBlended::ends_before`]) is carried on to that end by the walk
    // beyond the change of support before, which goes on to the piece joined there; without one the ball does not
    // fit there.
    for (i, &(_, edge)) in edges.iter().enumerate() {
        if let Some(end) = &blends[i].ends_before
            && !matches!(ends[i][usize::from(end.upper)], PieceEnd::Joint(..))
        {
            return Err(BlendError::NoSection(edge, end.stop));
        }
    }
    let unjoined = trimmed_folds(&edges, &blends, &ends)?;
    // B5, the corners: per vertex where three or more chains end, a sphere where one fits. The ends there end at
    // the cross sections through its centre instead of reaching beyond the vertex.
    let mut spheres: Vec<SphereCorner> = Vec::new();
    let mut corner_at: BTreeMap<(usize, usize), f64> = BTreeMap::new();
    let mut left = standing;
    while let Some((c, edge, failure)) = left.pop() {
        let chain = &chains[c];
        let (run, joined) = standing_run(chain, edge, |e| !index_of.contains_key(&e));
        left.retain(|(_, e, _)| !run.contains(e));
        let here: Vec<(usize, usize)> = joined
            .iter()
            .map(|&(e, upper)| (index_of[&e], usize::from(upper)))
            .collect();
        let Some((corner, at)) = standing_corner(world, run, &here, &edges, &blends, chain) else {
            return Err(failure);
        };
        for (&(i, k), &u) in here.iter().zip(&at) {
            ends[i][k] = PieceEnd::Corner(spheres.len());
            corner_at.insert((i, k), u);
        }
        spheres.push(corner);
    }
    let open: BTreeSet<VertexId> = ends
        .iter()
        .flatten()
        .filter_map(|e| match *e {
            PieceEnd::Open(v) => Some(v),
            PieceEnd::Joint(..)
            | PieceEnd::Mitre(..)
            | PieceEnd::Cap
            | PieceEnd::Section
            | PieceEnd::RunOut(..)
            | PieceEnd::Corner(_)
            | PieceEnd::Around => None,
        })
        .collect();
    let mut ridges = Vec::new();
    let mut consumed: BTreeSet<usize> = BTreeSet::new();
    for v in open {
        let here: Vec<(usize, usize)> = (0..edges.len())
            .flat_map(|i| [(i, 0), (i, 1)])
            .filter(|&(i, k)| matches!(ends[i][k], PieceEnd::Open(w) if w == v))
            .collect();
        let Some(corner) = rolling_corner(world, v, &here, &edges, &blends, chains, (options, along))? else {
            continue;
        };
        let offset = spheres.len();
        for (i, blend) in corner.moved {
            blends[i] = blend;
        }
        for (&(i, k), &(station, u)) in corner.here.iter().zip(&corner.envelope.ends) {
            ends[i][k] = PieceEnd::Corner(offset + station);
            corner_at.insert((i, k), u);
        }
        for i in corner.consumed {
            ends[i] = [PieceEnd::Corner(offset); 2];
            consumed.insert(i);
        }
        let corner = corner.envelope;
        for mut ridge in corner.ridges {
            ridge.ends = ridge.ends.map(|n| n + offset);
            ridges.push(ridge);
        }
        spheres.extend(corner.stations);
    }
    merge_corners_of_vanished_blends(
        &mut edges,
        &mut blends,
        &mut ends,
        &mut spheres,
        &mut corner_at,
        &mut ridges,
        &consumed,
    )?;
    // B4, the caps: per open end at a vertex where no other edge blended in this round or a later one ends or passes,
    // the cap points
    // ([`cap_points`]) where the face that caps it supports no blend of the round (no face of an edge of its chains),
    // which would take a strip of it; the sheet reaches at least as far as the cap asks.
    let blended_edges: BTreeSet<EdgeId> = edges.iter().map(|&(_, e)| e).chain(later.iter().copied()).collect();
    let all_supports: BTreeSet<FaceId> = chains
        .iter()
        .flat_map(|c| &c.edges)
        .flat_map(|&e| world.edge(e).faces().map(|f| f.id()))
        .collect();
    let mut cap_ends: CapEnds = BTreeMap::new();
    // Pair runs that end here and whose supports account for every incident Face. A Face between
    // them needs its own cut. Count the participating Faces through incidence, independently of valence.
    let mut mitre_ends: MitreEnds = BTreeMap::new();
    for (i, &(c, edge)) in edges.iter().enumerate() {
        for (k, &end) in ends[i].iter().enumerate() {
            let PieceEnd::Open(v) = end else {
                continue;
            };
            let section = chains[c].section_along(edge);
            let mut neighbours = world
                .vertex(v)
                .edges()
                .map(|x| x.id())
                .filter(|&x| x != edge && blended_edges.contains(&x));
            let other = neighbours.next();
            if let (Some(other), None) = (other, neighbours.next())
                && let Some(j) = edges.iter().position(|&(_, x)| x == other)
                && ends[j].iter().any(|e| matches!(e, PieceEnd::Open(w) if *w == v))
                && chains[edges[j].0].convex == chains[c].convex
                && world
                    .vertex(v)
                    .edges()
                    .flat_map(|x| x.faces())
                    .all(|f| blends[i].faces.contains(&f.id()) || blends[j].faces.contains(&f.id()))
                && walks_to_contacts(&section)
                && walks_to_contacts(&chains[edges[j].0].section_along(other))
            {
                mitre_ends.insert((edge, v), other);
            }
            let alone = other.is_none();
            if let Some(cap) = alone
                .then(|| cap_points(world, edge, k, (&blends[i], &section, chains[c].convex), along))
                .flatten()
                .filter(|cap| cap.faces.iter().all(|f| !all_supports.contains(f)))
            {
                cap_ends.insert((edge, v), (k, cap));
            }
        }
    }
    let mut builder = Builder::new(world, options, chains, later, along);
    let mut widths: Vec<[f64; 2]> = Vec::with_capacity(edges.len());
    for (i, &(_, edge)) in edges.iter().enumerate() {
        widths.push(end_widths(world, edge, &blends[i])?);
    }
    let mut traced: Vec<TracedPiece> = Vec::with_capacity(edges.len());
    for (i, &(c, edge)) in edges.iter().enumerate() {
        // The extension beyond a vertex where several chains end (a mitre) is measured by the widest strip of the
        // blends there: the strip of the other blend is what the sheet meets beyond the vertex.
        let mut extensions = [SheetReach::default(); 2];
        for (k, extension) in extensions.iter_mut().enumerate() {
            let PieceEnd::Open(v) = ends[i][k] else {
                continue;
            };
            let widest = largest_exact(
                (0..edges.len())
                    .flat_map(|j| [(j, 0), (j, 1)])
                    .filter(|&(j, l)| matches!(ends[j][l], PieceEnd::Open(w) if w == v))
                    .map(|(j, l)| widths[j][l]),
                widths[i][k],
                "widths of strips, the widest of which measures the extension; a tie changes nothing",
            );
            // A next edge almost tangent to the chain caps nothing; the segments decide that end as any other.
            let at_end = cap_reach(world, edge, k, &blends[i], widest)?;
            let (mut need, mut reach) = (at_end.need, at_end.reach);
            // Without a known wall the whole extension is the search interval. With both cap points
            // located the remainder is clearance, even when a contact turns back within it.
            let mut search = reach;
            if let Some((_, cap)) = cap_ends.get(&(edge, v)) {
                need = larger_exact(need, cap.need, "lengths beyond the end; a tie changes nothing");
                search = need;
                reach = larger_exact(reach, need + widest, "lengths beyond the end; a tie changes nothing");
            }
            if let Some(&length) = tried.farther.get(&(edge, k)) {
                [need, search, reach] = [need, search, reach]
                    .map(|distance| larger_exact(distance, length, "lengths beyond the end; a tie changes nothing"));
            }
            *extension = SheetReach { need, search, reach };
            builder.tangent.extend(at_end.tangent.into_iter().map(|x| (edge, k, x)));
            builder.reaches.insert((edge, k), reach);
        }
        // The piece ends at a cross section inside its edge at a corner, and where a contact curve meets the edge while
        // the supports still open, at the cross section through the vertex there.
        let mut cut = [0, 1].map(|k| corner_at.get(&(i, k)).copied());
        for (k, slot) in cut.iter_mut().enumerate() {
            if let (Some(RunOut::Point | RunOut::Section(_)), PieceEnd::RunOut(v, _)) =
                (blends[i].run_outs[k], ends[i][k])
            {
                *slot = Some(closing_place(
                    world.edge(edge),
                    &blends[i].blended,
                    k,
                    world.vertex(v).point(),
                    SectionSearch::RunOut {
                        section: matches!(blends[i].run_outs[k], Some(RunOut::Section(_))),
                    },
                )?);
            }
        }
        let mut piece = Trace::span(Span::BlendPiece, Module::Operations, || {
            builder.piece(edge, c, &blends[i], ends[i], widths[i], extensions, cut)
        })?;
        for (k, end) in ends[i].into_iter().enumerate() {
            if let PieceEnd::Open(v) = end {
                piece.limit_at_boss(world, k, v);
            }
        }
        // A next edge that failed its own check is not left out by choice: the end fails with that reason.
        piece.square =
            [0, 1].map(|k| builder.goes_on_tangentially(edge, k) && !chains[c].refused.contains_key(&(edge, k == 1)));
        step_blend_surface(world, edge, &piece);
        traced.push(piece);
    }
    step_extended(world, &traced);
    let walls = EndWalls {
        world,
        chains,
        edges: &edges,
        blends: &blends,
        supports: &all_supports,
        caps: &cap_ends,
        along,
    };
    if let Some((edge, failure)) = Trace::span(Span::BlendChangeSupports, Module::Operations, || {
        change_supports(
            world,
            (options, chains, &mitre_ends, &walls),
            &mut traced,
            &mut ends,
            &mut builder.crossings,
            (&mut builder.bounded, &mut builder.wall_feet),
            along,
        )
    })? {
        return Ok(Attempt::NoRoll(edge, failure));
    }
    let beside = kept_beside_a_notch(world, (options, chains), &traced)?;
    if !beside.is_empty() {
        return Ok(Attempt::NotchBeside(beside));
    }
    join_walks(world, chains, &mut traced, &mut ends, &mut builder.crossings);
    if let Some(failure) = unfitted_fold(world, chains, &traced, &unjoined) {
        return Err(failure);
    }
    let crease_mitres = rounds_between(
        world,
        (options, chains),
        (&mut traced, &mut ends),
        &mitre_ends,
        &mut builder.bounded,
        along,
    )?;
    let (crossed, mut overlapping, stretch_ends) = builder.crossed(&traced, &ends)?;
    if let Some((i, _)) = mixed_overlap(&traced, &crossed, &overlapping) {
        return Ok(Attempt::Done(Tracing::Overlap(traced[i].edge)));
    }
    mitre_extensions(world, &mut traced, (&ends, &crease_mitres), &crossed);
    let mut meets = builder.capped_ends(
        (&cap_ends, &mitre_ends, &crease_mitres, &all_supports),
        (&crossed, &stretch_ends, &mut overlapping),
        &mut traced,
        &mut ends,
    )?;
    step_contacts(&traced, &builder.crossings);
    builder.beyond = beyond_mitres(&traced, &ends, &meets);
    builder.ends_of_extensions(&traced, &ends, &meets)?;
    // B4, the fallback after the search for a cap: an end no face caps ends at its cross section at the vertex,
    // closed by an end face ([`SectionEnd`]), where the loops find no cap ([`Builder::uncapped`]); the loops are then
    // built again from the state before them.
    let mut sections: BTreeMap<(usize, usize), SectionEnd> = BTreeMap::new();
    let mut creases = Vec::new();
    for (i, piece) in traced.iter().enumerate() {
        let chain = &chains[piece.chain];
        for (k, end) in ends[i].iter().enumerate() {
            if let PieceEnd::Mitre(_, _, v) = *end {
                return Err(BlendError::Unsupported(BlendUnsupported::Crease(v)));
            }
            let PieceEnd::Open(v) = *end else {
                continue;
            };
            let crease = ends_in_a_crease(world, piece.edge, v, chain.radius);
            if crease && !chain.section.is_chord() {
                creases.push(((i, k), v));
            }
            let mut section = builder.rim_end((i, piece), k, v, &meets, crease)?;
            if section.is_none() && crease && !mitre_ends.contains_key(&(piece.edge, v)) {
                section = match builder.end_at_cross_section((i, piece), k, v, &meets, SectionAsked::AtCrease) {
                    Ok(found) => found,
                    Err(BlendError::NoCap(_)) => None,
                    Err(other) => return Err(other),
                };
            }
            if let Some(section) = section {
                sections.insert((i, k), section);
            }
        }
    }
    let passing = rims_passing_each_other(world, &sections);
    sections.retain(|&(i, k), section| {
        !passing.contains(&(i, k)) && !section.stands_beside_a_blend(world, chains, i, &traced[i], &overlapping)
    });
    for (&(i, k), section) in &sections {
        section.close(&mut traced[i], &mut ends[i], k)?;
    }
    // A ball that reaches over a crease needs a transition there unless a rim closed the band.
    for (end, v) in creases {
        if !sections.contains_key(&end) {
            return Err(BlendError::Unsupported(BlendUnsupported::Crease(v)));
        }
    }
    let before = (
        builder.corners.corners.clone(),
        builder.curves.clone(),
        builder.inner.clone(),
    );
    let (mut pieces, mut joints, cap_sections) = loop {
        let built = loop {
            match builder.loops(&traced, &ends, &sections, &spheres, &meets) {
                Err(failure) if let Some(cliff) = builder.rejected_cliff => {
                    if options.overflow.notch
                        && !options.cliff_edges.contains(&cliff)
                        && !options.no_roll_edges.contains(&cliff)
                    {
                        return Ok(Attempt::NoRoll(cliff, failure));
                    }
                    return Err(failure);
                }
                Err(failure @ (BlendError::NoCap(_) | BlendError::CannotExtend(..))) => {
                    let Some((i, k)) = builder.uncapped.take() else {
                        return Err(failure);
                    };
                    let PieceEnd::Open(v) = ends[i][k] else {
                        unreachable!("only an open end of a chain is left uncapped")
                    };
                    // Where an edge at that end lies almost along the chain, the end fails with `NoCap`, also where
                    // the search for a cap ran out of the blend surface first. Where the chain ends there because the
                    // edge that continues it failed its own check in phase A ([`Chain::refused`]), that failure names
                    // the reason.
                    if let Some(ring) = builder.closed_around((i, &traced[i]), ends[i], &meets) {
                        traced[i] = ring;
                        ends[i] = [PieceEnd::Around; 2];
                        (builder.corners.corners, builder.curves, builder.inner) = before.clone();
                        builder.crossings.retain(|&(p, _), _| p != i);
                        continue;
                    }
                    let edge = traced[i].edge;
                    let tangent = builder.goes_on_tangentially(edge, k);
                    let refused = chains[traced[i].chain].refused.get(&(edge, k == 1));
                    let failure = match refused {
                        Some(reason) => reason.clone(),
                        None if tangent => BlendError::NoCap(v),
                        None => failure,
                    };
                    let FreeClosure { section, mate } =
                        match builder.section_end(&traced, &ends, &sections, (i, k), v, &meets) {
                            Ok(Some(section)) => section,
                            // The end face cannot close the blend either. Where the contact curve stays on its support up
                            // to the end of the sheet, the estimate of the reach fell short, once: the sheet reaches on to
                            // where the contact curve has left its supports ([`support_span`]). Otherwise the failure of
                            // the search for a cap stands. This comes only after the end face, whose plane is the nearer
                            // end.
                            Ok(None) | Err(BlendError::NoCap(_)) => {
                                let span = support_span(world, &traced[i], v);
                                let no_farther = refused.is_some()
                                    || tangent
                                    || builder.bounded.contains_key(&(edge, k))
                                    || tried.farther.contains_key(&(edge, k))
                                    || compare_exact(
                                        span,
                                        builder.reaches[&(edge, k)],
                                        "lengths beyond the end of the chain",
                                    ) != Ordering::Greater;
                                if no_farther {
                                    return Err(failure);
                                }
                                return Ok(Attempt::Farther((edge, k), span, failure));
                            }
                            Err(other) => return Err(other),
                        };
                    section.close(&mut traced[i], &mut ends[i], k)?;
                    if let Some((j, l, other)) = mate {
                        other.close(&mut traced[j], &mut ends[j], l)?;
                        ends[i][k] = PieceEnd::Joint(j, l);
                        ends[j][l] = PieceEnd::Joint(i, k);
                    } else {
                        sections.insert((i, k), section);
                    }
                    (builder.corners.corners, builder.curves, builder.inner) = before.clone();
                }
                built => break built?,
            }
        };
        // Two contact curves on each other share one curve of the sheet, or the strips overlap in a way the sheet does
        // not resolve. Where they do so along a part of one of them, it ends on the rim of the other, which then gets
        // a corner there, and the loops are built again.
        let splits = rims_to_split(&builder, &traced, &overlapping, &built.0)?;
        let Some(first) = splits.first() else {
            break built;
        };
        // Every round adds a corner that was not there: where the rims still lie on each other with all their splits
        // made, the sheet does not resolve their strips.
        let made = |split: &RimSplit| {
            meets.get(&(split.piece, split.side)).is_some_and(|list| {
                list.iter()
                    .any(|m| m.partner == split.partner && m.mitre.is_none() && same_parameter(m.t, split.t))
            })
        };
        if splits.iter().all(made) {
            return Err(BlendError::Unsupported(BlendUnsupported::Strip(first.face)));
        }
        (builder.corners.corners, builder.curves, builder.inner) = before.clone();
        for split in splits {
            let corner = builder.corners.add(split.position, split.tol, CornerOn::Nothing);
            meets.entry((split.piece, split.side)).or_default().push(Meeting {
                t: split.t,
                corner,
                partner: split.partner,
                mitre: None,
            });
        }
    };
    for ridge in &ridges {
        pieces.push(builder.ridge_face(ridge, &spheres, pieces.len(), &mut joints)?);
    }
    // Per flat side of a corner its cross curve and a blend at the corner, whose strips it ends.
    let mut flats: Vec<(FlatEnd, usize, usize)> = Vec::new();
    for (c, corner) in spheres.iter().enumerate() {
        let mut arcs: Vec<(usize, usize)> = (0..traced.len())
            .flat_map(|i| [(i, 0), (i, 1)])
            .filter(|&(i, k)| matches!(ends[i][k], PieceEnd::Corner(x) if x == c))
            .collect();
        for (r, ridge) in ridges.iter().enumerate() {
            for (k, &end) in ridge.ends.iter().enumerate() {
                if c == end {
                    arcs.push((traced.len() + r, k));
                }
            }
        }
        let flat = corner
            .flat
            .map(|flat| (flat, builder.flat_cross(corner, &flat), arcs[0].0));
        let face = builder.corner_face(corner, (&arcs, flat.map(|(_, cross, _)| cross)), &joints, &pieces)?;
        pieces.push(face);
        flats.extend(flat);
    }
    let mut end_faces = Vec::with_capacity(sections.len() + cap_sections.len() + flats.len());
    for (&(i, k), section) in &sections {
        let v = section.vertex;
        let is_flat = section.grows == [None, None];
        let found = cap_ends.get(&(traced[i].edge, v)).map(|(_, cap)| cap);
        let wall = is_flat
            .then(|| builder.wall_beyond(&traced, (i, k), v, found))
            .flatten();
        end_faces.push(EndFace {
            piece: i,
            attachment: EndAttachment::Section(section.grows),
            wall_beyond: wall,
        });
    }
    // Why the sheet with an end Face in front of a wall cannot be finished says less than that wall.
    let known = end_faces.iter().find_map(EndFace::refusal);
    let refused = |failure| known.clone().unwrap_or(failure);
    for (&(i, k), section) in &sections {
        let face = builder.end_face(&traced[i], section, joints[&(i, k)]);
        pieces.push(face.map_err(refused)?);
    }
    for section in cap_sections {
        let i = section.piece;
        let (face, attachment) = builder.wall_section(&traced[i], section).map_err(refused)?;
        pieces.push(face);
        end_faces.push(EndFace {
            piece: i,
            attachment,
            wall_beyond: None,
        });
    }
    for (flat, cross, i) in flats {
        pieces.push(builder.flat_end_face(&flat, cross).map_err(refused)?);
        end_faces.push(EndFace {
            piece: i,
            attachment: EndAttachment::Section([None; 2]),
            wall_beyond: None,
        });
    }
    let sheet = Sheet {
        pieces,
        curves: builder.curves,
        corners: builder.corners.corners,
        blended: {
            let mut e: Vec<EdgeId> = edges.iter().map(|&(_, e)| e).collect();
            e.extend(
                spheres
                    .iter()
                    .filter_map(|c| c.inherited.as_ref())
                    .flat_map(|i| i.edges.iter().copied()),
            );
            e.extend(spheres.iter().flat_map(|c| c.vanished.iter().copied()));
            e.sort_unstable();
            e.dedup();
            e
        },
        supports: {
            let mut s: Vec<FaceId> = traced.iter().flat_map(|p| p.supports).collect();
            s.extend(traced.iter().flat_map(|p| p.passed.iter().flatten().copied()));
            s.extend(
                spheres
                    .iter()
                    .filter_map(|c| c.inherited.as_ref())
                    .flat_map(InheritedCorner::bordered),
            );
            s.extend(
                spheres
                    .iter()
                    .flat_map(|c| &c.vanished)
                    .flat_map(|&e| world.edge(e).faces().map(|f| f.id())),
            );
            s.sort_unstable();
            s.dedup();
            s
        },
    };
    let rims = sheet.verified_rims(world).map_err(refused)?;
    Ok(Attempt::Done(Tracing::Traced(Box::new(Traced {
        sheet,
        rims,
        pieces: traced,
        ends,
        corners: spheres,
        end_faces,
        first_rejection: None,
        bounded: builder.bounded,
        inner: builder.inner.into_iter().collect(),
    }))))
}

/// A place on the contact curve of a piece where the contact curve of another one that lies on it ends.
struct RimSplit {
    /// The piece whose contact curve goes on.
    piece: usize,
    /// The side of that contact curve.
    side: usize,
    /// The parameter on it.
    t: f64,
    /// The point.
    position: Vec3,
    /// The tolerance of the two curves.
    tol: f64,
    /// The piece whose contact curve ends there.
    partner: usize,
    /// The support both contact curves lie on.
    face: FaceId,
}

/// The places that split rims lying on each other along a part only, of the pairs `overlapping`. A blend ends on the
/// support at a cap or an end face, which the rim of the other blend passes: with a corner there, the stretch up to it
/// is one curve that both share ([`Builder::shared_contact`]), and the rest bounds what stays of the support beside the
/// shorter blend.
///
/// # Errors
/// [`BlendError::Unsupported`] with [`BlendUnsupported::Strip`] where two rims lie on each other without a common curve
/// and neither ends on the other; [`BlendError::IntersectionFailed`] if two rims cannot be intersected.
///
/// # Cost
/// One intersection of curves per pair of rims of a pair that overlaps, and a projection per end of a rim of such a
/// pair.
fn rims_to_split(
    builder: &Builder<'_>,
    traced: &[TracedPiece],
    overlapping: &[Overlap],
    pieces: &[SheetPiece],
) -> Result<Vec<RimSplit>, BlendError> {
    let mut splits = Vec::new();
    for &(i, j, face) in overlapping {
        let on_face = |p: usize| -> BTreeSet<usize> {
            pieces[p]
                .loops
                .iter()
                .flatten()
                .map(|u| u.curve)
                .filter(|&c| matches!(builder.curves[c].kind, SheetCurveKind::Contact(f, _) if f == face))
                .collect()
        };
        let (rims_i, rims_j) = (on_face(i), on_face(j));
        if !rims_i.is_disjoint(&rims_j)
            || !rims_lie_on_each_other(&builder.curves, [traced[i].edge, traced[j].edge], &rims_i, &rims_j)?
        {
            continue;
        }
        let before = splits.len();
        for (p, rims_p, q, rims_q) in [(i, &rims_i, j, &rims_j), (j, &rims_j, i, &rims_i)] {
            let side = usize::from(traced[p].supports[0] != face);
            let contact = traced[p].contact(side);
            for corner in rims_q
                .iter()
                .flat_map(|&c| [builder.curves[c].start, builder.curves[c].end])
            {
                let Some(corner) = corner else { continue };
                let (position, tol) = (
                    builder.corners.corners[corner].position,
                    builder.corners.corners[corner].tol,
                );
                for &rim in rims_p {
                    let curve = &builder.curves[rim];
                    let (t, off) = contact.curve.project(position, curve.t0, curve.t1);
                    // A corner at an end of the rim is that end, known to the tolerances of both: it splits nothing,
                    // however far its foot lies from the end in the parameter.
                    let at_an_end = [curve.start, curve.end].into_iter().flatten().any(|end| {
                        let end = &builder.corners.corners[end];
                        position.coincides(end.position, tol + end.tol + curve.tol)
                    });
                    if !at_an_end
                        && inside(curve.t0, curve.t1, t)
                        && compare_with_tolerance(off, tol, curve.tol) != Comparison::Greater
                    {
                        splits.push(RimSplit {
                            piece: p,
                            side,
                            t,
                            position,
                            tol: larger_tolerance(tol, curve.tol),
                            partner: q,
                            face,
                        });
                    }
                }
            }
        }
        if splits.len() == before {
            return Err(BlendError::Unsupported(BlendUnsupported::Strip(face)));
        }
    }
    Ok(splits)
}

/// Whether the rims `first` and `second` of two pieces, curves of the sheet on one support, lie on each other along a
/// stretch. Two contact curves that do so over the ranges they were first traced on need not any more on the sheet: the
/// extensions of two arcs of one circle beyond the short edge between them lie on each other, and the contact curve of
/// that edge cuts both before they get there.
///
/// # Errors
/// [`BlendError::IntersectionFailed`] if two rims cannot be intersected.
///
/// # Cost
/// One intersection of curves per pair of rims.
fn rims_lie_on_each_other(
    curves: &[SheetCurve],
    [edge_first, edge_second]: [EdgeId; 2],
    first: &BTreeSet<usize>,
    second: &BTreeSet<usize>,
) -> Result<bool, BlendError> {
    for &a in first {
        for &b in second {
            let (x, y) = (&curves[a], &curves[b]);
            let met = x
                .curve
                .intersect_curve(&y.curve, x.t0, x.t1, y.t0, y.t1, larger_tolerance(x.tol, y.tol))
                .map_err(|why| {
                    BlendError::IntersectionFailed(
                        BlendCell::Blend(edge_first),
                        super::SewPartner::Sheet(BlendCell::Blend(edge_second)),
                        why,
                    )
                })?;
            if !met.overlaps.is_empty() {
                return Ok(true);
            }
        }
    }
    Ok(false)
}

/// The pieces of different convexity whose strips overlap (B6): their contact curves cross on a common support, or
/// lie on each other there; the first such pair by its indices.
fn mixed_overlap(pieces: &[TracedPiece], crossed: &[Crossed], overlapping: &[Overlap]) -> Option<(usize, usize)> {
    crossed
        .iter()
        .map(|c| (c.at[0].0, c.at[1].0))
        .chain(overlapping.iter().map(|&(i, j, _)| (i, j)))
        .filter(|&(i, j)| pieces[i].convex != pieces[j].convex)
        .min()
}

/// The range of the contact curve `other` (piece, side) to intersect with the contact curve `own` for B6
/// ([`Builder::crossed`]): the range of its piece without [`MIN_FEATURE_FACTOR`] tolerances of the joint of its length
/// at each end where the piece of `other` continues the chain into an end of the piece of `own` (`ends`) and both
/// contact curves end there at the same point, the joint. The two ends lie apart by the gap of the two cross sections
/// at the joint, which the cross curve both share carries up to the largest local tolerance ([`MAX_LOCAL_TOL`], the
/// bound by which the chain links them); the tolerance of the joint is that gap plus `tol`, the tolerance of the
/// contact curves, as the corner that holds both ends carries it. Empty where nothing remains.
///
/// The joint is a corner of both pieces, which share the cross curve there, and their contact curves continue each
/// other tangentially: their intersection holds a touch at the ends of both ranges that the meetings of B6 leave out
/// as such, and its contact is decided by following both curves until they lie apart, which takes dozens of
/// projections for curves that part only to second order (a fifth of the second phase of the rounds over the tangent
/// chains of a hollow torus, for the 88 pairs of 963 that met at a joint). Without the reach at the end of `other`,
/// the end of `own` lies more than the tolerance from what remains of `other`, and no touch is found there. A crossing
/// that lay within the reach would be a corner closer to the joint than the minimum size of a feature, which no edge
/// between them could have: the joint itself.
///
/// # Cost
/// Per end of the piece of `other` a comparison of the ends; at a joint two evaluations and a derivative.
fn beyond_joints(
    pieces: &[TracedPiece],
    ends: &[[PieceEnd; 2]],
    (i, si): (usize, usize),
    (j, sj): (usize, usize),
    tol: f64,
) -> Option<(f64, f64)> {
    let (own, other) = (&pieces[i], &pieces[j]);
    let at = |range: (f64, f64), k: usize| if k == 0 { range.0 } else { range.1 };
    let joined = |k: usize| match ends[j][k] {
        PieceEnd::Joint(p, l) if p == i => {
            let (u, v) = (at(other.range, k), at(own.range, l));
            let gap = other.contact_point(sj, u).dist(own.contact_point(si, v));
            match classify(gap, MAX_LOCAL_TOL + tol) {
                Comparison::Less | Comparison::Within => Some((u, tol + gap)),
                // Farther apart than a joint carries: the contact curve of another side, which ends elsewhere.
                Comparison::Greater => None,
            }
        }
        // Two parts that meet in a mitre share no cross section: their contact curves cross where the mitre begins.
        PieceEnd::Joint(..)
        | PieceEnd::Mitre(..)
        | PieceEnd::Open(_)
        | PieceEnd::Cap
        | PieceEnd::Section
        | PieceEnd::RunOut(..)
        | PieceEnd::Corner(_)
        | PieceEnd::Around => None,
    };
    let reach = |u: f64, joint: f64| other.contact(sj).curve.parameter_reach(u, MIN_FEATURE_FACTOR * joint);
    let (mut s0, mut s1) = other.range;
    if let Some((u, joint)) = joined(0) {
        s0 = u + reach(u, joint);
    }
    if let Some((u, joint)) = joined(1) {
        s1 = u - reach(u, joint);
    }
    // The ends as cut, of the same parameter: a range that the reaches use up holds nothing beyond the joints.
    (compare_exact(s0, s1, "the ends of a range cut at its joints") == Ordering::Less).then_some((s0, s1))
}

/// B2, the changes of support: every piece whose contact curve crosses a smooth edge of its support inside its range,
/// on its edge or in the extension beyond the end of its chain, is split there into pieces joined at cross sections,
/// those beyond the edge rolling on the faces the ball rolls onto ([`walk_beyond`]): the contact point runs on, and the
/// pieces meet G1 because their supports do. The contact of a chord measured from the edge also passes over an edge
/// that opens, from one support of its chain to the next ([`support_beyond`]); its pieces share the chord there and
/// open as their supports do. A piece is split again as long as one of its contact curves passes over an edge; the
/// lowest part keeps the index of the piece, the others are appended in the order of u, and the joints at its ends are
/// carried over ([`replace_piece`]). The joint between two parts is one like those between the edges of a chain: its
/// cross curve has its corner on the edge between ([`support_change`]). A change in the extension matters where the
/// faces at the end of the chain cut the sheet only beyond it: the contact curve of a round along the foot of a slanted
/// wall standing on a prism with rounded edges, where the prism ends under the wall, runs over the smooth edge below a
/// round onto the side before the end face of the prism caps the blend, and that face cuts the parts on both sides of
/// the change.
///
/// A crossing through a vertex of the support changes the support onto the face its continuation enters there if every
/// edge crossed on the way is smooth ([`through_vertex`]); otherwise the segments resolve it as an overflow over the
/// first sharp one. The end of a chain is decided per side over the parts of its extension (the crossings and the
/// continuation of an edge, [`Builder::continuation`]), on the first part from the end of the chain outwards that
/// ends the contact curve ([`Builder::ends_of_extensions`]): where the other contact curve meets the continuation of
/// the edge of its support at the vertex before the change of support in the extension (the side below the round
/// vertical instead of leaning out: the wall lies beside the prism there, and the end face of the prism meets it only
/// in the continuation of their edge), the part before the change ends it, and the parts beyond are free on that side.
/// The continuation of that edge may itself cross a smooth edge onto the support of the part ([`Across`]).
///
/// A ring piece is asked for its changes over its whole period, its crossings all its own. With two changes at
/// different places or more it is opened at the first ([`ring_opening`], [`open_ring`]) and split as an open piece
/// whose ends are joined to each other; otherwise it stays a ring, rolled along a cliff edge whole where its contact
/// curve lies beyond its support ([`cliff_from_start`]), and keeps its crossings for its loops.
///
/// Every piece is asked for its changes once: the last piece of a walk beyond a change, which the walk asked already
/// to find that none follows, keeps that answer for its turn ([`Beyond::last`]).
///
/// The change a piece is split at first bounds the part where its supports hold ([`first_change`]): the part kept
/// carries the supports of the piece, and the walk beyond finds the further changes on the blends it rolls on. The
/// changes that follow it within the minimum size, each of the one before, change their sides at its cross section and
/// are walked beyond with it ([`changes_at_one_cross_section`]).
///
/// Returns the edge along which a ball sent there by the table of overflows does not get on, if one is met, with the
/// failure of that ball; the pieces are then to be traced again ([`Attempt::NoRoll`]).
///
/// # Errors
/// [`BlendError::NoSection`] where a piece that has yet to reach the end of its edge ([`TracedPiece::unreached`]) has no
/// change of support; those of [`changes`] and [`walk_beyond`].
///
/// # Cost
/// Per piece the crossings of its two contact curves with the loops of their supports, and per change of support
/// those of [`walk_beyond`].
fn change_supports(
    world: &World,
    (options, chains, partners, walls): (&BlendOptions, &[Chain], &MitreEnds, &EndWalls<'_>),
    traced: &mut Vec<TracedPiece>,
    ends: &mut Vec<[PieceEnd; 2]>,
    known: &mut BTreeMap<(usize, usize), ContactEvents>,
    (bounded, wall_feet): (&mut ReachLimits, &mut WallFeet),
    along: &Continuations,
) -> Result<Option<(EdgeId, BlendError)>, BlendError> {
    // A wall anywhere on a continuous excursion binds the other contacts before the first roll.
    let mut prepared = Vec::with_capacity(traced.len());
    for (piece, pair) in traced.iter_mut().zip(ends.iter()) {
        prepared.push(if matches!(pair[0], PieceEnd::Around) {
            None
        } else {
            Some(whole_overflows(world, options, &chains[piece.chain], piece, along)?)
        });
    }
    continue_walls(world, traced, ends)?;
    let mut i = 0;
    let mut cleared: BTreeSet<(usize, usize)> = BTreeSet::new();
    // The changes of the pieces that a walk beyond asked already, by the index of the piece.
    let mut asked: BTreeMap<usize, Changes> = BTreeMap::new();
    while i < traced.len() {
        if matches!(ends[i][0], PieceEnd::Around) {
            let joined = joined_supports(world, traced, ends[i]);
            let around = changes(world, (options, chains), (&traced[i], joined), true, along)?;
            if let Some(at) = ring_opening(&traced[i], &around.changes) {
                open_ring(&mut traced[i], at)?;
                ends[i] = [PieceEnd::Joint(i, 1), PieceEnd::Joint(i, 0)];
                // Asked again over the opened range, whose ends lie at the change: the piece is split as any other,
                // without first rolling it along a cliff edge whole.
                let joined = joined_supports(world, traced, ends[i]);
                asked.insert(
                    i,
                    changes(world, (options, chains), (&traced[i], joined), false, along)?,
                );
                continue;
            }
            match cliff_from_start(world, (options, chains), &mut traced[i], along, None)? {
                Some(rolled) => traced[i] = rolled,
                None => {
                    // The ring stays as it is: its crossings are those its loops ask for.
                    let [left, right] = around.crossings;
                    known.insert((i, 0), left);
                    known.insert((i, 1), right);
                }
            }
            i += 1;
            continue;
        }
        // A roll on one cliff can leave the other support as well. A changed piece needs its own stations.
        if !asked.contains_key(&i) {
            let mut initial = prepared.get_mut(i).and_then(Option::take);
            for _ in 0..2 {
                let Some(rolled) = cliff_from_start(world, (options, chains), &mut traced[i], along, initial.take())?
                else {
                    break;
                };
                traced[i] = rolled;
            }
        }
        let joined = joined_supports(world, traced, ends[i]);
        let mut events = match asked.remove(&i) {
            Some(known) => known,
            None => changes(world, (options, chains), (&traced[i], joined), false, along)?,
        };
        if !events.changes.is_empty() {
            let piece = &traced[i];
            let chain = &chains[piece.chain];
            for (k, end) in ends[i].iter().enumerate() {
                if let PieceEnd::Joint(j, h) = *end
                    && !options.overflow.keep
                    && options.overflow.notch
                    && let Some((rim, ridge)) = piece.wall_at_joint(world, k, (&traced[j], h), along)
                    && !options.cliff_edges.contains(&rim)
                {
                    let exit = [Transition::Entering, Transition::Leaving][k];
                    let wall = ridge
                        .is_none()
                        .then(|| events.turn_on_wall(world, piece, k, rim))
                        .flatten();
                    events.changes.retain(|c| {
                        c.kind != exit
                            || c.comes_back.is_some()
                            || c.rolls_on.is_none_or(|edge| {
                                edge != rim && (Some(edge) != wall || options.cliff_edges.contains(&edge))
                            })
                    });
                }
                let PieceEnd::Open(v) = *end else { continue };
                if !options.overflow.keep
                    && options.overflow.notch
                    && events.rolls_off(k)
                    && let Some(wall) = walls.at(piece.edge, v, k)
                    && events.bound_at_wall(world, piece, k, &wall, &options.cliff_edges)
                {
                    wall_feet.extend(wall.feet.iter().flatten().map(|&foot| (piece.edge, foot)));
                }
                if !chain.section.is_chord() && ends_in_a_crease(world, piece.edge, v, chain.radius) {
                    let peer = partners.get(&(piece.edge, v)).copied();
                    events.bound_at_crease(world, piece, (k, v), peer, (traced, ends))?;
                }
            }
        }
        let Changes { changes, crossings } = events;
        let beside = traced[i].edge_range(world);
        let Some(change) = first_change(&changes, traced[i].range, beside) else {
            // A piece that has yet to reach the end of its edge and leaves none of its supports before does not fit
            // there: its blend has no cross section beyond.
            if let Some(end) = &traced[i].unreached {
                return Err(BlendError::NoSection(traced[i].edge, end.stop));
            }
            if let Some(k) = run_to_free_end(&traced[i], &ends[i], &crossings)
                && cleared.insert((i, k))
            {
                clear_free_end(world, &mut traced[i], k)?;
                continue;
            }
            // The piece stays as it is: its crossings are those the segments ask for.
            let [left, right] = crossings;
            known.insert((i, 0), left);
            known.insert((i, 1), right);
            i += 1;
            continue;
        };
        let piece = &traced[i];
        if piece.contacts[1 - change.side].is_none() {
            // The walk beyond starts its balls from both contact points on curves of their supports; a band trimmed at
            // its apex has none there, and its trim would have to go on with the new support. A ball at a pole stands
            // on the axis and has nowhere to roll along an edge the table sends it along, not named by the caller: the
            // sphere goes on and the face beyond grows or shrinks up to it, as the reference of library part 00009641
            // has it for a peg of r = 1 rounded with r = 1 whose wall the cylinder around it leaves shorter than the
            // radius.
            let failure = BlendError::Unsupported(match piece.apex {
                Some(_) => BlendUnsupported::Fold(piece.edge),
                None => BlendUnsupported::Surface(piece.edge),
            });
            return match change.rolls_on {
                Some(edge) if options.overflow.notch && !options.cliff_edges.contains(&edge) => {
                    Ok(Some((edge, failure)))
                }
                Some(edge) if keeps_or_fails(options) => Err(BlendError::Overflow(piece.edge, edge)),
                Some(_) | None => Err(failure),
            };
        }
        // The part outside the old support lies after the crossing where the contact curve leaves it.
        let upper = matches!(change.kind, Transition::Leaving);
        let group = changes_at_one_cross_section(piece, &changes, change, towards(upper));
        let walked = Trace::span(Span::BlendWalkBeyond, Module::Operations, || {
            walk_beyond(
                world,
                (options, chains),
                (piece, joined),
                (&group, upper),
                bounded,
                along,
            )
        });
        // Where the ball does not get on along an edge it was sent along by the table of overflows, not named by the
        // caller, that is the wish of the table, and the blend notches over the edge (a peg on the top whose foot the
        // contact curve runs into, the round going on below it, and the wall of the peg growing down to it).
        let Beyond {
            pieces: beyond,
            last,
            runs_out,
        } = match (walked, change.rolls_on) {
            (Err(failure @ (BlendError::CannotExtend(..) | BlendError::NoSection(..))), Some(edge))
                if options.overflow.notch && !options.cliff_edges.contains(&edge) =>
            {
                return Ok(Some((edge, failure)));
            }
            (Err(BlendError::CannotExtend(..) | BlendError::NoSection(..)), Some(edge)) if keeps_or_fails(options) => {
                return Err(BlendError::Overflow(piece.edge, edge));
            }
            (walked, _) => walked?,
        };
        let kept = TracedPiece {
            edge: piece.edge,
            chain: piece.chain,
            blended: piece.blended.clone(),
            range: if upper {
                (piece.range.0, change.t)
            } else {
                (change.t, piece.range.1)
            },
            supports: piece.supports,
            rolls_on: piece.rolls_on,
            passed: piece.passed.clone(),
            walls: piece.walls.clone(),
            square: piece.square,
            width: piece.width,
            reach: piece.reach,
            radius: piece.radius,
            convex: piece.convex,
            contacts: piece.contacts.clone(),
            apex: piece.apex,
            ridge: piece.ridge.clone(),
            caps: [None, None],
            // The part kept reaches the change, where the walk beyond goes on: only its other end may lie short.
            zones: None,
            unreached: piece.unreached.as_ref().filter(|end| end.upper != upper).cloned(),
        };
        if beyond.is_empty() {
            // No cross section behind the change, beyond the end of the chain: the piece ends at it, and is asked again
            // over that range.
            traced[i] = kept;
            continue;
        }
        let parts: Vec<TracedPiece> = if upper {
            std::iter::once(kept).chain(beyond).collect()
        } else {
            beyond.into_iter().rev().chain(std::iter::once(kept)).collect()
        };
        replace_piece(traced, ends, i, parts);
        if let Some(v) = runs_out {
            // The last part runs out at the end of the edge: a run-out is no joint, and the piece joined to it there
            // ends there by itself too.
            let (p, k) = if upper { (traced.len() - 1, 1) } else { (i, 0) };
            if let PieceEnd::Joint(j, kj) = ends[p][k] {
                ends[j][kj] = PieceEnd::RunOut(v, None);
            }
            ends[p][k] = PieceEnd::RunOut(v, None);
        }
        if let Some(last) = last {
            // The last piece of the walk is the last part above the change, appended, or the first below it, which
            // keeps the index.
            asked.insert(if upper { traced.len() - 1 } else { i }, last);
        }
    }
    if keeps_or_fails(options) {
        let rolled_along: BTreeSet<EdgeId> = traced.iter().flat_map(|p| p.rolls_on).flatten().collect();
        for piece in traced.iter() {
            for side in 0..2 {
                if piece.rolls_on[side].is_none()
                    && let Some(edge) = covered_edge(world, chains, &rolled_along, piece, side)
                {
                    return Err(BlendError::Overflow(piece.edge, edge));
                }
            }
        }
    }
    Ok(None)
}

/// The change of support a piece over `range` is split at first ([`change_supports`]), none without a change: an end of
/// the part the split keeps. It is its upper end where a contact curve comes back onto its support above it, so that the
/// walk upwards passes the other parts first; else its lower end where a change lies there, and else its upper one. Each
/// walk beyond goes away from that part and meets the other changes on its side.
///
/// Of the parts in which both contact curves lie on the supports of the piece ([`held_between`]), the split keeps the
/// lowest that lies beside the edge, over `beside`, by more than the parameter resolution; where none does, the one
/// nearest to the edge. Beyond an end of the edge a contact curve may come back onto the support it left. The walk
/// from there would go towards the edge, through a range in which the blend need not have a cross section, since
/// nothing beyond the end of the chain asks for the part behind it.
///
/// Where no part of the piece holds both supports, of the changes where a contact curve enters its support going up
/// the highest, and of those where it leaves it the lowest; the lower of the two.
///
/// # Cost
/// The changes sorted, and per part between two of them a scan of all: O(n²) of n changes, of which a piece has a
/// few.
fn first_change(changes: &[Change], range: (f64, f64), beside: (f64, f64)) -> Option<Change> {
    let along = |a: &Change, b: &Change| {
        compare_exact(
            a.t,
            b.t,
            "parameters of changes along one piece, in whose order it is split; changes on a tie split it at the same \
             place",
        )
    };
    let mut order = changes.to_vec();
    order.sort_by(along);
    let held: Vec<((f64, f64), Change)> = (0..=order.len())
        .filter_map(|k| {
            let (below, above) = order.split_at(k);
            let (lower, upper) = (below.last(), above.first());
            let part = (lower.map_or(range.0, |c| c.t), upper.map_or(range.1, |c| c.t));
            if is_sliver(part.0, part.1) || !held_between(below, above) {
                return None;
            }
            let comes_back = above.iter().any(|c| c.kind == Transition::Entering);
            let end = if comes_back { upper } else { lower.or(upper) };
            end.map(|&end| (part, end))
        })
        .collect();
    let lies_beside = |&&((lo, hi), _): &&((f64, f64), Change)| {
        compare_parameters(hi, beside.0) == Comparison::Greater && compare_parameters(lo, beside.1) == Comparison::Less
    };
    let away = |(lo, hi): (f64, f64)| {
        larger_exact(
            beside.0 - hi,
            lo - beside.1,
            "how far a part lies below and above the edge, of which one is negative; a tie is either",
        )
    };
    held.iter()
        .find(lies_beside)
        .or_else(|| {
            held.iter().min_by(|(p, _), (q, _)| {
                compare_exact(
                    away(*p),
                    away(*q),
                    "how far the parts of a piece lie from its edge, of which the nearest is kept; of two as far the \
                     lower",
                )
            })
        })
        .map(|&(_, change)| change)
        .or_else(|| {
            let of = |kind: Transition| order.iter().filter(move |c| c.kind == kind);
            of(Transition::Entering)
                .next_back()
                .into_iter()
                .chain(of(Transition::Leaving).next())
                .min_by(|a, b| along(a, b))
                .copied()
        })
}

/// Whether both contact curves lie on the supports of a piece between two neighbouring changes, `below` those up to
/// the lower one and `above` those from the upper one on, in the order of u: on each side the last change below the
/// place, if there is one, is one where the curve enters its support, and the first above it one where it leaves it.
fn held_between(below: &[Change], above: &[Change]) -> bool {
    (0..2).all(|side| {
        let of_the_side = |c: &&Change| c.side == side;
        below
            .iter()
            .rev()
            .find(of_the_side)
            .is_none_or(|c| c.kind == Transition::Entering)
            && above
                .iter()
                .find(of_the_side)
                .is_none_or(|c| c.kind == Transition::Leaving)
    })
}

/// The open end of `piece` (0 at the start of its range, 1 at its end; see `ends`) at which a contact curve lies along
/// an edge of its support up to the end of the range (one of `crossings`, per side): a run of whole widths of the
/// strip that ends exactly at a vertex, e.g. where the contact curve reaches a cap edge in its far vertex and runs on
/// along the edge of a step as long as the extension. The free cross curve would end on the boundary there.
fn run_to_free_end(piece: &TracedPiece, ends: &[PieceEnd; 2], crossings: &[ContactEvents; 2]) -> Option<usize> {
    let (a, b) = piece.range;
    (0..2).find(|&k| {
        matches!(ends[k], PieceEnd::Open(_))
            && crossings.iter().flat_map(ContactEvents::interior).any(|c| {
                // A place along the boundary from the end into the range, by more than the parameter resolution: a
                // run within it has no length inside the range.
                compare_exact(
                    c.t1,
                    c.t0,
                    "the ends of the place of a crossing, equal by construction for a hit in a point",
                ) == Ordering::Greater
                    && if k == 0 {
                        same_parameter(c.t0, a) && compare_parameters(c.t1, a) == Comparison::Greater
                    } else {
                        same_parameter(c.t1, b) && compare_parameters(c.t0, b) == Comparison::Less
                    }
            })
    })
}

/// Moves the open end `k` of `piece` on by [`EXTENSION_CLEARANCE`] of its extension beyond the end of the edge, with
/// its contact curves over the longer range: the free cross curve that ends the sheet borders nothing, and its corners
/// lie off the boundaries of the supports.
///
/// # Errors
/// Those of [`TracedPiece::refit`].
fn clear_free_end(world: &World, piece: &mut TracedPiece, k: usize) -> Result<(), BlendError> {
    let e = world.edge(piece.edge);
    let (mut a, mut b) = piece.range;
    if k == 0 {
        a -= EXTENSION_CLEARANCE * (e.t0() - a);
    } else {
        b += EXTENSION_CLEARANCE * (b - e.t1());
    }
    piece.refit((a, b))
}

/// Where a ring piece is opened ([`open_ring`]): at the change of support of `changes` with the smallest t, if another
/// change lies elsewhere on the ring, which then splits the opened piece as any other; none otherwise. A change at the
/// other end of the range, a period away, lies at the same place.
fn ring_opening(piece: &TracedPiece, changes: &[Change]) -> Option<f64> {
    let first = changes.iter().min_by(|p, q| {
        compare_exact(
            p.t,
            q.t,
            "parameters of changes along one piece, the smallest of which opens the ring; changes on a tie lie at \
             the same place",
        )
    })?;
    let period = piece.range.1 - piece.range.0;
    changes
        .iter()
        .any(|c| !same_parameter(c.t, first.t) && !same_parameter(c.t, first.t + period))
        .then_some(first.t)
}

/// Opens the ring piece `piece` at u = `at`: its range becomes the period from there, [at, at + period], over which
/// a ring edge closes from any parameter, with its contact curves over it. The caller joins both ends of the piece to
/// each other, so that the changes of support split it as an open piece and the parts that meet at `at` share their
/// cross curve there. A ring is opened at a change, not at the ends of the range of the edge, so that a stretch of the
/// contact curve across the seam of the edge between two changes stays one piece.
///
/// # Preconditions
/// `piece` is a ring piece ([`TracedPiece::is_ring`]).
///
/// # Errors
/// Those of [`TracedPiece::refit`].
fn open_ring(piece: &mut TracedPiece, at: f64) -> Result<(), BlendError> {
    assert!(
        piece.is_ring(),
        "only a ring piece is opened, got the range {:?}",
        piece.range
    );
    let period = piece.range.1 - piece.range.0;
    piece.refit((at, at + period))
}

/// Replaces piece `i` by `parts`, which follow each other in the order of u and are joined at their shared ends: the
/// first keeps the index `i`, the others are appended, and the joint at the upper end of the piece is carried over to
/// the last part. A piece joined to itself (an opened ring, [`open_ring`]) has its parts joined around: the first at
/// its start to the last at its end.
///
/// # Preconditions
/// `parts` has at least two pieces.
///
/// # Cost
/// O(number of parts).
fn replace_piece(traced: &mut Vec<TracedPiece>, ends: &mut Vec<[PieceEnd; 2]>, i: usize, parts: Vec<TracedPiece>) {
    assert!(
        parts.len() >= 2,
        "a piece is replaced by at least two parts, got {}",
        parts.len()
    );
    let n = traced.len();
    let count = parts.len();
    let index = |m: usize| if m == 0 { i } else { n + m - 1 };
    let [mut start, end] = ends[i];
    if let PieceEnd::Joint(j, kj) = end {
        ends[j][kj] = PieceEnd::Joint(index(count - 1), 1);
    }
    if matches!(start, PieceEnd::Joint(j, 1) if j == i) {
        start = PieceEnd::Joint(index(count - 1), 1);
    }
    for (m, part) in parts.into_iter().enumerate() {
        let lower = if m == 0 {
            start
        } else {
            PieceEnd::Joint(index(m - 1), 1)
        };
        let upper = if m + 1 == count {
            end
        } else {
            PieceEnd::Joint(index(m + 1), 0)
        };
        if m == 0 {
            traced[i] = part;
            ends[i] = [lower, upper];
        } else {
            traced.push(part);
            ends.push([lower, upper]);
        }
    }
}

/// B5 at a crease. Two runs end at a Vertex with a crease between each pair of supports. Their contacts
/// do not coincide on both creases. Along the first of the two, towards the vertex, one contact curve crosses its
/// crease first; beyond that crossing its blend stands on the face beyond the crease and on its support on the other
/// side: the part beyond its change of support there ([`walk_beyond`]), the round between, which the contact curve of
/// the other side carries on to the second crease. It meets the first round in a mitre from the support they share,
/// across the first crease (`PieceEnd::Mitre`, [`CreaseMitre`]), and the second round in one from the face beyond the
/// first crease, across the second: the ends of both at the vertex become mitres from a common support.
/// The first round and the round between reach one width beyond the crossing, the mitre between
/// them lying within the ball there. Returns the ends of the mitres across the creases.
///
/// Nothing is done where the contact curves meet on both creases (the mitre runs across them,
/// [`PieceCap::mitred_across`]), where a contact curve crosses its crease nowhere or more than once, where both
/// contact curves of a round cross their creases at one place along it, where the first crossing of the second round
/// towards the vertex does not lie on the second crease, where the walk beyond the crossing gives other than one part,
/// or where a side of the round between has no way to a cap point: those ends stay open and are refused.
///
/// # Errors
/// Those of the crossings of the contact curves with the boundaries of their supports, of the walk beyond the crossing
/// ([`walk_beyond`]) and of the refits of the two parts ([`TracedPiece::refit`]).
///
/// # Cost
/// Per pair of such ends the crossings of four contact curves with the boundaries of their supports, the blend of the
/// round between over the rest of the range of the first round and its contact curves, and two walks to cap points.
fn rounds_between(
    world: &World,
    rules: (&BlendOptions, &[Chain]),
    (traced, ends): (&mut Vec<TracedPiece>, &mut Vec<[PieceEnd; 2]>),
    mitre_ends: &MitreEnds,
    bounded: &mut ReachLimits,
    along: &Continuations,
) -> Result<CreaseMitres, BlendError> {
    let mut crease_mitres = CreaseMitres::new();
    let mut pairs = Vec::new();
    for (i, piece) in traced.iter().enumerate() {
        for (k, &end) in ends[i].iter().enumerate() {
            let PieceEnd::Open(v) = end else { continue };
            let Some(&other) = mitre_ends.get(&(piece.edge, v)) else {
                continue;
            };
            for j in i + 1..traced.len() {
                if traced[j].edge == other
                    && let Some(l) = ends[j].iter().position(|e| matches!(e, PieceEnd::Open(w) if *w == v))
                    && let Some(creases) = piece.creases_to(world, &traced[j], v)
                {
                    pairs.push(((i, k), (j, l), v, creases));
                }
            }
        }
    }
    for ((i, k), (j, l), v, creases) in pairs {
        let Some(contacts) = CreaseContacts::between(world, &traced[i], &traced[j], creases)? else {
            continue;
        };
        if contacts.shared().is_some() {
            continue;
        }
        let CreaseContacts {
            first: [a0, a1],
            second: [b0, b1],
            sides,
        } = contacts;
        // The crease that the contact curves of a round cross first towards its end at the vertex: index 0 or 1.
        let first_crossed = |[p, q]: [&EdgeCrossing; 2], end: usize| match (compare_parameters(p.u, q.u), end) {
            (Comparison::Less, 1) | (Comparison::Greater, 0) => Some(0),
            (Comparison::Greater, 1) | (Comparison::Less, 0) => Some(1),
            (Comparison::Within, _) | (_, _) => None,
        };
        let (Some(s), Some(f)) = (first_crossed([&a0, &a1], k), first_crossed([&b0, &b1], l)) else {
            continue;
        };
        if f == s {
            continue;
        }
        let crossing = [a0, a1][s];
        let piece = &traced[i];
        let crease = world.edge(creases[s]);
        let Some(beyond) = crease
            .faces()
            .map(|face| face.id())
            .find(|&face| face != piece.supports[s])
        else {
            continue;
        };
        let Some(lane) = crease.lane_in(beyond) else {
            continue;
        };
        if beyond != traced[j].supports[sides[s]] {
            continue;
        }
        let change = Change {
            side: s,
            t: crossing.u,
            kind: if k == 1 {
                Transition::Leaving
            } else {
                Transition::Entering
            },
            beyond,
            uv_beyond: lane.pcurve().eval(crossing.t),
            rolls_on: None,
            comes_back: None,
        };
        let joined = joined_supports(world, traced, ends[i]);
        let walked = walk_beyond(world, rules, (piece, joined), (&[change], k == 1), bounded, along)?;
        let Ok([mut between]) = <[TracedPiece; 1]>::try_from(walked.pieces) else {
            continue;
        };
        // The first and the intervening piece share the support that did not change.
        let chain = &rules.1[piece.chain];
        let peer = traced[j].edge;
        let (Some(first), Some(next)) = (
            piece.mitre_side(world, chain, along, (k, peer), &between, 1 - s),
            between.mitre_side(world, chain, along, (k, peer), piece, 1 - s),
        ) else {
            continue;
        };
        // Both parts reach one width beyond the crossing, the round between back towards the first round, the first
        // round no farther than it did: one width along the edge at the speed of its ends, as far as the blend of the
        // walk holds its data before the change ([`sheet_window`]).
        let (curve, (t0, t1)) = (world.edge(piece.edge).curve(), piece.edge_range(world));
        let reach = [t0, t1].map(|t| curve.parameter_reach(t, piece.width));
        let (back, before) = if k == 1 {
            (
                (crossing.u - reach[0], between.range.1),
                (
                    piece.range.0,
                    smaller_exact(
                        crossing.u + reach[1],
                        piece.range.1,
                        "a reach beyond a crossing and the end of a range, the inner of which ends the part; a tie \
                         changes nothing",
                    ),
                ),
            )
        } else {
            (
                (between.range.0, crossing.u + reach[1]),
                (
                    larger_exact(
                        crossing.u - reach[0],
                        piece.range.0,
                        "a reach beyond a crossing and the end of a range, the inner of which ends the part; a tie \
                         changes nothing",
                    ),
                    piece.range.1,
                ),
            )
        };
        between.refit(back)?;
        traced[i].refit(before)?;
        let n = traced.len();
        traced.push(between);
        ends[i][k] = PieceEnd::Mitre(n, 1 - k, v);
        let mut between_ends = [PieceEnd::Open(v); 2];
        between_ends[1 - k] = PieceEnd::Mitre(i, k, v);
        ends.push(between_ends);
        crease_mitres.insert(
            (i, k),
            CreaseMitre {
                at: crossing.u,
                side: first,
            },
        );
        crease_mitres.insert(
            (n, 1 - k),
            CreaseMitre {
                at: crossing.u,
                side: next,
            },
        );
    }
    Ok(crease_mitres)
}

/// The pieces of `piece` beyond its change of support `group`, from the change to the end of its range away from
/// the old support (towards growing u if `upper`), in that order. Each rolls on its own blend, started at the cross
/// section where the piece before it ends, with the full radius, since the edge does not lie on the new support, and
/// over the course of the piece ([`GeometricAlgorithmsBlended::continued_on`]): over its spine where one guides it, so
/// that both hold the same ball at the change, ending in the normal plane of the edge where the piece does not run
/// out; the first on the face beyond the smooth edge, with the support on the other side kept. A group of changes ([`changes_at_one_cross_section`]) is one change at the cross section of its
/// first: the first piece rolls on the supports every change of the group gives its side, and none is built between
/// them. The same holds for the group that a later change begins in the walk.
///
/// Where a blend has no cross section before the end of the range, or its band folds before it, its contact curve has
/// to leave its support before over another smooth edge, back onto the face it came from or on to a third one: the
/// contact curve of a round along the rim of a hole that cuts deep into an earlier round runs over the smooth edge onto
/// the side face beyond it and back. Beyond that edge the ball on the continuation of the support has nothing to touch,
/// and its blend may well end there, where the supports part and the ball no longer fits between them. The piece then
/// ends at the nearest such crossing, and the walk goes on from there as from the first change, until a blend reaches
/// the end of the range.
///
/// # Preconditions
/// `group` is not empty; its first change is the change the piece is split at, the others follow it in the order of the
/// walk, each within the minimum size of the one before, and plain ([`Change::is_plain`]) where there are others.
///
/// # Errors
/// [`BlendError::NoSection`] where a blend has no cross section on the edge, or its band folds there, and its contact
/// curve does not leave its support before; [`BlendError::CannotExtend`] where a blend ends on the edge beyond the
/// change or no part of it can be fitted; [`BlendError::IntersectionFailed`] where the crossings of a contact curve
/// fail.
///
/// Where the band of a blend folds or its data end in the extension beyond the end of the chain, before the end of the
/// range, the walk ends there too, and so it does where its cross sections end without a change of support before.
/// Where no part of that blend can be built behind a change beyond the end of the chain, it ends at the change; behind
/// one on the edge that fails, and a ball the table of overflows sent along a sharp edge there gets the notch over it
/// ([`change_supports`]). The end is kept in `bounded`: the sheet need not reach farther than where its contact curves
/// are ended, which the segments decide ([`Builder::bounded`]); only a contact curve not ended there fails, with
/// [`BlendError::CannotExtend`]. The changes of support of such a last piece are left to the next call for it
/// ([`Beyond::last`]).
///
/// # Cost
/// Per piece the fit of a blend surface over its part of the edge; where its cross sections end before the end of the
/// range, a second fit up to where they end and the crossings of its contact curves with the loops of their supports.
fn walk_beyond(
    world: &World,
    rules: (&BlendOptions, &[Chain]),
    (piece, joined): (&TracedPiece, JoinedSupports),
    (group, upper): (&[Change], bool),
    bounded: &mut ReachLimits,
    along: &Continuations,
) -> Result<Beyond, BlendError> {
    let (&change, with) = group
        .split_first()
        .expect("a walk beyond begins at a change of support");
    let chain = &rules.1[piece.chain];
    // Every part of the walk is joined behind it to a part of the same edge, and ahead of it reaches towards the end of
    // the piece away from the change, joined to what the piece is joined to there.
    let own = Some(edge_faces(world, piece));
    let part_joined: JoinedSupports = if upper { [own, joined[1]] } else { [joined[0], own] };
    let e = world.edge(piece.edge);
    let edge_range = piece.edge_range(world);
    let leaving = if upper {
        Transition::Leaving
    } else {
        Transition::Entering
    };
    let mut out = Vec::new();
    let mut supports = piece.supports;
    let mut rolls_on = piece.rolls_on;
    let mut at = change;
    // The changes that follow `at` at the same cross section.
    let mut with: Vec<Change> = with.to_vec();
    let mut kept_seed = support_place(world, piece, 1 - change.side, change.t, along);
    'walk: loop {
        for c in std::iter::once(&at).chain(&with) {
            supports[c.side] = c.beyond;
            rolls_on[c.side] = c.rolls_on;
        }
        let support = |side: usize| match rolls_on[side] {
            Some(edge) => BlendSupport::Curve(Arc::new(
                cliff_support(world, supports[side], edge, along).expect("a rolled piece has a supported cliff curve"),
            )),
            None => {
                let face = world.face(supports[side]);
                BlendSupport::Surface(face.surface().clone(), centre_side(face.facing(), chain.convex))
            }
        };
        let mut seeds = [Vec2::ZERO; 2];
        seeds[1 - at.side] = kept_seed;
        for c in std::iter::once(&at).chain(&with) {
            seeds[c.side] = c.uv_beyond;
        }
        // From the change to `t`, in the order of u.
        let toward = |t: f64| if upper { (at.t, t) } else { (t, at.t) };
        // The side away from the old support, as the comparison of parameters answers it: a place within the
        // parameter resolution of another lies at it, not beyond it.
        let ahead = towards(upper);
        // Every piece of the walk lies within the range of the piece from the change to its end, which its window
        // holds; where the piece has yet to reach the end of its edge, up to that end.
        let edge_end = if upper { edge_range.1 } else { edge_range.0 };
        let range_end = if piece.unreached.as_ref().is_some_and(|end| end.upper == upper) {
            edge_end
        } else {
            [piece.range.0, piece.range.1][usize::from(upper)]
        };
        let window = sheet_window(e.curve(), edge_range, toward(range_end), piece.width);
        // The blend lies over the edge up to the end of the piece on it: the end of the edge, or a joint inside the
        // edge where an earlier change of support split the piece; or over the extension where the change lies beyond
        // the end of the edge.
        // A ball that rolls along a cliff edge up to where it touches the other support at the end of the edge runs out
        // there: a blend that reaches that end closes in the point where both supports touch.
        // The current contacts govern the whole interval. A change of the
        // opposite support can leave the ball rolling along the same Edge.
        let on_cliff = rolls_on.iter().any(Option::is_some);
        let run_out = cliff_run_out(world, piece, supports, rolls_on, edge_end, along);
        let reaches_run_out = |far: f64| run_out.is_some() && same_parameter(far, edge_end);
        // The blend over [lo, hi] with its data from `from` to `to`, and with the course of the section over that part of
        // the edge; an error where the course has no place there.
        let blend = |(lo, hi): (f64, f64), (from, to)| -> Result<Result<Blended, BlendSurfaceError>, BlendError> {
            let section = chain.section_over(world, piece.edge, (lo, hi), along.of(e).as_deref())?;
            let start = match run_out {
                Some((_, touch)) if reaches_run_out(if upper { hi } else { lo }) => {
                    let mut ends = [None, None];
                    ends[usize::from(upper)] = Some(RunOutEnd::Tangent(touch));
                    BlendStart::RunOuts(BlendRunOuts {
                        start: RunOutStart::Section(at.t, seeds),
                        ends,
                    })
                }
                Some(_) | None => BlendStart::Section(at.t, seeds),
            };
            // On the course of the piece it continues, so that both share the cross section of the change.
            Ok(piece
                .blended
                .continued_on(
                    &support(0),
                    &support(1),
                    &section,
                    e.curve(),
                    (lo, hi),
                    start,
                    along.of(e),
                )
                .map(|b| b.extended(from, to)))
        };
        let on_edge = compare_parameters(edge_end, at.t) == ahead;
        // Within the parameter resolution of the end of the edge, the end of the piece is that end: never past it.
        let piece_end = if compare_parameters(range_end, edge_end) == ahead {
            edge_end
        } else {
            range_end
        };
        // A ball that comes back over the edge stands on its support at the crossing there, and past it has no cross
        // section to rest on: the piece reaches exactly there, and the walk goes on from the support.
        if let Some((back, on_support)) = at.comes_back {
            let blended = blend(toward(back), window)?.map_err(|why| surface_failure(piece.edge, why))?;
            let rolled = rolled_piece(piece, blended, toward(back), supports, rolls_on)?;
            kept_seed = support_place(world, &rolled, 1 - at.side, back, along);
            out.push(rolled);
            at = Change {
                side: at.side,
                t: back,
                kind: leaving,
                beyond: at.beyond,
                uv_beyond: on_support,
                rolls_on: None,
                comes_back: None,
            };
            with.clear();
            continue;
        }
        // A ball on a cliff edge ends where it leaves the edge ([`cliff_end`]), before anything past that counts, and
        // the blend beyond that end may fold, where its fit is dear: the reach grows from the change in steps that
        // double, each piece asked where the ball leaves the edge.
        let target = if on_edge { piece_end } else { range_end };
        let reached = if on_cliff {
            let mut reaches = reaches_towards(at.t, target, piece.width).peekable();
            loop {
                let end = reaches.next().expect("the last reach is the target");
                let range = toward(end);
                let trial = blend(range, window);
                // Only a resolved change can shorten the reach. Keep the
                // final solve, including its failure, for the extent check.
                if let Ok(Ok(blended)) = &trial
                    && let Ok(part) = rolled_part(piece, blended.clone(), range, supports, rolls_on)
                    && let Ok(asked) = changes(world, rules, (&part, part_joined), false, along)
                    && let Some(next) = next_change(&asked, at.t, leaving, ahead)
                {
                    let group = changes_at_one_cross_section(&part, &asked.changes, next, ahead);
                    let rolled = rolled_piece(piece, part.blended, toward(next.t), supports, rolls_on)?;
                    kept_seed = support_place(world, &rolled, 1 - next.side, next.t, along);
                    out.push(rolled);
                    at = next;
                    with = group[1..].to_vec();
                    continue 'walk;
                }
                if reaches.peek().is_none() {
                    break trial?;
                }
            }
        } else {
            blend(toward(target), window)?
        };
        let past_the_edge = |t: f64| compare_parameters(t, edge_end) == ahead;
        // Without a cross section on the edge, or where the band folds there, the ball does not fit; beyond the end of
        // the chain the sheet may end there.
        let ends_at = |stop: SectionStop, goes_on: bool| SheetEnd {
            at: stop.at,
            limit: DomainLimit::NoSection,
            failure: (!past_the_edge(stop.at)).then_some(BlendError::NoSection(piece.edge, stop)),
            goes_on,
        };
        let folds_at = |fold: f64| ends_at(SectionStop::limit(fold), !past_the_edge(fold));
        // Where the sheet ends before the end of the range, with the blend over the whole range where there is one.
        let (end, whole) = match reached {
            Ok(blended) => {
                let ends = blended.ends_within((
                    smaller_exact(
                        range_end,
                        at.t,
                        "the ends of a range of u in either order, ordered for its box; a tie changes nothing",
                    ),
                    larger_exact(
                        range_end,
                        at.t,
                        "the ends of a range of u in either order, ordered for its box; a tie changes nothing",
                    ),
                ));
                match ends[usize::from(upper)] {
                    // Beyond the end of the chain the blend may end before the range: the sheet reaches as far as it
                    // does, and the segments decide whether the faces at the vertex cap it before. On the edge, up to
                    // its end within the parameter resolution, it cannot extend.
                    Some((limit, ended)) if past_the_edge(range_end) => {
                        let end = SheetEnd {
                            at: ended,
                            limit,
                            failure: None,
                            goes_on: false,
                        };
                        (end, Some(blended))
                    }
                    Some((limit, _)) => {
                        return Err(BlendError::CannotExtend(ExtendTarget::Edge(piece.edge), limit));
                    }
                    None => match blended.band_folds(at.t, range_end) {
                        Some(fold) => (folds_at(fold), Some(blended)),
                        None => {
                            out.push(rolled_part(piece, blended, toward(range_end), supports, rolls_on)?);
                            return Ok(Beyond {
                                pieces: out,
                                last: None,
                                runs_out: run_out.filter(|_| reaches_run_out(piece_end)).map(|(v, _)| v),
                            });
                        }
                    },
                }
            }
            Err(BlendSurfaceError::NoSection(stop)) => (ends_at(stop, true), None),
            Err(why) => return Err(surface_failure(piece.edge, why)),
        };
        // The part up to there: of the blend over the range, or of the longest one that can be fitted short of the
        // place, which ends in turn where its band folds. Only past the place where it reaches the face beyond its
        // cliff edge does the band of a ball on that edge fold; the piece is asked for that place first.
        let part_of = |blended: &Blended, ended: f64| {
            ends_short_of(at.t, ended)
                .find_map(|to| rolled_piece(piece, blended.clone(), toward(to), supports, rolls_on).ok())
        };
        let (reaching, end) = match whole {
            Some(blended) => (part_of(&blended, end.at), end),
            None => {
                let fitted = ends_short_of(at.t, end.at).find_map(|to| {
                    // Its data end with the part: the cross sections end right behind it.
                    let data = if upper { (window.0, to) } else { (to, window.1) };
                    match blend(toward(to), data) {
                        Ok(blended) => blended.ok().map(|b| Ok((b, to))),
                        Err(why) => Some(Err(why)),
                    }
                });
                match fitted.transpose()? {
                    None => (None, end),
                    Some((blended, to)) => match blended.band_folds(at.t, to) {
                        Some(fold) if !on_cliff => (part_of(&blended, fold), folds_at(fold)),
                        Some(_) | None => (Some(rolled_part(piece, blended, toward(to), supports, rolls_on)?), end),
                    },
                }
            }
        };
        let asked = reaching
            .as_ref()
            .filter(|_| end.goes_on)
            .map(|part| changes(world, rules, (part, part_joined), false, along))
            .transpose()?;
        let next = asked
            .as_ref()
            .and_then(|asked| next_change(asked, at.t, leaving, ahead));
        let (Some(reaching), Some(asked), Some(next)) = (&reaching, &asked, next) else {
            // The sheet ends on the edge, and its contact curves lie on their supports up to there: the ball fits on no
            // support it could go on to.
            if let Some(failure) = end.failure {
                return Err(failure);
            }
            // Behind a change on the edge nothing can be built, and the band has to reach the end of that edge.
            if reaching.is_none() && on_edge {
                return Err(BlendError::CannotExtend(ExtendTarget::Edge(piece.edge), end.limit));
            }
            // Beyond the end of the chain the sheet need not reach farther than where its contact curves are ended: it
            // reaches as far as the blend does, or to the change where no cross section stands right behind it (the
            // rim of a top beyond the cap of the round, whose contact curve would run onto the round of that rim, which
            // the ball does not fit). The segments decide whether the faces at the vertex cap it before, or the blend
            // cannot extend ([`Builder::bounded`]).
            bounded.insert((piece.edge, usize::from(upper)), end.limit);
            out.extend(reaching);
            return Ok(Beyond {
                pieces: out,
                last: asked,
                runs_out: None,
            });
        };
        let group = changes_at_one_cross_section(reaching, &asked.changes, next, ahead);
        let rolled = rolled_piece(piece, reaching.blended.clone(), toward(next.t), supports, rolls_on)?;
        kept_seed = support_place(world, &rolled, 1 - next.side, next.t, along);
        out.push(rolled);
        at = next;
        with = group[1..].to_vec();
    }
}

/// Where the sheet of a blend beyond a change of support ends before the end of the range ([`walk_beyond`]).
struct SheetEnd {
    /// The place: where the blend has no cross section beyond, or its band folds.
    at: f64,
    /// What ends the sheet there, for a contact curve that would have to go on ([`ReachLimits`]).
    limit: DomainLimit,
    /// What the blend fails with where its sheet must not end there; none beyond the end of the chain.
    failure: Option<BlendError>,
    /// Whether the walk goes on over the changes of support before the place: on the edge, which the band has to
    /// reach the end of, and where the cross sections end. Beyond the end of the chain a sheet whose band folds or
    /// whose data end is long enough; one that went on from a change before that on other supports to the end of the
    /// range could run into the band itself.
    goes_on: bool,
}

/// The piece of the edge of `piece` over `range` that rolls on `supports` on the blend `blended`, with its contact
/// curves over that range.
///
/// # Errors
/// [`BlendError::NoSection`] where the band of the blend folds; [`BlendError::CannotExtend`] where the blend ends
/// before the end of the range.
///
/// # Cost
/// The check of the contact curves for running backwards and their fits over the range.
fn rolled_piece(
    piece: &TracedPiece,
    blended: Blended,
    range: (f64, f64),
    supports: [FaceId; 2],
    rolls_on: [Option<EdgeId>; 2],
) -> Result<TracedPiece, BlendError> {
    if let Some(t) = blended.band_folds(range.0, range.1) {
        return Err(BlendError::NoSection(piece.edge, SectionStop::limit(t)));
    }
    rolled_part(piece, blended, range, supports, rolls_on)
}

/// [`rolled_piece`] without the check of its band: for a ball on a cliff edge, which folds only past the place where it
/// reaches the face beyond the edge, which the piece is asked for first.
fn rolled_part(
    piece: &TracedPiece,
    blended: Blended,
    range: (f64, f64),
    supports: [FaceId; 2],
    rolls_on: [Option<EdgeId>; 2],
) -> Result<TracedPiece, BlendError> {
    if let Some((limit, _)) = blended.ends_within(range).into_iter().flatten().next() {
        return Err(BlendError::CannotExtend(ExtendTarget::Edge(piece.edge), limit));
    }
    let contact = |side: SupportSide| {
        blended
            .contact(side, range.0, range.1)
            .map_err(|_| BlendError::CannotExtend(ExtendTarget::Edge(piece.edge), DomainLimit::NoSection))
    };
    Ok(TracedPiece {
        edge: piece.edge,
        chain: piece.chain,
        contacts: [Some(contact(SupportSide::Left)?), Some(contact(SupportSide::Right)?)],
        blended,
        range,
        supports,
        rolls_on,
        passed: piece.passed.clone(),
        walls: piece.walls.clone(),
        square: piece.square,
        width: piece.width,
        reach: piece.reach,
        radius: piece.radius,
        convex: piece.convex,
        apex: None,
        ridge: None,
        caps: [None, None],
        zones: None,
        unreached: None,
    })
}

/// The stations along a piece on a cliff edge at which [`cliff_exit`] asks whether the ball left the wedge of the edge:
/// as many as tell a turn of the wedge by the angle of a quarter of the piece from one that stays in it; the bisection
/// between two stations finds the place.
const CLIFF_STATIONS: usize = 32;

/// The edge of the support `side` of a piece that its strip crosses at u, see [`Builder::strip_crossing`].
///
/// # Preconditions
/// As for [`Builder::strip_crossing`].
///
/// # Errors
/// [`BlendError::IntersectionFailed`] if the crossings fail.
fn strip_crossing(
    world: &World,
    piece: &TracedPiece,
    side: usize,
    u: f64,
) -> Result<Option<(EdgeId, f64)>, BlendError> {
    let support = piece.supports[side];
    let face = world.face(support);
    let Some(lane) = world.edge(piece.edge).lane_in(support) else {
        panic!(
            "the strip crossing of edge {:?} is asked of its support {support:?}, which does not hold it",
            piece.edge
        );
    };
    let from = lane.pcurve().eval(u);
    let to = face.surface().unrolled(piece.contact(side).on_support.eval(u), from);
    line_crossing(
        world,
        support,
        (from, to),
        piece.contact(side).tolerance(),
        (piece.edge, piece.edge),
    )
}

/// The edge of `face` that the straight line in its parameter plane from `from` to `to` crosses first, and where
/// along the line (0 at `from`, 1 at `to`); none if the line stays inside. The edge `entered`, which the line starts
/// on, does not count, nor does a place where the line passes into the face: a line that starts on the boundary, at a
/// vertex of `entered`, enters there and crosses the edge it leaves by. For the blend of the edge `blended`.
///
/// # Errors
/// [`BlendError::IntersectionFailed`] if the crossings fail.
///
/// # Cost
/// The crossings of a line with the loops of the face.
fn line_crossing(
    world: &World,
    face: FaceId,
    (from, to): (Vec2, Vec2),
    tol: f64,
    (entered, blended): (EdgeId, EdgeId),
) -> Result<Option<(EdgeId, f64)>, BlendError> {
    let on = world.face(face);
    let line = PCurve::Line2(Line2::new(from, to - from));
    let curve = Curve::Surface(Arc::new(SurfaceCurve::new(on.surface().clone(), line.clone())));
    let crossings = on
        .crossings(&curve, &line, 0.0, 1.0, tol)
        .map_err(|why| BlendError::IntersectionFailed(BlendCell::Blend(blended), super::SewPartner::Face(face), why))?;
    Ok(crossings
        .iter()
        .filter(|c| c.kind != Transition::Entering)
        .flat_map(|c| c.lanes.iter().map(move |span| (span, c.t0)))
        .map(|(span, t)| (on.lane_at(span.lane).edge().id(), t))
        .find(|&(e, _)| e != entered))
}

/// The places of the blended edge over `over` at which the strip of a piece is asked what it crosses on the support
/// `support`: the middles between the projections of the vertices of the support within `reach` of the edge, the width
/// of the strip, between which the boundary of the support beside the edge keeps its shape, however thin a step of the
/// support is. A vertex farther off can stop no ball of this strip.
///
/// # Cost
/// A projection per vertex of the support and a sort; one vector per piece that overflows.
fn support_stations(world: &World, support: FaceId, edge: EdgeId, over: Range, reach: f64) -> Vec<f64> {
    let e = world.edge(edge);
    let near = |v: VertexRef<'_>| {
        let (s, _) = e.curve().project(v.point(), over.lo(), over.hi());
        match compare_with_tolerance(v.point().dist(e.curve().eval(s)), reach, LINEAR_RESOLUTION) {
            Comparison::Less | Comparison::Within => Some(s),
            Comparison::Greater => None,
        }
    };
    let mut places: Vec<f64> = world
        .face(support)
        .lanes()
        .flat_map(|lane| lane.edge().vertices())
        .filter_map(near)
        .chain([over.lo(), over.hi()])
        .collect();
    places.sort_by(|a, b| compare_exact(*a, *b, "parameters on an edge sorted to find the spans between them"));
    places.dedup_by(|a, b| same_parameter(*a, *b));
    places.windows(2).map(|w| (w[0] + w[1]) / 2.0).collect()
}

/// The blend of `edge` of `chain` whose blend on the faces of the edge has no cross section somewhere along it
/// ([`Unblended::NoSection`]), seeded by a neighbour at a joint: the place of the contact comes from the cross section
/// of the neighbour there, and the ball stands on the face on which its contact point lies ([`seeded_at`]). `rolling`
/// are the edges that have a blend and `blends` those blends, in the same order. The joint at the start of the edge is
/// asked before the one at its end; the blend is the first that runs from the cross section of its joint over the whole
/// edge, or up to where its contact curve has left its support where the chain goes on at the other end
/// ([`EdgeBlended::ends_before`]).
///
/// Empty where no joint of the edge has a neighbour with a blend, or where no blend from a joint reaches so far.
///
/// # Errors
/// [`BlendError::IntersectionFailed`] where the crossings of a line of the way fail.
///
/// # Cost
/// Per joint with a neighbour one cross section of it, and per face of the way the crossings of a line in its parameter
/// plane and the fit of a blend surface over the edge.
fn seeded_blend_of_edge(
    world: &World,
    options: &BlendOptions,
    (edge, chain): (EdgeId, &Chain),
    (rolling, blends): (&[(usize, EdgeId)], &[EdgeBlended]),
    along: &Continuations,
) -> Result<Option<EdgeBlended>, BlendError> {
    for at_end in [false, true] {
        let Some(other) = chain.joined_to((edge, at_end)) else {
            continue;
        };
        let Some(n) = rolling.iter().position(|&(_, x)| x == other.0) else {
            continue;
        };
        if let Some(blend) = seeded_at(world, options, (edge, chain, at_end), (other, &blends[n]), along)? {
            return Ok(Some(blend));
        }
    }
    Ok(None)
}

/// The blend of `edge` of `chain` seeded by the neighbour `neighbour`, the blend of the end `other` of the edge joined to
/// the end of `edge` at its end if `at_end` (its start otherwise), [`seeded_blend_of_edge`].
///
/// The contact points of the cross section of the neighbour at the joint are the places of the contact on its supports,
/// both sides swapped where the two edges meet the vertex with the same end and so run against each other. Per side
/// the ball stands on the face on which its place lies, the face of the edge first: a place on the edge between the
/// face of the neighbour and the face of the edge lies on the face of the edge, as the corner of a joint lies on the
/// edge between both supports ([`on_edge_within`]). Where the place lies off its face, the way goes on along the
/// straight line in the parameter plane of that face from where the way entered it (the edge of the neighbour at the
/// joint, then the edge crossed last) to the place, over the first edge the line crosses, onto the face beyond if the
/// ball goes over that edge ([`goes_over_smooth_edge`]); on that face the place is that of the contact point of the
/// ball that stands on it at the joint, the cross section of a blend of `edge` on the faces reached, started from the
/// place where the line crossed into the face. As for a piece that stands beyond its support from the start
/// ([`cliff_from_start`]). The blend of `edge` on the faces reached starts at the cross section of the joint and runs
/// over the edge (where it runs out at an end, it closes there as on the faces of the edge, [`run_out_ends`]). A side
/// whose face reached is not the face of the edge passes that face and the faces left behind on the way
/// ([`EdgeBlended::passed`]).
///
/// Where the chain goes on at the other end of the edge and the cross sections of a blend end before it, the blend
/// reaches up to where they end, as a blend beyond a change of support does ([`walk_beyond`]), if a contact point lies
/// off its face there: its contact curve has left its support before, and the change of support there carries the
/// piece on to the other end ([`EdgeBlended::ends_before`]). Where both contact points lie on their faces at the end of
/// the cross sections, the ball does not fit there on any support the piece could change to before, since the ball on
/// the supports it comes back to is that of the blend.
///
/// Empty where the neighbour has no cross section at the joint, the way meets an edge the ball does not go over or
/// comes back to a face it left, a blend of the way reaches neither over the edge nor up to where its contact curve has
/// left its support, or the blend reached folds.
///
/// # Errors
/// [`BlendError::IntersectionFailed`] where the crossings of a line fail.
///
/// # Cost
/// One cross section of the neighbour; per face of the way the crossings of a line and the fit of a blend surface over
/// the edge, and one more fit where the way is empty; per blend whose cross sections end before the other end up to
/// [`BLEND_MARCH_HALVINGS`] fits more.
fn seeded_at(
    world: &World,
    options: &BlendOptions,
    (edge, chain, at_end): (EdgeId, &Chain, bool),
    ((neighbour_edge, neighbour_at_end), neighbour): (End, &EdgeBlended),
    along: &Continuations,
) -> Result<Option<EdgeBlended>, BlendError> {
    let e = world.edge(edge);
    let n = world.edge(neighbour_edge);
    let t = if at_end { e.t1() } else { e.t0() };
    let u = if neighbour_at_end { n.t1() } else { n.t0() };
    let Some(places) = neighbour.blended.start_places(u) else {
        return Ok(None);
    };
    // Both edges meet the vertex with their starts or both with their ends: they run against each other.
    let theirs = |side: usize| if at_end == neighbour_at_end { 1 - side } else { side };
    let mut on: [FaceId; 2] = std::array::from_fn(|side| neighbour.supports[theirs(side)]);
    let mut place: [Vec2; 2] = std::array::from_fn(|side| places[theirs(side)]);
    let mut entered = [(neighbour_edge, u); 2];
    let mut left: [Vec<FaceId>; 2] = [Vec::new(), Vec::new()];
    let lanes = support_lanes(e, chain.convex);
    // The way starts at the face of the edge: a contact point on the edge between the face of the neighbour and the
    // face of the edge lies on the face of the edge, as the corner of a joint lies on the edge between both supports.
    for side in 0..2 {
        let own = lanes[side].face().id();
        if on[side] == own || !on_support(world, (on[side], place[side])) {
            continue;
        }
        let Ok(point) = neighbour
            .blended
            .contact_at([SupportSide::Left, SupportSide::Right][theirs(side)], u)
        else {
            return Ok(None);
        };
        let between = world.face(own).lanes().map(|lane| lane.edge()).find_map(|x| {
            x.lane_in(on[side])?;
            // The contact point of a solved cross section is exact to the linear resolution.
            on_edge_within(x, point, (LINEAR_RESOLUTION, chain.radius)).map(|t| (x, t))
        });
        if let Some((x, t)) = between
            && let Some(lane) = x.lane_in(own)
        {
            on[side] = own;
            place[side] = lane.pcurve().eval(t);
            entered[side] = (x.id(), t);
        }
    }
    // The other end of the edge, which the blend may end before where the chain goes on there.
    let other = usize::from(!at_end);
    let joined_beyond = chain.joined_to((edge, !at_end)).is_some();
    let run_outs = chain.run_outs[&edge];
    // The blend on `on` from the cross section of the joint, its places there `seeds`, over the edge; or, where its
    // cross sections end on the edge and the chain goes on at the other end, up to where they end, if a contact point
    // lies off its face there: the contact curve leaves its support before, and the change of support there carries
    // the piece on ([`walk_beyond`]). With the place where it ends before the other end.
    let blend = |on: [FaceId; 2], seeds: [Vec2; 2]| -> Option<(Blended, Option<SectionStop>)> {
        let over = |range: (f64, f64)| blend_from_section(world, (edge, chain), on, (t, seeds), range, along);
        let stop = match over((e.t0(), e.t1())) {
            Ok(blended) => return Some((blended, None)),
            Err(BlendSurfaceError::NoSection(stop)) if joined_beyond && run_outs[other].is_none() => stop,
            Err(_) => return None,
        };
        up_to_the_last_section(
            (t, stop),
            |end| over(if at_end { (end, e.t1()) } else { (e.t0(), end) }).ok(),
            |places| (0..2).any(|side| !on_support(world, (on[side], places[side]))),
        )
        .map(|(blended, stop)| (blended, Some(stop)))
    };
    let mut blended = None;
    while let Some(side) = (0..2).find(|&side| !on_support(world, (on[side], place[side]))) {
        let Some(lane) = world.edge(entered[side].0).lane_in(on[side]) else {
            return Ok(None);
        };
        let surface = world.face(on[side]).surface();
        let from = lane.pcurve().eval(entered[side].1);
        let to = surface.unrolled(place[side], from);
        // A straight line in the parameter plane is exact on its surface: its tolerance is the linear resolution.
        let Some((out, along_line)) =
            line_crossing(world, on[side], (from, to), LINEAR_RESOLUTION, (entered[side].0, edge))?
        else {
            return Ok(None);
        };
        let over = world.edge(out);
        let next = over.faces().map(|f| f.id()).find(|&f| f != on[side]);
        let Some(next) = next.filter(|f| !left[side].contains(f)) else {
            return Ok(None);
        };
        if !goes_over_smooth_edge(world, options, chain.convex, (over, over.is_smooth()), on[side], along) {
            return Ok(None);
        }
        let crossed = from + (to - from) * along_line;
        let (s, _) = over
            .curve()
            .project(surface.eval(crossed.x, crossed.y), over.t0(), over.t1());
        let Some(beyond) = over.lane_in(next) else {
            return Ok(None);
        };
        left[side].push(on[side]);
        on[side] = next;
        entered[side] = (out, s);
        let mut seeds = place;
        seeds[side] = beyond.pcurve().eval(s);
        let Some(found) = blend(on, seeds) else {
            return Ok(None);
        };
        let Some(at_joint) = found.0.start_places(t) else {
            return Ok(None);
        };
        place = at_joint;
        blended = Some(found);
    }
    let Some((blended, ends_before_other)) = blended.or_else(|| blend(on, place)) else {
        return Ok(None);
    };
    // The faces of the way from the face of the edge to the support: the face of the edge, then those left behind.
    let passed: [Vec<FaceId>; 2] = std::array::from_fn(|side| {
        let own = lanes[side].face().id();
        if on[side] == own {
            return Vec::new();
        }
        let mut way = vec![own];
        for &f in &left[side] {
            if f != on[side] && !way.contains(&f) {
                way.push(f);
            }
        }
        way
    });
    let ends_before = ends_before_other.map(|stop| Arc::new(UnreachedEnd { upper: !at_end, stop }));
    Ok(edge_blended(
        world,
        (edge, chain),
        blended,
        chain.run_outs[&edge],
        (on, passed),
        ends_before,
    )
    .ok())
}

/// The blend from the cross section at `from` up to where its cross sections end at `stop`, before the end it was asked
/// for, with the place where it ends as fitted: where a contact point has left its support by then (`left`, asked of
/// the places on both supports), so that a change of support before that end carries the piece on. Empty where both
/// contact points still lie on their supports there, since then the ball does not fit on any support the piece could
/// change to before, and where no part of the blend can be fitted.
///
/// The fit near the end of the cross sections may fail where the surface degenerates: the blend ends short of it
/// ([`ends_short_of`]).
///
/// `blend` is called with an end and gives the blend from `from` to that end, none where it cannot be fitted.
///
/// # Cost
/// Up to [`BLEND_MARCH_HALVINGS`] fits and one cross section.
fn up_to_the_last_section(
    (from, stop): (f64, SectionStop),
    blend: impl Fn(f64) -> Option<Blended>,
    left: impl Fn([Vec2; 2]) -> bool,
) -> Option<(Blended, SectionStop)> {
    let (blended, end) = ends_short_of(from, stop.at).find_map(|end| Some((blend(end)?, end)))?;
    left(blended.start_places(end)?).then_some((blended, SectionStop { at: end, ..stop }))
}

/// The blend of `edge` of `chain` on the faces `on` over `range`, from the cross section at `t`, an end of it, whose
/// places on them lie near `seeds`; where it runs out at an end, it closes there as on the faces of the edge ([`run_out_ends`]).
///
/// # Errors
/// Those of [`Surface::blend_opening`].
///
/// # Cost
/// The fit of a blend surface over `range`.
fn blend_from_section(
    world: &World,
    (edge, chain): (EdgeId, &Chain),
    on: [FaceId; 2],
    (t, seeds): (f64, [Vec2; 2]),
    range: (f64, f64),
    along: &Continuations,
) -> Result<Blended, BlendSurfaceError> {
    let e = world.edge(edge);
    let [first, second] = on.map(|f| {
        let face = world.face(f);
        BlendSupport::Surface(face.surface().clone(), centre_side(face.facing(), chain.convex))
    });
    let run_outs = chain.run_outs[&edge];
    let start = if run_outs.iter().all(Option::is_none) {
        BlendStart::Section(t, seeds)
    } else {
        let lanes = support_lanes(e, chain.convex);
        BlendStart::RunOuts(BlendRunOuts {
            start: RunOutStart::Section(t, seeds),
            ends: run_out_ends(run_outs, |s| lanes.map(|l| l.pcurve().eval(s)), range),
        })
    };
    let section = chain.section_along(edge);
    Surface::blend_opening(
        &first,
        &second,
        &section,
        e.curve(),
        range,
        false,
        start,
        None,
        along.of(e),
    )
}

/// The blend of `edge` of `chain` whose ball touches no place of a face of the edge, because that face is narrower than
/// the ball reaches or more tightly curved than it, on the face behind that one: per side the ball stands on the face
/// beyond the smooth edge of the face of the edge that lies nearest to the middle of the edge, if it goes over that
/// edge ([`goes_over_smooth_edge`]), and on the face of the edge on the other side. The face between lies in the strip
/// and is passed ([`EdgeBlended::passed`]), e.g. an older, smaller round along the edge whose other rim the new ball
/// clears. The first side with such a ball is taken.
///
/// Where a contact curve on the face of the edge would meet the edge at an end while the supports still open
/// ([`RunOut::Point`], [`RunOut::Section`]), it does so on a support the ball no longer stands on: the blend reaches
/// that end as any other.
///
/// Empty where neither side has one: no smooth edge lies beside the edge across the face, the ball does not reach both
/// ends of the edge ([`Stand::blend`]), at the middle of the edge a contact point lies off its face, or the ball there
/// or at an end of the edge cuts the face it passes. Empty too where the faces of the edge become tangent at an end
/// ([`RunOut::Tangent`]), and for a section that is no arc of a ball.
///
/// # Cost
/// Per side a projection on every edge of the face, the fit of a blend surface over the edge, two classifications and
/// [`CLEARANCE_STATIONS`] projections.
fn blend_across_a_face(
    world: &World,
    options: &BlendOptions,
    (edge, chain): (EdgeId, &Chain),
    along: &Continuations,
) -> Option<EdgeBlended> {
    let e = world.edge(edge);
    if !chain.section.is_ball_arc() || chain.run_outs[&edge].contains(&Some(RunOut::Tangent)) {
        return None;
    }
    let lanes = support_lanes(e, chain.convex);
    let middle = (e.t0() + e.t1()) / 2.0;
    let point = e.curve().eval(middle);
    (0..2).find_map(|side| {
        let own = lanes[side].face();
        // The rim across the face: beside the middle of the edge, not at a vertex of the rim.
        let (rim, s, _) = own
            .edges()
            .filter(|x| x.id() != edge)
            .filter_map(|x| {
                let (s, d) = x.curve().project(point, x.t0(), x.t1());
                inside(x.t0(), x.t1(), s).then_some((x, s, d))
            })
            .min_by(|(_, _, p), (_, _, q)| {
                compare_exact(
                    *p,
                    *q,
                    "distances of the edges of a face from one point, the nearest of which is taken; a tie is either",
                )
            })?;
        if !goes_over_smooth_edge(world, options, chain.convex, (rim, rim.is_smooth()), own.id(), along) {
            return None;
        }
        let beyond = rim.lanes().find(|l| l.face().id() != own.id())?;
        let kept = &lanes[1 - side];
        let (mut supports, mut seeds) = ([own.id(); 2], [Vec2::ZERO; 2]);
        supports[side] = beyond.face().id();
        seeds[side] = beyond.pcurve().eval(s);
        supports[1 - side] = kept.face().id();
        seeds[1 - side] = kept.pcurve().eval(middle);
        let stand = Stand {
            supports: supports.map(|f| {
                let face = world.face(f);
                BlendSupport::Surface(face.surface().clone(), centre_side(face.facing(), chain.convex))
            }),
            range: (e.t0(), e.t1()),
            at: middle,
            seeds,
            width: chain.radius,
            may_end: [false; 2],
        };
        let (blended, _, _) = stand.blend(world, (edge, chain), |_| false, along)?;
        let places = blended.start_places(middle)?;
        if (0..2).any(|k| !on_support(world, (supports[k], places[k]))) {
            return None;
        }
        // The ball clears the face it passes: no place of that face lies inside the ball.
        let tol = floored_tolerance(own.largest_edge_tolerance());
        let clears = part_bounds(e.t0(), e.t1(), CLEARANCE_STATIONS - 1).all(|t| {
            blended.ball_and_contacts(t).is_ok_and(|(centre, contacts)| {
                let (_, nearest) = own.surface().project(centre, own.uv_box());
                compare_with_tolerance(nearest, centre.dist(contacts[side]), tol) != Comparison::Less
            })
        });
        if !clears {
            return None;
        }
        let mut passed = [Vec::new(), Vec::new()];
        passed[side].push(own.id());
        edge_blended(world, (edge, chain), blended, [None; 2], (supports, passed), None).ok()
    })
}

/// The places along an edge at which [`blend_across_a_face`] asks whether the ball clears the face it passes: both ends
/// and the middle. The rim of the face and the edge run beside each other, so the ball comes nearest to the face at an
/// end where they converge, and between the ends where the face bulges.
const CLEARANCE_STATIONS: usize = 3;

/// A ball that stands on its supports at a place inside an edge, from which its blend is marched both ways
/// ([`Stand::blend`]).
struct Stand {
    /// What the ball stands on, left and right.
    supports: [BlendSupport; 2],
    /// The part of the edge the blend is asked for.
    range: (f64, f64),
    /// The place inside it.
    at: f64,
    /// Where the contact points of the cross section there are sought on the supports.
    seeds: [Vec2; 2],
    /// The width of the strip, the first step of the march.
    width: f64,
    /// Per end of the range whether the blend may end before it, where a contact point has left its support by then.
    may_end: [bool; 2],
}

/// The surface of a blend, the part of the edge it holds over, and the end of the range it has yet to reach.
type StoodBlend = (Blended, (f64, f64), Option<Arc<UnreachedEnd>>);

impl Stand {
    /// The blend of the edge over the range from the cross section at the place where the ball stands. A blend starts
    /// at a cross section at an end of its range, so it runs first from that place back to the start, and from there
    /// over the whole; in steps that double, so that a blend that does not get there stops at the first step it fails,
    /// before its fit runs into what lies beyond. At one end, where it may ([`Stand::may_end`]), it reaches only up to
    /// where its cross sections end, if a contact point has left its support by then (`left`, asked of the places on
    /// both supports; [`up_to_the_last_section`]). Empty where it does not get that far or the course of the section
    /// has no place over the range.
    ///
    /// # Cost
    /// The fits of a blend surface over the steps, whose lengths double.
    fn blend(
        &self,
        world: &World,
        (edge, chain): (EdgeId, &Chain),
        left: impl Fn([Vec2; 2]) -> bool,
        along: &Continuations,
    ) -> Option<StoodBlend> {
        let e = world.edge(edge);
        // The reason, if it has no cross section somewhere.
        let blend = |range: (f64, f64), at: f64, seeds: [Vec2; 2]| -> Result<Blended, Option<SectionStop>> {
            let section = chain
                .section_over(world, edge, range, along.of(e).as_deref())
                .map_err(|_| None)?;
            Surface::blend_opening(
                &self.supports[0],
                &self.supports[1],
                &section,
                e.curve(),
                range,
                false,
                BlendStart::Section(at, seeds),
                None,
                along.of(e),
            )
            .map_err(|why| match why {
                BlendSurfaceError::NoSection(stop) => Some(stop),
                BlendSurfaceError::TooNarrow(_) | BlendSurfaceError::Unsupported => None,
            })
        };
        // From the cross section at `from` with its places `seeds` to an end of the range, with how far it got.
        let march = |from: f64, seeds: [Vec2; 2], upper: bool, may_end: bool| {
            let target = [self.range.0, self.range.1][usize::from(upper)];
            let over = |end: f64| blend(if upper { (from, end) } else { (end, from) }, from, seeds);
            let mut reached = None;
            for end in reaches_towards(from, target, self.width) {
                match over(end) {
                    Ok(blended) => reached = Some((blended, end, None)),
                    Err(Some(stop)) if may_end => {
                        let (blended, stop) = up_to_the_last_section((from, stop), |end| over(end).ok(), &left)?;
                        return Some((blended, stop.at, Some(Arc::new(UnreachedEnd { upper, stop }))));
                    }
                    Err(_) => return None,
                }
            }
            reached
        };
        let (back, a, short) = march(self.at, self.seeds, false, self.may_end[0])?;
        let (blended, b, short_above) = march(a, back.start_places(a)?, true, short.is_none() && self.may_end[1])?;
        Some((blended, (a, b), short.or(short_above)))
    }
}

/// What a ball stands on from the start where its strip overflows a support ([`cliff_from_start`]).
enum StandsOn {
    /// It rolls along the edge of the support, a cliff edge.
    Edge(Arc<CurveSupport>),
    /// It stands on the face beyond a smooth edge of the support.
    Face(FaceId),
}

/// The first contact with a rim when the ball never stood on its support. The station u is on the
/// blended Edge. A smooth crossing names the Face across it. Established by [`whole_overflows`].
#[derive(Clone, Copy)]
struct WholeOverflow {
    crossed: EdgeId,
    u: f64,
    beyond: Option<FaceId>,
}

/// Find the contacts wholly beyond a support on both sides before changing either. Register the walls: a Face beyond a
/// smooth rim that no ball of the size touches, by the offset geometry, and one through which the chord of a chamfer
/// passes ([`stands_beyond`]). Each of the remaining contacts can start a roll at its station.
///
/// # Errors
/// Returns the intersection failure of a strip or contact, or [`BlendError::Overflow`] when trimming is forbidden.
///
/// # Cost
/// One classification at the middle per side. Off the support, the crossings at the stations of the strip,
/// the crossings of the other contact and one bound over the Face beyond a smooth rim.
fn whole_overflows(
    world: &World,
    options: &BlendOptions,
    chain: &Chain,
    piece: &mut TracedPiece,
    along: &Continuations,
) -> Result<[Option<WholeOverflow>; 2], BlendError> {
    let e = world.edge(piece.edge);
    let (t0, t1) = piece.edge_range(world);
    let Some(over) = Range::new(piece.range.0, piece.range.1).overlap(Range::new(t0, t1)) else {
        return Ok([None, None]);
    };
    let mut overflows = [None, None];
    for (side, slot) in overflows.iter_mut().enumerate() {
        let (Some(contact), None) = (&piece.contacts[side], piece.rolls_on[side]) else {
            continue;
        };
        let support = piece.supports[side];
        let middle = (over.lo() + over.hi()) / 2.0;
        if e.lane_in(support).is_none() || on_support(world, (support, contact.on_support.eval(middle))) {
            continue;
        }
        // Where the support reaches farthest towards the contact curve the ball meets its edge first: a support with
        // steps of different reach along the blended edge keeps the farthest of them, and the blend clears the others.
        let reach = contact.curve.eval(middle).dist(e.curve().eval(middle));
        let farthest_of = |stations: Vec<f64>| -> Result<Option<(EdgeId, f64)>, BlendError> {
            let mut farthest: Option<(EdgeId, f64, f64)> = None;
            for station in stations {
                if let Some((edge, reach)) = strip_crossing(world, piece, side, station)?
                    && farthest.is_none_or(|(_, _, most)| {
                        compare_exact(
                            reach,
                            most,
                            "how far along a strip, of which the farthest; a tie is either",
                        ) == Ordering::Greater
                    })
                {
                    farthest = Some((edge, reach, station));
                }
            }
            Ok(farthest.map(|(edge, _, station)| (edge, station)))
        };
        let stations = support_stations(world, support, piece.edge, over, reach);
        if stations
            .iter()
            .any(|&station| on_support(world, (support, contact.on_support.eval(station))))
        {
            continue;
        }
        let Some(of_the_piece) = farthest_of(stations)? else {
            continue;
        };
        // The ball is stood where the other side stands on its support, so that the piece holds both its supports
        // there and its split keeps that part ([`first_change`]): at the farthest of the stations of the parts the
        // other side holds. Where it holds the whole piece those are the stations above; where it holds none, the
        // stations of the whole piece are taken, and the choice between the sides below takes that ball last. Where
        // the strip crosses nothing at the stations of those parts, the contact point lies on the support there, and
        // the ball stood on it.
        let kept = 1 - side;
        let held = parts_on_support(world, piece, kept, over)?;
        let whole =
            matches!(&held[..], [part] if same_parameter(part.lo(), over.lo()) && same_parameter(part.hi(), over.hi()));
        let place = if held.is_empty() || whole {
            Some(of_the_piece)
        } else {
            farthest_of(
                held.into_iter()
                    .flat_map(|part| support_stations(world, support, piece.edge, part, reach))
                    .collect(),
            )?
        };
        let Some((crossed, u)) = place else {
            continue;
        };
        let Some(partner) = world.edge(crossed).lane_in(support).and_then(|l| l.partner()) else {
            // The strip reaches a free boundary. There is no adjacent support to roll onto.
            continue;
        };
        let edge = partner.edge();
        let second = piece.rolls_on[kept].is_some();
        // Over a smooth edge that a ball goes over ([`goes_over_smooth_edge`]) the ball that never stood on its support
        // stands on the face beyond from the start, as a contact curve that crosses the edge goes on there.
        let beyond = goes_over_smooth_edge(world, options, piece.convex, (edge, edge.is_smooth()), support, along)
            .then(|| partner.face().id())
            .filter(|&f| f != support);
        // Only the arc of a ball rolls along an edge: the contact curves of any other section overflow and notch.
        if beyond.is_none() && !chain.section.is_ball_arc() {
            continue;
        }
        // A chord that passes through the face beyond stays on the continuation of its support, and that face trims it.
        let runs_past = beyond.is_some_and(|face| {
            let at = (piece.contact_point(side, u), piece.contact_tolerance(side));
            !stands_beyond(world, (options, chain), (piece.edge, u), (support, face), at)
        });
        // A contact curve that crosses the boundary of its support anywhere in the range, on the edge or in the
        // extension beyond the end of the chain, stood on it there, and over a smooth edge the support changes at that
        // crossing ([`change_supports`]); only a ball that never stood on it stands beyond from the start.
        if beyond.is_some() && crosses_its_support(world, piece, side)? {
            continue;
        }
        if let Some(face) = beyond
            && whole
            && !second
            && let Some(lane) = e.lane_in(piece.supports[kept])
            && (runs_past
                || chain
                    .section_along(piece.edge)
                    .constant_offsets()
                    .is_some_and(|offsets| {
                        ContactWall::excludes_centre(piece, lane, world.face(face), [offsets[kept], offsets[side]], u)
                    }))
        {
            if !options.overflow.notch {
                return Err(BlendError::Overflow(piece.edge, crossed));
            }
            piece.walls.push(ContactWall {
                support,
                beyond: face,
                range: Range::new(piece.range.0, piece.range.1),
            });
            continue;
        }
        if runs_past {
            continue;
        }
        *slot = Some(WholeOverflow { crossed, u, beyond });
    }
    Ok(overflows)
}

/// `piece` rolled along the edge of a support its strip overflows from the start: where the contact curve on a side
/// lies beyond the support at the middle of the piece on the blended edge, and the table of overflows gives a cliff
/// edge for the edge between (a round wider than the side it stands on), or on a face beyond that edge where it is
/// smooth and the ball goes over it ([`goes_over_smooth_edge`]): the face on which the contact point lies, reached
/// along the line in the parameter plane of each face from the edge entered to the contact point, over every smooth
/// edge the ball goes over, the faces left behind passed ([`TracedPiece::passed`]). The edge and the face are sought at
/// a place where the other side stands on its support, the farthest station of the parts of the piece it holds
/// ([`parts_on_support`]), so that the piece holds both its supports there and its split keeps that part
/// ([`first_change`]); where the other side holds no part, at the farthest station of the whole piece. Of the two
/// sides, the ball whose other side stands on its support at its place is taken first; the edge of a support narrower
/// than the reach, which the table keeps by its place alone ([`OverflowPlace::Beyond`]), is kept only where the other
/// side stands. No crossing tells where the ball leaves the support, because it never stood on it; the piece starts
/// there, from the ball of the blend on the continuation of the support, and leaves the edge where [`cliff_end`] says.
/// A face on the way that carries no ball is passed on the way to the contact point of the ball before it. A ball on a
/// face beyond a smooth edge may leave that face before a joint of the chain: the piece then reaches up to where its
/// cross sections end, if its contact curve has left the face by then, and the change of support there carries it on
/// ([`TracedPiece::unreached`]).
/// Empty where nothing of this holds, no such ball exists, or the line meets an edge the ball does not go over before
/// it reaches the contact point.
///
/// # Errors
/// [`BlendError::IntersectionFailed`] if the crossings of the strip fail; [`BlendUnsupported::Overflow`] if the
/// cliff curve has no supported unbounded continuation; those of [`rolled_part`].
///
/// # Cost
/// Per face on the way the crossings of a line in its parameter plane and the fit of a blend surface over the piece.
fn cliff_from_start(
    world: &World,
    (options, chains): (&BlendOptions, &[Chain]),
    piece: &mut TracedPiece,
    along: &Continuations,
    initial: Option<[Option<WholeOverflow>; 2]>,
) -> Result<Option<TracedPiece>, BlendError> {
    let e = world.edge(piece.edge);
    let chain = &chains[piece.chain];
    let overflows = match initial {
        Some(known) => known,
        None => whole_overflows(world, options, chain, piece, along)?,
    };
    let mut off_its_support = None;
    for (side, overflow) in overflows.into_iter().enumerate() {
        let Some(WholeOverflow { crossed, u, beyond }) = overflow else {
            continue;
        };
        if beyond.is_some_and(|face| piece.trimmed_at(side, face, u)) {
            continue;
        }
        let edge = world.edge(crossed);
        let kept = 1 - side;
        let support = piece.supports[side];
        let ends = chain.end_vertices(world);
        let at_chain_end = edge.vertices().any(|v| ends.contains(&v.id()));
        let rounded = chains.iter().any(|c| c.edges.contains(&crossed));
        let place = OverflowPlace::of(at_chain_end, true);
        let entry = overflowed(options, chain, edge, place);
        let transfer = beyond.is_some()
            && place == OverflowPlace::Beyond
            && options.overflow.notch
            && !options.overflow.keep
            && !options.cliff_edges.contains(&crossed);
        if transfer && options.notch_beyond {
            continue;
        }
        // A ball on two edges touches neither support: only where the table insists on the second edge, of the opposite
        // convexity, not where keeping it is a wish (a plate thinner than the convex round of its rim, whose reference
        // holds the notch).
        let second = piece.rolls_on[1 - side].is_some();
        if second && beyond.is_none() && entry != Overflowed::Cliff && keeps_or_fails(options) {
            return Err(BlendError::Overflow(piece.edge, crossed));
        }
        if (edge.is_smooth() && !options.overflow.keep && beyond.is_none())
            || rounded
            || (beyond.is_none() && !rolls_along(entry))
            || (second && (beyond.is_some() || entry != Overflowed::Cliff))
        {
            continue;
        }
        // The table keeps this edge only where the blend can be built with it, unless it keeps every edge.
        let kept_where_built = beyond.is_none() && entry == Overflowed::Kept && !options.overflow.keep;
        let stands_on = match beyond {
            Some(face) => StandsOn::Face(face),
            None => StandsOn::Edge(Arc::new(
                cliff_support(world, support, crossed, along)
                    .ok_or(BlendError::Unsupported(BlendUnsupported::Overflow(piece.edge, crossed)))?,
            )),
        };
        let centre = piece.blended.centre_at(u);
        // Beside the blended edge at u: the centre may lie on an axis, as far from every point of a circle.
        let (s, _) = edge.curve().project(e.curve().eval(u), edge.t0(), edge.t1());
        let pole = piece
            .blended
            .touch([SupportSide::Left, SupportSide::Right][kept])
            .and_then(Touch::point);
        let kept_seed = match pole.or_else(|| piece.apex_on(kept).map(|apex| apex.position)) {
            // A ball that touched the other support in a pole, or at the apex where its band ends there, has no
            // contact curve on it and leaves it now, towards the blended edge at u: halfway there for a start, the
            // point itself having no direction.
            Some(point) => {
                let face = world.face(piece.supports[kept]);
                let towards = (point + e.curve().eval(u)) * 0.5;
                face.surface().project(towards, face.uv_box()).0
            }
            None => support_place(world, piece, kept, u, along),
        };
        // The place on a face of the point of one of its edges nearest to the blended edge at u, and that point's
        // parameter on the edge: where a ball that comes over the edge begins on the face.
        let beside = |over: EdgeRef<'_>, f: FaceId| {
            let (s, _) = over.curve().project(e.curve().eval(u), over.t0(), over.t1());
            let face = world.face(f);
            (s, face.surface().project(over.curve().eval(s), face.uv_box()).0)
        };
        // The piece rolled on what the ball stands on from the start, from the place `seed` on it; empty where no
        // blend can be built there, an error where the blend built is no piece.
        let stood = |stands_on: &StandsOn, seed: Vec2| -> Result<Option<TracedPiece>, ()> {
            let mut seeds = [Vec2::ZERO; 2];
            seeds[side] = seed;
            seeds[kept] = kept_seed;
            let mut rolls_on = piece.rolls_on;
            let mut supports = piece.supports;
            match stands_on {
                StandsOn::Face(f) => supports[side] = *f,
                StandsOn::Edge(_) => rolls_on[side] = Some(crossed),
            }
            let support_of = |k: usize| {
                if k == side {
                    return match stands_on {
                        StandsOn::Edge(curve) => BlendSupport::Curve(curve.clone()),
                        StandsOn::Face(f) => {
                            let face = world.face(*f);
                            BlendSupport::Surface(face.surface().clone(), centre_side(face.facing(), chain.convex))
                        }
                    };
                }
                if let Some(rolled) = piece.rolls_on[k] {
                    return BlendSupport::Curve(Arc::new(
                        cliff_support(world, piece.supports[k], rolled, along)
                            .expect("a rolled piece has a supported cliff curve"),
                    ));
                }
                let face = world.face(piece.supports[k]);
                BlendSupport::Surface(face.surface().clone(), centre_side(face.facing(), chain.convex))
            };
            // A ball on a face beyond a smooth edge may leave that face again before the piece ends: its blend then
            // need not reach a joint of the chain, only the place where its contact curve has left the face, and the
            // change of support there carries the piece on ([`TracedPiece::unreached`]). One end at most.
            let may_end = [false, true].map(|upper| {
                matches!(stands_on, StandsOn::Face(_))
                    && piece.unreached.is_none()
                    && chain.joined_to((piece.edge, upper)).is_some()
                    && chain.run_outs[&piece.edge][usize::from(upper)].is_none()
            });
            let left = |places: [Vec2; 2]| {
                (0..2).any(|k| rolls_on[k].is_none() && !on_support(world, (supports[k], places[k])))
            };
            let stand = Stand {
                supports: [support_of(0), support_of(1)],
                range: piece.range,
                at: u,
                seeds,
                width: piece.width,
                may_end,
            };
            let Some((blended, (a, b), short)) = stand.blend(world, (piece.edge, chain), left, along) else {
                return Ok(None);
            };
            let window = sheet_window(e.curve(), piece.edge_range(world), (a, b), piece.width);
            let blended = blended.extended(window.0, window.1);
            let unreached = short.or_else(|| piece.unreached.clone());
            rolled_part(piece, blended, (a, b), supports, rolls_on)
                .map(|part| Some(TracedPiece { unreached, ..part }))
                .map_err(|_| ())
        };
        let seed = match &stands_on {
            StandsOn::Edge(curve) => curve.place(s, centre),
            StandsOn::Face(f) => beside(edge, *f).1,
        };
        let Ok(mut found) = stood(&stands_on, seed) else {
            return Ok(None);
        };
        let mut passed = Vec::new();
        if let Some(face) = beyond {
            // The ball stands on the face on which its contact point lies. Where that is not the face beyond the edge
            // either, the way goes on from there towards the contact point, over every smooth edge a ball goes over,
            // until it stands; a ball that stands on none of them stands on nothing here. A face of the way that has no
            // ball on its continuation is passed by the way to the contact point of the ball before it.
            let mut entered = (crossed, s);
            let mut on = face;
            let mut aim = (piece.contact_point(side, u), piece.contact_tolerance(side));
            passed.push(support);
            loop {
                let surface = world.face(on).surface();
                let place = match found.as_ref().and_then(|part| part.contacts[side].as_ref()) {
                    Some(contact) => {
                        aim = (contact.curve.eval(u), contact.tolerance());
                        contact.on_support.eval(u)
                    }
                    // Without a ball the section goes on only from a face that carries it: the contact moves over the
                    // edge between two such faces steadily, and jumps over a face that carries none.
                    None if !chain.sections[&piece.edge].has_contacts_of_a_ball() => break,
                    None => {
                        let reach = aim.0.dist(e.curve().eval(u));
                        surface
                            .project(aim.0, surface.grown_range(world.face(on).uv_box(), reach))
                            .0
                    }
                };
                if on_support(world, (on, place)) {
                    break;
                }
                found = None;
                passed.push(on);
                let Some(lane) = world.edge(entered.0).lane_in(on) else {
                    break;
                };
                let from = lane.pcurve().eval(entered.1);
                let to = surface.unrolled(place, from);
                let ends = (entered.0, piece.edge);
                let Some((out, _)) = line_crossing(world, on, (from, to), aim.1, ends)? else {
                    break;
                };
                let over = world.edge(out);
                let next = over.faces().map(|f| f.id()).find(|&f| f != on);
                let Some(next) = next.filter(|f| !passed.contains(f)) else {
                    break;
                };
                if !goes_over_smooth_edge(world, options, piece.convex, (over, over.is_smooth()), on, along)
                    || !stands_beyond(world, (options, chain), (piece.edge, u), (on, next), aim)
                {
                    break;
                }
                let (s, seed) = beside(over, next);
                found = match stood(&StandsOn::Face(next), seed) {
                    Err(()) => return Ok(None),
                    Ok(found) => found,
                };
                on = next;
                entered = (out, s);
            }
        }
        let Some(mut part) = found else {
            continue;
        };
        if beyond.is_some() {
            part.passed[side] = passed;
        }
        // Of the two sides, where the contact curves of both lie beyond their supports, the ball that stands on
        // the support it keeps is taken: only that one touches a face.
        let stands = part.contacts[kept]
            .as_ref()
            .is_none_or(|c| on_support(world, (part.supports[kept], c.on_support.eval(u))));
        if stands {
            if kept_where_built {
                along.kept_beyond.set(true);
            }
            if transfer {
                along.rolled_beyond.set(true);
            }
            return Ok(Some(part));
        }
        // The table keeps the edge of a support the ball never stood on where the other side stands on its support.
        // Where both sides lie beyond their supports, either ball would roll along a far edge, the two shapes differ,
        // and nothing in the geometry tells them apart: such an edge is not kept, and the side notches.
        if !kept_where_built {
            off_its_support.get_or_insert(part);
        }
    }
    Ok(off_its_support)
}

/// The far edges of supports narrower than the reach of a ball that `pieces` keep where a blend that ends at the same
/// vertex notches over the same support. Where two blends of one convexity meet over a support beyond which both lie,
/// one ball on its far edge and one on its continuation have their centres at different depths, and the blends end in a
/// step beside each other. So the blends that meet there keep the far edges of the support together or notch over it
/// together: an edge kept beside a notch is given up, which makes a notch of its blend and so reaches the next blend at
/// the other end of that.
///
/// | The blend beside it over the same support | An edge the table keeps where it can be built ([`Overflowed::Kept`]) |
/// |---|---|
/// | Keeps its far edge | Stays |
/// | Stands on the support somewhere along its edge | Stays: the depth of its ball follows from the support |
/// | Lies beyond the whole support and notches, because its far edge is smooth, blended, or no ball rolls along it | Is given up |
///
/// An edge of the opposite convexity, one the caller names and every edge where the options keep them all stay in any
/// case.
///
/// # Errors
/// [`BlendError::IntersectionFailed`] where the crossings of a contact curve with its support fail.
///
/// # Cost
/// O(pieces) without a kept edge. With one, a map over the ends of the pieces, and per blend beside a kept edge the
/// crossings of its contact curve with the support.
fn kept_beside_a_notch(
    world: &World,
    (options, chains): (&BlendOptions, &[Chain]),
    pieces: &[TracedPiece],
) -> Result<Vec<EdgeId>, BlendError> {
    if options.overflow.keep || !options.overflow.notch {
        return Ok(Vec::new());
    }
    let kept = |piece: &TracedPiece, side: usize| {
        piece.rolls_on[side].filter(|far| {
            let entry = overflowed(options, &chains[piece.chain], world.edge(*far), OverflowPlace::Beyond);
            entry == Overflowed::Kept && !options.cliff_edges.contains(far)
        })
    };
    if !pieces
        .iter()
        .any(|piece| (0..2).any(|side| kept(piece, side).is_some()))
    {
        return Ok(Vec::new());
    }
    // Per vertex where a chain ends, support there and convexity the sides of the pieces over it: of the parts of a
    // split piece the one that reaches the vertex along the edge.
    let mut over: BTreeMap<(VertexId, FaceId, bool), Vec<(usize, usize)>> = BTreeMap::new();
    let mut beside_edge = vec![None; pieces.len()];
    for (i, piece) in pieces.iter().enumerate() {
        let edge = world.edge(piece.edge);
        let (t0, t1) = piece.edge_range(world);
        let part = Range::new(piece.range.0, piece.range.1).overlap(Range::new(t0, t1));
        let Some(part) = part.filter(|part| !is_sliver(part.lo(), part.hi())) else {
            continue;
        };
        beside_edge[i] = Some(part);
        for (upper, t, vertex) in [(false, t0, edge.start()), (true, t1, edge.end())] {
            let Some(vertex) = vertex else { continue };
            if part.holds(t) != Placement::Within || chains[piece.chain].joined_to((piece.edge, upper)).is_some() {
                continue;
            }
            for side in 0..2 {
                over.entry((vertex.id(), piece.supports[side], piece.convex))
                    .or_default()
                    .push((i, side));
            }
        }
    }
    let mut notched = Vec::new();
    for (&place, beside) in &over {
        if !beside.iter().any(|&(i, side)| kept(&pieces[i], side).is_some()) {
            continue;
        }
        for &(i, side) in beside {
            let part = beside_edge[i].expect("a piece at a vertex lies beside its edge");
            if parts_on_support(world, &pieces[i], side, part)?.is_empty() {
                notched.push(place);
                break;
            }
        }
    }
    let mut given_up = BTreeSet::new();
    while let Some(place) = notched.pop() {
        let (_, support, convex) = place;
        for &(i, side) in over.get(&place).into_iter().flatten() {
            if let Some(far) = kept(&pieces[i], side)
                && given_up.insert(far)
            {
                notched.extend(world.edge(pieces[i].edge).vertices().map(|v| (v.id(), support, convex)));
            }
        }
    }
    Ok(given_up.into_iter().collect())
}

/// Whether the chord and length of this spring both fail to resolve an Edge
/// longer than its minimum feature size.
fn short_contact(contact: &ContactCurve, lo: f64, hi: f64) -> bool {
    let tol = contact.tolerance();
    let minimum = MIN_FEATURE_FACTOR * tol;
    let not_certainly_longer = |length: f64| match compare_with_tolerance(length, minimum, tol) {
        Comparison::Less | Comparison::Within => true,
        Comparison::Greater => false,
    };
    not_certainly_longer(contact.curve.eval(lo).dist(contact.curve.eval(hi)))
        && contact.curve.length(lo, hi).is_ok_and(not_certainly_longer)
}

/// The parts of `over`, a range of the parameter of `piece`, on which its contact curve on `side` lies on its support:
/// of the stretches between its crossings with the loops of the support, those whose middle lies on it, in the order
/// of u; a stretch within the tolerances of its ends is none ([`contact_intervals`]). The whole of `over` for a side
/// without a contact curve (a pole) or one that rolls along a cliff edge, whose contact is that edge.
///
/// # Errors
/// [`BlendError::IntersectionFailed`] where the crossings fail.
///
/// # Cost
/// The crossings of the contact curve with the loops of its support over `over`, and a classification per stretch.
fn parts_on_support(world: &World, piece: &TracedPiece, side: usize, over: Range) -> Result<Vec<Range>, BlendError> {
    let (Some(contact), None) = (&piece.contacts[side], piece.rolls_on[side]) else {
        return Ok(vec![over]);
    };
    Ok(
        contact_intervals(world, piece.supports[side], contact, over, BlendCell::Blend(piece.edge))?
            .filter_map(|(part, on)| on.then_some(part))
            .collect(),
    )
}

/// Every contact interval between consecutive places, in travel order, with its classification on the support. The
/// places are the ends of `over` and the crossings with the Loops of the support. Each crossing is known only within
/// the tolerances of the contact and of the Edge it crosses. Two places between which the contact covers no more than
/// that are one place, at the end of `over` where one of them is that end: the noise of a crossing beside a Vertex
/// makes no interval of its own.
///
/// # Errors
/// [`BlendError::IntersectionFailed`] where the crossings fail.
///
/// # Cost
/// The crossings of the contact with the Loops of its support over `over`, a box of the contact per place and a
/// classification per interval.
fn contact_intervals(
    world: &World,
    support: FaceId,
    contact: &ContactCurve,
    over: Range,
    cell: BlendCell,
) -> Result<impl Iterator<Item = (Range, bool)>, BlendError> {
    let face = world.face(support);
    let crossings = face
        .crossings(
            &contact.curve,
            &contact.on_support,
            over.lo(),
            over.hi(),
            contact.tolerance(),
        )
        .map_err(|why| BlendError::IntersectionFailed(cell, super::SewPartner::Face(support), why))?;
    // Each place with the tolerance of the Edges crossed there.
    let mut places: Vec<(f64, f64)> = crossings
        .iter()
        .flat_map(|c| {
            let crossed = largest_tolerance(c.lanes.iter().map(|span| face.lane_at(span.lane).edge().tolerance()));
            [(c.t0, crossed), (c.t1, crossed)]
        })
        .collect();
    places.sort_by(|a, b| compare_exact(a.0, b.0, "parameters along one contact curve sorted into stretches"));
    let one_place = |(a, tol_a): (f64, f64), (b, tol_b): (f64, f64)| {
        let extent = contact.curve.bounding_box(a, b).diagonal();
        classify(extent, contact.tolerance() + larger_tolerance(tol_a, tol_b)) == Comparison::Within
    };
    let end = (over.hi(), 0.0);
    let mut bounds = vec![(over.lo(), 0.0)];
    for place in places {
        let last = *bounds.last().expect("the start of the range is a place");
        if !one_place(last, place) && !one_place(place, end) {
            bounds.push(place);
        }
    }
    bounds.push(end);
    let stretches: Vec<(f64, f64)> = bounds.windows(2).map(|w| (w[0].0, w[1].0)).collect();
    Ok(stretches
        .into_iter()
        .filter(|&(a, b)| !is_sliver(a, b))
        .map(move |(a, b)| {
            let on = on_support(world, (support, contact.on_support.eval((a + b) / 2.0)));
            (Range::new(a, b), on)
        }))
}

/// The places on the way from `from` to `target` at distances that double from `first`, and `target` last.
fn reaches_towards(from: f64, target: f64, first: f64) -> impl Iterator<Item = f64> {
    let span = (target - from).abs();
    let doublings = std::iter::successors(Some(first), |d| Some(d * 2.0));
    let reaches = doublings.take_while(move |&d| {
        compare_exact(
            d,
            span,
            "a distance doubled from a width against the way to go, the bound of the steps",
        ) == Ordering::Less
    });
    reaches
        .map(move |d| from + (target - from) * (d / span))
        .chain(std::iter::once(target))
}

/// The ends of a part from `from` that stays short of the place `ended` where a blend ends, the farthest first: moved
/// back towards `from` in steps that double, from the depth of the bisection that found the place
/// ([`BLEND_MARCH_HALVINGS`]) to half the way. An end that leaves no more than a sliver ([`is_sliver`]) is none, nor is
/// any nearer to `from`: a range that short carries no blend of its own.
fn ends_short_of(from: f64, ended: f64) -> impl Iterator<Item = f64> {
    (1..=BLEND_MARCH_HALVINGS)
        .rev()
        .map(move |depth| ended + (from - ended) / f64::from(1u32 << depth))
        .take_while(move |&end| !is_sliver(end, from))
}

/// The side of a parameter, as the comparison of parameters answers it, that a walk beyond a change goes to: towards
/// growing u if `upper`. A place within the parameter resolution of another lies at it, not beyond it.
fn towards(upper: bool) -> Comparison {
    if upper { Comparison::Greater } else { Comparison::Less }
}

/// The changes that change the supports of `piece` at the cross section of `first`, `first` the first of them, in the
/// order of the walk away from the part the piece keeps, `ahead` its direction (`Greater` towards growing u): a change
/// of `changes`, the changes of support of `piece`, of the kind of `first` joins the group of the change before it if
/// the part of the piece between them is not certainly longer than the minimum size
/// ([`TracedPiece::is_within_minimum_size`]), one at the same parameter included. The group is one change: each side
/// takes the support of the last change of the group on it, no part is built between the changes ([`walk_beyond`]).
/// Only plain changes form a group ([`Change::is_plain`]): where `first` is none, or the next change is none, the group
/// ends there.
///
/// # Preconditions
/// `ahead` is [`Comparison::Less`] or [`Comparison::Greater`]; the changes lie in the range of `piece`, whose contact
/// curves are asked over the part between two of them.
///
/// # Cost
/// A length of a contact curve per side and candidate, a few candidates at most: a contact curve crosses few smooth
/// edges within the minimum size.
fn changes_at_one_cross_section(
    piece: &TracedPiece,
    changes: &[Change],
    first: Change,
    ahead: Comparison,
) -> Vec<Change> {
    let mut group = vec![first];
    if !first.is_plain() {
        return group;
    }
    let mut from = first.t;
    loop {
        // The nearest change beyond the last of the group, in the order of the walk: a change at the same parameter
        // lies at it, not behind it.
        let next = changes
            .iter()
            .filter(|c| {
                c.kind == first.kind
                    && c.is_plain()
                    && !group.contains(c)
                    && compare_parameters(c.t, from) != ahead.reverse()
            })
            .min_by(|a, b| {
                compare_exact(
                    (a.t - from).abs(),
                    (b.t - from).abs(),
                    "distances in u from the last change of the group, the nearest of which is the next; a tie is the \
                     same place",
                )
            });
        let Some(&next) = next else {
            return group;
        };
        if !piece.is_within_minimum_size(from, next.t) {
            return group;
        }
        group.push(next);
        from = next.t;
    }
}

/// The change of `asked` nearest to the change at `from` on the side `ahead` of it, of the kind `leaving`.
fn next_change(asked: &Changes, from: f64, leaving: Transition, ahead: Comparison) -> Option<Change> {
    asked
        .changes
        .iter()
        .filter(|c| c.kind == leaving && compare_parameters(c.t, from) == ahead)
        .min_by(|a, b| {
            compare_exact(
                (a.t - from).abs(),
                (b.t - from).abs(),
                "distances in u from the change, the nearest of which is the next; a tie is the same place",
            )
        })
        .copied()
}

/// The parameters of the contact point of `piece` on the side `side` at u: on its support, or (s, φ) on the edge the
/// ball rolls along.
///
/// # Cost
/// A point of a curve; on an edge a projection and the frame of the curve.
fn support_place(world: &World, piece: &TracedPiece, side: usize, u: f64, along: &Continuations) -> Vec2 {
    let contact = piece.contact(side);
    match piece.rolls_on[side] {
        None => contact.on_support.eval(u),
        Some(edge) => {
            let e = world.edge(edge);
            let (s, _) = e.curve().project(contact.curve.eval(u), e.t0(), e.t1());
            cliff_support(world, piece.supports[side], edge, along)
                .expect("a rolled piece has a supported cliff curve")
                .place(s, piece.blended.centre_at(u))
        }
    }
}

/// The support by the edge `edge` of the face `face`: the curve of the edge with its curve on the surface of the
/// face, the contact point sought within the domain of the curve ([`CurveSupport::reach`]). A curve that ends where
/// its data end (the branch of an intersection) goes on along its continuation ([`CurveSupport::continued`]).
///
/// Empty for a surface curve: a ball does not roll along a surface curve.
///
/// # Preconditions
/// `edge` bounds `face`.
///
/// # Cost
/// The tangents of the edge at its ends and its domain.
fn cliff_support(world: &World, face: FaceId, edge: EdgeId, along: &Continuations) -> Option<CurveSupport> {
    let (face, e) = (world.face(face), world.edge(edge));
    // A ball does not roll along a surface curve.
    if matches!(e.curve(), Curve::Surface(_)) {
        return None;
    }
    let k = e
        .lanes()
        .position(|l| l.face().id() == face.id())
        .expect("an edge a ball rolls along bounds its support, the precondition");
    let lane = e.lanes().nth(k).expect("the lane found above");
    let (curve, surface, pcurve) = (e.curve().clone(), face.surface().clone(), lane.pcurve().clone());
    // Beyond the ends of the data of an intersection the ball rolls on along their continuation, as far as a search
    // for its contact point reaches ([`CurveSupport::continued`]).
    Some(match along.of(e) {
        Some(continuation) => CurveSupport::continued(curve, surface, pcurve, e.t0()..e.t1(), continuation, k),
        None => CurveSupport::new(curve, surface, pcurve, e.t0()..e.t1()),
    })
}

/// How the table of overflows resolves a blend of the convexity `convex` that overflows the edge `crossed`.
#[derive(Clone, Copy, PartialEq, Eq)]
enum Overflowed {
    /// The ball rolls along the edge.
    Cliff,
    /// The ball rolls along the edge where such a piece can be built; a notch otherwise.
    Kept,
    /// The blend runs on along the continuation of its support.
    Notch,
    /// No resolution is allowed.
    Refused,
}

/// Where a contact curve overflows an edge of its support, the second key of the table of overflows.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum OverflowPlace {
    /// At the end of the chain: the edge meets a vertex where the chain ends, or the crossing lies in the extension
    /// beyond the end of the edge.
    ChainEnd,
    /// In the middle of the chain, where the contact curve crosses the edge: it stood on its support before.
    Crossing,
    /// In the middle of the chain, on a support narrower than the reach of the ball along the whole piece: the contact
    /// curve lies beyond the edge from the start and never stood on the support. A kept edge here holds only where the
    /// other side stands on its support ([`cliff_from_start`]).
    Beyond,
}

impl OverflowPlace {
    /// The place of an overflow in the middle of a chain unless `at_chain_end`: a crossing of the contact curve, or a
    /// support it never stood on (`beyond`).
    fn of(at_chain_end: bool, beyond: bool) -> OverflowPlace {
        match (at_chain_end, beyond) {
            (true, _) => OverflowPlace::ChainEnd,
            (false, false) => OverflowPlace::Crossing,
            (false, true) => OverflowPlace::Beyond,
        }
    }
}

/// Whether the entry of the table has the ball roll along the edge.
fn rolls_along(entry: Overflowed) -> bool {
    matches!(entry, Overflowed::Cliff | Overflowed::Kept)
}

/// Whether the options keep every overflowed edge and allow no notch where that cannot be built, so that the blend
/// fails instead of notching over an edge that was asked to stay.
fn keeps_or_fails(options: &BlendOptions) -> bool {
    options.overflow.keep && !options.overflow.notch
}

/// The entry of the table of overflows for an overflow of `crossed` at `place`: at the end of a chain a notch, a cliff
/// edge only if `crossed` is named one; in the middle of a chain, over an edge of the opposite convexity a cliff edge
/// if the options allow it; over an edge of the same convexity a notch where the contact curve crosses it, and a cliff
/// edge where it lies beyond it from the start ([`OverflowPlace::Beyond`]) and the blend can be built with it, if the
/// options allow a cliff edge; else a notch if they allow it, else a cliff edge if the edge is named one.
///
/// A notch runs the blend on along the continuation of a support it stood on; where the contact curve never stood on
/// its support there is nothing to continue, and the ball rolls along the edge that bounds it, whatever its convexity.
/// Where a blend failed with such a kept edge, it runs again with the notch there ([`BlendOptions::notch_beyond`]).
/// The option `keep` asks for a cliff edge over an edge of the same convexity or a smooth edge at a crossing too, as
/// far as one can be built. A smooth boundary of an earlier blend still constrains an explicitly kept contact; its G1
/// status must not select a different overflow policy. Where none can, the blend notches if the options allow a notch
/// and fails otherwise ([`keeps_or_fails`]).
///
/// # Cost
/// The convexity of the edge at its middle.
fn overflowed(options: &BlendOptions, chain: &Chain, crossed: EdgeRef<'_>, place: OverflowPlace) -> Overflowed {
    let convex = chain.convex;
    let named = options.cliff_edges.contains(&crossed.id());
    // Nothing rolls along an edge but the arc of a ball, whatever the options or the name of the edge ask.
    if options.no_roll_edges.contains(&crossed.id()) || !chain.section.is_ball_arc() {
        return if options.overflow.notch {
            Overflowed::Notch
        } else {
            Overflowed::Refused
        };
    }
    if place == OverflowPlace::ChainEnd {
        return if named { Overflowed::Cliff } else { Overflowed::Notch };
    }
    if of_opposite_convexity(convex, crossed) && options.overflow.cliff {
        Overflowed::Cliff
    } else if (options.overflow.keep || (place == OverflowPlace::Beyond && !options.notch_beyond))
        && options.overflow.cliff
    {
        Overflowed::Kept
    } else if options.overflow.notch {
        Overflowed::Notch
    } else if named {
        Overflowed::Cliff
    } else {
        Overflowed::Refused
    }
}

/// Whether the face beyond the smooth edge `edge` of `support` is an older round of the opposite convexity to a blend
/// of the convexity `convex`: the ball of the blend rolls onto it where its contact curve crosses that edge, also where
/// the options ask to keep edges. An edge to such a round is noted in `along`
/// ([`Continuations::met_opposite_round`]), with the option set or not. A ball can always roll onto a round of the
/// opposite convexity, which curves away from it, and the smooth edge is no rim of the shape that could be kept; onto
/// an older round of its own convexity it cannot if it is the larger one.
///
/// # Cost
/// O(lanes) of the face beyond.
fn rolls_onto_opposite_round(
    world: &World,
    options: &BlendOptions,
    convex: bool,
    edge: EdgeRef<'_>,
    support: FaceId,
    along: &Continuations,
) -> bool {
    let opposite = edge
        .faces()
        .filter(|f| f.id() != support)
        .any(|f| super::reblend::round_is_convex(world, f.id()) == Some(!convex));
    if opposite {
        along.met_opposite_round.set(true);
    }
    !options.overflow.keep_before_rounds && opposite
}

/// Whether the edge `crossed` has the opposite convexity to a blend of the convexity `convex`, by its convexity at its
/// middle: a convex blend at a concave edge (the foot of a wall), a concave blend at a convex one (the rim of a block).
/// Behind such an edge the face grows up to a notch; behind one of the same convexity it shrinks.
///
/// # Cost
/// The convexity of the edge at its middle.
fn of_opposite_convexity(convex: bool, crossed: EdgeRef<'_>) -> bool {
    growing_band(crossed) == Some(convex)
}

/// The convexity of the band that exposes a wall beyond this Edge. A smooth
/// joint exposes no sector. The Edge has both incident Lanes.
pub(super) fn growing_band(crossed: EdgeRef<'_>) -> Option<bool> {
    match crossed.convexity((crossed.t0() + crossed.t1()) / 2.0) {
        Convexity::Convex(_) => Some(false),
        Convexity::Concave(_) => Some(true),
        Convexity::Smooth => None,
    }
}

/// Where an edge of a support lies from the place on where a contact curve crosses it, as the cross sections beyond
/// that place see it ([`place_of_rim`]).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum RimPlace {
    /// Between the blended edge and the contact point: the strip reaches over the edge, and the table of overflows
    /// decides what becomes of it ([`overflowed`]).
    InStrip,
    /// In the plane of the cross section at the crossing: the next cross section never meets the edge, so no ball of
    /// the blend rolls along it, and the contact curve runs on beyond it: a notch, whatever the convexity of the edge.
    Square,
    /// Behind the contact point: the support goes on there, and the contact curve runs over an opening in it, a hole or
    /// the foot of something that stands on the support. The strip does not reach this rim of the opening, which stays
    /// where it is whatever the blend does. A ball that rolled along it would leave its place for an edge it does not
    /// touch: a notch, whatever the convexity of the edge.
    BehindStrip,
}

/// The directions of the edge `crossed` at its parameter `at` and of the edge of `piece` at u = `t`, each along its own
/// curve, and the length over which the angle between them counts: the width of the strip, and no farther than
/// `crossed` keeps its direction, its radius of curvature. None where one of the two has no direction there.
///
/// # Preconditions
/// t lies in the domain of the edge of `piece` as its blend reads it ([`Blended::edge_derivative`]).
///
/// # Cost
/// Two derivatives of the crossed edge and one of the blended one.
fn crossed_against_chain(
    world: &World,
    piece: &TracedPiece,
    crossed: EdgeRef<'_>,
    (at, t): (f64, f64),
) -> Option<(Vec3, Vec3, f64)> {
    let derivatives = crossed.curve().derivatives(at, 2);
    // The blended edge where the blend reads it: t comes from the contact curve and may lie beyond the end of the data
    // of the curve of the edge, on its continuation.
    let chain = piece.blended.edge_derivative(world.edge(piece.edge).curve(), t);
    let radius = derivatives
        .curvature()
        .map_or(f64::INFINITY, |bend| 1.0 / bend.length());
    let size = smaller_exact(
        piece.width,
        radius,
        "two lengths over which the direction of an edge counts, the shorter of which bounds it",
    );
    Some((derivatives.at(1).normalized()?, chain.normalized()?, size))
}

/// Whether the edge `crossed` lies in the plane of the cross section of `piece` at u = `t` from its parameter `at` on
/// ([`RimPlace::Square`]). It is asked of the edge alone, whatever faces it bounds.
///
/// # Preconditions
/// Those of [`crossed_against_chain`].
///
/// # Cost
/// That of [`crossed_against_chain`].
fn is_square_to_chain(world: &World, piece: &TracedPiece, crossed: EdgeRef<'_>, place: (f64, f64)) -> bool {
    crossed_against_chain(world, piece, crossed, place)
        .is_some_and(|(along, chain, size)| along.is_perpendicular_within(chain, size, LINEAR_RESOLUTION))
}

/// Where the edge of `rim`, a lane of the support of `piece` on `side`, lies from its parameter `at` on, where the
/// contact curve crosses it at u = `t`.
///
/// The face lies left of its lanes. So the lanes on both sides of a strip run against each other, that of the blended
/// edge and that of an edge between it and the contact point, and an edge behind the contact point runs along with the
/// blended edge. A contact curve that passes the centre of a round rim within the linear resolution crosses it square,
/// because the ball would run around half the rim within the resolution.
///
/// # Preconditions
/// Those of [`crossed_against_chain`].
///
/// # Cost
/// That of [`crossed_against_chain`].
fn place_of_rim(world: &World, piece: &TracedPiece, side: usize, rim: LaneRef<'_>, place: (f64, f64)) -> RimPlace {
    let Some((along, chain, size)) = crossed_against_chain(world, piece, rim.edge(), place) else {
        return RimPlace::InStrip;
    };
    let of_lane = |direction: Direction, along: Vec3| match direction {
        Direction::Along => along,
        Direction::Against => -along,
    };
    let blended = support_lanes(world.edge(piece.edge), piece.convex)[side].direction();
    match of_lane(rim.direction(), along).side_within(of_lane(blended, chain), size, LINEAR_RESOLUTION) {
        Comparison::Less => RimPlace::InStrip,
        Comparison::Within => RimPlace::Square,
        Comparison::Greater => RimPlace::BehindStrip,
    }
}

/// Whether `crossed` bounds a hole of a support of `piece`: it lies in another loop of that support than the outer one,
/// and is convex. A concave edge in such a loop is the foot of something standing on the support: nothing opens there,
/// and the ball rolls along it as along any edge (library part 00735373, whose reference holds that round). Unless the
/// options keep the edge or fail, a contact curve that crosses such a rim comes back to its support beyond the hole,
/// and the blend runs straight over the hole, which opens on it: no ball rolls around the rim, whatever its convexity.
///
/// # Cost
/// The outer loop of each support that holds the edge.
fn bounds_a_hole_of_a_support(piece: &TracedPiece, crossed: EdgeRef<'_>) -> bool {
    of_opposite_convexity(false, crossed)
        && crossed.lanes().any(|l| {
            piece.supports.contains(&l.face().id())
                && l.face()
                    .outer_loop()
                    .is_some_and(|outer| l.face().loops().position(|lp| lp.id() == l.r#loop().id()) != Some(outer))
        })
}

/// Whether u lies on the blended edge of `piece`, beyond the parameter resolution from both its ends: not at or beyond
/// an end of the edge, where the extension reaches beyond the chain.
///
/// # Cost
/// O(1).
fn on_the_blended_edge(world: &World, piece: &TracedPiece, u: f64) -> bool {
    let (t0, t1) = piece.edge_range(world);
    matches!(
        (compare_parameters(u, t0), compare_parameters(u, t1)),
        (Comparison::Greater, Comparison::Less)
    )
}

/// Whether the ball of `piece` rolls along the edge of `rim`, a lane of its support on `side`, from the parameter `at`
/// of the edge on, which the rim of its band reaches at u = `t`: the table of overflows resolves it by a cliff edge
/// ([`overflowed`]) in the middle of the chain, the strip reaches over it there ([`place_of_rim`]), and it is no smooth
/// edge the ball goes over ([`goes_over_smooth_edge`]), meets the chain at no vertex where the chain ends, is rounded
/// by no chain itself, and bounds no hole of a support where the options allow a notch. The one answer for a contact
/// curve that crosses the edge ([`cliff_at`]) and for a ball that rolls along a cliff edge up to a vertex of it, where
/// the support goes on along this edge ([`cliff_passage`]).
///
/// # Cost
/// The flag and the convexity of the edge, the end vertices of the chain and the edges of all chains, and the
/// derivatives of [`place_of_rim`].
fn is_cliff_edge(
    world: &World,
    (options, chains): (&BlendOptions, &[Chain]),
    piece: &TracedPiece,
    (side, rim, (at, t)): (usize, LaneRef<'_>, (f64, f64)),
    along: &Continuations,
) -> bool {
    let edge = rim.edge();
    let at_chain_end = {
        let ends = chains[piece.chain].end_vertices(world);
        edge.vertices().any(|v| ends.contains(&v.id()))
    };
    let rounded = chains.iter().any(|c| c.edges.contains(&edge.id()));
    !(goes_over_smooth_edge(
        world,
        options,
        piece.convex,
        (edge, smooth_for_ball(edge, at, piece.radius)),
        piece.supports[side],
        along,
    ) || at_chain_end
        || rounded
        || !rolls_along(overflowed(options, &chains[piece.chain], edge, OverflowPlace::Crossing))
        || (bounds_a_hole_of_a_support(piece, edge) && !keeps_or_fails(options))
        || place_of_rim(world, piece, side, rim, (at, t)) != RimPlace::InStrip)
}

/// The change of `piece` where the ball that rolls along the cliff edge `edge` on `side` passes a vertex of it inside
/// the range of the piece and on the blended edge: there the rim of the band, which runs along the edge, reaches the
/// next edge of the support at that vertex, and where that edge is a cliff edge too ([`is_cliff_edge`]) the ball rolls
/// on along it, from the cross section whose contact point on that side is the vertex. Empty where the contact curve
/// passes no vertex of the edge so, or the next edge is no cliff edge: the contact curve beyond the vertex is then
/// free ([`Builder::cliff_segments`]).
///
/// # Cost
/// Per vertex of the edge a projection onto the contact curve, and the lanes of the support.
fn cliff_passage(
    world: &World,
    rules: (&BlendOptions, &[Chain]),
    piece: &TracedPiece,
    (side, edge): (usize, EdgeId),
    along: &Continuations,
) -> Option<Change> {
    let e = world.edge(edge);
    let support = piece.supports[side];
    let contact = piece.contact(side);
    let (a, b) = piece.range;
    let ends = [(e.start(), e.t0(), -1.0), (e.end(), e.t1(), 1.0)];
    ends.into_iter().find_map(|(v, at, outward)| {
        let v = v?;
        let (u, d) = contact.curve.project(v.point(), a, b);
        if classify(d, contact.tolerance() + v.tolerance()) == Comparison::Greater
            || !inside(a, b, u)
            || !on_the_blended_edge(world, piece, u)
        {
            return None;
        }
        let rim = world
            .face(support)
            .lanes()
            .find(|l| l.edge().id() != edge && l.edge().vertices().any(|w| w.id() == v.id()))?;
        let next = rim.partner()?.edge();
        let on_next = next.leaving(v.id()).0;
        if !is_cliff_edge(world, rules, piece, (side, rim, (on_next, u)), along) {
            return None;
        }
        // The part beyond the vertex lies on the side of the range where the contact point has passed it, out of the
        // edge along its tangent there.
        let out = e.curve().derivative(at).normalized()? * outward;
        let kind = match classify((contact.curve.eval(b) - v.point()).dot(out), contact.tolerance()) {
            Comparison::Greater => Transition::Leaving,
            Comparison::Less => Transition::Entering,
            Comparison::Within => return None,
        };
        let curve = cliff_support(world, support, next.id(), along)?;
        Some(Change {
            side,
            t: u,
            kind,
            beyond: support,
            uv_beyond: curve.place(on_next, piece.blended.centre_at(u)),
            rolls_on: Some(next.id()),
            comes_back: None,
        })
    })
}

/// The change of support of `piece` where the contact curve on `side` crosses an edge that the table of overflows
/// resolves by a cliff edge ([`overflowed`]): beyond it the ball rolls along that edge. Empty for any other crossing:
/// at or beyond an end of the blended edge, through a vertex, along an edge, or over an edge rounded itself. At the
/// end of a chain a cliff edge is built only where the edge is named one.
///
/// # Cost
/// A projection and the frame of the edge.
fn cliff_at(
    world: &World,
    (options, chains): (&BlendOptions, &[Chain]),
    piece: &TracedPiece,
    side: usize,
    crossing: &Crossing,
    (t, lane_t): (f64, f64),
    along: &Continuations,
) -> Option<Change> {
    let support = piece.supports[side];
    let [span] = &crossing.lanes[..] else {
        return None;
    };
    // A cliff continues the contact over a boundary with two incident Faces.
    // The single Lane of a sheet rim ends the contact on this support.
    let rim = world.face(support).lane_at(span.lane);
    let edge = rim.partner()?.edge();
    if !crossing.in_a_point()
        || !on_the_blended_edge(world, piece, t)
        || !is_cliff_edge(world, (options, chains), piece, (side, rim, (lane_t, t)), along)
    {
        return None;
    }
    // At an end of the range the piece comes from the edge: a ball back from a cliff edge stands on the support there,
    // and a cliff no longer than the minimum size is none.
    let contact = piece.contact(side);
    let point = contact.curve.eval(t);
    let at_end = |u: f64| point.coincides(contact.curve.eval(u), MIN_FEATURE_FACTOR * LINEAR_RESOLUTION);
    if at_end(piece.range.0) || at_end(piece.range.1) {
        return None;
    }
    let curve = cliff_support(world, support, edge.id(), along)?;
    Some(Change {
        side,
        t,
        kind: crossing.kind,
        beyond: support,
        uv_beyond: curve.place(lane_t, piece.blended.centre_at(t)),
        rolls_on: Some(edge.id()),
        comes_back: None,
    })
}

/// Where the ball of `piece` at u stands in the wedge of `edge` on `side`: the parameter of the contact point on the
/// edge and the angles, each on the side of the centre, by which the direction from the contact point to the centre has
/// left the normal of the support and lies short of the normal of the face `beyond`. Both are positive in the wedge.
/// The signed turn about the intersection of the tangent planes is measured from the support towards the other
/// Face. At a return to the support it passes through zero. Both the centre and the arm come from one section.
/// No measurement is available without a section or a resolvable wedge at the scale of that arm.
///
/// # Cost
/// One section, one projection and the normals of both Faces.
fn wedge_place(
    world: &World,
    piece: &TracedPiece,
    side: usize,
    edge: EdgeId,
    beyond: FaceId,
    u: f64,
) -> Option<[f64; 3]> {
    let e = world.edge(edge);
    let (centre, contacts) = piece.blended.ball_and_contacts(u).ok()?;
    let point = contacts[side];
    let (s, _) = e.curve().project(point, e.t0(), e.t1());
    let normal = |f: FaceId| {
        let (face, lane) = (world.face(f), e.lane_in(f)?);
        let uv = lane.pcurve().eval(s);
        Some(face.surface().normal(uv.x, uv.y) * centre_side(face.facing(), piece.convex).sign())
    };
    let (on_support, on_beyond) = (normal(piece.supports[side])?, normal(beyond)?);
    let arm = centre - point;
    if on_support.is_parallel_within(on_beyond, arm.length(), LINEAR_RESOLUTION) {
        return None;
    }
    let axis = on_support.cross(on_beyond).normalized()?;
    let turned = on_support.angle_about(arm, axis);
    Some([s, turned, on_support.angle(on_beyond) - turned])
}

/// Whether the contact curve of `piece` on `side` passes into or out of its support somewhere inside the range of the
/// piece (a crossing [`Transition::Entering`] or [`Transition::Leaving`] beyond the parameter resolution from both ends):
/// where it stands on the support for a while. A touch of the boundary stays on one side and does not count.
///
/// # Preconditions
/// The piece has a contact curve on `side`.
///
/// # Errors
/// [`BlendError::IntersectionFailed`] where the crossings fail.
///
/// # Cost
/// The crossings of the contact curve with the loops of its support.
fn crosses_its_support(world: &World, piece: &TracedPiece, side: usize) -> Result<bool, BlendError> {
    let contact = piece.contact(side);
    let support = piece.supports[side];
    let (a, b) = piece.range;
    let crossings = world
        .face(support)
        .crossings(&contact.curve, &contact.on_support, a, b, contact.tolerance())
        .map_err(|why| {
            BlendError::IntersectionFailed(BlendCell::Blend(piece.edge), super::SewPartner::Face(support), why)
        })?;
    Ok(crossings
        .iter()
        .any(|c| matches!(c.kind, Transition::Entering | Transition::Leaving) && inside(a, b, c.t0)))
}

/// Whether the ball of a blend of the convexity `convex` whose contact curve reaches the edge `edge` of `support` goes
/// over it onto the face beyond: over a smooth edge, unless the options keep edges ([`super::OverflowPolicy::keep`]);
/// then only onto an older round of the opposite convexity ([`rolls_onto_opposite_round`]), and the ball rolls along
/// every other smooth edge as along a cliff edge. The one answer for a contact curve that crosses the edge, whose
/// support changes there ([`cliff_at`] leaves the crossing to [`support_beyond`]), and for a ball that stands beyond the
/// edge from the start ([`cliff_from_start`]). At a crossing, smoothness is local to the ball at the measured
/// parameter. Without a crossing the Edge must be smooth along its length.
///
/// # Cost
/// The flag of the edge, and where edges are kept those of [`rolls_onto_opposite_round`].
fn goes_over_smooth_edge(
    world: &World,
    options: &BlendOptions,
    convex: bool,
    (edge, smooth): (EdgeRef<'_>, bool),
    support: FaceId,
    along: &Continuations,
) -> bool {
    smooth && (!options.overflow.keep || rolls_onto_opposite_round(world, options, convex, edge, support, along))
}

/// Whether the section of `edge` at u stands on the face `beyond` a smooth edge of the face `from` where its contact
/// lies there, `contact` its contact point on the continuation of `from` with the tolerance of that point. The ball of a
/// section stands on any face ([`BlendSection::has_contacts_of_a_ball`]). The chord of a chamfer with two sizes belongs
/// to the two sides of its chain: it goes on from a support of the chain to the next one on the same side
/// ([`Chain::on_one_side`]), on which the blend of the edge beyond the joint stands with the same section. Any other
/// face trims the chord where the chord passes through it ([`passes_through`]); where the chord ends before it reaches
/// that face, nothing trims it, and it stands there with its sizes. One that is built again
/// ([`BlendOptions::rebuilds`]) keeps its sizes on whatever face its contact has moved to.
///
/// # Cost
/// O(1) for the contacts of a ball and for a blend built again; otherwise O(edges) of the chain and a projection onto
/// the surface beyond.
fn stands_beyond(
    world: &World,
    (options, chain): (&BlendOptions, &Chain),
    (edge, u): (EdgeId, f64),
    (from, beyond): (FaceId, FaceId),
    contact: (Vec3, f64),
) -> bool {
    options.rebuilds
        || chain.sections[&edge].has_contacts_of_a_ball()
        || chain.on_one_side(world, [from, beyond])
        || !passes_through(world, chain.convex, beyond, contact, world.edge(edge).curve().eval(u))
}

/// Whether the chord of a blend of the convexity `convex` passes through the face `beyond` before it ends at `point`, its
/// contact point on the continuation of the face it comes from, known to `tol`: `point` lies behind the surface of
/// `beyond` as seen from the centre. The chord of a convex edge runs in the material: it ends in the air behind a face
/// that falls away beyond the rim (an older outer round), and still in the material under one that rises there (an inner
/// round). For the chord of a concave edge, which runs in the air, it is the other way round. A point on the surface, as
/// on a face that continues the one before it, is not behind it. `origin` is the point of the edge whose section it is.
///
/// # Cost
/// A projection onto the surface of the face, grown by the distance of the point from the edge: the rim between the
/// two faces lies no farther from it.
fn passes_through(world: &World, convex: bool, beyond: FaceId, (point, tol): (Vec3, f64), origin: Vec3) -> bool {
    let face = world.face(beyond);
    let surface = face.surface();
    let (uv, _) = surface.project(point, surface.grown_range(face.uv_box(), point.dist(origin)));
    let towards_the_centre = surface.normal(uv.x, uv.y) * centre_side(face.facing(), convex).sign();
    match classify((point - surface.eval(uv.x, uv.y)).dot(towards_the_centre), tol) {
        Comparison::Less => true,
        Comparison::Within | Comparison::Greater => false,
    }
}

/// The change of support of `piece` where the ball that rolls along `edge` on `side` leaves it, seen from its end
/// `from` towards its end `to`, the stations of [`CLIFF_STATIONS`] between: where it comes back onto the support, or,
/// if `onto_beyond`, to the face beyond the edge. Empty where it stays on the edge: in the wedge, or past the face
/// beyond where the ball may not leave the edge for it ([`cliff_end`]). `kind` is that of the change.
///
/// # Cost
/// Up to [`CLIFF_STATIONS`] calls of [`wedge_place`] and a bisection of them.
fn cliff_exit(
    world: &World,
    piece: &TracedPiece,
    (side, edge, beyond): (usize, EdgeId, FaceId),
    (from, to): (f64, f64),
    (kind, onto_beyond): (Transition, bool),
) -> Option<Change> {
    let place = |u: f64| wedge_place(world, piece, side, edge, beyond, u);
    // Which way the ball left the edge at u: empty where it stays on it, within the angular resolution of both sides.
    let left_at = |u: f64| {
        let [_, turned, short] = place(u)?;
        match (
            classify(turned, ANGULAR_RESOLUTION),
            classify(short, ANGULAR_RESOLUTION),
        ) {
            (Comparison::Less, _) => Some(piece.supports[side]),
            (_, Comparison::Less) if onto_beyond => Some(beyond),
            _ => None,
        }
    };
    // The ball starts on the rim of the wedge: it can leave it only from within.
    let mut last_inside = None;
    let (mut inside, mut outside, mut face) = (from, from, None);
    for u in part_bounds(from, to, CLIFF_STATIONS) {
        match (left_at(u), last_inside) {
            (Some(f), Some(before)) => {
                (inside, outside, face) = (before, u, Some(f));
                break;
            }
            (Some(_), None) => {}
            (None, _) => last_inside = Some(u),
        }
    }
    let face = face?;
    while !same_parameter(inside, outside) {
        let middle = (inside + outside) / 2.0;
        match left_at(middle) {
            Some(_) => outside = middle,
            None => inside = middle,
        }
    }
    // At an end of the range the piece was cut where the ball leaves the wedge, or starts where it entered it.
    let contact = piece.contact(side);
    let point = contact.curve.eval(inside);
    let at_end = |u: f64| point.coincides(contact.curve.eval(u), MIN_FEATURE_FACTOR * LINEAR_RESOLUTION);
    if at_end(from) || at_end(to) {
        return None;
    }
    let [s, ..] = place(inside)?;
    Some(Change {
        side,
        t: inside,
        kind,
        beyond: face,
        uv_beyond: world.edge(edge).lane_in(face)?.pcurve().eval(s),
        rolls_on: None,
        comes_back: None,
    })
}

/// The change of support of `piece` where the ball that rolls along `edge` on `side` leaves it ([`cliff_exit`]): beyond
/// the end of the range at which it stands where it entered the wedge. The ball keeps the face beyond the edge: it
/// leaves the edge where it rolls back onto its support, and for the face beyond only to become the ball of the piece
/// it is joined to there, where the end of the piece towards which it rolls is a joint whose neighbour stands on that
/// face by `joined`. Elsewhere it rolls along the edge to the end of the piece, its blend face meeting the face beyond
/// along the edge at an angle, while the ball itself dips into the face beyond on the far side of the edge.
///
/// # Cost
/// That of [`cliff_exit`] from each end.
fn cliff_end(
    world: &World,
    piece: &TracedPiece,
    (side, edge): (usize, EdgeId),
    joined: JoinedSupports,
) -> Option<Change> {
    let beyond = world
        .edge(edge)
        .lanes()
        .find(|l| l.face().id() != piece.supports[side])?
        .face()
        .id();
    let (a, b) = piece.range;
    let at = (side, edge, beyond);
    let onto_beyond = |k: usize| joined[k].is_some_and(|faces| faces[side] == beyond);
    cliff_exit(world, piece, at, (a, b), (Transition::Leaving, onto_beyond(1)))
        .or_else(|| cliff_exit(world, piece, at, (b, a), (Transition::Entering, onto_beyond(0))))
}

/// Per end of the range of a piece, lower and upper, the faces its neighbour at a joint there stands on by phase A,
/// mapped to the sides of the piece: the faces of the edge of that neighbour ([`support_lanes`]); none at an end that
/// is no joint. A neighbour that is a part of the same edge, split from it by a change of support, stands on the faces
/// of that edge. Read from the edges, not from the supports phase B changes, so that what a piece is joined to does not
/// depend on the order in which the changes of support are made ([`cliff_end`]).
type JoinedSupports = [Option<[FaceId; 2]>; 2];

/// The faces the neighbours of a piece with the ends `piece_ends` stand on by phase A ([`JoinedSupports`]).
///
/// # Cost
/// O(1) per end.
fn joined_supports(world: &World, traced: &[TracedPiece], piece_ends: [PieceEnd; 2]) -> JoinedSupports {
    std::array::from_fn(|k| match piece_ends[k] {
        PieceEnd::Joint(j, kj) => {
            let faces = edge_faces(world, &traced[j]);
            // Both ends at their start or both at their end: the edges run against each other, and the sides swap.
            Some(if k != kj { faces } else { [faces[1], faces[0]] })
        }
        PieceEnd::Open(_)
        | PieceEnd::Mitre(..)
        | PieceEnd::Cap
        | PieceEnd::Section
        | PieceEnd::RunOut(..)
        | PieceEnd::Corner(_)
        | PieceEnd::Around => None,
    })
}

/// The faces of the edge of `piece`, left and right: its supports by phase A ([`support_lanes`]).
///
/// # Cost
/// O(lanes of the edge).
fn edge_faces(world: &World, piece: &TracedPiece) -> [FaceId; 2] {
    support_lanes(world.edge(piece.edge), piece.convex).map(|lane| lane.face().id())
}

/// Where a part of `piece` rolling along a single cliff Edge, standing on `supports` with `rolls_on`,
/// runs out at the end `end` of the edge of the piece: the contact curve on that side is the cliff edge, and where it
/// ends at the vertex v there, it meets the edge of the piece in v (the run-out rule). The band closes there in a point
/// where the other contact curve meets v too: the other support is a face of the edge of the piece, which holds v, and
/// the cliff edge touches it there, its angle with the tangent plane of that face times the radius within the tolerance
/// of v, as phase A finds supports tangent at a vertex. The vertex, and the parameters of the point where both supports
/// touch on the left and the right support ([`RunOutEnd::Tangent`]): on the face that of v, on the cliff edge that of v
/// with the angle about it towards the centre of the limit, v + σ·r·n. Empty otherwise, and where the other side rolls
/// along a cliff edge too.
///
/// # Cost
/// The tangent of the cliff edge and the normal of the face at v.
fn cliff_run_out(
    world: &World,
    piece: &TracedPiece,
    supports: [FaceId; 2],
    rolls_on: [Option<EdgeId>; 2],
    end: f64,
    along: &Continuations,
) -> Option<(VertexId, [Vec2; 2])> {
    let mut cliffs = rolls_on
        .into_iter()
        .enumerate()
        .filter_map(|(i, e)| e.map(|edge| (i, edge)));
    let (side, cliff) = cliffs.next().filter(|_| cliffs.next().is_none())?;
    let other = 1 - side;
    let e = world.edge(piece.edge);
    let v = world.vertex(e.vertex_at(end)?);
    let c = world.edge(cliff);
    let at_v = |w: Option<pm_topology::VertexRef<'_>>, t: f64| w.filter(|w| w.id() == v.id()).map(|_| t);
    let on_cliff = at_v(c.start(), c.t0()).or_else(|| at_v(c.end(), c.t1()))?;
    let face = world.face(supports[other]);
    let uv = e.lane_in(face.id())?.pcurve().eval(end);
    let normal = face.surface().normal(uv.x, uv.y) * centre_side(face.facing(), piece.convex).sign();
    let tangent = c.curve().derivative(on_cliff).normalized()?;
    if !tangent.is_perpendicular_within(normal, piece.radius, v.tolerance()) {
        return None;
    }
    let curve = cliff_support(world, supports[side], cliff, along)?;
    let mut touch = [Vec2::ZERO; 2];
    touch[other] = uv;
    touch[side] = curve.place(on_cliff, v.point() + normal * piece.radius);
    Some((v.id(), touch))
}

/// The pieces beyond a change of support ([`walk_beyond`]), in their order from the change.
///
/// Invariant: `last` holds the answer of [`changes`] for the last of `pieces` where the walk asked it, as it is.
/// Established by [`walk_beyond`].
struct Beyond {
    /// The pieces; none where no cross section stands behind the change, beyond the end of the chain.
    pieces: Vec<TracedPiece>,
    /// The changes of the last piece, where the walk asked for them to find that no further change follows.
    last: Option<Changes>,
    /// The vertex at the end of the edge where the last piece runs out, rolling along a cliff edge that touches its
    /// other support there ([`cliff_run_out`]).
    runs_out: Option<VertexId>,
}

/// Ordered hits with the support. A contact owns its terminal Point and a return within
/// tolerance to its guide at a tangent end. These hits do not split the contact again.
/// They still belong to the boundary walked across pieces.
/// The mask has one entry per hit, established by the search for changes of support.
#[derive(Default)]
struct ContactEvents {
    all: Vec<Crossing>,
    owned: Vec<bool>,
}

impl ContactEvents {
    /// Discards hits beyond a shortened contact while preserving ownership of the remaining hits.
    /// Linear in the number of hits, in place.
    fn retain_over(&mut self, (lo, hi): (f64, f64)) {
        let mut kept = 0;
        for i in 0..self.all.len() {
            let hit = &self.all[i];
            if compare_parameters(hit.t1, lo) == Comparison::Less
                || compare_parameters(hit.t0, hi) == Comparison::Greater
            {
                continue;
            }
            self.all.swap(i, kept);
            self.owned.swap(i, kept);
            kept += 1;
        }
        self.all.truncate(kept);
        self.owned.truncate(kept);
    }

    /// The unique Point crossing on an Edge of the support through `v`, in the given direction.
    /// A hit at a Vertex has several Lanes and requires the general support walk.
    fn crease_exit(&self, face: FaceRef<'_>, v: VertexId, direction: Transition) -> Option<f64> {
        let mut hits = self.interior().filter(|x| {
            x.kind == direction
                && x.in_a_point()
                && same_parameter(x.t0, x.t1)
                && x.lanes.len() == 1
                && face.lane_at(x.lanes[0].lane).edge().vertices().any(|w| w.id() == v)
        });
        let hit = hits.next()?;
        hits.next().is_none().then_some(hit.t0)
    }

    /// The crossings that can split the contact, in its original parameter order.
    fn interior(&self) -> impl Iterator<Item = &Crossing> {
        self.all
            .iter()
            .zip(&self.owned)
            .filter_map(|(hit, &owned)| (!owned).then_some(hit))
    }
}

/// The changes of support of a piece and the crossings of both its contact curves with the loops of their supports
/// over its range ([`changes`]).
struct Changes {
    /// The changes of support.
    changes: Vec<Change>,
    /// The complete set of events on either side, with the ends of the piece marked.
    crossings: [ContactEvents; 2],
}

impl Changes {
    /// The first point where the contact crosses the rim from end `k`, when the
    /// wall reaches it across smooth seams. An excursion farther along the contact
    /// is independent of the joint.
    ///
    /// # Cost
    /// One scan of the contact events and at most one walk of the support Loop.
    fn turn_on_wall(&self, world: &World, piece: &TracedPiece, k: usize, rim: EdgeId) -> Option<EdgeId> {
        let edge = world.edge(rim);
        let side = piece.supports.iter().position(|&s| edge.lane_in(s).is_some())?;
        let support = piece.supports[side];
        let mut events = self.crossings[side].interior();
        let hit = if k == 0 { events.next() } else { events.last() }?;
        let [span] = &hit.lanes[..] else {
            return None;
        };
        let goal = world.face(support).lane_at(span.lane).edge().id();
        let mut lane = edge.lane_in(support)?;
        let guide = world.edge(piece.edge);
        let vertex = if k == 0 { guide.start() } else { guide.end() }?.id();
        let forward = lane.start_vertex()?.id() == vertex;
        while lane.edge().id() != goal {
            let next = if forward { lane.next() } else { lane.previous() };
            if next.edge().id() == rim || next.edge().id() == piece.edge {
                return None;
            }
            let a = lane.partner()?.face().id();
            let b = next.partner()?.face().id();
            let joint = if forward {
                lane.end_vertex()
            } else {
                lane.start_vertex()
            }?;
            if a != b
                && !joint
                    .edges()
                    .any(|e| e.lane_in(a).is_some() && e.lane_in(b).is_some() && e.is_smooth())
            {
                return None;
            }
            lane = next;
        }
        Some(goal)
    }

    /// Whether a contact curve leaves its support towards the end `k` for a roll along an edge and does not come back:
    /// only then does a wall at that end decide anything ([`Changes::bound_at_wall`]).
    ///
    /// # Cost
    /// O(changes).
    fn rolls_off(&self, k: usize) -> bool {
        let exit = [Transition::Entering, Transition::Leaving][k];
        self.changes
            .iter()
            .any(|c| c.kind == exit && c.rolls_on.is_some() && c.comes_back.is_none())
    }

    /// Keep a terminal crossing on a continuous wall as the end of the contact. A seam in the
    /// wall can put the cap point on a different Edge from the one incident to the guide end.
    /// Both contact points must be on the actual rim. An excursion that returns to the support
    /// and an Edge explicitly selected for rolling keep their changes.
    ///
    /// Returns whether a change was dropped, a contact that ends on the wall.
    ///
    /// # Preconditions
    /// The cap walk starts at the open end `k` of this piece and the policy permits a notch.
    ///
    /// # Cost
    /// One pass over the joints and the changes, with a scan of the requested Edges per roll.
    fn bound_at_wall(
        &mut self,
        world: &World,
        piece: &TracedPiece,
        k: usize,
        cap: &CapEnd,
        requested: &[EdgeId],
    ) -> bool {
        if cap.joints.is_empty() || piece.rolls_on.iter().any(Option::is_some) || !cap.is_one_smooth_wall(world) {
            return false;
        }
        let exit = [Transition::Entering, Transition::Leaving][k];
        let before = self.changes.len();
        self.changes.retain(|c| {
            let Some(edge) = c.rolls_on else { return true };
            let point = &cap.points[c.side];
            if c.kind != exit || c.comes_back.is_some() || point.edge() != Some(edge) || requested.contains(&edge) {
                return true;
            }
            let tol = piece.contact_tolerance(c.side) + point.tol;
            !piece.contact_point(c.side, c.t).coincides(point.position, tol)
        });
        self.changes.len() < before
    }

    /// Retain the rim crossings for an end section instead of walking onto the supports
    /// beyond it. With another selected Edge across the crease a section must also be
    /// available to both bands. A staggered pair needs the intermediate supports.
    ///
    /// # Preconditions
    /// The chain ends at an open crease at `v`. The two arrays index the same pieces.
    ///
    /// # Errors
    /// The crossing errors of [`CreaseContacts::between`].
    ///
    /// # Cost
    /// One pass over both sets of contact events. For a paired end with a prospective
    /// change, a scan of the pieces and the four contact crossings on the two creases.
    fn bound_at_crease(
        &mut self,
        world: &World,
        piece: &TracedPiece,
        (k, v): (usize, VertexId),
        peer: Option<EdgeId>,
        (traced, ends): (&[TracedPiece], &[[PieceEnd; 2]]),
    ) -> Result<(), BlendError> {
        let direction = if k == 0 {
            Transition::Entering
        } else {
            Transition::Leaving
        };
        let [Some(a), Some(b)] =
            [0, 1].map(|s| self.crossings[s].crease_exit(world.face(piece.supports[s]), v, direction))
        else {
            return Ok(());
        };
        let exit = |c: &Change| c.is_plain() && c.kind == direction && same_parameter(c.t, [a, b][c.side]);
        if !self.changes.iter().any(exit) {
            return Ok(());
        }
        if let Some(edge) = peer {
            let mut candidates = traced.iter().zip(ends).filter(|(other, pair)| {
                other.edge == edge && pair.iter().any(|e| matches!(e, PieceEnd::Open(w) if *w == v))
            });
            let (Some((other, _)), None) = (candidates.next(), candidates.next()) else {
                return Ok(());
            };
            let Some(creases) = piece.creases_to(world, other, v) else {
                return Ok(());
            };
            let Some(contacts) = CreaseContacts::between(world, piece, other, creases)? else {
                return Ok(());
            };
            if contacts.section_owner().is_none() && contacts.shared().is_none() {
                return Ok(());
            }
        }
        self.changes.retain(|c| !exit(c));
        Ok(())
    }
}

/// Where the contact of a piece passes over an edge of its support ([`support_beyond`]) or onto a cliff edge.
#[derive(Clone, Copy, PartialEq)]
struct Change {
    /// The side of the contact curve.
    side: usize,
    /// The parameter of the crossing.
    t: f64,
    /// Whether the contact curve enters the support there or leaves it.
    kind: Transition,
    /// The face beyond the edge.
    beyond: FaceId,
    /// The parameters of the crossing on that face: on an edge the ball rolls along, (s, φ) on it.
    uv_beyond: Vec2,
    /// The cliff edge the ball rolls along beyond the crossing; `beyond` is then the support before it, whose edge it
    /// is.
    rolls_on: Option<EdgeId>,
    /// Where the ball that rolls along that edge stands on the support again ([`returns_over`]), as the next crossing
    /// of the same edge by the same contact curve has it: the parameter, and the parameters of the place on the
    /// support.
    comes_back: Option<(f64, Vec2)>,
}

impl Change {
    /// Whether the change is a plain crossing of an edge: the ball neither rolls on a cliff edge beyond it nor
    /// returns over one. Only plain changes form a group ([`changes_at_one_cross_section`]).
    fn is_plain(&self) -> bool {
        self.rolls_on.is_none() && self.comes_back.is_none()
    }
}

/// The changes of support of a piece along its edge ([`change_supports`]): the crossings of its contact curves with the
/// loops of their supports inside the range of the piece at which the contact passes over a single edge in its
/// interior, across it ([`change_place`]), or over the edges at a vertex ([`support_beyond`]), unless the face beyond
/// caps the blend ([`caps_beyond_end`]). A hit belonging to an end of the range ([`is_own_end`]) is already a corner
/// and cannot change support inside the piece. A ring has only its seam.
///
/// A crossing lies on its edge from an end of the range where the contact curve lies on the edge it crosses
/// ([`on_edge_within`]) from that end up to the crossing: for a crossing in a point at the end and halfway to the
/// crossing, for a place along the boundary where it reaches the end. A piece rolled on from a change of support
/// begins on the smooth edge, and its contact curve, a fit, crosses the edge there again a little off in the
/// parameter, by more than the parameter resolution that [`crosses_within`] allows: where it passes back towards that
/// end, onto the support it lies on beyond the crossing, the crossing is the end's own, a corner of its own. Where it
/// passes off the edge to the far side, the support changes there, at the end of the place away from the end.
///
/// # Errors
/// [`BlendError::IntersectionFailed`] where the crossings fail.
///
/// # Cost
/// The crossings of both contact curves with the loops of their supports.
fn changes(
    world: &World,
    rules: (&BlendOptions, &[Chain]),
    (piece, joined): (&TracedPiece, JoinedSupports),
    around: bool,
    along: &Continuations,
) -> Result<Changes, BlendError> {
    let mut out = Vec::new();
    let mut all = [ContactEvents::default(), ContactEvents::default()];
    for (side, slot) in all.iter_mut().enumerate() {
        // At a pole the ball touches its support in one point, which crosses nothing.
        let Some(contact) = &piece.contacts[side] else {
            continue;
        };
        // A ball on a cliff edge leaves it where it rolls back onto its support or comes to a face beyond that it may
        // stand on; its contact curve is that edge, which crosses nothing of the loop it belongs to. A ball that returns over the edge ends with its piece
        // ([`pair_returns`]); its angle says nothing near the ends, where it turns less than the angular resolution.
        if let Some(edge) = piece.rolls_on[side] {
            if !(keeps_or_fails(rules.0) && returns_over(piece, world.edge(edge))) {
                out.extend(cliff_end(world, piece, (side, edge), joined));
            }
            out.extend(cliff_passage(world, rules, piece, (side, edge), along));
            continue;
        }
        let support = piece.supports[side];
        let face = world.face(support);
        let tol = contact.tolerance();
        let crossings = face
            .crossings(&contact.curve, &contact.on_support, piece.range.0, piece.range.1, tol)
            .map_err(|why| {
                BlendError::IntersectionFailed(BlendCell::Blend(piece.edge), super::SewPartner::Face(support), why)
            })?;
        let on_crossed = |c: &Crossing, p: Vec3| {
            c.lanes
                .iter()
                .any(|span| on_edge_within(face.lane_at(span.lane).edge(), p, (tol, piece.radius)).is_some())
        };
        let (a, b) = piece.range;
        // The end of the range (0 at a, 1 at b) from which the contact curve lies on the edge of a crossing up to it.
        let from_an_end = |c: &Crossing| {
            if c.in_a_point() {
                return [a, b].into_iter().position(|end| {
                    let halfway = contact.curve.eval((end + c.t0) / 2.0);
                    on_crossed(c, contact.curve.eval(end)) && on_crossed(c, halfway)
                });
            }
            // At an end within the parameter resolution, or beyond it.
            let (at_a, at_b) = (
                match compare_parameters(c.t0, a) {
                    Comparison::Less | Comparison::Within => true,
                    Comparison::Greater => false,
                },
                match compare_parameters(c.t1, b) {
                    Comparison::Within | Comparison::Greater => true,
                    Comparison::Less => false,
                },
            );
            match (at_a, at_b) {
                (true, false) => Some(0),
                (false, true) => Some(1),
                (true, true) | (false, false) => None,
            }
        };
        // After entering at a tangent end, the contact may still touch the guide within
        // tolerance. A return to the inside across the same Lane leaves the strip intact.
        // Look only at the neighbour of the terminal hit, in either direction of travel.
        let tangent_touch = |i: usize, hit: &Crossing| {
            if hit.kind != Transition::Touching
                || hit.in_a_point()
                || !hit
                    .lanes
                    .iter()
                    .all(|span| face.lane_at(span.lane).edge().id() == piece.edge)
            {
                return false;
            }
            let Some(run_outs) = rules.1[piece.chain].run_outs.get(&piece.edge) else {
                return false;
            };
            let edge = world.edge(piece.edge);
            let adjacent = [(0, i), (1, crossings.len() - 1 - i)].into_iter().any(|(k, distance)| {
                if distance != 1 || run_outs[k] != Some(RunOut::Tangent) {
                    return false;
                }
                let (end, station, terminal) = if k == 0 {
                    (a, edge.t0(), &crossings[0])
                } else {
                    (b, edge.t1(), &crossings[crossings.len() - 1])
                };
                if !same_parameter(end, station)
                    || from_an_end(terminal) != Some(k)
                    || terminal.kind != [Transition::Entering, Transition::Leaving][k]
                {
                    return false;
                }
                // The strip must still close in a single Point at the far end of the hit.
                let far = [hit.t1, hit.t0][k];
                if !inside(edge.t0(), edge.t1(), far) {
                    return false;
                }
                let p = edge.curve().eval(far);
                let width = p.dist(piece.contact_point(0, far)) + p.dist(piece.contact_point(1, far));
                super::definition::is_point(edge, width)
            });
            adjacent && face.classify(contact.on_support.eval((hit.t0 + hit.t1) / 2.0)) == Containment::Inside
        };
        let mut owned = Vec::with_capacity(crossings.len());
        for (i, crossing) in crossings.iter().enumerate() {
            let from_end = from_an_end(crossing);
            let at_end = !around && (is_own_end(crossing, from_end, piece.range) || tangent_touch(i, crossing));
            owned.push(at_end);
            if at_end {
                continue;
            }
            let Some((t, lane_t)) = change_place(crossing, from_end, piece.range) else {
                continue;
            };
            if let Some(change) = cliff_at(world, rules, piece, side, crossing, (t, lane_t), along) {
                out.push(change);
                continue;
            }
            let Some((beyond, uv_beyond)) = support_beyond(world, &rules.1[piece.chain], piece, side, crossing, lane_t)
            else {
                continue;
            };
            if caps_beyond_end(world, piece, side, crossing, (t, lane_t), (beyond, uv_beyond))? {
                // The face beyond caps the blend: the contact curve leaves its support there, which the segments
                // resolve as a cap.
                continue;
            }
            out.push(Change {
                side,
                t,
                kind: crossing.kind,
                beyond,
                uv_beyond,
                rolls_on: None,
                comes_back: None,
            });
        }
        if keeps_or_fails(rules.0) {
            pair_returns(world, piece, side, contact, &mut out);
        }
        *slot = ContactEvents { all: crossings, owned };
    }
    Ok(Changes {
        changes: out,
        crossings: all,
    })
}

/// Whether a ball that rolls along `edge`, a sharp edge of a support of `piece`, stands on that support again where its
/// contact curve comes back over the same edge, and nowhere else: over an edge of the same convexity, whose wedge the
/// centre of the ball never enters ([`cliff_exit`]), and over the rim of a hole. The centre runs over the hole or the
/// bay there, and the ball touches the near side of the rim up to where the centre passes the rim again.
///
/// # Cost
/// The convexity of the edge at its middle and the outer loop of each support that holds it.
fn returns_over(piece: &TracedPiece, edge: EdgeRef<'_>) -> bool {
    !edge.is_smooth() && (!of_opposite_convexity(piece.convex, edge) || bounds_a_hole_of_a_support(piece, edge))
}

/// Tells the changes of `out` on `side` onto an edge the ball returns over ([`returns_over`]) where it comes back: at
/// the nearest change of the other kind over the same edge, on the side of the change the ball rolls away to. Told
/// from the crossing itself, not from the angle of the ball on the edge.
///
/// # Cost
/// Quadratic in the changes on the side, of which a contact curve has few; a point of the curve per pair.
fn pair_returns(world: &World, piece: &TracedPiece, side: usize, contact: &ContactCurve, out: &mut [Change]) {
    let found: Vec<Option<(f64, Vec2)>> = out
        .iter()
        .map(|change| {
            let edge = change
                .rolls_on
                .filter(|&e| change.side == side && returns_over(piece, world.edge(e)))?;
            let ahead = match change.kind {
                Transition::Leaving => Comparison::Greater,
                Transition::Entering | Transition::Touching => Comparison::Less,
            };
            out.iter()
                .filter(|other| {
                    other.side == side
                        && other.rolls_on == Some(edge)
                        && other.kind != change.kind
                        && compare_parameters(other.t, change.t) == ahead
                })
                .map(|other| other.t)
                .min_by(|a, b| {
                    compare_exact(
                        (a - change.t).abs(),
                        (b - change.t).abs(),
                        "distances in u from the change, the nearest of which is the next; a tie is the same place",
                    )
                })
                .map(|t| (t, contact.on_support.eval(t)))
        })
        .collect();
    for (change, back) in out.iter_mut().zip(found) {
        if back.is_some() {
            change.comes_back = back;
        }
    }
}

/// The first sharp edge of a hole or of the foot of something standing on the support `side` of `piece`, neither
/// rounded itself nor rolled along by a ball (`rolled_along`), that no contact curve crosses and the strip of the blend
/// covers: it lies between the contact curve and the blended edge, and the blend removes it whole. Where edges are to
/// be kept such a rim is lost like any other ([`keeps_or_fails`]).
///
/// # Cost
/// A projection and two points per edge in the other loops of the support.
fn covered_edge(
    world: &World,
    chains: &[Chain],
    rolled_along: &BTreeSet<EdgeId>,
    piece: &TracedPiece,
    side: usize,
) -> Option<EdgeId> {
    let contact = piece.contacts[side].as_ref()?;
    let face = world.face(piece.supports[side]);
    let outer = face.outer_loop()?;
    let e = world.edge(piece.edge);
    let (t0, t1) = piece.edge_range(world);
    face.loops()
        .enumerate()
        .filter(|&(k, _)| k != outer)
        .find_map(|(_, lp)| {
            lp.lanes()
                .map(|l| l.edge())
                .filter(|edge| {
                    !edge.is_smooth()
                        && !rolled_along.contains(&edge.id())
                        && !chains.iter().any(|c| c.edges.contains(&edge.id()))
                })
                .find_map(|edge| {
                    let point = edge.curve().eval((edge.t0() + edge.t1()) / 2.0);
                    let (u, _) = e.curve().project(point, t0, t1);
                    let inside = matches!(
                        (compare_parameters(u, t0), compare_parameters(u, t1)),
                        (Comparison::Greater, Comparison::Less)
                    );
                    let on_edge = e.curve().eval(u);
                    let covered = inside
                        && contact.curve.evaluated_at(u)
                        && matches!(
                            compare_with_tolerance(
                                point.dist(on_edge),
                                contact.curve.eval(u).dist(on_edge),
                                LINEAR_RESOLUTION
                            ),
                            Comparison::Less
                        );
                    covered.then(|| edge.id())
                })
        })
}

/// The face that becomes the support of `piece`, a piece of `chain`, where its contact curve crosses the loop of its
/// support across edges it passes over, with the parameters of the crossing on it: across a single edge the face beyond
/// it (`lane_t` the parameter of the crossing on that edge), through a vertex the face its continuation enters if it
/// passes over every edge it crosses on the way there ([`through_vertex`]). It passes over an edge that is smooth for
/// the ball at the crossing ([`smooth_for_ball`]), and the contact of a chord measured from the edge over one between
/// the supports of two edges at a joint of the chain ([`Chain::passes_between_supports`]). None where it crosses any
/// other edge (an overflow, which the segments resolve) or enters no face.
///
/// # Cost
/// Across an edge one point of a pcurve and the joints of the chain; through a vertex that of [`through_vertex`].
fn support_beyond(
    world: &World,
    chain: &Chain,
    piece: &TracedPiece,
    side: usize,
    crossing: &Crossing,
    lane_t: f64,
) -> Option<(FaceId, Vec2)> {
    let passes = |edge: EdgeRef<'_>, t: f64| {
        smooth_for_ball(edge, t, piece.radius)
            || (chain.section.edge_chord().is_some() && chain.passes_between_supports(world, edge))
    };
    piece.contact_on(side).goes_on_to(world, crossing, lane_t, passes)
}

/// Whether the face `beyond` that the contact curve on `side` of `piece` enters across edges it passes over at
/// `crossing` ([`support_beyond`]), at the parameter `t` of the contact curve and `lane_t` of the edge it crosses, caps
/// the blend there instead of becoming its support: the crossing lies at an end of the edge or wholly beyond it, so
/// that the piece beyond it would lie in the extension beyond the end of the chain; `beyond` is a face at the vertex
/// where the chain ends that is no support of the piece; and the extension of the blend meets it
/// ([`meets_the_extension`]). The contact curve then leaves its support there as across a sharp edge at the end of the
/// chain (B2), and the face beyond is cut against the sheet in phase C like every face that caps it.
///
/// A change of support in the extension onto any other face stays a change, and so does one before the end. A face
/// that the extension does not meet caps nothing: the contact curve changes its support onto it as before the end, and
/// where nothing else caps the end there, the end fails, with the reason why the chain does not go on where there is
/// one ([`Chain::refused`]). Where the next edge was left out by choice the contact curve leaves its support there,
/// whatever lies beyond ([`TracedPiece::square`]).
///
/// # Errors
/// [`BlendUnsupported::Vertex`] at the vertex where the chain ends, where the curvature of the support or of the face
/// beyond is not defined at the crossing (at a pole of a surface): the end is not decided.
///
/// # Cost
/// The edges at the vertex and their lanes; at a face beyond at the vertex the second derivatives of both surfaces.
fn caps_beyond_end(
    world: &World,
    piece: &TracedPiece,
    side: usize,
    crossing: &Crossing,
    (t, lane_t): (f64, f64),
    (beyond, uv_beyond): (FaceId, Vec2),
) -> Result<bool, BlendError> {
    if piece.trimmed_at(side, beyond, t) {
        return Ok(true);
    }
    let Some((v, k)) = end_beyond(world, piece, crossing, beyond) else {
        return Ok(false);
    };
    if piece.square[k] {
        return Ok(true);
    }
    let support = world.face(piece.supports[side]);
    let contact = piece.contact(side);
    // The extension beyond the crossing, up to where the sheet ends beyond the end of the chain.
    let far = if k == 0 { piece.range.0 } else { piece.range.1 };
    let reach = contact.curve.eval(t).dist(contact.curve.eval(far));
    let (at_support, direction, join_tol) = match &crossing.lanes[..] {
        [span] => {
            let lane = support.lane_at(span.lane);
            (lane.pcurve().eval(lane_t), lane.inward(lane_t), lane.edge().tolerance())
        }
        _ => {
            let at = crossing
                .lanes
                .iter()
                .find_map(|span| support.lane_at(span.lane).edge().vertex_at(span.lane_t0))
                .expect("a crossing in several lanes that enters a face beyond lies in a vertex (`through_vertex`)");
            (
                contact.on_support.eval(t),
                contact.curve.derivative(t),
                world.vertex(at).tolerance(),
            )
        }
    };
    meets_the_extension(
        world,
        piece.convex,
        [(piece.supports[side], at_support), (beyond, uv_beyond)],
        direction,
        reach,
        join_tol + contact.tolerance(),
    )
    .ok_or(BlendError::Unsupported(BlendUnsupported::Vertex(v)))
}

/// The vertex where the chain of `piece` ends, with the end of the blended edge there (0 at t0, 1 at t1), if a crossing
/// `crossing` of a contact curve into the face `beyond` lies at that end of the blended edge or wholly beyond it
/// ([`TracedPiece::is_at_or_past_end`]) and `beyond` is a face at that vertex that is no support of the piece: the
/// places [`caps_beyond_end`] asks whether the face beyond caps the blend.
///
/// # Cost
/// The edges at the vertex and their lanes.
fn end_beyond(world: &World, piece: &TracedPiece, crossing: &Crossing, beyond: FaceId) -> Option<(VertexId, usize)> {
    let e = world.edge(piece.edge);
    // A crossing at the end counts as beyond, since the piece beyond it lies wholly in the extension.
    let (vertex, k) = if piece.is_at_or_past_end(world, 0, crossing.t1) {
        (e.start(), 0)
    } else if piece.is_at_or_past_end(world, 1, crossing.t0) {
        (e.end(), 1)
    } else {
        (None, 0)
    };
    let v = vertex?;
    (!piece.supports.contains(&beyond) && v.edges().any(|x| x.lane_in(beyond).is_some())).then(|| (v.id(), k))
}

/// Whether the extension of a blend beyond the end of its chain meets a face that its support joins smoothly, at a
/// place where both are tangent (`at`: the support and the face beyond, each with the parameters of that place), so
/// that the face caps it: the face beyond bends towards the ball against the support in `direction` by more than the
/// tolerance `tol` within the length `reach` of the extension beyond the place ([`touch_zone`]) and cuts the extension;
/// or it bends neither way beyond the tolerance there and lies on the surface of the support
/// ([`super::is_on_a_support`]). `convex`: the ball lies in the material, against the normals of the faces; otherwise
/// in the air, along them. Empty where a curvature is not defined (at a pole).
///
/// Across the edge of the crossing the faces are tangent and share its curvature along it, so they differ only in
/// their curvatures across it: where the face beyond bends towards the ball more than the support, the cut of the
/// sheet with it runs through the crossing into the extension; where it bends away beyond the tolerance, the sheet
/// touches it in that one point. Within the zone of the touch only a face on the surface of the support caps it: a
/// face on another surface there stays within the tolerance of the continuation of the support over the whole
/// extension, and the contact curve changes its support onto it.
///
/// # Cost
/// The second derivatives of both surfaces at the place; within the zone of the touch that of
/// [`super::is_on_a_support`].
fn meets_the_extension(
    world: &World,
    convex: bool,
    at: [(FaceId, Vec2); 2],
    direction: Vec3,
    reach: f64,
    tol: f64,
) -> Option<bool> {
    let [support, beyond] = at.map(|(face, uv)| world.face(face).normal_curvature_in(uv, direction));
    let (support, beyond) = (support?, beyond?);
    let towards = if convex { support - beyond } else { beyond - support };
    Some(match touch_zone(reach, towards, tol) {
        // A length is not negative: none lies before the zone.
        Comparison::Less | Comparison::Within => {
            let [(support, _), (beyond, _)] = at;
            super::is_on_a_support(world, &[support], beyond)
        }
        Comparison::Greater => {
            compare_exact(
                towards,
                0.0,
                "a difference of curvatures beyond the zone of the touch, which is not zero there",
            ) == Ordering::Greater
        }
    })
}

/// How far beyond a vertex of its support a contact curve is followed to find the face its continuation enters
/// ([`through_vertex`]), as a share of the width of the strip. The faces at a vertex that a change of support joins
/// meet G1, so the continuation of the support deviates from the face it enters by the square of that distance times
/// the curvature: a hundredth of the width lies far beyond the tolerance of the vertex and so near it that no other
/// face lies between, for any face at the vertex at least a hundredth of the width wide, far below the minimum size of
/// a face next to a blend.
const VERTEX_PROBE_SHARE: f64 = 0.01;

/// A crossing of a contact curve with the loop of its support in a vertex ([`through_vertex`]).
struct VertexCrossing {
    /// The common Vertex of the crossed Edges.
    vertex: VertexId,
    /// The face at the vertex the continuation of the contact curve beyond it enters, with the parameters of the vertex
    /// on it; none if the continuation enters no face at the vertex.
    entered: Option<(FaceId, Vec2)>,
    /// The edges at the vertex the contact curve crosses from its support to that face, in the order of the walk
    /// around the vertex; where no face is entered, the edges of both lanes of the support at the vertex.
    crossed: Vec<EdgeId>,
}

/// The way of a contact point on the Face it runs on.
#[derive(Clone, Copy)]
struct ContactOn<'a> {
    support: FaceId,
    /// Its curve in space.
    curve: &'a Curve,
    /// The range of the curve.
    range: (f64, f64),
    /// The width of the strip.
    width: f64,
}

impl ContactOn<'_> {
    /// The face onto which the contact goes on where its curve crosses the loop of its support at `crossing`, with the
    /// parameters of the crossing on it: across a single edge the face beyond it (`lane_t` the parameter of the
    /// crossing on that edge), through a vertex the face its continuation enters ([`through_vertex`]), if it `passes`
    /// over every edge it crosses on the way there, at the parameter of the edge there. None where it crosses any other
    /// edge or enters no face.
    ///
    /// # Cost
    /// Across an edge one point of a pcurve; through a vertex that of [`through_vertex`]; and `passes` per edge.
    fn goes_on_to(
        self,
        world: &World,
        crossing: &Crossing,
        lane_t: f64,
        passes: impl Fn(EdgeRef<'_>, f64) -> bool,
    ) -> Option<(FaceId, Vec2)> {
        match &crossing.lanes[..] {
            [span] => {
                let edge = world.face(self.support).lane_at(span.lane).edge();
                if !passes(edge, lane_t) {
                    return None;
                }
                let beyond = edge.lanes().find(|l| l.face().id() != self.support)?;
                Some((beyond.face().id(), beyond.pcurve().eval(lane_t)))
            }
            _ => {
                // Through a vertex of the support: onto the face its continuation enters, if it passes over every edge
                // on the way there; otherwise an overflow.
                let through = through_vertex(world, self, crossing)?;
                let entered = through.entered?;
                through
                    .crossed
                    .iter()
                    .all(|&e| {
                        let edge = world.edge(e);
                        passes(edge, edge.leaving(through.vertex).0)
                    })
                    .then_some(entered)
            }
        }
    }
}

/// Where the `contact` crosses the support Loop at a Vertex v, the Face at v that its
/// continuation enters, found by the face at v whose surface holds the point [`VERTEX_PROBE_SHARE`] widths beyond v on
/// the contact curve, at most to the end of the piece. The Edges crossed are the shorter walk around v from the
/// support across the edges at v (from one lane to its partner, and on in that face to its other lane at v) that
/// reaches that face. None if the crossing is not in a vertex.
///
/// # Cost
/// One point of the contact curve, per face at v a projection and a classification, and the walks around v, each
/// O(edges at v · lanes of a loop).
fn through_vertex(world: &World, contact: ContactOn<'_>, crossing: &Crossing) -> Option<VertexCrossing> {
    if crossing.lanes.len() < 2 || !crossing.in_a_point() {
        return None;
    }
    let support = contact.support;
    let face = world.face(support);
    let v = crossing.lanes.iter().find_map(|span| {
        let edge = face.lane_at(span.lane).edge();
        edge.vertex_at(span.lane_t0)
    })?;
    // The lanes of the support at v: the walks around v begin with them.
    let at_v: Vec<LaneRef<'_>> = crossing
        .lanes
        .iter()
        .map(|span| face.lane_at(span.lane))
        .filter(|l| l.edge().vertices().any(|x| x.id() == v))
        .collect();
    let t = crossing.t0;
    // Where the curve stands still the probe stays at the point.
    let step = parameter_step(VERTEX_PROBE_SHARE * contact.width, contact.curve.derivative(t).length()).unwrap_or(0.0);
    let target = match crossing.kind {
        Transition::Entering => t - step,
        Transition::Leaving | Transition::Touching => t + step,
    };
    let probe = contact.curve.eval(clamp_exact(
        target,
        contact.range.0,
        contact.range.1,
        "a step along the contact Curve restricted to its span on this piece",
    ));
    let faces: Vec<FaceId> = world
        .vertex(v)
        .faces()
        .map(|f| f.id())
        .filter(|&f| f != support)
        .collect();
    let entered = faces.into_iter().find_map(|f| {
        let other = world.face(f);
        let (uv, _) = other.surface().project(probe, other.uv_box());
        if other.classify(uv) != Containment::Inside {
            return None;
        }
        let lane = other
            .lanes()
            .find(|l| l.edge().vertices().any(|x| x.id() == v))
            .expect("a face with an edge at the vertex has a lane there");
        let at_start = lane.start_vertex().is_some_and(|x| x.id() == v);
        let uv_v = if at_start { lane.start_uv() } else { lane.end_uv() };
        Some((f, uv_v))
    });
    let Some((target, _)) = entered else {
        return Some(VertexCrossing {
            vertex: v,
            entered: None,
            crossed: at_v.iter().map(|l| l.edge().id()).collect(),
        });
    };
    let limit = world.vertex(v).edges().count();
    let walk = |from: LaneRef<'_>| -> Option<Vec<EdgeId>> {
        let mut crossed = Vec::new();
        let mut lane = from;
        for _ in 0..limit {
            crossed.push(lane.edge().id());
            let partner = lane.partner()?;
            if partner.face().id() == target {
                return Some(crossed);
            }
            lane = if partner.end_vertex().is_some_and(|x| x.id() == v) {
                partner.next()
            } else {
                partner.previous()
            };
        }
        None
    };
    let crossed = at_v
        .iter()
        .filter_map(|&l| walk(l))
        .min_by_key(Vec::len)
        .unwrap_or_else(|| at_v.iter().map(|l| l.edge().id()).collect());
    Some(VertexCrossing {
        vertex: v,
        entered,
        crossed,
    })
}

/// Builds the curves and corners of the sheet.
struct Builder<'w> {
    world: &'w World,
    options: &'w BlendOptions,
    chains: &'w [Chain],
    /// The edges the call rounds in later rounds ([`trace`]).
    later: &'w [EdgeId],
    /// The continuations of the edges of the round ([`Continuations`]), which the continuations of edges beyond their
    /// vertices read ([`beyond_vertex`]).
    along: &'w Continuations,
    corners: Corners<'w>,
    curves: Vec<SheetCurve>,
    /// Per piece and side, the crossings of its contact curve with the boundary of its support over the range of the
    /// piece as traced: asked by the changes of support and again when the curves are split, computed once.
    crossings: BTreeMap<(usize, usize), ContactEvents>,
    /// Per piece, side and end, the segment at that end asked for the continuation of an edge and the answer
    /// ([`Builder::continued`]): asked when the ends are decided and again when the curves are split, computed once.
    continued: BTreeMap<(usize, usize, usize), Asked>,
    /// Per pair of pieces (the smaller first) whose caps meet in a mitre and per pair of corners of a curve of it, the
    /// curve of the sheet ([`Builder::cap_uses`]): a mitre through the point where both blends touch is two curves.
    mitres: BTreeMap<([usize; 2], [usize; 2]), usize>,
    /// The corners at the far ends of the continuations of edges that end inside a piece, with that piece
    /// ([`Builder::grow_beyond`]): [`Traced::inner`].
    inner: BTreeSet<(usize, usize)>,
    /// The sides of the pieces beyond a mitre on the part of their edge before a change of support
    /// ([`beyond_mitres`]): their contact curves are free.
    beyond: BTreeSet<(usize, usize)>,
    /// Per piece and side, the end of the piece (0 at the start of its range, 1 at its end) towards the open end of an
    /// extension beyond the end of its chain, and the vertex there, where the piece is a part of that extension before
    /// the last one and its contact curve is ended on it ([`Builder::ends_of_extensions`]): the segments decide that
    /// end of the side as an open end.
    ends_before: BTreeMap<(usize, usize), (usize, VertexId)>,
    /// Per blended edge and end (0 at t0, 1 at t1) of its chain, how far the sheet reaches beyond it as a length
    /// ([`cap_reach`]): also how far the continuations of the edges at the vertex are sought ([`Builder::continued`]).
    reaches: BTreeMap<(EdgeId, usize), f64>,
    /// Per blended edge and end, why the range of its blend surface ends before the reach there: a contact curve that
    /// nothing ends up to that place fails with [`BlendError::CannotExtend`] instead of [`BlendError::NoCap`].
    bounded: ReachLimits,
    /// Per blended edge and end (0 at t0, 1 at t1) of its chain, the edges of its supports at the vertex whose line
    /// lies almost along the extension of the chain ([`CapReach::tangent`]): neither they nor their continuations cap
    /// the blend there ([`Builder::continued`]).
    tangent: BTreeSet<(EdgeId, usize, EdgeId)>,
    /// Per blended edge, the edges at the foot of a smooth wall at an end of its chain ([`CapEnd::feet`]) on which a
    /// contact curve ends ([`Changes::bound_at_wall`]): over one of them it has reached the end of the chain, as over
    /// an edge at the vertex ([`Builder::is_at_chain_end`]).
    wall_feet: WallFeet,
    /// The piece and end (0 at the start of its range, 1 at its end) at which the loops found no cap: a contact curve
    /// that stays on its support beyond the end of the chain and that nothing ends there. Set where the loops fail with
    /// [`BlendError::NoCap`] or [`BlendError::CannotExtend`] for that reason, taken by the fallback ([`SectionEnd`]).
    uncapped: Option<(usize, usize)>,
    /// A single cliff used by just one of the two rolls that failed to share a section.
    /// The caller can try a notch there if the choice of cliff was automatic.
    rejected_cliff: Option<EdgeId>,
}

/// An interval of a cap beyond its wall, closed through material by an end Face. The segment belongs to the
/// indicated side of the cap and the Curve is its use on the band. Established by `Builder::loops`.
struct CapSection {
    piece: usize,
    end: usize,
    side: usize,
    cross: usize,
}

/// The Loops of a sheet, the cross Curve at each section and the sections on continued walls.
type Loops = (Vec<SheetPiece>, BTreeMap<(usize, usize), usize>, Vec<CapSection>);

/// A segment at the end of a contact curve asked for the continuation of an edge, and the answer.
type Asked = ((f64, f64), Sought);

/// What the search for the continuation of an edge at the end of a chain found ([`Builder::continuation_point`]).
#[derive(Clone, Debug, Default)]
struct Sought {
    /// Where the continuation meets the contact curve.
    found: Option<Continued>,
    /// The edge whose continuation reaches less far than the sheet, and why ([`EdgeBeyond::short`]): where nothing is
    /// found, the failure names it instead of the missing cap.
    short: Option<(EdgeId, DomainLimit)>,
}

/// The intervals of an edge at whose ends the distance of the edge from a blend whose contact curve lies on it is
/// measured: the ends, the quarters and the middle, as the map between their parameters is checked. Both are lines or
/// circles of one plane, whose distance varies at most by the angle between them; four intervals find its largest
/// value within a fraction of the tolerance they share. Depends on nothing else.
const ON_EDGE_INTERVALS: usize = 4;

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

/// Where the continuation of an edge of a support beyond the vertex at the end of a chain meets a contact curve.
#[derive(Clone, Debug)]
struct Continued {
    /// The parameter on the contact curve.
    t: f64,
    /// The parameter on the curve of the edge.
    s: f64,
    /// The parameter of the edge at the vertex.
    s_v: f64,
    /// The point.
    position: Vec3,
    /// The edge.
    edge: EdgeId,
    /// The curve of the edge over [s_v, s] ([`beyond_vertex`]): extended across the end of its data where they end
    /// before s.
    curve: Curve,
    /// Where `curve` extends the edge across the end of its data: that extension ([`EdgeBeyond::across`]).
    beyond_data: Option<AcrossTheData>,
    /// The tolerance of the meeting: the largest of the deviation of the contact curve, the tolerance of the edge and
    /// the linear resolution.
    tol: f64,
    /// Where the continuation leaves the face of the edge across a smooth edge before it meets the contact curve, on
    /// the support beyond that smooth edge: `s` is then the parameter on the curve of the edge at that crossing.
    across: Option<Box<Across>>,
}

/// The cut along which a face grows onto the support of a contact curve up to that curve, where no edge of that
/// support continues to it ([`Builder::continuation_point`]): the continuation of an edge beyond the smooth edge across
/// which it leaves its face, onto the face beyond that smooth edge; or the cut of the face that caps the other side of
/// the blend with a support that goes on past the vertex, from the vertex.
#[derive(Clone, Debug)]
struct Across {
    /// Where the cut starts: on the smooth edge where the continuation crosses it, with its parameter there; or at the
    /// vertex at the end of the chain.
    from: CornerOn,
    /// The start of the cut.
    position: Vec3,
    /// The tolerance of the start, at least the linear resolution.
    tol: f64,
    /// The support of the contact curve: the face beyond the smooth edge, or the support that goes on past the vertex.
    onto: FaceId,
    /// The face that grows along the cut: the face of the edge other than the one it leaves, or the face that caps the
    /// other side.
    grows: FaceId,
    /// The cut of the surfaces of `grows` (a) and `onto` (b) between its start and the contact curve.
    cut: IntersectionBranch,
    /// The cut runs from its start to the contact curve.
    forward: bool,
}

/// The start of the cut of a face that grows onto a support ([`ContinuationSearch::cut_onto`]).
#[derive(Clone, Copy, Debug)]
struct CutStart {
    /// Where it lies on the body: on a smooth edge, or at the vertex at the end of the chain.
    on: CornerOn,
    /// The point.
    position: Vec3,
    /// Its tolerance, at least the linear resolution.
    tol: f64,
    /// The parameter of the curve of the continued edge there; at the vertex, that of the vertex.
    s: f64,
}

/// Where the continuation of an edge beyond its vertex reaches the sheet: the end of a curve of the sheet
/// ([`SheetCurveKind::Extension`], [`Builder::add_extension`]).
#[derive(Clone, Debug)]
struct Pierced {
    /// The edge.
    edge: EdgeId,
    /// The parameter of the edge at the vertex.
    s_v: f64,
    /// The parameter on the curve of the edge where it reaches the sheet.
    s: f64,
    /// The curve of the edge over [s_v, s] ([`beyond_vertex`]): extended across the end of its data where they end
    /// before s.
    curve: Curve,
    /// Where `curve` extends the edge across the end of its data: that extension ([`EdgeBeyond::across`]).
    beyond_data: Option<AcrossTheData>,
    /// The point there.
    position: Vec3,
    /// The tolerance of the meeting, at least the linear resolution.
    tol: f64,
    /// Where the point lies on the body: on nothing, or on the smooth edge across which the continuation leaves the
    /// face of its edge ([`Across`]).
    on: CornerOn,
}

impl SheetCurve {
    /// Include the distance to a second lane of this cross curve in its tolerance, as measured on an Edge.
    /// The error of fitting the feet on the surface alone omits the distance from the curve to those feet.
    /// Returns the proof of the second lane at the tolerance it gives the curve ([`super::sheet::Proof`]).
    ///
    /// # Preconditions
    /// The PCurve on the second Surface uses the parameter and range of this Curve.
    ///
    /// # Errors
    /// [`BlendError::UnverifiedBoundary`] if the interval estimate is inconclusive.
    /// [`BlendError::ToleranceExceeded`] if the two lanes cannot share an Edge within the largest local tolerance.
    ///
    /// # Cost
    /// One interval verification over the common spans.
    fn widen_to_surface(&mut self, cell: BlendCell, surface: &Surface, pcurve: &PCurve) -> Result<Proof, BlendError> {
        if exceeds_local_tolerance(self.tol) {
            return Err(BlendError::ToleranceExceeded(
                self.curve.eval((self.t0 + self.t1) / 2.0),
                self.tol,
            ));
        }
        self.tol = super::SewPartner::Sheet(cell).verify(
            &self.curve,
            surface,
            pcurve,
            (self.t0, self.t1),
            Range::new(floored_tolerance(self.tol), MAX_LOCAL_TOL),
        )?;
        Ok((self.tol, (self.t0, self.t1)))
    }
}

impl<'w> Builder<'w> {
    /// The builder of the sheet of `chains` on the bodies of `world`, without curves or corners yet; the edges are
    /// continued beyond their vertices along `along`, the continuations of the round.
    fn new(
        world: &'w World,
        options: &'w BlendOptions,
        chains: &'w [Chain],
        later: &'w [EdgeId],
        along: &'w Continuations,
    ) -> Builder<'w> {
        Builder {
            world,
            options,
            chains,
            later,
            along,
            corners: Corners {
                world,
                corners: Vec::new(),
            },
            curves: Vec::new(),
            crossings: BTreeMap::new(),
            continued: BTreeMap::new(),
            mitres: BTreeMap::new(),
            inner: BTreeSet::new(),
            beyond: BTreeSet::new(),
            ends_before: BTreeMap::new(),
            reaches: BTreeMap::new(),
            bounded: BTreeMap::new(),
            tangent: BTreeSet::new(),
            wall_feet: BTreeSet::new(),
            uncapped: None,
            rejected_cliff: None,
        }
    }

    /// Whether an edge at the end `k` (0 at t0, 1 at t1) of the blended `edge`, where its chain ends, goes on almost along
    /// the chain ([`CapReach::tangent`]): the selection left it out, or it failed its own check ([`Chain::refused`]).
    ///
    /// # Cost
    /// O(ends of the chains).
    fn goes_on_tangentially(&self, edge: EdgeId, k: usize) -> bool {
        self.tangent.iter().any(|&(e, end, _)| e == edge && end == k)
    }

    /// Whether the edge `crossed` of a support of `piece`, a piece of `chain`, belongs to an end of the chain: it meets
    /// a vertex where the chain ends, or it lies at the foot of the smooth wall there ([`Builder::wall_feet`]).
    ///
    /// # Cost
    /// The end vertices of the chain and one lookup.
    fn is_at_chain_end(&self, piece: &TracedPiece, chain: &Chain, crossed: EdgeRef<'_>) -> bool {
        let ends = chain.end_vertices(self.world);
        crossed.vertices().any(|v| ends.contains(&v.id())) || self.wall_feet.contains(&(piece.edge, crossed.id()))
    }

    /// The piece of edge `edge` of chain `c` with its blend: its range, extended beyond every open end k by the length
    /// `extensions[k].reach` ([`cap_reach`]), or as far as the range of the blend surface reaches if it ends
    /// before (kept in [`Builder::bounded`]), and cut back to `at_corner[k]` at an end at a corner, and its contact
    /// curves over it; `widths` the widths of its strip at the ends of the edge ([`end_widths`]). On a closed edge the
    /// extensions share the rest of the period of its curve beyond the edge ([`rest_of_period`]): each open end reaches
    /// at most to the middle of that rest, less half the least distance between the two free ends, so that the range
    /// stays short of a period and the sheet never lies twice in space. Where the farthest place a face caps the blend
    /// (`extensions[k].need`) lies beyond the share of an end, the end is bounded there ([`DomainLimit::Loop`] in
    /// [`Builder::bounded`]), and a contact curve that nothing ends within its share fails, unless the blend closes
    /// around ([`Builder::closed_around`]). The least distance between the free ends is [`MIN_FEATURE_FACTOR`] times
    /// the linear resolution.
    ///
    /// # Errors
    /// [`BlendError::CannotExtend`] where a contact curve cannot be fitted over the range
    /// or a corner extension takes the last free arc of a periodic guide.
    #[allow(
        clippy::too_many_arguments,
        reason = "what phase B knows about the ends of the piece before it exists"
    )]
    fn piece(
        &mut self,
        edge: EdgeId,
        c: usize,
        blend: &EdgeBlended,
        ends: [PieceEnd; 2],
        widths: [f64; 2],
        extensions: [SheetReach; 2],
        at_corner: [Option<f64>; 2],
    ) -> Result<TracedPiece, BlendError> {
        let e = self.world.edge(edge);
        let (t0, t1) = (e.t0(), e.t1());
        // The part of the edge the blend holds over: where it ends before a joined end, the piece has yet to reach
        // that end ([`TracedPiece::unreached`]).
        let mut range = blend.holds(e);
        // A corner outside the Edge already occupies part of the free arc of a periodic guide.
        let occupied =
            Range::new(t0, t1).union(Range::spanning(at_corner[0].unwrap_or(t0), at_corner[1].unwrap_or(t1)));
        if let Some(period) = e.curve().period()
            && !covers_period(t0, t1, period)
            && covers_period(occupied.lo(), occupied.hi(), period)
        {
            return Err(BlendError::CannotExtend(ExtendTarget::Edge(edge), DomainLimit::Loop));
        }
        let open = ends.iter().filter(|end| matches!(end, PieceEnd::Open(_))).count();
        for (k, end) in ends.iter().enumerate() {
            if let Some(u) = at_corner[k] {
                if k == 0 {
                    range.0 = u;
                } else {
                    range.1 = u;
                }
            }
            if let PieceEnd::Open(_) = end {
                let (t, sign) = if k == 0 { (t0, -1.0) } else { (t1, 1.0) };
                // Scale the search on the contacts. Clearance past their ends is measured on the
                // Edge: the chord of a returning contact can be arbitrarily short there.
                let SheetReach { need, search, reach } = extensions[k];
                let along = contact_reach(&blend.blended, e.curve(), t, sign, search);
                let mut reach = along + e.curve().parameter_reach(t, reach - search);
                if let Some(period) = e.curve().period() {
                    let apart = e.curve().parameter_reach(t, MIN_FEATURE_FACTOR * LINEAR_RESOLUTION);
                    let share = (rest_of_period(occupied.lo(), occupied.hi(), period) - apart) / open as f64;
                    // Within the parameter resolution of its share the end reaches its farthest cap: the range ends
                    // at the share.
                    match compare_parameters(contact_reach(&blend.blended, e.curve(), t, sign, need), share) {
                        Comparison::Less | Comparison::Within => {}
                        // Whether the contact curves are ended within the share is decided with the segments, as where
                        // the surface ends before the reach: the blend may close around ([`Builder::closed_around`]).
                        Comparison::Greater => {
                            self.bounded.insert((edge, k), DomainLimit::Loop);
                        }
                    }
                    reach = smaller_exact(
                        reach,
                        share,
                        "reaches in the parameter, the smaller of which bounds the range; a tie changes nothing",
                    );
                }
                if k == 0 {
                    range.0 = t0 - reach;
                } else {
                    range.1 = t1 + reach;
                }
            }
        }
        // The corners at both ends take the whole edge: no cross section of the piece is left between them.
        if at_corner.iter().any(Option::is_some) && compare_parameters(range.0, range.1) != Comparison::Less {
            return Err(BlendError::NoSection(edge, SectionStop::limit(range.0)));
        }
        let width = larger_exact(
            widths[0],
            widths[1],
            "widths of the strip at both ends of the edge, the larger of which measures it; a tie changes nothing",
        );
        // A strip ending in a Point at both ends has its scale in the interior.
        let width = match classify(width, e.tolerance()) {
            Comparison::Greater => width,
            Comparison::Less | Comparison::Within => {
                let (lo, hi) = blend.holds(e);
                blend.width_at(e, (lo + hi) / 2.0)?
            }
        };
        let window = sheet_window(e.curve(), (t0, t1), range, width);
        let blended = blend.blended.extended(window.0, window.1);
        // Where the range of the surface ends before the reach, the sheet reaches as far as it does: whether the
        // contact curves are ended before is decided with the segments, and only then is the end a failure.
        let ends = blended.ends_within(range);
        for (k, end) in ends.into_iter().enumerate() {
            if let Some((limit, _)) = end {
                self.bounded.insert((edge, k), limit);
            }
        }
        let contact = |side: SupportSide, (u0, u1): (f64, f64)| {
            // Beyond the apex the band is trimmed: the side has no contact curve, its rim is the apex, where the cross
            // curves at both joints meet ([`trimmed_folds`]).
            if blend.apex.is_some_and(|a| a.side == side) {
                return Ok(None);
            }
            // A pole closes a ring piece, and elsewhere it is the corner where the cross curves at both ends of the
            // piece meet, also at an end that reaches on beyond a vertex: the faces that cap the blend there cut the
            // sphere as any other surface (the round of the rim of a bar of width 2 r whose end a wall absorbs up to
            // the pole, library part 00690153).
            if blended.touch(side).and_then(Touch::point).is_some() {
                return Ok(None);
            }
            blended
                .contact(side, u0, u1)
                .map(Some)
                .map_err(|_| BlendError::CannotExtend(ExtendTarget::Edge(edge), DomainLimit::NoSection))
        };
        // Where the range ends with the cross sections, the fit of a contact curve up to that end may fail where the
        // surface degenerates: the end is moved back towards the edge in steps that double, from the depth of the
        // bisection that found it to half the way, as for a blend after a change of support ([`walk_beyond`]).
        let ended = (ends[0].map_or(range.0, |(_, u)| u), ends[1].map_or(range.1, |(_, u)| u));
        let mut contacts = None;
        let mut failure = None;
        for depth in (0..=BLEND_MARCH_HALVINGS).rev() {
            let back = |end: f64, at: f64, clamped: bool| {
                if clamped && depth < BLEND_MARCH_HALVINGS {
                    end + (at - end) / f64::from(1u32 << (depth + 1))
                } else {
                    end
                }
            };
            range = (
                back(ended.0, t0, self.bounded.contains_key(&(edge, 0))),
                back(ended.1, t1, self.bounded.contains_key(&(edge, 1))),
            );
            match (contact(SupportSide::Left, range), contact(SupportSide::Right, range)) {
                (Ok(left), Ok(right)) => {
                    contacts = Some([left, right]);
                    break;
                }
                (Err(e), _) | (_, Err(e)) => {
                    let retry = matches!(e, BlendError::CannotExtend(..))
                        && (self.bounded.contains_key(&(edge, 0)) || self.bounded.contains_key(&(edge, 1)));
                    failure.get_or_insert(e);
                    if !retry {
                        break;
                    }
                }
            }
        }
        let Some(contacts) = contacts else {
            return Err(failure.expect("a failed fit of a contact curve has its error"));
        };
        Ok(TracedPiece {
            edge,
            chain: c,
            blended,
            range,
            rolls_on: [None; 2],
            passed: blend.passed.clone(),
            walls: Vec::new(),
            square: [false; 2],
            supports: blend.supports,
            width,
            reach: largest_exact(
                extensions.map(|end| end.reach),
                BLEND_EXTENSION_LIMIT * width,
                "lengths beyond the ends of a chain, the largest of which is the reach; a tie changes nothing",
            ),
            radius: self.chains[c].radius,
            convex: self.chains[c].convex,
            contacts,
            apex: blend.apex,
            ridge: blend.ridge.clone(),
            caps: [None, None],
            zones: None,
            unreached: blend.ends_before.clone(),
        })
    }

    /// The loops of the blends of the sheet (`traced`, with what lies at their ends, `ends`): per piece the corners
    /// and cross curves at its ends (shared at a joint, at the sphere of a corner, at the cross section of an end at
    /// `sections`) and the loop over its contact curves ([`Builder::loop_of`]), or the two rings of a ring piece. With
    /// per piece and end its cross curve.
    ///
    /// # Errors
    /// Those of [`Builder::loop_of`] and [`Builder::ring_loops`]; [`BlendUnsupported::Support`] where the supports of
    /// two joined pieces differ without an edge between them through the contact point at the joint
    /// ([`support_change`]), or where their blends do not meet there.
    ///
    /// # Cost
    /// Per piece its corners and the segments of its two contact curves.
    fn loops(
        &mut self,
        traced: &[TracedPiece],
        ends: &[[PieceEnd; 2]],
        sections: &BTreeMap<(usize, usize), SectionEnd>,
        spheres: &[SphereCorner],
        meets: &Meets,
    ) -> Result<Loops, BlendError> {
        // The mitres are curves of this build of the loops, which starts from the curves before it.
        self.mitres.clear();
        let mut cap_sections = Vec::new();
        let rim_joints = self.rim_joints(traced, ends)?;
        let mut joints: BTreeMap<(usize, usize), usize> = BTreeMap::new();
        let mut pieces = Vec::with_capacity(traced.len());
        for (i, piece) in traced.iter().enumerate() {
            if matches!(ends[i][0], PieceEnd::Around) {
                pieces.push(self.ring_loops((i, piece), meets)?);
                continue;
            }
            if piece.ridge.is_some() {
                return Err(BlendError::Unsupported(BlendUnsupported::Fold(piece.edge)));
            }
            let mut corners = [[0usize; 2]; 2];
            let mut closings: [Vec<SheetUse>; 2] = [Vec::new(), Vec::new()];
            let mut folds: [Option<FoldAt>; 2] = [None, None];
            for k in 0..2 {
                let u = if k == 0 { piece.range.0 } else { piece.range.1 };
                // The side whose rim ends at an apex there, of this piece or of the trimmed piece beyond the joint: its
                // contact point is no place on the support at the joint.
                let fold = fold_at(traced, ends, i, k);
                folds[k] = fold;
                let at_apex = piece.apex.map(|a| a.side.index()).or(fold.map(|f| f.side));
                if let Some((at, boundary)) = self.rim_closing(i, piece, k, &rim_joints) {
                    corners[k] = at;
                    closings[k] = boundary;
                    continue;
                }
                if let (PieceEnd::Cap | PieceEnd::Section, Some(cap)) = (ends[i][k], &piece.caps[k]) {
                    corners[k] = [0, 1].map(|side| self.cap_corner(piece, cap, side, k));
                    closings[k] = self.cap_uses(i, cap, corners[k]);
                    if matches!(ends[i][k], PieceEnd::Section) {
                        joints.insert((i, k), closings[k][0].curve);
                        continue;
                    }
                    for (j, used) in closings[k].iter().enumerate() {
                        if matches!(self.curves[used.curve].kind, SheetCurveKind::Section) {
                            cap_sections.push(CapSection {
                                piece: i,
                                end: k,
                                side: usize::from(j != 0),
                                cross: used.curve,
                            });
                        }
                    }
                    continue;
                }
                let shared = match ends[i][k] {
                    PieceEnd::Joint(j, kj) => joints.get(&(j, kj)).map(|&curve| (curve, j, kj)),
                    PieceEnd::Open(_)
                    | PieceEnd::Mitre(..)
                    | PieceEnd::Cap
                    | PieceEnd::Section
                    | PieceEnd::RunOut(..)
                    | PieceEnd::Corner(_)
                    | PieceEnd::Around => None,
                };
                if let Some((curve, j, kj)) = shared {
                    // A joint between two starts or two ends reverses the shared Curve.
                    let same = k != kj;
                    let c = &self.curves[curve];
                    let (start, end) = (c.start.expect("a corner"), c.end.expect("a corner"));
                    corners[k] = if same { [start, end] } else { [end, start] };
                    for (side, &corner) in corners[k].iter().enumerate() {
                        if at_apex == Some(side) {
                            continue;
                        }
                        let other = if same { side } else { 1 - side };
                        let on_edge = !matches!(self.corners.corners[corner].on, CornerOn::Nothing);
                        let (a, b) = (piece.contact_at_end(side, k), traced[j].contact_at_end(other, kj));
                        // A side free on either piece lies beyond the end of the extension there, where the supports
                        // need not meet.
                        let free = self.beyond.contains(&(i, side)) || self.beyond.contains(&(j, other));
                        if a.0 != b.0 && !on_edge && !free && on_support(self.world, a) && on_support(self.world, b) {
                            return Err(unjoined(self.world, (piece, k), (&traced[j], kj)));
                        }
                    }
                    let t = [traced[j].range.0, traced[j].range.1][kj];
                    let shared_use = piece.shared_section(u, &traced[j], t, curve, same);
                    closings[k] = vec![shared_use.clone()];
                    // Separate Edges can carry independently fitted rolls even on the same supports.
                    let other = |side: usize| if same { side } else { 1 - side };
                    let same_supports = (0..2).all(|side| piece.supports[side] == traced[j].supports[other(side)]);
                    let changes = piece.edge != traced[j].edge
                        || !same_supports
                        || (0..2).any(|side| piece.rolls_on[side] != traced[j].rolls_on[other(side)]);
                    // Where the curve ends at an apex, that is the end of this piece on the side of the fold too.
                    let end_at = |side: usize| match fold {
                        Some(f) if f.side == side => (f.position, piece.contact_tolerance(side)),
                        _ => (piece.contact_point(side, u), piece.contact_tolerance(side)),
                    };
                    let widened =
                        changes.then(|| self.widen_to_blend(curve, piece, &shared_use.pcurve, (corners[k], end_at)));
                    if let Some(Ok(proof)) = widened {
                        closings[k][0].proven = Some(proof);
                    }
                    if let Some(Err(failure)) = widened {
                        if !matches!(failure, BlendError::ToleranceExceeded(..)) {
                            return Err(failure);
                        }
                        // The side of an apex touches no support there and overflows nothing.
                        let overflowed = (0..2)
                            .filter(|&side| at_apex != Some(side))
                            .find_map(|side| self.overflowed_at(piece, side, k).map(|e| (piece.edge, e)))
                            .or_else(|| {
                                let apex_there = at_apex.map(|side| if same { side } else { 1 - side });
                                (0..2).filter(|&side| apex_there != Some(side)).find_map(|side| {
                                    self.overflowed_at(&traced[j], side, kj).map(|e| (traced[j].edge, e))
                                })
                            });
                        return Err(match overflowed {
                            Some((edge, crossed)) => BlendError::Overflow(edge, crossed),
                            None => {
                                // When the guide changes over the same pair of supports, a single extra
                                // constraint on one section can separate otherwise matching rolls.
                                let mut cliffs = piece.rolls_on.into_iter().chain(traced[j].rolls_on).flatten();
                                if piece.edge != traced[j].edge
                                    && same_supports
                                    && let (Some(cliff), None) = (cliffs.next(), cliffs.next())
                                {
                                    self.rejected_cliff = Some(cliff);
                                }
                                unjoined(self.world, (piece, k), (&traced[j], kj))
                            }
                        });
                    }
                    if let Some(f) = fold {
                        // The shared curve ends at the apex on the side of the fold; below it the cross section of this
                        // piece runs on to its own contact point.
                        let apex = corners[k][f.side];
                        corners[k][f.side] = self.corners.add(
                            piece.contact_point(f.side, u),
                            piece.contact_tolerance(f.side),
                            CornerOn::Nothing,
                        );
                        let below = self.below_apex(piece, u, f, [apex, corners[k][f.side]]);
                        closings[k].insert(if f.side == 0 { 0 } else { 1 }, below);
                    }
                    continue;
                }
                for (side, corner) in corners[k].iter_mut().enumerate() {
                    let p = piece.contact_point(side, u);
                    let tol = piece.contact_tolerance(side);
                    let on = match ends[i][k] {
                        // At an apex the contact points of both pieces on the side of the fold lie inside their common
                        // support or beyond the axis: no change of support.
                        PieceEnd::Joint(..) if at_apex == Some(side) => CornerOn::Nothing,
                        PieceEnd::Joint(j, kj) => {
                            let other = if k != kj { side } else { 1 - side };
                            if self.beyond.contains(&(i, side)) || self.beyond.contains(&(j, other)) {
                                // Beyond the end of the extension on this side (a cap or a mitre on a part before):
                                // the corner of the free rims ends nothing on the body, and a change of support there
                                // splits no smooth edge.
                                CornerOn::Nothing
                            } else {
                                let (a, b) = (piece.contact_at_end(side, k), traced[j].contact_at_end(other, kj));
                                support_change(self.world, a, b, p, (tol, piece.radius))
                                    .ok_or_else(|| unjoined(self.world, (piece, k), (&traced[j], kj)))?
                            }
                        }
                        PieceEnd::Section => sections[&(i, k)].on[side],
                        // Where the cross section is an edge on a support, its contact point there lies inside it.
                        PieceEnd::RunOut(_, Some(far)) if far == side => CornerOn::Nothing,
                        PieceEnd::RunOut(v, _) => CornerOn::Vertex(v),
                        PieceEnd::Corner(c) if spheres[c].inherited.is_some() => {
                            let inherited = spheres[c].inherited.as_ref().expect("the corner has earlier rounds");
                            let on_a_round = inherited.faces.iter().find_map(|&f| {
                                let face = self.world.face(f);
                                let (uv, _) = face.surface().project(p, face.uv_box());
                                support_change(
                                    self.world,
                                    piece.contact_at_end(side, k),
                                    (f, uv),
                                    p,
                                    (tol, piece.radius),
                                )
                                .filter(|on| !matches!(on, CornerOn::Nothing))
                            });
                            match (on_a_round, &inherited.far) {
                                (Some(on), _) => on,
                                // Beside a standing ball a contact curve may end on its support, away from the round:
                                // where the ball touches the plane the edge lies on, two blends beside it meet there.
                                (None, FarEnd::Blends | FarEnd::Cut { .. }) => CornerOn::Nothing,
                                (None, FarEnd::Touch(_)) => return Err(BlendError::CornerFailed(spheres[c].vertex)),
                            }
                        }
                        PieceEnd::Open(_)
                        | PieceEnd::Mitre(..)
                        | PieceEnd::Cap
                        | PieceEnd::Corner(_)
                        | PieceEnd::Around => CornerOn::Nothing,
                    };
                    let at = match (on, ends[i][k]) {
                        (CornerOn::Vertex(v), _) => self.world.vertex(v).point(),
                        // The contact curves of the blends on a face end where the sphere touches it.
                        (_, PieceEnd::Corner(c)) => spheres[c]
                            .touch_on(piece.supports[side])
                            .ok_or(BlendError::CornerFailed(spheres[c].vertex))?,
                        (CornerOn::Edge(..) | CornerOn::Nothing, _) => p,
                    };
                    // A closing Edge can be close to the minimum length. Bound its fixed end by the
                    // actual contact and both lifted PCurves instead of adding the entire contact
                    // tolerance to the distance from the Vertex.
                    let bound = match (ends[i][k], &piece.contacts[side]) {
                        (PieceEnd::RunOut(_, Some(far)), Some(contact)) if side != far => {
                            let a = contact.on_support.eval(u);
                            let b = contact.on_blend.eval(u);
                            let support = self.world.face(piece.supports[side]).surface();
                            [p, support.eval(a.x, a.y), piece.blended.surface.eval(b.x, b.y)]
                                .into_iter()
                                .fold(tol, |bound, x| larger_tolerance(bound, at.dist(x)))
                        }
                        _ => tol + at.dist(p),
                    };
                    *corner = self.corners.add(at, bound, on);
                }
                if let PieceEnd::Joint(j, h) = ends[i][k]
                    && let Some((_, Some(ridge))) = piece.wall_at_joint(self.world, k, (&traced[j], h), self.along)
                {
                    let corner = self.add_extension(ridge);
                    self.inner.insert((i, corner));
                    self.inner.insert((j, corner));
                }
                let kind = match ends[i][k] {
                    PieceEnd::Joint(..) | PieceEnd::Corner(_) => SheetCurveKind::Cross,
                    PieceEnd::Section => SheetCurveKind::Section,
                    PieceEnd::Open(_) | PieceEnd::Mitre(..) | PieceEnd::Cap | PieceEnd::Around => SheetCurveKind::Free,
                    // The contact curves meet at the vertex: no cross curve closes the band there.
                    PieceEnd::RunOut(_, None) => continue,
                    // The cross curve from the vertex to the contact point on the support of `far`, an edge of the
                    // blend on that support.
                    PieceEnd::RunOut(_, Some(far)) => {
                        let curve = self.run_out_curve(piece, u, corners[k], far)?;
                        closings[k] = vec![SheetUse {
                            curve,
                            direction: Direction::Along,
                            pcurve: piece.blended.cross(u),
                            proven: None,
                        }];
                        continue;
                    }
                };
                let Some(f) = fold else {
                    let closing = self.closing(piece, u, corners[k], kind, sections.get(&(i, k)))?;
                    joints.insert((i, k), closing.curve);
                    closings[k] = vec![closing];
                    continue;
                };
                // Next to a trimmed piece the cross curve is split at the apex: the part from the contact point on the
                // other side up to the apex is shared with the trimmed piece, the part below it is free.
                let apex = self
                    .corners
                    .add(f.position, piece.contact_tolerance(f.side), CornerOn::Nothing);
                let mut upper = corners[k];
                upper[f.side] = apex;
                let other = piece.rim_place(1 - f.side, u);
                let places = if f.side == 0 { (f.v, other) } else { (other, f.v) };
                let curve = self.cross_part(piece, u, places, upper, kind);
                joints.insert((i, k), curve);
                let shared = SheetUse {
                    curve,
                    direction: Direction::Along,
                    pcurve: piece.blended.cross(u),
                    proven: None,
                };
                let below = self.below_apex(piece, u, f, [apex, corners[k][f.side]]);
                closings[k] = if f.side == 0 {
                    vec![below, shared]
                } else {
                    vec![shared, below]
                };
            }
            pieces.push(self.loop_of(
                traced,
                (i, piece),
                (ends[i], folds),
                [corners[0], corners[1]],
                closings,
                meets,
            )?);
        }
        Ok((pieces, joints, cap_sections))
    }

    /// B6, the meeting of the chains: the contact curves of different pieces on the same support intersected, every
    /// crossing inside the support and inside both ranges a corner of both (the strips overlap there, and the cut of
    /// the two sheets begins there), from the crossings of [`Builder::crossed`] over the ranges they had then. Per
    /// piece and side the meetings on its contact curve, with the end of the piece where the chains of both pieces
    /// end at the same vertex (a mitre, see [`mitre_extensions`]). Meetings at the ends of both ranges are joints and
    /// corners already. Where two contact curves lie on each other along a stretch that ends over the edge of one
    /// (`stretch_ends`), that curve gets a corner there, of no mitre: the stretch is the curve both share
    /// ([`Builder::shared_contact`]), and the other ends there at a joint of its own or at a corner like it. Not in an
    /// extension beyond the end of a chain, which a cap ends before it gets there or which only reaches over the rest.
    /// The caps in `caps` limit both sides of each crossing before their corners are identified. The second
    /// result says whether a crossing was excluded, so that rejecting the caps restores just those meetings.
    ///
    /// # Cost
    /// Per crossing up to four cap lookups, O(log(number of caps)), and a corner search per retained meeting.
    fn meets(
        &mut self,
        pieces: &[TracedPiece],
        ends: &[[PieceEnd; 2]],
        (crossed, stretch_ends): (&[Crossed], &[Crossed]),
        caps: &PieceCaps,
    ) -> (Meets, bool) {
        let mut clipped = false;
        // Both places must belong to the contacts that meet. At a cap point itself the meeting
        // still counts. Beyond it neither side of the crossing gets a corner.
        let mut retained = |c: &&Crossed| {
            let keep = c.at.iter().all(|&(i, side, t)| {
                [Comparison::Less, Comparison::Greater]
                    .into_iter()
                    .enumerate()
                    .all(|(k, outward)| {
                        caps.get(&(i, k))
                            .is_none_or(|cap| compare_parameters(t, cap.places[side]) != outward)
                    })
            });
            clipped |= !keep;
            keep
        };
        let mut out: Meets = BTreeMap::new();
        for c in stretch_ends.iter().filter(&mut retained) {
            let [first, second] = c.at;
            for ((p, side, t), partner) in [(first, second.0), (second, first.0)] {
                // At the end of the edge within the parameter resolution, with more of the range beyond it, still
                // counts: the other curve ends at its joint where this edge ends and its contact curve runs on.
                let (t0, t1) = pieces[p].edge_range(self.world);
                let over_edge =
                    compare_parameters(t, t0) != Comparison::Less && compare_parameters(t, t1) != Comparison::Greater;
                if over_edge && inside(pieces[p].range.0, pieces[p].range.1, t) {
                    let corner = self.corners.add(c.position, c.tol, CornerOn::Nothing);
                    out.entry((p, side)).or_default().push(Meeting {
                        t,
                        corner,
                        partner,
                        mitre: None,
                    });
                }
            }
        }
        for c in crossed.iter().filter(retained) {
            let [(i, si, t), (j, sj, s)] = c.at;
            if !c.retained_by(pieces, ends) {
                continue;
            }
            // Where the sphere of a corner at which both end touches their common face, their contact curves end, and
            // a fitted one may meet the other there a little off the end of its range.
            // Likewise at the pole of a blend between the two, on the circle of which, the pole stands for it, the
            // contact curves of its neighbours on that support end.
            let at_corner = (0..2).any(|k| {
                (0..2).any(|l| {
                    let same_corner = match (ends[i][k], ends[j][l]) {
                        (PieceEnd::Corner(x), PieceEnd::Corner(y)) => x == y,
                        (PieceEnd::Joint(x, _), PieceEnd::Joint(y, _)) => {
                            let between = &pieces[x];
                            x == y
                                && (0..2).any(|side| {
                                    between.supports[side] == pieces[i].supports[si] && between.contacts[side].is_none()
                                })
                        }
                        _ => false,
                    };
                    same_corner && {
                        let u = if k == 0 { pieces[i].range.0 } else { pieces[i].range.1 };
                        pieces[i]
                            .contact(si)
                            .curve
                            .eval(u)
                            .coincides(c.position, c.tol + LINEAR_RESOLUTION)
                    }
                })
            });
            if at_corner {
                continue;
            }
            let corner = self.corners.add(c.position, c.tol, CornerOn::Nothing);
            let own = |p: usize, k: usize| reaches_end(pieces, ends, p, k).then_some(k);
            out.entry((i, si)).or_default().push(Meeting {
                t,
                corner,
                partner: j,
                mitre: c.outward.and_then(|[k, _]| own(i, k)),
            });
            out.entry((j, sj)).or_default().push(Meeting {
                t: s,
                corner,
                partner: i,
                mitre: c.outward.and_then(|[_, k]| own(j, k)),
            });
        }
        (out, clipped)
    }

    /// A meeting on the rim belongs to both incoming intervals. Probe from
    /// each contact toward its chain, stopping at the next distinct station.
    /// The support can change at the very station that begins the mitre.
    fn held_at_rim(&mut self, pieces: &[TracedPiece], hit: &Crossed) -> Result<bool, BlendError> {
        let Some(outward) = hit.outward else { return Ok(false) };
        for ((i, side, t), k) in hit.at.into_iter().zip(outward) {
            let piece = &pieces[i];
            let contact = piece.contact(side);
            let (a, b) = piece.range;
            let inner = if k == 0 { b } else { a };
            let same = |u| {
                contact
                    .curve
                    .eval(u)
                    .coincides(hit.position, hit.tol + contact.tolerance())
            };
            let events = &self.contact_events((i, piece), side)?.all;
            let station = |u| {
                if k == 0 {
                    inside(t, inner, u)
                } else {
                    inside(inner, t, u)
                }
            };
            let next = if k == 0 {
                let first = events.partition_point(|c| compare_parameters(c.t1, t) != Comparison::Greater);
                events[first..]
                    .iter()
                    .flat_map(|x| [x.t0, x.t1])
                    .find(|&u| station(u) && !same(u))
            } else {
                let last = events.partition_point(|c| compare_parameters(c.t0, t) == Comparison::Less);
                events[..last]
                    .iter()
                    .rev()
                    .flat_map(|x| [x.t1, x.t0])
                    .find(|&u| station(u) && !same(u))
            }
            .unwrap_or(inner);
            let at = contact.on_support.eval((t + next) / 2.0);
            if !on_support(self.world, (piece.supports[side], at)) {
                return Ok(false);
            }
        }
        Ok(true)
    }

    /// The crossings of the contact curves of different pieces on the same support inside it (B6), over the ranges
    /// of the pieces as first traced (`ends` what lies at their ends).
    ///
    /// With the pairs of pieces whose contact curves lie on each other on a support (a full round, see
    /// [`Builder::shared_contact`]), the smaller index first.
    ///
    /// Only pairs whose boxes, each grown by the tolerance of its curve, meet are intersected: a crossing lies within
    /// the tolerance of both curves, so in both boxes. Two pieces joined at a joint meet there by construction (their
    /// contact curves on the support they share end at the same cross section), which is a corner of both already;
    /// their contact curves are intersected without it ([`beyond_joints`]). The contact curves are intersected in
    /// space, as [`FaceAlgorithmsFaceRef::crossings`] intersects a contact curve with the edges of its support, not in
    /// the parameter plane of the support. The pieces of one chain are intersected as well, because the strip of one
    /// chain can overlap itself (the round of all edges of a slot narrower than twice the radius).
    ///
    /// Last the ends of the stretches along which two contact curves lie on each other on a support, each on the curve
    /// that ends there, where it ends at a joint: the rim of a bore in an eye whose wall is twice the radius lies on
    /// the contact curve of the arc of the eye, and leaves it at the joint of that arc with the next edge.
    ///
    /// # Errors
    /// [`BlendError::IntersectionFailed`].
    ///
    /// # Cost
    /// The boxes of the spans of every contact curve with a partner on its support once; one intersection of curves
    /// per pair of contact curves on a common support whose boxes meet.
    fn crossed(&mut self, pieces: &[TracedPiece], ends: &[[PieceEnd; 2]]) -> Result<MeetingPlaces, BlendError> {
        // Per piece and side the box of its contact curve, the union of the boxes of its spans that the
        // intersection prepares anyway (kept by the curve), grown by its tolerance; built on first use.
        let mut boxes: Vec<[Option<Box3>; 2]> = vec![[None; 2]; pieces.len()];
        let mut box_of = |p: usize, s: usize, c: &ContactCurve| {
            *boxes[p][s].get_or_insert_with(|| {
                let (_, spans) = c.curve.span_boxes(pieces[p].range.0, pieces[p].range.1);
                spans
                    .iter()
                    .fold(Box3::empty(), |b, x| b.union(x))
                    .expanded(c.tolerance())
            })
        };
        let mut out = Vec::new();
        let mut overlapping = Vec::new();
        let mut stretch_ends = Vec::new();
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
                        if !box_of(i, si, ca).intersects(&box_of(j, sj, cb)) {
                            continue;
                        }
                        let tol = larger_tolerance(ca.tolerance(), cb.tolerance());
                        let Some((s0, s1)) = beyond_joints(pieces, ends, (i, si), (j, sj), tol) else {
                            continue;
                        };
                        let x = ca
                            .curve
                            .intersect_curve(&cb.curve, a.range.0, a.range.1, s0, s1, tol)
                            .map_err(|why| {
                                BlendError::IntersectionFailed(
                                    BlendCell::Blend(a.edge),
                                    super::SewPartner::Sheet(BlendCell::Blend(b.edge)),
                                    why,
                                )
                            })?;
                        let face = self.world.face(support);
                        // The two contact curves lie on each other: a full round, whose pieces share the curve between
                        // common corners ([`Builder::shared_contact`]); checked when the loops are built. Not where
                        // they do so off the support: the extensions of two edges of one line beyond the gap between
                        // them (the teeth of a comb) lie on each other outside the wall that ends at each tooth.
                        let on_support = |o: &CurveOverlap| {
                            face.classify(ca.on_support.eval((o.t0 + o.t1) / 2.0)) != Containment::Outside
                        };
                        let on_it: Vec<&CurveOverlap> = x.overlaps.iter().filter(|o| on_support(o)).collect();
                        if !on_it.is_empty() {
                            overlapping.push((i, j, support));
                        }
                        // Two rings lie on each other whole: a closed curve without corners, which both share.
                        let both_rings =
                            matches!(ends[i][0], PieceEnd::Around) && matches!(ends[j][0], PieceEnd::Around);
                        for o in on_it.into_iter().filter(|_| !both_rings) {
                            for (t, s) in [(o.t0, o.s0), (o.t1, o.s1)] {
                                // The end lies on the curve that ends there, known exactly from its joint.
                                let position = if inside(a.range.0, a.range.1, t) {
                                    cb.curve.eval(s)
                                } else {
                                    ca.curve.eval(t)
                                };
                                stretch_ends.push(Crossed {
                                    outward: None,
                                    at: [(i, si, t), (j, sj, s)],
                                    position,
                                    tol,
                                });
                            }
                        }
                        for p in x.points {
                            let place = face.classify(ca.on_support.eval(p.t));
                            if place == Containment::Outside {
                                continue;
                            }
                            let hit = Crossed {
                                at: [(i, si, p.t), (j, sj, p.s)],
                                position: p.position,
                                tol,
                                outward: Crossed::outward(pieces, ends, i, j, p.t),
                            };
                            if !hit.retained_by(pieces, ends) {
                                continue;
                            }
                            if matches!(place, Containment::Boundary(..))
                                && (p.contact == Contact::Tangential || !self.held_at_rim(pieces, &hit)?)
                            {
                                continue;
                            }
                            out.push(hit);
                        }
                    }
                }
            }
        }
        Ok((out, overlapping, stretch_ends))
    }

    /// The free part of the cross curve at u of a piece beside a trimmed one, at its joint with it: from the apex to
    /// the contact point of the piece on the side of the fold `fold`, between the corners `[apex, contact]`. It bounds
    /// the part of the piece beyond the cut with the blend beyond the trimmed piece, which goes ([`trimmed_folds`]).
    fn below_apex(&mut self, piece: &TracedPiece, u: f64, fold: FoldAt, [apex, contact]: [usize; 2]) -> SheetUse {
        let own = piece.rim_place(fold.side, u);
        let (places, corners) = if fold.side == 0 {
            ((own, fold.v), [contact, apex])
        } else {
            ((fold.v, own), [apex, contact])
        };
        SheetUse {
            curve: self.cross_part(piece, u, places, corners, SheetCurveKind::Free),
            direction: Direction::Along,
            pcurve: piece.blended.cross(u),
            proven: None,
        }
    }

    /// The boundary of the band from the left contact to the right. A chord lies in every
    /// plane through its ends. A curved section lies in the end plane when its centre does.
    /// Otherwise the boundary follows the intersection of that plane with the band.
    ///
    /// # Errors
    /// [`BlendError::IntersectionFailed`] if no cut connects the contacts.
    ///
    /// # Cost
    /// One cross section, or one intersection with a plane for an oblique cut.
    fn closing(
        &mut self,
        piece: &TracedPiece,
        u: f64,
        corners: [usize; 2],
        kind: SheetCurveKind,
        end: Option<&SectionEnd>,
    ) -> Result<SheetUse, BlendError> {
        let tol = larger_tolerance(piece.contact_tolerance(0), piece.contact_tolerance(1));
        let oblique = end.filter(|end| match &end.surface {
            EndSurface::Flat(plane) => {
                let frame = plane.frame();
                let gap = (piece.blended.centre_at(u) - frame.origin()).dot(frame.z());
                !self.chains[piece.chain].section.is_chord() && classify(gap, tol) != Comparison::Within
            }
            EndSurface::Ruled(_) => true,
        });
        let Some(end) = oblique else {
            return Ok(SheetUse {
                curve: self.cross_curve(piece, u, corners, kind),
                direction: Direction::Along,
                pcurve: piece.blended.cross(u),
                proven: None,
            });
        };
        let cut = end.cut(piece, [u; 2], tol)?;
        self.curves.push(SheetCurve::between(
            cut.curve,
            [(cut.t0, corners[0]), (cut.t1, corners[1])],
            cut.tol,
            kind,
        ));
        Ok(SheetUse {
            curve: self.curves.len() - 1,
            direction: Direction::Along,
            pcurve: cut.on_blend,
            proven: None,
        })
    }

    /// A cross curve of a piece at u from the left contact point to the right one (the apex on a side where the band
    /// ends there).
    fn cross_curve(&mut self, piece: &TracedPiece, u: f64, corners: [usize; 2], kind: SheetCurveKind) -> usize {
        self.cross_part(piece, u, (piece.rim_place(0, u), piece.rim_place(1, u)), corners, kind)
    }

    /// B4 at the caps: returns the meetings on the final contact ranges. The open ends of the pieces
    /// end at their cap edges ([`PieceCap::traced`]) where every open end
    /// has one; otherwise every end stays open, and the sheet reaches beyond all of them. An open end has its cap where
    /// the cap points of its edge at its vertex are known (`cap_ends`, per edge and vertex the end of the edge and the
    /// cap), or where it meets the open end of another piece there in a mitre (`mitre_ends`, [`PieceCap::mitred`]):
    /// the contact curves of both meet once on their common support, at X (`meets`, B6), and no contact curve of the
    /// sheet crosses another but at a mitre, whose strips the mitre would bound with its own. The cap points lie on
    /// the contact curves, which stay on their supports from the end of the chain up to those beyond it; the supports
    /// of the piece there carry the meeting, the cap edges run across its band, and beyond the end no contact
    /// curve of the piece meets that of another but the other piece of its mitre. A meeting on the rim
    /// belongs to the same table as one inside the Face. From a
    /// cap point in a vertex the contact curve runs along an edge that no other blend of the round rounds. A capped
    /// end becomes [`PieceEnd::Cap`], and the range of the piece ends at the farthest place of the cap
    /// ([`TracedPiece::end_at`]). Where the cap lies within the range, the contact curves stay as they were traced over
    /// the longer range, and so do their crossings with the boundaries of their supports; the segments take what lies
    /// within the range. Where it reaches beyond (a cap traced in the strip grown beyond the band), the contact curves
    /// are fitted over the range it reaches.
    ///
    /// The ends of one sheet are capped together. A free extension lets Faces grow and cut
    /// the sheet. An unpaired crease without a wall must close in a section before the Loops
    /// are built, so it leaves the other caps in force. Opposite caps must leave both contacts
    /// a positive length.
    ///
    /// # Errors
    /// Those of [`PieceCap::traced`] and of the crossings of the contact curves.
    ///
    /// # Cost
    /// Per such end the tracing of its cap edge and the fits of the contact curves of the piece.
    /// The meetings are assembled once, twice if the caps removed a crossing and are then rejected.
    fn capped_ends(
        &mut self,
        (cap_ends, mitre_ends, crease_mitres, supports): (&CapEnds, &MitreEnds, &CreaseMitres, &BTreeSet<FaceId>),
        (crossings, stretches, overlaps): (&[Crossed], &[Crossed], &mut Vec<Overlap>),
        traced: &mut Vec<TracedPiece>,
        ends: &mut Vec<[PieceEnd; 2]>,
    ) -> Result<Meets, BlendError> {
        let contacts = (crossings, stretches);
        let world = self.world;
        assert!(
            self.corners.corners.is_empty(),
            "the meetings supply the first corners of the sheet"
        );
        // A wall fixes its two contact ends independently of other pieces. A mitre instead needs
        // the meetings of the contacts that remain up to those walls.
        let walls = || {
            let mut walls = Vec::new();
            for (i, piece) in traced.iter().enumerate() {
                for (k, &end) in ends[i].iter().enumerate() {
                    let v = match end {
                        PieceEnd::Open(v) | PieceEnd::Mitre(_, _, v) => v,
                        _ => continue,
                    };
                    if !piece.has_cap_contacts() {
                        return None;
                    }
                    if matches!(end, PieceEnd::Mitre(..)) || mitre_ends.contains_key(&(piece.edge, v)) {
                        continue;
                    }
                    let Some((edge_end, cap)) = cap_ends.get(&(piece.edge, v)) else {
                        walls.push((i, k, v, None));
                        continue;
                    };
                    let own = *edge_end == k
                        && (0..2).all(|side| {
                            cap.points[side]
                                .edge()
                                .is_none_or(|x| world.edge(x).faces().any(|f| f.id() == piece.supports[side]))
                        });
                    // At a cap point in a vertex the contact curve runs along an edge of its support from there; where
                    // another blend of the round rounds that edge, the rim of the band is the cut of both blends, which
                    // ends on the face of the way where their cap edges meet: not built.
                    let along_another = (0..2).any(|side| {
                        let CapPointOn::Vertex(w) = cap.points[side].on else {
                            return false;
                        };
                        let support = world.face(piece.supports[side]);
                        world.vertex(w).edges().any(|x| {
                            x.id() != piece.edge
                                && support.lanes().any(|l| l.edge().id() == x.id())
                                && traced.iter().any(|p| p.edge == x.id())
                        })
                    });
                    if !own || along_another {
                        return None;
                    }
                    walls.push((i, k, v, Some(cap)));
                }
            }
            Some(walls)
        };
        let Some(walls) = walls() else {
            return Ok(self.meets(traced, ends, contacts, &PieceCaps::new()).0);
        };
        let mut found = PieceCaps::new();
        let mut sections = BTreeSet::new();
        for (i, k, v, wall) in walls {
            let piece = &traced[i];
            let Some(cap) = wall else {
                if !self.rim_caps((traced, ends), (i, k, v), &mut found)? {
                    let chain = &self.chains[piece.chain];
                    if chain.section.is_chord() || !ends_in_a_crease(world, piece.edge, v, chain.radius) {
                        return Ok(self.meets(traced, ends, contacts, &PieceCaps::new()).0);
                    }
                    sections.insert((i, k));
                }
                continue;
            };
            let e = world.edge(piece.edge);
            let end = if k == 0 { e.t0() } else { e.t1() };
            let blended = &piece.blended;
            let Some(cap) = PieceCap::traced(
                world,
                (piece.edge, &blended.surface, piece.band(), piece.width),
                (|uv| blended.place_of(uv, end).x, &piece.contact(0).curve),
                cap,
                k,
                self.along,
            )?
            else {
                return Ok(self.meets(traced, ends, contacts, &PieceCaps::new()).0);
            };
            found.insert((i, k), cap);
        }
        let (mut meets, clipped) = self.meets(traced, ends, contacts, &found);
        if let Some(mut candidate) = MitreCuts::at_meetings(world, traced, ends, mitre_ends, &meets)
            && self.close_caps(
                (mitre_ends, crease_mitres, supports),
                &meets,
                traced,
                &mut candidate,
                (found, &sections),
            )?
        {
            candidate.apply(traced, ends, &mut meets, &mut self.crossings, overlaps);
            return Ok(meets);
        }
        if !clipped {
            return Ok(meets);
        }
        // The sheet stays open as a whole. Its first corners are the meetings, now over the full ranges.
        self.corners.corners.clear();
        Ok(self.meets(traced, ends, contacts, &PieceCaps::new()).0)
    }

    /// Completes the wall caps with mitres and validates them together. On false no piece has been shortened.
    ///
    /// # Errors
    /// Those of tracing the mitres, intersecting the contacts and fitting the pieces at their ends.
    fn close_caps(
        &mut self,
        (mitre_ends, crease_mitres, supports): (&MitreEnds, &CreaseMitres, &BTreeSet<FaceId>),
        meets: &Meets,
        traced: &mut [TracedPiece],
        cuts: &mut MitreCuts,
        (mut found, sections): (PieceCaps, &BTreeSet<(usize, usize)>),
    ) -> Result<bool, BlendError> {
        let ends = &mut cuts.ends;
        let world = self.world;
        // Whether the place t of the contact curve `side` of the piece `p` lies beyond the place where a mitre of that
        // piece begins on it, towards the end of that mitre: there the curve is cut away with the rest of the piece,
        // and what it meets bounds nothing (the rounds of a ring of four arcs reach so far beyond their mitres at a
        // large radius that the continuations of opposite ones touch).
        let cut_away = |p: usize, side: usize, t: f64| {
            meets.get(&(p, side)).is_some_and(|list| {
                list.iter().any(|m| match m.mitre {
                    Some(0) => compare_parameters(t, m.t) == Comparison::Less,
                    Some(_) => compare_parameters(t, m.t) == Comparison::Greater,
                    None => false,
                })
            })
        };
        for (i, piece) in traced.iter().enumerate() {
            if cuts.gone[i] {
                continue;
            }
            for (k, &end_k) in ends[i].iter().enumerate() {
                // The vertex, the end of the chain along the piece, and the part of its blend it meets in a mitre
                // across a crease, whose chain ends at the crossing of the crease.
                let (v, end, across) = match end_k {
                    PieceEnd::Open(v) => {
                        let e = world.edge(piece.edge);
                        (v, if k == 0 { e.t0() } else { e.t1() }, None)
                    }
                    PieceEnd::Mitre(j, l, v) => match crease_mitres.get(&(i, k)) {
                        Some(mitre) => (v, mitre.at, Some((j, l))),
                        None => return Ok(false),
                    },
                    PieceEnd::Joint(..)
                    | PieceEnd::Cap
                    | PieceEnd::Section
                    | PieceEnd::Corner(_)
                    | PieceEnd::RunOut(..)
                    | PieceEnd::Around => continue,
                };
                let inwards = if k == 0 { Comparison::Greater } else { Comparison::Less };
                // The other piece of a mitre at the vertex: its chain ends there as well, with the way of the other
                // side of both known; across a crease the part it names.
                let peer = mitre_ends.get(&(piece.edge, v));
                let partner = across.or_else(|| {
                    let &other = peer?;
                    traced.iter().enumerate().find_map(|(j, q)| {
                        if cuts.gone[j] || q.edge != other {
                            return None;
                        }
                        let l = ends[j].iter().position(|e| matches!(e, PieceEnd::Open(w) if *w == v))?;
                        Some((j, l))
                    })
                });
                let met_beyond = (0..2).any(|side| {
                    meets.get(&(i, side)).is_some_and(|list| {
                        list.iter().any(|m| {
                            partner.is_none_or(|(j, _)| m.partner != j)
                                && compare_parameters(m.t, end) != inwards
                                && !cut_away(i, side, m.t)
                        })
                    })
                });
                if met_beyond {
                    return Ok(false);
                }
                if found.contains_key(&(i, k)) || sections.contains(&(i, k)) {
                    continue;
                }
                // A contact crossing another away from a mitre can cut the band before its cap.
                // Capping requires that no such crossing survives inside the pieces.
                let crossing = || {
                    meets
                        .iter()
                        .any(|(&(p, side), list)| list.iter().any(|m| m.mitre.is_none() && !cut_away(p, side, m.t)))
                };
                // Both the intervening roll at a crease and two runs at a Vertex can share a support.
                let sides;
                let (own, other) = if let Some((j, l)) = across {
                    let (Some(own), Some(other)) = (crease_mitres.get(&(i, k)), crease_mitres.get(&(j, l))) else {
                        return Ok(false);
                    };
                    if crossing() {
                        return Ok(false);
                    }
                    (&own.side, &other.side)
                } else if let Some((j, l)) = partner {
                    let q = &traced[j];
                    if crossing() || !piece.has_cap_contacts() || !q.has_cap_contacts() {
                        return Ok(false);
                    }
                    // The meeting belongs to the actual supports of these pieces.
                    if let Some(creases) = piece.creases_to(world, q, v) {
                        let Some(contacts) = CreaseContacts::between(world, piece, q, creases)? else {
                            return Ok(false);
                        };
                        let pair = [(i, piece, k), (j, q, l)];
                        let caps = match contacts.shared() {
                            Some(points) => PieceCap::mitred_across(pair, points)?,
                            None => match contacts.section_owner() {
                                Some(own) => PieceCap::mitred_at_section(pair, contacts.per_piece(), own)?,
                                None => None,
                            },
                        };
                        let Some([at_i, at_j]) = caps else {
                            return Ok(false);
                        };
                        found.insert((i, k), at_i);
                        found.insert((j, l), at_j);
                        continue;
                    }
                    let side = |p: &TracedPiece, end, other: &TracedPiece| {
                        let mut shared = (0..2).filter(|&s| other.supports.contains(&p.supports[s]));
                        let common = shared.next()?;
                        if shared.next().is_some() {
                            return None;
                        }
                        p.mitre_side(
                            world,
                            &self.chains[p.chain],
                            self.along,
                            (end, other.edge),
                            other,
                            common,
                        )
                        .filter(|s| s.outer.faces.iter().skip(1).all(|f| !supports.contains(f)))
                    };
                    let (Some(left), Some(right)) = (side(piece, k, q), side(q, l, piece)) else {
                        return Ok(false);
                    };
                    sides = (left, right);
                    (&sides.0, &sides.1)
                } else {
                    return Ok(false);
                };
                let (j, l) = partner.expect("a mitre from a common support has the other piece");
                // X: the one meeting of their contact curves on the common support, where the mitre begins (B6).
                // Where they meet more than once, the blends cut each other between those meetings as well, and the
                // mitre is not their only cut.
                let with = |p: usize, side: usize, q: usize| -> Vec<&Meeting> {
                    meets
                        .get(&(p, side))
                        .map_or_else(Vec::new, |list| list.iter().filter(|m| m.partner == q).collect())
                };
                let (Some(meeting), 1, 1) = (
                    with(i, own.common, j).first().copied().filter(|m| m.mitre == Some(k)),
                    with(i, own.common, j).len(),
                    with(j, other.common, i).len(),
                ) else {
                    return Ok(false);
                };
                let corner = &self.corners.corners[meeting.corner];
                // The contact curve of the other side up to where a mitre at the other end of the piece begins on it:
                // beyond, that mitre cuts it away.
                let outer_range = |p: usize, end: usize, side: usize| {
                    let (mut lo, mut hi) = traced[p].side_range(side);
                    for m in meets.get(&(p, side)).into_iter().flatten() {
                        match m.mitre {
                            Some(0) if end == 1 => {
                                lo =
                                    larger_exact(lo, m.t, "the start of a range and a limit inside it; a tie keeps it");
                            }
                            Some(1) if end == 0 => {
                                hi = smaller_exact(hi, m.t, "the end of a range and a limit inside it; a tie keeps it");
                            }
                            Some(_) | None => {}
                        }
                    }
                    (lo, hi)
                };
                let pair = [
                    MitreEnd {
                        index: i,
                        piece,
                        k,
                        common: own.common,
                        outer: &own.outer,
                        outer_range: outer_range(i, k, 1 - own.common),
                    },
                    MitreEnd {
                        index: j,
                        piece: &traced[j],
                        k: l,
                        common: other.common,
                        outer: &other.outer,
                        outer_range: outer_range(j, l, 1 - other.common),
                    },
                ];
                let Some([at_i, at_j]) = PieceCap::mitred(world, pair, (corner.position, corner.tol), self.along)?
                else {
                    return Ok(false);
                };
                found.insert((i, k), at_i);
                found.insert((j, l), at_j);
            }
        }
        for (&(i, k), cap) in &found {
            let piece = &traced[i];
            let e = world.edge(piece.edge);
            let end = if k == 0 { e.t0() } else { e.t1() };
            // A cap point is a point of the contact curve of its side: a ball elsewhere that touches both surfaces
            // belongs to another blend between them. And the cap edge runs across the band of the piece, between its
            // contact curves: a cut of the face with the blend beside the band closes no wedge of the piece.
            let on_contacts = (0..2).all(|side| {
                let point = &cap.points[side];
                if matches!(point.on, CapPointOn::Joint(_)) {
                    return [piece.range.0, piece.range.1]
                        .into_iter()
                        .enumerate()
                        .any(|(l, u)| matches!(ends[i][l], PieceEnd::Joint(..)) && cap.rim_end_at(u) == Some(side));
                }
                piece.has_contact_at(side, cap.places[side])
                    && piece
                        .contact_point(side, cap.places[side])
                        .coincides(point.position, point.tol + piece.contact_tolerance(side) + cap.tol)
            });
            if !on_contacts
                || cap
                    .samples()
                    .any(|(uv, x)| piece.locate(uv, x, cap.tol) == PiecePlace::Outside)
            {
                return Ok(false);
            }
            // Only a crossing on the retained part of this contact can cut it off before its cap.
            // On a thin oblique slice the opposite cap can remove even the section at the chain Vertex.
            let caps = [0, 1].map(|l| found.get(&(i, l)));
            let outwards = if k == 0 { Comparison::Less } else { Comparison::Greater };
            for side in 0..2 {
                let place = cap.places[side];
                if compare_parameters(place, end) != outwards {
                    continue;
                }
                let limits = ContactEnds::of(caps, side);
                let (a, b) = limits.over(piece.range);
                if compare_parameters(a, b) != Comparison::Less {
                    return Ok(false);
                }
                let (lo, hi) = if k == 0 { (place, end) } else { (end, place) };
                let crossings = self.contact_crossings((i, piece), side)?;
                if crossings
                    .iter()
                    .any(|c| inside(lo, hi, c.t0) && limits.retains(piece.contact(side), piece.range, c))
                {
                    return Ok(false);
                }
            }
        }
        // A cap lies within its piece. Between the caps of both ends of a piece each contact curve keeps a length, and
        // the two caps do not cross: caps that cross end the piece before it begins there, and the band is what lies
        // before both. Towards an end that is no cap, a cap ends before the cross section of that end.
        for (&(i, k), cap) in &found {
            let piece = &traced[i];
            let other = found.get(&(i, 1 - k));
            if k == 1 && other.is_some() {
                continue;
            }
            if !piece.room_for_cap(cap, k, other, ends[i][1 - k])? {
                return Ok(false);
            }
        }
        // Each piece ends at the reach of its caps, once for both ends.
        let mut ranges: BTreeMap<usize, (f64, f64)> = BTreeMap::new();
        for ((i, k), cap) in found {
            let range = ranges.entry(i).or_insert(traced[i].range);
            if k == 0 {
                range.0 = cap.reach;
            } else {
                range.1 = cap.reach;
            }
            traced[i].caps[k] = Some(cap);
            if !matches!(ends[i][k], PieceEnd::Joint(..)) {
                ends[i][k] = PieceEnd::Cap;
            }
        }
        for (i, range) in ranges {
            traced[i].end_at(range)?;
        }
        Ok(true)
    }

    /// The corner of the cap point of `side` of the cap `cap` of a piece at its end `k` (0 at the start of its range,
    /// 1 at its end): on the edge of the cap point, enclosing the end of the contact curve of that side and the end of
    /// the cap edge there. A cap point on the continuation of its edge behind the vertex is the far end of that
    /// continuation as a curve of the sheet ([`Builder::add_extension`]).
    fn cap_corner(&mut self, piece: &TracedPiece, cap: &PieceCap, side: usize, k: usize) -> usize {
        let point = &cap.points[side];
        let (lo, hi) = piece.side_range(side);
        let contact_end = piece.contact_point(side, if k == 0 { lo } else { hi });
        let segment = if side == 0 {
            &cap.segments[0]
        } else {
            &cap.segments[cap.segments.len() - 1]
        };
        let cap_end = segment.curve.eval(segment.ends()[side]);
        let tol = point.corner_tolerance((contact_end, piece.contact_tolerance(side)), (cap_end, cap.tol));
        if matches!(segment.against, CapAgainst::Beyond(_)) {
            // The exit splits the wall. The other end lies on the foot of a new Face or on a free rim.
            return self.corners.add(point.position, tol, CornerOn::Nothing);
        }
        match &point.on {
            // Behind the vertex the face beyond the edge grows along its continuation up to the cap point.
            CapPointOn::Continued(edge, s, c) => self.add_extension(Pierced {
                edge: *edge,
                s_v: c.s_v,
                s: *s,
                curve: c.curve.clone(),
                beyond_data: c.beyond_data.clone(),
                position: point.position,
                tol,
                on: CornerOn::Nothing,
            }),
            CapPointOn::Edge(edge, t) => self.corners.add(point.position, tol, CornerOn::Edge(*edge, *t)),
            CapPointOn::Vertex(w) => self.corners.add(point.position, tol, CornerOn::Vertex(*w)),
            // Outside the support and outside the body, where the cap meets the contact curve beyond its exit.
            CapPointOn::Joint(_) => unreachable!("a shared section supplies its own corner"),
            CapPointOn::Over(..) | CapPointOn::Interior => self.corners.add(point.position, tol, CornerOn::Nothing),
        }
    }

    /// The cap edges of `cap` of the piece `index` as curves of the sheet ([`SheetCurveKind::Cap`]) from the corner of
    /// the left cap point over corners at the joints to that of the right one (`corners`, left and right), and their
    /// uses from left to right. The corner of a joint lies on its edge and encloses the ends of both cap edges there;
    /// that of a joint at a mitre lies on nothing. A mitre is one curve of both its pieces ([`SheetCurveKind::Mitre`]),
    /// made by the first and used by the second.
    fn cap_uses(&mut self, index: usize, cap: &PieceCap, corners: [usize; 2]) -> Vec<SheetUse> {
        let mut stops = vec![corners[0]];
        for (j, joint) in cap.joints.iter().enumerate() {
            let [before, after] = [&cap.segments[j], &cap.segments[j + 1]];
            let gap = larger_exact(
                joint.position.dist(before.curve.eval(before.ends()[1])),
                joint.position.dist(after.curve.eval(after.ends()[0])),
                "distances of the cap edges that end at a joint from it, the larger of which it encloses; a tie \
                 changes nothing",
            );
            let tol = larger_tolerance(joint.tol, larger_tolerance(before.tol, after.tol)) + gap;
            let corner = match (&joint.seam, joint.on_edge) {
                // The two Faces of the turn grow along the continuation of the Edge between them up to the cap: a
                // continuation that ends inside the piece, a link of the paths of both.
                (Some(CapSeam::Continued(edge, s, c)), _) => {
                    let corner = self.add_extension(Pierced {
                        edge: *edge,
                        s_v: c.s_v,
                        s: *s,
                        curve: c.curve.clone(),
                        beyond_data: c.beyond_data.clone(),
                        position: joint.position,
                        tol,
                        on: CornerOn::Nothing,
                    });
                    self.inner.insert((index, corner));
                    corner
                }
                (Some(CapSeam::Cut(cut)), _) => self.add_seam(cut, joint.position, tol),
                (None, Some((edge, t))) => {
                    let on = CornerOn::on_edge(self.world.edge(edge), t);
                    self.corners.add(joint.position, tol, on)
                }
                (None, None) => self.corners.add(joint.position, tol, CornerOn::Nothing),
            };
            stops.push(corner);
        }
        stops.push(corners[1]);
        let mut uses = Vec::with_capacity(cap.segments.len());
        for (j, segment) in cap.segments.iter().enumerate() {
            let (left, right) = (stops[j], stops[j + 1]);
            let [start, end] = if segment.forward { [left, right] } else { [right, left] };
            let (kind, shared) = match segment.against {
                CapAgainst::Section => (SheetCurveKind::Section, None),
                CapAgainst::Rim(direction) => (SheetCurveKind::Rim(direction), None),
                CapAgainst::Face(face) => (
                    SheetCurveKind::Cap(face, segment.on_face.clone().expect("a wall carries its cut")),
                    None,
                ),
                CapAgainst::Piece(other) => (SheetCurveKind::Mitre, Some([index.min(other), index.max(other)])),
                CapAgainst::Beyond(_) => {
                    let side = usize::from(j != 0);
                    let kind = match cap.points[side].on {
                        CapPointOn::Continued(..) => SheetCurveKind::Section,
                        CapPointOn::Over(_) => SheetCurveKind::Free,
                        _ => unreachable!("a cut past its exit ends on a continuation of the last Edge walked"),
                    };
                    (kind, None)
                }
                CapAgainst::Edge(edge) => (SheetCurveKind::OnEdge(edge), None),
            };
            // The mitre is one curve of both pieces, made by the first of them, between the same corners.
            let known = shared.and_then(|pair| self.mitres.get(&(pair, [start, end])).copied());
            let curve = match known {
                Some(curve) => curve,
                None => {
                    self.curves.push(SheetCurve {
                        curve: segment.curve.clone(),
                        t0: segment.t0,
                        t1: segment.t1,
                        start: Some(start),
                        end: Some(end),
                        tol: segment.tol,
                        kind,
                        beyond_data: None,
                    });
                    if let Some(pair) = shared {
                        self.mitres.insert((pair, [start, end]), self.curves.len() - 1);
                    }
                    self.curves.len() - 1
                }
            };
            uses.push(SheetUse {
                curve,
                direction: if segment.forward {
                    Direction::Along
                } else {
                    Direction::Against
                },
                pcurve: segment.on_blend.clone(),
                proven: None,
            });
        }
        uses
    }

    /// The cross curve of a piece at u where it runs out with one contact curve on its edge
    /// ([`PieceEnd::RunOut`]): from the corner at the vertex to the contact point of the side `far`, on the support of
    /// that side ([`SheetCurveKind::RunOut`]) with the curve of the feet of its points there
    /// ([`GeometricAlgorithmsCurve::pcurve_on`]). The arc of the cross section leaves that support by at most the
    /// tolerance of the edge at the vertex, where its other end lies on the edge; its tolerance is that of the contact
    /// curves or its distance from its feet, measured at [`RUN_OUT_CURVE_SAMPLES`] places, plus the deviation of the
    /// fit of the curve of the feet, whichever is larger.
    ///
    /// # Errors
    /// [`BlendError::IntersectionFailed`] where the curve on the support cannot be fitted.
    ///
    /// # Cost
    /// The fit of the curve on the support and as many evaluations of both as the samples.
    fn run_out_curve(
        &mut self,
        piece: &TracedPiece,
        u: f64,
        corners: [usize; 2],
        far: usize,
    ) -> Result<usize, BlendError> {
        let (v0, v1) = (piece.rim_place(0, u), piece.rim_place(1, u));
        let curve = piece.blended.cross_curve(u);
        let support = self.world.face(piece.supports[far]);
        let failed = |why| {
            BlendError::IntersectionFailed(BlendCell::Blend(piece.edge), super::SewPartner::Face(support.id()), why)
        };
        let (lo, hi) = (
            smaller_exact(v0, v1, "the places of both contact points on one cross section"),
            larger_exact(v0, v1, "the places of both contact points on one cross section"),
        );
        let (pcurve, deviation) = curve.pcurve_on(support.surface(), lo, hi, false).map_err(failed)?;
        let off = largest_exact(
            part_bounds(lo, hi, RUN_OUT_CURVE_SAMPLES - 1).map(|t| {
                let at = pcurve.eval(t);
                curve.eval(t).dist(support.surface().eval(at.x, at.y))
            }),
            0.0,
            "distances of a curve from its feet, the largest of which bounds it; a tie changes nothing",
        );
        self.curves.push(SheetCurve {
            curve,
            t0: v0,
            t1: v1,
            start: Some(corners[0]),
            end: Some(corners[1]),
            tol: larger_tolerance(
                larger_tolerance(piece.contact_tolerance(0), piece.contact_tolerance(1)),
                off + deviation,
            ),
            kind: SheetCurveKind::RunOut(piece.supports[far], pcurve),
            beyond_data: None,
        });
        Ok(self.curves.len() - 1)
    }

    /// The part of the cross curve of a piece at u over the places [v0, v1] on its cross section, between the corners
    /// `corners`, with the tolerance of the contact curves.
    fn cross_part(
        &mut self,
        piece: &TracedPiece,
        u: f64,
        (v0, v1): (f64, f64),
        corners: [usize; 2],
        kind: SheetCurveKind,
    ) -> usize {
        self.curves.push(SheetCurve::between(
            piece.blended.cross_curve(u),
            [(v0, corners[0]), (v1, corners[1])],
            larger_tolerance(piece.contact_tolerance(0), piece.contact_tolerance(1)),
            kind,
        ));
        self.curves.len() - 1
    }

    /// Widens the tolerance of the cross curve `curve`, built on the blend of the piece before a joint, to the distance
    /// of the blend of `piece` from it along `pcurve`, the cross curve on that blend in the parameter of `curve`: the
    /// edge between the two blends will have both curves as its lanes.
    ///
    /// Where the supports change at a joint the two blends are different balls. They meet at the cross curve only
    /// within the gap their corners take into their tolerance ([`on_edge_within`]), and the gap lies in the cross curve
    /// too, not only in its ends: the rule of the tolerance model that whatever two curves are unified into carries
    /// their distance. The gap is measured along the cross curve, not derived from the gap at the corners. Where the
    /// supports stay the same, both blends are one ball, and their cross sections meet within the accuracy of their
    /// fits, which the tolerance of the contact curves carries.
    ///
    /// The blends may lie farther apart than the largest local tolerance at this joint.
    /// Then the sheet would be open there. A joint whose contact point lies
    /// off its support ([`support_change`]) is such a case where the balls of different supports part: a round of
    /// r = 21 on a rounded swept profile, its cross curve up to 4.1 off the blend of the next edge.
    ///
    /// The corners too. The corners at the ends of the cross curve were placed by the piece before, at its
    /// contact points; the contact curves of `piece` end at u off them by the same gap, and so does `pcurve`, the
    /// second lane of the edge, whose ends lie on the blend of `piece` where the cross curve of the piece before ends
    /// in its own parameter, not at the contact points of `piece`. Each corner takes the end of the contact curve of
    /// `piece` on its side and the end of `pcurve` there into its tolerance ([`Corners::enclose`]), as the cross curve
    /// takes the blend: the vertex of the corner holds the ends of every lane of its edges. One rule at three places,
    /// that whatever two curves are unified into carries their distance: the gap of a contact point at a smooth edge in
    /// its corner ([`on_edge_within`], [`Corners::add`]), the second blend in the cross curve, and the second contact
    /// curve and the second lane in the corners of that curve; the first is the corner of one piece, the two others are
    /// what a second piece adds to a joint, here. `corners` are the corners at the ends of the cross curve on the sides
    /// of `piece` (left, right), `end_at` the end of `piece` on a side there with its tolerance: its contact point, or
    /// the apex where the curve ends at one.
    ///
    /// Returns the proof of `pcurve` on the blend of `piece` ([`SheetCurve::widen_to_surface`]).
    ///
    /// # Errors
    /// [`BlendError::ToleranceExceeded`] where the second lane or a corner cannot be enclosed.
    /// [`BlendError::UnverifiedBoundary`] if the interval estimate is inconclusive.
    ///
    /// # Cost
    /// One interval verification per joint and an evaluation per contact Curve and end of `pcurve`.
    fn widen_to_blend(
        &mut self,
        curve: usize,
        piece: &TracedPiece,
        pcurve: &PCurve,
        (corners, end_at): ([usize; 2], impl Fn(usize) -> (Vec3, f64)),
    ) -> Result<Proof, BlendError> {
        let c = &mut self.curves[curve];
        let proof = c.widen_to_surface(BlendCell::Blend(piece.edge), &piece.blended.surface, pcurve)?;
        // The ends of the second lane, at the corners where the cross curve starts and ends: points of the blend of
        // `piece`, exact on it.
        let lane_ends = [(c.start, c.t0), (c.end, c.t1)].map(|(corner, t)| {
            (
                corner.expect("a shared cross curve ends at the corners the piece before placed"),
                (pcurve.eval_on(&piece.blended.surface, t), 0.0),
            )
        });
        let contact_ends = [0, 1].map(|side| (corners[side], end_at(side)));
        for (corner, (at, tol)) in lane_ends.into_iter().chain(contact_ends) {
            let enclosed = self.corners.enclose(corner, at, tol);
            if exceeds_local_tolerance(enclosed) {
                return Err(BlendError::ToleranceExceeded(at, enclosed));
            }
        }
        Ok(proof)
    }

    /// The sharp edge over which the contact curve `side` of `piece` has left its support at the end `k` of its range
    /// (0 the start, 1 the end): where the contact point there lies off the support, the crossing of the boundary of
    /// the support nearest to that end, if its edge is sharp; none where the contact point lies on the support, the
    /// crossing is smooth (a change of support), or the crossings fail.
    ///
    /// At a joint whose blends do not meet ([`Builder::widen_to_blend`]) the part off the support is an overflow
    /// that has no resolution: a notch continues each blend on the continuation of its support, and the
    /// continuations of two different supports part beyond the edges they overflow. A round of r = 21 on a rounded
    /// swept profile overflows on both sides of a joint, over the convex edges at the plane and at the cylinder the
    /// pieces roll on, into the same face beyond, and the two notches lie up to 4.1 apart at the joint. The failure
    /// then names the overflow ([`BlendError::Overflow`]), not a change of support.
    ///
    /// # Cost
    /// The crossings of the contact curve with the loops of its support.
    fn overflowed_at(&self, piece: &TracedPiece, side: usize, k: usize) -> Option<EdgeId> {
        let at_end = piece.contact_at_end(side, k);
        if on_support(self.world, at_end) {
            return None;
        }
        let (support, contact) = (piece.supports[side], piece.contacts[side].as_ref()?);
        let u = if k == 0 { piece.range.0 } else { piece.range.1 };
        let tol = contact.tolerance();
        let crossings = self
            .world
            .face(support)
            .crossings(&contact.curve, &contact.on_support, piece.range.0, piece.range.1, tol)
            .ok()?;
        let nearest = crossings.iter().min_by(|a, b| {
            compare_exact(
                (a.t0 - u).abs(),
                (b.t0 - u).abs(),
                "distances in u from the end, the nearest of which is the crossing; a tie keeps the first",
            )
        })?;
        let crossed = self.crossed_edge(piece, side, nearest);
        (!crossed.is_smooth()).then(|| crossed.id())
    }

    /// The corner where a contact curve meets the boundary of its support at the parameter `t`, from the first lane
    /// it meets there: a vertex at an end of the edge of the lane, otherwise a place inside the edge.
    fn crossing_corner(&mut self, support: FaceId, contact: &ContactCurve, crossing: &Crossing, at_end: bool) -> usize {
        let (position, tol, on) = Self::crossing_site(self.world.face(support), contact, crossing, at_end);
        self.corners.add(position, tol, on)
    }

    /// The position, tolerance and carrier at one end of a boundary crossing of the contact.
    /// Both a closing Curve and a split of a contact use the same Vertex at this event.
    fn crossing_site(
        face: FaceRef<'_>,
        contact: &ContactCurve,
        crossing: &Crossing,
        at_end: bool,
    ) -> (Vec3, f64, CornerOn) {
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
        let tol = larger_tolerance(contact.deviation, edge.tolerance());
        let on = CornerOn::on_edge(edge, s);
        let at = match on {
            CornerOn::Vertex(v) => face.world().vertex(v).point(),
            _ => position,
        };
        (at, tol + at.dist(position), on)
    }

    /// The segments of the contact curve `side` of a piece between the corners at its ends: split at every crossing
    /// with the boundary of its support, each `Contact` inside, `OnEdge` where it lies along an edge, `Off` outside.
    /// Checks the overflows and the ends of the chain, those of `piece_ends` that are open: an end beyond the edge is
    /// not always one, the piece before a change of support in the extension ends at a joint there; that joint is the
    /// open end of the side where the extension ends there on that side ([`Builder::ends_before`]). At an end joined
    /// to a piece trimmed at its apex (`folds`), the contact curve on the support of the fold meets that of the blend
    /// beyond the trimmed piece (B6): the cut of the two blends begins there, and the contact curve beyond it up to the
    /// joint is free ([`trimmed_folds`]).
    ///
    /// # Errors
    /// Those of the crossings, overflows, changes and caps on the way; [`BlendUnsupported::Fold`] where the contact
    /// curve beside a trimmed piece does not meet that of the blend beyond it.
    #[allow(
        clippy::too_many_lines,
        reason = "the walk along the crossings of one contact curve with its decisions at each"
    )]
    fn segments(
        &mut self,
        others: &[TracedPiece],
        (index, piece): (usize, &TracedPiece),
        side: usize,
        (piece_ends, folds): ([PieceEnd; 2], [Option<FoldAt>; 2]),
        ends: [usize; 2],
        meets: &[Meeting],
    ) -> Result<Vec<Segment>, BlendError> {
        let support = piece.supports[side];
        let contact = piece.contact(side);
        let (a, b) = piece.side_range(side);
        // Where the extension beyond the end of the chain ends on this side on this part, before its last part, the
        // joint there is the open end of this side.
        let joined = piece_ends;
        let mut piece_ends = piece_ends;
        if let Some(&(k, v)) = self.ends_before.get(&(index, side)) {
            piece_ends[k] = PieceEnd::Open(v);
        }
        if self.beyond.contains(&(index, side)) {
            return Ok(vec![Segment {
                t0: a,
                t1: b,
                start: ends[0],
                end: ends[1],
                kind: SheetCurveKind::Free,
                on_edge: None,
            }]);
        }
        if let Some(edge) = piece.rolls_on[side] {
            return self.cliff_segments(meets, (index, piece), side, edge, ends, piece_ends);
        }
        let face = self.world.face(support);
        let mut crossings = self.contact_crossings((index, piece), side)?;
        let limits = piece.contact_ends(side);
        if piece.caps.iter().any(Option::is_some) {
            crossings.retain(|c| limits.retains(contact, piece.range, c));
        }
        let e = self.world.edge(piece.edge);
        let (t0, t1) = piece.edge_range(self.world);
        // Where the contact curve runs along an edge of its support from the end of the chain out to the end of the
        // range, it has left the support at the end of the chain ([`left_along_edge`]).
        let along_beyond = [0, 1].map(|k| {
            matches!(piece_ends[k], PieceEnd::Open(_))
                .then(|| left_along_edge(&mut crossings, (a, b), if k == 0 { t0 } else { t1 }, k))
                .flatten()
        });
        let chain = &self.chains[piece.chain];
        // Per extended end the meeting with the contact curve of the other blend of a mitre at its vertex nearest to
        // the end of the chain, where the mitre begins, if the contact curve does not cross the boundary of its
        // support beyond it, or runs outside the strip of the other blend there: beyond the meeting the sheet lies
        // beyond the mitre and goes, its contact curve is one free rim up to the end of the range, whatever it meets
        // farther out (the foot of a boss on a box whose rim lies within the extension). Where the contact curve runs
        // into the strip of the other blend beyond the meeting and leaves its support there (the top face of a cube at
        // a corner), B4 holds as it is: its segment up to that crossing bounds the support. Where the blends of a mitre
        // run along a common support that reaches on beyond the vertex (the floor around a boss whose base edges are
        // rounded, beyond a corner of the boss), their contact curves on it cross inside it and stay on it: the mitre
        // begins at that crossing (B6), and nothing else ends them.
        let mitre = |k: usize| -> Option<&Meeting> {
            let continues = match piece_ends[k] {
                PieceEnd::Open(_) | PieceEnd::Mitre(..) => true,
                PieceEnd::Joint(q, _) => others[q].edge == piece.edge,
                PieceEnd::Cap | PieceEnd::Section | PieceEnd::RunOut(..) | PieceEnd::Corner(_) | PieceEnd::Around => {
                    false
                }
            };
            if !continues {
                return None;
            }
            let end = if k == 0 { t0 } else { t1 };
            let m = Meeting::nearest(meets, piece.range, k, end)?;
            // The next place beyond the meeting, where the contact curve meets the boundary of its support or the
            // contact curve of another blend, or the end of the range; a place within the parameter resolution of the
            // meeting lies at it, not beyond it.
            let outwards = if k == 0 { Comparison::Less } else { Comparison::Greater };
            let outward = |t: f64| compare_parameters(t, m.t) == outwards;
            let next = crossings
                .iter()
                .filter(|c| crosses_within(c, (a, b)))
                .map(|c| if k == 0 { c.t1 } else { c.t0 })
                .chain(meets.iter().map(|x| x.t))
                .filter(|&t| outward(t) && inside(a, b, t))
                .chain([if k == 0 { a } else { b }])
                .min_by(|p, q| {
                    compare_exact(
                        (p - m.t).abs(),
                        (q - m.t).abs(),
                        "distances in u from the meeting, the nearest of which is the next place; a tie is the same \
                         place",
                    )
                })
                .unwrap_or(if k == 0 { a } else { b });
            let leaves = crossings
                .iter()
                .any(|c| crosses_within(c, (a, b)) && outward(if k == 0 { c.t1 } else { c.t0 }));
            let beyond = contact.curve.eval((m.t + next) / 2.0);
            (!leaves || !in_strip(self.world, &others[m.partner], support, beyond)).then_some(m)
        };
        let mitres = [mitre(0), mitre(1)];
        // Per end joined to a trimmed piece on the support of its fold: the meeting with the contact curve of the blend
        // beyond the trimmed piece nearest to the end, where the cut of both blends begins. The parts of an edge split
        // at changes of support meet as one blend.
        let mut cuts: [Option<&Meeting>; 2] = [None, None];
        for (k, fold) in folds.iter().enumerate() {
            let Some(f) = fold.filter(|f| f.side == side) else {
                continue;
            };
            let end = if k == 0 { a } else { b };
            let beyond = others[f.beyond].edge;
            let nearest = meets
                .iter()
                .filter(|m| others[m.partner].edge == beyond && inside(a, b, m.t))
                .min_by(|p, q| {
                    compare_exact(
                        (p.t - end).abs(),
                        (q.t - end).abs(),
                        "distances in u from the joint, the nearest of which begins the cut; a tie keeps the first",
                    )
                });
            let Some(m) = nearest else {
                return Err(BlendError::Unsupported(BlendUnsupported::Fold(others[f.trimmed].edge)));
            };
            cuts[k] = Some(m);
        }
        // Per extended end that is no mitre, where the continuation of an edge of the support at the vertex ends the
        // contact curve on the stretch of it that holds the end of the chain, if the contact curve meets the boundary
        // of its support again farther out (the round of a riser whose extension runs on over the low face beyond
        // the cap and leaves it at its far edge): what lies beyond is beyond the cap, and its crossings make no
        // corners. Where nothing lies farther out the continuation is sought on the last segment below.
        let mut capped: [Option<(f64, usize)>; 2] = [None, None];
        // Per end whether the cap lies on a stretch of the contact curve along an edge of its support, or at the start
        // of such a stretch: the segment beyond is free.
        let mut capped_along = [false; 2];
        for k in 0..2 {
            let PieceEnd::Open(v) = piece_ends[k] else {
                continue;
            };
            if mitres[k].is_some() {
                continue;
            }
            let end = if k == 0 { t0 } else { t1 };
            // Where the contact curve runs along an edge of its support past the end of the chain, the continuation of
            // the edge at the vertex ends it on that edge: the side of a block flush with the side of the plate below
            // it, the round of the block's corner as wide as what an earlier round of the same radius leaves of that
            // side. The contact curve lies on the edge of the earlier round from the top of the block down to the
            // bottom of the plate, and the plate keeps its side below the continuation of its top edge. Without an end
            // there, the whole side counted as the strip and took the plate with it.
            //
            // Where the run begins inside the chain, the continuation meets the contact curve right where the run
            // begins, through the vertex there: the wall of a window on one cylinder with the wall of the outer rim
            // beyond a neck, the round of a rib beside the window as wide as the rib. The contact curve runs along the
            // rim up to that vertex, and the continuation of the edge of the window crosses the neck to it.
            let chain_range = Range::new(t0, t1);
            let run = crossings.iter().find(|c| {
                !c.in_a_point()
                    && (chain_range.holds(if k == 0 { c.t0 } else { c.t1 }) == Placement::Within
                        || (compare_parameters(c.t0, end) == Comparison::Less
                            && compare_parameters(c.t1, end) == Comparison::Greater))
            });
            if let Some(run) = run {
                // Up to the place before the run on the side of the end of the chain.
                let before = crossings
                    .iter()
                    .filter(|c| !std::ptr::eq(*c, run))
                    .map(|c| if k == 0 { c.t1 } else { c.t0 })
                    .filter(|&t| {
                        compare_parameters(t, if k == 0 { run.t0 } else { run.t1 })
                            == if k == 0 { Comparison::Less } else { Comparison::Greater }
                    });
                let (from, to) = if k == 0 {
                    let lo = before.fold(a, |lo, t| {
                        larger_exact(lo, t, "parameters on one contact curve, the last of which before the run bounds the search; a tie changes nothing")
                    });
                    (
                        smaller_exact(
                            lo,
                            run.t0,
                            "the start of the search and of the run; a tie changes nothing",
                        ),
                        run.t1,
                    )
                } else {
                    let hi = before.fold(b, |hi, t| {
                        smaller_exact(hi, t, "parameters on one contact curve, the first of which beyond the run bounds the search; a tie changes nothing")
                    });
                    (
                        run.t0,
                        larger_exact(
                            hi,
                            run.t1,
                            "the end of the search and of the run; a tie changes nothing",
                        ),
                    )
                };
                if let Some(found) = self.continuation_along((index, piece), side, v, k, run, (from, to))? {
                    capped[k] = Some(found);
                    capped_along[k] = true;
                    continue;
                }
            }
            // Beyond the end of the chain by more than the parameter resolution; within it, at the end.
            let outwards = if k == 0 { Comparison::Less } else { Comparison::Greater };
            let outward = |t: f64| compare_parameters(t, end) == outwards;
            // The contact curve of another blend that meets this one beyond the end of the chain bounds the stretch: a
            // mitre or a notch between the blends decides there, and a continuation nearer than that caps the blend
            // before it (the rim of a slot in a plate whose outer rim is rounded too, the contact curves meeting beyond
            // the wall that ends the slot).
            let places = crossings
                .iter()
                .filter(|c| crosses_within(c, (a, b)))
                .map(|c| (c.t0, c.t1))
                .chain(
                    meets
                        .iter()
                        .filter(|m| inside(a, b, m.t) && outward(m.t))
                        .map(|m| (m.t, m.t)),
                );
            // The stretch of the contact curve that holds the end of the chain: between the last place that ends at
            // or before it (within the parameter resolution, at it) and the first that begins beyond it.
            let (mut lo, mut hi) = (a, b);
            for (c0, c1) in places {
                match compare_parameters(c1, end) {
                    Comparison::Less | Comparison::Within => {
                        lo = larger_exact(
                            lo,
                            c1,
                            "parameters on one contact curve, the last of which before the end bounds the stretch; \
                             a tie changes nothing",
                        );
                    }
                    Comparison::Greater => {}
                }
                match compare_parameters(c0, end) {
                    Comparison::Greater => {
                        hi = smaller_exact(
                            hi,
                            c0,
                            "parameters on one contact curve, the first of which beyond the end bounds the stretch; \
                             a tie changes nothing",
                        );
                    }
                    Comparison::Less | Comparison::Within => {}
                }
            }
            // Where the contact curve meets that of the other blend of a mitre at this vertex, the mitre begins, and
            // what lies on the side of the middle of the chain bounds the support: only beyond the meeting can a
            // continuation end the curve. The edge of the other blend, itself the edge at the vertex, is continued
            // along its own curve and may come back over the support: at a kink of 8.7° between a convex and a concave
            // arc the continuation of the convex one crosses the contact curve of the concave one 9 mm before the
            // meeting, inside the part of the support that stays. As the cap of that curve it left the contact curve of
            // the other blend ending in the support (`Unclosed`).
            let nearest_mitre = Meeting::nearest(meets, piece.range, k, end);
            if let Some(m) = nearest_mitre {
                if k == 0 {
                    hi = smaller_exact(
                        hi,
                        m.t,
                        "parameters on one contact curve, the inner of which bounds the stretch; a tie changes nothing",
                    );
                } else {
                    lo = larger_exact(
                        lo,
                        m.t,
                        "parameters on one contact curve, the inner of which bounds the stretch; a tie changes nothing",
                    );
                }
            }
            let outermost = if k == 0 { lo } else { hi };
            let range_end = if k == 0 { a } else { b };
            if same_parameter(outermost, range_end) {
                continue;
            }
            match compare_parameters(lo, hi) {
                Comparison::Less => {}
                // A stretch not longer than the parameter resolution is a sliver (`is_sliver`), which no
                // continuation crosses strictly inside.
                Comparison::Within | Comparison::Greater => continue,
            }
            if face.classify(contact.on_support.eval((lo + hi) / 2.0)) != Containment::Inside {
                continue;
            }
            capped[k] = self.continuation((index, piece), side, v, k, (lo, hi))?;
        }
        // Per extended end that is no mitre and no cap by a continuation, where the contact curve has left its support
        // for good: at the first crossing at or beyond the end of the chain that leaves it, or at the end if it lies
        // off the support there, also where it comes back onto the support only farther out. The face beyond that
        // crossing caps the blend; farther out the contact curve may run over the same support again (two arms of a
        // plate side by side whose ends lie on one line, the round of the end of one reaching over the other), but no
        // ball of this blend touches anything there, and its segments stay one.
        let left: [Option<f64>; 2] = std::array::from_fn(|k| {
            let PieceEnd::Open(v) = piece_ends[k] else {
                return None;
            };
            if mitres[k].is_some() || capped[k].is_some() {
                return None;
            }
            if along_beyond[k].is_some() {
                return along_beyond[k];
            }
            let end = if k == 0 { t0 } else { t1 };
            let inwards = if k == 0 { Comparison::Greater } else { Comparison::Less };
            // Only a meeting before the contact curve leaves decides: one farther out, where it comes back onto the
            // support, concerns no ball of this blend. The foot of a boss on a plate beside a rib, with the edges of
            // the rib against the boss rounded as well: the contact curve on the boss leaves across the edge at the
            // vertex and comes back beyond the rib, where it meets the contact curve of the far edge of the rib.
            let leaving = if k == 0 {
                Transition::Entering
            } else {
                Transition::Leaving
            };
            let leaves_at = {
                let mut out = crossings
                    .iter()
                    .filter(|c| crosses_within(c, (a, b)) && c.kind == leaving)
                    .map(|c| if k == 0 { c.t0 } else { c.t1 })
                    .filter(|&t| compare_parameters(t, end) != inwards);
                if k == 0 { out.next_back() } else { out.next() }
            };
            if meets.iter().any(|m| {
                inside(a, b, m.t)
                    && compare_parameters(m.t, end) != inwards
                    && leaves_at.is_none_or(|at| compare_parameters(m.t, at) == inwards)
            }) {
                return None;
            }
            let mut places: Vec<&Crossing> = crossings
                .iter()
                .filter(|c| crosses_within(c, (a, b)))
                .filter(|c| compare_parameters(if k == 0 { c.t0 } else { c.t1 }, end) != inwards)
                .collect();
            // With one place, its transition tells the side at the end without a classification. Where the curve,
            // followed outwards, comes onto the support there (strictly beyond the end; within the parameter
            // resolution of the end, the end lies on the boundary), it left the support before the end of the chain.
            // If it left across an edge through the vertex (an edge that leans back from the vertex, the rim of a bore
            // that cuts the chain there), the face beyond that edge caps the blend at the vertex, and the place lies
            // farther out. Otherwise nothing lies farther out to leave aside; where it
            // left across an edge away from the vertex, the end is decided on the last segment below.
            if let [single] = places[..] {
                let (onto, at, outwards) = if k == 0 {
                    (Transition::Leaving, single.t1, Comparison::Less)
                } else {
                    (Transition::Entering, single.t0, Comparison::Greater)
                };
                if single.kind != onto || compare_parameters(at, end) != outwards {
                    return None;
                }
                // The crossings ascend along the curve: the nearest one inside the end is the first beyond it for the
                // start of the chain, the last before it for its end.
                let mut before = crossings
                    .iter()
                    .filter(|c| crosses_within(c, (a, b)))
                    .filter(|c| compare_parameters(if k == 0 { c.t0 } else { c.t1 }, end) == inwards);
                let last = if k == 0 { before.next() } else { before.next_back() };
                let through_v = last.is_some_and(|c| self.crossed_edge(piece, side, c).vertices().any(|w| w.id() == v));
                return through_v.then_some(end);
            }
            if places.is_empty() {
                return None;
            }
            // The end of the chain as this piece sees it: on a part of the extension that lies beyond the end of the
            // chain, the end of its range towards the chain, where its contact curve begins.
            let at_end = clamp_exact(
                end,
                a,
                b,
                "parameters of one edge: the end of the chain held to the range of the piece",
            );
            if face.classify(contact.on_support.eval(at_end)) == Containment::Outside {
                // Off its support over the whole of its edge, the contact curve only comes onto the support beyond the
                // end of the chain (a curved band narrower than the round, whose end is the edge rounded): it ends
                // where it leaves the support across an edge of a face at the vertex.
                let (t0_edge, t1_edge) = piece.edge_range(self.world);
                let off_along_edge = crossings
                    .iter()
                    .filter(|c| crosses_within(c, (a, b)))
                    .all(|c| Range::new(t0_edge, t1_edge).holds(c.t0) != Placement::Within);
                let at_v: BTreeSet<FaceId> = self.world.vertex(v).faces().map(|f| f.id()).collect();
                let ordered: Vec<&&Crossing> = if k == 0 {
                    places.iter().rev().collect()
                } else {
                    places.iter().collect()
                };
                let leaves = if k == 0 {
                    Transition::Entering
                } else {
                    Transition::Leaving
                };
                let far_side = ordered.into_iter().find(|c| {
                    c.kind == leaves
                        && self
                            .crossed_edge(piece, side, c)
                            .faces()
                            .any(|f| f.id() != support && at_v.contains(&f.id()))
                });
                return match (off_along_edge, far_side) {
                    (true, Some(c)) => Some(if k == 0 { c.t0 } else { c.t1 }),
                    _ => Some(end),
                };
            }
            if k == 0 {
                places.reverse();
            }
            let leaving = if k == 0 {
                Transition::Entering
            } else {
                Transition::Leaving
            };
            places
                .iter()
                .find(|c| c.kind == leaving)
                .map(|c| if k == 0 { c.t0 } else { c.t1 })
        });
        // Beyond a mitre, a cut beside a trimmed piece or a cap by more than the parameter resolution; within it, at
        // the mitre, the cut or the cap.
        let beyond = |c0: f64, c1: f64| {
            mitres[0].is_some_and(|m| compare_parameters(c1, m.t) == Comparison::Less)
                || mitres[1].is_some_and(|m| compare_parameters(c0, m.t) == Comparison::Greater)
                || cuts[0].is_some_and(|m| compare_parameters(c1, m.t) == Comparison::Less)
                || cuts[1].is_some_and(|m| compare_parameters(c0, m.t) == Comparison::Greater)
                || capped[0].is_some_and(|(t, _)| compare_parameters(c1, t) == Comparison::Less)
                || capped[1].is_some_and(|(t, _)| compare_parameters(c0, t) == Comparison::Greater)
                || left[0].is_some_and(|t| compare_parameters(c1, t) == Comparison::Less)
                || left[1].is_some_and(|t| compare_parameters(c0, t) == Comparison::Greater)
        };
        // The places where the contact curve leaves its support over an edge square to the chain.
        let mut notched_at: Vec<f64> = Vec::new();
        // Per place: its range on the contact curve, its corners, and the crossing it comes from (none for a meeting
        // with the contact curve of another blend, B6). A meeting beyond an end cut back to its cross section lies
        // off the piece.
        // A contact curve of another blend on one circle meets this one on the run along the edge: an end of its range
        // beyond its chain, which bounds nothing on the edge.
        let on_a_capped_run = |t: f64| {
            (0..2).any(|k| {
                capped_along[k]
                    && crossings.iter().any(|c| {
                        !c.in_a_point()
                            && inside(c.t0, c.t1, t)
                            && capped[k].is_some_and(|(cap, _)| {
                                compare_parameters(cap, c.t0) != Comparison::Less
                                    && compare_parameters(cap, c.t1) != Comparison::Greater
                            })
                    })
            })
        };
        // A meeting at the corner of an end of the contact curve is that end (the meeting where a mitre caps it).
        let mut places: Vec<(f64, f64, usize, usize, Option<&Crossing>)> = meets
            .iter()
            .filter(|m| !ends.contains(&m.corner))
            .filter(|m| inside(a, b, m.t) && !beyond(m.t, m.t) && !on_a_capped_run(m.t))
            .map(|m| (m.t, m.t, m.corner, m.corner, None))
            .collect();
        for crossing in &crossings {
            // A run along an edge up to a joint of the chain or to a cap point is a place of this piece: a ball stands
            // at that end of the range, the blend beyond the joint goes on along the boundary, and the corner of the
            // joint or the cap point is its far end. At an open end of the range beyond the end of the chain no ball
            // stands ([`left_along_edge`]).
            let to_joint = !crossing.in_a_point()
                && [(crossing.t0, a, 0), (crossing.t1, b, 1)].iter().any(|&(t, end, k)| {
                    same_parameter(t, end) && matches!(piece_ends[k], PieceEnd::Joint(..) | PieceEnd::Cap)
                });
            // The stretch along an edge that a cap ends: it may run on to the end of the range beyond the cap.
            let held = |k: usize| {
                capped[k]
                    .filter(|&(t, _)| capped_along[k] && !crossing.in_a_point() && inside(crossing.t0, crossing.t1, t))
            };
            let capped_run = held(0).is_some() || held(1).is_some();
            if (!crosses_within(crossing, (a, b)) && !to_joint && !capped_run) || beyond(crossing.t0, crossing.t1) {
                continue;
            }
            let crossed = self.crossed_edge(piece, side, crossing);
            let caps = || {
                let lane_t = crossing.lanes[0].lane_t0;
                match support_beyond(self.world, chain, piece, side, crossing, lane_t) {
                    Some(beyond) => caps_beyond_end(self.world, piece, side, crossing, (crossing.t0, lane_t), beyond),
                    None => Ok(false),
                }
            };
            let along = compare_exact(
                crossing.t1,
                crossing.t0,
                "the ends of the place of a crossing, equal by construction for a hit in a point",
            ) == Ordering::Greater;
            // A contact curve along an edge stops at it and changes no support: the strip fills its support up to the
            // edge (a tab rounded from both ends with half its length, the second round along the first).
            if !along && crossed.is_smooth() && !caps()? {
                return Err(BlendError::Unsupported(BlendUnsupported::Support(
                    piece.edge,
                    crossed.id(),
                )));
            }
            // A crossing at an end of the edge within the parameter resolution, or beyond it, lies at the end of the
            // chain.
            let beyond_edge = match (compare_parameters(crossing.t1, t0), compare_parameters(crossing.t0, t1)) {
                (Comparison::Less | Comparison::Within, _) | (_, Comparison::Within | Comparison::Greater) => true,
                (Comparison::Greater, Comparison::Less) => false,
            };
            let at_chain_end = self.is_at_chain_end(piece, chain, crossed) || beyond_edge;
            // No ball reaches beyond such an edge either, whatever its convexity. A touch of the boundary is no
            // overflow: the contact curve stays on its support, and the touch is a corner of it on the edge it touches.
            // Behind an overflowed edge of the opposite convexity the face grows, also along the edges leaving its
            // vertices in the strip.
            if !along && crossing.kind != Transition::Touching {
                let place = self.crossed_rim_place((piece, side), crossing, crossed);
                self.overflow(piece, chain, (crossed, place), at_chain_end)?;
                self.grow_beyond((index, piece), side, crossed)?;
                let entry = overflowed(self.options, chain, crossed, OverflowPlace::of(at_chain_end, false));
                if rolls_along(entry) && place != RimPlace::InStrip {
                    notched_at.push(crossing.t0);
                }
            }
            let (c0, first) = match held(0) {
                Some(place) => place,
                None => (crossing.t0, self.crossing_corner(support, contact, crossing, false)),
            };
            let (c1, last) = match held(1) {
                Some(place) => place,
                None if along => (crossing.t1, self.crossing_corner(support, contact, crossing, true)),
                None => (crossing.t1, first),
            };
            places.push((c0, c1, first, last, Some(crossing)));
        }
        // The beginning and end of an interval on an Edge are already
        // stations. A second occurrence as a contact meeting could otherwise
        // move the walk back to the start of an interval it just traversed.
        let incidences: BTreeSet<_> = places
            .iter()
            .filter(|p| p.4.is_some())
            .flat_map(|p| [p.2, p.3])
            .collect();
        places.retain(|p| p.4.is_some() || !incidences.contains(&p.2));
        places.sort_by(|p, q| {
            compare_exact(
                p.0,
                q.0,
                "parameters along one contact curve, sorted exactly: a tolerance would not be transitive",
            )
        });
        let mut out = Vec::new();
        let mut from = (a, ends[0]);
        for &(c0, c1, first, last, crossing) in &places {
            // The corners decide whether two places are one, the parameters only their order.
            let after = compare_exact(
                c0,
                from.0,
                "places along one contact curve in their order, whose corners decide whether they are one",
            ) == Ordering::Greater;
            if after && first != from.1 {
                out.push(self.inside_or_off(face, contact, from, (c0, first)));
            }
            let along = compare_exact(
                c1,
                c0,
                "the ends of the place of a crossing, equal by construction for a hit in a point",
            ) == Ordering::Greater;
            if let Some(crossing) = crossing
                && along
                && first != last
            {
                // A contact can follow several Edges through their common Vertices. Each Edge
                // contributes its own Curve, parameter map and pair of corners to the sheet.
                let mut start = (c0, first);
                let mut spans = crossing.runs().copied();
                let mut span = spans.next().unwrap_or(crossing.lanes[0]);
                for next in spans {
                    if compare_parameters(span.t1, start.0) != Comparison::Greater
                        || compare_parameters(span.t1, c1) != Comparison::Less
                    {
                        let edge = face.lane_at(span.lane).edge();
                        return Err(BlendError::Unsupported(BlendUnsupported::Overflow(
                            piece.edge,
                            edge.id(),
                        )));
                    }
                    let end = self.contact_vertex(face, piece, contact, span, next)?;
                    out.push(self.along_edge(face, piece, contact, span, start, end)?);
                    (span, start) = (next, end);
                }
                out.push(self.along_edge(face, piece, contact, span, start, (c1, last))?);
            }
            from = (c1, last);
        }
        let open = compare_exact(
            b,
            from.0,
            "the end of the range against the last place, which lies inside the range by more than the parameter \
             resolution (`crosses_within`), or is its start",
        ) == Ordering::Greater;
        if open {
            out.push(self.inside_or_off(face, contact, from, (b, ends[1])));
        }
        // The stretches beyond the place where the contact curve left its support for good lie off it, whatever the
        // support does there.
        let last = out.len().saturating_sub(1);
        for (k, at) in [(0, 0), (1, last)] {
            if left[k].is_some()
                && let Some(s) = out.get_mut(at)
                && matches!(s.kind, SheetCurveKind::Contact(..))
            {
                s.kind = SheetCurveKind::Off(support, contact.on_support.clone());
            }
        }
        // A contact curve outside its support beside the edge itself without a crossing where it left (it never lay
        // on the support there): the strip overflows the edge of the support between the blended edge and it. Asked
        // only of a support that holds the blended edge.
        let holds_edge = e.lane_in(support).is_some();
        for segment in &out {
            let unbounded = same_parameter(segment.t0, a) || same_parameter(segment.t1, b);
            // An overlap of the segment with the edge not longer than the parameter resolution is a sliver
            // (`is_sliver`), with no strip beside the edge of its own.
            let over_edge = Range::new(segment.t0, segment.t1).overlap(Range::new(t0, t1));
            let Some(over_edge) = over_edge else {
                continue;
            };
            if !holds_edge || !matches!(segment.kind, SheetCurveKind::Off(..)) || !unbounded {
                continue;
            }
            if let Some(crossed) = self.strip_crossing(piece, side, (over_edge.lo() + over_edge.hi()) / 2.0)? {
                let crossed = self.world.edge(crossed);
                let at_chain_end = self.is_at_chain_end(piece, chain, crossed);
                // Beyond a crossing over an edge outside the strip the contact curve has left its support in a notch
                // ([`RimPlace`]): the edge the strip crosses beside it (the foot of the wall below a step square to
                // the chain, the near side of a boss) only grows the face behind it, as in library part 00046776.
                let notched = notched_at
                    .iter()
                    .any(|&t| same_parameter(t, segment.t0) || same_parameter(t, segment.t1));
                if !notched {
                    let place = self.strip_rim_place(piece, crossed);
                    self.overflow(piece, chain, (crossed, place), at_chain_end)?;
                }
                self.grow_beyond((index, piece), side, crossed)?;
            }
        }
        for (k, (mitre, &piece_end)) in mitres.iter().zip(piece_ends.iter()).enumerate() {
            let at = if k == 0 { 0 } else { out.len().saturating_sub(1) };
            if cuts[k].is_some() {
                // Beyond the cut with the blend beyond the trimmed piece: the segment from the meeting to the joint
                // is free. No mitre: each blend keeps the side away from the edge of the other ([`trimmed_folds`]).
                out[at].kind = SheetCurveKind::Free;
                continue;
            }
            if let Some(m) = mitre {
                // A joint and a meeting can share a corner even with different
                // fitted parameters. Only a distinct interval beyond it is free.
                if m.corner != ends[k] {
                    out[at].kind = SheetCurveKind::Free;
                }
                continue;
            }
            if capped_along[k] {
                // Beyond the cap on the edge the contact curve touches nothing of the piece that stays. The run itself
                // begins or ends at the end of the range where nothing lies beyond it.
                let (t, _) = capped[k].expect("a cap along an edge is a cap");
                let beyond_cap = if k == 0 {
                    compare_parameters(out[at].t0, t) == Comparison::Less
                } else {
                    compare_parameters(out[at].t1, t) == Comparison::Greater
                };
                if beyond_cap {
                    out[at].kind = SheetCurveKind::Free;
                }
                continue;
            }
            let end = if k == 0 { out.first() } else { out.last() };
            let PieceEnd::Open(v) = piece_end else {
                continue;
            };
            let found = match capped[k] {
                Some(found) => found,
                None => {
                    if !end.is_some_and(|s| matches!(s.kind, SheetCurveKind::Contact(..))) {
                        continue;
                    }
                    // The contact curve stays on its support beyond the end of the chain: the continuation of the
                    // edge of the support at the vertex ends it there (Beyond), and the face beyond that edge grows
                    // up to the sheet.
                    // Bounded where the continuation of the edge comes back to the edge itself, or where the
                    // surface ends: whether the end at the cross section closes the blend instead is decided by the
                    // fallback.
                    let bounded = self
                        .bounded
                        .get(&(piece.edge, k))
                        .map(|&limit| BlendError::CannotExtend(ExtendTarget::Edge(piece.edge), limit));
                    match self.continuation((index, piece), side, v, k, (out[at].t0, out[at].t1))? {
                        Some(found) => found,
                        None => {
                            // The fallback at the cross section takes the end of the chain itself, not the end of
                            // an extension that ends before its last part.
                            if matches!(joined[k], PieceEnd::Open(_)) {
                                self.uncapped = Some((index, k));
                            }
                            // Where the continuation of the edge at the vertex reaches less far than the sheet, its
                            // end is why nothing caps the blend, not a missing cap.
                            let short = self.short_of(index, side, k);
                            return Err(bounded.unwrap_or(match short {
                                Some((x, why)) => BlendError::CannotExtend(ExtendTarget::Edge(x), why),
                                None => BlendError::NoCap(v),
                            }));
                        }
                    }
                }
            };
            let (t, corner) = found;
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
        for segment in &mut out {
            self.lay_on_edge(face, piece, contact, &crossings, segment);
        }
        Ok(out)
    }

    /// The segments of the contact curve `side` of a piece whose ball rolls along the cliff edge `edge` there, between
    /// the corners `ends` at the ends of its range: `OnEdge` where the contact point lies on the edge, split at every
    /// vertex of the edge inside the range, and `Free` beyond such a vertex, where the contact point runs on along the
    /// continuation of the curve of the edge. The piece reaches beyond a vertex where the cliff lies at the end of its
    /// chain: the round of the rim of a wall lower than the radius rolls along the foot of the wall over the whole
    /// edge, and its extension beyond the ends of the chain borders nothing; the end faces cut it there, from the
    /// corner at the vertex at the foot to the corner where the other contact curve leaves its support. The corners at
    /// the ends of the range lie on the edge where the contact point does, on nothing beyond a vertex. The vertex is
    /// found on the contact curve by projecting it there, since the projection onto the edge is clamped to its range.
    ///
    /// The edge is split as well where another blend meets it: where a contact curve of another piece on the same
    /// support crosses it, the two blends meet there, and where the continuation of
    /// the edge of the support at an open end of the chain reaches it, the face beyond caps the blend. A corner of the
    /// sheet stays on the edge there, and the segment beyond that cap is `Free`: the rim of a boss rolled along the
    /// edge of a step ends at the side wall of the step, not at the end of the edge.
    ///
    /// # Errors
    /// [`BlendError::IntersectionFailed`] if the continuation fails,
    /// [`BlendError::Unclosed`] if the meeting and Edge have incompatible corners.
    ///
    /// # Cost
    /// One projection per Vertex, meeting and segment. One continuation per open end.
    fn cliff_segments(
        &mut self,
        meets: &[Meeting],
        (index, piece): (usize, &TracedPiece),
        side: usize,
        edge: EdgeId,
        ends: [usize; 2],
        piece_ends: [PieceEnd; 2],
    ) -> Result<Vec<Segment>, BlendError> {
        let contact = piece.contact(side);
        let (a, b) = piece.range;
        let e = self.world.edge(edge);
        let tol = contact.tolerance();
        // The vertices of the edge the contact curve passes inside the range, with their corners, in the order of u.
        let mut splits: Vec<(f64, usize)> = Vec::new();
        let mut seen: Vec<VertexId> = Vec::with_capacity(2);
        for v in e.vertices() {
            if seen.contains(&v.id()) {
                continue;
            }
            seen.push(v.id());
            let (u, distance) = contact.curve.project(v.point(), a, b);
            let on_curve = classify(distance, tol + v.tolerance()) != Comparison::Greater;
            if !on_curve || !inside(a, b, u) {
                continue;
            }
            let corner = self.corners.add(v.point(), tol, CornerOn::Vertex(v.id()));
            self.corners.enclose(corner, contact.curve.eval(u), tol);
            splits.push((u, corner));
        }
        // A meeting on an existing Edge uses the same corner and clipping interval
        // as the contact arriving from the support.
        let (t0, t1) = piece.edge_range(self.world);
        let mut capped = [0, 1].map(|k| Meeting::nearest(meets, piece.range, k, [t0, t1][k]).map(|m| m.t));
        let projection = PreparedCurve::new(e.curve(), e.t0(), e.t1());
        let on_edge = |u: f64| projection.project(contact.curve.eval(u)).0;
        for m in meets {
            let at = on_edge(m.t);
            let point = contact.curve.eval(m.t);
            if !point.coincides(e.curve().eval(at), tol + e.tolerance()) {
                continue;
            }
            let corner = self.corners.add(e.curve().eval(at), tol, CornerOn::on_edge(e, at));
            if corner != m.corner {
                return Err(BlendError::Unclosed(
                    piece.supports[side],
                    Some(Box::new([point, e.curve().eval(at)])),
                ));
            }
            if !ends.contains(&corner) && !splits.iter().any(|&(_, c)| c == corner) {
                splits.push((m.t, corner));
            }
        }
        // Where the continuation of the edge of the support at the end of the chain reaches the edge the ball rolls
        // along, the face beyond that continuation caps the blend: the edge splits there, and the part beyond stays
        // whole and borders nothing of the blend.
        for k in 0..2 {
            if capped[k].is_some() {
                continue;
            }
            let PieceEnd::Open(v) = piece_ends[k] else {
                continue;
            };
            let Some(found) = self.continued((index, piece), side, v, k, (a, b))? else {
                continue;
            };
            if found.across.is_some() {
                continue;
            }
            // Beyond a vertex of the edge the contact curve lies on its continuation, and the place caps nothing.
            let (at, _) = projection.project(found.position);
            let off = found.position.dist(e.curve().eval(at));
            if classify(off, found.tol + e.tolerance()) == Comparison::Greater || e.vertex_at(at).is_some() {
                continue;
            }
            let corner = self.add_extension(Pierced {
                edge: found.edge,
                s_v: found.s_v,
                s: found.s,
                curve: found.curve.clone(),
                beyond_data: found.beyond_data.clone(),
                position: found.position,
                tol: found.tol,
                on: CornerOn::Edge(edge, at),
            });
            capped[k] = Some(found.t);
            splits.push((found.t, corner));
        }
        splits.sort_by(|p, q| {
            compare_exact(
                p.0,
                q.0,
                "parameters of distinct vertices on one contact curve, sorted exactly",
            )
        });
        for (k, (u, corner)) in [(a, ends[0]), (b, ends[1])].into_iter().enumerate() {
            if capped[k].is_some() {
                continue;
            }
            let at = on_edge(u);
            let point = contact.curve.eval(u);
            // Beyond a vertex the contact point lies on the continuation of the curve, off the edge.
            if classify(point.dist(e.curve().eval(at)), tol + e.tolerance()) == Comparison::Greater {
                continue;
            }
            let on = CornerOn::on_edge(e, at);
            let c = &mut self.corners.corners[corner];
            if matches!(c.on, CornerOn::Nothing) {
                c.on = on;
            }
            // The edge splits here, and the contact curve of the piece beyond ends here: the corner holds both.
            self.corners.enclose(corner, e.curve().eval(at), tol);
            self.corners.enclose(corner, point, tol);
        }
        let beyond_cap = |u: f64| {
            capped[0].is_some_and(|t| compare_parameters(u, t) == Comparison::Less)
                || capped[1].is_some_and(|t| compare_parameters(u, t) == Comparison::Greater)
        };
        let mut out = Vec::with_capacity(splits.len() + 1);
        let mut from = (a, ends[0]);
        for to in splits.into_iter().chain([(b, ends[1])]) {
            let middle = (from.0 + to.0) / 2.0;
            let vertex = e.vertex_at(on_edge(middle));
            out.push(Segment {
                t0: from.0,
                t1: to.0,
                start: from.1,
                end: to.1,
                kind: match vertex {
                    None if !beyond_cap(middle) => SheetCurveKind::OnEdge(edge),
                    _ => SheetCurveKind::Free,
                },
                on_edge: None,
            });
            from = to;
        }
        Ok(out)
    }

    /// Makes `segment` of a contact curve the edge it lies on, where it lies inside its support but a crossing along
    /// the boundary covers it: the place between two ends of the crossings that no other crossing reaches, as a joint
    /// or the continuation of an edge has it. The corners at its ends become places of that edge, which C1 splits
    /// there. A segment on no single edge, or on one whose parameter is no affine function of its own, stays as it is.
    /// A contact curve on an edge of its support is that edge: the face whose width is the radius vanishes there. On
    /// an edge that a blend of the round rounds itself, it lies off its support ([`Builder::along_edge`]).
    fn lay_on_edge(
        &mut self,
        face: pm_topology::FaceRef<'_>,
        piece: &TracedPiece,
        contact: &ContactCurve,
        crossings: &[Crossing],
        segment: &mut Segment,
    ) {
        if !matches!(segment.kind, SheetCurveKind::Contact(..)) {
            return;
        }
        let covers = |c: &&Crossing| {
            !c.in_a_point()
                && compare_parameters(c.t0, segment.t0) != Comparison::Greater
                && compare_parameters(c.t1, segment.t1) != Comparison::Less
        };
        let Some(run) = crossings.iter().find(covers) else {
            return;
        };
        let from = (segment.t0, segment.start);
        let to = (segment.t1, segment.end);
        let mut spans = run.runs();
        let Some(&span) = spans.next() else {
            return;
        };
        // This segment already has its two corners. Only the walk of a whole crossing can
        // insert the common Vertices of several Edges.
        if spans.next().is_some() {
            return;
        }
        let Ok(on_edge) = self.along_edge(face, piece, contact, span, from, to) else {
            return;
        };
        if let Some((edge, alpha, beta)) = on_edge.on_edge {
            for (t, corner) in [from, to] {
                let s = (t - beta) / alpha;
                let c = &mut self.corners.corners[corner];
                if matches!(c.on, CornerOn::Nothing) {
                    c.on = CornerOn::on_edge(self.world.edge(edge), s);
                }
            }
        }
        *segment = on_edge;
    }

    /// The edge of the support `side` of a piece that its strip crosses at u: the first crossing of the boundary of
    /// the support by the straight line in its parameter plane from the blended edge to the contact curve, or none
    /// if the line stays inside. The contact point is unrolled to the point of the edge on a periodic support
    /// ([`SurfaceEval::unrolled`]): its curve on the support is a fit whose parameters may lie a period away, and the
    /// line to that representative ran once around a sphere and met an edge of the face far from the strip.
    ///
    /// # Preconditions
    /// The support `side` holds the blended edge: it is no support after a change, which the edge does not bound.
    ///
    /// # Errors
    /// [`BlendError::IntersectionFailed`] if the crossings fail.
    fn strip_crossing(&self, piece: &TracedPiece, side: usize, u: f64) -> Result<Option<EdgeId>, BlendError> {
        Ok(strip_crossing(self.world, piece, side, u)?.map(|(edge, _)| edge))
    }

    /// The piece of the blend that closes around the axis of the closed curve of its edge, where no face caps it at an
    /// end of its chain: `piece` taken over a whole period of its folded blend ([`covers_period`]), the middle of the
    /// rest of the period between its ends, to end as a ring ([`PieceEnd::Around`]). Asked of a piece over a whole
    /// chain of one edge, both of whose ends are open, on a curve with a period, and that no contact curve of another
    /// blend meets. None unless exactly one contact curve, closed over that period, stays inside its support, the other
    /// one meets the boundary of its support, and the rest of the rim of that support, beyond the blended edge, lies in
    /// the strip of the ring ([`in_strip`]).
    ///
    /// The question is asked after the search for a cap has failed, so a curve over the period that cannot be fitted or
    /// crossed answers it with none, and the failure of that search stands.
    ///
    /// # Cost
    /// The two contact curves over the period with their crossings, and [`RIM_PROBES`] classifications per lane of the
    /// loop of the support.
    fn closed_around(
        &self,
        (index, piece): (usize, &TracedPiece),
        ends: [PieceEnd; 2],
        meets: &Meets,
    ) -> Option<TracedPiece> {
        let e = self.world.edge(piece.edge);
        let open = matches!(ends, [PieceEnd::Open(_), PieceEnd::Open(_)]);
        let (Some(period), Some(Symmetry::Rotation(_)), true, [_]) = (
            e.curve().period(),
            piece.blended.symmetry,
            open,
            &self.chains[piece.chain].edges[..],
        ) else {
            return None;
        };
        if meets.contains_key(&(index, 0)) || meets.contains_key(&(index, 1)) {
            return None;
        }
        let in_a_point = |side: SupportSide| piece.blended.touch(side).and_then(Touch::point).is_some();
        if in_a_point(SupportSide::Left) || in_a_point(SupportSide::Right) {
            return None;
        }
        let half = rest_of_period(e.t0(), e.t1(), period) / 2.0;
        let range = (e.t0() - half, e.t1() + half);
        let contact = |side: SupportSide| piece.blended.contact(side, range.0, range.1).ok();
        let ring = TracedPiece {
            edge: piece.edge,
            chain: piece.chain,
            blended: piece.blended.clone(),
            range,
            rolls_on: piece.rolls_on,
            supports: piece.supports,
            passed: piece.passed.clone(),
            walls: piece.walls.clone(),
            square: piece.square,
            width: piece.width,
            reach: piece.reach,
            radius: piece.radius,
            convex: piece.convex,
            contacts: [Some(contact(SupportSide::Left)?), Some(contact(SupportSide::Right)?)],
            apex: None,
            ridge: None,
            caps: [None, None],
            zones: None,
            unreached: None,
        };
        let mut stays = None;
        let mut leaves = 0;
        for side in 0..2 {
            let face = self.world.face(ring.supports[side]);
            let curve = ring.contact(side);
            let crossings = face
                .crossings(&curve.curve, &curve.on_support, range.0, range.1, curve.tolerance())
                .ok()?;
            if !crossings.is_empty() {
                leaves += 1;
            } else if face.classify(curve.on_support.eval((range.0 + range.1) / 2.0)) == Containment::Inside {
                stays = Some(side);
            }
        }
        let (Some(stays), 1) = (stays, leaves) else {
            return None;
        };
        let support = ring.supports[stays];
        let blended = e
            .lane_in(support)
            .expect("the supports of a piece over its edge hold the edge");
        let in_strip = blended
            .r#loop()
            .lanes()
            .filter(|l| l.edge().id() != piece.edge)
            .all(|l| {
                let x = l.edge();
                part_bounds(x.t0(), x.t1(), RIM_PROBES).all(|t| in_strip(self.world, &ring, support, x.curve().eval(t)))
            });
        in_strip.then_some(ring)
    }

    /// The piece of a ring edge: per side its closed contact curve, `Contact` inside its support, `Off` beyond it (an
    /// overflow, checked and grown behind as for an open piece), `OnEdge` on a ring edge of the support
    /// ([`on_ring_edge`]), or split where it crosses the boundary of its support or meets the contact curve of another
    /// piece ([`Builder::ring_segments`]), as a loop of its own, none at a pole inside the support; the two loops run
    /// as the sides of an open piece do, the left one along the edge and the right one against it, both reversed for a
    /// concave blend. A loop that a crossing splits comes first: a cut across the band ends on it, and the piece is
    /// split along the first loop of a region.
    ///
    /// # Errors
    /// [`BlendError::IntersectionFailed`]; [`BlendError::Overflow`]; [`BlendUnsupported::Ring`] where a contact curve
    /// meets the boundary of its support in any other way, or where a ball rolling along a cliff edge meets the contact
    /// curve of another piece.
    fn ring_loops(&mut self, (index, piece): (usize, &TracedPiece), meets: &Meets) -> Result<SheetPiece, BlendError> {
        let (a, b) = piece.range;
        let chain = &self.chains[piece.chain];
        let mut loops = Vec::with_capacity(2);
        let mut contacts = Vec::new();
        for side in 0..2 {
            let support = piece.supports[side];
            let face = self.world.face(support);
            let Some(contact) = &piece.contacts[side] else {
                // A touch in a point: the ball touches the support in one point, which lies inside it, and the whole
                // support is the strip; the piece has no loop there.
                let side = [SupportSide::Left, SupportSide::Right][side];
                let pole = piece
                    .blended
                    .touch(side)
                    .and_then(Touch::point)
                    .expect("a side of a ring without a contact curve touches its support in a point");
                let (uv, _) = face.surface().project(pole, face.uv_box());
                if face.classify(uv) != Containment::Inside {
                    return Err(BlendError::Unsupported(BlendUnsupported::Ring(piece.edge)));
                }
                continue;
            };
            let met = meets.get(&(index, side)).map_or(&[][..], Vec::as_slice);
            // A ball on a cliff edge: its contact curve is that edge, which crosses nothing of the loop it belongs to
            // (as for an open piece, see `changes`). No crossings are asked for it.
            let used = if let Some(edge) = piece.rolls_on[side] {
                if !met.is_empty() {
                    return Err(BlendError::Unsupported(BlendUnsupported::Ring(piece.edge)));
                }
                vec![self.ring_cliff_use(piece, side, edge)?]
            } else {
                let crossings = self.contact_crossings((index, piece), side)?;
                if crossings.is_empty() && met.is_empty() {
                    let kind = match face.classify(contact.on_support.eval((a + b) / 2.0)) {
                        Containment::Outside => {
                            // A support beyond a smooth edge holds no strip beside the blended edge to cross.
                            let holds_edge = self.world.edge(piece.edge).lane_in(support).is_some();
                            if holds_edge && let Some(crossed) = self.strip_crossing(piece, side, (a + b) / 2.0)? {
                                let crossed = self.world.edge(crossed);
                                let place = self.strip_rim_place(piece, crossed);
                                self.overflow(piece, chain, (crossed, place), false)?;
                                self.grow_beyond((index, piece), side, crossed)?;
                            }
                            SheetCurveKind::Off(support, contact.on_support.clone())
                        }
                        Containment::Inside | Containment::Boundary(..) => {
                            SheetCurveKind::Contact(support, contact.on_support.clone())
                        }
                    };
                    vec![self.contact_or_shared(&piece.blended.surface, contact, kind, (a, b), [None, None])]
                } else if let Some(on_edge) = on_ring_edge(face, piece, contact, &crossings).filter(|_| met.is_empty())
                {
                    let e = self.world.edge(on_edge.0);
                    let range = (e.t0(), e.t1());
                    vec![self.edge_use(piece, contact, on_edge, range, [None, None])?]
                } else {
                    self.ring_segments((index, piece), side, &crossings, met)?
                }
            };
            let blend_side = self.blend_side(piece, side);
            contacts.extend(used.iter().map(|u| (u.curve, blend_side)));
            let split = used.len() > 1;
            let mut uses = if side == 0 { used } else { reversed(&used) };
            if !chain.convex {
                uses = reversed(&uses);
            }
            let facing = if chain.convex != piece.blended.normal_reversed {
                Facing::Outward
            } else {
                Facing::Inward
            };
            let aligned = align_uses(&piece.blended.surface, &uses, &self.curves, facing);
            if split {
                loops.insert(0, aligned);
            } else {
                loops.push(aligned);
            }
        }
        if let Some(ridge) = &piece.ridge {
            // The low-u side runs from low v to high v, clockwise about the hole in parameter space.
            let ends = [0.0, std::f64::consts::PI].map(|t| {
                let corner = self
                    .corners
                    .add(ridge.curve.eval(t), LINEAR_RESOLUTION, CornerOn::Nothing);
                (t, corner)
            });
            if ends[0].1 == ends[1].1 {
                return Err(BlendError::Unsupported(BlendUnsupported::Fold(piece.edge)));
            }
            let curve = self.curves.len();
            self.curves.push(SheetCurve::between(
                ridge.curve.clone(),
                ends,
                LINEAR_RESOLUTION,
                SheetCurveKind::Cross,
            ));
            let uses: Vec<_> = ridge
                .sides
                .iter()
                .zip([Direction::Along, Direction::Against])
                .map(|(pcurve, direction)| SheetUse {
                    curve,
                    direction,
                    pcurve: pcurve.clone(),
                    proven: None,
                })
                .collect();
            loops.push(if chain.convex != piece.blended.normal_reversed {
                uses
            } else {
                reversed(&uses)
            });
        }
        Ok(SheetPiece {
            cell: BlendCell::Blend(piece.edge),
            surface: piece.blended.surface.clone(),
            facing: if chain.convex != piece.blended.normal_reversed {
                Facing::Outward
            } else {
                Facing::Inward
            },
            blend: self.record(piece),
            loops,
            contacts,
        })
    }

    /// The closed contact curve `side` of a ring piece split at its `crossings` with the boundary of its support, in a
    /// point each, and at the places `met` where the contact curve of another piece meets it (B6): from the first place
    /// around the period to it again, each stretch `Contact` inside the support and `Off` beyond it, the places its
    /// corners. Each crossing an overflow, at the end of the chain where its edge meets a vertex where the chain ends,
    /// and the face behind its edge grows along the edges leaving its vertices in the strip ([`Builder::grow_beyond`]),
    /// as on an open piece: the wall of a rib on a cylinder whose top rim is rounded below the top of the rib grows up
    /// to the round. Where the rounds of a hole and of a wall nearer than twice the radius overlap, the contact
    /// curve on their common face is split where it crosses that of the wall, and phase C cuts the band between those
    /// corners.
    ///
    /// # Errors
    /// [`BlendError::Overflow`]; [`BlendUnsupported::Overflow`] for a cliff edge; [`BlendUnsupported::Ring`] where a
    /// crossing lies along the boundary, or crosses a smooth edge, a change of support that a ring does not make.
    fn ring_segments(
        &mut self,
        (index, piece): (usize, &TracedPiece),
        side: usize,
        crossings: &[Crossing],
        met: &[Meeting],
    ) -> Result<Vec<SheetUse>, BlendError> {
        let (a, b) = piece.range;
        let support = piece.supports[side];
        let face = self.world.face(support);
        let contact = piece.contact(side);
        let chain = &self.chains[piece.chain];
        let mut places: Vec<(f64, usize)> = met.iter().map(|m| (m.t, m.corner)).collect();
        for crossing in crossings {
            let crossed = self.crossed_edge(piece, side, crossing);
            if !crossing.in_a_point() || crossed.is_smooth() {
                return Err(BlendError::Unsupported(BlendUnsupported::Ring(piece.edge)));
            }
            // A touch of the boundary is no overflow: the contact curve stays on its support, and the touch is a
            // corner of it on the edge it touches.
            if crossing.kind != Transition::Touching {
                let at_chain_end = self.is_at_chain_end(piece, chain, crossed);
                let place = self.crossed_rim_place((piece, side), crossing, crossed);
                self.overflow(piece, chain, (crossed, place), at_chain_end)?;
                self.grow_beyond((index, piece), side, crossed)?;
            }
            places.push((crossing.t0, self.crossing_corner(support, contact, crossing, false)));
        }
        places.sort_by(|p, q| {
            compare_exact(
                p.0,
                q.0,
                "parameters along one contact curve, sorted exactly: a tolerance would not be transitive",
            )
        });
        // A meeting and a crossing at one corner are one place, also across the seam of the period.
        places.dedup_by_key(|p| p.1);
        if places.len() > 1 && places[0].1 == places[places.len() - 1].1 {
            places.pop();
        }
        let period = b - a;
        let (first, last) = (places[0], places[places.len() - 1]);
        let stretches: Vec<((f64, usize), (f64, usize))> = places
            .windows(2)
            .map(|w| (w[0], w[1]))
            .chain([(last, (first.0 + period, first.1))])
            .collect();
        let mut uses = Vec::with_capacity(stretches.len());
        for (from, to) in stretches {
            let segment = self.inside_or_off(face, contact, from, to);
            uses.push(self.contact_use(piece, side, segment)?);
        }
        Ok(uses)
    }

    /// The continuation of the edge of the support `side` at the vertex `v` where the chain ends (end `k` of the
    /// piece), beyond v up to the contact curve ([`Self::continued`]). The crossing becomes a corner (the point
    /// `Beyond`), and the continuation from v to it a curve of the sheet ([`SheetCurveKind::Extension`]), on the
    /// support and on the face beyond the edge, which grows along it. Where the continuation crosses a smooth edge onto
    /// the support of the piece first ([`Across`]), it is two curves of the sheet: the `Extension` up to a corner on
    /// that smooth edge, and from there the cut of the face that grows with the support up to the crossing
    /// ([`SheetCurveKind::ExtensionAcross`]). Returns the parameter of the crossing on the contact curve and its
    /// corner; none if the contact curve does not meet the continuation within the reach and inside the segment
    /// `within` at that end.
    ///
    /// # Errors
    /// [`BlendError::IntersectionFailed`] if the intersection of the curves fails.
    fn continuation(
        &mut self,
        (index, piece): (usize, &TracedPiece),
        side: usize,
        v: VertexId,
        k: usize,
        within: (f64, f64),
    ) -> Result<Option<(f64, usize)>, BlendError> {
        let Some(c) = self.continued((index, piece), side, v, k, within)? else {
            return Ok(None);
        };
        let Some(across) = c.across else {
            let corner = self.add_extension(Pierced {
                edge: c.edge,
                s_v: c.s_v,
                s: c.s,
                curve: c.curve.clone(),
                beyond_data: c.beyond_data.clone(),
                position: c.position,
                tol: c.tol,
                on: CornerOn::Nothing,
            });
            return Ok(Some((c.t, corner)));
        };
        // From the vertex the face that grows meets the support right there: no continuation of an edge leads to it.
        let crossing = match across.from {
            CornerOn::Vertex(_) => self.corners.add(across.position, across.tol, across.from),
            on => self.add_extension(Pierced {
                edge: c.edge,
                s_v: c.s_v,
                s: c.s,
                curve: c.curve.clone(),
                beyond_data: c.beyond_data.clone(),
                position: across.position,
                tol: across.tol,
                on,
            }),
        };
        let corner = self.corners.add(c.position, c.tol, CornerOn::Nothing);
        let (start, end) = if across.forward {
            (crossing, corner)
        } else {
            (corner, crossing)
        };
        let cut = across.cut;
        self.curves.push(SheetCurve {
            curve: cut.curve.clone(),
            t0: cut.t0,
            t1: cut.t1,
            start: Some(start),
            end: Some(end),
            tol: cut.tolerance(),
            kind: SheetCurveKind::ExtensionAcross(
                matches!(across.from, CornerOn::Edge(..)).then_some(c.edge),
                [(across.onto, cut.pcurve_b), (across.grows, cut.pcurve_a)],
            ),
            beyond_data: None,
        });
        Ok(Some((c.t, corner)))
    }

    /// [`Builder::continuation`] within `within`, on the stretch `run` of the contact curve along an edge of its
    /// support: the corner where the continuation meets the contact curve lies on that edge, which is split there, or
    /// at the vertex at the end of the run. None where the run lies along no single edge or the continuation misses it,
    /// or meets the curve off the run.
    ///
    /// # Errors
    /// [`BlendError::IntersectionFailed`] if the intersection of the curves fails.
    fn continuation_along(
        &mut self,
        (index, piece): (usize, &TracedPiece),
        side: usize,
        v: VertexId,
        k: usize,
        run: &Crossing,
        within: (f64, f64),
    ) -> Result<Option<(f64, usize)>, BlendError> {
        let support = self.world.face(piece.supports[side]);
        let mut along = run.lanes.iter().filter(|l| {
            compare_exact(
                l.t1,
                l.t0,
                "the ends of the span of a lane, equal by construction for a hit in a point",
            ) == Ordering::Greater
        });
        let (Some(span), None) = (along.next(), along.next()) else {
            return Ok(None);
        };
        let edge = support.lane_at(span.lane).edge();
        let (t0, t1) = (edge.t0(), edge.t1());
        let Some(c) = self.continued((index, piece), side, v, k, within)? else {
            return Ok(None);
        };
        if c.across.is_some()
            || compare_parameters(c.t, run.t0) == Comparison::Less
            || compare_parameters(c.t, run.t1) == Comparison::Greater
        {
            return Ok(None);
        }
        let on = if same_parameter(c.t, run.t0) || same_parameter(c.t, run.t1) {
            let place = self.crossing_corner(
                piece.supports[side],
                piece.contact(side),
                run,
                same_parameter(c.t, run.t1),
            );
            self.corners.corners[place].on
        } else {
            let (r, _) = edge.curve().project(c.position, t0, t1);
            CornerOn::on_edge(edge, r)
        };
        let corner = self.add_extension(Pierced {
            edge: c.edge,
            s_v: c.s_v,
            s: c.s,
            curve: c.curve.clone(),
            beyond_data: c.beyond_data.clone(),
            position: c.position,
            tol: c.tol,
            on,
        });
        Ok(Some((c.t, corner)))
    }

    /// B4 over an extension in parts: per open end of a chain whose extension beyond the vertex v is split into parts
    /// of its edge (at changes of support or where the ball rolls along a cliff edge, [`change_supports`]), per side
    /// the part on which its contact curve ends, the first from the part that holds the end of the chain outwards
    /// ([`extension_parts`]) on which the continuation of the edge of the support at v meets the contact curve inside
    /// its support ([`Builder::continued`]) or the contact curve leaves its support outwards beyond the end of the
    /// chain. That part decides the end of the side at its joint towards the open end as the segments decide an open
    /// end ([`Builder::ends_before`]), and that side of every part beyond it is free ([`Builder::beyond`]). Where no
    /// part before the last one ends the side, the last one decides it at the open end.
    ///
    /// The search on a side stops at a part whose ball rolls along a cliff edge there, whose contact point is a pole,
    /// or whose contact curve meets that of another blend at or beyond the end of the chain (a mitre or a notch between
    /// the blends decides there): the last part decides that side, as without parts. A meeting inside the chain does
    /// not stop it: a concave edge between a rib and a boss, whose contact curve on the boss meets that of the foot of
    /// the boss far below the top of the rib, where the top of the rib caps it before the round of the top of the boss.
    ///
    /// The parts are asked before the loops are built, from the end of the chain outwards, not only the last part at
    /// the open end: the place where the face beyond the edge caps the blend lies on whichever part holds it.
    ///
    /// # Errors
    /// [`BlendError::IntersectionFailed`] if a crossing or a continuation fails.
    ///
    /// # Cost
    /// Per open end with parts and side, per part up to the one that ends the side the crossings of its contact curve
    /// (kept for the segments) and one continuation (kept as well).
    fn ends_of_extensions(
        &mut self,
        pieces: &[TracedPiece],
        ends: &[[PieceEnd; 2]],
        meets: &Meets,
    ) -> Result<(), BlendError> {
        for i in 0..pieces.len() {
            for k in 0..2 {
                let PieceEnd::Open(v) = ends[i][k] else {
                    continue;
                };
                let parts = extension_parts(self.world, pieces, ends, i, k);
                let Some((_, inner)) = parts.split_last() else {
                    continue;
                };
                let edge = self.world.edge(pieces[i].edge);
                let end = if k == 0 { edge.t0() } else { edge.t1() };
                for side in 0..2 {
                    if self.beyond.contains(&(i, side)) {
                        continue;
                    }
                    for (n, &(p, kp)) in inner.iter().enumerate() {
                        let piece = &pieces[p];
                        // A meeting on the way from the far end of the chain to its end here decides nothing beyond it.
                        let inwards = if k == 0 { Comparison::Greater } else { Comparison::Less };
                        if piece.rolls_on[side].is_some()
                            || piece.contacts[side].is_none()
                            || meets
                                .get(&(p, side))
                                .is_some_and(|list| list.iter().any(|m| compare_parameters(m.t, end) != inwards))
                        {
                            break;
                        }
                        if !self.ends_on_part((p, piece), side, (v, kp), end)? {
                            continue;
                        }
                        self.ends_before.insert((p, side), (kp, v));
                        for &(q, _) in &parts[n + 1..] {
                            self.beyond.insert((q, side));
                        }
                        break;
                    }
                }
            }
        }
        Ok(())
    }

    /// Whether the contact curve `side` of the part `index` of an extension beyond the end of its chain at the vertex
    /// v (at u = `end`), with its end `k` towards the open end, is ended on this part
    /// ([`Builder::ends_of_extensions`]): the continuation of the edge of the support at v meets it inside its support,
    /// or it leaves its support across a crossing outwards beyond the end of the chain by more than the parameter
    /// resolution.
    ///
    /// # Errors
    /// [`BlendError::IntersectionFailed`] if a crossing or a continuation fails.
    fn ends_on_part(
        &mut self,
        (index, piece): (usize, &TracedPiece),
        side: usize,
        (v, k): (VertexId, usize),
        end: f64,
    ) -> Result<bool, BlendError> {
        let face = self.world.face(piece.supports[side]);
        if let Some(found) = self.continued((index, piece), side, v, k, piece.range)?
            && face.classify(piece.contact(side).on_support.eval(found.t)) != Containment::Outside
        {
            return Ok(true);
        }
        // Followed outwards, the contact curve leaves its support where it enters it in the order of u towards the
        // start, and where it leaves it towards the end.
        let (outwards, leaving) = if k == 0 {
            (Comparison::Less, Transition::Entering)
        } else {
            (Comparison::Greater, Transition::Leaving)
        };
        let crossings = self.contact_crossings((index, piece), side)?;
        Ok(crossings.iter().any(|c| {
            let at = if k == 0 { c.t1 } else { c.t0 };
            c.kind == leaving && crosses_within(c, piece.range) && compare_parameters(at, end) == outwards
        }))
    }

    /// The continuation `c` of an edge beyond its vertex at `c.s_v` as a curve of the sheet
    /// ([`SheetCurveKind::Extension`]), from the corner on that vertex to a corner at the far end, which it returns:
    /// the point `Beyond` where the face beyond the edge, or both faces of the edge, grow up to the sheet.
    ///
    /// # Preconditions
    /// `c.s_v` is an end of the range of the edge, at a vertex.
    fn add_extension(&mut self, c: Pierced) -> usize {
        let e = self.world.edge(c.edge);
        let v = e
            .vertex_at(c.s_v)
            .expect("a continuation starts at a vertex of its edge, the precondition");
        let corner = self.corners.add(c.position, c.tol, c.on);
        let vertex = self.world.vertex(v);
        let at_v = self
            .corners
            .add(vertex.point(), vertex.tolerance(), CornerOn::Vertex(v));
        let ascending = compare_exact(
            c.s,
            c.s_v,
            "parameters on the curve of one edge, the crossing beyond the vertex by more than the parameter \
             resolution",
        ) == Ordering::Greater;
        let (t0, t1, start, end) = if ascending {
            (c.s_v, c.s, at_v, corner)
        } else {
            (c.s, c.s_v, corner, at_v)
        };
        self.curves.push(SheetCurve {
            curve: c.curve.clone(),
            t0,
            t1,
            start: Some(start),
            end: Some(end),
            tol: floored_tolerance(e.tolerance()),
            kind: SheetCurveKind::Extension(e.id()),
            beyond_data: c.beyond_data.clone(),
        });
        corner
    }

    /// The seam `cut` of two Faces of a wall as a curve of the sheet ([`SheetCurveKind::Seam`]), from the corner on its
    /// Vertex to a corner at the turn of the cap where it ends, at `position` with the tolerance `tol`, which it
    /// returns: both Faces grow along it up to the cap.
    fn add_seam(&mut self, cut: &CapCut, position: Vec3, tol: f64) -> usize {
        let corner = self.corners.add(position, tol, CornerOn::Nothing);
        let vertex = self.world.vertex(cut.vertex);
        let at_v = self
            .corners
            .add(vertex.point(), vertex.tolerance(), CornerOn::Vertex(cut.vertex));
        let (start, end) = if cut.from_start { (at_v, corner) } else { (corner, at_v) };
        self.curves.push(SheetCurve {
            curve: cut.curve.clone(),
            t0: cut.t0,
            t1: cut.t1,
            start: Some(start),
            end: Some(end),
            tol: cut.tol,
            kind: SheetCurveKind::Seam(cut.on.clone()),
            beyond_data: None,
        });
        corner
    }

    /// The continuations of the edges that leave the vertices of `crossed` lying in the strip of the support `side`,
    /// where the strip of `piece` (number `index`) overflows that edge of its support into a notch and the face behind
    /// the edge grows (an edge of the opposite convexity, [`of_opposite_convexity`]; behind one of the same convexity
    /// the face shrinks, and its cut with the sheet lies inside it). Beyond such a vertex v, every edge of the face
    /// behind `crossed` at v that lies in no loop of a support of the piece is continued up to the blend surface of the
    /// piece, where it pierces the piece inside its band within [`BLEND_EXTENSION_LIMIT`] widths of the strip from v
    /// ([`SheetCurveKind::Extension`], [`Builder::add_extension`]). Both faces of the edge grow along the continuation:
    /// the round of the rim of a wall lower than the radius, kept on the continuation of the face of the wall, is cut
    /// by the plate, which grows from the foot of the wall up to the round, and the edge between the plate and an end
    /// face, which ends at the foot, runs on up to the round.
    ///
    /// Supplement to the architecture, which asks the continuations of such edges against the pieces in phase C:
    /// here they are found as the continuations at the ends of a chain are, a corner of the sheet at the far end, so
    /// that the cuts of the pieces with both faces run through it and the paths of both faces take the continuation
    /// as a link; the corner there is kept with the piece ([`Traced::inner`]). An edge whose continuation misses the
    /// band, or one found already, adds nothing.
    ///
    /// Asked for both kinds of overflow: where the contact curve lies beyond the edge without crossing it, and where
    /// it crosses the edge and runs on off its support.
    ///
    /// Behind an edge `crossed` of the same convexity, whose face behind shrinks to its cut, the edges of that
    /// face at a vertex in the strip are continued only where they run along a face at an end of the blended edge that
    /// meets a support there in a corner of the opposite convexity: the wall the blended edge ends at, which grows into
    /// the notch, bounded by the continuation of its edge with the face behind. A chamfer of 5 on the top front edge of
    /// a plate of 3, ending at the side of a block that stands on the plate and reaches beyond its front, notches the
    /// front and the bottom, and the side of the block grows down to the bottom along the continuation of its edge with
    /// the bottom (library parts 00270369 and 00847634).
    ///
    /// From the vertices of `crossed` in the strip the walk goes on along the loop of the support, to the first vertex
    /// outside the strip or on the blended edge: the rim of the support may step down beside the edge crossed, and the
    /// edge between the faces of that step grows up to the blend as well. A vertex in the strip behind material the
    /// blend does not reach (another loop, a part of the loop the strip left) borders nothing that grows.
    ///
    /// # Errors
    /// [`BlendError::IntersectionFailed`] if the intersection of a continuation with the blend surface fails.
    ///
    /// # Cost
    /// The edges at both vertices of `crossed`; where one may grow, the convexity of `crossed` and the cross section
    /// through its vertex; per edge at a vertex in the strip one intersection of its curve with the blend surface; per
    /// edge of the loop walked one test of its far vertex against the strip.
    fn grow_beyond(
        &mut self,
        (index, piece): (usize, &TracedPiece),
        side: usize,
        crossed: EdgeRef<'_>,
    ) -> Result<(), BlendError> {
        let support = piece.supports[side];
        let Some(behind) = crossed.faces().map(|f| f.id()).find(|&f| f != support) else {
            return Ok(());
        };
        // The edges of the face behind at each vertex that could grow, by the topology alone: the cheap question
        // first, since most overflowed edges have none, then the convexity and the strip.
        let candidates: Vec<(VertexId, EdgeId)> = crossed
            .vertices()
            .flat_map(|v| v.edges().map(move |x| (v, x)))
            .filter(|&(v, x)| {
                let on_a_support = piece.supports.iter().any(|&f| x.lane_in(f).is_some());
                let of_the_face_behind = x.lane_in(behind).is_some();
                let known = self.curves.iter().any(|c| {
                    matches!(c.kind, SheetCurveKind::Extension(e) if e == x.id())
                        && [c.start, c.end]
                            .into_iter()
                            .flatten()
                            .any(|k| matches!(self.corners.corners[k].on, CornerOn::Vertex(w) if w == v.id()))
                });
                of_the_face_behind
                    && x.id() != crossed.id()
                    && x.id() != piece.edge
                    && !x.is_ring()
                    && !on_a_support
                    && !known
            })
            .map(|(v, x)| (v.id(), x.id()))
            .collect();
        if candidates.is_empty() {
            return Ok(());
        }
        // Behind an edge of the same convexity the face behind shrinks to its cut, and only an edge along a face at an
        // end of the blended edge that meets a support there in a corner of the opposite convexity grows: the wall the
        // edge ends at.
        let opposite = of_opposite_convexity(piece.convex, crossed);
        let ends: Vec<VertexId> = self.world.edge(piece.edge).vertices().map(|v| v.id()).collect();
        let grows_at_an_end = |f: FaceId| {
            !piece.supports.contains(&f)
                && ends.iter().any(|&v| {
                    self.world.vertex(v).edges().any(|y| {
                        y.id() != piece.edge
                            && y.lane_in(f).is_some()
                            && piece.supports.iter().any(|&s| y.lane_in(s).is_some())
                            && of_opposite_convexity(piece.convex, y)
                    })
                })
        };
        let candidates: Vec<(VertexId, EdgeId)> = candidates
            .into_iter()
            .filter(|&(_, x)| {
                opposite
                    || self
                        .world
                        .edge(x)
                        .faces()
                        .any(|f| f.id() != behind && grows_at_an_end(f.id()))
            })
            .collect();
        if candidates.is_empty() {
            return Ok(());
        }
        let mut in_the_strip: BTreeMap<VertexId, bool> = BTreeMap::new();
        for (v, x) in candidates {
            let point = self.world.vertex(v).point();
            if !*in_the_strip
                .entry(v)
                .or_insert_with(|| in_strip(self.world, piece, support, point))
            {
                continue;
            }
            if let Some(c) = self.pierced_beyond(piece, self.world.edge(x), v)? {
                let corner = self.add_extension(c);
                self.inner.insert((index, corner));
            }
        }
        if !opposite {
            return Ok(());
        }
        // On along the loop of the support: the strip holds the vertices of a step in the rim of the support as well
        // (a wall one level lower beside the edge crossed), and the edge between the faces of that step grows up to the
        // blend too. Up to the first vertex outside the strip or on the blended edge.
        let mut stack: Vec<(VertexId, EdgeId)> = crossed
            .vertices()
            .filter(|v| in_the_strip.get(&v.id()).copied().unwrap_or(false))
            .map(|v| (v.id(), crossed.id()))
            .collect();
        let mut seen: BTreeSet<VertexId> = stack.iter().map(|&(v, _)| v).collect();
        while let Some((v, from)) = stack.pop() {
            let along: Vec<EdgeId> = self
                .world
                .vertex(v)
                .edges()
                .filter(|x| x.id() != from && x.id() != piece.edge && x.lane_in(support).is_some())
                .map(|x| x.id())
                .collect();
            for y in along {
                let Some(w) = self.world.edge(y).vertices().map(|w| w.id()).find(|&w| w != v) else {
                    continue;
                };
                let on_blended = self.world.edge(piece.edge).vertices().any(|o| o.id() == w);
                let point = self.world.vertex(w).point();
                if on_blended || !seen.insert(w) || !in_strip(self.world, piece, support, point) {
                    continue;
                }
                stack.push((w, y));
                let beside: Vec<EdgeId> = self
                    .world
                    .vertex(w)
                    .edges()
                    .filter(|x| !x.is_ring() && piece.supports.iter().all(|&f| x.lane_in(f).is_none()))
                    .map(|x| x.id())
                    .collect();
                for x in beside {
                    if let Some(c) = self.pierced_beyond(piece, self.world.edge(x), w)? {
                        let corner = self.add_extension(c);
                        self.inner.insert((index, corner));
                    }
                }
            }
        }
        Ok(())
    }

    /// Where the continuation of the edge `x` beyond its vertex `v` pierces the blend surface of `piece` inside its
    /// band ([`TracedPiece::locate`]), within [`BLEND_EXTENSION_LIMIT`] widths of the strip from v: the point nearest
    /// to v. None if it pierces nothing there.
    ///
    /// # Errors
    /// [`BlendError::IntersectionFailed`] if the intersection fails.
    fn pierced_beyond(&self, piece: &TracedPiece, x: EdgeRef<'_>, v: VertexId) -> Result<Option<Pierced>, BlendError> {
        let at_start = x.start().is_some_and(|w| w.id() == v);
        let s_v = if at_start { x.t0() } else { x.t1() };
        let length = BLEND_EXTENSION_LIMIT * piece.width;
        let Some(beyond) = beyond_vertex(x, s_v, length, at_start, self.along) else {
            return Ok(None);
        };
        let (s0, s1) = beyond.range;
        let tol = floored_tolerance(x.tolerance());
        // The faces of the edge carry the extension across its data with the curves that come with it; a curve of a
        // lane beyond an edge that goes on as it is holds only where it is exact, and is not offered.
        let carriers: Vec<Carrier<'_>> = beyond.across.as_ref().map_or_else(Vec::new, |across| {
            x.lanes()
                .zip(&across.extended.joined.pcurves)
                .map(|(lane, pcurve)| Carrier {
                    surface: lane.face().surface(),
                    pcurve: pcurve.clone(),
                })
                .collect()
        });
        let hits = beyond
            .curve
            .intersect_surface_knowing(&piece.blended.surface, (s0, s1), piece.band(), tol, &carriers, &|| None)
            .map_err(|why| {
                BlendError::IntersectionFailed(BlendCell::Blend(piece.edge), super::SewPartner::Edge(x.id()), why)
            })?;
        // Beyond the vertex by more than the parameter resolution; within it, at the vertex.
        let outwards = if at_start {
            Comparison::Less
        } else {
            Comparison::Greater
        };
        let nearest = hits
            .points
            .iter()
            .filter(|p| {
                compare_parameters(p.t, s_v) == outwards && piece.locate(p.uv, p.position, tol) == PiecePlace::Inside
            })
            .min_by(|p, q| {
                compare_exact(
                    (p.t - s_v).abs(),
                    (q.t - s_v).abs(),
                    "distances in the parameter of the edge from its vertex, the nearest of which ends the \
                     continuation; a tie keeps the first",
                )
            });
        Ok(nearest.map(|p| Pierced {
            edge: x.id(),
            s_v,
            s: p.t,
            curve: beyond.curve.clone(),
            beyond_data: beyond.across.clone(),
            position: p.position,
            tol,
            on: CornerOn::Nothing,
        }))
    }

    /// Where the continuation of the edge of the support `side` at the vertex `v` where the chain ends (end `k` of
    /// the piece) meets the contact curve beyond v: the edge of the loop of the support at v other than the blended
    /// one, its curve intersected with the contact curve, within the reach of the sheet at that end from v
    /// ([`cap_reach`]); of the crossings strictly inside the segment `within` at that end and in the half of the edge
    /// at that end or beyond it, the one nearest to the end of the chain. None if there is none, and for an edge whose
    /// line lies almost along the extension of the chain ([`CapReach::tangent`]). Builds nothing; the
    /// answer for the end of the piece `index` is kept (see [`Builder::continued`]).
    ///
    /// The crossing may lie before the end of the chain: where the edge leans back from the side of the contact
    /// curve (the foot of the side of a D-shaped boss, at the kink of 28° where the round of its arc foot ends), its
    /// continuation meets the contact curve at w · cot γ behind the vertex, γ the angle of the continuation to the
    /// extension of the chain (see [`cap_reach`]): the face beyond the edge caps the blend there, and grows along
    /// the continuation down to the sheet.
    ///
    /// On a piece beyond a change of support, whose support does not hold v, the edge is that of the support of the
    /// blended edge on that side, which does, and its continuation crosses a smooth edge of that face onto the support
    /// of the piece before it meets the contact curve ([`ContinuationSearch::across`]): there it runs on as the cut of
    /// the face that grows (the other face of the edge) with the support, and the crossing is where the contact curve
    /// meets the surface of the face that grows. A smooth edge is no obstacle to the cap: the face that grows meets
    /// both faces of the smooth edge as it meets the support at the vertex.
    ///
    /// Where the support holds v only along the extension of the chain (it goes on past v, the far side of a saddle),
    /// the face that caps the other side ends the contact curve along its cut with the support from v
    /// ([`Builder::cut_by_the_far_cap`]).
    ///
    /// # Errors
    /// [`BlendError::IntersectionFailed`] if the intersection of the curves fails.
    fn continued(
        &mut self,
        (index, piece): (usize, &TracedPiece),
        side: usize,
        v: VertexId,
        k: usize,
        within: (f64, f64),
    ) -> Result<Option<Continued>, BlendError> {
        if let Some((asked, known)) = self.continued.get(&(index, side, k))
            && same_parameter(asked.0, within.0)
            && same_parameter(asked.1, within.1)
        {
            return Ok(known.found.clone());
        }
        let sought = self.continuation_point(piece, side, v, k, within)?;
        let found = sought.found.clone();
        self.continued.insert((index, side, k), (within, sought));
        Ok(found)
    }

    /// The edge of the support `side` at the end `k` of the piece `index` whose continuation reached less far than the
    /// sheet when [`Builder::continued`] last asked for it, and why ([`EdgeBeyond::short`]).
    ///
    /// # Cost
    /// A map lookup.
    fn short_of(&self, index: usize, side: usize, k: usize) -> Option<(EdgeId, DomainLimit)> {
        self.continued
            .get(&(index, side, k))
            .and_then(|(_, sought)| sought.short)
    }

    /// See [`Self::continued`], without keeping the answer; with the edge whose continuation reaches less far than the
    /// sheet and why, where it does ([`EdgeBeyond::short`]).
    ///
    /// # Errors
    /// [`BlendError::IntersectionFailed`] if the intersection of the curves fails.
    fn continuation_point(
        &self,
        piece: &TracedPiece,
        side: usize,
        v: VertexId,
        k: usize,
        within: (f64, f64),
    ) -> Result<Sought, BlendError> {
        let support = self.world.face(piece.supports[side]);
        let length = self
            .reaches
            .get(&(piece.edge, k))
            .copied()
            .unwrap_or(BLEND_EXTENSION_LIMIT * piece.width);
        let edge = self.world.edge(piece.edge);
        let on_contact = match search_on_contact(edge, k, within) {
            Some(on_contact) => on_contact,
            None => return Ok(Sought::default()),
        };
        // The edges of a face at v other than the blended one, those whose line lies along the extension of the chain
        // ([`CapReach::tangent`]) apart: their continuations cap nothing.
        let at_v = |face: FaceRef<'w>, along: bool| {
            face.lanes().find(|l| {
                l.edge().id() != piece.edge
                    && l.edge().vertices().any(|x| x.id() == v)
                    && !l.edge().is_ring()
                    && self.tangent.contains(&(piece.edge, k, l.edge().id())) == along
            })
        };
        // Beyond a change of support the support of the piece need not hold the vertex: the continuation starts on
        // the support of the edge on that side, which does, and crosses a smooth edge onto the support of the piece.
        let origin = support_lanes(edge, piece.convex)[side].face();
        // The edge goes on past v along the chain with the other convexity, rounded by no chain of this round: a saddle.
        // One of the same convexity continues the chain where it is not rounded with it (left out, or refused), and one
        // rounded in this round has a blend that meets this one there. An edge of a later round is as sharp as any
        // while this round is built, and its blend then ends at the face that capped this one.
        let saddle = |l: LaneRef<'_>| {
            let e = l.edge().id();
            of_opposite_convexity(piece.convex, l.edge()) && !self.chains.iter().any(|c| c.edges.contains(&e))
        };
        let (lane, across) = match at_v(support, false) {
            Some(lane) => (lane, false),
            // The support holds v only along the extension of the chain: it goes on past v.
            None if let Some(along) = at_v(support, true) => {
                if !saddle(along) {
                    return Ok(Sought::default());
                }
                return self.cut_by_the_far_cap(piece, side, v, k, (within, on_contact), length);
            }
            None if origin.id() != support.id() => match at_v(origin, false) {
                Some(lane) => (lane, true),
                None => return Ok(Sought::default()),
            },
            None => return Ok(Sought::default()),
        };
        let e = lane.edge();
        if self.chains.iter().any(|c| c.edges.contains(&e.id())) {
            // Rounded itself: no face grows along its continuation, the two blends cut each other instead.
            return Ok(Sought::default());
        }
        let at_start = e.start().is_some_and(|x| x.id() == v);
        let s_v = if at_start { e.t0() } else { e.t1() };
        let Some(beyond) = beyond_vertex(e, s_v, length, at_start, self.along) else {
            return Ok(Sought::default());
        };
        let short = beyond.short.map(|why| (e.id(), why));
        let search = ContinuationSearch {
            contact: piece.contact(side),
            on_contact,
            within,
            end: if k == 0 { edge.t0() } else { edge.t1() },
            edge: e,
            beyond_data: beyond.across,
            curve: beyond.curve,
            s_v,
            on_edge: beyond.range,
            outwards: if at_start {
                Comparison::Less
            } else {
                Comparison::Greater
            },
            length,
        };
        let failed = |(partner, why)| BlendError::IntersectionFailed(BlendCell::Blend(piece.edge), partner, why);
        if across {
            return search
                .across(origin, support)
                .map(|found| Sought { found, short })
                .map_err(failed);
        }
        let tol = search.tol();
        let x = search
            .contact
            .curve
            .intersect_curve(
                &search.curve,
                on_contact.0,
                on_contact.1,
                search.on_edge.0,
                search.on_edge.1,
                tol,
            )
            .map_err(|why| failed((super::SewPartner::Edge(e.id()), why)))?;
        // Strictly inside the segment, the nearest to the end of the chain.
        let nearest = search.nearest(x.points.iter().filter(|p| search.beyond(p.s)).map(|p| (p.t, p)));
        let found = nearest.map(|p| Continued {
            t: p.t,
            s: p.s,
            s_v,
            position: p.position,
            edge: e.id(),
            curve: search.curve.clone(),
            beyond_data: search.beyond_data.clone(),
            tol,
            across: None,
        });
        Ok(Sought { found, short })
    }

    /// Where the face that caps the other side of the blend ends the contact curve `side`, whose support holds the
    /// vertex `v` at the end `k` of the chain only along the extension of the chain: the support goes on past v (the
    /// edge goes on straight past v with the other convexity, where two faces cross), and no edge of its own ends the
    /// curve there. The face that caps is the one beyond the edge of the other support at v, as for that side; it
    /// grows from v along its cut with this support up to the contact curve ([`ContinuationSearch::cut_onto`] from
    /// the corner at v, [`Across`]). The continuation of an edge of the support is that cut where the face that caps
    /// meets the support along an edge at v. None where the other support has no such edge at v, where that edge is
    /// rounded itself (the two blends cut each other), where the face beyond it is this support, or where the cut
    /// does not reach the contact curve inside the support within the reach of the sheet.
    ///
    /// `within` is the segment at that end the meeting lies strictly inside, `on_contact` the range of the contact
    /// curve searched ([`search_on_contact`]), `length` the reach of the sheet beyond v.
    ///
    /// # Errors
    /// [`BlendError::IntersectionFailed`] if an intersection fails.
    ///
    /// # Cost
    /// An intersection of the contact curve with the surface of the face that caps; an intersection of two surfaces.
    fn cut_by_the_far_cap(
        &self,
        piece: &TracedPiece,
        side: usize,
        v: VertexId,
        k: usize,
        (within, on_contact): ((f64, f64), (f64, f64)),
        length: f64,
    ) -> Result<Sought, BlendError> {
        let support = self.world.face(piece.supports[side]);
        let other = self.world.face(piece.supports[1 - side]);
        let Some(y) = other.lanes().map(|l| l.edge()).find(|y| {
            y.id() != piece.edge
                && y.vertices().any(|x| x.id() == v)
                && !y.is_ring()
                && !self.tangent.contains(&(piece.edge, k, y.id()))
        }) else {
            return Ok(Sought::default());
        };
        if self.chains.iter().any(|c| c.edges.contains(&y.id())) {
            return Ok(Sought::default());
        }
        let Some(caps) = y.faces().find(|f| f.id() != other.id()) else {
            return Ok(Sought::default());
        };
        if caps.id() == support.id() {
            return Ok(Sought::default());
        }
        let at_start = y.start().is_some_and(|x| x.id() == v);
        let s_v = if at_start { y.t0() } else { y.t1() };
        let edge = self.world.edge(piece.edge);
        let search = ContinuationSearch {
            contact: piece.contact(side),
            on_contact,
            within,
            end: if k == 0 { edge.t0() } else { edge.t1() },
            edge: y,
            beyond_data: None,
            curve: y.curve().clone(),
            s_v,
            on_edge: (s_v, s_v),
            outwards: if at_start {
                Comparison::Less
            } else {
                Comparison::Greater
            },
            length,
        };
        let vertex = self.world.vertex(v);
        let start = CutStart {
            on: CornerOn::Vertex(v),
            position: vertex.point(),
            tol: floored_tolerance(vertex.tolerance()),
            s: s_v,
        };
        search
            .cut_onto(caps, support, start)
            .map(|found| Sought { found, short: None })
            .map_err(|(partner, why)| BlendError::IntersectionFailed(BlendCell::Blend(piece.edge), partner, why))
    }

    /// The crossings that can still split this contact Curve. The caller owns a copy
    /// so that clipping a contact leaves the evidence for other visits intact.
    ///
    /// # Errors
    /// [`BlendError::IntersectionFailed`] if the crossings fail.
    fn contact_crossings(&mut self, piece: (usize, &TracedPiece), side: usize) -> Result<Vec<Crossing>, BlendError> {
        Ok(self.contact_events(piece, side)?.interior().cloned().collect())
    }

    /// All original crossings, including those at joints. A new piece after a change of
    /// support has no corners assigned by that search and owns no crossings yet.
    ///
    /// # Errors
    /// [`BlendError::IntersectionFailed`] if the crossings fail.
    fn contact_events(
        &mut self,
        (index, piece): (usize, &TracedPiece),
        side: usize,
    ) -> Result<&ContactEvents, BlendError> {
        use std::collections::btree_map::Entry;
        let vacant = match self.crossings.entry((index, side)) {
            Entry::Occupied(known) => return Ok(known.into_mut()),
            Entry::Vacant(slot) => slot,
        };
        let support = piece.supports[side];
        let contact = piece.contact(side);
        let (a, b) = piece.range;
        let tol = contact.tolerance();
        let all = self
            .world
            .face(support)
            .crossings(&contact.curve, &contact.on_support, a, b, tol)
            .map_err(|why| {
                BlendError::IntersectionFailed(BlendCell::Blend(piece.edge), super::SewPartner::Face(support), why)
            })?;
        Ok(vacant.insert(ContactEvents {
            owned: vec![false; all.len()],
            all,
        }))
    }

    /// Decides the end `k` of the piece `index` at the vertex `v` where its chain ends, asked where no cap was found
    /// there: none if beyond v every contact curve leaves its support or is ended by the continuation of an edge (the
    /// faces at the vertex cap the blend, in phase C), if the last place of a contact curve at that end is a meeting
    /// with the contact curve of another blend (a mitre, left to the segments), or if the piece at that end lies
    /// beyond a change of support at or past the vertex; the end at the cross section ([`SectionEnd`]) if a contact
    /// curve stays on its support there and the end face can close the blend: the other contact curve leaves its
    /// support at the end of the chain across an Edge through v in the end plane, or is still inside at
    /// that section even if it leaves on the extended part of the guide.
    ///
    /// # Errors
    /// [`BlendError::NoCap`] where a contact curve stays on its support and the end face cannot close the blend;
    /// [`BlendError::IntersectionFailed`] if a crossing or a continuation fails.
    ///
    /// # Cost
    /// Per side the crossings of its contact curve (kept for the segments) and at most one intersection with the
    /// continuation of an edge. Scan the ends once for another roll at the Vertex.
    fn section_end(
        &mut self,
        pieces: &[TracedPiece],
        ends: &[[PieceEnd; 2]],
        sections: &BTreeMap<(usize, usize), SectionEnd>,
        (i, k): (usize, usize),
        v: VertexId,
        meets: &Meets,
    ) -> Result<Option<FreeClosure>, BlendError> {
        let mut others = ends.iter().enumerate().flat_map(|(j, pair)| {
            pair.iter().enumerate().filter_map(move |(l, end)| {
                ((j, l) != (i, k) && matches!(end, PieceEnd::Open(w) if *w == v)).then_some((j, l))
            })
        });
        let other = others.next();
        let shared = sections.values().any(|s| s.vertex == v) || others.next().is_some();
        let partner = other.filter(|&(j, l)| {
            !shared
                && i != j
                && (0..2)
                    .all(|side| pieces[i].supports[side] == pieces[j].supports[if k == l { 1 - side } else { side }])
        });
        let isolated = !shared && other.is_none();
        let asked = SectionAsked::Fallback {
            can_move: isolated || partner.is_some(),
        };
        let Some(section) = self.end_at_cross_section((i, &pieces[i]), k, v, meets, asked)? else {
            return Ok(None);
        };
        // Either roll can be the one whose guide needs to continue past the Vertex.
        if let Some((j, l)) = partner
            && section.along == [None; 2]
        {
            let mate = match self.end_at_cross_section((j, &pieces[j]), l, v, meets, asked) {
                Ok(found) => found,
                Err(BlendError::NoCap(_)) => None,
                Err(error) => return Err(error),
            };
            if let Some(mate) = mate
                && section.matches(
                    (&pieces[i], k),
                    &mate,
                    (&pieces[j], l),
                    self.world.vertex(v).tolerance(),
                )
            {
                return Ok(Some(FreeClosure {
                    section,
                    mate: Some((j, l, mate)),
                }));
            }
        }
        // A moved end at a shared Vertex cannot be closed independently.
        let edge = self.world.edge(pieces[i].edge);
        let original = if k == 0 { edge.t0() } else { edge.t1() };
        if !isolated && !same_parameter(section.station, original) {
            return Ok(None);
        }
        Ok(Some(FreeClosure { section, mate: None }))
    }

    /// A wall flush with a rim or a crease across the guide bounds the section at that rim.
    /// In either case the second contact can still be inside its support at the station.
    /// A Face that bounds both sides caps the band directly.
    ///
    /// # Errors
    /// [`BlendError::IntersectionFailed`] if a crossing fails.
    ///
    /// # Cost
    /// The Faces at the Vertex, and for a possible end the cached crossings of both contacts.
    fn rim_end(
        &mut self,
        (index, piece): (usize, &TracedPiece),
        k: usize,
        v: VertexId,
        meets: &Meets,
        crease: bool,
    ) -> Result<Option<SectionEnd>, BlendError> {
        let edge = self.world.edge(piece.edge);
        let u = if k == 0 { edge.t0() } else { edge.t1() };
        let Some(tangent) = edge.curve().derivative(u).normalized() else {
            return Ok(None);
        };
        let flush = |f: FaceRef<'_>| {
            matches!(f.surface(), Surface::Plane(plane)
            if plane.frame().z().is_parallel_within(tangent, piece.width, LINEAR_RESOLUTION))
        };
        if !crease && !self.world.vertex(v).faces().any(flush) {
            return Ok(None);
        }
        match self.end_at_cross_section((index, piece), k, v, meets, SectionAsked::AtRim) {
            Ok(section) => {
                Ok(section.filter(|s| s.grows_beside_a_rim_of_another_face() || (crease && s.along.contains(&None))))
            }
            Err(BlendError::NoCap(_)) => Ok(None),
            Err(other) => Err(other),
        }
    }

    /// True if an edge of the support of `side` leaves the vertex `v` towards the point `target` of the contact curve:
    /// the rim of an end face from `v` to there would start along that edge, where the wall of the edge already bounds
    /// the support: the support rises past the wall farther on, so the wall does not reach across the blend.
    fn rim_along_an_edge(&self, piece: &TracedPiece, side: usize, v: VertexId, target: Vec3) -> bool {
        let vertex = self.world.vertex(v);
        let Some(towards) = (target - vertex.point()).normalized() else {
            return false;
        };
        self.world.face(piece.supports[side]).lanes().any(|lane| {
            let edge = lane.edge();
            edge.vertices().any(|w| w.id() == v)
                && edge
                    .direction_at(v)
                    .1
                    .is_some_and(|d| d.is_same_direction_within(towards, piece.width, LINEAR_RESOLUTION))
        })
    }

    /// True if a plane face at the vertex `v` at the end `k` of the chain of the convex `piece` lies in the plane of
    /// its cross section there, facing away from the blend. The face that the end face of a convex blend would lean on
    /// grows over it and faces the blend ([`SectionEnd::grows`]); a face turned away has the material of the edge
    /// behind it, on the far side of the plane from the end face (the wall of a notch less deep than the radius, whose
    /// edge with the floor of the notch passes through the cross section): the two would meet back to back in a point
    /// of that floor. A concave blend adds material: its end face looks beyond the end as the face in its plane does,
    /// and joins it.
    fn wall_turned_away(&self, piece: &TracedPiece, k: usize, v: VertexId) -> bool {
        if !piece.convex {
            return false;
        }
        let edge = self.world.edge(piece.edge);
        let u = if k == 0 { edge.t0() } else { edge.t1() };
        let Some(tangent) = edge.curve().derivative(u).normalized() else {
            return false;
        };
        let beyond = if k == 0 { tangent * -1.0 } else { tangent };
        let vertex = self.world.vertex(v);
        vertex.faces().any(|f| {
            let surface = f.surface();
            let (uv, _) = surface.project(vertex.point(), f.uv_box());
            matches!(surface, Surface::Plane(_))
                && f.normal(uv)
                    .is_same_direction_within(beyond, piece.width, LINEAR_RESOLUTION)
        })
    }

    /// The free contact of a convex end where a cylindrical boss rises past its square section.
    /// A straight rim on the cylinder lies along a generator. Its tangent plane contains the rim and
    /// keeps the whole cylinder on the material side. A straight contact can reach that plane just once.
    ///
    /// # Preconditions
    /// The other contact lies on the rim through `v` at this end. Its plane is checked against the entire rim
    /// by the caller.
    ///
    /// # Errors
    /// [`BlendError::NoCap`] where the plane cannot be reached inside the retained contact interval.
    fn tangent_end(
        &self,
        piece: &TracedPiece,
        (k, v, rim): (usize, VertexId, EdgeId),
        free: usize,
        hits: &[Crossing],
        tol: f64,
    ) -> Result<Option<f64>, BlendError> {
        let edge = self.world.edge(rim);
        if edge.is_smooth() || !matches!(edge.curve().plane(tol), CurvePlane::Straight) {
            // Beyond a smooth rim the support continues and nothing rises; a curved rim leaves the tangent plane.
            return Ok(None);
        }
        let Some(boss) = edge.faces().find(|f| !piece.supports.contains(&f.id())) else {
            return Ok(None);
        };
        let contact = piece.contact(free);
        let Curve::Line(line) = &contact.curve else {
            return Ok(None);
        };
        if !matches!(boss.surface(), Surface::Cylinder(_)) || boss.facing() != Facing::Outward {
            return Ok(None);
        }
        let vertex = self.world.vertex(v).point();
        let (at, _) = boss.surface().project(vertex, boss.uv_box());
        let normal = boss.normal(at);
        let guide = self.world.edge(piece.edge);
        let u = if k == 0 { guide.t0() } else { guide.t1() };
        let square = line.eval(u);
        match classify((square - vertex).dot(normal), tol) {
            Comparison::Greater | Comparison::Within => return Ok(None),
            Comparison::Less => {}
        }
        let into = if k == 0 { line.direction() } else { -line.direction() };
        match normal.side_within(into, piece.width, tol) {
            Comparison::Less | Comparison::Within => return Err(BlendError::NoCap(v)),
            Comparison::Greater => {}
        }
        let plane = Plane::new(Frame::new(vertex, normal, edge.leaving(v).1).ok_or(BlendError::NoCap(v))?);
        self.reached_plane(piece, (k, v), free, &plane, hits).map(Some)
    }

    /// Where the contact curve of the side `free` reaches the wall beyond `rim`, the edge through `v` on which the
    /// other contact ends, if that wall grows over the end `k` of the chain: a plane face that looks the way an end
    /// face would, towards the chain of a convex blend and away from that of a concave one. None for any other wall,
    /// and where the contact curve does not reach its plane inside its support ([`Builder::reached_plane`]).
    ///
    /// # Cost
    /// That of [`Builder::reached_plane`].
    fn grown_wall(
        &self,
        piece: &TracedPiece,
        (k, v, rim): (usize, VertexId, EdgeId),
        free: usize,
        hits: &[Crossing],
        tol: f64,
    ) -> Result<Option<f64>, BlendError> {
        let wall = self.world.edge(rim).faces().find(|f| !piece.supports.contains(&f.id()));
        let Some(wall) = wall else {
            return Ok(None);
        };
        let Surface::Plane(plane) = wall.surface() else {
            return Ok(None);
        };
        let guide = self.world.edge(piece.edge);
        let u = if k == 0 { guide.t0() } else { guide.t1() };
        let tangent = guide.curve().derivative(u).normalized().ok_or(BlendError::NoCap(v))?;
        let outward = if (k == 0) == piece.convex { tangent } else { -tangent };
        let normal = plane.frame().z() * wall.facing().normal_sign();
        match normal.side_within(outward, piece.width, tol) {
            Comparison::Greater => {}
            Comparison::Less | Comparison::Within => return Ok(None),
        }
        match self.reached_plane(piece, (k, v), free, plane, hits) {
            Ok(t) => Ok(Some(t)),
            Err(BlendError::NoCap(_)) => Ok(None),
            Err(other) => Err(other),
        }
    }

    /// Whether a plane with the unit normal `normal` closes the blend of `piece` across its edge at the end `k`: it
    /// leans from the cross section by at most half a right angle, the lean beyond which it would run along the blend
    /// more than across it.
    ///
    /// # Cost
    /// A tangent of the edge.
    fn stands_across(&self, piece: &TracedPiece, k: usize, normal: Vec3, tol: f64) -> bool {
        let guide = self.world.edge(piece.edge);
        let u = if k == 0 { guide.t0() } else { guide.t1() };
        let Some(tangent) = guide.curve().derivative(u).normalized() else {
            return false;
        };
        let (across, against) = (normal.cross(tangent).length(), normal.dot(tangent).abs());
        match compare_with_tolerance(across * piece.width, against * piece.width, tol) {
            Comparison::Less | Comparison::Within => true,
            Comparison::Greater => false,
        }
    }

    /// Whether an end face at the end `k` of the chain of `piece` can stand on `rim`, an edge through the vertex `v`,
    /// from there to its parameter `to`, where one contact ends, with `far` the contact point on the other support. The
    /// face is the rim carried along the chord from `v` to `far` ([`EndSurface`]), flat on a straight rim. All along the
    /// rim, on a curved one at the ends of [`RIM_PARTS`] parts of it:
    ///
    /// - it closes the blend across the edge ([`Builder::stands_across`]);
    /// - it leaves the rim strictly inside the material that a convex blend leaves there, or strictly outside the
    ///   material that a concave one adds to. That is so on every side of a rim that opens the other way than the
    ///   blend; at a rim of its own convexity the wall beyond bounds it, and at a smooth rim the Face beyond, which
    ///   continues the support. A wall turned away from the chain (the ledge above the end of an edge) would lie back
    ///   to back with the end face.
    ///
    /// # Cost
    /// O(1) on a straight rim; otherwise a tangent, an opening and a normal per place.
    fn stands_on_rim(
        &self,
        (piece, k): (&TracedPiece, usize),
        (v, rim, to): (VertexId, EdgeId, f64),
        far: Vec3,
        tol: f64,
    ) -> bool {
        let edge = self.world.edge(rim);
        let Some(wall) = edge.faces().find(|f| !piece.supports.contains(&f.id())) else {
            return false;
        };
        let into = far - self.world.vertex(v).point();
        let (from, _) = edge.leaving(v);
        let parts = match edge.curve().plane(tol) {
            CurvePlane::Straight => 0,
            CurvePlane::In(_) | CurvePlane::Spatial => RIM_PARTS,
        };
        let stands_at = |t: f64| {
            let Some(along) = edge.curve().derivative(t).normalized() else {
                return false;
            };
            let across = along
                .cross(into)
                .normalized()
                .is_some_and(|normal| self.stands_across(piece, k, normal, tol));
            if !across {
                return false;
            }
            match (edge.convexity(t), piece.convex) {
                (Convexity::Concave(_), true) | (Convexity::Convex(_), false) => return true,
                (Convexity::Convex(_), true) | (Convexity::Concave(_), false) | (Convexity::Smooth, _) => {}
            }
            let Some(into) = (into - along * into.dot(along)).normalized() else {
                return false;
            };
            let (at, _) = wall.surface().project(edge.curve().eval(t), wall.uv_box());
            let inside = if piece.convex {
                Comparison::Less
            } else {
                Comparison::Greater
            };
            wall.normal(at).side_within(into, piece.width, tol) == inside
        };
        stands_at(from) && (parts == 0 || part_bounds(from, to, parts).skip(1).all(stands_at))
    }

    /// Where the contact curve of `side` first leaves its support past the end `k` of the chain of `piece`, if it does so
    /// in a point of an edge through the vertex `v` there whose wall beyond no other blend of the call works on: the
    /// parameter of that place, the edge and the parameter of the place on it. Another blend on that wall moves the
    /// boundary of the wall beside the edge.
    ///
    /// # Preconditions
    /// At the end of the chain the contact curve lies inside its support; `hits` are its crossings with the boundary of
    /// the support.
    ///
    /// # Cost
    /// O(crossings + edges of the call).
    fn exit_past_end(
        &self,
        piece: &TracedPiece,
        side: usize,
        (k, v): (usize, VertexId),
        hits: &[Crossing],
    ) -> Option<(f64, EdgeId, f64)> {
        let guide = self.world.edge(piece.edge);
        let (u, past) = if k == 0 {
            (guide.t0(), Comparison::Less)
        } else {
            (guide.t1(), Comparison::Greater)
        };
        let first = hits
            .iter()
            .filter(|hit| compare_parameters(hit.t0, u) == past && compare_parameters(hit.t1, u) == past)
            .min_by(|a, b| {
                compare_exact(
                    (a.t0 - u).abs(),
                    (b.t0 - u).abs(),
                    "distances of places on one contact curve from its end; a tie keeps the first in the order of the \
                     curve",
                )
            })?;
        let rim = self
            .world
            .face(piece.supports[side])
            .lane_at(first.lanes[0].lane)
            .edge();
        if !first.in_a_point() || !crosses_within(first, piece.range) || rim.vertices().all(|w| w.id() != v) {
            return None;
        }
        let mut others = self
            .chains
            .iter()
            .flat_map(|chain| &chain.edges)
            .chain(self.later)
            .filter(|&&edge| edge != piece.edge);
        let is_worked_on = others.any(|&edge| {
            self.world
                .edge(edge)
                .faces()
                .any(|f| !piece.supports.contains(&f.id()) && rim.faces().any(|wall| wall.id() == f.id()))
        });
        (!is_worked_on).then(|| (first.t0, rim.id(), first.lanes[0].lane_t0))
    }

    /// The place nearest to the end `k` of the chain of `piece`, at the vertex `v`, where its contact curve of the side
    /// `free` crosses `plane`, an end face through that vertex: inside the support, with no crossing of its boundary
    /// (`hits`) between the end and that place.
    ///
    /// # Errors
    /// [`BlendError::NoCap`] where there is no such place, and where the contact curve touches the plane or runs in it.
    ///
    /// # Cost
    /// An intersection of the contact curve with a plane.
    fn reached_plane(
        &self,
        piece: &TracedPiece,
        (k, v): (usize, VertexId),
        free: usize,
        plane: &Plane,
        hits: &[Crossing],
    ) -> Result<f64, BlendError> {
        let guide = self.world.edge(piece.edge);
        let u = if k == 0 { guide.t0() } else { guide.t1() };
        let contact = piece.contact(free);
        let (lo, hi) = piece.range;
        let met = contact
            .curve
            .intersect_surface(&Surface::Plane(*plane), lo, hi, Box2::unbounded(), contact.tolerance())
            .map_err(|_| BlendError::NoCap(v))?;
        let nearest = met.points.iter().min_by(|a, b| {
            compare_exact(
                (a.t - u).abs(),
                (b.t - u).abs(),
                "distances of places on one contact curve from its end; a tie keeps the first in the order of the curve",
            )
        });
        let Some(place) = nearest.filter(|x| met.sections.is_empty() && x.contact == Contact::Transversal) else {
            return Err(BlendError::NoCap(v));
        };
        let between = Range::spanning(u, place.t);
        let on_support = self
            .world
            .face(piece.supports[free])
            .classify(contact.on_support.eval(place.t));
        if on_support != Containment::Inside || hits.iter().any(|hit| crosses_within(hit, (between.lo(), between.hi())))
        {
            return Err(BlendError::NoCap(v));
        }
        Ok(place.t)
    }

    /// Locate both contacts at the terminal station or at the two exits across a crease.
    /// The Vertex and both contacts determine the plane when at least one rim bounds the end.
    /// The extended contact ranges matter only when no rim has already bounded the end there.
    fn end_at_cross_section(
        &mut self,
        (index, piece): (usize, &TracedPiece),
        k: usize,
        v: VertexId,
        meets: &Meets,
        asked: SectionAsked,
    ) -> Result<Option<SectionEnd>, BlendError> {
        if self.beyond.contains(&(index, 0)) || self.beyond.contains(&(index, 1)) {
            // Beyond a mitre: the part goes.
            return Ok(None);
        }
        let edge = self.world.edge(piece.edge);
        let u = if k == 0 { edge.t0() } else { edge.t1() };
        // An end of the data at the Vertex still supplies the last complete section.
        // A piece beyond a support change need not contain that section.
        let at_limit = matches!(asked, SectionAsked::Fallback { can_move: true })
            && matches!(self.bounded.get(&(piece.edge, k)), Some(DomainLimit::EndOfData))
            && same_parameter([piece.range.0, piece.range.1][k], u);
        if !at_limit && !inside(piece.range.0, piece.range.1, u) {
            return Ok(None);
        }
        let mut crossings: [Vec<Crossing>; 2] = [Vec::new(), Vec::new()];
        let mut stays = [false; 2];
        let mut places = [u; 2];
        let mut leaves_later = [false; 2];
        // Per side, whether the contact curve ends on a rim through the vertex away from the terminal station.
        let mut slanted = [false; 2];
        for side in 0..2 {
            let Some(contact) = &piece.contacts[side] else {
                // A pole or an apex has no contact Curve to intersect with a rim.
                return Ok(None);
            };
            crossings[side] = self.contact_crossings((index, piece), side)?;
            let none = Vec::new();
            let meets = meets.get(&(index, side)).unwrap_or(&none);
            let (from, to, met) = end_range(piece.range, &crossings[side], meets, k);
            // A meeting that begins the mitre at this end, also one with a crossing of the boundary beyond it.
            let mitre = meets
                .iter()
                .any(|m| m.mitre == Some(k) && inside(piece.range.0, piece.range.1, m.t));
            if met || mitre {
                // The contact curve of another blend meets it at the end (B6): the sheets cut each other there, a
                // mitre, which the end at the cross section does not replace.
                return Ok(None);
            }
            let face = self.world.face(piece.supports[side]);
            if asked == SectionAsked::AtCrease {
                // In the direction out of the piece, take the last crossing before the extension ends.
                let (limit, transition) = if k == 0 {
                    (to, Transition::Entering)
                } else {
                    (from, Transition::Leaving)
                };
                let Some(crossing) = crossings[side].iter().find(|c| {
                    c.kind == transition
                        && c.in_a_point()
                        && same_parameter(c.t0, limit)
                        && same_parameter(c.t1, limit)
                        && crosses_within(c, piece.range)
                }) else {
                    return Ok(None);
                };
                places[side] = crossing.t0;
                continue;
            }
            if asked == SectionAsked::AtRim {
                let leaves = crossings[side]
                    .iter()
                    .any(|c| same_parameter(c.t0, u) && same_parameter(c.t1, u));
                stays[side] = !leaves;
                continue;
            }
            let containment = face.classify(contact.on_support.eval((from + to) / 2.0));
            // The final interval can lie entirely beyond the terminal station, even after the
            // contact has crossed the rim twice and returned to the support.
            leaves_later[side] = if k == 0 {
                compare_parameters(to, u) == Comparison::Less
            } else {
                compare_parameters(from, u) == Comparison::Greater
            };
            // The incident rim and the guide end are measured on different Curves. When the short
            // interval between them fits inside their joint tolerance, the contact ends on that rim.
            // Keep the measured crossing for the Lane and the guide station for the cross section.
            if containment == Containment::Outside {
                let t = if k == 0 { to } else { from };
                if let Some(hit) = crossings[side]
                    .iter()
                    .find(|c| c.in_a_point() && same_parameter(c.t0, t) && same_parameter(c.t1, t))
                {
                    let rim = face.lane_at(hit.lanes[0].lane).edge();
                    let tol = rim.tolerance() + contact.tolerance();
                    let interval = Range::spanning(t, u);
                    if !same_parameter(t, u) && rim.vertices().any(|w| w.id() == v) {
                        if classify(contact.curve.bounding_box(interval.lo(), interval.hi()).diagonal(), tol)
                            == Comparison::Within
                        {
                            places[side] = t;
                            leaves_later[side] = false;
                        } else if asked == (SectionAsked::Fallback { can_move: true }) && !leaves_later[side] {
                            places[side] = t;
                            slanted[side] = true;
                        }
                    }
                }
            }
            if leaves_later[side] || containment == Containment::Outside {
                continue;
            }
            if self.continued((index, piece), side, v, k, (from, to))?.is_some() {
                continue;
            }
            if containment != Containment::Inside {
                return Err(BlendError::NoCap(v));
            }
            stays[side] = true;
        }
        if at_limit && stays != [true, true] {
            return Ok(None);
        }
        let asked_for = match asked {
            SectionAsked::Fallback { .. } => stays.contains(&true),
            SectionAsked::AtRim | SectionAsked::AtCrease => stays.contains(&false),
        };
        if !asked_for || (stays.contains(&true) && self.wall_turned_away(piece, k, v)) {
            return Ok(None);
        }
        let vertex = self.world.vertex(v);
        let p = [0, 1].map(|side| piece.contact_point(side, places[side]));
        let tol = vertex.tolerance() + larger_tolerance(piece.contact_tolerance(0), piece.contact_tolerance(1));
        // The opposite contact needs this section. A later exit does not bound it here.
        for side in 0..2 {
            if leaves_later[side] || (asked == SectionAsked::AtRim && stays[side]) {
                let at_end = piece.contact(side).on_support.eval(u);
                if self.world.face(piece.supports[side]).classify(at_end) != Containment::Inside
                    || self.rim_along_an_edge(piece, side, v, p[side])
                {
                    return match asked {
                        SectionAsked::AtRim | SectionAsked::AtCrease => Ok(None),
                        SectionAsked::Fallback { .. } => Err(BlendError::NoCap(v)),
                    };
                }
                stays[side] = true;
            }
        }
        // A contact that leaves its support past the station across a rim through the vertex ends on that rim: a flat
        // end at the station would stand beside the rim and leave a sliver of the support between them.
        let mut p = p;
        let mut past_end = [false; 2];
        if stays == [true, true] && !at_limit && asked == (SectionAsked::Fallback { can_move: true }) {
            let exits = [0, 1].map(|side| self.exit_past_end(piece, side, (k, v), &crossings[side]));
            if let [Some((t, rim, at)), None] | [None, Some((t, rim, at))] = exits {
                let side = usize::from(exits[0].is_none());
                let free = 1 - side;
                let on_rim = piece.contact_point(side, t);
                let straight = matches!(self.world.edge(rim).curve().plane(tol), CurvePlane::Straight);
                let closes = match self.grown_wall(piece, (k, v, rim), free, &crossings[free], tol)? {
                    Some(t) => {
                        let plane = (on_rim - vertex.point()).cross(piece.contact_point(free, t) - vertex.point());
                        plane
                            .normalized()
                            .is_some_and(|normal| self.stands_across(piece, k, normal, tol))
                    }
                    None => straight && self.stands_on_rim((piece, k), (v, rim, at), p[free], tol),
                };
                if closes {
                    (stays[side], slanted[side], past_end[side]) = (false, true, true);
                    (places[side], p[side]) = (t, on_rim);
                }
            }
        }
        let (station, p) = if stays == [true, true] && matches!(asked, SectionAsked::Fallback { can_move: true }) {
            let search = SectionSearch::Free {
                range: piece.range,
                tolerance: tol,
            };
            let station = closing_place(edge, &piece.blended, k, vertex.point(), search).unwrap_or(u);

            if !same_parameter(station, u) {
                let (lo, hi) = if compare_parameters(station, u) == Comparison::Less {
                    (station, u)
                } else {
                    (u, station)
                };
                for (side, hits) in crossings.iter().enumerate() {
                    let at = piece.contact(side).on_support.eval(station);
                    if self.world.face(piece.supports[side]).classify(at) != Containment::Inside
                        || hits.iter().any(|hit| {
                            compare_parameters(hit.t1, lo) != Comparison::Less
                                && compare_parameters(hit.t0, hi) != Comparison::Greater
                        })
                    {
                        return Err(BlendError::NoCap(v));
                    }
                }
            }
            (station, [0, 1].map(|side| piece.contact_point(side, station)))
        } else {
            (u, p)
        };
        let mut on = [CornerOn::Nothing; 2];
        let mut along = [None; 2];
        for side in (0..2).filter(|&side| !stays[side]) {
            let face = self.world.face(piece.supports[side]);
            let Some(crossing) = crossings[side]
                .iter()
                .find(|c| same_parameter(c.t0, places[side]) && same_parameter(c.t1, places[side]))
            else {
                return Err(BlendError::NoCap(v));
            };
            let span = crossing.lanes[0];
            let x = face.lane_at(span.lane).edge();
            // Where the next edge of the chain lies almost along it and was left out, the blend ends at x, whose
            // support continues tangentially.
            let left_out = self.goes_on_tangentially(piece.edge, k);
            if x.is_smooth() && !left_out && !past_end[side] && asked != SectionAsked::AtCrease {
                // The support continues across x tangentially: the blend changes its support there instead of ending
                // (B2), which the segments resolve or refuse. Past the end of the chain it has ended.
                return Ok(None);
            }
            if !x.vertices().any(|w| w.id() == v) {
                return Err(BlendError::NoCap(v));
            }
            on[side] = match x.vertex_at(span.lane_t0) {
                Some(w) if w == v => return Err(BlendError::NoCap(v)),
                Some(w) => CornerOn::Vertex(w),
                None => CornerOn::Edge(x.id(), span.lane_t0),
            };
            along[side] = Some(x.id());
        }
        let mut p = p;
        let mut oblique = asked == SectionAsked::AtCrease || slanted.contains(&true);
        if let SectionAsked::Fallback { can_move: true } = asked
            && piece.convex
            && stays[0] != stays[1]
        {
            let free = usize::from(stays[1]);
            let rim = along[1 - free].expect("the other contact lies on a rim");
            if let Some(t) = self.tangent_end(piece, (k, v, rim), free, &crossings[free], tol)? {
                places[free] = t;
                p[free] = piece.contact_point(free, t);
                oblique = true;
            }
        }
        // A contact on a rim away from the station: the wall beyond the rim grows over the end, or the end face stands
        // on the rim.
        if let Some(side) = (0..2).find(|&side| slanted[side])
            && let Some(rim) = along[side]
        {
            let free = 1 - side;
            if let Some(t) = self.grown_wall(piece, (k, v, rim), free, &crossings[free], tol)? {
                places[free] = t;
                p[free] = piece.contact_point(free, t);
            } else if !self.stands_on_rim(
                (piece, k),
                (v, rim, self.contact_on_rim(rim, v, on[side])),
                p[free],
                tol,
            ) {
                return Err(BlendError::NoCap(v));
            }
        }
        // A rim or an end of the data fixes the plane through the Vertex and both contacts.
        // Elsewhere two free contacts close in the natural section of the roll.
        let origin = if stays.contains(&false) || at_limit {
            vertex.point()
        } else {
            piece.blended.centre_at(station)
        };
        let Some(normal) = (p[0] - origin).cross(p[1] - origin).normalized() else {
            return Err(BlendError::NoCap(v));
        };
        match classify((vertex.point() - origin).dot(normal), tol) {
            Comparison::Within => {}
            Comparison::Less | Comparison::Greater => return Err(BlendError::NoCap(v)),
        }
        // Out of the material: towards the chain where the blend takes material away, beyond the end where it adds.
        // The plane of the cross section crosses the edge; where its normal is perpendicular to the edge within the
        // tolerance over the width of the strip, the plane runs along the edge: a degenerate end face.
        let tangent = edge.curve().derivative(u).normalized().ok_or(BlendError::NoCap(v))?;
        let towards_chain = if k == 0 { tangent } else { -tangent };
        let outward = if piece.convex { towards_chain } else { -towards_chain };
        let normal = match normal.side_within(outward, piece.width, tol) {
            Comparison::Greater => normal,
            Comparison::Less => -normal,
            // A degenerate end face.
            Comparison::Within => return Err(BlendError::NoCap(v)),
        };
        // A face beyond an edge the end face meets that lies in its plane, with its normal out of the material on the
        // same side, grows over the end face instead.
        let flush = along.map(|x| {
            let beyond = self
                .world
                .edge(x?)
                .faces()
                .find(|f| !piece.supports.contains(&f.id()))?;
            let Surface::Plane(plane) = beyond.surface() else {
                return None;
            };
            let out = plane.frame().z() * beyond.facing().normal_sign();
            let on_plane = match classify((origin - plane.frame().origin()).dot(out), tol) {
                Comparison::Within => true,
                Comparison::Less | Comparison::Greater => false,
            };
            // The same normal by the rule for directions: they part by at most the tolerance over the width of the
            // strip, the extent of the end face, and point the same way (a face whose normal is opposite lies on the
            // other side and does not grow over it).
            let same_normal = out.is_same_direction_within(normal, piece.width, tol);
            (on_plane && same_normal).then(|| (beyond.id(), *plane, beyond.facing()))
        });
        let (plane, facing) = match flush.iter().flatten().next() {
            Some(&(_, plane, facing)) => (plane, facing),
            None => (
                Plane::new(Frame::new(origin, normal, p[0] - origin).ok_or(BlendError::NoCap(v))?),
                Facing::Outward,
            ),
        };
        // A wall that grows already carries its own rim. Every other rim on an existing Edge must lie on the end
        // Surface for the entire part between the Vertex and its contact: in the plane, or carried along the chord to
        // the free contact.
        let leaves_plane = |side: usize| {
            along[side].filter(|_| flush[side].is_none()).filter(|&id| {
                let x = self.world.edge(id);
                let (from, to) = (x.leaving(v).0, self.contact_on_rim(id, v, on[side]));
                let (a, b) = if same_parameter(from, x.t0()) {
                    (from, to)
                } else {
                    (to, from)
                };
                x.curve().in_plane(&plane, a, b).is_none()
            })
        };
        let (surface, facing) = match [0, 1].map(leaves_plane) {
            [None, None] => (EndSurface::Flat(plane), facing),
            [Some(_), Some(_)] => return Err(BlendError::NoCap(v)),
            [Some(rim), None] | [None, Some(rim)] => {
                let free = usize::from(along[0] == Some(rim));
                let to = self.contact_on_rim(rim, v, on[1 - free]);
                if !stays[free]
                    || !matches!(asked, SectionAsked::Fallback { .. })
                    || !self.stands_on_rim((piece, k), (v, rim, to), p[free], tol)
                {
                    return Err(BlendError::NoCap(v));
                }
                // The rim beyond the Vertex as far as the search for the cut with the band reaches.
                let x = self.world.edge(rim);
                let from = x.leaving(v).0;
                let across = p[free] - vertex.point();
                let beyond = beyond_vertex(x, from, across.length(), same_parameter(from, x.t0()), self.along);
                let curve = beyond.map_or_else(|| x.curve().clone(), |b| b.curve);
                let end = EndSurface::ruled(&curve, [from, to], across, tol);
                let facing = match end.normal().side_within(outward, piece.width, tol) {
                    Comparison::Greater => Facing::Outward,
                    Comparison::Less => Facing::Inward,
                    Comparison::Within => return Err(BlendError::NoCap(v)),
                };
                oblique = true;
                (end, facing)
            }
        };
        Ok(Some(SectionEnd {
            trace_range: piece.range,
            station,
            places: oblique.then_some(places),
            vertex: v,
            on,
            along,
            surface,
            facing,
            grows: flush.map(|f| f.map(|(face, _, _)| face)),
        }))
    }

    /// The parameter on `rim`, an Edge through the Vertex `v`, of a contact that ends on it: at `on`, inside it or at its
    /// other Vertex.
    fn contact_on_rim(&self, rim: EdgeId, v: VertexId, on: CornerOn) -> f64 {
        let x = self.world.edge(rim);
        match on {
            CornerOn::Edge(_, t) => t,
            CornerOn::Vertex(w) => {
                assert!(
                    w != v,
                    "a contact lies a strip width from the Vertex where the blend ends"
                );
                x.leaving(w).0
            }
            CornerOn::Nothing => unreachable!("a rim on an Edge has a contact on that Edge"),
        }
    }

    /// The rim of an end Face on an existing Edge, from its Vertex `v` (corner `at_v`) to corner `to`.
    fn edge_rim(&self, x: EdgeId, v: VertexId, at_v: usize, to: usize) -> SheetCurve {
        let e = self.world.edge(x);
        let s_v = e.leaving(v).0;
        let target = self.corners.corners[to];
        assert!(
            match target.on {
                CornerOn::Edge(y, _) => y == x,
                CornerOn::Vertex(_) => true,
                CornerOn::Nothing => false,
            },
            "the end of a rim on an Edge lies on that Edge"
        );
        let s = target.parameter_on(e, e.t0() + e.t1() - s_v);
        SheetCurve::between(
            e.curve().clone(),
            [(s_v, at_v), (s, to)],
            floored_tolerance(e.tolerance()),
            SheetCurveKind::OnEdge(x),
        )
    }

    /// Close a cap beyond the exit from its wall. The exit Edge keeps the Lane of the neighbouring Face.
    /// Its other use, the cut of the band and the continued foot bound the exposed side of the wall.
    ///
    /// # Errors
    /// The support or the wall cannot carry the continued foot within the tolerance of the model.
    ///
    /// # Cost
    /// Two PCurve fits over the foot and three new Lane uses.
    fn wall_section(
        &mut self,
        piece: &TracedPiece,
        section: CapSection,
    ) -> Result<(SheetPiece, EndAttachment), BlendError> {
        let CapSection { end, side, cross, .. } = section;
        let cap = piece.caps[end]
            .as_ref()
            .expect("a section beyond a wall belongs to a cap");
        let segment = if side == 0 {
            &cap.segments[0]
        } else {
            &cap.segments[cap.segments.len() - 1]
        };
        let CapAgainst::Beyond(wall) = segment.against else {
            unreachable!("the section follows the exit from the wall")
        };
        let point = &cap.points[side];
        let CapPointOn::Continued(walked, s, foot) = &point.on else {
            unreachable!("the foot runs inside the support")
        };
        let g = self.world.edge(*walked);
        let far = g
            .vertex_at(foot.s_v)
            .expect("the foot starts at the end of the Edge walked");
        let vertex = self.world.vertex(far);
        let at_far = self
            .corners
            .add(vertex.point(), vertex.tolerance(), CornerOn::Vertex(far));
        let c = &self.curves[cross];
        let [a, b] = [c.start, c.end].map(|x| x.expect("a section has both corners"));
        let (at_point, at_exit) = if segment.forward == (side == 0) { (a, b) } else { (b, a) };
        let CornerOn::Edge(exit, _) = self.corners.corners[at_exit].on else {
            unreachable!("a wall exit pierces the interior of its Edge")
        };
        let face = self.world.face(wall);
        let lane = self.world.edge(exit).lane_in(wall).expect("the exit lies on the wall");
        let support = self.world.face(piece.supports[side]);
        let e = self.world.edge(piece.edge);
        let v = if end == 0 { e.start() } else { e.end() }
            .expect("a capped end has a Vertex")
            .id();
        let cell = BlendCell::End(piece.edge, v);
        let on = |f: FaceRef<'_>| {
            let from = foot.s_v;
            let (lo, hi) = if same_parameter(foot.s_v, g.t0()) {
                (*s, from)
            } else {
                (from, *s)
            };
            foot.curve
                .pcurve_on(f.surface(), lo, hi, false)
                .map_err(|why| BlendError::IntersectionFailed(cell, super::SewPartner::Face(f.id()), why))
        };
        let (on_support, on_wall) = (on(support)?, on(face)?);
        let tol = larger_tolerance(point.tol, larger_tolerance(on_support.1, on_wall.1));
        if exceeds_local_tolerance(tol) {
            return Err(BlendError::ToleranceExceeded(point.position, tol));
        }
        let base = self.curves.len();
        self.curves.push(SheetCurve::between(
            foot.curve.clone(),
            [(foot.s_v, at_far), (*s, at_point)],
            tol,
            SheetCurveKind::EndOn(support.id(), on_support.0),
        ));
        let rim = self.curves.len();
        self.curves.push(self.edge_rim(exit, far, at_far, at_exit));
        let use_from = |curve: usize, from: usize, pcurve: PCurve| SheetUse {
            curve,
            pcurve,
            direction: if self.curves[curve].start == Some(from) {
                Direction::Along
            } else {
                Direction::Against
            },
            proven: None,
        };
        let mut uses = vec![
            use_from(rim, at_far, lane.pcurve().clone()),
            use_from(
                cross,
                at_exit,
                segment
                    .on_face
                    .clone()
                    .expect("a wall carries the section beyond its exit"),
            ),
            use_from(base, at_point, on_wall.0),
        ];
        if uses[0].direction != lane.direction() {
            uses = reversed(&uses);
        }
        let facing = face.facing().reversed();
        let piece = SheetPiece {
            cell,
            loops: vec![align_uses(face.surface(), &uses, &self.curves, facing)],
            surface: face.surface().clone(),
            facing,
            blend: BlendKind::End,
            contacts: Vec::new(),
        };
        Ok((piece, EndAttachment::Wall { face: wall, rim }))
    }

    /// The faces of the body that the Surface of `section` cuts from its vertex to the contact point `target` of the
    /// `side` of `piece`, in this order, each with where the cut leaves it: the face of the blended edge on that side
    /// alone where it is the support of the piece, else also those across the smooth edges up to the support, onto
    /// which the contact has moved along the whole edge.
    ///
    /// # Errors
    /// [`BlendError::NoCap`] where no way over smooth edges leads to the support.
    ///
    /// # Cost
    /// The Surface with the smooth edges of every face passed.
    fn faces_passed(
        &self,
        piece: &TracedPiece,
        side: usize,
        section: &SectionEnd,
        target: Vec3,
    ) -> Result<Vec<(FaceId, Option<RimExit>)>, BlendError> {
        let support = piece.supports[side];
        let v = self.world.vertex(section.vertex);
        let mut face = support;
        if !v.edges().any(|x| x.faces().any(|f| f.id() == support)) {
            let edge = self.world.edge(piece.edge);
            face = support_lanes(edge, piece.convex)[side].face().id();
        }
        let end = section.surface.surface();
        let whole = end.defined_region().unwrap_or_else(Box2::unbounded);
        let mut from = v.point();
        let mut passed: Vec<(FaceId, Option<RimExit>)> = Vec::new();
        while face != support {
            let ahead = target - from;
            let mut exit: Option<(f64, RimExit, FaceId)> = None;
            for lane in self.world.face(face).lanes() {
                let x = lane.edge();
                let Some(beyond) = x.faces().find(|f| f.id() != face).filter(|_| x.is_smooth()) else {
                    continue;
                };
                let met = x
                    .curve()
                    .intersect_surface(&end, x.t0(), x.t1(), whole, x.tolerance())
                    .map_err(|_| BlendError::NoCap(v.id()))?;
                for t in met.points.iter().map(|p| p.t) {
                    let point = x.curve().eval(t);
                    let way = (point - from).dot(ahead);
                    let nearer = exit.as_ref().is_none_or(|(least, _, _)| {
                        let order = compare_exact(way, *least, "ways along one direction, the nearest place first");
                        order == Ordering::Less
                    });
                    let is_ahead = classify(way, x.tolerance() * ahead.length()) == Comparison::Greater;
                    if is_ahead && nearer {
                        let on = x.vertex_at(t).map_or(CornerOn::Edge(x.id(), t), CornerOn::Vertex);
                        exit = Some((way, (point, x.tolerance(), on), beyond.id()));
                    }
                }
            }
            let Some((_, at, beyond)) = exit.filter(|(_, _, f)| passed.iter().all(|(p, _)| p != f)) else {
                return Err(BlendError::NoCap(v.id()));
            };
            from = at.0;
            passed.push((face, Some(at)));
            face = beyond;
        }
        passed.push((support, None));
        Ok(passed)
    }

    /// The rim of the end face `cell` in `end` on `face`, between the corners `from` and `to` of the sheet: the cut of
    /// the two.
    ///
    /// # Errors
    /// [`BlendError::IntersectionFailed`] where no branch of the cut connects the corners.
    fn rim_on(
        &self,
        cell: BlendCell,
        end: &EndSurface,
        face: FaceId,
        (from, to): (usize, usize),
    ) -> Result<SheetCurve, BlendError> {
        let face = self.world.face(face);
        let [a, b] = [from, to].map(|c| self.corners.corners[c]);
        let tol = larger_tolerance(a.tol, b.tol);
        let region = face.uv_box();
        let rim = end
            .cut(face.surface(), region, Some(face), [a.position, b.position], tol)
            .map_err(|why| BlendError::IntersectionFailed(cell, super::SewPartner::Face(face.id()), why))?;
        let (start, end) = if rim.forward { (from, to) } else { (to, from) };
        Ok(SheetCurve {
            curve: rim.curve,
            t0: rim.t0,
            t1: rim.t1,
            start: Some(start),
            end: Some(end),
            tol: larger_tolerance(tol, rim.deviation),
            kind: SheetCurveKind::EndOn(face.id(), rim.on_support),
            beyond_data: None,
        })
    }

    /// The end face of a piece at its end at the cross section `section`, whose cross curve there is the curve
    /// `cross` of the sheet: per side its rims from the vertex to the corner of the cross curve (the edge of the support
    /// along which it meets it, or the cut of the Surface of the end with the support and the faces before it,
    /// [`Builder::faces_passed`]), and the face in that Surface bounded by them, with its normal out of the material.
    ///
    /// # Errors
    /// [`BlendError::IntersectionFailed`] if a rim cannot be found on its face; those of [`Builder::bounded_end`].
    fn end_face(&mut self, piece: &TracedPiece, section: &SectionEnd, cross: usize) -> Result<SheetPiece, BlendError> {
        let v = section.vertex;
        let cell = BlendCell::End(piece.edge, v);
        let vertex = self.world.vertex(v);
        let at_v = self
            .corners
            .add(vertex.point(), vertex.tolerance(), CornerOn::Vertex(v));
        let corners = [self.curves[cross].start, self.curves[cross].end]
            .map(|c| c.expect("the cross curve at an end of a piece runs between corners"));
        // Per side the rims from the vertex to the corner of the cross curve, in this order.
        let mut rims = [Vec::new(), Vec::new()];
        for side in 0..2 {
            let to = corners[side];
            if let Some(x) = section.along[side] {
                self.curves.push(self.edge_rim(x, v, at_v, to));
                rims[side].push(self.curves.len() - 1);
                continue;
            }
            let passed = self.faces_passed(piece, side, section, self.corners.corners[to].position)?;
            let mut from = at_v;
            for (face, exit) in passed {
                let next = match exit {
                    Some((point, tol, on)) => self.corners.add(point, tol, on),
                    None => to,
                };
                let rim = self.rim_on(cell, &section.surface, face, (from, next))?;
                self.curves.push(rim);
                rims[side].push(self.curves.len() - 1);
                from = next;
            }
        }
        self.bounded_end((cell, v), (&section.surface, section.facing), at_v, &rims, cross)
    }

    /// The end face `cell` in `end`, facing `facing`, at the end of a chain at the vertex `v`: per side the `rims`
    /// from the corner `at` to an end of the cross curve `cross`, in this order, and the cross curve between them. Where
    /// `end` is no plane, every curve takes its deviation from it into its tolerance ([`Builder::widen_rim`]).
    ///
    /// # Errors
    /// [`BlendError::IntersectionFailed`] if a rim that is no exact curve in `end` cannot be fitted there; those of
    /// [`Builder::widen_rim`]; [`BlendError::NoCap`] where the face has no area.
    fn bounded_end(
        &mut self,
        (cell, v): (BlendCell, VertexId),
        (end, facing): (&EndSurface, Facing),
        at: usize,
        rims: &[Vec<usize>; 2],
        cross: usize,
    ) -> Result<SheetPiece, BlendError> {
        let surface = end.surface();
        let mut on_end = BTreeMap::new();
        for &curve in rims.iter().flatten().chain([&cross]) {
            let c = &self.curves[curve];
            let pcurve = end
                .pcurve(&c.curve, c.t0, c.t1)
                .map_err(|why| BlendError::IntersectionFailed(cell, super::SewPartner::Sheet(cell), why))?;
            let proven = match end {
                // The least tolerance of an Edge holds a Curve in its plane, which the sheet proves with the others.
                EndSurface::Flat(_) => None,
                EndSurface::Ruled(_) => Some(self.widen_rim(curve, cell, &surface, &pcurve)?),
            };
            on_end.insert(curve, (pcurve, proven));
        }
        let corners = [self.curves[cross].start, self.curves[cross].end]
            .map(|c| c.expect("the cross curve at an end of a piece runs between corners"));
        let apex = self.corners.corners[at];
        let on_end = |curve: usize, direction: Direction| {
            let (pcurve, proven) = on_end[&curve].clone();
            SheetUse {
                curve,
                direction,
                pcurve,
                proven,
            }
        };
        let from_v = |rims: &[usize], curves: &[SheetCurve]| -> Vec<SheetUse> {
            let mut from = at;
            rims.iter()
                .map(|&curve| {
                    let c = &curves[curve];
                    let (direction, next) = if c.start == Some(from) {
                        (Direction::Along, c.end)
                    } else {
                        (Direction::Against, c.start)
                    };
                    from = next.expect("a rim runs between corners");
                    on_end(curve, direction)
                })
                .collect()
        };
        let mut uses = from_v(&rims[0], &self.curves);
        uses.push(on_end(cross, Direction::Along));
        uses.extend(reversed(&from_v(&rims[1], &self.curves)));
        // Counterclockwise about the normal out of the material: the face lies between the vertex and the cross curve.
        let [c0, c1] = corners.map(|c| self.corners.corners[c].position - apex.position);
        let out = end.normal() * facing.normal_sign();
        // The orientation of the triangle of the vertex and both corners, twice its signed area: a corner moved by its
        // tolerance changes it by that times the side opposite, so its tolerance is the sum of the tolerances of the
        // three points times the sum of the sides from the vertex. Within it, the vertex lies on the cross curve and
        // the end face has no area: a degenerate end face.
        let points_tol = apex.tol + corners.iter().map(|&c| self.corners.corners[c].tol).sum::<f64>();
        match classify(c0.cross(c1).dot(out), points_tol * (c0.length() + c1.length())) {
            Comparison::Greater => {}
            Comparison::Less => uses = reversed(&uses),
            Comparison::Within => return Err(BlendError::NoCap(v)),
        }
        Ok(SheetPiece {
            cell,
            loops: vec![align_uses(&surface, &uses, &self.curves, facing)],
            surface,
            facing,
            blend: BlendKind::End,
            contacts: Vec::new(),
        })
    }

    /// Widens the curve `curve` of the sheet, and the corners at its ends, to its distance from `surface` at equal
    /// parameters, where `pcurve` is its curve on that Surface, the one of the piece `cell`. Returns the proof.
    ///
    /// # Errors
    /// Those of [`SheetCurve::widen_to_surface`]; [`BlendError::ToleranceExceeded`] where a corner cannot take it.
    fn widen_rim(
        &mut self,
        curve: usize,
        cell: BlendCell,
        surface: &Surface,
        pcurve: &PCurve,
    ) -> Result<Proof, BlendError> {
        let c = &mut self.curves[curve];
        let proof = c.widen_to_surface(cell, surface, pcurve)?;
        for (corner, t) in [(c.start, c.t0), (c.end, c.t1)] {
            let corner = corner.expect("a rim of an end Face runs between corners");
            let at = pcurve.eval_on(surface, t);
            let enclosed = self.corners.enclose(corner, at, 0.0);
            if exceeds_local_tolerance(enclosed) {
                return Err(BlendError::ToleranceExceeded(at, enclosed));
            }
        }
        Ok(proof)
    }

    /// The cross curve of the flat side `flat` of `corner`: the great arc of its ball between the touches on the two
    /// faces, the shorter one.
    fn flat_cross(&mut self, corner: &SphereCorner, flat: &FlatEnd) -> usize {
        let centre = corner.sphere.frame().origin();
        let ends = [0, 1].map(|side| {
            let point = corner.touch(flat.faces[side]);
            let on = flat.along[side].map_or(CornerOn::Nothing, |x| {
                let edge = self.world.edge(x);
                CornerOn::Edge(x, edge.curve().project(point, edge.t0(), edge.t1()).0)
            });
            (point, self.corners.add(point, LINEAR_RESOLUTION, on))
        });
        let [a, b] = ends.map(|(point, _)| point - centre);
        let axis = a.cross(b);
        let frame = Frame::new(centre, axis, a).expect("the touches of a ball on two faces at an edge lie apart");
        let circle = Curve::Circle(Circle::new(frame, corner.sphere.radius()));
        self.curves.push(SheetCurve::between(
            circle,
            [(0.0, ends[0].1), (a.angle_about(b, frame.z()), ends[1].1)],
            LINEAR_RESOLUTION,
            SheetCurveKind::Section,
        ));
        self.curves.len() - 1
    }

    /// The end face of the flat side `flat` of a corner, whose cross curve is the curve `cross` of the sheet.
    ///
    /// # Errors
    /// [`BlendError::IntersectionFailed`] where a rim cannot be found on its face; those of [`Builder::bounded_end`].
    fn flat_end_face(&mut self, flat: &FlatEnd, cross: usize) -> Result<SheetPiece, BlendError> {
        let cell = BlendCell::End(flat.edge, flat.vertex);
        let (position, tol) = match flat.on {
            CornerOn::Edge(x, t) => (self.world.edge(x).curve().eval(t), self.world.edge(x).tolerance()),
            CornerOn::Vertex(_) | CornerOn::Nothing => {
                let vertex = self.world.vertex(flat.vertex);
                (vertex.point(), vertex.tolerance())
            }
        };
        let at = self.corners.add(position, tol, flat.on);
        let ends = [self.curves[cross].start, self.curves[cross].end]
            .map(|c| c.expect("the cross curve of a flat side runs between corners"));
        let mut rims = [Vec::new(), Vec::new()];
        let end = EndSurface::Flat(flat.plane);
        for side in 0..2 {
            let rim = match flat.along[side] {
                Some(x) => self.edge_rim(x, flat.vertex, at, ends[side]),
                None => self.rim_on(cell, &end, flat.faces[side], (at, ends[side]))?,
            };
            self.curves.push(rim);
            rims[side].push(self.curves.len() - 1);
        }
        self.bounded_end((cell, flat.vertex), (&end, Facing::Outward), at, &rims, cross)
    }

    /// The corner face of `corner` (B5): one loop over the cross curves `joints` at the ends `arcs` (piece, end) of the
    /// blends there and the cross curve of its flat side, each run against its use in the loop of its blend among `pieces` and with its curve on the
    /// sphere, chained at the points where the sphere touches the faces; its normal out of the material, outward for a
    /// convex corner. The tolerance of each cross curve and its ends covers the distance to its lane on the
    /// sphere at equal parameters, as at a joint between two blends.
    ///
    /// # Errors
    /// [`BlendError::IntersectionFailed`] if the curve of a cross curve on the sphere cannot be fitted.
    /// [`BlendError::ToleranceExceeded`] if its lane lies beyond the largest local tolerance.
    /// [`BlendError::CornerFailed`] if the cross curves do not close a ring through the touch points.
    ///
    /// # Cost
    /// Per blend at the corner the curve of its cross curve on the sphere; the chaining O(k²) for k blends.
    fn corner_face(
        &mut self,
        corner: &SphereCorner,
        (arcs, flat): (&[(usize, usize)], Option<usize>),
        joints: &BTreeMap<(usize, usize), usize>,
        pieces: &[SheetPiece],
    ) -> Result<SheetPiece, BlendError> {
        let v = corner.vertex;
        let sphere = Surface::Sphere(corner.sphere);
        let mut uses = Vec::with_capacity(arcs.len());
        for &(i, k) in arcs {
            let curve = joints[&(i, k)];
            let direction = pieces[i]
                .loops
                .iter()
                .flatten()
                .find(|u| u.curve == curve)
                .expect("the cross curve at an end of a blend lies in its loop")
                .direction
                .reversed();
            let c = &mut self.curves[curve];
            let (pcurve, _) = c.curve.pcurve_on(&sphere, c.t0, c.t1, false).map_err(|why| {
                BlendError::IntersectionFailed(BlendCell::Corner(v), super::SewPartner::Sheet(pieces[i].cell), why)
            })?;
            let proof = c.widen_to_surface(BlendCell::Corner(v), &sphere, &pcurve)?;
            for end in [c.start, c.end].into_iter().flatten() {
                let corner = &mut self.corners.corners[end];
                corner.tol = larger_tolerance(corner.tol, c.tol);
            }
            uses.push(SheetUse {
                curve,
                direction,
                pcurve,
                proven: Some(proof),
            });
        }
        if let Some(cross) = flat {
            let c = &self.curves[cross];
            let (pcurve, _) = c.curve.pcurve_on(&sphere, c.t0, c.t1, false).map_err(|why| {
                let cell = BlendCell::Corner(v);
                BlendError::IntersectionFailed(cell, super::SewPartner::Sheet(cell), why)
            })?;
            // The chaining below turns it with its neighbours.
            uses.push(SheetUse {
                curve: cross,
                direction: Direction::Along,
                pcurve,
                proven: None,
            });
        }
        if let Some(inherited) = &corner.inherited {
            let mut crossing: Vec<usize> = arcs
                .iter()
                .flat_map(|arc| {
                    let cross = &self.curves[joints[arc]];
                    [cross.start, cross.end].map(|c| c.expect("the cross section has two ends"))
                })
                .collect();
            crossing.sort_unstable();
            crossing.dedup();
            let touch = match inherited.far {
                FarEnd::Touch(far) => {
                    let far = self.world.vertex(far);
                    Some(
                        self.corners
                            .add(far.point(), far.tolerance(), CornerOn::Vertex(far.id())),
                    )
                }
                FarEnd::Blends | FarEnd::Cut { .. } => None,
            };
            let mut on_the_plane = Vec::new();
            let centre = corner.sphere.frame().origin();
            let circle_of = |face: FaceRef<'_>| {
                cross_circle_about(face.surface(), centre, corner.sphere.radius())
                    .expect("the earlier rounds of an inherited corner are rounds about its centre")
            };
            // Two rounds that continue each other over a smooth edge (a full round in two faces) share one circle,
            // which changes faces where it crosses that edge.
            for (n, &first) in inherited.faces.iter().enumerate() {
                for &second in &inherited.faces[n + 1..] {
                    let common = self
                        .world
                        .face(first)
                        .edges()
                        .find(|e| e.is_smooth() && e.faces().any(|f| f.id() == second));
                    if let Some(common) = common {
                        crossing.push(self.circle_on_rim(common.id(), circle_of(self.world.face(first)), v)?);
                    }
                }
            }
            for &face_id in &inherited.faces {
                let face = self.world.face(face_id);
                let circle = circle_of(face);
                let axis = circle.frame().z();
                let on_contact: Vec<_> = crossing
                    .iter()
                    .copied()
                    .filter(|&c| {
                        let position = self.corners.corners[c].position;
                        match classify((position - centre).dot(axis), LINEAR_RESOLUTION) {
                            Comparison::Within => {
                                // Within the box of the face a point off it projects to the nearest one in the box.
                                let (uv, off) = face.surface().project(position, face.uv_box());
                                classify(off, LINEAR_RESOLUTION) == Comparison::Within
                                    && face.classify(uv) != Containment::Outside
                            }
                            Comparison::Less | Comparison::Greater => false,
                        }
                    })
                    .collect();
                let (from, to) = match (&inherited.far, touch, &on_contact[..]) {
                    (FarEnd::Touch(_), Some(far), &[target]) => (far, target),
                    (FarEnd::Blends, _, &[first, second]) => (first, second),
                    (FarEnd::Cut { rims, .. }, _, &[target]) => {
                        let rim = rims.iter().find(|&&(round, _)| round == face_id);
                        let (_, rim) = rim.ok_or(BlendError::CornerFailed(v))?;
                        let cut = self.circle_on_rim(*rim, circle, v)?;
                        on_the_plane.push(cut);
                        (cut, target)
                    }
                    _ => return Err(BlendError::CornerFailed(v)),
                };
                let start = self.corners.corners[from].position - centre;
                let end = self.corners.corners[to].position - centre;
                let angle = start.angle_about(end, axis);
                let (axis, angle) = match classify(angle * corner.sphere.radius(), LINEAR_RESOLUTION) {
                    Comparison::Less => (-axis, -angle),
                    Comparison::Greater => (axis, angle),
                    Comparison::Within => return Err(BlendError::CornerFailed(v)),
                };
                // The arc between the two ends that lies on the round: the shorter one, or the rest of the circle.
                let failed =
                    |why| BlendError::IntersectionFailed(BlendCell::Corner(v), super::SewPartner::Face(face_id), why);
                let mut on_the_round = None;
                for (axis, angle) in [(axis, angle), (-axis, TAU - angle)] {
                    let frame = Frame::new(centre, axis, start).ok_or(BlendError::CornerFailed(v))?;
                    let curve = Curve::Circle(Circle::new(frame, corner.sphere.radius()));
                    let (on_support, deviation) =
                        arc_on_round(face.surface(), &curve, (centre, axis, start), angle).map_err(failed)?;
                    if face.classify(on_support.eval(angle / 2.0)) != Containment::Outside {
                        on_the_round = Some((curve, angle, on_support, deviation));
                        break;
                    }
                }
                let (curve, angle, on_support, support_deviation) = on_the_round.ok_or(BlendError::CornerFailed(v))?;
                let (on_sphere, sphere_deviation) = curve.pcurve_on(&sphere, 0.0, angle, false).map_err(failed)?;
                let tol = floored_tolerance(larger_tolerance(support_deviation, sphere_deviation));
                let index = self.curves.len();
                self.curves.push(SheetCurve {
                    curve,
                    t0: 0.0,
                    t1: angle,
                    start: Some(from),
                    end: Some(to),
                    tol,
                    kind: SheetCurveKind::Contact(face_id, on_support),
                    beyond_data: None,
                });
                uses.push(SheetUse {
                    curve: index,
                    direction: Direction::Along,
                    pcurve: on_sphere,
                    proven: None,
                });
            }
            if let FarEnd::Cut { plane, vertex, .. } = inherited.far {
                let &[from, to] = &on_the_plane[..] else {
                    return Err(BlendError::CornerFailed(v));
                };
                uses.push(self.rim_on_plane(corner, &sphere, plane, vertex, [from, to])?);
            }
        }
        let ends_of = |u: &SheetUse| {
            let c = &self.curves[u.curve];
            match u.direction {
                Direction::Along => (c.start, c.end),
                Direction::Against => (c.end, c.start),
            }
        };
        for n in 1..uses.len() {
            let (_, end) = ends_of(&uses[n - 1]);
            let next = (n..uses.len())
                .find(|&m| ends_of(&uses[m]).0 == end || ends_of(&uses[m]).1 == end)
                .ok_or(BlendError::CornerFailed(v))?;
            uses.swap(n, next);
            if ends_of(&uses[n]).0 != end {
                uses[n].direction = uses[n].direction.reversed();
            }
        }
        let first = ends_of(&uses[0]).0;
        if ends_of(&uses[uses.len() - 1]).1 != first {
            return Err(BlendError::CornerFailed(v));
        }
        let facing = if corner.convex { Facing::Outward } else { Facing::Inward };
        Ok(SheetPiece {
            cell: BlendCell::Corner(v),
            loops: vec![align_uses(&sphere, &uses, &self.curves, facing)],
            surface: sphere,
            facing,
            blend: BlendKind::Corner,
            contacts: Vec::new(),
        })
    }

    /// The corner of the sheet where the cross circle `circle` crosses the edge `rim` of its round.
    ///
    /// # Errors
    /// [`BlendError::CornerFailed`] at `v` where they do not meet.
    ///
    /// # Cost
    /// One intersection of two curves.
    fn circle_on_rim(&mut self, rim: EdgeId, circle: Circle, v: VertexId) -> Result<usize, BlendError> {
        let e = self.world.edge(rim);
        let failed = BlendError::CornerFailed(v);
        let circle = Curve::Circle(circle);
        let tol = floored_tolerance(e.tolerance());
        let met = e
            .curve()
            .intersect_curve(&circle, e.t0(), e.t1(), 0.0, TAU, tol)
            .map_err(|_| failed.clone())?;
        let [point] = met.points[..] else {
            return Err(failed);
        };
        Ok(self.corners.add(point.position, tol, CornerOn::Edge(rim, point.t)))
    }

    /// The rim of the sphere of `corner` on the plane of the face `plane` between the corners `ends`: the arc of the
    /// circle where the plane cuts the sphere on the side of `vertex`, which it cuts off, a curve of the sheet that
    /// ends the strip on that face.
    ///
    /// # Errors
    /// [`BlendError::CornerFailed`] where the ends do not lie apart on the circle, [`BlendError::IntersectionFailed`]
    /// where the arc has no curve on the plane or the sphere.
    ///
    /// # Cost
    /// Two curves on surfaces.
    fn rim_on_plane(
        &mut self,
        corner: &SphereCorner,
        sphere: &Surface,
        plane: FaceId,
        vertex: VertexId,
        [from, to]: [usize; 2],
    ) -> Result<SheetUse, BlendError> {
        let v = corner.vertex;
        let face = self.world.face(plane);
        let failed = BlendError::CornerFailed(v);
        let Surface::Plane(flat) = face.surface() else {
            return Err(failed);
        };
        let centre = corner.sphere.frame().origin();
        let normal = flat.frame().z();
        let foot = centre - normal * flat.frame().local(centre).z;
        let (a, b) = (self.corners.corners[from].position, self.corners.corners[to].position);
        let start = a - foot;
        let frame = Frame::new(foot, normal, start).ok_or(failed.clone())?;
        let circle = Circle::new(frame, start.length());
        let end = b - foot;
        let angle = start.angle_about(end, normal);
        let cut_off = self.world.vertex(vertex).point();
        let curve = Curve::Circle(circle);
        // Of the two arcs between the ends, the one nearer to the vertex it cuts off. An arc turns at most a whole
        // turn.
        let turn = match compare_exact(
            angle,
            0.0,
            "an angle from atan2, whose sign picks the arc that turns forwards",
        ) {
            Ordering::Less => angle + TAU,
            Ordering::Equal | Ordering::Greater => angle,
        };
        let nearer = compare_exact(
            curve.eval(turn / 2.0).dist(cut_off),
            curve.eval((turn + TAU) / 2.0).dist(cut_off),
            "distances of two opposite points on a circle from a vertex off it, which differ unless it lies on its axis",
        );
        let (t0, t1, start_corner, end_corner) = match nearer {
            Ordering::Less => (0.0, turn, from, to),
            Ordering::Greater | Ordering::Equal => (turn, TAU, to, from),
        };
        let failed = |why| BlendError::IntersectionFailed(BlendCell::Corner(v), super::SewPartner::Face(plane), why);
        let (on_plane, plane_deviation) = curve.pcurve_on(face.surface(), t0, t1, false).map_err(failed)?;
        let (on_sphere, sphere_deviation) = curve.pcurve_on(sphere, t0, t1, false).map_err(failed)?;
        self.curves.push(SheetCurve {
            curve,
            t0,
            t1,
            start: Some(start_corner),
            end: Some(end_corner),
            tol: floored_tolerance(larger_tolerance(plane_deviation, sphere_deviation)),
            kind: SheetCurveKind::EndOn(plane, on_plane),
            beyond_data: None,
        });
        Ok(SheetUse {
            curve: self.curves.len() - 1,
            direction: Direction::Along,
            pcurve: on_sphere,
            proven: None,
        })
    }

    /// The Edge crossed by the contact on `side`. At a Vertex take the first sharp Edge on the way
    /// into the next Face ([`through_vertex`]), or the first Edge if all are smooth or no Face is found.
    fn crossed_edge(&self, piece: &TracedPiece, side: usize, crossing: &Crossing) -> EdgeRef<'w> {
        let support = piece.supports[side];
        let first = self.world.face(support).lane_at(crossing.lanes[0].lane).edge();
        if crossing.lanes.len() < 2 || !crossing.in_a_point() {
            return first;
        }
        through_vertex(self.world, piece.contact_on(side), crossing)
            .and_then(|through| {
                through
                    .crossed
                    .into_iter()
                    .map(|e| self.world.edge(e))
                    .find(|e| !smooth_for_ball(*e, e.leaving(through.vertex).0, piece.radius))
            })
            .unwrap_or(first)
    }

    /// Where the edge `crossed` lies from the crossing on where the contact curve on `side` meets it
    /// ([`place_of_rim`]). At a vertex the crossed edge may be one of another face, which the contact curve does not
    /// meet on its support ([`Builder::crossed_edge`]). No lane tells there on which side of the contact curve the edge
    /// lies: it is taken for one in the strip unless it is square to the chain at the vertex.
    ///
    /// # Cost
    /// One pass over the lanes of the crossing and that of [`place_of_rim`] or [`is_square_to_chain`].
    fn crossed_rim_place(
        &self,
        (piece, side): (&TracedPiece, usize),
        crossing: &Crossing,
        crossed: EdgeRef<'_>,
    ) -> RimPlace {
        let face = self.world.face(piece.supports[side]);
        let met = || {
            crossing
                .lanes
                .iter()
                .map(|span| (face.lane_at(span.lane), span.lane_t0))
        };
        if let Some((rim, at)) = met().find(|(rim, _)| rim.edge().id() == crossed.id()) {
            return place_of_rim(self.world, piece, side, rim, (at, crossing.t0));
        }
        let vertex = met().find_map(|(rim, at)| rim.edge().vertex_at(at));
        let at = vertex
            .filter(|&v| crossed.vertices().any(|x| x.id() == v))
            .map(|v| crossed.leaving(v).0);
        if at.is_some_and(|at| is_square_to_chain(self.world, piece, crossed, (at, crossing.t0))) {
            RimPlace::Square
        } else {
            RimPlace::InStrip
        }
    }

    /// Where the edge `crossed` lies that the strip of `piece` meets beside the contact curve: in the strip, unless it
    /// is square to the chain at its middle ([`RimPlace::Square`]).
    ///
    /// # Cost
    /// A projection onto the blended edge and that of [`is_square_to_chain`].
    fn strip_rim_place(&self, piece: &TracedPiece, crossed: EdgeRef<'_>) -> RimPlace {
        let at = (crossed.t0() + crossed.t1()) / 2.0;
        let edge = self.world.edge(piece.edge);
        let (t, _) = edge.curve().project(crossed.curve().eval(at), edge.t0(), edge.t1());
        if is_square_to_chain(self.world, piece, crossed, (at, t)) {
            RimPlace::Square
        } else {
            RimPlace::InStrip
        }
    }

    /// The resolution of a contact curve that crosses the sharp edge `crossed` of its support, after the table of
    /// overflows: at the end of the chain (the edge meets the vertex where the chain ends, or the crossing lies in the
    /// extension) a notch, which is a cap, unless the edge is a cliff edge; in the middle of the chain a cliff edge if
    /// the convexities are opposite and the options allow it, else a notch if they allow it, else a cliff edge if the
    /// edge is named one. Over an edge outside the strip, by its `place`, and over the rim of a hole no ball rolls: a
    /// notch, where the options allow it.
    ///
    /// # Errors
    /// [`BlendError::Overflow`] if no resolution is allowed; [`BlendUnsupported::Overflow`] where the resolution is a
    /// cliff edge, which needs the support by a curve.
    fn overflow(
        &self,
        piece: &TracedPiece,
        chain: &Chain,
        (crossed, place): (EdgeRef<'_>, RimPlace),
        at_chain_end: bool,
    ) -> Result<(), BlendError> {
        match overflowed(self.options, chain, crossed, OverflowPlace::of(at_chain_end, false)) {
            Overflowed::Notch => Ok(()),
            Overflowed::Kept | Overflowed::Cliff if keeps_or_fails(self.options) => {
                Err(BlendError::Overflow(piece.edge, crossed.id()))
            }
            Overflowed::Kept => Ok(()),
            Overflowed::Cliff
                if self.options.overflow.notch
                    && (place != RimPlace::InStrip || bounds_a_hole_of_a_support(piece, crossed)) =>
            {
                Ok(())
            }
            Overflowed::Cliff => Err(BlendError::Unsupported(BlendUnsupported::Overflow(
                piece.edge,
                crossed.id(),
            ))),
            Overflowed::Refused => Err(BlendError::Overflow(piece.edge, crossed.id())),
        }
    }

    /// The segment from `from` to `to` (parameter and corner) inside or outside the support, by the side of its
    /// middle.
    fn inside_or_off(
        &self,
        face: pm_topology::FaceRef<'_>,
        contact: &ContactCurve,
        from: (f64, usize),
        to: (f64, usize),
    ) -> Segment {
        let middle = (from.0 + to.0) / 2.0;
        let kind = match face.classify(contact.on_support.eval(middle)) {
            Containment::Outside => SheetCurveKind::Off(face.id(), contact.on_support.clone()),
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

    /// The corner between consecutive Lane spans of one contact. Both measured hits must
    /// identify the same Vertex at one parameter of the contact Curve.
    ///
    /// # Errors
    /// [`BlendUnsupported::Overflow`] when the spans overlap or leave a gap, their Edges
    /// have no common Vertex there, or the contact misses that Vertex.
    fn contact_vertex(
        &mut self,
        face: FaceRef<'_>,
        piece: &TracedPiece,
        contact: &ContactCurve,
        left: LaneSpan,
        right: LaneSpan,
    ) -> Result<(f64, usize), BlendError> {
        let before = face.lane_at(left.lane).edge();
        let after = face.lane_at(right.lane).edge();
        let unsupported = || BlendError::Unsupported(BlendUnsupported::Overflow(piece.edge, before.id()));
        let vertex = before.vertex_at(left.lane_t1).ok_or_else(unsupported)?;
        if after.vertex_at(right.lane_t0) != Some(vertex) || !same_parameter(left.t1, right.t0) {
            return Err(unsupported());
        }
        let v = self.world.vertex(vertex);
        let point = contact.curve.eval(left.t1);
        let tol = larger_tolerance(v.tolerance(), contact.tolerance() + point.dist(v.point()));
        if !point.coincides(v.point(), v.tolerance() + contact.tolerance()) {
            return Err(unsupported());
        }
        let corner = self.corners.add(v.point(), tol, CornerOn::Vertex(vertex));
        Ok((left.t1, corner))
    }

    /// The segment where the contact Curve follows one Lane of its support. Reuse its Edge
    /// between the corners with the parameter map onto the contact Curve.
    ///
    /// # Errors
    /// [`BlendUnsupported::Overflow`] if the contact has no interval on this Lane or the
    /// parameters are not related affinely.
    fn along_edge(
        &self,
        face: FaceRef<'_>,
        piece: &TracedPiece,
        contact: &ContactCurve,
        span: LaneSpan,
        from: (f64, usize),
        to: (f64, usize),
    ) -> Result<Segment, BlendError> {
        let edge = face.lane_at(span.lane).edge();
        let unsupported = BlendError::Unsupported(BlendUnsupported::Overflow(piece.edge, edge.id()));
        // Along an edge that is rounded itself (a lid as wide as the radius of the round of its rim) the contact curve
        // bounds no face: the edge goes with its own round, and the blend meets that round where the two blends cross.
        // So the segment lies off the support as the strip of a wider round does, and the sheets cut each other.
        let rounded = self.chains.iter().any(|c| c.edges.contains(&edge.id()));
        if rounded {
            return Ok(Segment {
                t0: from.0,
                t1: to.0,
                start: from.1,
                end: to.1,
                kind: SheetCurveKind::Off(face.id(), contact.on_support.clone()),
                on_edge: None,
            });
        }
        if same_parameter(span.t0, span.t1) || !matches!(contact.on_blend, PCurve::Line2(_)) {
            return Err(unsupported);
        }
        let mut range = (
            smaller_exact(
                span.lane_t0,
                span.lane_t1,
                "the ends of a span on one edge in either order, ordered; a tie changes nothing",
            ),
            larger_exact(
                span.lane_t0,
                span.lane_t1,
                "the ends of a span on one edge in either order, ordered; a tie changes nothing",
            ),
        );
        // On a ring edge the span may run across its seam: the hole beside the round of an arc with a wall as thick as
        // the radius, whose contact curve lies on the part of the circle through the seam. Its ends then bound the rest
        // of the ring, which the middle of the contact curve tells.
        if edge.is_ring() {
            let (middle, _) = edge
                .curve()
                .project(contact.curve.eval((from.0 + to.0) / 2.0), edge.t0(), edge.t1());
            if Range::new(range.0, range.1).holds(middle) != Placement::Within {
                range = (range.1, range.0 + (edge.t1() - edge.t0()));
            }
        }
        let (alpha, beta) = contact
            .curve
            .parameter_map(
                from.0,
                to.0,
                edge.curve(),
                range.0,
                range.1,
                edge.tolerance() + contact.tolerance(),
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
    /// backwards; reversed for a concave blend, whose material lies on the side of the edge. `piece_ends` what lies at
    /// the ends of the piece, `corners` per end the corners of the left and the right contact curve, `closings` per end
    /// the cross curve from left to right (in two parts beside a trimmed piece, split at its apex), `folds` per end the
    /// fold of a trimmed piece beyond a joint there ([`fold_at`]).
    ///
    /// # Errors
    /// Those of [`Builder::segments`] and [`Builder::contact_use`]; [`BlendError::NoSection`] where neither contact curve
    /// of a section tangent to its supports lies on its support anywhere beside the edge.
    fn loop_of(
        &mut self,
        others: &[TracedPiece],
        (index, piece): (usize, &TracedPiece),
        (piece_ends, folds): ([PieceEnd; 2], [Option<FoldAt>; 2]),
        corners: [[usize; 2]; 2],
        closings: [Vec<SheetUse>; 2],
        meets: &Meets,
    ) -> Result<SheetPiece, BlendError> {
        let mut segments: [Vec<Segment>; 2] = [Vec::new(), Vec::new()];
        for (side, out) in segments.iter_mut().enumerate() {
            if piece.contacts[side].is_none() {
                // A pole or an apex: the cross curves at both ends meet in its corner, and the rim has no curve on this
                // side. At a pole the ball touches the support in that point alone, which has to lie on it; an apex
                // touches nothing.
                if piece.apex_on(side).is_none() && !on_support(self.world, piece.contact_at_end(side, 0)) {
                    return Err(BlendError::Unsupported(BlendUnsupported::Surface(piece.edge)));
                }
                continue;
            }
            // The exposed rim can reach the next section before reaching this contact.
            // There is then one shared corner and no contact interval on this piece.
            let (lo, hi) = piece.side_range(side);
            if corners[0][side] == corners[1][side] && same_parameter(lo, hi) {
                continue;
            }
            let empty = Vec::new();
            let meets = meets.get(&(index, side)).unwrap_or(&empty);
            *out = self.segments(
                others,
                (index, piece),
                side,
                (piece_ends, folds),
                [corners[0][side], corners[1][side]],
                meets,
            )?;
            // The same corner can occur twice when a spring crosses a rim at its end. Preserve a
            // closed Curve unless the entire interval lies in the corner. The distance from one
            // endpoint plus the arc length bounds the distance of every point of the interval.
            out.retain(|s| {
                if s.start != s.end {
                    return true;
                }
                if same_parameter(s.t0, s.t1) {
                    return false;
                }
                let corner = &self.corners.corners[s.start];
                let curve = &piece.contact(side).curve;
                if curve.is_longer_than(s.t0, s.t1, corner.tol) {
                    return true;
                }
                let gap = smaller_exact(
                    corner.position.dist(curve.eval(s.t0)),
                    corner.position.dist(curve.eval(s.t1)),
                    "either endpoint gives an upper bound on the distance along the Curve",
                );
                !curve
                    .length(s.t0, s.t1)
                    .is_ok_and(|length| match classify(gap + length, corner.tol) {
                        Comparison::Less | Comparison::Within => true,
                        Comparison::Greater => false,
                    })
            });
        }
        // The two contacts of a capped band can occupy disjoint intervals, both beyond the original Edge.
        // Each cap limits the test on each side at that contact's own end. An uncapped extension belongs to
        // the search only. Where neither side touches its support over the retained run, the radius does not fit. Where
        // one side alone lies off its support everywhere, the overflow of that side is a notch. Only for a section
        // tangent to its supports ([`Blended::contacts_tangential`]): a chamfer touches nothing by construction, and
        // its plane wider than both faces of the edge cuts through to the faces behind them, which the sewing resolves
        // like the overflow of each side alone.
        let (t0, t1) = piece.edge_range(self.world);
        // A piece beside the edge not longer than the parameter resolution is a sliver, with no strip of its own.
        let beside = Range::new(piece.range.0, piece.range.1).overlap(Range::new(t0, t1));
        if let Some(beside) = beside
            && piece.blended.contacts_tangential()
            && !segments.iter().enumerate().any(|(side, parts)| {
                let (a, b) = piece.contact_ends(side).over((beside.lo(), beside.hi()));
                Range::checked(a, b).is_some_and(|held| touches_within(parts, held))
            })
        {
            // Where a contact curve lies along an edge that is rounded itself, the ball does fit (a lid as wide as the
            // radius of the round of its rim): all that is left are hips and ridges of the blends, whose points where
            // three blends meet the sheet does not resolve.
            for side in 0..2 {
                let crossings = self.contact_crossings((index, piece), side)?;
                let face = self.world.face(piece.supports[side]);
                let along_rounded = crossings
                    .iter()
                    .filter(|c| !c.in_a_point())
                    .flat_map(|c| &c.lanes)
                    .map(|l| face.lane_at(l.lane).edge().id())
                    .find(|e| self.chains.iter().any(|c| c.edges.contains(e)));
                if let Some(rounded) = along_rounded {
                    return Err(BlendError::Unsupported(BlendUnsupported::Overflow(piece.edge, rounded)));
                }
            }
            return Err(BlendError::NoSection(
                piece.edge,
                SectionStop::limit((beside.lo() + beside.hi()) / 2.0),
            ));
        }
        let mut sides: [Vec<SheetUse>; 2] = [Vec::new(), Vec::new()];
        let mut contacts = Vec::new();
        for (side, (uses, out)) in sides.iter_mut().zip(segments).enumerate() {
            let blend_side = self.blend_side(piece, side);
            for s in out {
                let used = self.contact_use(piece, side, s)?;
                contacts.push((used.curve, blend_side));
                uses.push(used);
            }
        }
        let [start, end] = closings;
        let mut uses = sides[0].clone();
        uses.extend(end);
        uses.extend(reversed(&sides[1]));
        uses.extend(reversed(&start));
        let chain = &self.chains[piece.chain];
        if !chain.convex {
            uses = reversed(&uses);
        }
        let facing = if chain.convex != piece.blended.normal_reversed {
            Facing::Outward
        } else {
            Facing::Inward
        };
        Ok(SheetPiece {
            cell: BlendCell::Blend(piece.edge),
            surface: piece.blended.surface.clone(),
            facing,
            blend: self.record(piece),
            loops: vec![align_uses(&piece.blended.surface, &uses, &self.curves, facing)],
            contacts,
        })
    }

    /// The side of the blend of `piece` on which its support `side` (0 left, 1 right of the piece, [`support_lanes`])
    /// lies, as its face records it ([`BlendSide`]): on the left of the direction in which the section of the face
    /// reads, seen from outside the material, where the lane of that support on the blended edge runs in that
    /// direction. The face records the own section of the edge ([`Chain::sections`]): the offsets of a chamfer read in
    /// the direction of the chain, a course in that of the edge.
    ///
    /// # Cost
    /// O(log edges of the chain).
    fn blend_side(&self, piece: &TracedPiece, side: usize) -> BlendSide {
        let chain = &self.chains[piece.chain];
        let lane = support_lanes(self.world.edge(piece.edge), piece.convex)[side];
        let reads_along_edge = !chain.sections[&piece.edge].is_chord() || chain.runs_along[&piece.edge];
        if (lane.direction() == Direction::Along) == reads_along_edge {
            BlendSide::Left
        } else {
            BlendSide::Right
        }
    }

    /// The record of the blend face of `piece` ([`BlendKind::Section`]): its own section as given
    /// ([`Chain::recorded`]), the two faces of its blended edge by their names on the sides of the blend
    /// ([`BlendEdge`], [`Self::blend_side`]), the faces of the edge whatever faces the ball touches on the way, and its
    /// call.
    ///
    /// # Cost
    /// O(log edges of the chain).
    fn record(&self, piece: &TracedPiece) -> BlendKind {
        let chain = &self.chains[piece.chain];
        let lanes = support_lanes(self.world.edge(piece.edge), piece.convex);
        let named = |side: usize| lanes[side].face().name().clone();
        let edge = match self.blend_side(piece, 0) {
            BlendSide::Left => BlendEdge::new(named(0), named(1), self.options.recorded()),
            BlendSide::Right => BlendEdge::new(named(1), named(0), self.options.recorded()),
        };
        BlendKind::Section(chain.recorded[&piece.edge].clone(), Some(Arc::new(edge)))
    }
    /// The use of a segment of a contact curve in the loop of its piece, forwards, adding its curve: the contact curve
    /// itself over the segment, or the edge it lies on with the curve of the contact on the blend mapped to the
    /// parameter of the edge.
    fn contact_use(&mut self, piece: &TracedPiece, side: usize, s: Segment) -> Result<SheetUse, BlendError> {
        let contact = piece.contact(side);
        if let (Some(edge), SheetCurveKind::OnEdge(_)) = (piece.rolls_on[side], &s.kind) {
            return self.cliff_use(piece, side, edge, &s);
        }
        if let Some(on_edge) = s.on_edge {
            let (_, alpha, beta) = on_edge;
            let (s0, s1) = ((s.t0 - beta) / alpha, (s.t1 - beta) / alpha);
            let range = (
                smaller_exact(
                    s0,
                    s1,
                    "the ends of a segment on an edge in either order, ordered; a tie changes nothing",
                ),
                larger_exact(
                    s0,
                    s1,
                    "the ends of a segment on an edge in either order, ordered; a tie changes nothing",
                ),
            );
            let along = is_along(alpha);
            let ends = if along { [s.start, s.end] } else { [s.end, s.start] };
            let range = self.between_corners(on_edge.0, range, ends);
            return self.edge_use(piece, contact, on_edge, range, ends.map(Some));
        }
        Ok(self.contact_or_shared(
            &piece.blended.surface,
            contact,
            s.kind,
            (s.t0, s.t1),
            [Some(s.start), Some(s.end)],
        ))
    }

    /// The range of a curve of the sheet on `edge` between the corners `ends`, which lie at about `near` on it: their
    /// parameters there ([`SheetCorner::parameter_on`]), on a ring edge in the turn of `near`. C1 splits the edge at
    /// the corners, not at the places of the ends of a contact curve on it, which lie beside them: a corner between two
    /// pieces is placed by the first of them (1.1·10⁻⁷ away on a rim at a joint of two rounds), and two curves within
    /// their tolerances of each other end 8·10⁻⁶ apart, where the edge has no data any more.
    ///
    /// # Cost
    /// O(1).
    fn between_corners(&self, edge: EdgeId, near: (f64, f64), ends: [usize; 2]) -> (f64, f64) {
        let e = self.world.edge(edge);
        let turn = e.curve().period().filter(|_| e.is_ring());
        let at = |corner: usize, near: f64| {
            let t = self.corners.corners[corner].parameter_on(e, near);
            turn.map_or(t, |period| t + periods_between(t, near, period) * period)
        };
        (at(ends[0], near.0), at(ends[1], near.1))
    }

    /// The use of the contact curve `contact` of a blend on `surface` over `range` between the corners `ends` (none
    /// for a closed curve), forwards: the curve of another blend on the same face that it lies on
    /// ([`Builder::shared_contact`]), or a curve of its own of the given `kind`, added here. The shared curve is used
    /// with its curve on this blend: where both contact curves are lines or circles of folded blends whose parameters
    /// map affinely, the line of this one mapped to the parameter of the other; otherwise the curve on `surface` fitted
    /// to the shared curve ([`GeometricAlgorithmsCurve::pcurve_on`]). Either way the shared curve bounds this blend
    /// only within its distance from it, which its tolerance takes on.
    fn contact_or_shared(
        &mut self,
        surface: &Surface,
        contact: &ContactCurve,
        kind: SheetCurveKind,
        (t0, t1): (f64, f64),
        ends: [Option<usize>; 2],
    ) -> SheetUse {
        if let (SheetCurveKind::Contact(face, _), PCurve::Line2(line)) = (&kind, &contact.on_blend)
            && let Some((curve, alpha, beta)) = self.shared_contact(*face, contact, (t0, t1), ends)
        {
            // The two curves lie on each other within the sum of their tolerances, and the one kept bounds this blend
            // only within its distance from this one: the rounds of a face of twice their radius plus a hair.
            let shared = &self.curves[curve];
            let at: [f64; ON_EDGE_INTERVALS + 1] =
                std::array::from_fn(|k| part_bound(shared.t0, shared.t1, ON_EDGE_INTERVALS, k));
            let off = at
                .iter()
                .map(|&s| shared.curve.eval(s).dist(contact.curve.eval(alpha * s + beta)))
                .fold(0.0, larger_tolerance);
            self.curves[curve].tol = larger_tolerance(self.curves[curve].tol, off + contact.tolerance());
            return SheetUse {
                curve,
                direction: if is_along(alpha) {
                    Direction::Along
                } else {
                    Direction::Against
                },
                pcurve: PCurve::Line2(line.reparametrized(alpha, beta)),
                proven: None,
            };
        }
        if let (SheetCurveKind::Contact(face, _), [Some(start), Some(end)]) = (&kind, ends)
            && start != end
            && let Some(curve) = self.overlapping_contact(*face, contact, (t0, t1), ends)
        {
            let shared = &self.curves[curve];
            if let Ok((pcurve, _)) = shared.curve.pcurve_on(surface, shared.t0, shared.t1, false) {
                let off = shared
                    .curve
                    .deviation_on_surface(surface, &pcurve, shared.t0, shared.t1);
                let along = shared.start == Some(start);
                self.curves[curve].tol = larger_tolerance(self.curves[curve].tol, off + contact.tolerance());
                return SheetUse {
                    curve,
                    direction: if along { Direction::Along } else { Direction::Against },
                    pcurve,
                    proven: None,
                };
            }
        }
        let [start, end] = ends;
        self.curves.push(SheetCurve {
            curve: contact.curve.clone(),
            t0,
            t1,
            start,
            end,
            tol: contact.tolerance(),
            kind,
            beyond_data: None,
        });
        SheetUse {
            curve: self.curves.len() - 1,
            direction: Direction::Along,
            pcurve: contact.on_blend.clone(),
            proven: None,
        }
    }

    /// The use of the edge a contact curve lies on, forwards along the contact, adding the curve of the edge once: over
    /// `range` of the edge between the corners `ends` (none on a ring edge), with the curve of the contact on the blend
    /// mapped to the parameter of the edge by `on_edge`, the edge and the map (α, β) of [`Segment::on_edge`], on the
    /// blend `surface`. The tolerance of the curve is that of the edge, or its distance from the blend where larger.
    ///
    /// # Preconditions
    /// The contact curve is a line of the blend, as [`Builder::along_edge`] and [`on_ring_edge`] check.
    ///
    /// # Errors
    /// The contact must fit the band within its own tolerance. The mapped Lane must fit
    /// within the combined Edge and contact tolerances plus the verified contact deviation.
    /// Both checks report an unverified interval or an excess over the local tolerance limit.
    ///
    /// # Cost
    /// Two interval verifications and a linear search among the Curves of the sheet.
    fn edge_use(
        &mut self,
        piece: &TracedPiece,
        contact: &ContactCurve,
        (edge, alpha, beta): (EdgeId, f64, f64),
        (t0, t1): (f64, f64),
        [start, end]: [Option<usize>; 2],
    ) -> Result<SheetUse, BlendError> {
        let e = self.world.edge(edge);
        let PCurve::Line2(line) = &contact.on_blend else {
            unreachable!("only a folded contact curve is mapped onto an edge, checked by the caller")
        };
        let pcurve = PCurve::Line2(line.reparametrized(alpha, beta));
        // The map joins two spatial Curves within the sum of their tolerances. The
        // image of the contact on the band can differ from its spatial Curve. Bound
        // that second distance independently before verifying the new Lane.
        let partner = super::SewPartner::Sheet(BlendCell::Blend(piece.edge));
        let on_contact = |t| alpha * t + beta;
        let (a, b) = if is_along(alpha) { (t0, t1) } else { (t1, t0) };
        let deviation = partner.verify(
            &contact.curve,
            &piece.blended.surface,
            &contact.on_blend,
            (on_contact(a), on_contact(b)),
            Range::new(0.0, contact.tolerance()),
        )?;
        let limit = pm_numerics::capped_tolerance(
            (pm_numerics::UpperBound::new(e.tolerance() + contact.tolerance())
                + pm_numerics::UpperBound::new(deviation))
            .value(),
        );
        let tol = partner.verify(
            e.curve(),
            &piece.blended.surface,
            &pcurve,
            (t0, t1),
            Range::new(floored_tolerance(e.tolerance()), limit),
        )?;
        // Between other corners it is another curve: two rounds ending apart along one edge, each with its stretch.
        let known = self
            .curves
            .iter()
            .position(|c| matches!(c.kind, SheetCurveKind::OnEdge(x) if x == edge) && c.start == start && c.end == end);
        let curve = match known {
            Some(i) => {
                self.curves[i].tol = larger_tolerance(self.curves[i].tol, tol);
                i
            }
            None => {
                self.curves.push(SheetCurve {
                    curve: e.curve().clone(),
                    t0,
                    t1,
                    start,
                    end,
                    tol,
                    kind: SheetCurveKind::OnEdge(edge),
                    beyond_data: None,
                });
                self.curves.len() - 1
            }
        };
        Ok(SheetUse {
            curve,
            direction: if is_along(alpha) {
                Direction::Along
            } else {
                Direction::Against
            },
            pcurve,
            proven: Some((tol, (t0, t1))),
        })
    }

    /// The use of the closed cliff edge `edge` the ball of the ring `piece` rolls along all the way around on `side`:
    /// the edge whole, with the curve on the blend fitted in its parameter.
    ///
    /// # Errors
    /// [`BlendError::CannotExtend`] if that curve cannot be fitted.
    ///
    /// # Cost
    /// A fit, with a bisection of the contact curve per place.
    fn ring_cliff_use(&mut self, piece: &TracedPiece, side: usize, edge: EdgeId) -> Result<SheetUse, BlendError> {
        let contact = piece.contact(side);
        let e = self.world.edge(edge);
        let (a, b) = piece.range;
        let (s0, s1) = (e.t0(), e.t1());
        let failed = BlendError::CannotExtend(ExtendTarget::Edge(piece.edge), DomainLimit::NoSection);
        // The ball goes around the edge once, in one sense, and the parameters of both differ by no more than that
        // sense and a shift only about a common axis: the contact curve around it is the edge at a uniform rate.
        let tol = e.tolerance() + contact.tolerance();
        let (alpha, beta) = contact
            .curve
            .parameter_map(a, b, e.curve(), s0, s1, tol)
            .ok_or(failed.clone())?;
        let breaks: Vec<f64> = part_bounds(s0, s1, ON_EDGE_INTERVALS).collect();
        let winding = contact.on_blend.eval(alpha * s1 + beta) - contact.on_blend.eval(alpha * s0 + beta);
        let (pcurve, off) = piece
            .blended
            .surface
            .fit_pcurve(breaks, Some(winding), |x| Ok(contact.on_blend.eval(alpha * x + beta)))
            .map_err(|_| failed)?;
        let tol = larger_tolerance(floored_tolerance(e.tolerance()), off + contact.tolerance());
        self.curves.push(SheetCurve {
            curve: e.curve().clone(),
            t0: s0,
            t1: s1,
            start: None,
            end: None,
            tol,
            kind: SheetCurveKind::OnEdge(edge),
            beyond_data: None,
        });
        Ok(SheetUse {
            curve: self.curves.len() - 1,
            direction: if is_along(alpha) {
                Direction::Along
            } else {
                Direction::Against
            },
            pcurve,
            proven: None,
        })
    }

    /// The use of the cliff edge `edge` the ball of `piece` rolls along on `side`, over the segment `s`: the parameter
    /// of the edge is no affine function of u, so the curve on the blend is fitted in the parameter of the edge.
    ///
    /// # Errors
    /// [`BlendError::CannotExtend`] if that curve cannot be fitted, or its corners bound no stretch of the edge (closer
    /// than the parameter resolution, or across each other).
    ///
    /// # Cost
    /// A fit, with a bisection of projections onto the edge per place.
    fn cliff_use(
        &mut self,
        piece: &TracedPiece,
        side: usize,
        edge: EdgeId,
        s: &Segment,
    ) -> Result<SheetUse, BlendError> {
        let contact = piece.contact(side);
        let e = self.world.edge(edge);
        // Every step of the bisections below projects onto the edge, so it is prepared once.
        let projection = PreparedCurve::new(e.curve(), e.t0(), e.t1());
        let foot = |u: f64| projection.project(contact.curve.eval(u)).0;
        // On a ring edge the segment may run across the seam of the ring, where the feet jump by a period: they are
        // counted on from place to place along the segment, from the turn in which its lower end lies in the range of
        // the ring, where C1 splits it.
        let turn = e.curve().period().filter(|_| e.is_ring());
        let next_to = |s: f64, near: f64| turn.map_or(s, |period| s + periods_between(s, near, period) * period);
        let mut places: Vec<(f64, f64)> = Vec::with_capacity(ON_EDGE_INTERVALS + 1);
        for u in part_bounds(s.t0, s.t1, ON_EDGE_INTERVALS) {
            let on = foot(u);
            places.push((u, places.last().map_or(on, |&(_, before)| next_to(on, before))));
        }
        if let (Some(period), Some(&(_, first)), Some(&(_, last))) = (turn, places.first(), places.last()) {
            let lower = smaller_exact(
                first,
                last,
                "the feet of the two ends of a segment on a ring edge, ordered; a tie changes nothing",
            );
            let moved = representative_from(lower, e.t0(), period) - lower;
            places.iter_mut().for_each(|(_, on)| *on += moved);
        }
        let interval = (s.t1 - s.t0) / ON_EDGE_INTERVALS as f64;
        let on_edge = |u: f64| {
            let k = ((u - s.t0) / interval).round() as usize;
            next_to(foot(u), places[k.min(ON_EDGE_INTERVALS)].1)
        };
        let (p0, p1) = (on_edge(s.t0), on_edge(s.t1));
        let along =
            compare_exact(p0, p1, "parameters on one edge, of which the order is the direction") == Ordering::Less;
        let (feet, ends) = if along {
            ((p0, p1), [s.start, s.end])
        } else {
            ((p1, p0), [s.end, s.start])
        };
        let range = self.between_corners(edge, feet, ends);
        let failed = || BlendError::CannotExtend(ExtendTarget::Edge(piece.edge), DomainLimit::NoSection);
        // The corners of a segment shorter than the parameter resolution of the edge, or placed across each other by
        // the pieces before, bound no curve on the edge.
        match compare_parameters(range.0, range.1) {
            Comparison::Less => {}
            Comparison::Within | Comparison::Greater => return Err(failed()),
        }
        // The place on the blend at the parameter x of the edge: the contact point there, found by bisection, since the
        // ball moves along the edge in one sense over a piece.
        let place = |x: f64| {
            let (mut lo, mut hi) = (s.t0, s.t1);
            while !same_parameter(lo, hi) {
                let middle = (lo + hi) / 2.0;
                let short = compare_exact(
                    on_edge(middle),
                    x,
                    "a parameter of the edge against the one asked for, the side of a bisection; a tie is the place",
                ) == if along { Ordering::Less } else { Ordering::Greater };
                if short {
                    lo = middle;
                } else {
                    hi = middle;
                }
            }
            Ok(contact.on_blend.eval(lo))
        };
        let breaks: Vec<f64> = part_bounds(range.0, range.1, ON_EDGE_INTERVALS).collect();
        let (pcurve, off) = piece
            .blended
            .surface
            .fit_pcurve(breaks, None, place)
            .map_err(|_| failed())?;
        let tol = larger_tolerance(floored_tolerance(e.tolerance()), off + contact.tolerance());
        // A curve of its own: another piece may roll along another stretch of the same edge.
        let [start, end] = ends.map(Some);
        self.curves.push(SheetCurve {
            curve: e.curve().clone(),
            t0: range.0,
            t1: range.1,
            start,
            end,
            tol,
            kind: SheetCurveKind::OnEdge(edge),
            beyond_data: None,
        });
        Ok(SheetUse {
            curve: self.curves.len() - 1,
            direction: if along { Direction::Along } else { Direction::Against },
            pcurve,
            proven: None,
        })
    }

    /// The contact curve of another blend on `face` that `contact` over `range` lies on between the same corners (none
    /// for two closed curves), with the map (α, β) from its parameter to that of `contact`: two rounds whose radii add
    /// up to the width of the face between them (a full round). Their contact curves are one curve of the sheet, which
    /// both pieces share; the face lies whole in the strips of both and vanishes, and the blends meet tangentially
    /// along the curve. Only for folded blends, whose contact curves are lines and circles with parameters related
    /// affinely.
    fn shared_contact(
        &self,
        face: FaceId,
        contact: &ContactCurve,
        (t0, t1): (f64, f64),
        mut ends: [Option<usize>; 2],
    ) -> Option<(usize, f64, f64)> {
        ends.sort_unstable();
        self.curves.iter().enumerate().find_map(|(i, c)| {
            let mut other = [c.start, c.end];
            other.sort_unstable();
            match c.kind {
                SheetCurveKind::Contact(f, _) if f == face && other == ends => contact
                    .curve
                    .parameter_map(t0, t1, &c.curve, c.t0, c.t1, c.tol + contact.tolerance())
                    .map(|(alpha, beta)| (i, alpha, beta)),
                _ => None,
            }
        })
    }

    /// The contact curve of another blend on `face` between the same corners `ends` as `contact` over `range` that
    /// lies on it over both whole ranges, within the tolerances of both ([`GeometricAlgorithmsCurve::intersect_curve`]
    /// gives one overlap that covers both): two rounds whose contact curves meet on a face narrower than their strips,
    /// which vanishes between them (a full round), whatever their curves. None where no such curve was added yet or
    /// the curves cannot be intersected.
    ///
    /// # Cost
    /// One intersection of curves per contact curve on the face between the same corners.
    fn overlapping_contact(
        &self,
        face: FaceId,
        contact: &ContactCurve,
        (t0, t1): (f64, f64),
        mut ends: [Option<usize>; 2],
    ) -> Option<usize> {
        ends.sort_unstable();
        self.curves.iter().enumerate().find_map(|(i, c)| {
            let mut other = [c.start, c.end];
            other.sort_unstable();
            if !matches!(c.kind, SheetCurveKind::Contact(f, _) if f == face) || other != ends {
                return None;
            }
            let met = c
                .curve
                .intersect_curve(
                    &contact.curve,
                    c.t0,
                    c.t1,
                    t0,
                    t1,
                    larger_tolerance(c.tol, contact.tolerance()),
                )
                .ok()?;
            // An overlap that covers both curves from end to end: its ends are their ends within the tolerance of the
            // two, compared as points (the parameters of a long overlap of two curves meet the ends only within the
            // tolerance).
            let tol = c.tol + contact.tolerance();
            let at = |x: &Curve, a: f64, b: f64| x.eval(a).coincides(x.eval(b), tol);
            let whole = |o: &&pm_geometric_algorithms::CurveOverlap| {
                let (lo, hi) = if o.same_direction { (o.s0, o.s1) } else { (o.s1, o.s0) };
                at(&c.curve, o.t0, c.t0)
                    && at(&c.curve, o.t1, c.t1)
                    && at(&contact.curve, lo, t0)
                    && at(&contact.curve, hi, t1)
            };
            met.overlaps.iter().find(whole).map(|_| i)
        })
    }
}

/// Whether a curve runs along a curve it is mapped onto with the slope `alpha`, which is never zero, not against it.
fn is_along(alpha: f64) -> bool {
    compare_exact(
        alpha,
        0.0,
        "the slope of an affine map between the parameters of two curves, never zero: its sign is the direction",
    ) == Ordering::Greater
}

/// The ring edge of `face` on which the closed contact curve `contact` of a ring piece lies whole, as `crossings` say:
/// one place over its whole range, along one edge without vertices, on a contact curve that is a line of the blend.
/// Returns the edge and the map (α, β) from its parameter s to that of the contact, t = α·s + β.
///
/// Example: the rim of a disc of height h rounded with r = h. The contact curve on the wall is the other rim; the wall
/// goes as a strip, and the blend meets the face beyond that rim along it. None where the curve meets the boundary in
/// any other way.
fn on_ring_edge(
    face: pm_topology::FaceRef<'_>,
    piece: &TracedPiece,
    contact: &ContactCurve,
    crossings: &[Crossing],
) -> Option<(EdgeId, f64, f64)> {
    let [crossing] = crossings else {
        return None;
    };
    let (a, b) = piece.range;
    if !same_parameter(crossing.t0, a) || !same_parameter(crossing.t1, b) {
        return None;
    }
    let edge = face.lane_at(crossing.lanes.first()?.lane).edge();
    let only_edge = crossing
        .lanes
        .iter()
        .all(|l| face.lane_at(l.lane).edge().id() == edge.id());
    if !only_edge || edge.start().is_some() || !matches!(contact.on_blend, PCurve::Line2(_)) {
        return None;
    }
    let tol = edge.tolerance() + contact.tolerance();
    let (alpha, beta) = contact
        .curve
        .parameter_map(a, b, edge.curve(), edge.t0(), edge.t1(), tol)?;
    Some((edge.id(), alpha, beta))
}

/// Whether the point `p` of the face `support` lies inside the strip of `piece` on it: the cross section of its
/// blend through `p` lies inside its range, and `p` lies nearer to the blended edge there than the contact point
/// on that face. False where `support` is no support of the piece or the cross section cannot be found.
///
/// # Cost
/// The cross section through `p` and one point of the edge and of the contact curve.
pub(super) fn in_strip(world: &World, piece: &TracedPiece, support: FaceId, p: Vec3) -> bool {
    let Some(side) = piece.supports.iter().position(|&f| f == support) else {
        return false;
    };
    let Some(contact) = &piece.contacts[side] else {
        return false;
    };
    let (a, b) = piece.range;
    let Ok(u) = piece.blended.section_through(p, (a + b) / 2.0) else {
        return false;
    };
    if !piece.is_ring() && !inside(a, b, u) {
        return false;
    }
    // The cross section may lie on the continuation of the edge beyond its data, where the blend reads it.
    let e = piece.blended.edge_point(world.edge(piece.edge).curve(), u);
    let tol = contact.tolerance();
    match compare_with_tolerance(p.dist(e), contact.curve.eval(u).dist(e), tol) {
        Comparison::Less => true,
        // On the contact curve within its tolerance: on the rim of the strip, not inside it.
        Comparison::Within | Comparison::Greater => false,
    }
}

/// Whether the place of a crossing lies inside the range (a, b) of a piece: not at its ends, which are corners of
/// their own, and not beyond them.
///
/// A place that ends at the start within the parameter resolution, or begins at the end, lies at that end.
fn crosses_within(crossing: &Crossing, (a, b): (f64, f64)) -> bool {
    !same_parameter(crossing.t0, a)
        && !same_parameter(crossing.t1, b)
        && compare_parameters(crossing.t1, a) == Comparison::Greater
        && compare_parameters(crossing.t0, b) == Comparison::Less
}

/// Replaces the place of `crossings` where a contact curve lies along an edge of its support from the end `end` of its
/// chain (at the parameter `chain_end`, `k` 0 for the start of the chain, 1 for its end) out to the end of the range
/// (a, b), by a hit in a point at that end of the chain, and returns its parameter.
///
/// No ball of the blend stands beyond the end of the chain, so such a run bounds nothing: the contact curve leaves its
/// support there, at the vertex or on the edge, as if it crossed the edge (a wall as high as the radius that rises from
/// a floor: the contact curve on the end face of the wall runs on along the edge of the floor, beyond the wall). The
/// face that caps the blend is the one in whose plane the blend ends, as for any contact curve that leaves its support.
/// A run that begins inside the chain lies along the edge where a ball stands, and stays.
///
/// # Cost
/// O(crossings).
fn left_along_edge(crossings: &mut [Crossing], (a, b): (f64, f64), chain_end: f64, k: usize) -> Option<f64> {
    crossings.iter_mut().find_map(|c| {
        if c.in_a_point() || !matches!(c.kind, Transition::Entering | Transition::Leaving) {
            return None;
        }
        let (range_end, near, outwards) = if k == 0 {
            (c.t0, c.t1, Comparison::Less)
        } else {
            (c.t1, c.t0, Comparison::Greater)
        };
        let reaches = same_parameter(range_end, if k == 0 { a } else { b });
        let beyond_chain = matches!(compare_parameters(near, chain_end), Comparison::Within)
            || compare_parameters(near, chain_end) == outwards;
        if !reaches || !beyond_chain {
            return None;
        }
        let span = if k == 0 { *c.lanes.last()? } else { *c.lanes.first()? };
        let lane_t = if k == 0 { span.lane_t1 } else { span.lane_t0 };
        c.t0 = near;
        c.t1 = near;
        c.lanes = vec![LaneSpan {
            t0: near,
            t1: near,
            lane_t0: lane_t,
            lane_t1: lane_t,
            ..span
        }];
        Some(near)
    })
}

/// The transition by which a contact curve that lies on an edge of its support from the end `end` of the range of its
/// piece (0 at its start, 1 at its end) passes off that edge to the far side of the support: leaving it after the
/// start, entering it before the end, in the order of the parameter.
fn off_the_edge(end: usize) -> Transition {
    if end == 0 {
        Transition::Leaving
    } else {
        Transition::Entering
    }
}

/// Whether a crossing in a point of a contact curve with the loop of its support belongs to the end `from_end` of the
/// range of its piece, a corner of its own (see [`changes`]): the contact curve lies on the edge from that end up to
/// the crossing, and passes it towards that end, or the crossing lies at the end itself. False for a crossing along
/// the boundary and one that no end reaches on its edge.
fn is_own_end(crossing: &Crossing, from_end: Option<usize>, range: (f64, f64)) -> bool {
    crossing.in_a_point()
        && from_end.is_some_and(|end| crossing.kind != off_the_edge(end) || !crosses_within(crossing, range))
}

/// Where a crossing of a contact curve with the loop of its support changes the support of its piece over the range
/// (a, b), with the parameter of the edge of its lane there; `from_end` is the end of the range from which the contact
/// curve lies on that edge up to the crossing (see [`changes`]). The contact curve passes the boundary
/// ([`Transition::Entering`] or [`Transition::Leaving`]), strictly inside the range:
///
/// - from the edge it lies on from an end, off to the far side ([`off_the_edge`]), along a single lane: where it passes
///   off, the end of the place away from that end of the range, whether the crossings see a place along the edge or a
///   point;
/// - otherwise, in a point that no end reaches on its edge: there.
///
/// None for a crossing that passes back towards the end it lies on the edge from (the end's own, see
/// [`is_own_end`]), and for a place along the boundary that no end reaches: a touch along the boundary.
fn change_place(crossing: &Crossing, from_end: Option<usize>, (a, b): (f64, f64)) -> Option<(f64, f64)> {
    if !matches!(crossing.kind, Transition::Entering | Transition::Leaving) {
        return None;
    }
    if from_end.is_some_and(|end| crossing.kind != off_the_edge(end)) {
        return None;
    }
    let (t, lane_t) = match (crossing.in_a_point(), from_end, &crossing.lanes[..]) {
        (true, _, [first, ..]) => (crossing.t0, first.lane_t0),
        (false, Some(0), [span]) => (crossing.t1, span.lane_t1),
        (false, Some(_), [span]) => (crossing.t0, span.lane_t0),
        _ => return None,
    };
    inside(a, b, t).then_some((t, lane_t))
}

/// Where the contact curve of the side `side` of `piece` crosses `crease`, an edge of its support
/// ([`TracedPiece::edge_crossings`]); none where it crosses it nowhere or more than once.
///
/// # Errors
/// [`BlendError::IntersectionFailed`] where the crossings fail.
///
/// # Cost
/// That of [`TracedPiece::edge_crossings`].
fn crease_meeting(
    world: &World,
    piece: &TracedPiece,
    side: usize,
    crease: EdgeId,
) -> Result<Option<EdgeCrossing>, BlendError> {
    let mut on = piece
        .edge_crossings(world, side)?
        .into_iter()
        .filter(|c| c.edge == crease);
    let first = on.next();
    Ok(first.filter(|_| on.next().is_none()))
}

/// The pairs of ends of two pieces (index of the end, 0 at t0, 1 at t1, of each) at a vertex where the chains of both
/// end beyond which both reach (`Open`): the two blends meet there in a mitre. None if there is no such vertex, two
/// where both edges run between the same two vertices (two edges that close a loop, both rounded).
pub(super) fn mitre_ends<'a>(
    first: &'a [PieceEnd; 2],
    second: &'a [PieceEnd; 2],
) -> impl Iterator<Item = (usize, usize)> + 'a {
    (0..2)
        .flat_map(|k| (0..2).map(move |l| (k, l)))
        .filter(|&(k, l)| matches!((first[k], second[l]), (PieceEnd::Open(v), PieceEnd::Open(w)) if v == w))
}

/// Whether the end `k` of piece `p` is the end of its chain at a vertex (`Open`), or joins a part of the same edge
/// beyond a change of support that leads there, at a shared cross section or in a mitre across a crease: a piece split
/// at a change of support in the extension beyond the end of its chain meets the contact curve of the other blend of a
/// mitre on the part before the change.
fn reaches_end(pieces: &[TracedPiece], ends: &[[PieceEnd; 2]], p: usize, k: usize) -> bool {
    match ends[p][k] {
        PieceEnd::Open(_) => true,
        PieceEnd::Joint(q, _) | PieceEnd::Mitre(q, _, _) => pieces[q].edge == pieces[p].edge,
        PieceEnd::Cap | PieceEnd::Section | PieceEnd::RunOut(..) | PieceEnd::Corner(_) | PieceEnd::Around => false,
    }
}

/// The matching section on `a` for the section at `t` on `b`, within the closed range of `a`.
/// The two contacts must agree at the same parameter, in the order of the supports.
fn shared_section(a: &TracedPiece, b: &TracedPiece, t: f64, reversed: bool) -> Option<f64> {
    let other = |side| if reversed { 1 - side } else { side };
    let (lo, hi) = a.range;
    let (s, _) = a.contact(0).curve.project(b.contact_point(other(0), t), lo, hi);
    (0..2)
        .all(|side| {
            let j = other(side);
            a.contact_point(side, s).coincides(
                b.contact_point(j, t),
                a.contact_tolerance(side) + b.contact_tolerance(j),
            )
        })
        .then_some(s)
}

/// The common cross section where two walks over the same pair of supports can stop. Each must reach or pass
/// the other's change of support. Split the intervening band at the middle station on the lower-ID Edge.
/// Both retained intervals must have enough length for two contact Edges.
fn common_station(world: &World, (a, k): (&TracedPiece, usize), (b, h): (&TracedPiece, usize)) -> Option<[f64; 2]> {
    let reversed = k == h;
    let sides = if reversed {
        [b.supports[1], b.supports[0]]
    } else {
        b.supports
    };
    if a.supports != sides
        || [a, b].iter().any(|piece| {
            piece.rolls_on != [None; 2] || (0..2).any(|s| piece.contacts[s].is_none() || piece.apex_on(s).is_some())
        })
    {
        return None;
    }
    let inner = |p: &TracedPiece, end| if end == 0 { p.range.1 } else { p.range.0 };
    let (start, end) = (inner(a, k), inner(b, h));
    let through = shared_section(a, b, end, reversed)?;
    let back = shared_section(b, a, start, reversed)?;
    let u = (through + start) / 2.0;
    let v = shared_section(b, a, u, reversed)?;
    let between = if h == 0 {
        compare_parameters(v, back) == Comparison::Greater
    } else {
        compare_parameters(v, back) == Comparison::Less
    };
    if !between || a.is_within_minimum_size(start, u) || b.is_within_minimum_size(v, end) {
        return None;
    }
    (0..2)
        .all(|s| on_support(world, (a.supports[s], a.contact(s).on_support.eval(u))))
        .then_some([u, v])
}

/// Joins the two continuations from a Vertex when they walk onto a common pair of Faces and pass each
/// other. The unchanged interior joints bound the shared band. A unique match is required before discarding
/// any later changes of support.
///
/// # Cost
/// Linear storage in the number of pieces. Per paired end, a comparison per pair of extension parts and
/// at most three contact projections per pair on the same supports.
fn join_walks(
    world: &World,
    chains: &[Chain],
    pieces: &mut Vec<TracedPiece>,
    ends: &mut Vec<[PieceEnd; 2]>,
    crossings: &mut BTreeMap<(usize, usize), ContactEvents>,
) {
    let mut groups: BTreeMap<VertexId, Vec<(usize, usize)>> = BTreeMap::new();
    for (i, pair) in ends.iter().enumerate() {
        for (k, &end) in pair.iter().enumerate() {
            if let PieceEnd::Open(v) = end {
                groups.entry(v).or_default().push((i, k));
            }
        }
    }
    let mut gone = vec![false; pieces.len()];
    for group in groups.values() {
        let [first, second] = group.as_slice() else { continue };
        let [(i, k), (j, h)] = if pieces[first.0].edge < pieces[second.0].edge {
            [*first, *second]
        } else {
            [*second, *first]
        };
        let (a, b) = (&pieces[i], &pieces[j]);
        if a.edge == b.edge || a.convex != b.convex {
            continue;
        }
        let first = &chains[a.chain].recorded[&a.edge];
        if !first.is_constant() || first != &chains[b.chain].recorded[&b.edge] {
            continue;
        }
        // The last change may lie before the guide Vertex in parameter space. Follow the
        // changes back to the original supports even if the outer piece already spans the Vertex.
        let walk = |index: usize, side: usize| {
            let original = edge_faces(world, &pieces[index]);
            let parts = parts_to_open_end(pieces, ends, index, side, |piece, _| piece.supports == original);
            (original, parts)
        };
        let (from_left, left) = walk(i, k);
        let (from_right, right) = walk(j, h);
        // The inner joint must be a change of support on this Edge. A joint to another selected
        // Edge can bound an unrelated strip on the same pair of Faces.
        let changed = |p: usize, x: usize| {
            let PieceEnd::Joint(t, _) = ends[p][1 - x] else {
                return false;
            };
            pieces[t].edge == pieces[p].edge && pieces[t].supports != pieces[p].supports
        };
        let mut candidate = None;
        'pairs: for (l, &(p, x)) in left.iter().enumerate() {
            for (r, &(q, y)) in right.iter().enumerate() {
                if pieces[p].supports == from_left
                    || pieces[q].supports == from_right
                    || !changed(p, x)
                    || !changed(q, y)
                {
                    continue;
                }
                let Some(at) = common_station(world, (&pieces[p], x), (&pieces[q], y)) else {
                    continue;
                };
                if candidate.is_some() {
                    candidate = None;
                    break 'pairs;
                }
                candidate = Some((l, r, at));
            }
        }
        let Some((l, r, at)) = candidate else { continue };
        let [(p, x), (q, y)] = [left[l], right[r]];

        for &(idx, _) in left[l + 1..].iter().chain(&right[r + 1..]) {
            gone[idx] = true;
        }
        for ((idx, side), (peer, opposite), u) in [((p, x), (q, y), at[0]), ((q, y), (p, x), at[1])] {
            let range = &mut pieces[idx].range;
            if side == 0 {
                range.0 = u;
            } else {
                range.1 = u;
            }
            ends[idx][side] = PieceEnd::Joint(peer, opposite);
            for s in 0..2 {
                if let Some(events) = crossings.get_mut(&(idx, s)) {
                    events.retain_over(*range);
                }
            }
        }
    }
    if gone.contains(&true) {
        let order = PieceOrder::retaining(&gone);
        order.compact(pieces);
        order.compact(ends);
        order.renumber(ends);
        order.contacts(crossings);
    }
}

/// The parts of the extension of piece `i` beyond the end of its chain at its open end `k` (0 at the start of its
/// range, 1 at its end), with the end of each towards the open end: from the part that holds the end of the chain
/// (reaches it inwards, within the parameter resolution or past it) out to piece `i` itself, which comes last. The
/// parts of an edge split at changes of support or cliff edges ([`change_supports`]) join each other; the walk inwards
/// follows the joints to parts of the same edge, and ends at a part that holds the end of the chain or at an end that
/// joins no part of the edge. Piece `i` alone where it holds the end of the chain itself.
///
/// # Preconditions
/// The end `k` of piece `i` is open (`Open`).
///
/// # Cost
/// O(parts of the edge).
fn extension_parts(
    world: &World,
    pieces: &[TracedPiece],
    ends: &[[PieceEnd; 2]],
    i: usize,
    k: usize,
) -> Vec<(usize, usize)> {
    let edge = world.edge(pieces[i].edge);
    let end = if k == 0 { edge.t0() } else { edge.t1() };
    parts_to_open_end(pieces, ends, i, k, |piece, kp| {
        let inner = if kp == 0 { piece.range.1 } else { piece.range.0 };
        match compare_parameters(inner, end) {
            Comparison::Within => true,
            Comparison::Less => kp == 1,
            Comparison::Greater => kp == 0,
        }
    })
}

/// The consecutive parts of one Edge from the first inward part that satisfies `stop` to the open
/// end `k` of piece `i`. Each entry names the end facing outwards. Includes the part where the
/// walk stops, or the whole run if it reaches another Edge first.
///
/// # Preconditions
/// The end of piece `i` at `k` is open.
///
/// # Cost
/// Linear in the number of visited parts.
fn parts_to_open_end(
    pieces: &[TracedPiece],
    ends: &[[PieceEnd; 2]],
    i: usize,
    k: usize,
    stop: impl Fn(&TracedPiece, usize) -> bool,
) -> Vec<(usize, usize)> {
    assert!(
        matches!(ends[i][k], PieceEnd::Open(_)),
        "an extension beyond the end of a chain ends at an open end, got {:?}",
        ends[i][k]
    );
    let mut parts = vec![(i, k)];
    let (mut p, mut kp) = (i, k);
    // A part is visited once: the joints of the parts of an edge form a chain, at most as long as the pieces.
    while parts.len() <= pieces.len() {
        if stop(&pieces[p], kp) {
            break;
        }
        let PieceEnd::Joint(q, kq) = ends[p][1 - kp] else {
            break;
        };
        if pieces[q].edge != pieces[i].edge {
            break;
        }
        (p, kp) = (q, kq);
        parts.push((p, kp));
    }
    parts.reverse();
    parts
}

/// Candidate ends at the meetings on the extensions. Constructed by `Self::at_meetings`.
/// Only retained pieces have meaningful ends. Until every cap fits, the original connectivity stays intact.
struct MitreCuts {
    ends: Vec<[PieceEnd; 2]>,
    gone: Vec<bool>,
}

impl MitreCuts {
    /// Follow both contacts back through the subdivision of each extension. A unique meeting with the
    /// paired run identifies the piece on which to try the cap. A later support change lies beyond it.
    /// Only a resolved interval can separate a meeting from the next joint. At a shared station both
    /// pieces supply boundary incidences. No candidate if the meeting is ambiguous or inseparable.
    ///
    /// # Cost
    /// One copy of the ends and one flag per piece. Each extension is walked once.
    fn at_meetings(
        world: &World,
        pieces: &[TracedPiece],
        ends: &[[PieceEnd; 2]],
        pairs: &MitreEnds,
        meets: &Meets,
    ) -> Option<Self> {
        let mut cuts = Self {
            ends: ends.to_vec(),
            gone: vec![false; pieces.len()],
        };
        for (i, piece) in pieces.iter().enumerate() {
            for (k, &end) in ends[i].iter().enumerate() {
                let PieceEnd::Open(v) = end else { continue };
                let Some(&peer) = pairs.get(&(piece.edge, v)) else {
                    continue;
                };
                let parts = extension_parts(world, pieces, ends, i, k);
                let mut hits = parts.iter().enumerate().flat_map(|(index, &(p, l))| {
                    (0..2)
                        .filter_map(move |s| meets.get(&(p, s)))
                        .flatten()
                        .filter(move |m| m.mitre == Some(l) && pieces[m.partner].edge == peer)
                        .map(move |m| (index, p, l, m.t))
                });
                let Some((index, p, l, t)) = hits.next() else {
                    continue;
                };
                if hits.next().is_some() {
                    return None;
                }
                let beyond = &parts[index + 1..];
                if beyond.is_empty() {
                    continue;
                }
                let (a, b) = pieces[p].range;
                if !inside(a, b, t) || pieces[p].is_within_minimum_size(t, [a, b][l]) {
                    return None;
                }
                cuts.ends[p][l] = end;
                for &(q, _) in beyond {
                    cuts.gone[q] = true;
                }
            }
        }
        Some(cuts)
    }

    /// Commit the cap topology. Remove discarded extensions from each table indexed by piece.
    /// The order of all other pieces and their local parameters stay unchanged.
    ///
    /// # Preconditions
    /// The caps close the retained pieces and reference only those pieces.
    ///
    /// # Cost
    /// One pass over the mask. Removing pieces also requires a pass over the pieces, meetings and overlaps
    /// and a rebuild of the two ordered contact tables from their sorted entries.
    fn apply(
        self,
        pieces: &mut Vec<TracedPiece>,
        ends: &mut Vec<[PieceEnd; 2]>,
        meets: &mut Meets,
        crossings: &mut BTreeMap<(usize, usize), ContactEvents>,
        overlaps: &mut Vec<Overlap>,
    ) {
        *ends = self.ends;
        if !self.gone.contains(&true) {
            return;
        }
        let order = PieceOrder::retaining(&self.gone);
        order.compact(pieces);
        order.compact(ends);
        order.renumber(ends);
        for cap in pieces.iter_mut().flat_map(|p| p.caps.iter_mut().flatten()) {
            for segment in &mut cap.segments {
                if let CapAgainst::Piece(q) = &mut segment.against {
                    *q = order.kept(*q);
                }
            }
        }
        order.contacts(crossings);
        order.contacts(meets);
        for list in meets.values_mut() {
            list.retain(|m| !self.gone[m.partner]);
            for m in list {
                m.partner = order.kept(m.partner);
            }
        }
        overlaps.retain(|&(i, j, _)| !self.gone[i] && !self.gone[j]);
        for (i, j, _) in overlaps {
            *i = order.kept(*i);
            *j = order.kept(*j);
        }
    }
}

/// Order-preserving indices of the pieces remaining after a cut. Established from one mask for all tables.
struct PieceOrder(Vec<Option<usize>>);

impl PieceOrder {
    fn retaining(gone: &[bool]) -> Self {
        let mut indices = 0..;
        Self(
            gone.iter()
                .map(|&removed| if removed { None } else { indices.next() })
                .collect(),
        )
    }

    /// The new index of a retained piece.
    fn kept(&self, i: usize) -> usize {
        self.0[i].expect("a joint or cap of a retained piece names another retained piece")
    }

    /// Restrict a table with one entry per piece to the retained entries.
    fn compact<T>(&self, table: &mut Vec<T>) {
        let mut entries = self.0.iter();
        table.retain(|_| entries.next().expect("one index per piece").is_some());
    }

    /// Update the piece references of the surviving joints.
    fn renumber(&self, ends: &mut [[PieceEnd; 2]]) {
        for e in ends.iter_mut().flatten() {
            if let PieceEnd::Joint(q, _) | PieceEnd::Mitre(q, _, _) = e {
                *q = self.kept(*q);
            }
        }
    }

    /// Restrict the table and remap the piece in each (piece, side) key.
    fn contacts<T>(&self, table: &mut BTreeMap<(usize, usize), T>) {
        *table = std::mem::take(table)
            .into_iter()
            .filter_map(|((i, s), entry)| Some(((self.0[i]?, s), entry)))
            .collect();
    }
}

/// The sides beyond the mitres in `meets`. For a mitre at end k of a piece that joins a part of the same Edge
/// there, that part and every further one on the same side lie beyond the mitre. Their contact curves are
/// free there and their ends are no ends of their own.
///
/// # Cost
/// O(meetings · parts of an edge).
fn beyond_mitres(pieces: &[TracedPiece], ends: &[[PieceEnd; 2]], meets: &Meets) -> BTreeSet<(usize, usize)> {
    let mut out = BTreeSet::new();
    for (&(p, side), list) in meets {
        for m in list {
            let Some(k) = m.mitre else {
                continue;
            };
            let mut at = ends[p][k];
            while let PieceEnd::Joint(q, kq) = at
                && pieces[q].edge == pieces[p].edge
                && out.insert((q, side))
            {
                at = ends[q][1 - kq];
            }
        }
    }
    out
}

/// What lies at the ends of the edge of piece `p`: at its start the start of the part of its edge that begins lowest,
/// at its end the end of the part that ends highest. The parts of an edge split at changes of support
/// ([`change_supports`]) join each other inside it, at shared parameters; two parts that meet in a mitre across a
/// crease overlap there, and an end of a part at such a mitre is no end of the edge.
///
/// # Cost
/// O(pieces).
fn edge_ends(pieces: &[TracedPiece], ends: &[[PieceEnd; 2]], p: usize) -> [PieceEnd; 2] {
    let edge = pieces[p].edge;
    let at_mitre = |q: usize, k: usize| matches!(ends[q][k], PieceEnd::Mitre(r, _, _) if pieces[r].edge == edge);
    let parts = |k: usize| (0..pieces.len()).filter(move |&q| pieces[q].edge == edge && !at_mitre(q, k));
    let first = parts(0)
        .min_by(|&x, &y| {
            compare_exact(
                pieces[x].range.0,
                pieces[y].range.0,
                "the ends of the parts of one edge, split at shared parameters: the extreme one is unique",
            )
        })
        .expect("of two parts that meet in a mitre across a crease the one before begins at no such mitre");
    let last = parts(1)
        .max_by(|&x, &y| {
            compare_exact(
                pieces[x].range.1,
                pieces[y].range.1,
                "the ends of the parts of one edge, split at shared parameters: the extreme one is unique",
            )
        })
        .expect("of two parts that meet in a mitre across a crease the one beyond ends at no such mitre");
    [ends[first][0], ends[last][1]]
}

/// B4 at a mitre: the extension of a piece beyond the end of its chain at a vertex where the chain of another piece
/// ends too, or beyond the crossing of a crease where it meets the part of its blend beyond the crease in a mitre
/// (`PieceEnd::Mitre`, the crossing the end of its chain there), ends halfway between the crossing of their contact
/// curves on a common support nearest to that end (where the mitre begins) and the next crossing of the same two
/// curves beyond it, if there is one within the extension, and not before the end of the chain. `crossed` holds the
/// crossings over the ranges as first traced. Halfway between both crossings the contact curve lies beyond the other
/// one and the sheet beyond the mitre, so a blend along a curved edge that turns on its extension and comes back does
/// not enter the strip of the other blend a second time.
fn mitre_extensions(
    world: &World,
    pieces: &mut [TracedPiece],
    (ends, crease_mitres): (&[[PieceEnd; 2]], &CreaseMitres),
    crossed: &[Crossed],
) {
    for (i, (piece, pair)) in pieces.iter_mut().zip(ends).enumerate() {
        for (k, &end_k) in pair.iter().enumerate() {
            let e = world.edge(piece.edge);
            let sign = if k == 0 { -1.0 } else { 1.0 };
            // The end of the chain: of the Edge at the Vertex, or the crossing of the crease where the part of the
            // blend beyond it begins, with the part it meets there in a mitre.
            let (end, joined) = match end_k {
                PieceEnd::Open(_) => (if k == 0 { e.t0() } else { e.t1() }, None),
                PieceEnd::Mitre(j, _, _) => match crease_mitres.get(&(i, k)) {
                    Some(mitre) => (mitre.at, Some(j)),
                    None => continue,
                },
                PieceEnd::Joint(..)
                | PieceEnd::Cap
                | PieceEnd::Section
                | PieceEnd::Corner(_)
                | PieceEnd::RunOut(..)
                | PieceEnd::Around => continue,
            };
            // A partner can own the meeting on an earlier part of its extension. Crossed::outward
            // follows the run, including through the joints of those parts.
            // Per side and other piece, the parameters of the crossings on this contact Curve.
            let mut crossings: BTreeMap<(usize, usize), Vec<f64>> = BTreeMap::new();
            for c in crossed {
                for side in 0..2 {
                    let (mine, other) = (c.at[side], c.at[1 - side]);
                    let partner = match joined {
                        Some(j) => other.0 == j,
                        None => c.outward.is_some_and(|pair| pair[side] == k),
                    };
                    if mine.0 == i && partner {
                        crossings.entry((mine.1, other.0)).or_default().push(mine.2);
                    }
                }
            }
            for ts in crossings.values() {
                let Some(&first) = ts.iter().min_by(|p, q| {
                    compare_exact(
                        (*p - end).abs(),
                        (*q - end).abs(),
                        "distances in u from the end of the chain, the nearest of which begins the mitre; a tie \
                         keeps the first",
                    )
                }) else {
                    continue;
                };
                let Some(limit) = mitre_limit(end, sign, first, ts.iter().copied()) else {
                    continue;
                };
                let range = &mut piece.range;
                if k == 0 {
                    range.0 = larger_exact(
                        range.0,
                        limit,
                        "an end of a range and a limit on it, the inner of which bounds it; a tie changes nothing",
                    );
                } else {
                    range.1 = smaller_exact(
                        range.1,
                        limit,
                        "an end of a range and a limit on it, the inner of which bounds it; a tie changes nothing",
                    );
                }
            }
        }
    }
}

/// The last segment of a contact curve at the end `k` of the range of its piece: from the place nearest to that end
/// where it meets the boundary of its support (`crossings`) or the contact curve of another blend (`meets`), as the
/// segments of the curve split there, to the end of the range; the whole range without such a place. With whether
/// that place is the meeting with the contact curve of another blend whose chain ends at the same vertex as this end
/// (a mitre); a meeting that begins the mitre at the other end of the piece (the arc of a D-shaped boss whose lines
/// are rounded at one corner only) is no end of this one.
fn end_range(range: (f64, f64), crossings: &[Crossing], meets: &[Meeting], k: usize) -> (f64, f64, bool) {
    let (a, b) = range;
    let places = crossings
        .iter()
        .filter(|c| crosses_within(c, range))
        .map(|c| (c.t0, c.t1, false))
        .chain(
            meets
                .iter()
                .filter(|m| inside(a, b, m.t))
                .map(|m| (m.t, m.t, m.mitre == Some(k))),
        );
    if k == 0 {
        places
            .min_by(|p, q| {
                compare_exact(
                    p.0,
                    q.0,
                    "parameters on one contact curve, the first place of which bounds the last segment; a tie keeps \
                     the first",
                )
            })
            .map_or((a, b, false), |p| (a, p.0, p.2))
    } else {
        places
            .max_by(|p, q| {
                compare_exact(
                    p.1,
                    q.1,
                    "parameters on one contact curve, the last place of which bounds the last segment; a tie keeps \
                     the last",
                )
            })
            .map_or((a, b, false), |p| (p.1, b, p.2))
    }
}

/// Whether a contact curve, by its `segments`, lies on its support somewhere within `range` of its parameter: a segment
/// inside the support or along an edge of it overlaps that range by more than a point.
fn touches_within(segments: &[Segment], range: Range) -> bool {
    segments
        .iter()
        .any(|s| s.kind.on_support() && Range::new(s.t0, s.t1).overlap(range).is_some())
}

/// Where the contact curves of two joined pieces meet at their shared cross curve, at the point p: inside the face if
/// both lie on the same support; on the edge between their supports through p if the support changes there, a vertex
/// at an end of that edge; none if the supports differ without such an edge through p, a change of support the sheet
/// does not resolve. The contact point passes from one support to the other over the edge between them, smooth or
/// sharp: over a smooth edge (the arcs and lines of a rounded rim, whose faces continue each other tangentially at the
/// vertex of the joint; the change of support where a contact curve crosses a smooth edge, [`change_supports`]), and
/// over the cliff edge a ball rolls along, whose contact curve is that edge, where the ball reaches the face beyond it
/// ([`cliff_end`]). On the edge as [`on_edge_within`] decides. Whether the blends of both pieces meet there is asked
/// of the shared cross curve ([`Builder::widen_to_blend`]). Without such an edge the supports are compared only where
/// both contact points lie on them, `uv_a` on `a` and `uv_b` on `b` inside or on the boundary: where one lies off its
/// support, the joint is no change of support, its corner lies on nothing, and the segments of each piece decide the
/// part off its support as everywhere (an overflow, a notch or too big).
fn support_change(
    world: &World,
    (a, uv_a): (FaceId, Vec2),
    (b, uv_b): (FaceId, Vec2),
    p: Vec3,
    (tol, radius): (f64, f64),
) -> Option<CornerOn> {
    if a == b {
        return Some(CornerOn::Nothing);
    }
    let on_edge = world.face(a).lanes().find_map(|lane| {
        let e = lane.edge();
        e.lane_in(b)?;
        on_edge_within(e, p, (tol, radius)).map(|t| CornerOn::on_edge(e, t))
    });
    on_edge.or_else(|| {
        let off = !on_support(world, (a, uv_a)) || !on_support(world, (b, uv_b));
        off.then_some(CornerOn::Nothing)
    })
}

/// Why the pieces `piece` at its end `k` and `other` at its end `l` (0 the start, 1 the end), joined there, share no
/// cross curve. [`BlendUnsupported::Fold`] with the edge of `piece`, if the ball of one of them holds the point at which
/// the other touches the same side of the chain: both points lie on the body, farther apart than a joint carries, so
/// that the ball touches that side twice or cuts it. That is a hollow of the side more tightly curved than the ball,
/// over which the round folds: it goes forward on both sides of the joint, and no single band follows the hollow. A
/// chamfer measured from its edge has no ball, and nothing of that kind follows from its contact points. Otherwise
/// [`BlendUnsupported::Support`]: a change of support at the joint that the sheet does not resolve.
///
/// # Cost
/// Two classifications and the centres of both balls per side.
fn unjoined(world: &World, (piece, k): (&TracedPiece, usize), (other, l): (&TracedPiece, usize)) -> BlendError {
    let u = [piece.range.0, piece.range.1][k];
    let t = [other.range.0, other.range.1][l];
    let unsupported = BlendError::Unsupported(BlendUnsupported::Support(piece.edge, other.edge));
    if piece.blended.edge_chord().is_some() {
        return unsupported;
    }
    let touches_twice = (0..2).any(|side| {
        let theirs = if k == l { 1 - side } else { side };
        let on_a_face = |p: &TracedPiece, side: usize, end: usize| {
            p.rolls_on[side].is_none()
                && p.contacts[side].is_some()
                && p.apex_on(side).is_none()
                && on_support(world, p.contact_at_end(side, end))
        };
        if !on_a_face(piece, side, k) || !on_a_face(other, theirs, l) {
            return false;
        }
        let (p, q) = (piece.contact_point(side, u), other.contact_point(theirs, t));
        let tol = piece.contact_tolerance(side) + other.contact_tolerance(theirs);
        if compare_with_tolerance(p.dist(q), MAX_LOCAL_TOL, tol) != Comparison::Greater {
            return false;
        }
        let holds = |ball: &TracedPiece, at: f64, own: Vec3, point: Vec3| {
            let centre = ball.blended.centre_at(at);
            compare_with_tolerance(centre.dist(point), centre.dist(own), tol) != Comparison::Greater
        };
        holds(piece, u, p, q) || holds(other, t, q, p)
    });
    if touches_twice {
        BlendError::Unsupported(BlendUnsupported::Fold(piece.edge))
    } else {
        unsupported
    }
}

/// Whether the contact point at the place `uv` of the face `support` lies on it, inside or on its boundary, not off
/// it beyond an edge.
///
/// # Cost
/// A classification of `uv` in the face.
fn on_support(world: &World, (support, uv): (FaceId, Vec2)) -> bool {
    world.face(support).classify(uv) != Containment::Outside
}

/// The parameter of `edge` at which the contact point `p` lies on it: within the tolerance `tol` of the contact curve
/// and that of the edge; on an edge smooth for the ball of radius `radius` there ([`smooth_for_ball`]: its faces move
/// the contact points of that ball apart by no more than the largest local tolerance) also up to the largest local
/// tolerance off it, as long as no other edge of the faces of `edge` lies nearer to `p`; none farther off. The one question whether a contact point
/// lies on an edge it crosses: where the support changes at a joint ([`support_change`]) and where a piece rolled on
/// from a change begins on the edge it crossed ([`changes`]). The corner there takes the gap into its tolerance
/// ([`Corners::add`]), which C3 bounds by the largest local tolerance as for every group of points.
///
/// # Cost
/// A projection onto the edge; beyond the tolerances one onto every other edge of its faces.
fn on_edge_within(edge: EdgeRef<'_>, p: Vec3, (tol, radius): (f64, f64)) -> Option<f64> {
    let (t, d) = edge.curve().project(p, edge.t0(), edge.t1());
    // A distance is not negative: within the sum of the tolerances the point lies on the edge.
    match classify(d, tol + edge.tolerance()) {
        Comparison::Less | Comparison::Within => return Some(t),
        Comparison::Greater => {}
    }
    let beyond_bound = compare_exact(
        d,
        MAX_LOCAL_TOL,
        "a gap that a corner takes into its tolerance against the upper bound of a tolerance, which the world checks \
         exactly: at the bound it is allowed",
    ) == Ordering::Greater;
    if beyond_bound || !smooth_for_ball(edge, t, radius) {
        return None;
    }
    let nearer = edge.lanes().flat_map(|lane| lane.face().lanes()).any(|lane| {
        let other = lane.edge();
        other.id() != edge.id()
            && compare_exact(
                other.curve().project(p, other.t0(), other.t1()).1,
                d,
                "distances of a point from edges, the nearer of which it belongs to; on a tie it stays with this one",
            ) == Ordering::Less
    });
    (!nearer).then_some(t)
}

/// The estimated reach in the parameter of the edge `curve` from its end at `t` in the direction `sign`, for the edge
/// and both contact curves of `blended` to cover `length`. On the inner side of a curved edge a contact curve runs
/// slower than the edge, and a cap at a given angle to the cross section crosses it farther along the edge (a round of
/// radius 4 on an arc of radius 44 that its cap meets at 57°: 2.0 widths along the edge, where a straight edge needs
/// 1.6). Measured by the chord of each contact curve over the reach along the edge, scaled once by the length over the
/// shortest chord; the chord is shorter than the arc, so the reach errs on the long side. Where a contact point beyond
/// the end has no cross section, that contact curve does not count; the domain of the surface decides about the
/// extension then.
///
/// # Cost
/// Two contact points per side.
fn contact_reach(blended: &Blended, curve: &Curve, t: f64, sign: f64, length: f64) -> f64 {
    let first = curve.parameter_reach(t, length);
    let shortest = smallest_exact(
        [SupportSide::Left, SupportSide::Right].into_iter().filter_map(|side| {
            let a = blended.contact_at(side, t).ok()?;
            let b = blended.contact_at(side, t + sign * first).ok()?;
            Some(a.dist(b))
        }),
        f64::INFINITY,
        "chords of the contact curves, the shortest of which scales the reach; a tie changes nothing",
    );
    // The reach is scaled only by a chord shorter than the length; at a tie both branches give the same reach, and
    // a chord of no length only guards the division.
    let scaled = compare_exact(
        shortest,
        0.0,
        "a length, not negative, against zero only to guard the division",
    ) == Ordering::Greater
        && compare_exact(
            shortest,
            length,
            "a chord against the length it is to cover: at a tie both branches give the same reach",
        ) == Ordering::Less;
    if scaled { first * length / shortest } else { first }
}

#[cfg(test)]
mod tests {
    use crate::SectionCourses;
    use std::cell::RefCell;
    use std::sync::Arc;

    use pm_geometry::{
        BlendSection, Curve, CurveEval, DomainLimit, EdgeChord, Law, Line2, PCurve, PCurveEval, SectionRejection,
        SectionStop, Surface, SurfaceCurve, SurfaceEval,
    };
    use pm_numerics::{
        Box2, Comparison, LINEAR_RESOLUTION, MAX_LOCAL_TOL, MIN_FEATURE_FACTOR, Range, SolveError, Vec2, Vec3,
        same_parameter,
    };
    use pm_topology::{BodyId, EdgeId, FaceId, VertexId, World};

    use super::{
        BlendError, BlendSurfaceError, BlendUnsupported, Builder, Change, Containment, Continuations, CornerOn,
        Corners, PieceEnd, PiecePlace, PieceRim, RimPlace, Room, SMALLER_BALLS, SectionSearch, SheetCurveKind, Traced,
        TracedPiece, Tracing, beyond_vertex, blend_of_edge, cap_reach, change_place, changes_at_one_cross_section,
        cliff_support, closing_place, end_beyond, end_widths, first_change, fits_nowhere, is_own_end,
        is_square_to_chain, left_along_edge, meets_the_extension, on_edge_within, parts_on_support, place_of_rim,
        reported, support_change, surface_failure, trace, wedge_place,
    };
    use crate::blend::BlendOptions;
    use crate::blend::definition::RunOut;
    use crate::blend::definition::chains_of_whole_edges as chains;
    use crate::blend::sheet::AcrossTheData;
    use crate::blend::stitch::merge_extension;
    use crate::blend_tests::{CAP_EDGE_ROUND, MOUTH_ROUND, rounded_block, rounded_mouth};
    use crate::boolean_tests::{block, column, prism};
    use crate::prelude::*;
    use crate::{BLEND_EXTENSION_LIMIT, BlendChainSpec, BoolOp};
    use pm_face_algorithms::Transition;
    use pm_face_algorithms::prelude::*;
    use pm_geometric_algorithms::prelude::*;
    use pm_oriented_geometry::prelude::*;

    /// The radius of the round of the edge of the cube.
    const RADIUS: f64 = 2.0;

    #[test]
    fn one_place_is_one_corner_on_the_most_specific_object_it_was_found_on() {
        let mut world = World::new();
        let body = block(&mut world, 1, Vec3::ZERO, Vec3::new(10.0, 10.0, 10.0));
        let edge = world.body(body).edges().next().expect("a block has edges");
        let (e, start) = (edge.id(), edge.start().expect("an open edge").id());
        let (t0, t1) = (edge.t0(), edge.t1());
        let middle = (t0 + t1) / 2.0;
        let on_edge = edge.curve().eval(middle);
        let at_start = world.vertex(start).point();
        let off = edge.curve().eval(middle) + Vec3::new(0.0, 0.0, 0.5 * TOL);
        let mut corners = Corners {
            world: &world,
            corners: Vec::new(),
        };
        // Found on nothing first and on the edge after, within both tolerances: one corner, on the edge, at its point,
        // holding the place found first.
        let a = corners.add(off, TOL, CornerOn::Nothing);
        let b = corners.add(on_edge, TOL, CornerOn::Edge(e, middle));
        assert_eq!(a, b);
        assert_eq!(corners.corners[a].on, CornerOn::Edge(e, middle));
        assert_eq!(corners.corners[a].position, on_edge);
        assert!(corners.corners[a].tol >= TOL + off.dist(on_edge));
        // On the edge at its end and on its vertex: one corner, on the vertex; on nothing there after: the same.
        let c = corners.add(at_start, TOL, CornerOn::Edge(e, t0));
        let d = corners.add(at_start, TOL, CornerOn::Vertex(start));
        let f = corners.add(at_start, TOL, CornerOn::Nothing);
        assert_eq!((c, d, f), (c, c, c));
        assert_eq!(corners.corners[c].on, CornerOn::Vertex(start));
        // Two edges of the body that meet at no point there are two places, whatever the distance.
        let other = world
            .body(body)
            .edges()
            .find(|x| x.vertices().all(|v| v.id() != start) && x.id() != e)
            .expect("an edge away from the vertex");
        let g = corners.add(on_edge, TOL, CornerOn::Edge(other.id(), other.t0()));
        assert_ne!(g, a);
        assert_eq!(corners.corners.len(), 3);
    }

    /// The tolerance of the points located: ten times the linear resolution, so that the tolerance of the point and
    /// that of the curve of the rim (the linear resolution, the curves of a folded blend are exact) differ.
    const TOL: f64 = 10.0 * LINEAR_RESOLUTION;

    #[test]
    fn a_failure_of_the_surface_names_the_edge_in_the_error_of_the_operation() {
        let mut world = World::new();
        let body = block(&mut world, 1, Vec3::ZERO, Vec3::new(1.0, 1.0, 1.0));
        let edge = world.body(body).edges().next().expect("a block has edges").id();
        assert_eq!(
            surface_failure(edge, BlendSurfaceError::NoSection(SectionStop::limit(0.5))),
            BlendError::NoSection(edge, SectionStop::limit(0.5))
        );
        assert_eq!(
            surface_failure(edge, BlendSurfaceError::TooNarrow(0.5)),
            BlendError::TooSmall(edge)
        );
        assert_eq!(
            surface_failure(edge, BlendSurfaceError::Unsupported),
            BlendError::Unsupported(BlendUnsupported::Surface(edge))
        );
    }

    #[test]
    fn a_cliff_on_a_surface_curve_is_refused_before_querying_its_unbounded_domain() {
        let mut world = World::new();
        let corners = [Vec3::ZERO, Vec3::X, Vec3::Y];
        let body = world.add_body(
            pm_topology::BodyKind::Sheet,
            pm_naming::Name::numbered(None, pm_naming::Token::Body, 1),
        );
        let shell = world.add_shell(body);
        let vertices = corners.map(|p| world.add_vertex(p, None, None));
        let surface = Surface::Plane(crate::tests::ground());
        let lanes = (0..3)
            .map(|i| {
                let start = corners[i];
                let end = corners[(i + 1) % 3];
                let segment = crate::tests::segment(start, end, i as u32 + 1);
                let d = (end - start).normalized().expect("distinct corners");
                let pcurve = PCurve::Line2(Line2::new(Vec2::new(start.x, start.y), Vec2::new(d.x, d.y)));
                let curve = if i == 0 {
                    Curve::Surface(Arc::new(SurfaceCurve::new(surface.clone(), pcurve.clone())))
                } else {
                    segment.curve
                };
                let edge = world.add_edge(
                    curve,
                    segment.t0,
                    segment.t1,
                    Some(vertices[i]),
                    Some(vertices[(i + 1) % 3]),
                    None,
                    None,
                );
                pm_topology::LaneSpec {
                    edge,
                    direction: pm_topology::Direction::Along,
                    pcurve,
                }
            })
            .collect();
        let face = world.add_face(
            shell,
            surface,
            pm_topology::Facing::Outward,
            pm_naming::Name::numbered(None, pm_naming::Token::Face, 1),
            None,
            vec![pm_topology::LoopSpec { lanes }],
        );
        let face = world.face(face);
        let edge = face
            .edges()
            .find(|edge| matches!(edge.curve(), Curve::Surface(_)))
            .expect("the surface curve");
        assert!(cliff_support(&world, face.id(), edge.id(), &Continuations::new()).is_none());
        let line = face
            .edges()
            .find(|edge| matches!(edge.curve(), Curve::Line(_)))
            .expect("a regular line");
        assert!(cliff_support(&world, face.id(), line.id(), &Continuations::new()).is_some());
    }

    /// Phase B of the round of radius [`RADIUS`] of the top edge along x at y = 0 of the cube of edge 10: one piece, a
    /// quarter cylinder, extended beyond both ends of the edge.
    fn rounded_edge() -> Traced {
        let (world, body, edge) = cube_with_top_edge();
        traced(&world, body, edge)
    }

    /// The cube of edge 10 with its top edge along x at y = 0.
    fn cube_with_top_edge() -> (World, BodyId, EdgeId) {
        let mut world = World::new();
        let body = block(&mut world, 1, Vec3::ZERO, Vec3::new(10.0, 10.0, 10.0));
        let at = |v: Option<pm_topology::VertexRef<'_>>, p: Vec3| v.is_some_and(|v| v.point().dist(p) < 1e-9);
        let (a, b) = (Vec3::new(0.0, 0.0, 10.0), Vec3::new(10.0, 0.0, 10.0));
        let edge = world
            .body(body)
            .edges()
            .find(|e| (at(e.start(), a) && at(e.end(), b)) || (at(e.start(), b) && at(e.end(), a)))
            .map(|e| e.id())
            .expect("the cube has the edge");
        (world, body, edge)
    }

    /// Phase B of the round of radius [`RADIUS`] of `edge` of `body`.
    fn traced(world: &World, body: BodyId, edge: EdgeId) -> Traced {
        traced_with(world, body, edge, BlendSection::circular(Law::Constant(RADIUS)))
    }

    /// Phase B of the blend of the cross section `section` of `edge` of `body`.
    fn traced_with(world: &World, body: BodyId, edge: EdgeId, section: BlendSection) -> Traced {
        traced_with_options(world, body, edge, section, &BlendOptions::default())
    }

    /// Phase B of the blend of the cross section `section` of `edge` of `body` with `options`.
    fn traced_with_options(
        world: &World,
        body: BodyId,
        edge: EdgeId,
        section: BlendSection,
        options: &BlendOptions,
    ) -> Traced {
        let spec = BlendChainSpec {
            edges: vec![edge],
            section: Arc::new(section),
            skip_unblendable: false,
            courses: SectionCourses::default(),
        };
        let found = chains(
            world,
            body,
            &[spec],
            (|_| options.propagation.follows_tangents(), options.propagation.kink()),
        )
        .expect("the edge can be blended");
        match trace(world, &found, &[], options, &Continuations::new()).expect("phase B succeeds") {
            Tracing::Traced(traced) => *traced,
            Tracing::Overlap(..) => panic!("one blend overlaps nothing"),
        }
    }

    /// The parameters on the surface of the piece and the point at the place (u, v) of its blend.
    fn at(piece: &TracedPiece, u: f64, v: f64) -> (Vec2, Vec3) {
        let uv = piece.blended.on_surface(u, v);
        (uv, piece.blended.surface.eval(uv.x, uv.y))
    }

    #[test]
    fn the_section_through_a_point_ahead_of_an_end_is_found_on_a_round_a_chamfer_and_a_conic() {
        // The rim of a hole that leans: the ball swings along the edge, and no blend of it folds. The section a tenth
        // of the range inside either end is the one through its own centre.
        let mut world = World::new();
        let (body, rim) = crate::blend_tests::tilted_hole(&mut world, Vec3::new(0.0, 0.5, 1.0), 5.0);
        let edge = world.edge(rim);
        for section in [
            BlendSection::circular(Law::Constant(0.5)),
            BlendSection::Chamfer(Law::Constant(0.5), Law::Constant(0.5)),
            BlendSection::conic(Law::Constant(0.5), Law::Constant(0.4)),
        ] {
            let traced = traced_with(&world, body, rim, section);
            let piece = &traced.pieces[0];
            let surface = piece
                .blended
                .procedural()
                .expect("the blend of an ellipse does not fold");
            let inset = (edge.t1() - edge.t0()) / 10.0;
            for (k, u) in [(0, edge.t0() + inset), (1, edge.t1() - inset)] {
                let section = surface.circle(u);
                let (motion, [_, forward, ..]) = (section.motion().expect("a plane"), surface.centre_jet(u));
                assert!(motion.dot(forward) > 0.0, "the section moves forward at {u}");
                let through = section.centre;
                for search in [
                    SectionSearch::RunOut { section: true },
                    SectionSearch::Free {
                        range: piece.range,
                        tolerance: edge.tolerance(),
                    },
                ] {
                    let found = closing_place(edge, &piece.blended, k, through, search).expect("a section inside");
                    let gap = surface.circle(found).centre.dist(through);
                    assert!(gap <= edge.tolerance(), "end {k}: {found} against {u}");
                }
            }
        }
    }

    #[test]
    fn the_cap_of_the_larger_round_of_a_mitre_goes_on_along_the_edge_between_the_other_supports() {
        // The circle of a loft to a rectangle of 60 by 56, rounded with r = 15: four rounds that meet in mitres. A
        // mitre ends on the side edge between the other supports of its two rounds; at two of the four it ends 0.001
        // beside the place where the contact curve of the larger round ends on that edge. Between the two places the
        // cut of that round with the face beyond the edge runs along the edge, and its cap edge there is the stretch
        // of the edge (at the other two the cut runs through the face, 0.24 long). Every end of the four pieces is
        // capped in phase B, and the sewing has nothing left to cut.
        let mut world = World::new();
        let (body, arcs) = crate::blend_tests::circle_to_rectangle_loft(&mut world, (30.0, 28.0));
        let spec = BlendChainSpec {
            edges: arcs,
            section: Arc::new(BlendSection::circular(Law::Constant(15.0))),
            skip_unblendable: false,
            courses: SectionCourses::default(),
        };
        let options = BlendOptions::default();
        let found = chains(
            &world,
            body,
            &[spec],
            (|_| options.propagation.follows_tangents(), options.propagation.kink()),
        )
        .expect("the arcs can be rounded");
        let traced = match trace(&world, &found, &[], &options, &Continuations::new()).expect("phase B succeeds") {
            Tracing::Traced(traced) => *traced,
            Tracing::Overlap(..) => panic!("the rounds of one ring overlap nothing"),
        };
        assert_eq!(traced.pieces.len(), 4, "a piece per arc");
        assert!(
            traced.pieces.iter().all(|piece| piece.caps.iter().all(Option::is_some)),
            "every end is capped by its mitre"
        );
        let along_an_edge = traced
            .pieces
            .iter()
            .flat_map(|piece| piece.caps.iter().flatten())
            .flat_map(|cap| &cap.segments)
            .filter(|segment| matches!(segment.against, super::super::cap::CapAgainst::Edge(_)))
            .count();
        assert_eq!(
            along_an_edge, 2,
            "at two mitres the larger round has a cap edge on the side edge"
        );
    }

    #[test]
    fn a_point_on_the_band_of_a_piece_lies_inside_it() {
        let traced = rounded_edge();
        let piece = &traced.pieces[0];
        let (a, b) = piece.range;
        let (uv, x) = at(piece, (a + b) / 2.0, 0.0);
        assert_eq!(piece.locate(uv, x, TOL), PiecePlace::Inside);
    }

    #[test]
    fn a_point_of_the_band_lies_its_chord_beyond_a_contact_curve_less_the_tolerance_of_the_curve() {
        // The quarter cylinder of a straight edge: its contact curves are its two straight rims, an eighth of a turn
        // to each side of the middle of the band. A point of a contact curve lies on it, the middle of the band the
        // chord of an eighth of a turn from each.
        let traced = rounded_edge();
        let piece = &traced.pieces[0];
        let (a, b) = piece.range;
        let u = (a + b) / 2.0;
        let (left, right) = piece.blended.contact_places();
        let chord = 2.0 * RADIUS * pm_numerics::sin(std::f64::consts::FRAC_PI_8);
        let (_, middle) = at(piece, u, (left + right) / 2.0);
        for (side, v) in [(0, left), (1, right)] {
            let tol = piece.contact(side).tolerance();
            let (_, on) = at(piece, u, v);
            let beyond = |x: Vec3| piece.beyond_contact(side, u, x).expect("the side has a contact curve");
            assert!((beyond(on) + tol).abs() < 1e-9, "on the contact curve: {}", beyond(on));
            assert!(
                (beyond(middle) + tol - chord).abs() < 1e-9,
                "in the middle: {}",
                beyond(middle)
            );
        }
    }

    /// Per side of `piece` on the cube: the point of its contact curve at the middle of the range, the direction across
    /// that curve on the support, away from the edge, and the surface of the support.
    fn across_contact<'w>(world: &'w World, piece: &TracedPiece, side: usize) -> (Vec3, Vec3, &'w Surface) {
        let (a, b) = piece.range;
        let u = (a + b) / 2.0;
        let contact = piece.contact(side);
        let on = contact.curve.eval(u);
        let support = world.face(piece.supports[side]);
        let (uv, _) = support.surface().project(on, support.uv_box());
        let along = contact.curve.derivative(u).normalized().expect("a regular curve");
        let across = support.normal(uv).cross(along).normalized().expect("across the curve");
        let edge = world.edge(piece.edge);
        let (t, _) = edge.project(on);
        let away = if across.dot(on - edge.curve().eval(t)) < 0.0 {
            -across
        } else {
            across
        };
        (on, away, support.surface())
    }

    #[test]
    fn a_round_touches_its_support_within_the_reach_of_the_second_order_from_its_contact_curve() {
        // The quarter cylinder of radius r along the top edge of the cube: it leaves each support by δ²/(2r) at the
        // distance δ from its contact curve, so it lies within the tolerance of the support up to √(2 · r · tol).
        let (world, body, edge) = cube_with_top_edge();
        let traced = traced(&world, body, edge);
        let piece = &traced.pieces[0];
        let reach = piece.touch_reach(TOL).expect("a round touches its supports");
        assert!((reach - pm_numerics::second_order_reach(1.0 / RADIUS, TOL)).abs() < 1e-15);
        for side in 0..2 {
            let (on, across, surface) = across_contact(&world, piece, side);
            let zone = piece
                .touch_reach(TOL + piece.contact(side).tolerance())
                .expect("a round touches its supports");
            let touches = |x: Vec3, place: Option<Vec2>| piece.touches_along_contact(side, surface, (x, place), TOL);
            let inside = on + across * (0.9 * zone);
            let outside = on + across * (2.0 * zone);
            assert!(touches(on, None), "on the contact curve of side {side}");
            assert!(touches(inside, None), "within the zone of side {side}");
            assert!(!touches(outside, None), "beyond the zone of side {side}");
            // The same with the place of the point on the plane, which has one place per point.
            let region = world.face(piece.supports[side]).uv_box();
            let place = |x: Vec3| Some(surface.project(x, region).0);
            assert!(touches(inside, place(inside)), "at the place of side {side}");
            assert!(
                !touches(outside, place(outside)),
                "beyond the zone at its place, side {side}"
            );
        }
    }

    #[test]
    fn a_round_touches_the_side_face_of_a_twisted_ring_at_one_place_of_its_side_edge_and_meets_it_at_the_other() {
        // The notch into the square ring twisted by a quarter turn: the side face stays one face and meets itself along
        // the pieces of its side edge at the notch, both lanes of each in it. The round of an edge of the notch stands
        // on the side face, and its contact curve crosses such a piece (beyond the end of the chain, where the side
        // face caps the round at its other place): the crossing lies on the contact curve at the place of one lane,
        // and at the place of the other lane the side face comes back at the angle of the profile. In space the point
        // is one.
        let (min, max) = (Vec3::new(2.8, 0.2, -5.0), Vec3::new(3.2, 3.0, -1.0));
        let mut world = World::new();
        let (body, cut) = crate::sweep_tests::square_ring_cut_by(&mut world, min, max);
        let mut checked = 0;
        for edge in cut {
            let traced = traced_with(&world, body, edge, BlendSection::circular(Law::Constant(0.05)));
            for piece in &traced.pieces {
                for side in 0..2 {
                    let face = world.face(piece.supports[side]);
                    let crossings = piece
                        .edge_crossings(&world, side)
                        .expect("the crossings of the contact curve");
                    for crossing in crossings {
                        let rail = world.edge(crossing.edge);
                        if !rail.lies_at_two_places() || rail.faces().any(|g| g.id() != face.id()) {
                            continue;
                        }
                        let touches = |place: Option<Vec2>| {
                            piece.touches_along_contact(side, face.surface(), (crossing.position, place), TOL)
                        };
                        assert!(touches(None), "in space the crossing lies on the contact curve");
                        let at: Vec<bool> = rail
                            .lanes()
                            .map(|l| touches(Some(l.pcurve().eval(crossing.t))))
                            .collect();
                        assert_eq!(at.len(), 2, "both lanes of the side edge lie in the side face");
                        assert_eq!(
                            at.iter().filter(|&&on| on).count(),
                            1,
                            "the crossing lies on the contact curve at the place of one lane only: {at:?}"
                        );
                        checked += 1;
                    }
                }
            }
        }
        assert!(
            checked > 0,
            "a contact curve crosses a side edge where the side face meets itself"
        );
    }

    #[test]
    fn a_chamfer_touches_its_support_only_within_the_tolerance_of_its_contact_curve() {
        // A chord crosses its supports: no zone of the second order, only the tolerance of the curve and the point.
        let (world, body, edge) = cube_with_top_edge();
        let traced = traced_with(
            &world,
            body,
            edge,
            BlendSection::Chamfer(Law::Constant(RADIUS), Law::Constant(RADIUS)),
        );
        let piece = &traced.pieces[0];
        assert!(piece.touch_reach(TOL).is_none(), "a chord has no touch");
        let round = traced_with(&world, body, edge, BlendSection::circular(Law::Constant(RADIUS)));
        let zone = round.pieces[0].touch_reach(TOL).expect("a round touches its supports");
        for side in 0..2 {
            let (on, across, surface) = across_contact(&world, piece, side);
            let touches = |x: Vec3| piece.touches_along_contact(side, surface, (x, None), TOL);
            assert!(touches(on), "on the contact curve of side {side}");
            assert!(touches(on + across * TOL), "within the tolerance of side {side}");
            assert!(
                !touches(on + across * (0.5 * zone)),
                "where a round would touch, side {side}"
            );
        }
    }

    #[test]
    fn one_section_has_the_clearance_of_the_folded_band_on_each_support() {
        let verify = |world: &World, traced: &Traced| {
            let piece = &traced.pieces[0];
            let full = piece.tight_band();
            for (i, id) in piece.supports.into_iter().enumerate() {
                let wall = world.face(id);
                let support = wall.surface().implicit().unwrap();
                let side = crate::blend::sheet::centre_side(wall.facing(), piece.convex);
                for minimum in [-LINEAR_RESOLUTION, LINEAR_RESOLUTION] {
                    let general = piece
                        .blended
                        .surface
                        .verified_clearance(full, support, side, minimum)
                        .is_ok();
                    assert_eq!(general, minimum < 0.0);
                    assert_eq!(piece.whole_clearance(i, wall, support, minimum), general);
                }
            }
        };
        let (world, body, edge) = cube_with_top_edge();
        verify(&world, &traced(&world, body, edge));
        verify(
            &world,
            &traced_with(
                &world,
                body,
                edge,
                BlendSection::conic(Law::Constant(RADIUS), Law::Constant(0.7)),
            ),
        );
        let (world, ring) = rounded_rim();
        verify(&world, &ring);
    }

    #[test]
    fn the_tight_band_holds_the_piece_and_is_the_band_without_its_margin() {
        // The quarter cylinder of a straight edge: its contact curves are lines of constant place, so that the tight
        // band ends at them across the blend and at the ends of the range along it; the band of a cut is the same
        // range widened across the blend on both sides by the same margin.
        let traced = rounded_edge();
        let piece = &traced.pieces[0];
        let (a, b) = piece.range;
        let (tight, band) = (piece.tight_band(), piece.band());
        let (left, right) = piece.blended.contact_places();
        for k in 0..=8 {
            let u = a + (b - a) * f64::from(k) / 8.0;
            for v in [left, (left + right) / 2.0, right] {
                let (uv, _) = at(piece, u, v);
                assert!(tight.expanded(1e-12).contains(uv), "u = {u}, v = {v}");
            }
        }
        let corners = |r: Box2| [r.min, r.max].map(|p| piece.blended.place_of(p, (a + b) / 2.0));
        let [t0, t1] = corners(tight);
        let [b0, b1] = corners(band);
        let (tu, tv) = ((t0.x.min(t1.x), t0.x.max(t1.x)), (t0.y.min(t1.y), t0.y.max(t1.y)));
        let (bu, bv) = ((b0.x.min(b1.x), b0.x.max(b1.x)), (b0.y.min(b1.y), b0.y.max(b1.y)));
        assert!(
            (tu.0 - a).abs() < 1e-12 && (tu.1 - b).abs() < 1e-12,
            "{tu:?} against {:?}",
            piece.range
        );
        assert!((tv.0 - left.min(right)).abs() < 1e-12 && (tv.1 - left.max(right)).abs() < 1e-12);
        assert!(
            (bu.0 - tu.0).abs() < 1e-12 && (bu.1 - tu.1).abs() < 1e-12,
            "the margin lies across the blend only"
        );
        let margins = (tv.0 - bv.0, bv.1 - tv.1);
        assert!(margins.0 > 0.0 && (margins.0 - margins.1).abs() < 1e-12, "{margins:?}");
    }

    #[test]
    fn the_tight_band_in_parts_holds_the_piece_part_by_part_along_its_edge() {
        // The quarter cylinder of a straight edge. Its parts follow each other along the edge from the start of its
        // range to its end, and every point of the piece lies in the part of its place along the edge. The special
        // case: its contact curves are lines of constant place, the band does not swing, and each part is the tight
        // band cut to its stretch of the range.
        let traced = rounded_edge();
        let piece = &traced.pieces[0];
        let (a, b) = piece.range;
        let (tight, parts) = (piece.tight_band(), piece.tight_band_parts());
        assert_eq!(parts.len(), super::BAND_PARTS);
        let (left, right) = piece.blended.contact_places();
        // The parameter of the surface that runs along the edge: the one in which the tight band is as long as the
        // range of the piece.
        let along = usize::from(((tight.max.x - tight.min.x) - (b - a)).abs() > 1e-9);
        // Along the surface the parts follow each other in the direction of the edge or against it.
        let mut in_order = parts.clone();
        in_order.sort_by(|p, q| p.min.component(along).total_cmp(&q.min.component(along)));
        assert_eq!(in_order[0].min.component(along), tight.min.component(along));
        assert_eq!(
            in_order[in_order.len() - 1].max.component(along),
            tight.max.component(along)
        );
        for pair in in_order.windows(2) {
            assert!((pair[1].min.component(along) - pair[0].max.component(along)).abs() < 1e-12);
        }
        for (k, part) in parts.iter().enumerate() {
            assert_eq!(
                part.min.component(1 - along),
                tight.min.component(1 - along),
                "part {k}"
            );
            assert_eq!(
                part.max.component(1 - along),
                tight.max.component(1 - along),
                "part {k}"
            );
            for i in 0..=4 {
                let share = (k as f64 + f64::from(i) / 4.0) / parts.len() as f64;
                for v in [left, (left + right) / 2.0, right] {
                    let (uv, _) = at(piece, a + (b - a) * share, v);
                    assert!(part.expanded(1e-12).contains(uv), "part {k}, share {share}, v = {v}");
                }
            }
        }
    }

    #[test]
    fn a_point_within_the_tolerances_of_a_contact_curve_lies_on_it_whether_inside_or_outside() {
        // On a quarter cylinder of radius r, the place v is the angle: an arc of length d is d / r of it; within the
        // tolerances its chord and its length agree far below the resolution.
        let traced = rounded_edge();
        let piece = &traced.pieces[0];
        let (a, b) = piece.range;
        let u = (a + b) / 2.0;
        let (left, right) = piece.blended.contact_places();
        let both = TOL + LINEAR_RESOLUTION;
        for (side, v, inward) in [(0, left, 1.0), (1, right, -1.0)] {
            for (fraction, inside) in [(0.8, true), (0.8, false)] {
                let offset = if inside { inward } else { -inward } * fraction * both / RADIUS;
                let (uv, x) = at(piece, u, v + offset);
                assert_eq!(
                    piece.locate(uv, x, TOL),
                    PiecePlace::OnRim(PieceRim::Contact(side)),
                    "side {side}, {fraction} of the tolerances, inside {inside}"
                );
            }
            let (uv, x) = at(piece, u, v + inward * 1.5 * both / RADIUS);
            assert_eq!(
                piece.locate(uv, x, TOL),
                PiecePlace::Inside,
                "side {side}, inside beyond the tolerances"
            );
            let (uv, x) = at(piece, u, v - inward * 1.5 * both / RADIUS);
            assert_eq!(
                piece.locate(uv, x, TOL),
                PiecePlace::Outside,
                "side {side}, outside beyond the tolerances"
            );
        }
    }

    #[test]
    fn the_direction_across_a_contact_curve_into_the_band_points_to_the_places_inside_it() {
        // On the quarter cylinder the band runs from the left contact place up to the right one: a small step from a
        // contact point along the direction lands inside the piece, a step against it outside, and the direction is
        // perpendicular to the contact curve and to the normal of the blend.
        let traced = rounded_edge();
        let piece = &traced.pieces[0];
        let (a, b) = piece.range;
        let u = (a + b) / 2.0;
        let (left, right) = piece.blended.contact_places();
        let step = 10.0 * (TOL + LINEAR_RESOLUTION);
        for (side, v) in [(0, left), (1, right)] {
            let (uv, x) = at(piece, u, v);
            let across = piece
                .across_into_band(side, uv, x)
                .expect("a band has a direction across its rim");
            assert!((across.length() - 1.0).abs() < 1e-12, "side {side}");
            assert!(
                across.dot(piece.contact(side).curve.derivative(u)).abs() < 1e-9,
                "side {side}"
            );
            assert!(
                across.dot(piece.blended.surface.normal(uv.x, uv.y)).abs() < 1e-12,
                "side {side}"
            );
            for (sign, place) in [(1.0, PiecePlace::Inside), (-1.0, PiecePlace::Outside)] {
                let target = x + across * (sign * step);
                let (to_uv, _) = piece.blended.surface.project(target, piece.band());
                let on = piece.blended.surface.eval(to_uv.x, to_uv.y);
                assert_eq!(piece.locate(to_uv, on, TOL), place, "side {side}, step {sign}");
            }
        }
    }

    #[test]
    fn a_point_within_the_tolerances_of_an_end_lies_on_its_cross_curve_not_inside() {
        // The edge is a line along x, so that u runs at unit speed along the cylinder: a length d is d in u. A point
        // a fraction of the tolerances inside an end lay inside the piece by its parameter before.
        let traced = rounded_edge();
        let piece = &traced.pieces[0];
        let (a, b) = piece.range;
        let (uv0, x0) = at(piece, a, 0.0);
        let (uv1, x1) = at(piece, a + 1.0, 0.0);
        let speed = x0.dist(x1);
        assert!(uv0 != uv1);
        let both = TOL + LINEAR_RESOLUTION;
        for (end, u, inward) in [(0, a, 1.0), (1, b, -1.0)] {
            let (uv, x) = at(piece, u + inward * 0.5 * both / speed, 0.0);
            assert_eq!(
                piece.locate(uv, x, TOL),
                PiecePlace::OnRim(PieceRim::End(end)),
                "end {end}"
            );
            let (uv, x) = at(piece, u + inward * 1.5 * both / speed, 0.0);
            assert_eq!(
                piece.locate(uv, x, TOL),
                PiecePlace::Inside,
                "end {end}, beyond the tolerances"
            );
            let (uv, x) = at(piece, u - inward * 1.5 * both / speed, 0.0);
            assert_eq!(piece.locate(uv, x, TOL), PiecePlace::Outside, "end {end}, outside");
        }
    }

    #[test]
    fn a_corner_on_an_edge_or_vertex_of_the_body_encloses_its_ball_or_tube_there() {
        let mut world = World::new();
        let body = block(&mut world, 1, Vec3::ZERO, Vec3::new(10.0, 10.0, 10.0));
        let edge = world.body(body).edges().next().expect("a block has edges");
        let (e, t) = (edge.id(), (edge.t0() + edge.t1()) / 2.0);
        let on_curve = edge.curve().eval(t);
        let vertex = edge.start().expect("an edge of a block has vertices");
        let (v, at_v) = (vertex.id(), vertex.point());
        let corners = Corners {
            world: &world,
            corners: Vec::new(),
        };
        let off = Vec3::new(0.0, 0.0, 3.0 * TOL).cross(Vec3::X) + Vec3::new(0.0, 3.0 * TOL, 0.0);
        let d = off.length();
        // The edges and vertices of a block have no tolerance of their own: the linear resolution.
        let curves = LINEAR_RESOLUTION;
        let expected = d + LINEAR_RESOLUTION;
        assert_eq!(
            corners.enclosing(on_curve + off, curves, CornerOn::Edge(e, t)),
            expected
        );
        assert_eq!(corners.enclosing(at_v + off, curves, CornerOn::Vertex(v)), expected);
        // Curves that deviate farther than the edge or vertex keep their own tolerance.
        assert_eq!(
            corners.enclosing(on_curve, 2.0 * expected, CornerOn::Edge(e, t)),
            2.0 * expected
        );
        // A corner on nothing of the body: the curves alone, at least the linear resolution.
        assert_eq!(
            corners.enclosing(on_curve + off, 0.0, CornerOn::Nothing),
            LINEAR_RESOLUTION
        );
    }

    /// The offset of the corners of the joint from the contact points of the second piece in
    /// [`the_corners_of_a_shared_joint_enclose_the_contact_curves_of_the_second_piece`]: three linear resolutions,
    /// above the tolerance a corner takes from the curves of the first piece and far below the largest local tolerance.
    const JOINT_GAP: f64 = 3.0 * LINEAR_RESOLUTION;

    #[test]
    fn the_corners_of_a_shared_joint_enclose_the_contact_curves_of_the_second_piece() {
        // The corners of a joint placed by the piece before, a gap beside the contact points of the piece that shares
        // the joint (the same blend here, so that the cross curves coincide): each corner takes the end of the
        // contact curve on its side into its tolerance, the gap plus the deviation of the curve; without a gap nothing
        // changes, and beyond the largest local tolerance the joint does not meet.
        let traced = rounded_edge();
        let piece = &traced.pieces[0];
        let u = piece.range.0;
        let world = World::new();
        let options = BlendOptions::default();
        let aside = Vec3::Y;
        for (gap, meets) in [(0.0, true), (JOINT_GAP, true), (MAX_LOCAL_TOL + JOINT_GAP, false)] {
            let along = Continuations::new();
            let mut builder = Builder::new(&world, &options, &[], &[], &along);
            let corners = [0, 1].map(|side| {
                let end = piece.contact(side).curve.eval(u);
                builder
                    .corners
                    .add(end + aside * gap, LINEAR_RESOLUTION, CornerOn::Nothing)
            });
            let before = corners.map(|c| builder.corners.corners[c].tol);
            let curve = builder.cross_curve(piece, u, corners, SheetCurveKind::Cross);
            let pcurve = piece.blended.cross(u);
            let end_at = |side: usize| (piece.contact_point(side, u), piece.contact_tolerance(side));
            let widened = builder.widen_to_blend(curve, piece, &pcurve, (corners, end_at));
            assert_eq!(widened.is_ok(), meets, "a gap of {gap}");
            if !meets {
                continue;
            }
            for (side, &c) in corners.iter().enumerate() {
                let enclosed = gap + piece.contact(side).deviation.max(LINEAR_RESOLUTION);
                let tol = builder.corners.corners[c].tol;
                assert!(
                    (tol - before[side].max(enclosed)).abs() < 1e-12,
                    "a gap of {gap}, side {side}: {tol} against {enclosed}"
                );
            }
        }
    }

    #[test]
    fn the_corners_of_a_shared_joint_enclose_the_ends_of_the_lane_on_the_second_blend() {
        // The cross curve of the joint on the blend of the second piece is that of the piece before in its own
        // parameter: its ends lie on the second blend, not at the contact points of the second piece. Here the second
        // lane is the cross section of the same blend a gap further along the edge, its ends that gap off the corners
        // placed at the contact points, which do not move: each corner takes the end of the lane at its end of the
        // cross curve into its tolerance. Without a gap (the lane ends at the contact points, as in the test above) the
        // corners take only what the contact curves add.
        let traced = rounded_edge();
        let piece = &traced.pieces[0];
        let u = piece.range.0;
        let world = World::new();
        let options = BlendOptions::default();
        for gap in [0.0, JOINT_GAP] {
            let along = Continuations::new();
            let mut builder = Builder::new(&world, &options, &[], &[], &along);
            let corners = [0, 1].map(|side| {
                let end = piece.contact(side).curve.eval(u);
                builder.corners.add(end, LINEAR_RESOLUTION, CornerOn::Nothing)
            });
            let curve = builder.cross_curve(piece, u, corners, SheetCurveKind::Cross);
            let lane = piece.blended.cross(u + gap);
            let end_at = |side: usize| (piece.contact_point(side, u), piece.contact_tolerance(side));
            builder
                .widen_to_blend(curve, piece, &lane, (corners, end_at))
                .expect("a gap far below the largest local tolerance meets");
            let c = &builder.curves[curve];
            for (corner, t) in [(c.start, c.t0), (c.end, c.t1)] {
                let corner = &builder.corners.corners[corner.expect("a cross curve ends at corners")];
                let lane_end = lane.eval_on(&piece.blended.surface, t);
                let contact = piece.contact(0).deviation.max(piece.contact(1).deviation);
                let expected = corner.position.dist(lane_end).max(LINEAR_RESOLUTION + contact);
                assert!(
                    corner.tol >= corner.position.dist(lane_end) && corner.tol <= expected + 1e-12,
                    "a gap of {gap}: {} against the end of the lane {}",
                    corner.tol,
                    corner.position.dist(lane_end)
                );
                if gap > 0.0 {
                    assert!(
                        corner.position.dist(lane_end) > 0.5 * gap,
                        "the lane ends off the corner"
                    );
                }
            }
        }
    }

    #[test]
    fn a_ball_rolling_along_a_rim_leaves_it_as_close_to_the_rim_as_it_entered_at_every_radius() {
        // The concave round of the edge where a column enters a ball, wider than the ball leaves room for above the
        // bottom rim of the column: the contact curve on the side of the column runs over that rim, and the ball rolls
        // along it. It enters the rim where the contact curve crosses it, and leaves it where its centre comes back
        // to the side of the support ([`wedge_place`]). At both ends of the piece that rolls the direction from the rim
        // to the centre is the normal of the side within the linear resolution over the radius: the end found by the
        // side of the centre as close as the one found by the crossing, whatever the radius.
        for radius in [41.0, 100.0] {
            let mut world = World::new();
            let (body, edge) = crate::blend_tests::ball_and_column(&mut world);
            let traced = traced_with(&world, body, edge, BlendSection::circular(Law::Constant(radius)));
            let rolling: Vec<_> = traced
                .pieces
                .iter()
                .flat_map(|p| (0..2).filter_map(move |side| p.rolls_on[side].map(|rim| (p, side, rim))))
                .collect();
            assert_eq!(rolling.len(), 1, "r = {radius}: one piece rolls along the rim");
            for (piece, side, rim) in rolling {
                let beyond = world
                    .edge(rim)
                    .lanes()
                    .find(|l| l.face().id() != piece.supports[side])
                    .expect("the bottom of the column beyond the rim")
                    .face()
                    .id();
                for u in [piece.range.0, piece.range.1] {
                    let [_, left, _] = wedge_place(&world, piece, side, rim, beyond, u).expect("in the wedge");
                    assert!(
                        left.abs() * radius <= 2.0 * LINEAR_RESOLUTION,
                        "r = {radius}, u = {u}: the centre {left} off the normal of the side"
                    );
                }
            }
        }
    }

    #[test]
    fn a_ring_piece_has_no_cross_curves_at_the_ends_of_its_range() {
        // The round of the top rim of a cylinder: a torus closed on itself, its start its end.
        let mut world = World::new();
        let body = column(&mut world, 1, 0.0, 0.0, 10.0, 0.0, 10.0);
        let rim = world
            .body(body)
            .edges()
            .find(|e| e.is_ring() && e.curve().eval(0.0).z > 5.0)
            .map(|e| e.id())
            .expect("the cylinder has its top rim");
        let traced = traced(&world, body, rim);
        let piece = &traced.pieces[0];
        assert!(piece.is_ring());
        let (a, b) = piece.range;
        for u in [a, b] {
            let (uv, x) = at(piece, u, 0.0);
            assert_eq!(piece.locate(uv, x, TOL), PiecePlace::Inside, "at u = {u}");
        }
        assert!(!rounded_edge().pieces[0].is_ring(), "the round of a line is no ring");
    }

    #[test]
    fn a_place_lies_at_an_end_of_its_edge_within_the_tolerance_of_the_vertex() {
        let (world, body, edge) = cube_with_top_edge();
        let piece = traced(&world, body, edge).pieces.remove(0);
        let (t0, t1) = (world.edge(edge).t0(), world.edge(edge).t1());
        // The edge is a line with its length for the parameter: the vertex and the contact curve each hold the linear
        // resolution.
        let joint = 2.0 * LINEAR_RESOLUTION;
        for (t, expected) in [
            ((t0 + t1) / 2.0, [false, false]),
            (t1, [false, true]),
            (t1 + 0.5, [false, true]),
            (t1 - 0.9 * joint, [false, true]),
            (t1 - 1.1 * joint, [false, false]),
            (t0 - 0.5, [true, false]),
            (t0, [true, false]),
            (t0 + 0.9 * joint, [true, false]),
            (t0 + 1.1 * joint, [false, false]),
        ] {
            assert_eq!([0, 1].map(|k| piece.is_at_or_past_end(&world, k, t)), expected, "{t}");
        }
    }

    /// Phase B of the round of radius [`RADIUS`] of the top rim of a cylinder of radius 10: a ring piece, with its
    /// world.
    fn rounded_rim() -> (World, Traced) {
        let mut world = World::new();
        let body = column(&mut world, 1, 0.0, 0.0, 10.0, 0.0, 10.0);
        let rim = world
            .body(body)
            .edges()
            .find(|e| e.is_ring() && e.curve().eval(0.0).z > 5.0)
            .map(|e| e.id())
            .expect("the cylinder has its top rim");
        let traced = traced(&world, body, rim);
        (world, traced)
    }

    /// Once no construction builds the band, the supports prove a limit only on a chain that nothing but its own run
    /// ends. Around the top rim of a column of radius 2 a ball of 3 crosses the mantle everywhere, and an unresolved
    /// section there becomes that limit. The same chain taken as open, or with its blend running out at an end of its
    /// Edge, keeps the unresolved section, and so does a ball of 1.5, which fits; a limit stays as it is.
    #[test]
    fn only_a_chain_that_nothing_but_its_run_ends_turns_an_unresolved_section_into_a_proved_limit() {
        let mut world = World::new();
        let body = column(&mut world, 1, 0.0, 0.0, 2.0, 0.0, 10.0);
        let rim = world
            .body(body)
            .edges()
            .find(|e| e.is_ring() && e.curve().eval(0.0).z > 5.0)
            .map(|e| e.id())
            .expect("the cylinder has its top rim");
        let options = BlendOptions::default();
        let chained = |radius: f64| {
            let spec = BlendChainSpec {
                edges: vec![rim],
                section: Arc::new(BlendSection::circular(Law::Constant(radius))),
                skip_unblendable: false,
                courses: SectionCourses::default(),
            };
            let propagate = (|_| options.propagation.follows_tangents(), options.propagation.kink());
            chains(&world, body, &[spec], propagate).expect("the rim is a chain")
        };
        let unresolved = BlendError::NoSection(rim, SectionStop::unresolved(0.0, SectionRejection::Guide));
        let too_big = chained(3.0);
        assert!(too_big[0].closed && too_big[0].run_outs.values().flatten().all(Option::is_none));
        match reported(&world, &too_big, unresolved.clone()) {
            BlendError::NoSection(edge, stop) => assert!(edge == rim && stop.rejection.is_none(), "{stop:?}"),
            other => panic!("a limit of the mantle, got {other:?}"),
        }
        let mut open = too_big.clone();
        open[0].closed = false;
        assert_eq!(reported(&world, &open, unresolved.clone()), unresolved);
        let mut running_out = too_big.clone();
        running_out[0].run_outs.insert(rim, [Some(RunOut::Tangent), None]);
        assert_eq!(reported(&world, &running_out, unresolved.clone()), unresolved);
        assert_eq!(reported(&world, &chained(1.5), unresolved.clone()), unresolved);
        let limit = BlendError::NoSection(rim, SectionStop::limit(1.0));
        assert_eq!(reported(&world, &too_big, limit.clone()), limit);
    }

    /// Where the walk of a ball leaves open whether it fits, the first smaller ball that tells it decides, each half as
    /// large as the one before. Where the last of them does not tell it either, nothing is said.
    #[test]
    fn a_ball_fits_nowhere_where_a_smaller_one_does_not() {
        use Room::{Nowhere, Somewhere, Untold};
        for (room, smaller, nowhere, asked) in [
            (Nowhere, vec![], true, 0),
            (Somewhere, vec![], false, 0),
            (Untold, vec![Untold, Nowhere], true, 2),
            (Untold, vec![Somewhere, Nowhere], false, 1),
            (Untold, vec![Untold; SMALLER_BALLS], false, SMALLER_BALLS),
        ] {
            let radii = RefCell::new(Vec::new());
            let ball = |radius: f64| {
                radii.borrow_mut().push(radius);
                smaller[radii.borrow().len() - 1]
            };
            assert_eq!(fits_nowhere(room, 128.0, ball), nowhere, "{room:?}, {smaller:?}");
            let halves: Vec<f64> = (1..=asked).map(|k| 128.0 / f64::from(1u32 << k)).collect();
            assert_eq!(*radii.borrow(), halves, "{room:?}, {smaller:?}");
        }
    }

    /// A chamfer measured from its Edge has its contact points at every place of it, so an open chain, too, has the limit
    /// that a place of the failure proves: the one sought, or where that lies beyond the Edge the place half the way back
    /// from it to the last one had, or where that lies beyond it as well the last one. At an end of the Edge the flat end
    /// of the rod stands across it, and the place just inside is named. On half a rod of radius 1 no point of the round
    /// side is 2.1 from the Edge, and one is 1.9 from it.
    #[test]
    fn a_place_at_which_a_chamfer_failed_proves_its_limit_on_an_open_chain() {
        let mut world = World::new();
        let (body, edge) = crate::blend_tests::halved_rod(&mut world, 1.0, 10.0);
        let options = BlendOptions::default();
        let chained = |length: f64| {
            let spec = BlendChainSpec {
                edges: vec![edge],
                section: Arc::new(BlendSection::EdgeChord(EdgeChord::Lengths([length; 2]))),
                skip_unblendable: false,
                courses: SectionCourses::default(),
            };
            let propagate = (|_| options.propagation.follows_tangents(), options.propagation.kink());
            chains(&world, body, &[spec], propagate).expect("the edge is a chain")
        };
        let failed = |had: f64, sought: f64| {
            let error = SolveError::NotConverged;
            BlendError::NoSection(
                edge,
                SectionStop::unresolved(had, SectionRejection::Solve { at: sought, error }),
            )
        };
        let e = world.edge(edge);
        let (start, inside, end) = (e.t0(), e.t0() + (e.t1() - e.t0()) / 4.0, e.t1());
        let too_long = chained(2.1);
        assert!(!too_long[0].closed);
        for (had, sought, named) in [
            (start, inside, inside),
            (end, end + 1.0, end),
            (inside, start - 1.0, (inside + start - 1.0) / 2.0),
            (inside, 2.0 * start - 1.0 - inside, inside),
            (end, 2.0 * start - end, start),
        ] {
            let BlendError::NoSection(of, stop) = reported(&world, &too_long, failed(had, sought)) else {
                panic!("a limit of the round side");
            };
            assert!(of == edge && stop.rejection.is_none(), "{stop:?}");
            assert!((stop.at - named).abs() < 1e-3, "had {had}, sought {sought}: {stop:?}");
        }
        // A band that folds has both its contact points at every place, or there is none.
        let folds = BlendError::Unsupported(BlendUnsupported::Fold(edge));
        let BlendError::NoSection(of, stop) = reported(&world, &too_long, folds.clone()) else {
            panic!("a limit of the round side");
        };
        assert!(
            of == edge && stop.rejection.is_none() && (stop.at - start).abs() < 1e-3,
            "{stop:?}"
        );
        assert_eq!(reported(&world, &chained(1.9), folds.clone()), folds);
        // No place on the Edge, and a length that the round side has.
        let beyond = failed(end + 1.0, end + 2.0);
        assert_eq!(reported(&world, &too_long, beyond.clone()), beyond);
        assert_eq!(
            reported(&world, &chained(1.9), failed(start, inside)),
            failed(start, inside)
        );
    }

    #[test]
    fn the_range_beside_the_edge_is_that_of_an_open_edge_and_the_own_one_on_a_ring_edge() {
        let mut world = World::new();
        let body = block(&mut world, 1, Vec3::ZERO, Vec3::new(10.0, 10.0, 10.0));
        let edge = traced(&world, body, world.body(body).edges().next().expect("an edge").id())
            .pieces
            .remove(0);
        let e = world.edge(edge.edge);
        assert_eq!(edge.edge_range(&world), (e.t0(), e.t1()));
        // The end faces of the block cap the piece in its cross sections at the vertices.
        assert!(
            (edge.range.0 - e.t0()).abs() < 1e-9 && (edge.range.1 - e.t1()).abs() < 1e-9,
            "the piece ends at its caps"
        );
        let (world, mut ring) = rounded_rim();
        let piece = &mut ring.pieces[0];
        assert_eq!(piece.edge_range(&world), piece.range);
        let period = piece.range.1 - piece.range.0;
        super::open_ring(piece, 1.0).expect("the torus closes from any parameter");
        assert_eq!(
            piece.edge_range(&world),
            (1.0, 1.0 + period),
            "past the end of the range of the edge"
        );
    }

    #[test]
    fn a_piece_moved_to_another_range_has_its_contact_curves_over_it() {
        let traced = rounded_edge();
        let mut piece = traced.pieces.into_iter().next().expect("one piece");
        let (a, b) = piece.range;
        let longer = (a - 1.0, b + 2.0);
        piece.refit(longer).expect("a cylinder reaches on");
        assert_eq!(piece.range, longer);
        for side in 0..2 {
            let contact = piece.contact(side);
            for u in [longer.0, longer.1] {
                let (uv, x) = at(
                    &piece,
                    u,
                    [piece.blended.contact_places().0, piece.blended.contact_places().1][side],
                );
                assert!(
                    contact.curve.eval(u).dist(x) < LINEAR_RESOLUTION,
                    "side {side} at {u}: {uv:?}"
                );
            }
        }
    }

    #[test]
    fn a_ring_is_opened_at_its_first_change_where_another_lies_elsewhere() {
        let (_, mut ring) = rounded_rim();
        let face = ring.pieces[0].supports[0];
        let change = |t: f64| Change {
            rolls_on: None,
            comes_back: None,
            side: 0,
            t,
            kind: Transition::Leaving,
            beyond: face,
            uv_beyond: Vec2::ZERO,
        };
        let piece = &mut ring.pieces[0];
        let (a, b) = piece.range;
        let period = b - a;
        assert_eq!(super::ring_opening(piece, &[]), None);
        assert_eq!(
            super::ring_opening(piece, &[change(a + 1.0)]),
            None,
            "one change opens nothing"
        );
        assert_eq!(
            super::ring_opening(piece, &[change(a + 1.0), change(a + 1.0 + period)]),
            None,
            "a change a period away lies at the same place"
        );
        assert_eq!(
            super::ring_opening(piece, &[change(a + 3.0), change(a + 1.0)]),
            Some(a + 1.0)
        );
        super::open_ring(piece, a + 1.0).expect("the torus closes from any parameter");
        assert_eq!(piece.range, (a + 1.0, a + 1.0 + period));
        assert!(piece.is_ring(), "the opened ring still covers the period");
        let start = piece.contact_point(0, piece.range.0);
        assert!(
            start.dist(piece.contact_point(0, piece.range.1)) < LINEAR_RESOLUTION,
            "it closes on itself"
        );
    }

    #[test]
    fn the_parts_of_a_piece_joined_to_itself_are_joined_around() {
        let (_, ring) = rounded_rim();
        let piece = &ring.pieces[0];
        let part = || TracedPiece {
            edge: piece.edge,
            chain: piece.chain,
            blended: piece.blended.clone(),
            range: piece.range,
            supports: piece.supports,
            passed: piece.passed.clone(),
            walls: piece.walls.clone(),
            square: piece.square,
            width: piece.width,
            reach: piece.reach,
            radius: piece.radius,
            rolls_on: piece.rolls_on,
            convex: piece.convex,
            contacts: piece.contacts.clone(),
            apex: None,
            ridge: None,
            caps: [None, None],
            zones: None,
            unreached: None,
        };
        let mut traced = vec![part()];
        let mut ends = vec![[PieceEnd::Joint(0, 1), PieceEnd::Joint(0, 0)]];
        super::replace_piece(&mut traced, &mut ends, 0, vec![part(), part(), part()]);
        assert_eq!(traced.len(), 3);
        let joint = |end: PieceEnd| match end {
            PieceEnd::Joint(p, k) => (p, k),
            other => panic!("a joint, got {other:?}"),
        };
        assert_eq!(
            ends.iter().map(|e| [joint(e[0]), joint(e[1])]).collect::<Vec<_>>(),
            [[(2, 1), (1, 0)], [(0, 1), (2, 0)], [(1, 1), (0, 0)],]
        );
    }

    #[test]
    fn the_parts_of_an_extension_run_from_the_part_that_holds_the_end_of_the_chain_to_the_open_end() {
        let mut world = World::new();
        let body = block(&mut world, 1, Vec3::ZERO, Vec3::new(10.0, 10.0, 10.0));
        let edge = world.body(body).edges().next().expect("a block has edges");
        let (t0, t1, id) = (edge.t0(), edge.t1(), edge.id());
        let v = edge.start().expect("an edge of a block has vertices").id();
        let rounded = traced(&world, body, id);
        let piece = &rounded.pieces[0];
        let part = |range: (f64, f64)| TracedPiece {
            range,
            blended: piece.blended.clone(),
            contacts: piece.contacts.clone(),
            caps: [None, None],
            zones: None,
            unreached: None,
            passed: piece.passed.clone(),
            walls: piece.walls.clone(),
            ridge: piece.ridge.clone(),
            square: piece.square,
            ..*piece
        };
        let step = (t1 - t0) / 8.0;
        // Beyond the start of the edge two parts, the inner one reaching onto the edge; one part beyond its end.
        let traced = vec![
            part((t0 - 3.0 * step, t0 - step)),
            part((t0 - step, t0 + step)),
            part((t0 + step, t1 + step)),
        ];
        let ends = vec![
            [PieceEnd::Open(v), PieceEnd::Joint(1, 0)],
            [PieceEnd::Joint(0, 1), PieceEnd::Joint(2, 0)],
            [PieceEnd::Joint(1, 1), PieceEnd::Open(v)],
        ];
        assert_eq!(super::extension_parts(&world, &traced, &ends, 0, 0), [(1, 0), (0, 0)]);
        assert_eq!(super::extension_parts(&world, &traced, &ends, 2, 1), [(2, 1)]);
        // A part that ends at the end of the chain holds it: nothing inwards of it is a part of the extension.
        let traced = vec![part((t0 - 3.0 * step, t0)), part((t0, t1 + step))];
        let ends = vec![
            [PieceEnd::Open(v), PieceEnd::Joint(1, 0)],
            [PieceEnd::Joint(0, 1), PieceEnd::Open(v)],
        ];
        assert_eq!(super::extension_parts(&world, &traced, &ends, 0, 0), [(0, 0)]);
    }

    #[test]
    fn subdivision_of_the_extension_does_not_move_the_mitre() {
        let (world, body, id) = cube_with_top_edge();
        let edge = world.edge(id);
        let v = edge.start().expect("a start").id();
        let peer = world.vertex(v).edges().find(|e| e.id() != id).expect("a second Edge");
        let k = usize::from(peer.start().expect("a start").id() != v);
        let pairs = super::MitreEnds::from([((id, v), peer.id()), ((peer.id(), v), id)]);
        let mut ends = vec![[PieceEnd::Open(v), PieceEnd::Cap], [PieceEnd::Cap; 2]];
        ends[1][k] = PieceEnd::Open(v);
        let mut pieces = vec![
            traced(&world, body, id).pieces.remove(0),
            traced(&world, body, peer.id()).pieces.remove(0),
        ];
        let meeting = |t| super::Meeting {
            t,
            corner: 0,
            partner: 1,
            mitre: Some(0),
        };
        let mut meets = super::Meets::from([((0, 0), vec![meeting(edge.t0())])]);
        let cuts = super::MitreCuts::at_meetings(&world, &pieces, &ends, &pairs, &meets).expect("one meeting");
        assert_eq!(cuts.gone, [false, false]);

        // Split the extension twice outside the incoming meeting.
        let step = (edge.t1() - edge.t0()) / 8.0;
        for (inner, at) in [(0, edge.t0() - step), (2, edge.t0() - 2.0 * step)] {
            let outer = pieces.len();
            pieces[inner].range.0 = at;
            let mut part = traced(&world, body, id).pieces.remove(0);
            part.range = (at - step, at);
            pieces.push(part);
            ends[inner][0] = PieceEnd::Joint(outer, 1);
            ends.push([PieceEnd::Open(v), PieceEnd::Joint(inner, 0)]);
        }
        let cuts = super::MitreCuts::at_meetings(&world, &pieces, &ends, &pairs, &meets).expect("same meeting");
        assert_eq!(cuts.gone, [false, false, true, true]);
        assert!(matches!(cuts.ends[0][0], PieceEnd::Open(w) if w == v));
        assert!(
            matches!(ends[0][0], PieceEnd::Joint(2, 1)),
            "the fallback retains the extension"
        );

        // A meeting on the subdivision needs the boundary incidences of both parts.
        let joint = pieces[0].range.0;
        for t in [joint, joint + LINEAR_RESOLUTION] {
            let at_joint = super::Meets::from([((0, 0), vec![meeting(t)])]);
            assert!(super::MitreCuts::at_meetings(&world, &pieces, &ends, &pairs, &at_joint).is_none());
        }

        // One end cannot be assigned independently to two different pieces.
        meets.insert((3, 0), vec![meeting(edge.t0() - 2.5 * step)]);
        assert!(super::MitreCuts::at_meetings(&world, &pieces, &ends, &pairs, &meets).is_none());
    }

    #[test]
    fn a_point_near_a_corner_lies_on_the_nearer_curve_of_the_rim() {
        let traced = rounded_edge();
        let piece = &traced.pieces[0];
        let (a, _) = piece.range;
        let (left, _) = piece.blended.contact_places();
        let both = TOL + LINEAR_RESOLUTION;
        // Beyond the start and beside the left contact curve, nearer to the cross curve.
        let (uv, x) = at(piece, a - 0.3 * both, left + 0.6 * both / RADIUS);
        assert_eq!(piece.locate(uv, x, TOL), PiecePlace::OnRim(PieceRim::End(0)));
        let (uv, x) = at(piece, a + 0.6 * both, left - 0.3 * both / RADIUS);
        assert_eq!(piece.locate(uv, x, TOL), PiecePlace::OnRim(PieceRim::Contact(0)));
    }

    #[test]
    fn a_piece_is_split_first_at_a_change_that_bounds_the_part_where_its_supports_hold() {
        // The faces beyond are those of a block; only their identity matters.
        let mut world = World::new();
        let body = block(&mut world, 1, Vec3::ZERO, Vec3::new(10.0, 10.0, 10.0));
        let beyond = world.body(body).faces().next().expect("a face").id();
        let change = |side: usize, t: f64, kind: Transition| Change {
            rolls_on: None,
            comes_back: None,
            side,
            t,
            kind,
            beyond,
            uv_beyond: Vec2::ZERO,
        };
        // A piece that lies beside its edge over its whole range.
        let over = (0.0, 60.0);
        let first = |changes: &[Change]| first_change(changes, over, over).map(|c| (c.side, c.t));
        assert_eq!(first(&[]), None);
        // Both sides enter their supports going up: the supports hold above the higher, the lowest change is the
        // place where the other side lies beyond its support already.
        let entering = [
            change(1, 5.1, Transition::Entering),
            change(0, 30.6, Transition::Entering),
        ];
        assert_eq!(first(&entering), Some((0, 30.6)));
        let leaving = [
            change(1, 54.6, Transition::Leaving),
            change(0, 40.0, Transition::Leaving),
        ];
        assert_eq!(first(&leaving), Some((0, 40.0)));
        // The supports hold between the entering at 10 and the leaving at 20: either bounds that part, the lower one
        // begins; the entering at 5 lies below the part, its walk meets it.
        let both = [
            change(0, 5.0, Transition::Entering),
            change(1, 10.0, Transition::Entering),
            change(0, 20.0, Transition::Leaving),
        ];
        assert_eq!(first(&both), Some((1, 10.0)));
        // The curve leaves its support beside the edge and comes back: the supports hold below 20 and above 40, the
        // lower part is kept.
        let twice = [
            change(0, 40.0, Transition::Entering),
            change(0, 20.0, Transition::Leaving),
        ];
        assert_eq!(first(&twice), Some((0, 20.0)));
        // They hold from 10 to 20 as well as above 40: the lower part is kept, and since the curve comes back above it,
        // the walk begins at its upper end.
        let lower = [change(1, 10.0, Transition::Entering)];
        assert_eq!(first(&[&lower[..], &twice].concat()), Some((0, 20.0)));
        // No part holds both supports: the lower of the highest entering and the lowest leaving.
        let crossed = [
            change(0, 20.0, Transition::Entering),
            change(1, 10.0, Transition::Leaving),
        ];
        assert_eq!(first(&crossed), Some((1, 10.0)));
    }

    #[test]
    fn a_piece_keeps_the_part_beside_its_edge_where_a_contact_curve_comes_back_onto_its_support_beyond_the_end() {
        let mut world = World::new();
        let body = block(&mut world, 1, Vec3::ZERO, Vec3::new(10.0, 10.0, 10.0));
        let beyond = world.body(body).faces().next().expect("a face").id();
        let change = |side: usize, t: f64, kind: Transition| Change {
            rolls_on: None,
            comes_back: None,
            side,
            t,
            kind,
            beyond,
            uv_beyond: Vec2::ZERO,
        };
        // The edge spans [0, 10], the piece reaches 20 beyond each end. Both contact curves leave their supports just
        // inside an end, the first at 0.5 from it, and are back on them 12 beyond it: the piece keeps the part beside
        // the edge at either end, the walk goes away from it.
        let (range, beside) = ((-20.0, 30.0), (0.0, 10.0));
        let first = |changes: &[Change]| first_change(changes, range, beside).map(|c| (c.side, c.t));
        let below = [
            change(1, -12.0, Transition::Leaving),
            change(0, -10.0, Transition::Leaving),
            change(0, -4.0, Transition::Entering),
            change(1, 0.5, Transition::Entering),
        ];
        assert_eq!(first(&below), Some((1, 0.5)));
        let above = [
            change(1, 9.5, Transition::Leaving),
            change(0, 14.0, Transition::Leaving),
            change(0, 20.0, Transition::Entering),
            change(1, 22.0, Transition::Entering),
        ];
        assert_eq!(first(&above), Some((1, 9.5)));
        // At both ends: the curves come back above the part beside the edge, whose upper end begins.
        assert_eq!(first(&[below, above].concat()), Some((1, 9.5)));
        // A curve off its support beside the whole edge: the part nearest to the edge is kept, at its end towards it.
        let off = [
            change(0, -3.0, Transition::Leaving),
            change(0, 11.0, Transition::Entering),
        ];
        assert_eq!(first(&off), Some((0, 11.0)));
        // Of two parts beyond the lower end the upper one is nearer, beyond the upper end the lower one.
        let far = [
            change(0, -12.0, Transition::Leaving),
            change(0, -9.0, Transition::Entering),
            change(0, -5.0, Transition::Leaving),
        ];
        assert_eq!(first(&far), Some((0, -9.0)));
        let far = [
            change(0, 15.0, Transition::Entering),
            change(0, 19.0, Transition::Leaving),
            change(0, 22.0, Transition::Entering),
        ];
        assert_eq!(first(&far), Some((0, 19.0)));
        // A part that ends at the end of the edge within the parameter resolution does not lie beside it.
        let touching = [
            change(0, 0.0, Transition::Leaving),
            change(0, 6.0, Transition::Entering),
        ];
        assert_eq!(first(&touching), Some((0, 6.0)));
    }

    /// The parts of a range on which a contact curve of the round of the cube edge lies on its support, a face of the
    /// cube: the range of the edge where the range reaches beyond both ends (the contact line leaves the face there),
    /// the range itself where it lies inside the edge, nothing where it lies wholly beyond an end, and the range itself
    /// for a side that rolls along a cliff edge, whose contact is that edge.
    #[test]
    fn the_parts_of_a_range_on_its_support_lie_between_the_crossings_of_the_contact_curve_with_its_loops() {
        let (world, body, edge) = cube_with_top_edge();
        let mut traced = traced(&world, body, edge);
        let (t0, t1) = traced.pieces[0].edge_range(&world);
        // The piece reaches over the edge; reaching on beyond both ends, its contact lines leave their faces there.
        let (a, b) = (t0 - RADIUS, t1 + RADIUS);
        traced.pieces[0]
            .refit((a, b))
            .expect("a round of planes reaches beyond its edge");
        let piece = &traced.pieces[0];
        let same = |parts: &[Range], expected: &[(f64, f64)]| {
            parts.len() == expected.len()
                && parts
                    .iter()
                    .zip(expected)
                    .all(|(p, &(lo, hi))| same_parameter(p.lo(), lo) && same_parameter(p.hi(), hi))
        };
        let inside = Range::new(t0 + 1.0, t1 - 1.0);
        for side in 0..2 {
            let whole = parts_on_support(&world, piece, side, Range::new(a, b)).expect("crossings");
            assert!(
                same(&whole, &[(t0, t1)]),
                "side {side}: {whole:?} against the edge {t0}, {t1}"
            );
            let within = parts_on_support(&world, piece, side, inside).expect("crossings");
            assert!(same(&within, &[(inside.lo(), inside.hi())]), "side {side}: {within:?}");
            let beyond = parts_on_support(&world, piece, side, Range::new(a, (a + t0) / 2.0)).expect("crossings");
            assert!(
                beyond.is_empty(),
                "side {side}: {beyond:?} beyond the start of the edge"
            );
        }
        // The crossing at an end of the edge is known within the tolerances: a range that reaches less than that over
        // it has no part there, one that reaches farther has.
        let sum = |side: usize| piece.contact(side).tolerance() + LINEAR_RESOLUTION;
        for side in 0..2 {
            for noise in [1e-13, 1.5e-11, 1e-9, 1e-7, 0.5 * sum(side)] {
                for over in [Range::new(a, t0 + noise), Range::new(t1 - noise, b)] {
                    let held = parts_on_support(&world, piece, side, over).expect("crossings");
                    assert!(held.is_empty(), "side {side}, {noise} over the end: {held:?}");
                }
            }
            let more = 3.0 * sum(side);
            let held = parts_on_support(&world, piece, side, Range::new(a, t0 + more)).expect("crossings");
            assert!(same(&held, &[(t0, t0 + more)]), "side {side}, over the start: {held:?}");
            let held = parts_on_support(&world, piece, side, Range::new(t1 - more, b)).expect("crossings");
            assert!(same(&held, &[(t1 - more, t1)]), "side {side}, over the end: {held:?}");
        }
        // The same piece rolled along an edge of its support on side 0: its contact is that edge, and it holds it.
        let cliff = world
            .face(piece.supports[0])
            .lanes()
            .map(|l| l.edge().id())
            .find(|&e| e != edge)
            .expect("the face has other edges");
        let rolled = TracedPiece {
            edge: piece.edge,
            chain: piece.chain,
            blended: piece.blended.clone(),
            range: piece.range,
            supports: piece.supports,
            rolls_on: [Some(cliff), None],
            passed: piece.passed.clone(),
            walls: piece.walls.clone(),
            square: piece.square,
            width: piece.width,
            reach: piece.reach,
            radius: piece.radius,
            convex: piece.convex,
            contacts: piece.contacts.clone(),
            apex: piece.apex,
            ridge: piece.ridge.clone(),
            caps: [None, None],
            zones: None,
            unreached: None,
        };
        let over = Range::new(a, b);
        let held = parts_on_support(&world, &rolled, 0, over).expect("no crossings asked");
        assert!(same(&held, &[(a, b)]), "a rolled side holds the whole range: {held:?}");
    }

    /// The part of the round of the cube edge between two parameters is within the minimum size where one of its
    /// contact curves, straight lines along the edge, is not certainly longer than ten times its tolerance: the three
    /// values of the comparison and a part of no length.
    #[test]
    fn a_part_of_a_piece_is_within_the_minimum_size_where_its_contact_curve_is_not_certainly_longer() {
        let traced = rounded_edge();
        let piece = &traced.pieces[0];
        let u = (piece.range.0 + piece.range.1) / 2.0;
        let tol = piece.contact(0).tolerance();
        let minimum = MIN_FEATURE_FACTOR * tol;
        // The contact curves are lines of the speed 1 along x: a length is a difference of parameters.
        for (apart, within) in [
            (0.0, true),
            (0.2 * minimum, true),
            (minimum - 0.5 * tol, true),
            (minimum, true),
            (minimum + 0.5 * tol, true),
            (minimum + 2.0 * tol, false),
            (2.0 * minimum, false),
            (1.0, false),
        ] {
            assert_eq!(piece.is_within_minimum_size(u, u + apart), within, "up: {apart}");
            assert_eq!(piece.is_within_minimum_size(u + apart, u), within, "down: {apart}");
        }
    }

    /// The changes of a piece, all entering its support going up, on both sides; the faces beyond only matter by
    /// their identity.
    fn entering_changes(beyond: pm_topology::FaceId, places: &[(usize, f64)]) -> Vec<Change> {
        places
            .iter()
            .map(|&(side, t)| Change {
                rolls_on: None,
                comes_back: None,
                side,
                t,
                kind: Transition::Entering,
                beyond,
                uv_beyond: Vec2::ZERO,
            })
            .collect()
    }

    #[test]
    fn the_changes_within_the_minimum_size_of_each_other_form_a_group_in_the_order_of_the_walk() {
        let traced = rounded_edge();
        let piece = &traced.pieces[0];
        let beyond = piece.supports[0];
        let u = (piece.range.0 + piece.range.1) / 2.0;
        let minimum = MIN_FEATURE_FACTOR * piece.contact(0).tolerance();
        let places = |group: &[Change]| group.iter().map(|c| (c.side, c.t)).collect::<Vec<_>>();
        let down = Comparison::Less;
        let up = Comparison::Greater;
        // A walk down from the highest entering change: the next one on the other side, closer than the minimum size.
        let changes = entering_changes(beyond, &[(1, u), (0, u - 0.3 * minimum)]);
        assert_eq!(
            places(&changes_at_one_cross_section(piece, &changes, changes[0], down)),
            [(1, u), (0, u - 0.3 * minimum)],
            "both sides change at once"
        );
        // The same change on the same side: the side takes the last of them.
        let changes = entering_changes(beyond, &[(0, u), (0, u - 0.3 * minimum)]);
        assert_eq!(
            places(&changes_at_one_cross_section(piece, &changes, changes[0], down)),
            [(0, u), (0, u - 0.3 * minimum)],
            "one side twice"
        );
        // At the same parameter: the group at the distance zero, whichever of the two comes first.
        let changes = entering_changes(beyond, &[(1, u), (0, u)]);
        assert_eq!(
            places(&changes_at_one_cross_section(piece, &changes, changes[0], down)),
            [(1, u), (0, u)]
        );
        assert_eq!(
            places(&changes_at_one_cross_section(piece, &changes, changes[1], down)),
            [(0, u), (1, u)]
        );
        // Certainly farther than the minimum size: one change of its own, as before.
        let changes = entering_changes(beyond, &[(1, u), (0, u - 3.0 * minimum)]);
        assert_eq!(
            places(&changes_at_one_cross_section(piece, &changes, changes[0], down)),
            [(1, u)]
        );
        // A change behind the first, in the other direction of the walk, is not part of its group.
        let changes = entering_changes(beyond, &[(1, u), (0, u - 0.3 * minimum)]);
        assert_eq!(
            places(&changes_at_one_cross_section(piece, &changes, changes[0], up)),
            [(1, u)],
            "behind the first"
        );
        // Each part between two changes is within the minimum size, though the last lies farther from the first.
        let step = 0.7 * minimum;
        let changes = entering_changes(
            beyond,
            &[(1, u), (0, u - step), (1, u - 2.0 * step), (0, u - 3.0 * step)],
        );
        assert_eq!(
            places(&changes_at_one_cross_section(piece, &changes, changes[0], down)).len(),
            4,
            "the chain of changes each within the minimum size of the one before"
        );
        // An exact tie of the distances of two candidates picks either; a gap of one part ends the chain.
        let changes = entering_changes(beyond, &[(1, u), (0, u - step), (1, u - step - 3.0 * minimum)]);
        assert_eq!(
            places(&changes_at_one_cross_section(piece, &changes, changes[0], down)),
            [(1, u), (0, u - step)],
            "a part certainly longer than the minimum size ends the group"
        );
    }

    #[test]
    fn a_change_of_the_other_kind_or_one_the_ball_rolls_beyond_is_never_in_a_group() {
        let traced = rounded_edge();
        let piece = &traced.pieces[0];
        let beyond = piece.supports[0];
        let u = (piece.range.0 + piece.range.1) / 2.0;
        let minimum = MIN_FEATURE_FACTOR * piece.contact(0).tolerance();
        let down = Comparison::Less;
        let near = u - 0.3 * minimum;
        let base = entering_changes(beyond, &[(1, u), (0, near)]);
        let group = |changes: &[Change]| changes_at_one_cross_section(piece, changes, changes[0], down).len();
        assert_eq!(group(&base), 2);
        // The other kind: the part between an entering and a leaving change holds both supports, no change of one.
        let mut other_kind = base.clone();
        other_kind[1].kind = Transition::Leaving;
        assert_eq!(group(&other_kind), 1);
        // A ball that rolls on a cliff edge beyond the first, or the next one, or returns over it, walks on its own.
        let edge = piece.edge;
        let mut first_rolls = base.clone();
        first_rolls[0].rolls_on = Some(edge);
        assert_eq!(group(&first_rolls), 1);
        let mut next_rolls = base.clone();
        next_rolls[1].rolls_on = Some(edge);
        assert_eq!(group(&next_rolls), 1);
        let mut returns = base;
        returns[1].comes_back = Some((near, Vec2::ZERO));
        assert_eq!(group(&returns), 1);
    }

    /// The kink of the sides of [`kinked_prism`] at their shared edge, in rad: far below what a sharp edge has, like
    /// the faces of a smooth edge that continue each other only within the accuracy of their fits.
    const KINK: f64 = 1e-6;

    /// The radius of a ball for which the kink of [`kinked_prism`] is smooth: it moves the contact points on both sides
    /// apart by far less than the largest local tolerance ([`smooth_for_ball`]).
    const SMALL_BALL: f64 = 1.0;

    /// The radius of a ball for which the kink of [`kinked_prism`] is sharp: over it the kink moves the contact points
    /// on both sides apart by twice the largest local tolerance ([`smooth_for_ball`]).
    const BALL_THE_KINK_MOVES: f64 = 2.0 * MAX_LOCAL_TOL / KINK;

    /// The half width of [`kinked_prism`] in x: the length of each side that meets at the kink.
    const SIDE: f64 = 20.0;

    /// A prism from z = −30 to 30 whose sides y = 0 for x in [0, [`SIDE`]] and the one beyond, turned by [`KINK`]
    /// about z, meet at the vertical edge through ([`SIDE`], 0), stored as smooth if `smooth`. That edge and the
    /// faces of both sides.
    fn kinked_prism(world: &mut World, smooth: bool) -> (EdgeId, FaceId, FaceId) {
        let body = prism(
            world,
            1,
            &[
                (0.0, 0.0),
                (SIDE, 0.0),
                (2.0 * SIDE, SIDE * KINK),
                (2.0 * SIDE, SIDE),
                (0.0, SIDE),
            ],
        );
        let kink = Vec3::new(SIDE, 0.0, 0.0);
        let at = |v: Option<pm_topology::VertexRef<'_>>| {
            v.is_some_and(|v| (v.point() - kink).cross(Vec3::Z).length() < LINEAR_RESOLUTION)
        };
        let edge = world
            .body(body)
            .edges()
            .find(|e| at(e.start()) && at(e.end()))
            .expect("the prism has the edge at the kink");
        let faces: Vec<FaceId> = edge.faces().map(|f| f.id()).collect();
        let [a, b] = faces[..] else {
            panic!("the edge at the kink has two sides, got {faces:?}");
        };
        let id = edge.id();
        world.edge_mut(id).set_smooth(smooth);
        (id, a, b)
    }

    /// The face `f` with the place of the foot of `p` on its plane, inside the face or beyond it: a contact point on
    /// its support.
    fn on_face(world: &World, f: FaceId, p: Vec3) -> (FaceId, Vec2) {
        let uv = world
            .face(f)
            .surface()
            .uv_of(p, Vec2::ZERO)
            .expect("a side of a prism is a plane");
        (f, uv)
    }

    #[test]
    fn a_joint_whose_contact_point_lies_off_its_support_is_no_change_of_support() {
        let mut world = World::new();
        let (_, first, second) = kinked_prism(&mut world, true);
        let tol = LINEAR_RESOLUTION;
        // Both contact points inside their sides, far from the smooth edge between them: a change no edge resolves.
        let (p, q) = (
            Vec3::new(0.5 * SIDE, 0.0, 0.0),
            Vec3::new(1.5 * SIDE, 0.5 * SIDE * KINK, 0.0),
        );
        let (f, uv) = on_face(&world, first, p);
        let (a, b) = if world.face(f).classify(uv) == Containment::Inside {
            (first, second)
        } else {
            (second, first)
        };
        assert!(
            support_change(
                &world,
                on_face(&world, a, p),
                on_face(&world, b, q),
                p,
                (tol, SMALL_BALL)
            )
            .is_none()
        );
        // The contact point of the next piece above the prism, off its side: no change, the corner lies on nothing.
        let above = q + Vec3::new(0.0, 0.0, 40.0);
        let off = support_change(
            &world,
            on_face(&world, a, p),
            on_face(&world, b, above),
            p,
            (tol, SMALL_BALL),
        );
        assert_eq!(off, Some(CornerOn::Nothing));
        let off = support_change(
            &world,
            on_face(&world, b, above),
            on_face(&world, a, p),
            p,
            (tol, SMALL_BALL),
        );
        assert_eq!(off, Some(CornerOn::Nothing));
        // On the same support the joint is inside it, off or not.
        assert_eq!(
            support_change(
                &world,
                on_face(&world, a, p),
                on_face(&world, a, p),
                p,
                (tol, SMALL_BALL)
            ),
            Some(CornerOn::Nothing)
        );
    }

    /// A crossing of a contact curve over the range (100, 200) of its piece: along the boundary of one lane over
    /// [t0, t1] (a point where they are equal), with the parameters of the edge 10 times as large.
    fn crossing_on_one_lane(t0: f64, t1: f64, kind: Transition) -> pm_face_algorithms::Crossing {
        let span = pm_face_algorithms::LaneSpan {
            lane: pm_topology::LanePos { r#loop: 0, index: 0 },
            t0,
            t1,
            lane_t0: 10.0 * t0,
            lane_t1: 10.0 * t1,
        };
        pm_face_algorithms::Crossing {
            t0,
            t1,
            lanes: vec![span],
            kind,
        }
    }

    #[test]
    fn a_run_along_an_edge_beyond_the_end_of_the_chain_leaves_the_support_at_that_end() {
        let range = (100.0, 200.0);
        // From the end of the chain at 150 out to the end of the range: a hit in a point at 150.
        let mut crossings = vec![crossing_on_one_lane(150.0, 200.0, Transition::Leaving)];
        assert_eq!(left_along_edge(&mut crossings, range, 150.0, 1), Some(150.0));
        assert_eq!((crossings[0].t0, crossings[0].t1), (150.0, 150.0));
        assert_eq!(crossings[0].lanes[0].lane_t0, 1500.0);
        assert!(crossings[0].in_a_point());
        // The same at the start of the chain: the end of the run towards the chain counts.
        let mut crossings = vec![crossing_on_one_lane(100.0, 120.0, Transition::Entering)];
        assert_eq!(left_along_edge(&mut crossings, range, 120.0, 0), Some(120.0));
        assert_eq!(crossings[0].lanes[0].lane_t1, 1200.0);
        // A run that begins inside the chain lies along the edge where a ball stands, and stays.
        let mut crossings = vec![crossing_on_one_lane(140.0, 200.0, Transition::Leaving)];
        assert_eq!(left_along_edge(&mut crossings, range, 150.0, 1), None);
        assert_eq!((crossings[0].t0, crossings[0].t1), (140.0, 200.0));
        // A run that ends before the end of the range bounds the support farther out, and a point is no run.
        let mut crossings = vec![crossing_on_one_lane(150.0, 180.0, Transition::Leaving)];
        assert_eq!(left_along_edge(&mut crossings, range, 150.0, 1), None);
        let mut crossings = vec![crossing_on_one_lane(150.0, 150.0, Transition::Leaving)];
        assert_eq!(left_along_edge(&mut crossings, range, 150.0, 1), None);
    }

    #[test]
    fn a_contact_curve_on_the_edge_from_an_end_changes_the_support_where_it_passes_off_to_the_far_side() {
        let range = (100.0, 200.0);
        // On the edge from the start up to 110.1, then off it: the change there, whether the crossings see a place
        // along the edge or a point.
        let along = crossing_on_one_lane(100.0, 110.1, Transition::Leaving);
        assert_eq!(change_place(&along, Some(0), range), Some((110.1, 1101.0)));
        let point = crossing_on_one_lane(110.1, 110.1, Transition::Leaving);
        assert!(!is_own_end(&point, Some(0), range));
        assert_eq!(change_place(&point, Some(0), range), Some((110.1, 1101.0)));
        // Towards the end: on the edge from 190 up to the end, entering before it.
        let towards = crossing_on_one_lane(190.0, 200.0, Transition::Entering);
        assert_eq!(change_place(&towards, Some(1), range), Some((190.0, 1900.0)));
        // Passing back towards the start, onto the support it lies on beyond: the start's own crossing, no change.
        let own = crossing_on_one_lane(100.00008, 100.00008, Transition::Entering);
        assert!(is_own_end(&own, Some(0), range));
        assert_eq!(change_place(&own, Some(0), range), None);
        assert_eq!(
            change_place(
                &crossing_on_one_lane(100.0, 110.1, Transition::Entering),
                Some(0),
                range
            ),
            None
        );
        // At the end itself: a corner of its own, whichever way.
        let at_start = crossing_on_one_lane(100.0, 100.0, Transition::Leaving);
        assert!(is_own_end(&at_start, Some(0), range));
        assert_eq!(change_place(&at_start, Some(0), range), None);
        // Along the boundary inside the range: a touch; a point that no end reaches on its edge: the change there,
        // the general case of which the crossing off the edge from an end in a point is the special one.
        let inside = crossing_on_one_lane(140.0, 150.0, Transition::Leaving);
        assert_eq!(change_place(&inside, None, range), None);
        let free = crossing_on_one_lane(110.1, 110.1, Transition::Leaving);
        assert!(!is_own_end(&free, None, range));
        assert_eq!(change_place(&free, None, range), change_place(&point, Some(0), range));
        // Along the whole range: no end of its own away from the ends.
        assert_eq!(
            change_place(&crossing_on_one_lane(100.0, 200.0, Transition::Leaving), None, range),
            None
        );
    }

    #[test]
    fn a_joint_whose_contact_point_lies_on_the_edge_between_its_supports_changes_the_support_there_smooth_or_sharp() {
        let tol = LINEAR_RESOLUTION;
        // On the edge at the kink, inside it: the place where a ball that rolled along that edge as a cliff edge
        // reaches the face beyond it, or where a contact curve crosses the edge stored as smooth.
        let on = Vec3::new(SIDE, 0.0, 0.0);
        let corner = |smooth: bool| {
            let mut world = World::new();
            let (edge, a, b) = kinked_prism(&mut world, smooth);
            let change = support_change(
                &world,
                on_face(&world, a, on),
                on_face(&world, b, on),
                on,
                (tol, SMALL_BALL),
            );
            (edge, change)
        };
        let (sharp_edge, sharp) = corner(false);
        let (smooth_edge, smooth) = corner(true);
        assert!(
            matches!(sharp, Some(CornerOn::Edge(e, _)) if e == sharp_edge),
            "{sharp:?}"
        );
        // The general case, over the edge stored as smooth: the same corner at the same place.
        assert_eq!(sharp_edge, smooth_edge);
        assert_eq!(sharp, smooth);
        // Both contact points inside their sides, away from the sharp edge: a change no edge resolves.
        let mut world = World::new();
        let (_, a, b) = kinked_prism(&mut world, false);
        let (p, q) = (
            Vec3::new(0.5 * SIDE, 0.0, 0.0),
            Vec3::new(1.5 * SIDE, 0.5 * SIDE * KINK, 0.0),
        );
        let inside = |f: FaceId, x: Vec3| world.face(f).classify(on_face(&world, f, x).1) == Containment::Inside;
        let (a, b) = if inside(a, p) { (a, b) } else { (b, a) };
        assert!(
            support_change(
                &world,
                on_face(&world, a, p),
                on_face(&world, b, q),
                p,
                (tol, SMALL_BALL)
            )
            .is_none()
        );
    }

    #[test]
    fn a_contact_point_off_a_smooth_edge_by_a_gap_up_to_the_largest_local_tolerance_lies_on_it() {
        let mut world = World::new();
        let (edge, a, b) = kinked_prism(&mut world, true);
        let tol = LINEAR_RESOLUTION;
        let on_edge = |world: &World, p: Vec3| on_edge_within(world.edge(edge), p, (tol, SMALL_BALL));
        let beside = |gap: f64| Vec3::new(SIDE, gap, 0.0);
        // Within the tolerances of the contact curve and the edge: on the edge, smooth or not.
        let within = beside(0.5 * (tol + world.edge(edge).tolerance()));
        assert!(on_edge(&world, within).is_some());
        // A gap above both tolerances and below the largest local tolerance: on the smooth edge, at its point beside.
        let gap = 0.5 * MAX_LOCAL_TOL;
        let t = on_edge(&world, beside(gap)).expect("on the smooth edge");
        assert!(world.edge(edge).curve().eval(t).dist(beside(0.0)) < LINEAR_RESOLUTION);
        // The corner there takes the gap into its tolerance.
        let on = support_change(
            &world,
            on_face(&world, a, beside(gap)),
            on_face(&world, b, beside(gap)),
            beside(gap),
            (tol, SMALL_BALL),
        )
        .expect("the support changes on the smooth edge");
        assert!(matches!(on, CornerOn::Edge(e, _) if e == edge), "{on:?}");
        let mut corners = Corners {
            world: &world,
            corners: Vec::new(),
        };
        let corner = corners.add(beside(gap), tol, on);
        assert!(corners.corners[corner].tol >= gap, "{}", corners.corners[corner].tol);
        // Above the largest local tolerance: off the edge, no change there.
        assert_eq!(on_edge(&world, beside(2.0 * MAX_LOCAL_TOL)), None);
        let far = beside(2.0 * MAX_LOCAL_TOL);
        assert!(
            support_change(
                &world,
                on_face(&world, a, far),
                on_face(&world, b, far),
                far,
                (tol, SMALL_BALL)
            )
            .is_none()
        );
        // Nearer to the top edge of a side than to the smooth edge: not on it, though within the gap.
        let near_top = Vec3::new(SIDE - 0.6 * MAX_LOCAL_TOL, 0.0, 30.0 - 0.1 * MAX_LOCAL_TOL);
        assert_eq!(on_edge(&world, near_top), None);
        // The same gap at an edge not stored as smooth whose kink moves the contact points of the ball by more than the
        // largest local tolerance: off it; within the tolerances still on it.
        let mut sharp = World::new();
        let (edge, ..) = kinked_prism(&mut sharp, false);
        let big = (tol, BALL_THE_KINK_MOVES);
        assert_eq!(on_edge_within(sharp.edge(edge), beside(gap), big), None);
        assert!(on_edge_within(sharp.edge(edge), within, big).is_some());
        // A ball whose contact points the kink moves by less: smooth for it, on the edge as at the edge stored as smooth
        // (the special case of the flag against the general one of the opening).
        let small = on_edge_within(sharp.edge(edge), beside(gap), (tol, SMALL_BALL));
        assert_eq!(small, on_edge(&world, beside(gap)));
    }

    /// The chain of the round of [`CAP_EDGE_ROUND`] of the cap edge of [`rounded_mouth`], with that edge and the
    /// vertex where the chain ends at the front of the pocket.
    fn cap_edge_chain(world: &World, body: BodyId, cap: EdgeId) -> (crate::blend::definition::Chain, VertexId) {
        let spec = BlendChainSpec {
            edges: vec![cap],
            section: Arc::new(BlendSection::circular(Law::Constant(CAP_EDGE_ROUND))),
            skip_unblendable: false,
            courses: SectionCourses::default(),
        };
        let options = BlendOptions::default();
        let found = chains(
            world,
            body,
            &[spec],
            (|_| options.propagation.follows_tangents(), options.propagation.kink()),
        )
        .expect("the cap edge can be rounded");
        let front = world
            .edge(cap)
            .vertices()
            .find(|v| v.point().x.abs() < LINEAR_RESOLUTION)
            .expect("the cap edge ends at the front")
            .id();
        let chain = found.into_iter().next().expect("one chain");
        (chain, front)
    }

    /// The angle at which the next side of the prism of
    /// [`a_piece_carries_the_reach_of_the_sheet_beyond_the_ends_of_its_chain`] leaves the end of its rounded edge,
    /// measured from the extension of that edge, in rad: 25°, flat enough that the side caps the round farther than
    /// the least reach of a sheet beyond the end of the edge (cot 25° + 1 ≈ 3.14 widths against 2).
    const OBLIQUE_CAP: f64 = 25.0 * std::f64::consts::TAU / 360.0;

    #[test]
    fn a_piece_carries_the_reach_of_the_sheet_beyond_the_ends_of_its_chain() {
        // Across both ends of a top edge of a cube the sides cap the round at the end of the chain: the least reach,
        // by which the piece is extended at both ends.
        let traced_cube = rounded_edge();
        let piece = &traced_cube.pieces[0];
        let least = BLEND_EXTENSION_LIMIT * piece.width;
        assert!(
            (piece.reach - least).abs() < LINEAR_RESOLUTION,
            "the least reach: {}",
            piece.reach
        );
        // The general case: the top edge of the side y = 0 of a prism whose next side leaves the end of that edge at
        // 25° to its extension, towards the contact curve on the top. That side caps the round obliquely: its cut ends
        // on the contact curve at w · cot 25° along the edge beyond its end, w the width of the strip, and the sheet
        // reaches one width farther. The piece carries that reach, the larger of its two ends.
        let (sin, cos) = pm_numerics::sin_cos(OBLIQUE_CAP);
        let mut world = World::new();
        let body = prism(
            &mut world,
            1,
            &[
                (0.0, 0.0),
                (SIDE, 0.0),
                (SIDE + SIDE * cos, SIDE * sin),
                (SIDE + SIDE * cos, 2.0 * SIDE),
                (0.0, 2.0 * SIDE),
            ],
        );
        let top = 30.0;
        let at = |v: Option<pm_topology::VertexRef<'_>>, p: Vec3| v.is_some_and(|v| v.point().dist(p) < 1e-9);
        let (a, b) = (Vec3::new(0.0, 0.0, top), Vec3::new(SIDE, 0.0, top));
        let edge = world
            .body(body)
            .edges()
            .find(|e| (at(e.start(), a) && at(e.end(), b)) || (at(e.start(), b) && at(e.end(), a)))
            .map(|e| e.id())
            .expect("the prism has the top edge of its side y = 0");
        let rounded = traced(&world, body, edge);
        let piece = &rounded.pieces[0];
        let expected = (cos / sin + 1.0) * piece.width;
        assert!(
            (piece.reach - expected).abs() < LINEAR_RESOLUTION,
            "one width beyond w · cot 25°, {expected}, got {}",
            piece.reach
        );
        assert!(
            piece.reach > BLEND_EXTENSION_LIMIT * piece.width,
            "farther than the least reach"
        );
        // The piece ends at the farthest place of its cap at both ends: beyond the oblique end, where the side meets
        // the contact curve on the top w · cot 25° beyond it, and at the end where the side x = 0 stands across the
        // edge.
        let e = world.edge(edge);
        let oblique_at_end = at(e.end(), b);
        for (k, end) in [(0, piece.range.0), (1, piece.range.1)] {
            let cap = piece.caps[k].as_ref().expect("both ends are capped");
            assert!(
                (end - cap.reach).abs() < 1e-12,
                "the range ends at the cap: {end} {}",
                cap.reach
            );
        }
        let (beyond_start, beyond_end) = (e.t0() - piece.range.0, piece.range.1 - e.t1());
        let (oblique, across) = if oblique_at_end {
            (beyond_end, beyond_start)
        } else {
            (beyond_start, beyond_end)
        };
        assert!(
            oblique > 0.0 && oblique < expected,
            "the oblique cap reaches beyond the end: {oblique}"
        );
        assert!(
            across.abs() < 1e-9,
            "the cap across the edge stands at its end: {across}"
        );
    }

    #[test]
    fn a_blend_holds_over_its_edge_up_to_where_it_ends_before_an_end() {
        // The general case: the blend of the cap edge on its faces holds over the whole edge, and its widths are
        // those at the ends of the edge. A blend that ends before an end holds up to there, and its width at that end
        // is the one there.
        let mut world = World::new();
        let (body, cap) = rounded_mouth(&mut world);
        let (chain, _) = cap_edge_chain(&world, body, cap);
        let mut blend = blend_of_edge(&world, cap, &chain, &Continuations::new()).expect("the blend of the cap edge");
        let e = world.edge(cap);
        assert_eq!(blend.holds(e), (e.t0(), e.t1()), "over the whole edge");
        let whole = end_widths(&world, cap, &blend).expect("the widths at the ends of the edge");
        let middle = (e.t0() + e.t1()) / 2.0;
        let short = |upper| {
            Some(Arc::new(super::UnreachedEnd {
                upper,
                stop: SectionStop::unresolved(
                    middle,
                    SectionRejection::Solve {
                        at: if upper { e.t1() } else { e.t0() },
                        error: pm_numerics::SolveError::NotConverged,
                    },
                ),
            }))
        };
        blend.ends_before = short(true);
        assert_eq!(blend.holds(e), (e.t0(), middle), "up to where it ends before its end");
        let widths = end_widths(&world, cap, &blend).expect("the widths at the ends of the part it holds over");
        assert_eq!(widths[0], whole[0], "the start is that of the edge");
        let p = e.curve().eval(middle);
        let at_middle = [pm_geometry::SupportSide::Left, pm_geometry::SupportSide::Right]
            .map(|side| blend.blended.contact_at(side, middle).expect("a cross section").dist(p));
        assert!(
            (widths[1] - at_middle[0].max(at_middle[1])).abs() < 1e-12,
            "the width where the blend ends: {widths:?} {at_middle:?}"
        );
        blend.ends_before = short(false);
        assert_eq!(blend.holds(e), (middle, e.t1()), "from where it ends before its start");
    }

    #[test]
    fn an_edge_along_the_extension_of_the_chain_caps_nothing_whichever_way_it_points() {
        // At the front end of the chain of the cap edge of `rounded_mouth` the edge between the front and the flank
        // leaves the vertex downwards, exactly along the cap edge, which arrives there from below: the line of that
        // edge is the extension of the chain, which the contact curve on the flank runs beside at the width of the
        // strip and never meets. It caps nothing, and the reach is that of the other side. At the back end of the
        // chain the edges of the back of the pocket stand across it: they cap the blend there at the end of the chain,
        // which needs nothing beyond it, and none is tangent.
        let mut world = World::new();
        let (body, cap) = rounded_mouth(&mut world);
        let (chain, front) = cap_edge_chain(&world, body, cap);
        let blend = blend_of_edge(&world, cap, &chain, &Continuations::new()).expect("the blend of the cap edge");
        let widths = end_widths(&world, cap, &blend).expect("the widths at its ends");
        let k = usize::from(world.edge(cap).end().is_some_and(|v| v.id() == front));
        let reach = cap_reach(&world, cap, k, &blend, widths[k]).expect("the end has cross sections");
        let along: Vec<EdgeId> = world
            .vertex(front)
            .edges()
            .filter(|e| e.id() != cap && !e.is_smooth())
            .filter(|e| {
                e.direction_at(front)
                    .1
                    .is_some_and(|t| t.dot(Vec3::Z) < -1.0 + LINEAR_RESOLUTION)
            })
            .map(|e| e.id())
            .collect();
        assert_eq!(reach.tangent, along, "the edge along the extension and only it");
        assert!(
            reach.reach >= reach.need + widths[k],
            "one width beyond the need: {reach:?}"
        );
        // The general case: the edge of the chain along the top of the pocket, at the back.
        let last = *chain
            .edges
            .iter()
            .find(|&&x| x != cap)
            .expect("the chain runs on along the top of the pocket");
        let blend = blend_of_edge(&world, last, &chain, &Continuations::new()).expect("the blend of the last edge");
        let widths = end_widths(&world, last, &blend).expect("the widths at its ends");
        let back = usize::from(world.edge(last).end().is_some_and(|v| v.point().x > 10.0));
        let reach = cap_reach(&world, last, back, &blend, widths[back]).expect("the end has cross sections");
        assert!(reach.tangent.is_empty(), "the back stands across the chain: {reach:?}");
        assert!(reach.need.abs() < LINEAR_RESOLUTION, "a cap across: {reach:?}");
        assert!(
            (reach.reach - BLEND_EXTENSION_LIMIT * widths[back]).abs() < LINEAR_RESOLUTION,
            "the least reach: {reach:?}"
        );
        // The other way: at the end of the straight top edge of `rounded_block` the arc of the corner on the top face
        // leaves the vertex forwards, along the extension of the edge, and caps nothing either.
        let mut world = World::new();
        let body = rounded_block(&mut world);
        let (a, b) = (Vec3::new(3.0, 0.0, 10.0), Vec3::new(17.0, 0.0, 10.0));
        let top = world
            .body(body)
            .edges()
            .find(|e| {
                let ends: Vec<Vec3> = e.vertices().map(|v| v.point()).collect();
                ends.len() == 2
                    && ends.iter().any(|p| p.dist(a) < LINEAR_RESOLUTION)
                    && ends.iter().any(|p| p.dist(b) < LINEAR_RESOLUTION)
            })
            .expect("the straight top edge")
            .id();
        let spec = BlendChainSpec {
            edges: vec![top],
            section: Arc::new(BlendSection::circular(Law::Constant(1.0))),
            skip_unblendable: false,
            courses: SectionCourses::default(),
        };
        let found =
            chains(&world, body, &[spec], (|_| false, crate::blend::NARROW_KINK)).expect("the top edge can be rounded");
        let blend = blend_of_edge(&world, top, &found[0], &Continuations::new()).expect("the blend of the top edge");
        let widths = end_widths(&world, top, &blend).expect("the widths at its ends");
        let k = usize::from(
            world
                .edge(top)
                .end()
                .is_some_and(|v| v.point().dist(b) < LINEAR_RESOLUTION),
        );
        let reach = cap_reach(&world, top, k, &blend, widths[k]).expect("the end has cross sections");
        let v = world.vertex(
            world
                .edge(top)
                .vertices()
                .find(|v| v.point().dist(b) < LINEAR_RESOLUTION)
                .expect("b")
                .id(),
        );
        let arc: Vec<EdgeId> = v
            .edges()
            .filter(|e| matches!(e.curve(), pm_geometry::Curve::Circle(_)))
            .map(|e| e.id())
            .collect();
        assert_eq!(reach.tangent, arc, "the arc on the top face along the extension");
    }

    #[test]
    fn whether_an_edge_crosses_the_chain_square_is_asked_on_the_continuation_beyond_the_data_of_the_blended_edge() {
        // An edge of the cut of the twisted square ring by a block across it: the data of the intersection of a plane
        // and a sweep, which end at the end of the edge. A piece of its round reaches beyond them, where the contact
        // curve may cross an edge: the tangent of the blended edge there is that of its continuation, as the blend
        // reads it, not a point of the curve of the edge, which ends with its data. The general case, the same place
        // read by the blend.
        let mut world = World::new();
        let (min, max) = (Vec3::new(2.8, -3.0, -5.0), Vec3::new(3.2, 3.0, -1.0));
        let (body, cut) = crate::sweep_tests::square_ring_cut_by(&mut world, min, max);
        let edge = cut[0];
        let e = world.edge(edge);
        let Curve::Nurbs(data) = e.curve() else {
            panic!("the data of an intersection, got {}", e.curve());
        };
        let domain = CurveEval::domain(data.as_ref(), f64::NEG_INFINITY, f64::INFINITY);
        let (_, data_end) = domain.range.expect("the range of the data").ends();
        assert_eq!(domain.end, Some(pm_geometry::DomainLimit::EndOfData));
        let spec = BlendChainSpec {
            edges: vec![edge],
            section: Arc::new(BlendSection::circular(Law::Constant(SQUARE_RING_ROUND))),
            skip_unblendable: false,
            courses: SectionCourses::default(),
        };
        let found =
            chains(&world, body, &[spec], (|_| false, crate::blend::NARROW_KINK)).expect("the edge can be rounded");
        let along = Continuations::new();
        let blend = blend_of_edge(&world, edge, &found[0], &along).expect("the blend of the edge");
        let length = e.t1() - e.t0();
        let beyond = data_end + length / 4.0;
        let piece = TracedPiece {
            edge,
            chain: 0,
            blended: blend.blended.extended(e.t0() - length, e.t1() + length),
            range: (e.t0(), beyond),
            rolls_on: [None; 2],
            passed: [Vec::new(), Vec::new()],
            walls: Vec::new(),
            square: [false; 2],
            supports: blend.faces,
            width: SQUARE_RING_ROUND,
            reach: BLEND_EXTENSION_LIMIT * SQUARE_RING_ROUND,
            radius: SQUARE_RING_ROUND,
            convex: true,
            contacts: [None, None],
            apex: None,
            ridge: None,
            caps: [None, None],
            zones: None,
            unreached: None,
        };
        let crossed = world
            .edge(edge)
            .start()
            .and_then(|v| v.edges().find(|x| x.id() != edge))
            .expect("an edge at the start");
        let at = (crossed.t0() + crossed.t1()) / 2.0;
        let tangent = piece
            .blended
            .edge_derivative(e.curve(), beyond)
            .normalized()
            .expect("regular");
        let across = crossed.curve().derivative(at).normalized().expect("regular");
        let (side, rim) = (0..2)
            .find_map(|side| Some((side, crossed.lane_in(piece.supports[side])?)))
            .expect("three edges at the vertex, each on a support");
        assert_eq!(
            place_of_rim(&world, &piece, side, rim, (at, beyond)) == RimPlace::Square,
            across.is_perpendicular_within(tangent, piece.width, LINEAR_RESOLUTION)
        );
    }

    /// The radius of the round of an edge of the cut of the twisted square ring, well below the sides of its square.
    const SQUARE_RING_ROUND: f64 = 0.1;

    #[test]
    fn an_edge_of_no_support_is_square_to_the_chain_where_it_lies_in_the_plane_of_the_cross_section() {
        // The round of the top edge of the cube along x. Five edges lie on neither of its supports: the two of the
        // bottom along y and the two vertical ones at the back are square to the chain at every place, the far one of
        // the bottom along x nowhere.
        let (world, body, id) = cube_with_top_edge();
        let piece = traced(&world, body, id).pieces.remove(0);
        let middle = (piece.range.0 + piece.range.1) / 2.0;
        let mut square = Vec::new();
        for edge in world.body(body).edges() {
            if piece.supports.iter().any(|&f| edge.lane_in(f).is_some()) {
                continue;
            }
            let along = edge
                .curve()
                .derivative(edge.t0())
                .normalized()
                .expect("a line has a direction");
            for at in [edge.t0(), (edge.t0() + edge.t1()) / 2.0, edge.t1()] {
                let held = is_square_to_chain(&world, &piece, edge, (at, middle));
                assert_eq!(
                    held,
                    along.is_perpendicular_within(Vec3::X, 1.0, LINEAR_RESOLUTION),
                    "{along:?} at {at}"
                );
                square.push(held);
            }
        }
        assert_eq!(
            square.iter().filter(|&&held| held).count(),
            12,
            "four edges at three places"
        );
        assert_eq!(
            square.iter().filter(|&&held| !held).count(),
            3,
            "one edge at three places"
        );
    }

    #[test]
    fn the_foot_of_a_boss_lies_in_the_strip_before_the_axis_of_the_boss_and_behind_it_past_the_axis() {
        // A boss on the top of a block, an edge of which is rounded. The contact line runs on the top at the distance
        // RADIUS from the edge and crosses the foot of the boss at two places. Where the axis of the boss lies beyond
        // that line, the strip meets the near side of the foot before the contact line. Past the axis the line comes to
        // the far side, behind which the top goes on. Through the axis it crosses the foot square, and nearer to it
        // than the resolution as well.
        const FOOT: f64 = 1.2;
        for (beyond, place) in [
            (0.5, RimPlace::InStrip),
            (2.0 * LINEAR_RESOLUTION, RimPlace::InStrip),
            (0.5 * LINEAR_RESOLUTION, RimPlace::Square),
            (0.0, RimPlace::Square),
            (-0.5 * LINEAR_RESOLUTION, RimPlace::Square),
            (-2.0 * LINEAR_RESOLUTION, RimPlace::BehindStrip),
            (-0.5, RimPlace::BehindStrip),
        ] {
            let (mut world, body, id) = cube_with_top_edge();
            let piece = traced(&world, body, id).pieces.remove(0);
            let boss = column(&mut world, 2, 5.0, RADIUS + beyond, FOOT, 10.0, 5.0);
            world.boolean(body, &[boss], BoolOp::Unite).expect("a boss on the cube");
            let on_top = |f: FaceId| {
                world
                    .face(f)
                    .lanes()
                    .any(|l| matches!(l.edge().curve(), Curve::Circle(_)))
            };
            let side = (0..2)
                .find(|&side| on_top(piece.supports[side]))
                .expect("the boss stands on a support");
            let half = pm_numerics::sqrt(FOOT * FOOT - beyond * beyond);
            for x in [5.0 - half, 5.0 + half] {
                let crossing = Vec3::new(x, RADIUS, 10.0);
                let rim = world
                    .face(piece.supports[side])
                    .lanes()
                    .find(|l| matches!(l.edge().curve(), Curve::Circle(_)))
                    .expect("the foot on the top");
                let foot = rim.edge();
                let (at, _) = foot.curve().project(crossing, foot.t0(), foot.t1());
                let edge = world.edge(id);
                let (t, _) = edge.curve().project(crossing, edge.t0(), edge.t1());
                assert_eq!(
                    place_of_rim(&world, &piece, side, rim, (at, t)),
                    place,
                    "{beyond} at {x}"
                );
            }
        }
    }

    #[test]
    fn a_smooth_edge_crossed_at_or_beyond_the_end_into_a_face_at_its_vertex_is_where_a_cap_may_end_the_blend() {
        // The piece of the cap edge of `rounded_mouth` on the flank and the round of the mouth: the contact curve on
        // the round crosses the smooth edge to the front, a face at the vertex where the chain ends. At the end of
        // the chain or beyond it the front may cap the blend there (whether it does, its bend decides); before the
        // end, on the edge, the support changes there, the general case. A face away from the vertex (the back of the
        // pocket) and a support are never caps.
        let mut world = World::new();
        let (body, cap) = rounded_mouth(&mut world);
        let (chain, front) = cap_edge_chain(&world, body, cap);
        let blend = blend_of_edge(&world, cap, &chain, &Continuations::new()).expect("the blend of the cap edge");
        let e = world.edge(cap);
        let piece = TracedPiece {
            edge: cap,
            chain: 0,
            blended: blend.blended.clone(),
            range: (e.t0() - 1.0, e.t1() + 1.0),
            rolls_on: [None; 2],
            passed: [Vec::new(), Vec::new()],
            walls: Vec::new(),
            square: [false; 2],
            supports: blend.faces,
            width: CAP_EDGE_ROUND,
            reach: BLEND_EXTENSION_LIMIT * CAP_EDGE_ROUND,
            radius: CAP_EDGE_ROUND,
            convex: false,
            contacts: [None, None],
            apex: None,
            ridge: None,
            caps: [None, None],
            zones: None,
            unreached: None,
        };
        let at_v: Vec<FaceId> = world
            .vertex(front)
            .faces()
            .map(|f| f.id())
            .filter(|f| !blend.faces.contains(f))
            .collect();
        let face_of_front = at_v[0];
        assert!(
            at_v.iter().all(|&f| f == face_of_front),
            "one face at the vertex besides the supports"
        );
        let back = world
            .body(body)
            .faces()
            .find(|f| !f.lanes().any(|l| l.edge().vertices().any(|v| v.id() == front)))
            .expect("a face away from the vertex")
            .id();
        // The end of the edge at the front, and a step of a tenth of the edge beyond it and before it.
        let (end, step) = if e.start().is_some_and(|v| v.id() == front) {
            (e.t0(), -(e.t1() - e.t0()) / 10.0)
        } else {
            (e.t1(), (e.t1() - e.t0()) / 10.0)
        };
        let point = |t: f64| crossing_on_one_lane(t, t, Transition::Leaving);
        let at_front = Some((front, usize::from(step > 0.0)));
        assert_eq!(end_beyond(&world, &piece, &point(end + step), face_of_front), at_front);
        assert_eq!(end_beyond(&world, &piece, &point(end), face_of_front), at_front);
        assert_eq!(end_beyond(&world, &piece, &point(end - step), face_of_front), None);
        assert_eq!(end_beyond(&world, &piece, &point(end + step), back), None);
        assert_eq!(end_beyond(&world, &piece, &point(end + step), blend.faces[1]), None);
        // A place along the boundary that begins before the end and reaches beyond it: no cap, the part on the edge
        // decides.
        let (lo, hi) = if step < 0.0 {
            (end + step, end - step)
        } else {
            (end - step, end + step)
        };
        let along = crossing_on_one_lane(lo, hi, Transition::Leaving);
        assert_eq!(end_beyond(&world, &piece, &along, face_of_front), None);
    }

    #[test]
    fn a_face_beyond_a_smooth_join_meets_the_extension_where_it_bends_towards_the_ball() {
        // The round of the mouth of `rounded_mouth`, a convex quarter cylinder of r = 2, joins the front x = 0 along
        // the smooth line at z = 17. Across that line the front bends by 1/2 towards a ball in the air (of a concave
        // blend standing on the round) and away from a ball in the material: it meets the extension of a concave blend
        // and not that of a convex one, and the round beyond the front the other way round. Along the line both are
        // straight, and over an extension shorter than the zone of the touch, √(2 · tol · 2), they part by less than
        // the tolerance: either runs along an extension there and touches it without a cut, which caps nothing, as
        // the two lie on different surfaces.
        let mut world = World::new();
        let (body, _) = rounded_mouth(&mut world);
        let on_line = |p: Vec3| p.x.abs() < 1e-9 && (p.z - 17.0).abs() < 1e-9;
        let line = world
            .body(body)
            .edges()
            .find(|e| e.is_smooth() && e.vertices().all(|v| on_line(v.point())))
            .expect("the smooth line between the round of the mouth and the front");
        let t = (line.t0() + line.t1()) / 2.0;
        let lane_on = |round: bool| {
            line.lanes()
                .find(|l| matches!(l.face().surface(), Surface::Cylinder(_)) == round)
                .expect("a lane in the round and one in the front")
        };
        let (round, front) = (lane_on(true), lane_on(false));
        let on_round = (round.face().id(), round.pcurve().eval(t));
        let on_front = (front.face().id(), front.pcurve().eval(t));
        let across = round.inward(t);
        let tol = line.tolerance();
        let meets = |convex: bool, at: [(FaceId, Vec2); 2], direction: Vec3, reach: f64| {
            meets_the_extension(&world, convex, at, direction, reach, tol).expect("no pole")
        };
        assert!(meets(false, [on_round, on_front], across, MOUTH_ROUND));
        assert!(!meets(true, [on_round, on_front], across, MOUTH_ROUND));
        assert!(!meets(false, [on_front, on_round], across, MOUTH_ROUND));
        assert!(meets(true, [on_front, on_round], across, MOUTH_ROUND));
        let along = line.curve().derivative(t);
        let zone = pm_numerics::second_order_reach(1.0 / MOUTH_ROUND, tol);
        for convex in [false, true] {
            assert!(
                !meets(convex, [on_round, on_front], along, MOUTH_ROUND),
                "both straight along the line: the extension runs along the front, which it touches and does not cut"
            );
            for at in [[on_round, on_front], [on_front, on_round]] {
                assert!(
                    !meets(convex, at, across, zone / 2.0),
                    "within the zone of the touch on another surface: a touch along the extension, no cut"
                );
            }
            // A face of the surface of the support, here the support itself: the touch is the contact curve, which
            // phase C knows; it caps within the zone, whatever the extension.
            for at in [[on_round, on_round], [on_front, on_front]] {
                assert!(meets(convex, at, across, MOUTH_ROUND), "on the surface of the support");
            }
        }
    }

    /// An edge of the cut of the twisted square ring by a block across it at three quarters of its path: the data of
    /// the intersection of a plane and a sweep, which end with their branch over the faces; with the range of its data.
    fn ring_cut_data_edge(world: &mut World) -> (BodyId, EdgeId, (f64, f64)) {
        let (min, max) = (Vec3::new(2.8, -3.0, -5.0), Vec3::new(3.2, 3.0, -1.0));
        let (body, cut) = crate::sweep_tests::square_ring_cut_by(world, min, max);
        let edge = cut[0];
        let Curve::Nurbs(data) = world.edge(edge).curve() else {
            panic!("the data of an intersection, got {}", world.edge(edge).curve());
        };
        let domain = CurveEval::domain(data.as_ref(), f64::NEG_INFINITY, f64::INFINITY);
        assert_eq!(
            (domain.start, domain.end),
            (Some(DomainLimit::EndOfData), Some(DomainLimit::EndOfData))
        );
        (body, edge, domain.range.expect("the range of the data").ends())
    }

    /// The places at which a curve extended across the end of its data is measured against the faces of its edge.
    const EXTENDED_SAMPLES: usize = 16;

    /// Asserts that `extended` lies on the surfaces of the faces of `edge` with its curves in their parameter planes
    /// over [t0, t1], within the tolerance of the edge and the accuracy of the tracing.
    fn on_the_faces_of(world: &World, edge: EdgeId, extended: &pm_geometry::CurveContinuation, (t0, t1): (f64, f64)) {
        let e = world.edge(edge);
        let tol = e.tolerance() + TOL;
        for k in 0..=EXTENDED_SAMPLES {
            let t = pm_numerics::part_bound(t0, t1, EXTENDED_SAMPLES, k);
            let p = extended.curve.eval(t);
            for (lane, pcurve) in e.lanes().zip(&extended.pcurves) {
                let uv = pcurve.eval(t);
                let off = lane.face().surface().eval(uv.x, uv.y).dist(p);
                assert!(off <= tol, "{off:e} off {} at {t}", lane.face().surface());
            }
        }
    }

    #[test]
    fn a_planar_lane_fitted_separately_does_not_limit_an_intersection_at_either_end() {
        let mut world = World::new();
        let (_, edge, (lo, hi)) = ring_cut_data_edge(&mut world);
        let e = world.edge(edge);
        let plane = e
            .lanes()
            .find(|lane| matches!(lane.face().surface(), Surface::Plane(_)))
            .expect("one wall of the cut is planar");
        let (fitted, _) = e
            .curve()
            .pcurve_on(plane.face().surface(), lo, hi, false)
            .expect("the intersection lies in the cutting plane");
        assert_ne!(plane.pcurve(), &fitted);
        let lane = plane.id();
        world.lane_mut(lane).set_pcurve(fitted.clone());
        let e = world.edge(edge);
        let continuation = e.continuation().expect("the intersection has two supports");
        let step = (hi - lo) / 4.0;
        let before = e
            .extended_beyond(continuation.as_ref(), 0, lo - step, None)
            .expect("the intersection reaches past the first end");
        let both = e
            .extended_beyond(continuation.as_ref(), 1, hi + step, Some(&before.joined))
            .expect("the same intersection reaches past the other end");
        on_the_faces_of(&world, edge, &both.joined, (lo - step, hi + step));
        assert_eq!(world.lane(lane).pcurve(), &fitted);
    }

    #[test]
    fn an_edge_of_data_is_extended_across_the_ends_of_its_data_by_its_continuation() {
        // At each end the extended curves are the curves of the edge over the data and the continuation beyond, on
        // the surfaces of both faces up to the reach. Within the data the curve is its own extension, and asking to
        // extend it there is a violated precondition.
        let mut world = World::new();
        let (_, edge, (lo, hi)) = ring_cut_data_edge(&mut world);
        let e = world.edge(edge);
        let continuation = e.continuation().expect("data of two faces have a continuation");
        let step = (hi - lo) / 4.0;
        for (end, reach) in [(0, lo - step), (1, hi + step)] {
            let extended = e
                .extended_beyond(continuation.as_ref(), end, reach, None)
                .expect("the branch goes on");
            assert_eq!((extended.end, extended.reach), (end, reach));
            for k in 0..=EXTENDED_SAMPLES {
                let t = pm_numerics::part_bound(lo, hi, EXTENDED_SAMPLES, k);
                let d = extended.joined.curve.eval(t).dist(e.curve().eval(t));
                assert!(
                    d < LINEAR_RESOLUTION,
                    "the joined curve leaves the data by {d:e} at {t}"
                );
            }
            let range = if end == 0 { (reach, hi) } else { (lo, reach) };
            on_the_faces_of(&world, edge, &extended.joined, range);
        }
        let within = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
            e.extended_beyond(continuation.as_ref(), 1, (lo + hi) / 2.0, None)
        }));
        assert!(within.is_err(), "within the data the curve is its own extension");
    }

    #[test]
    fn beyond_its_vertex_an_edge_goes_on_as_far_as_its_curve_or_its_continuation_reaches() {
        // A line of a box goes on as it is: the curve itself over the whole length, without curves of its lanes. The
        // data of the cut of the ring end at the vertex: extended across them by the continuation of the round, whose
        // curves of the lanes come with it, as far as asked. The general case against the special one: both reach.
        let mut world = World::new();
        let body = block(&mut world, 1, Vec3::ZERO, Vec3::new(4.0, 4.0, 4.0));
        let line = world.body(body).edges().next().expect("an edge").id();
        let e = world.edge(line);
        let along = Continuations::new();
        let length = 2.0;
        let own = beyond_vertex(e, e.t1(), length, false, &along).expect("a line goes on");
        assert_eq!(&own.curve, e.curve());
        assert!(own.across.is_none() && own.short.is_none());
        let reached = e.curve().eval(own.range.1).dist(e.curve().eval(e.t1()));
        assert!((reached - length).abs() < LINEAR_RESOLUTION, "{reached}");
        let (_, edge, (lo, hi)) = ring_cut_data_edge(&mut world);
        let e = world.edge(edge);
        let length = e.curve().eval(e.t1()).dist(e.curve().eval(e.t0())) / 4.0;
        for at_start in [true, false] {
            let s_v = if at_start { e.t0() } else { e.t1() };
            let extended = beyond_vertex(e, s_v, length, at_start, &along).expect("the branch goes on");
            assert!(extended.short.is_none(), "{:?}", extended.short);
            let across = extended.across.as_ref().expect("across the end of the data");
            assert_eq!(extended.curve, across.extended.joined.curve);
            let (t0, t1) = extended.range;
            let outer = if at_start { t0 } else { t1 };
            assert!(
                if at_start { outer < lo } else { outer > hi },
                "beyond the data: {outer}"
            );
            on_the_faces_of(&world, edge, &across.extended.joined, extended.range);
        }
        // The same question again reads the same continuation: the same curve within the accuracy of a measurement.
        let again = beyond_vertex(e, e.t1(), length, false, &along).expect("the branch goes on");
        let first = beyond_vertex(e, e.t1(), length, false, &along).expect("the branch goes on");
        assert!(pm_geometry::test_support::same_curve(&again.curve, &first.curve));
    }

    #[test]
    fn beyond_its_vertex_an_edge_without_a_continuation_reaches_as_far_as_its_data_and_says_why() {
        // The data of an intersection on the rim of a sheet: no two faces, no continuation. The curve reaches up to the
        // end of its data, short of the length asked for, for the reason of that end.
        let mut world = World::new();
        let rim = sheet_with_a_side_of_data(&mut world);
        let e = world.edge(rim);
        let beyond = beyond_vertex(e, e.t1(), 1.0, false, &Continuations::new()).expect("the vertex itself");
        assert_eq!(beyond.short, Some(DomainLimit::EndOfData));
        assert!(beyond.across.is_none());
        assert!(
            pm_numerics::same_parameter(beyond.range.1, e.t1()),
            "{:?}",
            beyond.range
        );
    }

    /// A straight quintic from `a` to `b` over [0, |b − a|], bounded at both ends where its data end: the curve of an
    /// edge that is the data of a branch of an intersection.
    fn data_line(a: Vec3, b: Vec3) -> Curve {
        let points: [Vec3; 6] = std::array::from_fn(|k| a + (b - a) * (k as f64 / 5.0));
        let curve = pm_geometry::NurbsCurve::from_c2_quintics(&[0.0, a.dist(b)], &[points], None)
            .expect("regular")
            .bounded([DomainLimit::EndOfData; 2]);
        Curve::Nurbs(Arc::new(curve))
    }

    /// The square sheet [0, 4]² in the ground plane whose side from the origin along x is the data of an intersection
    /// ([`data_line`]), the other sides lines; with that side, an edge of the rim of the sheet with one lane.
    fn sheet_with_a_side_of_data(world: &mut World) -> EdgeId {
        use pm_geometry::{Frame, Line, Plane};
        use pm_topology::{BodyKind, Direction, Facing, LaneSpec, LoopSpec};
        let body = world.add_body(
            BodyKind::Sheet,
            pm_naming::Name::numbered(None, pm_naming::Token::Extrude, 8),
        );
        let shell = world.add_shell(body);
        let plane = Plane::new(Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel"));
        let corners = [(0.0, 0.0), (4.0, 0.0), (4.0, 4.0), (0.0, 4.0)].map(|(x, y)| Vec3::new(x, y, 0.0));
        let vertices = corners.map(|p| world.add_vertex(p, None, None));
        let edges: Vec<EdgeId> = (0..4)
            .map(|i| {
                let (a, b) = (corners[i], corners[(i + 1) % 4]);
                let curve = if i == 0 {
                    data_line(a, b)
                } else {
                    Curve::Line(Line::new(a, (b - a).normalized().expect("not zero")))
                };
                world.add_edge(
                    curve,
                    0.0,
                    a.dist(b),
                    Some(vertices[i]),
                    Some(vertices[(i + 1) % 4]),
                    None,
                    None,
                )
            })
            .collect();
        let lanes = edges
            .iter()
            .map(|&edge| LaneSpec {
                edge,
                direction: Direction::Along,
                pcurve: {
                    let e = world.edge(edge);
                    e.curve().on_plane(&plane, e.t0(), e.t1()).0
                },
            })
            .collect();
        world.add_face(
            shell,
            Surface::Plane(plane),
            Facing::Outward,
            pm_naming::Name::numbered(None, pm_naming::Token::Extrude, 80),
            None,
            vec![LoopSpec { lanes }],
        );
        edges[0]
    }

    #[test]
    fn an_edge_extended_across_its_data_at_both_ends_keeps_both_extensions() {
        // The edge of the cut of the ring split into three: the middle piece takes the outer pieces back as the
        // continuations of the edge at both ends, each with the extension of the edge across the end of its data
        // there. The second merge keeps the extension of the first: the curve of the merged edge reaches beyond the
        // data at both ends, on the surfaces of both faces with the curves of its lanes.
        let mut world = World::new();
        let (_, edge, (lo, hi)) = ring_cut_data_edge(&mut world);
        let (t0, t1, extended, continuation) = {
            let e = world.edge(edge);
            let continuation = e.continuation().expect("data of two faces have a continuation");
            let step = (hi - lo) / 4.0;
            let extended = [(0, lo - step), (1, hi + step)].map(|(end, reach)| {
                e.extended_beyond(continuation.as_ref(), end, reach, None)
                    .expect("the branch goes on")
            });
            (e.t0(), e.t1(), extended, continuation)
        };
        let split = |world: &mut World, e: EdgeId, t: f64| {
            let v = world.add_vertex(world.edge(e).curve().eval(t), None, None);
            world.split_edge(e, t, v).expect("a piece beyond t")
        };
        let (s1, s2) = (t0 + (t1 - t0) / 3.0, t0 + 2.0 * (t1 - t0) / 3.0);
        let last = split(&mut world, edge, s2);
        let middle = split(&mut world, edge, s1);
        let [at_start, at_end] = extended.map(|extended| AcrossTheData {
            extended,
            continuation: continuation.clone(),
        });
        merge_extension(&mut world, middle, &[], last, (s2, t1), Some(&at_end)).expect("merged");
        merge_extension(&mut world, middle, &[], edge, (t0, s1), Some(&at_start)).expect("merged");
        let e = world.edge(middle);
        assert_eq!((e.t0(), e.t1()), (t0, t1));
        let domain_of = |c: &Curve| c.domain(f64::NEG_INFINITY, f64::INFINITY).range.expect("a domain");
        let domain = domain_of(e.curve());
        let (start, end) = (
            domain_of(&at_start.extended.joined.curve).lo(),
            domain_of(&at_end.extended.joined.curve).hi(),
        );
        assert!(
            pm_numerics::same_parameter(domain.lo(), start) && pm_numerics::same_parameter(domain.hi(), end),
            "{domain:?} against [{start}, {end}]"
        );
        let pcurves: Vec<PCurve> = e.lanes().map(|l| l.pcurve().clone()).collect();
        let joined = pm_geometry::CurveContinuation {
            curve: e.curve().clone(),
            pcurves: [pcurves[0].clone(), pcurves[1].clone()],
        };
        on_the_faces_of(&world, middle, &joined, (domain.lo(), domain.hi()));
    }

    /// A continuation whose pieces have their curve in the first parameter plane moved off by `off`: a piece that does
    /// not continue the curves of its edge as the same curve.
    #[derive(Debug)]
    struct MovedOff {
        inner: Arc<dyn pm_geometry::Continuation>,
        off: Vec2,
    }

    impl pm_geometry::Continuation for MovedOff {
        fn beyond(
            &self,
            from: Option<&pm_geometry::CurveContinuation>,
            end: usize,
            target: f64,
        ) -> Result<pm_geometry::CurveContinuation, DomainLimit> {
            let mut piece = self.inner.beyond(from, end, target)?;
            piece.pcurves[0] = piece.pcurves[0].shifted(self.off);
            Ok(piece)
        }

        fn extended(
            &self,
            own: &pm_geometry::CurveContinuation,
            end: usize,
            target: f64,
        ) -> Result<pm_geometry::CurveContinuation, DomainLimit> {
            own.followed_by(&self.beyond(None, end, target)?, end)
        }
    }

    #[test]
    fn an_edge_is_not_extended_along_a_piece_that_does_not_continue_its_curves() {
        // The data of the cut of the ring with its continuation: extended. With every piece moved off by half a
        // millimetre in the parameter plane of the first face, which is no period of its surface: the piece is not the
        // same curve, and the extension fails with that reason instead of aborting in the join.
        let mut world = World::new();
        let (_, edge, (lo, hi)) = ring_cut_data_edge(&mut world);
        let e = world.edge(edge);
        let reach = hi + (hi - lo) / 4.0;
        let continuation = e.continuation().expect("data of two faces have a continuation");
        assert!(e.extended_beyond(continuation.as_ref(), 1, reach, None).is_ok());
        let off = MovedOff {
            inner: e.continuation().expect("data of two faces have a continuation"),
            off: Vec2::new(0.5, 0.5),
        };
        assert_eq!(
            e.extended_beyond(&off, 1, reach, None).err(),
            Some(DomainLimit::Singular)
        );
    }
}

#[cfg(test)]
#[path = "trace_seed_tests.rs"]
mod seed_tests;
