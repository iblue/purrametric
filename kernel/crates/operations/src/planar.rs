//! Planar faces from curves that close in one plane ([`crate::OperationsWorld::planar_faces`]).
//!
//! **The rule.** What is given is the boundary, not the area. The curves are joined at their common ends into chains,
//! wherever they come from; every closed chain is a loop. All loops lie in one plane. A loop that lies in no other
//! one is the outer contour of a face; the loops directly inside it are its holes; a loop inside a hole is an outer
//! contour again. Every face is a sheet of its own.
//!
//! | Step | What |
//! |---|---|
//! | 1 The plane | the first known plane that holds every curve, or the plane through the curves ([`Plane::of_curves`]) |
//! | 2 Chains | the curves joined at their ends, each end with exactly one other ([`chained`]) |
//! | 3 Crossings | no two pieces meet except where they follow each other in a loop ([`crossing`]) |
//! | 4 Direction | every loop turned counterclockwise about the normal, by the sign of its area |
//! | 5 Nesting | per loop the loops that contain it ([`contains`]): an even number makes an outer contour |
//! | 6 The side | the normal of a known plane; otherwise so that a loop runs against a lane it is to continue |
//! | 7 The faces | per outer contour a sheet of one face with its holes ([`built`]) |
//!
//! Loops that are known as such (the loops of the regions of a sketch) enter at step 3 with their corners; curves that
//! are still loose (curves of sketches, edges of bodies) are chained first, unless who gives them knows their loop
//! ([`planar_face_of_loop`]).
//!
//! The steps are also the order of the errors: a curve off the plane fails at step 1, before chains and areas are
//! looked at. The world is changed only at step 7, after everything is decided.

use std::cmp::Ordering;
use std::collections::BTreeMap;

use pm_geometric_algorithms::prelude::*;
use pm_geometric_algorithms::{CurveIntersection, CurveOverlap, CurvePoint, DistanceCheck, PlanarLoop, PlanarPiece};
use pm_geometry::{Curve, CurveEval, CurvePart, CurvesPlane, Frame, Line, PCurve, Plane, Surface};
use pm_naming::Name;
use pm_numerics::{
    Box3, Comparison, LINEAR_RESOLUTION, MIN_FEATURE_FACTOR, Vec3, classify, compare_exact, compare_with_tolerance,
    larger_tolerance, same_parameter,
};
use pm_topology::{BodyId, BodyKind, Direction, EdgeId, Facing, LaneSpec, LoopSpec, VertexId, World};

use crate::chains::{Corner, Corners, OpenEnd, PieceEnd};
use crate::extend::ordered;
use crate::profile::ProfileLoop;

/// Straight Edges shared by polygonal Faces of a single Shell. Each unordered pair of Vertices has
/// one Edge, oriented as first given. Its two Lanes, if both requested, have opposite directions.
#[derive(Default)]
pub(crate) struct PolygonEdges {
    edges: BTreeMap<(VertexId, VertexId), EdgeId>,
}

impl PolygonEdges {
    /// The Edge joining these Vertices if a Lane has been requested for it, in either direction.
    pub(crate) fn edge(&self, a: VertexId, b: VertexId) -> Option<EdgeId> {
        self.edges.get(&(a.min(b), a.max(b))).copied()
    }

    /// One Lane of the segment from `a` to `b`, along it or against it. Reject a zero segment, a segment
    /// outside the plane at either Vertex, and a second use in the same direction.
    ///
    /// # Cost
    /// O(log n) for n Edges, one allocation in the World for each new segment.
    pub(crate) fn lane(
        &mut self,
        world: &mut World,
        plane: &Plane,
        a: VertexId,
        b: VertexId,
        direction: Direction,
    ) -> Option<LaneSpec> {
        let from = world.vertex(a);
        let to = world.vertex(b);
        if !plane.holds(from.point(), from.tolerance()) || !plane.holds(to.point(), to.tolerance()) {
            return None;
        }
        let key = (a.min(b), a.max(b));
        let (edge, direction) = match self.edges.get(&key) {
            Some(&edge) => {
                let segment = world.edge(edge);
                let direction = if segment.start()?.id() == a {
                    direction
                } else {
                    direction.reversed()
                };
                if segment.lanes().count() != 1 || segment.lanes().next()?.direction() == direction {
                    return None;
                }
                (edge, direction)
            }
            None => {
                let (line, length) = Line::from_to(from.point(), to.point())?;
                let edge = world.add_edge(Curve::Line(line), 0.0, length, Some(a), Some(b), None, None);
                self.edges.insert(key, edge);
                (edge, direction)
            }
        };
        let Curve::Line(line) = world.edge(edge).curve() else {
            return None;
        };
        Some(LaneSpec {
            edge,
            direction,
            pcurve: plane.line_on_plane(line),
        })
    }
}

/// A curve of the boundary of planar faces that is still to be joined with others: a range of a curve in space.
///
/// Invariant: t0 < t1, both finite; `tol` ≥ 0. Established by the caller.
#[derive(Clone, Debug, PartialEq)]
pub struct BoundaryCurve {
    /// The curve.
    pub curve: Curve,
    /// Start of the range of the curve.
    pub t0: f64,
    /// End of the range of the curve.
    pub t1: f64,
    /// How far the curve may lie from where its source lies, in mm: the tolerance of the edge it is taken from, the
    /// linear resolution for an exact curve. Its ends join others within the sum of both tolerances, and it may leave
    /// the plane by it.
    pub tol: f64,
    /// The name of what the curve is taken from, e.g. the entity of a sketch or the edge of a body: what an error
    /// names and what the names of the new edge and face are made of.
    pub source: Name,
}

impl BoundaryCurve {
    /// The plane the curves lie in, by the rule of planar faces ([`Plane::of_curves`]): the first of `planes` that holds
    /// every curve within its tolerance, which keeps the normal it has, else the plane through the curves (e.g. the
    /// plane of a curve in space the projection of a curve takes as the plane of its source).
    ///
    /// # Errors
    /// [`PlanarError::NotPlanar`]: without a source where no plane of `planes` holds the curves and they span none
    /// (straight pieces on one line); with the source of the first curve that does not lie in the plane through them,
    /// or that lies at its tolerance from it.
    ///
    /// # Preconditions
    /// At least one curve.
    ///
    /// # Cost
    /// That of [`Plane::of_curves`].
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{Curve, Line};
    /// use pm_naming::{Name, Token};
    /// use pm_numerics::{LINEAR_RESOLUTION, Vec3};
    /// use pm_operations::{BoundaryCurve, PlanarError};
    ///
    /// let line = |origin: Vec3, direction: Vec3, n| BoundaryCurve {
    ///     curve: Curve::Line(Line::new(origin, direction)),
    ///     t0: 0.0,
    ///     t1: 1.0,
    ///     tol: LINEAR_RESOLUTION,
    ///     source: Name::numbered(None, Token::Line, n),
    /// };
    /// // Two lines at a corner span the plane z = 0; one line spans none.
    /// let corner = [line(Vec3::ZERO, Vec3::X, 1), line(Vec3::X, Vec3::Y, 2)];
    /// let plane = BoundaryCurve::plane_of(&corner, &[]).expect("a plane");
    /// assert!(plane.frame().z().cross(Vec3::Z).length() < 1e-12);
    /// assert_eq!(BoundaryCurve::plane_of(&corner[..1], &[]), Err(PlanarError::NotPlanar(None)));
    /// ```
    pub fn plane_of(curves: &[BoundaryCurve], planes: &[Plane]) -> Result<Plane, PlanarError> {
        assert!(!curves.is_empty(), "the plane of curves is that of at least one");
        let pieces: Vec<Piece> = curves.iter().map(Piece::of).collect();
        let side = PlanarSide {
            planes: planes.to_vec(),
            against: None,
        };
        plane_of(&pieces, &side).map(|(plane, _)| plane)
    }
}

/// What tells the plane of planar faces exactly, and which of its two sides they face.
///
/// The faces lie in the plane through their curves. Whoever knows that plane with a side tells the side: a known
/// plane that holds every curve, otherwise a lane a face is to continue, otherwise the curves alone.
///
/// | Given | The plane | The faces face |
/// |---|---|---|
/// | a plane of `planes` holds every curve | the first such plane, exactly | along its normal |
/// | none does, `against` is given | the plane through the curves | so that a loop runs against that curve |
/// | none does, no `against` | the plane through the curves | along the normal of that plane |
#[derive(Clone, Debug, Default, PartialEq)]
pub struct PlanarSide {
    /// Planes known with their normals, e.g. those of the sketches curves are taken from, in the order they count.
    pub planes: Vec<Plane>,
    /// The loose curve the loop of a new face runs against, where no plane of `planes` holds every curve.
    pub against: Option<AgainstCurve>,
}

/// A loose curve and the direction along it that the loop of the new face through it runs against: with the
/// direction of a lane on that curve, the new face continues the face of that lane across the curve, both facing the
/// same way.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct AgainstCurve {
    /// The index of the curve among the loose curves.
    pub curve: usize,
    /// The direction along the curve the loop of the new face runs against.
    pub direction: Direction,
}

/// Why curves bound no planar faces.
#[derive(Clone, Debug, PartialEq)]
pub enum PlanarError {
    /// An end of a curve joins no other curve: its chain stays open.
    NotClosed(Box<OpenEnd>),
    /// More than two curves end at one point: the curves of these sources, sorted.
    NotAChain(Vec<Name>),
    /// The curves of these two sources cross, touch or lie on each other elsewhere than at a common end, or it cannot
    /// be decided which of their loops lies inside the other.
    Crosses(Name, Name),
    /// The loop through the curve of this source encloses no area.
    NoArea(Name),
    /// The curve of this source leaves the plane of the curves by more than its tolerance; without a source, the
    /// curves lie on one line and span no plane.
    NotPlanar(Option<Name>),
}

/// What [`crate::OperationsWorld::planar_faces`] asks a name for.
#[derive(Clone, Copy, Debug)]
pub enum PlanarCell<'a> {
    /// The sheet of a face.
    Body,
    /// A face, by the sources of the curves of its outer contour, sorted, each once.
    Face(&'a [Name]),
    /// The edge made of the curve of a source.
    Edge(&'a Name),
}

/// A piece of the boundary: a range of a curve with its tolerance and source.
struct Piece {
    curve: Curve,
    t0: f64,
    t1: f64,
    tol: f64,
    source: Name,
}

impl Piece {
    /// The piece of the curve `curve` of a boundary.
    fn of(curve: &BoundaryCurve) -> Piece {
        Piece {
            curve: curve.curve.clone(),
            t0: curve.t0,
            t1: curve.t1,
            tol: curve.tol,
            source: curve.source.clone(),
        }
    }

    /// The piece as a curve of a boundary.
    ///
    /// # Cost
    /// A clone of the curve, which is shared.
    fn as_curve(&self) -> BoundaryCurve {
        BoundaryCurve {
            curve: self.curve.clone(),
            t0: self.t0,
            t1: self.t1,
            tol: self.tol,
            source: self.source.clone(),
        }
    }
}

/// A closed loop of pieces.
///
/// Invariant: `corners[k]` is where `steps[k]` starts in the direction of travel; `corners` is empty for one piece
/// over a whole period of a closed curve. Once [`turned`] has run, the loop runs counterclockwise about the normal of
/// the plane and `area` is positive.
struct Ring {
    /// The pieces in the direction of travel, each with whether it is run against its curve.
    steps: Vec<(usize, bool)>,
    corners: Vec<Corner>,
    area: f64,
    bounding_box: Box3,
}

impl Ring {
    /// The loop of `steps` with a corner where each starts; one piece over a whole period of a closed curve has none.
    /// Its area and box are still to be found ([`turned`]).
    fn of(pieces: &[Piece], steps: Vec<(usize, bool)>, corners: Vec<Corner>) -> Ring {
        let p = &pieces[steps[0].0];
        let whole = steps.len() == 1
            && p.curve
                .period()
                .is_some_and(|period| same_parameter(p.t1 - p.t0, period));
        Ring {
            steps,
            corners: if whole { Vec::new() } else { corners },
            area: 0.0,
            bounding_box: Box3::empty(),
        }
    }

    /// The same loop run the other way.
    fn reversed(&self) -> (Vec<(usize, bool)>, Vec<Corner>) {
        let steps = self.steps.iter().rev().map(|&(piece, back)| (piece, !back)).collect();
        // The step k of the reversed loop is the step n − 1 − k of this one, which ends where its successor starts.
        let n = self.corners.len();
        let corners = (0..n).map(|k| self.corners[(n - k) % n]).collect();
        (steps, corners)
    }
}

/// The loop of `ring` as curves in a plane ([`PlanarLoop`]), built for the time of `ask`.
fn asked<R>(ring: &Ring, pieces: &[Piece], ask: impl FnOnce(PlanarLoop<'_>) -> R) -> R {
    let own: Vec<PlanarPiece<'_>> = ring
        .steps
        .iter()
        .map(|&(piece, reversed)| PlanarPiece {
            curve: &pieces[piece].curve,
            t0: pieces[piece].t0,
            t1: pieces[piece].t1,
            reversed,
        })
        .collect();
    let corners: Vec<Vec3> = ring.corners.iter().map(|corner| corner.point).collect();
    ask(PlanarLoop {
        pieces: &own,
        corners: &corners,
    })
}

/// The plane of the pieces, and the curve a loop has to run against to tell the side the faces face there
/// ([`Plane::of_curves`]): the first plane of `side` every piece lies in, which tells the side by its normal; otherwise
/// the plane through the pieces with the curve of `side`, without one facing as that plane does.
///
/// # Errors
/// [`PlanarError::NotPlanar`]: without a source where no known plane holds the pieces and they span none; with the
/// source of the first piece that does not lie in the plane through the pieces, or of the first that lies at its
/// tolerance from it, whose lying in it is not decided.
///
/// # Cost
/// That of [`Plane::of_curves`].
fn plane_of(pieces: &[Piece], side: &PlanarSide) -> Result<(Plane, Option<AgainstCurve>), PlanarError> {
    let parts: Vec<CurvePart<'_>> = pieces
        .iter()
        .map(|piece| CurvePart {
            curve: &piece.curve,
            t0: piece.t0,
            t1: piece.t1,
            tol: piece.tol,
        })
        .collect();
    let off = |index: usize| PlanarError::NotPlanar(Some(pieces[index].source.clone()));
    match Plane::of_curves(&parts, &side.planes) {
        CurvesPlane::Known(index) => Ok((side.planes[index], None)),
        CurvesPlane::In(plane) => Ok((plane, side.against)),
        CurvesPlane::Straight { .. } => Err(PlanarError::NotPlanar(None)),
        CurvesPlane::Off(index) | CurvesPlane::AtTolerance(index) => Err(off(index)),
    }
}

/// The loose pieces `loose` of `pieces` joined into closed loops at their ends, by the rule of the corners of a
/// boundary ([`Corners::of`], the ends of each piece within its tolerance). A loop starts with its piece of the
/// smallest index, run along its curve.
///
/// # Errors
/// [`PlanarError::NotAChain`] for the first corner at which more than two ends meet; [`PlanarError::NotClosed`] where
/// an end joins no other ([`Corners::open_end`]) or lies where a whole closed curve starts
/// ([`Corners::end_on_closed`]).
///
/// # Cost
/// O(n²) comparisons of points for n loose pieces; where a chain stays open a projection onto every other curve per
/// loose end.
fn chained(pieces: &[Piece], loose: std::ops::Range<usize>) -> Result<Vec<Ring>, PlanarError> {
    let first = loose.start;
    let ends: Vec<[PieceEnd; 2]> = pieces[loose]
        .iter()
        .map(|p| {
            [p.t0, p.t1].map(|t| PieceEnd {
                point: p.curve.eval(t),
                tol: p.tol,
            })
        })
        .collect();
    let corners = Corners::of(&ends);
    let chains = corners.chains().map_err(|meeting| {
        if let Some(open) = corners.end_on_closed(&meeting, &ends, |piece| pieces[first + piece].source.clone()) {
            return PlanarError::NotClosed(Box::new(open));
        }
        let mut sources: Vec<Name> = meeting
            .into_iter()
            .map(|piece| pieces[first + piece].source.clone())
            .collect();
        sources.sort();
        sources.dedup();
        PlanarError::NotAChain(sources)
    })?;
    if chains.iter().any(|chain| !chain.closed) {
        let curves: Vec<BoundaryCurve> = pieces[first..first + ends.len()].iter().map(Piece::as_curve).collect();
        return Err(PlanarError::NotClosed(Box::new(
            corners.open_end(&chains, &ends, &curves),
        )));
    }
    Ok(chains
        .into_iter()
        .map(|chain| {
            let steps = chain.steps.iter().map(|&(piece, back)| (first + piece, back)).collect();
            Ring::of(pieces, steps, chain.corners)
        })
        .collect())
}

/// The first two pieces of `rings` that meet elsewhere than where they follow each other in a loop, or the first that
/// meets itself ([`first_meeting`]).
///
/// # Preconditions
/// The pieces lie in one plane with the unit normal `normal`, each within its tolerance.
///
/// # Cost
/// As [`first_meeting`] for the pieces.
fn crossing(pieces: &[Piece], rings: &[Ring], normal: Vec3) -> Option<(usize, usize)> {
    // Where two pieces follow each other: the corner between them; a ring of one piece over a whole period follows
    // itself at its start.
    let mut joints: Vec<SpanJoint> = Vec::new();
    for ring in rings {
        let n = ring.steps.len();
        if ring.corners.is_empty() {
            let (index, _) = ring.steps[0];
            let piece = &pieces[index];
            joints.push(SpanJoint {
                first: index,
                second: index,
                point: piece.curve.eval(piece.t0),
                tol: piece.tol,
            });
        }
        for (k, corner) in ring.corners.iter().enumerate() {
            joints.push(SpanJoint {
                first: ring.steps[(k + n - 1) % n].0,
                second: ring.steps[k].0,
                point: corner.point,
                tol: corner.tol,
            });
        }
    }
    let spans: Vec<CurveSpan<'_>> = pieces
        .iter()
        .map(|p| CurveSpan {
            curve: &p.curve,
            t0: p.t0,
            t1: p.t1,
            tol: p.tol,
        })
        .collect();
    first_meeting(&spans, &joints, normal, &|_, _, _| true)
}

/// A range [t0, t1] of a curve with its tolerance: what [`first_meeting`] intersects.
///
/// Invariant: t0 < t1; `tol` ≥ 0. Established by the caller.
pub(crate) struct CurveSpan<'a> {
    /// The curve.
    pub(crate) curve: &'a Curve,
    /// The start of the range.
    pub(crate) t0: f64,
    /// The end of the range.
    pub(crate) t1: f64,
    /// The tolerance of the curve.
    pub(crate) tol: f64,
}

/// Where two spans follow each other in a loop: their indices, the corner between them and how far their ends lie
/// from it. A span that follows itself (both indices the same) is closed over its range: its end is the joint with its
/// start.
///
/// Invariant: both indices are those of spans. Established by the caller.
pub(crate) struct SpanJoint {
    /// The span that ends at the corner.
    pub(crate) first: usize,
    /// The span that starts at the corner.
    pub(crate) second: usize,
    /// The corner.
    pub(crate) point: Vec3,
    /// How far the ends of the spans lie from it at most.
    pub(crate) tol: f64,
}

/// How two spans meet ([`first_meeting`]), for the caller to tell whether the meeting counts.
#[derive(Clone, Copy, Debug)]
pub(crate) enum Meeting<'a> {
    /// They cross or touch at this point, t on the first span and s on the second.
    Point(&'a CurvePoint),
    /// They lie on each other over this section.
    Overlap(&'a CurveOverlap),
}

impl CurveSpan<'_> {
    /// The end of the range at `point`: the one that lies nearer to it, the start where both lie alike.
    fn end_at(&self, point: Vec3) -> f64 {
        let [start, end] = [self.t0, self.t1].map(|t| self.curve.eval(t).dist(point));
        match compare_exact(
            end,
            start,
            "the distances of the two ends of a span from its corner, of which the nearer one ends there",
        ) {
            Ordering::Less => self.t1,
            Ordering::Equal | Ordering::Greater => self.t0,
        }
    }

    /// The largest distance of the section between the parameters `from` and `to` from the section `other` of another
    /// span, up to `limit`.
    fn section_off(&self, (from, to): (f64, f64), other: (&CurveSpan<'_>, (f64, f64)), limit: f64) -> DistanceCheck {
        let (onto, (s0, s1)) = other;
        self.curve.max_distance_to_piece(onto.curve, from, to, s0, s1, limit)
    }
}

impl SpanJoint {
    /// Whether the meeting `hit` of the spans `a` and `b`, which follow each other here, belongs to their common end:
    /// their ends lie apart, and from the meeting to these ends both spans stay within the distance of the ends of each
    /// other and run shorter than the shortest Edge of that tolerance ([`MIN_FEATURE_FACTOR`]). The Vertex at the corner
    /// spans that distance, so it holds the two spans together over the whole stretch.
    ///
    /// Where the ends meet within the linear resolution there is no distance to span, and every meeting beside the
    /// corner counts. At the ends themselves the spans lie at the limit of the distance; a stretch that reaches it
    /// elsewhere within the linear resolution is held as well. A stretch as long as the shortest Edge, within the linear
    /// resolution, bounds a region of its own, as a longer one does: Edges can represent it.
    ///
    /// # Cost
    /// Four evaluations; where the ends lie apart, the length of either section, and where both are short enough the
    /// largest distance of either from the other ([`GeometricAlgorithmsCurve::max_distance_to_piece`]).
    fn holds_until(&self, a: &CurveSpan<'_>, b: &CurveSpan<'_>, hit: &CurvePoint) -> bool {
        // A span that follows itself meets itself at t < s: the stretches run to its start and to its end.
        let (end_a, end_b) = if self.first == self.second {
            (a.t0, b.t1)
        } else {
            (a.end_at(self.point), b.end_at(self.point))
        };
        let apart = a.curve.eval(end_a).dist(b.curve.eval(end_b));
        match classify(apart, LINEAR_RESOLUTION) {
            Comparison::Greater => {}
            Comparison::Less | Comparison::Within => return false,
        }
        let section = |t: f64, end: f64| ordered(t, end);
        let (over_a, over_b) = (section(hit.t, end_a), section(hit.s, end_b));
        let short = |span: &CurveSpan<'_>, (from, to): (f64, f64)| {
            let length = span.curve.length(from, to);
            length.is_ok_and(|length| {
                match compare_with_tolerance(length, MIN_FEATURE_FACTOR * apart, LINEAR_RESOLUTION) {
                    Comparison::Less => true,
                    Comparison::Within | Comparison::Greater => false,
                }
            })
        };
        if !(short(a, over_a) && short(b, over_b)) {
            return false;
        }
        let limit = apart + LINEAR_RESOLUTION;
        [
            a.section_off(over_a, (b, over_b), limit),
            b.section_off(over_b, (a, over_a), limit),
        ]
        .into_iter()
        .all(|off| match off {
            DistanceCheck::Within(_) => true,
            DistanceCheck::Exceeds(..) => false,
        })
    }
}

/// The first two spans that meet elsewhere than where they follow each other in a loop (`joints`), or the first span
/// that meets itself: they cross, touch or lie on each other where `counts` says that the meeting counts, or their
/// intersection cannot be decided. `counts` is asked with the indices of the two spans (the same twice for a span
/// that meets itself) and the meeting; a caller to whom every meeting counts answers true. Each pair of spans whose
/// boxes meet is intersected once in their plane ([`GeometricAlgorithmsCurve::intersect_curve_in_plane`]: two that
/// follow each other may cross again right beside their corner, which the intersection in space can take for one
/// meeting), and every span with itself ([`GeometricAlgorithmsCurve::self_crossings`]), closed where a joint has it
/// follow itself, within the sum of the tolerances of the two, at least the linear resolution.
///
/// Two spans that follow each other meet at their corner within the tolerances, and wherever the distance of their ends
/// holds them together from there to the corner ([`SpanJoint::holds_until`]).
///
/// | The ends of the two spans at the corner | The stretch from a meeting to the ends | The meeting |
/// |---|---|---|
/// | meet within the linear resolution | any | counts |
/// | lie apart | within that distance of each other, and shorter than the shortest Edge | belongs to the corner |
/// | lie apart | farther from each other somewhere, or as long as such an Edge | counts |
///
/// # Returns
/// The indices of the two spans, the smaller first, the same twice for a span that meets itself; none if no two meet
/// and none meets itself.
///
/// # Preconditions
/// The spans lie in one plane with the unit normal `normal`, each within its tolerance.
///
/// # Cost
/// O(n²) boxes for n spans, an intersection of two curves per pair whose boxes meet, and the self-crossings of every
/// span: none for a line, a circle or an ellipse. A meeting of two spans beside a corner at which their ends lie apart
/// takes the largest distance of two sections more.
pub(crate) fn first_meeting(
    spans: &[CurveSpan<'_>],
    joints: &[SpanJoint],
    normal: Vec3,
    counts: &dyn Fn(usize, usize, Meeting<'_>) -> bool,
) -> Option<(usize, usize)> {
    let boxes: Vec<Box3> = spans.iter().map(|s| s.curve.bounding_box(s.t0, s.t1)).collect();
    let met = |i: usize, j: usize, found: &CurveIntersection, tol: f64| {
        let at_joint = |hit: &CurvePoint| {
            joints.iter().any(|joint| {
                ((joint.first, joint.second) == (i, j) || (joint.first, joint.second) == (j, i))
                    && (joint.point.coincides(hit.position, tol + joint.tol)
                        || joint.holds_until(&spans[i], &spans[j], hit))
            })
        };
        found
            .overlaps
            .iter()
            .any(|overlap| counts(i, j, Meeting::Overlap(overlap)))
            || found
                .points
                .iter()
                .any(|hit| !at_joint(hit) && counts(i, j, Meeting::Point(hit)))
    };
    for i in 0..spans.len() {
        let a = &spans[i];
        let tol = larger_tolerance(a.tol + a.tol, LINEAR_RESOLUTION);
        let closed = joints.iter().any(|joint| (joint.first, joint.second) == (i, i));
        match a.curve.self_crossings((a.t0, a.t1), closed, tol, Some(normal)) {
            Ok(found) if !met(i, i, &found, tol) => {}
            Ok(_) | Err(_) => return Some((i, i)),
        }
        for j in i + 1..spans.len() {
            let b = &spans[j];
            let tol = larger_tolerance(a.tol + b.tol, LINEAR_RESOLUTION);
            if !boxes[i].expanded(tol).intersects(&boxes[j]) {
                continue;
            }
            let found = a
                .curve
                .intersect_curve_in_plane(b.curve, (a.t0, a.t1), (b.t0, b.t1), tol, normal);
            match found {
                Ok(found) if !met(i, j, &found, tol) => {}
                Ok(_) | Err(_) => return Some((i, j)),
            }
        }
    }
    None
}

/// Every ring with its box and its area about `normal`, turned so that it runs counterclockwise about it.
///
/// # Errors
/// [`PlanarError::NoArea`] with the source of the first piece of a ring whose area is zero within the linear
/// resolution times its size, or cannot be integrated.
fn turned(pieces: &[Piece], rings: &mut [Ring], normal: Vec3) -> Result<(), PlanarError> {
    for ring in rings.iter_mut() {
        let no_area = PlanarError::NoArea(pieces[ring.steps[0].0].source.clone());
        ring.bounding_box = ring.steps.iter().fold(Box3::empty(), |bounds, &(piece, _)| {
            let p = &pieces[piece];
            bounds.union(&p.curve.bounding_box(p.t0, p.t1))
        });
        // An area is decided where it exceeds what the linear resolution sweeps along the size of the loop.
        let resolved = LINEAR_RESOLUTION * ring.bounding_box.diagonal();
        let area = asked(ring, pieces, |planar| planar.signed_area(normal, resolved)).map_err(|_| no_area.clone())?;
        match classify(area, resolved) {
            Comparison::Greater => ring.area = area,
            Comparison::Less => {
                (ring.steps, ring.corners) = ring.reversed();
                ring.area = -area;
            }
            Comparison::Within => return Err(no_area),
        }
    }
    Ok(())
}

/// Whether the ring `outer` contains the ring `inner`, which does not meet it ([`PlanarLoop::contains`]). Empty where
/// no point decides.
///
/// # Preconditions
/// Both rings run counterclockwise about `normal` ([`turned`]) and do not meet ([`crossing`]).
///
/// # Cost
/// That of [`PlanarLoop::contains`].
fn contains(pieces: &[Piece], outer: &Ring, inner: &Ring, along: Vec3, normal: Vec3) -> Option<bool> {
    asked(outer, pieces, |around| {
        asked(inner, pieces, |within| {
            around.contains(&within, &outer.bounding_box, along, normal)
        })
    })
}

/// The curve of every piece in the parameter plane of `plane`, with how far the piece lies from it: exact where the
/// piece lies provably in the plane ([`GeometricAlgorithmsCurve::in_plane`]), otherwise fitted
/// ([`GeometricAlgorithmsCurve::pcurve_on`]).
///
/// # Preconditions
/// Every piece lies in `plane` within its tolerance ([`plane_of`]).
///
/// # Errors
/// [`PlanarError::NotPlanar`] with the source of the first piece that leaves the plane by more than its tolerance
/// between its samples: by the deviation of its fit.
fn laid(pieces: &[Piece], rings: &[Ring], plane: &Plane) -> Result<Vec<(PCurve, f64)>, PlanarError> {
    let surface = Surface::Plane(*plane);
    pieces
        .iter()
        .enumerate()
        .map(|(index, piece)| {
            let off = PlanarError::NotPlanar(Some(piece.source.clone()));
            let within = |distance: f64| match compare_with_tolerance(distance, 0.0, piece.tol) {
                Comparison::Less | Comparison::Within => true,
                Comparison::Greater => false,
            };
            if let Some(exact) = piece.curve.in_plane(plane, piece.t0, piece.t1) {
                return Ok(exact);
            }
            // A ring without a corner is fitted as a closed curve.
            let closed = rings
                .iter()
                .any(|ring| ring.corners.is_empty() && ring.steps[0].0 == index);
            let (pcurve, deviation) = piece
                .curve
                .pcurve_on(&surface, piece.t0, piece.t1, closed)
                .map_err(|_| off.clone())?;
            if within(deviation) {
                Ok((pcurve, deviation))
            } else {
                Err(off)
            }
        })
        .collect()
}

/// The lanes of `ring` in `world`, as a loop of a new face: a vertex per corner, an edge per piece, and the lanes in
/// the direction of travel, against that of the ring where `back`.
///
/// # Cost
/// A vertex, an edge and a lane per piece.
fn built(
    world: &mut World,
    ring: &Ring,
    back: bool,
    pieces: &[Piece],
    pcurves: &[(PCurve, f64)],
    name: &mut impl FnMut(PlanarCell<'_>) -> Name,
) -> LoopSpec {
    let vertices: Vec<VertexId> = ring
        .corners
        .iter()
        .map(|corner| world.add_vertex(corner.point, Some(corner.tol), None))
        .collect();
    let n = ring.steps.len();
    let mut lanes: Vec<LaneSpec> = ring
        .steps
        .iter()
        .enumerate()
        .map(|(k, &(index, reversed))| {
            let piece = &pieces[index];
            let (pcurve, deviation) = &pcurves[index];
            let (from, to) = if vertices.is_empty() {
                (None, None)
            } else {
                (Some(vertices[k]), Some(vertices[(k + 1) % n]))
            };
            let (start, end) = if reversed { (to, from) } else { (from, to) };
            let edge = world.add_edge(
                piece.curve.clone(),
                piece.t0,
                piece.t1,
                start,
                end,
                Some(larger_tolerance(piece.tol, *deviation)),
                Some(name(PlanarCell::Edge(&piece.source))),
            );
            let along = reversed == back;
            LaneSpec {
                edge,
                direction: if along { Direction::Along } else { Direction::Against },
                pcurve: pcurve.clone(),
            }
        })
        .collect();
    if back {
        lanes.reverse();
    }
    LoopSpec { lanes }
}

/// See [`crate::OperationsWorld::planar_faces`].
pub(crate) fn planar_faces(
    world: &mut World,
    side: PlanarSide,
    loops: &[ProfileLoop],
    curves: &[BoundaryCurve],
    mut name: impl FnMut(PlanarCell<'_>) -> Name,
) -> Result<Vec<BodyId>, PlanarError> {
    assert!(
        !loops.is_empty() || !curves.is_empty(),
        "planar faces are bounded by at least one loop or curve"
    );
    assert!(
        side.against.is_none_or(|against| against.curve < curves.len()),
        "the curve a loop runs against is one of the loose curves"
    );
    let mut pieces: Vec<Piece> = Vec::new();
    let mut rings: Vec<Ring> = Vec::new();
    for ring in loops {
        let first = pieces.len();
        pieces.extend(ring.segments.iter().map(|segment| Piece {
            curve: segment.curve.clone(),
            t0: segment.t0,
            t1: segment.t1,
            tol: LINEAR_RESOLUTION,
            source: segment.name.clone(),
        }));
        rings.push(Ring {
            steps: ring
                .segments
                .iter()
                .enumerate()
                .map(|(k, segment)| (first + k, segment.direction == Direction::Against))
                .collect(),
            corners: ring.corners.iter().map(|&point| Corner { point, tol: 0.0 }).collect(),
            area: 0.0,
            bounding_box: Box3::empty(),
        });
    }
    let loose = pieces.len()..pieces.len() + curves.len();
    pieces.extend(curves.iter().map(Piece::of));
    let (plane, against) = plane_of(&pieces, &side)?;
    rings.extend(chained(&pieces, loose.clone())?);
    let against = against.map(|against| AgainstCurve {
        curve: loose.start + against.curve,
        ..against
    });
    faces_within(world, plane, against, &pieces, rings, &mut name)
}

/// The planar face of one loop that is known as such: `curves` in the direction of travel, each with whether it is run
/// against its curve and with the corner where it starts. The corners tell which ends lie together, however far from
/// each other the tolerances of the curves let them lie; the rest is that of [`crate::OperationsWorld::planar_faces`].
///
/// # Returns
/// The sheet of the face.
///
/// # Preconditions
/// At least one curve; both ends at every corner lie within its tolerance of its point.
///
/// # Errors
/// Those of [`crate::OperationsWorld::planar_faces`] for curves that are chained.
///
/// # Cost
/// That of [`crate::OperationsWorld::planar_faces`] without the search for the chains.
pub(crate) fn planar_face_of_loop(
    world: &mut World,
    side: PlanarSide,
    curves: &[(BoundaryCurve, bool, Corner)],
    mut name: impl FnMut(PlanarCell<'_>) -> Name,
) -> Result<BodyId, PlanarError> {
    assert!(!curves.is_empty(), "a loop has at least one curve");
    let pieces: Vec<Piece> = curves.iter().map(|(curve, ..)| Piece::of(curve)).collect();
    let (plane, against) = plane_of(&pieces, &side)?;
    let steps = curves.iter().enumerate().map(|(k, &(_, back, _))| (k, back)).collect();
    let corners = curves.iter().map(|&(.., corner)| corner).collect();
    let ring = Ring::of(&pieces, steps, corners);
    let sheets = faces_within(world, plane, against, &pieces, vec![ring], &mut name)?;
    Ok(sheets[0])
}

/// Steps 3 to 7: the faces that the loops `rings` of `pieces` bound in `plane`, whose normal is still to be turned
/// where the side is told by a piece a loop runs against (`against`, the index of the piece).
///
/// # Errors
/// [`PlanarError::Crosses`], [`PlanarError::NoArea`], [`PlanarError::NotPlanar`].
fn faces_within(
    world: &mut World,
    plane: Plane,
    against: Option<AgainstCurve>,
    pieces: &[Piece],
    mut rings: Vec<Ring>,
    name: &mut impl FnMut(PlanarCell<'_>) -> Name,
) -> Result<Vec<BodyId>, PlanarError> {
    let named = |index: usize| pieces[index].source.clone();
    let (along, normal) = (plane.frame().x(), plane.frame().z());
    if let Some((first, second)) = crossing(pieces, &rings, normal) {
        return Err(PlanarError::Crosses(named(first), named(second)));
    }
    turned(pieces, &mut rings, normal)?;
    // Per ring the rings that contain it: their number is its depth, the smallest of them its parent.
    let mut around: Vec<Vec<usize>> = vec![Vec::new(); rings.len()];
    for outer in 0..rings.len() {
        for inner in 0..rings.len() {
            if outer == inner {
                continue;
            }
            // A ring lies only in a ring that encloses more than it does.
            let larger = compare_exact(
                rings[outer].area,
                rings[inner].area,
                "areas of two loops that do not meet, of which the one that contains the other is larger",
            ) == Ordering::Greater;
            if !larger {
                continue;
            }
            match contains(pieces, &rings[outer], &rings[inner], along, normal) {
                Some(true) => around[inner].push(outer),
                Some(false) => {}
                None => {
                    return Err(PlanarError::Crosses(
                        named(rings[outer].steps[0].0),
                        named(rings[inner].steps[0].0),
                    ));
                }
            }
        }
    }
    let parent = |ring: usize| {
        around[ring].iter().copied().min_by(|&a, &b| {
            compare_exact(
                rings[a].area,
                rings[b].area,
                "areas of loops nested in each other, the smallest of which lies directly around",
            )
            .then(a.cmp(&b))
        })
    };
    let hole = |ring: usize| around[ring].len() % 2 == 1;
    // Seen from the side the faces face, an outer contour runs counterclockwise and a hole clockwise.
    let flipped = against.is_some_and(|AgainstCurve { curve, direction }| {
        let (ring, &(_, reversed)) = rings
            .iter()
            .enumerate()
            .find_map(|(r, ring)| ring.steps.iter().find(|step| step.0 == curve).map(|step| (r, step)))
            .expect("every loose curve is a piece of a loop");
        let runs = if reversed != hole(ring) {
            Direction::Against
        } else {
            Direction::Along
        };
        runs == direction
    });
    let plane = if flipped {
        let frame = plane.frame();
        Plane::new(Frame::new(frame.origin(), -frame.z(), frame.x()).expect("the axes of a frame are perpendicular"))
    } else {
        plane
    };
    let pcurves = laid(pieces, &rings, &plane)?;
    let mut sheets = Vec::new();
    for outer in (0..rings.len()).filter(|&ring| !hole(ring)) {
        let mut sources: Vec<Name> = rings[outer].steps.iter().map(|&(piece, _)| named(piece)).collect();
        sources.sort();
        sources.dedup();
        let sheet = world.add_body(BodyKind::Sheet, name(PlanarCell::Body));
        let shell = world.add_shell(sheet);
        let mut specs = vec![built(world, &rings[outer], flipped, pieces, &pcurves, name)];
        for inner in (0..rings.len()).filter(|&ring| hole(ring) && parent(ring) == Some(outer)) {
            specs.push(built(world, &rings[inner], !flipped, pieces, &pcurves, name));
        }
        world.add_face(
            shell,
            Surface::Plane(plane),
            Facing::Outward,
            name(PlanarCell::Face(&sources)),
            None,
            specs,
        );
        sheets.push(sheet);
    }
    Ok(sheets)
}
