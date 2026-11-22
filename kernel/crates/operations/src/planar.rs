//! Planar faces from curves that close in one plane ([`crate::OperationsWorld::planar_faces`]).
//!
//! **The rule.** What is given is the boundary, not the area. The curves are joined at their common ends into chains,
//! wherever they come from; every closed chain is a loop. All loops lie in one plane. A loop that lies in no other
//! one is the outer contour of a face; the loops directly inside it are its holes; a loop inside a hole is an outer
//! contour again. Every face is a sheet of its own.
//!
//! | Step | What |
//! |---|---|
//! | 1 The plane | the first known plane that holds every curve, or the plane through the curves ([`plane_of`]) |
//! | 2 Chains | the curves joined at their ends, each end with exactly one other ([`chained`]) |
//! | 3 Crossings | no two pieces meet except where they follow each other in a loop ([`crossing`]) |
//! | 4 Direction | every loop turned counterclockwise about the normal, by the sign of its area |
//! | 5 Nesting | per loop the loops that contain it ([`contains`]): an even number makes an outer contour |
//! | 6 The side | the normal of a known plane; otherwise so that a loop runs against a lane it is to continue |
//! | 7 The faces | per outer contour a sheet of one face with its holes ([`built`]) |
//!
//! Loops that are known as such (the loops of the regions of a sketch) enter at step 3 with their corners; curves that
//! are still loose (curves of sketches, edges of bodies) are chained first.
//!
//! The steps are also the order of the errors: a curve off the plane fails at step 1, before chains and areas are
//! looked at. The world is changed only at step 7, after everything is decided.

use std::cmp::Ordering;

use pm_geometric_algorithms::prelude::*;
use pm_geometric_algorithms::{PlanarLoop, PlanarPiece};
use pm_geometry::{Curve, CurveEval, Frame, PCurve, Plane, Surface};
use pm_naming::Name;
use pm_numerics::{
    Box3, Comparison, LINEAR_RESOLUTION, MAX_LOCAL_TOL, Vec3, classify, compare_exact, compare_with_tolerance,
    larger_tolerance, largest_tolerance, part_bounds, same_parameter, smaller_exact,
};
use pm_topology::{BodyId, BodyKind, Direction, Facing, LaneSpec, LoopSpec, VertexId, World};

use crate::profile::ProfileLoop;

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
    /// An end of the curve of this source joins no other curve: its chain stays open.
    NotClosed(Name),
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

/// How many points of each curve the plane through the curves is laid through ([`plane_through`]) and each curve is
/// checked against a plane at ([`Piece::lies_in`]): its ends and two points between, which tell a circle, of which a
/// third of a turn lies between two of them, from a line.
const PLANE_SAMPLES: usize = 3;

/// A piece of the boundary: a range of a curve with its tolerance and source.
struct Piece {
    curve: Curve,
    t0: f64,
    t1: f64,
    tol: f64,
    source: Name,
}

impl Piece {
    /// The points of the piece the plane is laid through and checked at ([`PLANE_SAMPLES`]).
    fn samples(&self) -> impl Iterator<Item = Vec3> + '_ {
        part_bounds(self.t0, self.t1, PLANE_SAMPLES).map(|t| self.curve.eval(t))
    }

    /// Whether the piece lies in `plane` at its samples, each within the tolerance of the piece.
    fn lies_in(&self, plane: &Plane) -> bool {
        let (origin, normal) = (plane.frame().origin(), plane.frame().z());
        self.samples().all(
            |p| match compare_with_tolerance((p - origin).dot(normal).abs(), 0.0, self.tol) {
                Comparison::Less | Comparison::Within => true,
                Comparison::Greater => false,
            },
        )
    }
}

/// A corner of a loop: where two of its pieces meet, with how far their ends lie from it at most.
#[derive(Clone, Copy)]
struct Corner {
    point: Vec3,
    tol: f64,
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

/// The plane through the pieces: its origin at the first point of the first piece, its x axis towards the point of
/// the pieces farthest from it, its normal so that the point farthest from that line lies on the side of its y axis.
/// The points are those of [`Piece::samples`].
///
/// # Errors
/// [`PlanarError::NotPlanar`] without a source where no point lies off that line by more than the largest tolerance
/// of the pieces: they span no plane.
fn plane_through(pieces: &[Piece]) -> Result<Plane, PlanarError> {
    let tol = largest_tolerance(pieces.iter().map(|piece| piece.tol));
    let points: Vec<Vec3> = pieces.iter().flat_map(Piece::samples).collect();
    let origin = points[0];
    let farthest = |measure: &dyn Fn(Vec3) -> f64| {
        points
            .iter()
            .map(|&p| (measure(p), p))
            .fold((0.0, origin), |best, next| {
                // The first of equally far points stays: the choice does not depend on rounding beyond it.
                if compare_exact(next.0, best.0, "distances of points, the largest of which is taken")
                    == Ordering::Greater
                {
                    next
                } else {
                    best
                }
            })
    };
    let no_plane = PlanarError::NotPlanar(None);
    let (length, along) = farthest(&|p| p.dist(origin));
    let spans = |distance: f64| compare_with_tolerance(distance, 0.0, tol) == Comparison::Greater;
    if !spans(length) {
        return Err(no_plane);
    }
    let x = (along - origin) * (1.0 / length);
    let off = |p: Vec3| {
        let d = p - origin;
        (d - x * d.dot(x)).length()
    };
    let (height, beside) = farthest(&off);
    if !spans(height) {
        return Err(no_plane);
    }
    let normal = x.cross(beside - origin);
    Frame::new(origin, normal, x).map(Plane::new).ok_or(no_plane)
}

/// The plane of the pieces, and the curve a loop has to run against to tell the side the faces face there: the first
/// plane of `side` every piece lies in ([`Piece::lies_in`]), which tells the side by its normal; otherwise the plane
/// through the pieces ([`plane_through`]) with the curve of `side`, without one facing as that plane does.
///
/// # Errors
/// [`PlanarError::NotPlanar`]: without a source where no known plane holds the pieces and they span none; with the
/// source of the first piece that does not lie in the plane through the pieces.
///
/// # Cost
/// The samples of every piece per known plane, and once more for the plane through them.
fn plane_of(pieces: &[Piece], side: &PlanarSide) -> Result<(Plane, Option<AgainstCurve>), PlanarError> {
    let holds = |plane: &Plane| pieces.iter().all(|piece| piece.lies_in(plane));
    if let Some(known) = side.planes.iter().find(|plane| holds(plane)) {
        return Ok((*known, None));
    }
    let plane = plane_through(pieces)?;
    match pieces.iter().find(|piece| !piece.lies_in(&plane)) {
        Some(off) => Err(PlanarError::NotPlanar(Some(off.source.clone()))),
        None => Ok((plane, side.against)),
    }
}

/// The loose pieces `loose` of `pieces` joined into closed loops at their ends: two ends are one corner where they
/// lie within the sum of the tolerances of their pieces, at most [`MAX_LOCAL_TOL`], which a vertex can hold. A loop
/// starts with its piece of the smallest index, run along its curve.
///
/// # Errors
/// [`PlanarError::NotClosed`] for the first piece with an end that joins no other; [`PlanarError::NotAChain`] for the
/// first corner at which more than two ends meet.
///
/// # Cost
/// O(n²) comparisons of points for n loose pieces.
fn chained(pieces: &[Piece], loose: std::ops::Range<usize>) -> Result<Vec<Ring>, PlanarError> {
    // The ends of the pieces, each with the corner it belongs to: the corner of the first end within reach.
    struct End {
        piece: usize,
        at_end: bool,
        corner: usize,
    }
    let mut ends: Vec<End> = Vec::with_capacity(2 * loose.len());
    let mut corners: Vec<(Vec3, usize, f64)> = Vec::new();
    for piece in loose.clone() {
        for at_end in [false, true] {
            let p = &pieces[piece];
            let point = p.curve.eval(if at_end { p.t1 } else { p.t0 });
            let found = corners.iter().position(|&(at, first, _)| {
                let reach = smaller_exact(
                    p.tol + pieces[first].tol,
                    MAX_LOCAL_TOL,
                    "the reach of two tolerances against the most a vertex holds, the smaller of which bounds it",
                );
                at.coincides(point, larger_tolerance(reach, LINEAR_RESOLUTION))
            });
            let corner = match found {
                Some(corner) => {
                    corners[corner].2 = larger_tolerance(corners[corner].2, corners[corner].0.dist(point));
                    corner
                }
                None => {
                    corners.push((point, piece, 0.0));
                    corners.len() - 1
                }
            };
            ends.push(End { piece, at_end, corner });
        }
    }
    for (corner, _) in corners.iter().enumerate() {
        let here: Vec<&End> = ends.iter().filter(|end| end.corner == corner).collect();
        match here.len() {
            2 => {}
            1 => return Err(PlanarError::NotClosed(pieces[here[0].piece].source.clone())),
            _ => {
                let mut sources: Vec<Name> = here.iter().map(|end| pieces[end.piece].source.clone()).collect();
                sources.sort();
                sources.dedup();
                return Err(PlanarError::NotAChain(sources));
            }
        }
    }
    let end_of = |piece: usize, at_end: bool| {
        ends.iter()
            .find(|end| end.piece == piece && end.at_end == at_end)
            .expect("every loose piece has both of its ends")
    };
    let corner_at = |corner: usize| Corner {
        point: corners[corner].0,
        tol: corners[corner].2,
    };
    let mut taken = vec![false; pieces.len()];
    let mut rings = Vec::new();
    for first in loose {
        if taken[first] {
            continue;
        }
        let (mut piece, mut back) = (first, false);
        let (mut steps, mut ring_corners) = (Vec::new(), Vec::new());
        loop {
            taken[piece] = true;
            steps.push((piece, back));
            // A piece run against its curve starts at the end of its range.
            ring_corners.push(corner_at(end_of(piece, back).corner));
            // It is left at its other end, where the next one is entered.
            let leaving = end_of(piece, !back);
            let next = ends
                .iter()
                .find(|end| end.corner == leaving.corner && !(end.piece == piece && end.at_end == leaving.at_end))
                .expect("a corner of a chain holds two ends");
            // The loop closes where it enters its first piece at its start again.
            if next.piece == first && !next.at_end {
                break;
            }
            (piece, back) = (next.piece, next.at_end);
        }
        // One piece over a whole period of a closed curve is a ring without a corner.
        let p = &pieces[first];
        let whole = steps.len() == 1
            && p.curve
                .period()
                .is_some_and(|period| same_parameter(p.t1 - p.t0, period));
        if whole {
            ring_corners.clear();
        }
        rings.push(Ring {
            steps,
            corners: ring_corners,
            area: 0.0,
            bounding_box: Box3::empty(),
        });
    }
    Ok(rings)
}

/// The first two pieces of `rings` that meet elsewhere than where they follow each other in a loop
/// ([`first_meeting`]).
///
/// # Cost
/// As [`first_meeting`] for the pieces.
fn crossing(pieces: &[Piece], rings: &[Ring]) -> Option<(usize, usize)> {
    // Where two pieces follow each other: the corner between them.
    let mut joints: Vec<SpanJoint> = Vec::new();
    for ring in rings {
        let n = ring.steps.len();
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
    first_meeting(&spans, &joints)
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
/// from it.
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

/// The first two spans that meet elsewhere than where they follow each other in a loop (`joints`): they cross, touch
/// or lie on each other, or their intersection cannot be decided. Each pair of spans whose boxes meet is intersected
/// once, within the sum of the tolerances of the two, at least the linear resolution. A single span that crosses
/// itself is not found.
///
/// # Returns
/// The indices of the two spans, the smaller first; none if no two meet.
///
/// # Cost
/// O(n²) boxes for n spans, and an intersection of two curves per pair whose boxes meet.
pub(crate) fn first_meeting(spans: &[CurveSpan<'_>], joints: &[SpanJoint]) -> Option<(usize, usize)> {
    let boxes: Vec<Box3> = spans.iter().map(|s| s.curve.bounding_box(s.t0, s.t1)).collect();
    for i in 0..spans.len() {
        for j in i + 1..spans.len() {
            let (a, b) = (&spans[i], &spans[j]);
            let tol = larger_tolerance(a.tol + b.tol, LINEAR_RESOLUTION);
            if !boxes[i].expanded(tol).intersects(&boxes[j]) {
                continue;
            }
            let Ok(found) = a.curve.intersect_curve(b.curve, a.t0, a.t1, b.t0, b.t1, tol) else {
                return Some((i, j));
            };
            let at_joint = |point: Vec3| {
                joints.iter().any(|joint| {
                    ((joint.first, joint.second) == (i, j) || (joint.first, joint.second) == (j, i))
                        && joint.point.coincides(point, tol + joint.tol)
                })
            };
            if !found.overlaps.is_empty() || found.points.iter().any(|hit| !at_joint(hit.position)) {
                return Some((i, j));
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

/// Whether the ring `outer` contains the ring `inner`, which does not meet it: decided at the first point of `inner`
/// ([`PlanarLoop::probes`]) whose ray along `along` decides ([`PlanarLoop::winding`]). Empty where no point decides.
///
/// # Preconditions
/// Both rings run counterclockwise about `normal` ([`turned`]) and do not meet ([`crossing`]).
///
/// # Cost
/// Per tried point an intersection of a line with a curve per piece of `outer`; usually the first point decides.
fn contains(pieces: &[Piece], outer: &Ring, inner: &Ring, along: Vec3, normal: Vec3) -> Option<bool> {
    let probes: Vec<Vec3> = asked(inner, pieces, |planar| planar.probes().collect());
    let bounds = outer.bounding_box.expanded(LINEAR_RESOLUTION);
    for p in probes {
        if !bounds.contains(p) {
            // The box surely contains the outer ring; a point of a ring that does not meet it lies outside with it.
            return Some(false);
        }
        let reach = PlanarLoop::reach_from(p, &outer.bounding_box);
        match asked(outer, pieces, |planar| planar.winding(p, along, normal, reach)) {
            Some(0) => return Some(false),
            Some(_) => return Some(true),
            None => {}
        }
    }
    None
}

/// The curve of every piece in the parameter plane of `plane`, with how far the piece lies from it: exact where the
/// piece lies provably in the plane ([`GeometricAlgorithmsCurve::in_plane`]), otherwise fitted
/// ([`GeometricAlgorithmsCurve::pcurve_on`]).
///
/// # Preconditions
/// Every piece lies in `plane` at its samples ([`plane_of`]).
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
    pieces.extend(curves.iter().map(|curve| Piece {
        curve: curve.curve.clone(),
        t0: curve.t0,
        t1: curve.t1,
        tol: curve.tol,
        source: curve.source.clone(),
    }));
    let named = |index: usize| pieces[index].source.clone();
    // A plane with a normal still to be turned where the side is told by a curve a loop runs against.
    let (plane, against) = plane_of(&pieces, &side)?;
    rings.extend(chained(&pieces, loose.clone())?);
    if let Some((first, second)) = crossing(&pieces, &rings) {
        return Err(PlanarError::Crosses(named(first), named(second)));
    }
    let (along, normal) = (plane.frame().x(), plane.frame().z());
    turned(&pieces, &mut rings, normal)?;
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
            match contains(&pieces, &rings[outer], &rings[inner], along, normal) {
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
        let index = loose.start + curve;
        let (ring, &(_, reversed)) = rings
            .iter()
            .enumerate()
            .find_map(|(r, ring)| ring.steps.iter().find(|step| step.0 == index).map(|step| (r, step)))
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
    let pcurves = laid(&pieces, &rings, &plane)?;
    let mut sheets = Vec::new();
    for outer in (0..rings.len()).filter(|&ring| !hole(ring)) {
        let mut sources: Vec<Name> = rings[outer].steps.iter().map(|&(piece, _)| named(piece)).collect();
        sources.sort();
        sources.dedup();
        let sheet = world.add_body(BodyKind::Sheet, name(PlanarCell::Body));
        let shell = world.add_shell(sheet);
        let mut specs = vec![built(world, &rings[outer], flipped, &pieces, &pcurves, &mut name)];
        for inner in (0..rings.len()).filter(|&ring| hole(ring) && parent(ring) == Some(outer)) {
            specs.push(built(world, &rings[inner], !flipped, &pieces, &pcurves, &mut name));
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
