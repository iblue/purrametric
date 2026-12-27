//! Extending a sheet by faces beside its boundary edges ([`crate::OperationsWorld::extend_beside`]): the shapes Linear
//! and Soft of Extend Surface. A chosen edge stays where it is and becomes the edge between its face and a new face
//! beside it, swept by the section of the shape along the edge; nothing of the sheet moves.
//!
//! **The section.** At every point P of the edge the face gives a frame ([`Frame`]): `out`, the unit vector in the
//! tangent plane of the face perpendicular to the edge, away from the face; `n`, the normal of the face; and κ, the
//! normal curvature of the face along `out`, positive where the face bends towards n. The section lies in the plane of
//! `out` and n; its leg a says how long it is:
//!
//! | Shape | The section at P, s from 0 to 1 | Its arc length |
//! |---|---|---|
//! | Linear | the line from P to P + a · out | a |
//! | Soft | the cubic Bézier P, P + a · out, P + 2a · out + h · n, P + 3a · out + 2h · n with h = 3/2 · κ · a² | grows with a from 0 without bound |
//!
//! The soft section leaves P along `out` with the curvature κ (its second derivative at P is 6h · n, so its curvature
//! there is 2h / (3a²) = κ) and ends straight: its last three control points lie on one line.
//!
//! **The length** ([`SectionLength`]). By a distance, every section has that arc length. Up to a plane, each section
//! ends where its end first reaches the plane ahead of the edge: the end of a section moves on a polynomial curve of
//! its leg, P + a · out for Linear and the parabola P + 3a · out + 3κa² · n for Soft ([`end_curve`]).
//!
//! **The new face** lies on the surface S(t, s) of the sections at the points of parameter t of the edge, fitted to
//! them ([`NurbsSurface::fit_over_spans`]), closed in t where the curve of the edge repeats over its range. Its
//! boundary is the chosen edge (s = 0), the far edge (s = 1) and, for an edge with two ends, the sections at its ends.
//! Where exactly two chosen edges end at a vertex and their sections there are the same within the tolerance of the
//! vertex, their new faces share that side; any other vertex where chosen edges meet is a corner between new faces,
//! which is not built.
//!
//! The world is unchanged after an error.

use std::cell::{Cell, RefCell};
use std::cmp::Ordering;
use std::collections::BTreeMap;
use std::sync::Arc;

use pm_analysis::prelude::*;
use pm_geometry::{
    Curve, CurveEval, DomainLimit, Line2, Nurbs, NurbsSurface, PCurve, PCurveEval, ParameterAxis, Plane, Surface,
    SurfaceEval,
};
use pm_naming::Name;
use pm_numerics::{
    Comparison, FIT_ACCURACY, LINEAR_RESOLUTION, MODEL_EXTENT, Polynomial, Roots, SolveError, Vec2, Vec3, classify,
    compare_exact, compare_with_tolerance, larger_tolerance,
};
use pm_oriented_geometry::prelude::*;
use pm_topology::{Direction, EdgeId, FaceId, Facing, LaneRef, LaneSpec, LoopSpec, VertexId, World};

use crate::extend::ExtendError;

/// The shape of the faces an extension adds beside its edges.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum BesideShape {
    /// Straight on along the tangent of the face across the edge: a ruled face, tangent to the face (G1).
    Linear,
    /// Leaving the face with its curvature across the edge and running out straight: curvature continuous (G2).
    Soft,
}

/// How long the sections of an extension beside its edges are.
#[derive(Clone, Debug, PartialEq)]
pub enum SectionLength {
    /// Every section has this arc length, in mm, above 0.
    Distance(f64),
    /// Each section ends where its end first reaches this plane ahead of the edge.
    UpToPlane(Plane),
}

/// What an extension beside edges added.
///
/// Invariant: `faces` has one face per chosen edge, in the order of the edges, each alive in the body of its edge.
/// Established by [`extend_beside`].
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Beside {
    /// The new face beside each chosen edge.
    pub faces: Vec<FaceId>,
}

/// The factor of the rise h = 3/2 · κ · a² of the third control point of a soft section over its leg a: its curvature at
/// the edge, 2h / (3a²), is then κ. From the mathematics of the cubic Bézier.
const SOFT_RISE: f64 = 1.5;

/// How far ahead of the edge a section may reach a plane, in mm: the diameter of the model space, 2 ·
/// [`MODEL_EXTENT`]. A point of the plane farther from the edge lies outside the model space, where nothing is built.
const PLANE_REACH: f64 = 2.0 * MODEL_EXTENT;

/// The length of a straight soft section per unit of its leg: its control points then lie a leg apart on one line, three
/// legs from the first to the last. From the mathematics of the cubic Bézier.
const SOFT_STRAIGHT_RATE: f64 = 3.0;

/// The frame of a face at a point of a chosen edge (see the module).
///
/// Invariant: `out` and `normal` are perpendicular unit vectors. Established by [`frame`].
#[derive(Clone, Copy, Debug, PartialEq)]
struct Frame {
    point: Vec3,
    out: Vec3,
    normal: Vec3,
    curvature: f64,
}

/// The frame of the face of `lane` at the parameter `t` of its edge.
///
/// # Errors
/// [`ExtendError::SurfaceEnds`] with [`DomainLimit::Pole`] where the surface of the face has no tangent plane there.
fn frame(lane: LaneRef<'_>, t: f64) -> Result<Frame, ExtendError> {
    let face = lane.face();
    let pole = ExtendError::SurfaceEnds(face.id(), DomainLimit::Pole);
    let uv = lane.pcurve().eval(t);
    let d = face.surface().derivatives(uv.x, uv.y, 2);
    let forms = d.fundamental_forms().ok_or(pole)?;
    let out = (-lane.inward(t)).normalized().ok_or(pole)?;
    let across = d.parameters_of(out).ok_or(pole)?;
    // The forms are those of S_u × S_v, which the normal of the face is for `Outward` and against for `Inward`.
    Ok(Frame {
        point: lane.edge().curve().eval(t),
        out,
        normal: OrientedLaneRef::normal(lane, t),
        curvature: face.facing().normal_sign() * forms.normal_curvature(across),
    })
}

/// The control points of the section of `shape` with the leg `leg` at `frame` (see the module): two for Linear, four
/// for Soft.
fn section(shape: BesideShape, frame: &Frame, leg: f64) -> Vec<Vec3> {
    let (p, out, n) = (frame.point, frame.out, frame.normal);
    match shape {
        BesideShape::Linear => vec![p, p + out * leg],
        BesideShape::Soft => {
            let h = SOFT_RISE * frame.curvature * leg * leg;
            vec![
                p,
                p + out * leg,
                p + out * (2.0 * leg) + n * h,
                p + out * (3.0 * leg) + n * (2.0 * h),
            ]
        }
    }
}

/// The arc length of the section of `shape` with the leg `leg` at `frame`.
///
/// # Errors
/// [`SolveError`] where the quadrature of the length does not converge.
fn section_length(shape: BesideShape, frame: &Frame, leg: f64) -> Result<f64, SolveError> {
    match shape {
        BesideShape::Linear => Ok(leg),
        BesideShape::Soft => Nurbs::bezier(section(shape, frame, leg))
            .map_err(|_| SolveError::Singular)?
            .length(0.0, 1.0),
    }
}

/// The end of the section of `shape` at `frame` as a polynomial of its leg, the coefficients of its powers: P + a ·
/// out for Linear, P + 3a · out + 3κa² · n for Soft (the last control point of the Bézier).
fn end_curve(shape: BesideShape, frame: &Frame) -> Vec<Vec3> {
    match shape {
        BesideShape::Linear => vec![frame.point, frame.out],
        BesideShape::Soft => vec![
            frame.point,
            frame.out * SOFT_STRAIGHT_RATE,
            frame.normal * (2.0 * SOFT_RISE * frame.curvature),
        ],
    }
}

/// The leg of the section of `shape` at `frame` of the length `length`, for the chosen edge `edge`.
///
/// # Errors
/// [`ExtendError::TargetNotReached`] with `edge` where the end of the section does not reach the plane ahead of the
/// edge within [`PLANE_REACH`], or the edge lies on the plane; [`ExtendError::NotConverged`] with `face` where the
/// leg of a soft length cannot be found.
fn leg(
    shape: BesideShape,
    frame: &Frame,
    length: &SectionLength,
    edge: EdgeId,
    face: FaceId,
) -> Result<f64, ExtendError> {
    match length {
        SectionLength::Distance(distance) => match shape {
            BesideShape::Linear => Ok(*distance),
            BesideShape::Soft => {
                // The arc of the leg a is at least its chord, 3a and more, and goes to 0 with a: the leg of a length
                // L lies in (0, L / 3].
                // The slope is taken as the length per leg, the slope of a straight section (three); the bracket holds
                // the root where it is not the slope of a curved one.
                let of = |a: f64| match compare_exact(a, 0.0, "the lower end of the bracket, passed as 0") {
                    // A section of no leg is a point, of no length.
                    Ordering::Equal => (-distance, SOFT_STRAIGHT_RATE),
                    Ordering::Less | Ordering::Greater => match section_length(shape, frame, a) {
                        Ok(l) => (l - distance, l / a),
                        Err(_) => (f64::NAN, 0.0),
                    },
                };
                // A section that does not curve (a flat face beside the edge) is straight, three times its leg long:
                // its root is the upper end, where the length is the distance within the accuracy of the fit, the
                // size of a length the root search counts as zero; otherwise f changes its sign over the bracket.
                let upper = distance / 3.0;
                match classify(of(upper).0, FIT_ACCURACY) {
                    Comparison::Within => Ok(upper),
                    Comparison::Less | Comparison::Greater => {
                        Roots::find_in(of, 0.0, upper, FIT_ACCURACY).map_err(|_| ExtendError::NotConverged(face))
                    }
                }
            }
        },
        SectionLength::UpToPlane(plane) => {
            let (origin, z) = (plane.frame().origin(), plane.frame().z());
            let mut power: Vec<f64> = end_curve(shape, frame).iter().map(|c| c.dot(z)).collect();
            power[0] -= origin.dot(z);
            let not_reached = ExtendError::TargetNotReached(edge);
            match classify(power[0], LINEAR_RESOLUTION) {
                Comparison::Within => return Err(not_reached),
                Comparison::Less | Comparison::Greater => {}
            }
            // The end moves at least as fast as along `out` (three times for Soft): a leg beyond the reach divided by
            // that rate leaves the model space.
            let rate = end_curve(shape, frame)[1].length();
            // The first crossing ahead: the end lies off the plane at the leg 0, so no root is 0.
            let roots = Polynomial::new(&power, 0.0, PLANE_REACH / rate).real_roots();
            roots.first().copied().ok_or(not_reached)
        }
    }
}

/// A chosen edge with the surface of its sections, before the world changes.
struct Planned {
    edge: EdgeId,
    /// The face of the edge.
    face: FaceId,
    /// The direction of the lane of that face along the edge.
    direction: Direction,
    /// Whether the curve of the edge repeats over its range: the new face closes around in t, without sides.
    closed: bool,
    /// The range of the edge, the range of t of the surface.
    range: (f64, f64),
    surface: Surface,
    /// The largest deviation of the surface from the sections measured by its fit.
    deviation: f64,
    /// The control points of the sections at the start and at the end of the edge.
    ends: [Vec<Vec3>; 2],
}

/// The section of `shape` of the length `length` at the parameter `t` of the edge of `lane`, as its control points.
///
/// # Errors
/// Those of [`frame`] and [`leg`].
fn section_at(lane: LaneRef<'_>, shape: BesideShape, length: &SectionLength, t: f64) -> Result<Vec<Vec3>, ExtendError> {
    let frame = frame(lane, t)?;
    let leg = leg(shape, &frame, length, lane.edge().id(), lane.face().id())?;
    Ok(section(shape, &frame, leg))
}

/// Whether `end`, a point of the plane perpendicular to `curve` at its parameter `t`, reaches the axis about which the
/// curve turns there or lies beyond it: the line through the centre of the curvature circle, perpendicular to its
/// plane. Points that keep their place in that plane while it moves along the curve stand still on the axis and run
/// back beyond it.
///
/// With C the point of the curve and K its curvature vector, the point P moves along the curve by 1 − (P − C) · K per
/// unit of its length. The distance (P − C) · K / |K| of P from the curve towards the axis is compared with the radius
/// 1 / |K| of the curvature circle within the linear resolution. `false` where the curve does not turn.
fn reaches_axis_of_curvature(curve: &Curve, t: f64, end: Vec3) -> bool {
    let d = curve.derivatives(t, 2);
    let Some(bend) = d.curvature() else {
        return false;
    };
    let Some(towards) = bend.normalized() else {
        return false;
    };
    match compare_with_tolerance((end - d.at(0)).dot(towards), 1.0 / bend.length(), LINEAR_RESOLUTION) {
        Comparison::Less => false,
        Comparison::Within | Comparison::Greater => true,
    }
}

/// The surface of the sections of `shape` of the length `length` along the chosen edge `edge` of `world`.
///
/// # Errors
/// [`ExtendError::NotBoundary`] for an edge without exactly one face; [`ExtendError::CornerNotBuilt`] with its vertex
/// for an edge that closes at a vertex without its curve repeating there; those of [`section_at`];
/// [`ExtendError::CrossesItself`] with its face where the surface cannot be fitted because the sections reach the axis
/// about which the edge turns ([`reaches_axis_of_curvature`]), [`ExtendError::NotConverged`] where it cannot be fitted
/// otherwise.
fn planned(world: &World, edge: EdgeId, shape: BesideShape, length: &SectionLength) -> Result<Planned, ExtendError> {
    let e = world.edge(edge);
    let mut lanes = e.lanes();
    let (Some(lane), None) = (lanes.next(), lanes.next()) else {
        return Err(ExtendError::NotBoundary(edge));
    };
    let face = lane.face().id();
    let closed = e.is_closed() || e.is_ring();
    if closed && !e.repeats_over_range() {
        let vertex = e
            .start()
            .expect("a closed edge whose curve does not repeat has a vertex")
            .id();
        return Err(ExtendError::CornerNotBuilt(vertex));
    }
    let range = (e.t0(), e.t1());
    let ends = [
        section_at(lane, shape, length, range.0)?,
        section_at(lane, shape, length, range.1)?,
    ];
    // The sections by their parameter, each computed once over the rounds of the fit; the first failure of one.
    let known: RefCell<BTreeMap<u64, Vec<Vec3>>> = RefCell::new(BTreeMap::new());
    let failure: Cell<Option<ExtendError>> = Cell::new(None);
    let exact = |t: f64, s: f64| -> Result<Vec3, SolveError> {
        let key = t.to_bits();
        let points = match known.borrow().get(&key) {
            Some(points) => points.clone(),
            None => Vec::new(),
        };
        let points = if points.is_empty() {
            match section_at(lane, shape, length, t) {
                Ok(points) => {
                    known.borrow_mut().insert(key, points.clone());
                    points
                }
                Err(error) => {
                    failure.set(Some(error));
                    return Err(SolveError::Singular);
                }
            }
        } else {
            points
        };
        Ok(Nurbs::bezier(points).map_err(|_| SolveError::Singular)?.eval(s))
    };
    let spans = e.curve().spans(range.0, range.1);
    let fitted = NurbsSurface::fit_over_spans(spans, vec![0.0, 1.0], [closed, false], FIT_ACCURACY, exact);
    let (surface, deviation) = fitted.map_err(|_| {
        // A surface whose rows turn back between the edge and the far ends of the sections is not regular where they
        // turn: no fit of it converges.
        let turns_back = || {
            known.borrow().iter().any(|(t, section)| {
                let end = section[section.len() - 1];
                reaches_axis_of_curvature(e.curve(), f64::from_bits(*t), end)
            })
        };
        failure.get().unwrap_or_else(|| {
            if turns_back() {
                ExtendError::CrossesItself(face)
            } else {
                ExtendError::NotConverged(face)
            }
        })
    })?;
    Ok(Planned {
        edge,
        face,
        direction: lane.direction(),
        closed,
        range,
        surface: Surface::Nurbs(Arc::new(surface)),
        deviation,
        ends,
    })
}

/// See [`crate::OperationsWorld::extend_beside`].
pub(crate) fn extend_beside(
    world: &mut World,
    edges: &[EdgeId],
    shape: BesideShape,
    length: &SectionLength,
    mut name: impl FnMut(EdgeId) -> Name,
) -> Result<Beside, ExtendError> {
    assert!(!edges.is_empty(), "an extension beside edges has at least one edge");
    if let SectionLength::Distance(distance) = length {
        assert!(
            compare_exact(*distance, 0.0, "a distance as given, checked as the precondition") == Ordering::Greater
                && distance.is_finite(),
            "the sections of an extension have a positive length, got {distance}"
        );
    }
    let mut chosen: Vec<EdgeId> = Vec::new();
    for &e in edges {
        if !chosen.contains(&e) {
            chosen.push(e);
        }
    }
    let plans = chosen
        .iter()
        .map(|&e| planned(world, e, shape, length))
        .collect::<Result<Vec<_>, _>>()?;
    let shared = corners(world, &plans)?;
    let before = world.clone();
    let faces = built(world, &plans, &shared, &mut name);
    if let Some(k) = faces.iter().position(|&face| !world.check_faces(&[face]).is_empty()) {
        *world = before;
        return Err(ExtendError::CrossesItself(plans[k].face));
    }
    Ok(Beside { faces })
}

/// Per vertex where two chosen edges end with the same section there, within the tolerance of the vertex, the distance
/// of their sections: their new faces share the side there.
///
/// # Errors
/// [`ExtendError::CornerNotBuilt`] with a vertex where more than two chosen edges end, or two whose sections differ.
fn corners(world: &World, plans: &[Planned]) -> Result<BTreeMap<VertexId, f64>, ExtendError> {
    // Per vertex the sections of the chosen edges that end there.
    let mut at: BTreeMap<VertexId, Vec<&[Vec3]>> = BTreeMap::new();
    for plan in plans.iter().filter(|p| !p.closed) {
        let e = world.edge(plan.edge);
        for (k, vertex) in [e.start(), e.end()].into_iter().enumerate() {
            let vertex = vertex.expect("an edge that does not close has two vertices").id();
            at.entry(vertex).or_default().push(&plan.ends[k]);
        }
    }
    let mut shared = BTreeMap::new();
    for (vertex, sections) in at {
        match sections[..] {
            [_] => {}
            [a, b] if a.len() == b.len() => {
                let apart = a.iter().zip(b).map(|(p, q)| p.dist(*q)).fold(0.0, larger_tolerance);
                match compare_with_tolerance(apart, 0.0, world.vertex(vertex).tolerance()) {
                    Comparison::Less | Comparison::Within => {
                        shared.insert(vertex, apart);
                    }
                    Comparison::Greater => return Err(ExtendError::CornerNotBuilt(vertex)),
                }
            }
            _ => return Err(ExtendError::CornerNotBuilt(vertex)),
        }
    }
    Ok(shared)
}

/// The side of a new face at an end of its edge that the face of another chosen edge shares, with its far vertex.
#[derive(Clone, Copy)]
struct Side {
    edge: EdgeId,
    far: VertexId,
    /// The deviation of the surface of the face that made the side from its sections.
    deviation: f64,
}

/// The curve in the parameter plane of a lane on a new face: the line through `origin` along `direction`.
fn line(origin: Vec2, direction: Vec2) -> PCurve {
    PCurve::Line2(Line2::new(origin, direction))
}

/// Builds the new face of every plan into the body of its edge (see the module), a shared side once; the faces in the
/// order of the plans.
///
/// # Cost
/// Per plan a face, its far edge and, for an edge with ends, up to two sides and two vertices.
fn built(
    world: &mut World,
    plans: &[Planned],
    shared: &BTreeMap<VertexId, f64>,
    name: &mut impl FnMut(EdgeId) -> Name,
) -> Vec<FaceId> {
    let mut sides: BTreeMap<VertexId, Side> = BTreeMap::new();
    let mut faces = Vec::with_capacity(plans.len());
    for plan in plans {
        let surface = &plan.surface;
        let (t0, t1) = plan.range;
        // The new lane on the chosen edge runs against the lane of its face, so that the sheet stays oriented. Along
        // the edge, its face lies left of it in (u, v) and faces as S_u × S_v: S_u runs along the edge and S_v away
        // from the face.
        let along = plan.direction == Direction::Against;
        let facing = if along { Facing::Outward } else { Facing::Inward };
        let edge = world.edge(plan.edge);
        let ends = [edge.start().map(|v| v.id()), edge.end().map(|v| v.id())];
        let tol = larger_tolerance(edge.tolerance(), plan.deviation);
        world.edge_mut(plan.edge).set_tol(tol);
        let base = LaneSpec {
            edge: plan.edge,
            direction: if along { Direction::Along } else { Direction::Against },
            pcurve: line(Vec2::ZERO, Vec2::new(1.0, 0.0)),
        };
        let far_curve = surface
            .parameter_line(ParameterAxis::U, 1.0)
            .expect("a NURBS surface has its parameter lines");
        let top = |edge: EdgeId, direction: Direction| LaneSpec {
            edge,
            direction,
            pcurve: line(Vec2::new(0.0, 1.0), Vec2::new(1.0, 0.0)),
        };
        let shell = world.face(plan.face).shell().id();
        let loops = if plan.closed {
            let far = world.add_edge(far_curve, t0, t1, None, None, None, None);
            let far = top(far, if along { Direction::Against } else { Direction::Along });
            vec![LoopSpec { lanes: vec![base] }, LoopSpec { lanes: vec![far] }]
        } else {
            // The side at the end k of the edge (0 at t0, 1 at t1), up from the edge, and its far vertex.
            let mut side = |k: usize, world: &mut World| -> Side {
                let vertex = ends[k].expect("an edge that does not close has two vertices");
                if let Some(&side) = sides.get(&vertex) {
                    // The side lies on the surface that made it, within its deviation of its section, which lies within
                    // `shared` of the section of this face, within the deviation of this surface of its own.
                    let apart = side.deviation + shared[&vertex] + plan.deviation;
                    let tol = larger_tolerance(world.edge(side.edge).tolerance(), apart);
                    world.edge_mut(side.edge).set_tol(tol);
                    world.vertex_mut(side.far).raise_tol(apart);
                    return side;
                }
                world.vertex_mut(vertex).raise_tol(plan.deviation);
                let t = [t0, t1][k];
                let far = world.add_vertex(surface.eval(t, 1.0), None, None);
                let curve = surface
                    .parameter_line(ParameterAxis::V, t)
                    .expect("a NURBS surface has its parameter lines");
                let edge = world.add_edge(curve, 0.0, 1.0, Some(vertex), Some(far), None, None);
                let side = Side {
                    edge,
                    far,
                    deviation: plan.deviation,
                };
                if shared.contains_key(&vertex) {
                    sides.insert(vertex, side);
                }
                side
            };
            let start = side(0, world);
            let end = side(1, world);
            let far = world.add_edge(far_curve, t0, t1, Some(start.far), Some(end.far), None, None);
            let up = |k: usize, side: Side, direction: Direction| LaneSpec {
                edge: side.edge,
                direction,
                pcurve: line(Vec2::new([t0, t1][k], 0.0), Vec2::new(0.0, 1.0)),
            };
            // Counterclockwise in (u, v) where the base runs along t: up the side at t1, back along the top, down the
            // side at t0; clockwise the other way round.
            let lanes = if along {
                vec![
                    base,
                    up(1, end, Direction::Along),
                    top(far, Direction::Against),
                    up(0, start, Direction::Against),
                ]
            } else {
                vec![
                    base,
                    up(0, start, Direction::Along),
                    top(far, Direction::Along),
                    up(1, end, Direction::Against),
                ]
            };
            vec![LoopSpec { lanes }]
        };
        faces.push(world.add_face(shell, surface.clone(), facing, name(plan.edge), None, loops));
    }
    faces
}
