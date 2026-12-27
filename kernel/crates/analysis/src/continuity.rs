//! The continuity of faces across their edges, G0 to G3, sampled along each edge and judged against tolerances: for an
//! application that shows where two faces join smoothly enough.
//!
//! Per sample at the parameter t of the edge, with the lanes a and b of its two faces, each with the derivatives its
//! face has on its own side of the edge ([`OrientedLaneRef::own_derivatives`]):
//!
//! - **G0**, the gap: the distance between the points of both lanes on their surfaces at t.
//! - **G1**, the angle between the normals of both faces at t.
//! - **G2**, the normal curvature of each face across the edge (in its tangent plane, perpendicular to the edge),
//!   signed by its normal; judged by |κa − κb| / max(|κa|, |κb|, [`CONTINUITY_CURVATURE_FLOOR`]).
//! - **G3**, the rate of that curvature stepping into each face along the geodesic across the edge
//!   ([`pm_geometry::SurfaceDerivatives::normal_curvature_rate`], from the third derivatives); a path across the edge
//!   runs out of one face into the other, so the rates of a G3 joint add to 0, judged by |ra + rb| / max(|ra|, |rb|,
//!   [`CONTINUITY_RATE_FLOOR`]).
//!
//! A sample is judged level by level from G0 up to the required one: the first level whose value exceeds its
//! tolerance decides, a warning up to [`CONTINUITY_WARN_FACTOR`] times the tolerance, a failure beyond. An edge with one
//! face is open, one whose normals part by more than [`CONTINUITY_CORNER_FACTOR`] times the angle tolerance at every
//! sample is a corner; neither is judged.
//!
//! Two sheets that meet without sharing an edge are judged between their open edges ([`OpenJoint`]): each sample of the
//! one against the nearest point of the other, so that G0 is the distance the sheets leave between them.

use std::cmp::Ordering;

use pm_face_algorithms::Convexity;
use pm_face_algorithms::prelude::*;
use pm_geometric_algorithms::prelude::*;
use pm_geometry::{Continuity, CurveEval, MAX_DERIVATIVE_ORDER, PCurveEval, SurfaceEval};
use pm_numerics::{
    Box3, BoxTree, Extremum, SolveError, Transform, Vec3, agrees_to_order_within, atan2, compare_exact, gap_of_order,
    larger_exact, largest_exact, part_bounds,
};
use pm_oriented_geometry::prelude::*;
use pm_topology::{BodyId, EdgeId, EdgeRef, FaceId, LaneRef, World};
use pm_trace::Module;

use pm_trace::map_slots;

use crate::AnalysisEdgeRef;

/// The curvature below which the relative difference of G2 is taken against this instead of the curvatures
/// themselves, in 1/mm: a radius of a metre. Two nearly flat faces differ relatively by much in curvatures nobody sees;
/// beside this floor their difference counts as a share of a curvature that bends a part visibly.
pub const CONTINUITY_CURVATURE_FLOOR: f64 = 1e-3;

/// The rate of curvature below which the relative difference of G3 is taken against this instead, in 1/mm²: a
/// curvature that changes by [`CONTINUITY_CURVATURE_FLOOR`] over a step of 100 mm.
pub const CONTINUITY_RATE_FLOOR: f64 = 1e-5;

/// How far beyond its tolerance a value is a warning rather than a failure: up to three times the tolerance, the
/// band in which a joint is near enough to its aim to be a matter of the tolerance chosen.
pub const CONTINUITY_WARN_FACTOR: f64 = 3.0;

/// How many times the angle tolerance the normals part at every sample of a corner: an edge meant to be sharp, which
/// a judgement of smoothness would only flag. A hundred times the tolerance of G1, 10° for the usual 0.1°.
pub const CONTINUITY_CORNER_FACTOR: f64 = 100.0;

/// The angle within which the normals of the faces of an edge come at some probe for the edge to count among the
/// smooth ones of a whole body: 10°, far beyond what a tolerance of G1 accepts, so that an edge meant to be smooth
/// but badly made is judged and not left out, and far below the angle of a chamfer or of a sharp edge.
pub const CONTINUITY_NEAR_SMOOTH_ANGLE: f64 = std::f64::consts::PI / 18.0;

/// The number of probes along an edge for [`CONTINUITY_NEAR_SMOOTH_ANGLE`]: the ends and seven places between, so
/// that an edge that turns smooth only in its middle (the run-out of a blend) is found.
pub const CONTINUITY_NEAR_SMOOTH_PROBES: usize = 9;

/// How far an open edge may be from another one that it lies along, as a share of its own length: a hundredth. A gap
/// between two sheets that were meant to meet is far smaller, so that it is found and judged; an edge that leaves the
/// other at an angle, or runs beside it as the far side of a strip does, is farther away than that somewhere.
pub const CONTINUITY_BESIDE_SHARE: f64 = 0.01;

/// The width of the bracket at which the refinement of a maximum between two samples stops, as a share of the range
/// of the edge: a millionth, far below the spacing of samples that a user tells apart.
pub const CONTINUITY_REFINEMENT: f64 = 1e-6;

/// The tolerances of the levels.
///
/// Invariant (checked by whoever takes them from a user, a precondition here): every tolerance is above 0 and finite.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ContinuityTolerances {
    /// The largest gap of G0, in mm.
    pub gap: f64,
    /// The largest angle between the normals of G1, in rad.
    pub angle: f64,
    /// The largest relative difference of the curvatures of G2.
    pub curvature: f64,
    /// The largest relative difference of the rates of G3.
    pub rate: f64,
}

impl ContinuityTolerances {
    /// The tolerance of `level`.
    pub fn of(&self, level: Continuity) -> f64 {
        match level {
            Continuity::G0 => self.gap,
            Continuity::G1 => self.angle,
            Continuity::G2 => self.curvature,
            Continuity::G3 => self.rate,
        }
    }
}

/// An order of continuity that the two faces of an edge miss by the kernel's rule
/// ([`crate::AnalysisEdgeRef::missed_continuity`]).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct MissedOrder {
    /// The order, G1 to G3.
    pub order: Continuity,
    /// The largest mismatch over the samples, by which the rule judges: the angle between the normals in rad, the
    /// difference of the normal curvatures across in 1/mm, or the sum of their rates into each face in 1/mm²; infinite
    /// where a surface has no curvature (a pole).
    pub mismatch: f64,
    /// How far the mismatch parts the two faces over the lever of the rule, in mm ([`pm_numerics::gap_of_order`]): the
    /// least tolerance of the edge with which it would not miss the order; infinite as `mismatch`.
    pub gap: f64,
    /// The largest value over the samples as [`ContinuityTolerances`] judge it: the angle in rad, or the relative
    /// difference of the curvatures or of their rates; infinite as `mismatch`.
    pub value: f64,
}

impl MissedOrder {
    /// How two faces of the normal curvatures `a` and `b` in one direction, in 1/mm towards one normal, miss G2 at a
    /// place of their edge, over the lever `lever` in mm.
    ///
    /// # Preconditions
    /// The curvatures and the lever are finite, and the lever is not negative.
    ///
    /// # Examples
    /// ```
    /// use pm_analysis::MissedOrder;
    /// use pm_geometry::Continuity;
    ///
    /// // A cylinder of radius 40 beside a round of radius 1 that bends the other way.
    /// let missed = MissedOrder::of_curvatures(1.0 / 40.0, -1.0, 10.0);
    /// assert_eq!(missed.order, Continuity::G2);
    /// assert!((missed.mismatch - 1.025).abs() < 1e-12);
    /// assert!((missed.value - 1.025).abs() < 1e-12);
    /// assert!((missed.gap - 51.25).abs() < 1e-9);
    /// ```
    pub fn of_curvatures(a: f64, b: f64, lever: f64) -> MissedOrder {
        let order = Continuity::G2;
        let mismatch = (a - b).abs();
        MissedOrder {
            order,
            mismatch,
            gap: gap_of_order(order.order() as u32, mismatch, lever),
            value: relative(mismatch, a, b, CONTINUITY_CURVATURE_FLOOR),
        }
    }

    /// Whether the value is at most the tolerance of its order.
    ///
    /// # Examples
    /// ```
    /// use pm_analysis::{ContinuityTolerances, MissedOrder};
    /// use pm_geometry::Continuity;
    ///
    /// let tolerances = ContinuityTolerances { gap: 0.01, angle: 1e-3, curvature: 0.05, rate: 0.1 };
    /// let missed = MissedOrder { order: Continuity::G1, mismatch: 5e-4, gap: 0.02, value: 5e-4 };
    /// assert!(missed.is_within(&tolerances));
    /// assert!(!MissedOrder { order: Continuity::G2, value: 0.2, ..missed }.is_within(&tolerances));
    /// ```
    pub fn is_within(&self, tolerances: &ContinuityTolerances) -> bool {
        !exceeds(self.value, tolerances.of(self.order))
    }

    /// Whether the edge would still miss the order with the tolerance `tol`.
    ///
    /// # Examples
    /// ```
    /// use pm_analysis::MissedOrder;
    /// use pm_geometry::Continuity;
    ///
    /// let missed = MissedOrder { order: Continuity::G1, mismatch: 5e-6, gap: 5e-4, value: 5e-6 };
    /// assert!(missed.is_missed_with(1e-4) && !missed.is_missed_with(1e-3));
    /// ```
    pub fn is_missed_with(&self, tol: f64) -> bool {
        compare_exact(
            self.gap,
            tol,
            "the gap a mismatch makes against the tolerance that bounds it: one on the bound holds",
        ) == Ordering::Greater
    }
}

/// The judgement of a sample or an edge, ordered from good to bad.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub enum ContinuityStatus {
    /// Every level up to the required one within its tolerance.
    Ok,
    /// The first level beyond its tolerance by at most [`CONTINUITY_WARN_FACTOR`] times it.
    Warn,
    /// The first level beyond its tolerance by more.
    Fail,
}

/// What an edge is to the judgement.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum EdgeKind {
    /// Two faces join along it: judged.
    Judged,
    /// The normals part beyond [`CONTINUITY_CORNER_FACTOR`] times the angle tolerance everywhere: not judged.
    Corner,
    /// It bounds one face only: not judged, no samples.
    Open,
}

/// A sample of an edge.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ContinuitySample {
    /// The parameter on the edge.
    pub t: f64,
    /// The length of the edge from its start to here, in mm.
    pub along: f64,
    /// The point of the edge.
    pub point: Vec3,
    /// The mean of the normals of both faces, a unit vector: where a plot of the values stands off the edge.
    pub normal: Vec3,
    /// G0: the gap between the faces, in mm.
    pub gap: f64,
    /// G1: the angle between the normals, in rad.
    pub angle: f64,
    /// The normal curvatures across the edge of both faces, signed by their normals, in 1/mm; none where a surface
    /// has none (a pole).
    pub curvatures: Option<[f64; 2]>,
    /// G2: the relative difference of the curvatures.
    pub g2: Option<f64>,
    /// The rates of the curvatures stepping into each face, in 1/mm².
    pub rates: Option<[f64; 2]>,
    /// G3: the relative difference of the rates.
    pub g3: Option<f64>,
    /// The judgement; none on an edge that is not judged.
    pub status: Option<ContinuityStatus>,
}

impl ContinuitySample {
    /// The value of `level`: the gap, the angle, the relative differences; none where it is not computed.
    pub fn value(&self, level: Continuity) -> Option<f64> {
        match level {
            Continuity::G0 => Some(self.gap),
            Continuity::G1 => Some(self.angle),
            Continuity::G2 => self.g2,
            Continuity::G3 => self.g3,
        }
    }
}

/// The worst place of an edge: the sample of the highest judgement and ratio, refined between its neighbours.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Worst {
    /// The parameter, refined.
    pub t: f64,
    /// The point of the edge there.
    pub point: Vec3,
    /// The level that decides there.
    pub level: Continuity,
    /// Its value there.
    pub value: f64,
}

/// The continuity of one edge.
#[derive(Clone, Debug, PartialEq)]
pub struct EdgeContinuity {
    /// The edge.
    pub edge: EdgeId,
    /// The faces of its lanes, in their order; of an edge judged against another one its own and that of the other.
    pub faces: Vec<FaceId>,
    /// The open edge it lies along and is judged against; none where its own faces are judged.
    pub beside: Option<EdgeId>,
    /// What it is to the judgement.
    pub kind: EdgeKind,
    /// The worst judgement of its samples; none unless it is judged.
    pub status: Option<ContinuityStatus>,
    /// Its length, in mm.
    pub length: f64,
    /// The largest value of each level over the samples where every lower level holds, refined between samples;
    /// none where no such sample has the value, or the edge is not judged.
    pub max: [Option<f64>; 4],
    /// The worst place; none unless judged.
    pub worst: Option<Worst>,
    /// The samples, by rising parameter; none on an open edge.
    pub samples: Vec<ContinuitySample>,
}

/// An open edge and the open edge of another face it lies along: every probe of it is within
/// [`CONTINUITY_BESIDE_SHARE`] of its length from the other, which may run on beyond it.
///
/// Invariant: both edges bound exactly one face, and not the same one. Established by
/// [`crate::AnalysisWorld::open_joints`].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct OpenJoint {
    /// The edge.
    pub edge: EdgeId,
    /// The edge it lies along.
    pub beside: EdgeId,
    /// Whether the two faces come within [`CONTINUITY_NEAR_SMOOTH_ANGLE`] of continuing each other at some probe, as
    /// [`crate::AnalysisEdgeRef::joins_near_smoothly`] asks it of the faces of one edge.
    pub near_smooth: bool,
}

/// |`difference`| relative to the larger magnitude of `a` and `b`, at least `floor`.
fn relative(difference: f64, a: f64, b: f64, floor: f64) -> f64 {
    let scale = largest_exact(
        [a.abs(), b.abs()],
        floor,
        "magnitudes and their floor, the largest of which scales a difference; a tie changes nothing",
    );
    difference.abs() / scale
}

/// What the face of a lane gives at a place of it.
struct SideSample {
    /// The point of its surface.
    point: Vec3,
    /// The normal of the face.
    normal: Vec3,
    /// The normal curvature across the lane signed by the normal, and its rate stepping into the face; none where the
    /// surface has none (a pole) and where the sample is taken for lower orders only.
    across: Option<(f64, f64)>,
}

impl SideSample {
    /// The sample of `lane` at the parameter t of its edge for the orders up to `up_to`. Curvatures and rates take the
    /// derivatives of the surface up to the third order: below G2 they are not computed, and none.
    fn at(lane: LaneRef<'_>, t: f64, up_to: Continuity) -> SideSample {
        let uv = lane.pcurve().eval(t);
        SideSample {
            point: lane.face().surface().eval(uv.x, uv.y),
            normal: OrientedLaneRef::normal(lane, t),
            across: match up_to {
                Continuity::G0 | Continuity::G1 => None,
                Continuity::G2 | Continuity::G3 => {
                    // Across the edge in the tangent plane of the derivatives themselves, which stand for the face
                    // beside the place of the curve.
                    let own = lane.own_derivatives(t, MAX_DERIVATIVE_ORDER);
                    own.normal().and_then(|n| {
                        let across = n.cross(own.image(lane.uv_tangent(t))).normalized()?;
                        own.normal_curvature_rate(n * lane.face().facing().normal_sign(), across)
                    })
                }
            },
        }
    }

    /// The same side seen from behind: its normal and what is signed by it turned over.
    fn turned_over(self) -> SideSample {
        SideSample {
            normal: -self.normal,
            across: self.across.map(|(curvature, rate)| (-curvature, -rate)),
            ..self
        }
    }
}

/// The values of one sample at t for the orders up to `up_to` ([`SideSample::at`]), without its judgement and its place
/// along the edge.
fn measure(edge: EdgeRef<'_>, lanes: [LaneRef<'_>; 2], t: f64, up_to: Continuity) -> ContinuitySample {
    between(t, edge.point(t), lanes.map(|lane| SideSample::at(lane, t, up_to)))
}

/// The values of a sample at the parameter t and the point `point` of an edge from what its two sides give there,
/// without its judgement and its place along the edge.
fn between(t: f64, point: Vec3, [a, b]: [SideSample; 2]) -> ContinuitySample {
    let (pa, na, ja) = (a.point, a.normal, a.across);
    let (pb, nb, jb) = (b.point, b.normal, b.across);
    let (curvatures, rates) = match (ja, jb) {
        (Some((ka, ra)), Some((kb, rb))) => (Some([ka, kb]), Some([ra, rb])),
        _ => (None, None),
    };
    ContinuitySample {
        t,
        along: 0.0,
        point,
        normal: (na + nb).normalized().unwrap_or(na),
        gap: pa.dist(pb),
        angle: atan2(na.cross(nb).length(), na.dot(nb)),
        curvatures,
        g2: curvatures.map(|[ka, kb]| relative(ka - kb, ka, kb, CONTINUITY_CURVATURE_FLOOR)),
        rates,
        g3: rates.map(|[ra, rb]| relative(ra + rb, ra, rb, CONTINUITY_RATE_FLOOR)),
        status: None,
    }
}

/// True if `value` exceeds `tolerance`.
fn exceeds(value: f64, tolerance: f64) -> bool {
    compare_exact(
        value,
        tolerance,
        "a measured value against the tolerance a user chose for it: the tolerance is the bound of the judgement, \
         and a value on it holds",
    ) == Ordering::Greater
}

/// The judgement of `sample` up to `required` and the level that decides it with the ratio of its value to its
/// tolerance: the first level beyond its tolerance; where none is, the level of the largest ratio. A level without a
/// value (no curvature at a pole) is not judged.
fn judge(
    sample: &ContinuitySample,
    required: Continuity,
    tolerances: &ContinuityTolerances,
) -> (ContinuityStatus, Continuity, f64) {
    let mut largest = (Continuity::G0, 0.0);
    for level in Continuity::ALL.into_iter().filter(|l| *l <= required) {
        let Some(value) = sample.value(level) else {
            continue;
        };
        let tolerance = tolerances.of(level);
        let ratio = value / tolerance;
        if exceeds(value, tolerance) {
            let status = if exceeds(value, tolerance * CONTINUITY_WARN_FACTOR) {
                ContinuityStatus::Fail
            } else {
                ContinuityStatus::Warn
            };
            return (status, level, ratio);
        }
        if compare_exact(
            ratio,
            largest.1,
            "ratios of values to tolerances; a tie keeps the lower level",
        ) == Ordering::Greater
        {
            largest = (level, ratio);
        }
    }
    (ContinuityStatus::Ok, largest.0, largest.1)
}

/// The place `k` of `segments` + 1 at equal steps of the parameter of an edge, its ends among them.
fn place(edge: EdgeRef<'_>, segments: usize, k: usize) -> f64 {
    edge.t0() + (edge.t1() - edge.t0()) * k as f64 / segments as f64
}

/// The samples `at_parameter` gives of an edge at `segments` + 1 places at equal steps of its parameter, its ends among
/// them, with their arc lengths from the start; not judged.
fn sampled(
    edge: EdgeRef<'_>,
    at_parameter: impl Fn(f64) -> ContinuitySample,
    segments: usize,
) -> Result<Vec<ContinuitySample>, SolveError> {
    let at = |k: usize| place(edge, segments, k);
    let mut samples = Vec::with_capacity(segments + 1);
    let mut along = 0.0;
    for k in 0..=segments {
        let t = at(k);
        if k > 0 {
            along += edge.curve().length(at(k - 1), t)?;
        }
        samples.push(ContinuitySample {
            along,
            ..at_parameter(t)
        });
    }
    Ok(samples)
}

/// The mismatch of `level` at a sample by the kernel's rule of continuity: the angle between the normals (G1), the
/// difference of the normal curvatures across (G2, 1/mm), the sum of the rates of curvature into each face (G3,
/// 1/mm²: a path across runs out of one face into the other); infinite for G2 and G3 at a sample without curvatures
/// (a pole), 0 for G0, whose gap the tolerance of the edge judges.
fn mismatch(sample: &ContinuitySample, level: Continuity) -> f64 {
    match level {
        Continuity::G0 => 0.0,
        Continuity::G1 => sample.angle,
        Continuity::G2 => sample.curvatures.map_or(f64::INFINITY, |[a, b]| (a - b).abs()),
        Continuity::G3 => sample.rates.map_or(f64::INFINITY, |[a, b]| (a + b).abs()),
    }
}

/// How far two faces are from continuing each other along an edge: per level the largest mismatch over its samples, in
/// the units of [`crate::AnalysisEdgeRef::missed_continuity`].
///
/// Invariant: no value is negative or NaN; the curvature and its rate, and their relative differences, are infinite where
/// a sample has none (a pole). Established by the measures that make it.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct JointMismatch {
    /// G0: the gap between the faces, in mm.
    pub gap: f64,
    /// G1: the angle between the normals, in rad.
    pub angle: f64,
    /// G2: the difference of the normal curvatures across, in 1/mm.
    pub curvature: f64,
    /// G3: the sum of the rates of the curvature into each face, in 1/mm².
    pub rate: f64,
    /// The relative difference of the curvatures, as [`ContinuityTolerances`] judge it.
    pub relative_curvature: f64,
    /// The relative difference of the rates of the curvature, as [`ContinuityTolerances`] judge it.
    pub relative_rate: f64,
    /// The extent of the two faces, over which a mismatch parts them: the diagonal of their common box, in mm.
    pub lever: f64,
}

impl JointMismatch {
    /// The largest mismatches of `samples` over `lever`.
    fn of_samples(samples: &[ContinuitySample], lever: f64) -> JointMismatch {
        let largest = |of: &dyn Fn(&ContinuitySample) -> f64| {
            largest_exact(
                samples.iter().map(of),
                0.0,
                "mismatches of one edge, the largest decides",
            )
        };
        let worst = |level: Continuity| largest(&|sample| mismatch(sample, level));
        let relative = |level: Continuity| largest(&|sample| sample.value(level).unwrap_or(f64::INFINITY));
        JointMismatch {
            gap: largest(&|sample| sample.gap),
            angle: worst(Continuity::G1),
            curvature: worst(Continuity::G2),
            rate: worst(Continuity::G3),
            relative_curvature: relative(Continuity::G2),
            relative_rate: relative(Continuity::G3),
            lever,
        }
    }

    /// The mismatch of `level`.
    pub fn of(&self, level: Continuity) -> f64 {
        match level {
            Continuity::G0 => self.gap,
            Continuity::G1 => self.angle,
            Continuity::G2 => self.curvature,
            Continuity::G3 => self.rate,
        }
    }

    /// The value of `level` as [`ContinuityTolerances`] judge it: the gap in mm, the angle in rad, or the relative
    /// difference of the curvatures or of their rates.
    pub fn value(&self, level: Continuity) -> f64 {
        match level {
            Continuity::G0 => self.gap,
            Continuity::G1 => self.angle,
            Continuity::G2 => self.relative_curvature,
            Continuity::G3 => self.relative_rate,
        }
    }

    /// The orders from G1 up to `required` missed by the kernel's rule for an edge of the tolerance `tol`
    /// ([`crate::AnalysisEdgeRef::missed_continuity`]), the lowest first; empty where all hold.
    ///
    /// # Preconditions
    /// `tol` is finite and not negative.
    ///
    /// # Examples
    /// ```
    /// use pm_analysis::JointMismatch;
    /// use pm_geometry::Continuity;
    ///
    /// // A kink of a thousandth over 100 mm parts the faces by a tenth of a millimetre.
    /// let joint = JointMismatch {
    ///     gap: 0.0,
    ///     angle: 1e-3,
    ///     curvature: 0.0,
    ///     rate: 0.0,
    ///     relative_curvature: 0.0,
    ///     relative_rate: 0.0,
    ///     lever: 100.0,
    /// };
    /// let missed = joint.missed(Continuity::G2, 1e-3);
    /// assert_eq!((missed.len(), missed[0].order, missed[0].mismatch), (1, Continuity::G1, 1e-3));
    /// assert!(joint.missed(Continuity::G2, 0.2).is_empty());
    /// ```
    pub fn missed(&self, required: Continuity, tol: f64) -> Vec<MissedOrder> {
        Continuity::ALL
            .into_iter()
            .filter(|level| (1..=required.order()).contains(&level.order()))
            .filter_map(|level| {
                let worst = self.of(level);
                let order = u32::try_from(level.order()).expect("an order of continuity is at most 3");
                (!agrees_to_order_within(order, worst, self.lever, tol)).then(|| MissedOrder {
                    order: level,
                    mismatch: worst,
                    gap: gap_of_order(order, worst, self.lever),
                    value: self.value(level),
                })
            })
            .collect()
    }
}

/// How far the two faces of `edge` are from continuing each other for the orders up to `up_to`, at `segments` + 1 places
/// at equal steps of its parameter, its ends among them; the curvatures and their rates of a lower order than G2 are not
/// measured and infinite. None for an edge without exactly two lanes.
fn mismatch_up_to(edge: EdgeRef<'_>, segments: usize, up_to: Continuity) -> Option<JointMismatch> {
    assert!(segments >= 1, "an edge is sampled in at least one segment");
    let mut lanes = edge.lanes();
    let (Some(a), Some(b), None) = (lanes.next(), lanes.next(), lanes.next()) else {
        return None;
    };
    let samples: Vec<ContinuitySample> = (0..=segments)
        .map(|k| measure(edge, [a, b], place(edge, segments, k), up_to))
        .collect();
    Some(JointMismatch::of_samples(&samples, lever_of([a, b])))
}

/// See [`crate::AnalysisEdgeRef::joint_mismatch`].
pub(crate) fn joint_mismatch(edge: EdgeRef<'_>, segments: usize) -> Option<JointMismatch> {
    mismatch_up_to(edge, segments, Continuity::G3)
}

/// The diagonal of the common box of the faces of two lanes.
fn lever_of([a, b]: [LaneRef<'_>; 2]) -> f64 {
    a.face().space_box().union(&b.face().space_box()).diagonal()
}

/// The sample of the open edge of `lane` at t against the edge of `target`, at the point of it nearest to the edge at t.
/// Where both lanes run in the same sense the faces face opposite ways, and the target is seen from behind.
fn against(lane: LaneRef<'_>, target: LaneRef<'_>, t: f64) -> ContinuitySample {
    let (edge, beside) = (lane.edge(), target.edge());
    let point = edge.point(t);
    let (nearest, _) = beside.curve().project(point, beside.t0(), beside.t1());
    let other = SideSample::at(target, nearest, Continuity::G3);
    let runs = OrientedLaneRef::tangent(lane, t).dot(OrientedLaneRef::tangent(target, nearest));
    let other = match compare_exact(
        runs,
        0.0,
        "the sense of two edges that run beside each other, far from across",
    ) {
        Ordering::Greater => other.turned_over(),
        Ordering::Less | Ordering::Equal => other,
    };
    between(t, point, [SideSample::at(lane, t, Continuity::G3), other])
}

/// See [`crate::AnalysisLaneRef::joint_mismatch_to`].
pub(crate) fn joint_mismatch_to(lane: LaneRef<'_>, target: LaneRef<'_>, segments: usize) -> JointMismatch {
    assert!(segments >= 1, "an edge is sampled in at least one segment");
    let edge = lane.edge();
    let samples: Vec<ContinuitySample> = part_bounds(edge.t0(), edge.t1(), segments)
        .map(|t| against(lane, target, t))
        .collect();
    JointMismatch::of_samples(&samples, lever_of([lane, target]))
}

/// See [`crate::AnalysisEdgeRef::missed_continuity`].
pub(crate) fn missed_continuity(edge: EdgeRef<'_>, required: Continuity, segments: usize) -> Vec<MissedOrder> {
    mismatch_up_to(edge, segments, required)
        .map(|joint| joint.missed(required, edge.tolerance()))
        .unwrap_or_default()
}

/// The continuity of one edge: see [`crate::AnalysisWorld::continuity`].
fn edge_continuity(
    edge: EdgeRef<'_>,
    required: Continuity,
    tolerances: &ContinuityTolerances,
    segments: usize,
) -> Result<EdgeContinuity, SolveError> {
    let mut lanes = edge.lanes();
    let (Some(a), Some(b), None) = (lanes.next(), lanes.next(), lanes.next()) else {
        return Ok(EdgeContinuity {
            edge: edge.id(),
            faces: edge.lanes().map(|l| l.face().id()).collect(),
            beside: None,
            kind: EdgeKind::Open,
            status: None,
            length: edge.curve().length(edge.t0(), edge.t1())?,
            max: [None; 4],
            worst: None,
            samples: Vec::new(),
        });
    };
    let sides = Sides {
        edge,
        faces: [a, b].map(|lane| lane.face().id()),
        beside: None,
    };
    judged(
        &sides,
        |t| measure(edge, [a, b], t, Continuity::G3),
        required,
        tolerances,
        segments,
    )
}

/// The one lane of an open edge; none for an edge of no or several faces.
fn only_lane(edge: EdgeRef<'_>) -> Option<LaneRef<'_>> {
    let mut lanes = edge.lanes();
    match (lanes.next(), lanes.next()) {
        (Some(lane), None) => Some(lane),
        _ => None,
    }
}

/// The lanes of the two edges of `joint`.
///
/// # Preconditions
/// Both edges bound exactly one face.
fn lanes_of(world: &World, joint: OpenJoint) -> [LaneRef<'_>; 2] {
    [joint.edge, joint.beside]
        .map(|e| only_lane(world.edge(e)).unwrap_or_else(|| panic!("the edge {e:?} of an open joint bounds one face")))
}

/// The continuity between the faces of two open edges: see [`crate::AnalysisWorld::continuity_beside`].
fn beside_continuity(
    [lane, target]: [LaneRef<'_>; 2],
    required: Continuity,
    tolerances: &ContinuityTolerances,
    segments: usize,
) -> Result<EdgeContinuity, SolveError> {
    let sides = Sides {
        edge: lane.edge(),
        faces: [lane, target].map(|lane| lane.face().id()),
        beside: Some(target.edge().id()),
    };
    judged(&sides, |t| against(lane, target, t), required, tolerances, segments)
}

/// What is judged along an edge: the edge, the two faces, and the edge the second one bounds where it is another.
struct Sides<'w> {
    edge: EdgeRef<'w>,
    faces: [FaceId; 2],
    beside: Option<EdgeId>,
}

/// The continuity of the two faces of `sides` along their edge, `at_parameter` giving the sample at a parameter of it.
fn judged(
    sides: &Sides<'_>,
    at_parameter: impl Fn(f64) -> ContinuitySample,
    required: Continuity,
    tolerances: &ContinuityTolerances,
    segments: usize,
) -> Result<EdgeContinuity, SolveError> {
    let (edge, faces, beside) = (sides.edge, sides.faces.to_vec(), sides.beside);
    let length = edge.curve().length(edge.t0(), edge.t1())?;
    let (t0, t1) = (edge.t0(), edge.t1());
    let at = |k: usize| place(edge, segments, k);
    let mut samples = sampled(edge, &at_parameter, segments)?;
    let corner = samples
        .iter()
        .all(|s| exceeds(s.angle, tolerances.angle * CONTINUITY_CORNER_FACTOR));
    if corner {
        return Ok(EdgeContinuity {
            edge: edge.id(),
            faces,
            beside,
            kind: EdgeKind::Corner,
            status: None,
            length,
            max: [None; 4],
            worst: None,
            samples,
        });
    }
    let judged: Vec<(ContinuityStatus, Continuity, f64)> =
        samples.iter().map(|s| judge(s, required, tolerances)).collect();
    for (sample, (status, _, _)) in samples.iter_mut().zip(&judged) {
        sample.status = Some(*status);
    }
    let refinement = (t1 - t0) * CONTINUITY_REFINEMENT;
    // The bracket of the neighbours of sample k.
    let around = |k: usize| (at(k.saturating_sub(1)), at((k + 1).min(segments)));
    let value_at = |level: Continuity, t: f64| at_parameter(t).value(level).unwrap_or(0.0);
    let mut max = [None; 4];
    for level in Continuity::ALL {
        // The samples where every lower level holds.
        let holding = samples.iter().enumerate().filter(|(_, s)| {
            Continuity::ALL
                .into_iter()
                .filter(|l| *l < level)
                .all(|l| s.value(l).is_none_or(|v| !exceeds(v, tolerances.of(l))))
        });
        let best = holding.filter_map(|(k, s)| s.value(level).map(|v| (k, v))).fold(
            None,
            |best: Option<(usize, f64)>, (k, v)| match best {
                Some((_, b))
                    if compare_exact(v, b, "values of one level; a tie keeps the first") != Ordering::Greater =>
                {
                    best
                }
                _ => Some((k, v)),
            },
        );
        max[level.order()] = best.map(|(k, v)| {
            let (lo, hi) = around(k);
            let (_, refined) = Extremum::maximize(|t| value_at(level, t), lo, hi, refinement);
            larger_exact(refined, v, "a sampled value and its refinement, the larger holds")
        });
    }
    // The worst sample: the worst judgement, then the largest ratio, then the nearest to the middle.
    let middle = segments as f64 / 2.0;
    let worst_index = (0..samples.len())
        .max_by(|&i, &j| {
            let (si, _, ri) = judged[i];
            let (sj, _, rj) = judged[j];
            si.cmp(&sj)
                .then(compare_exact(
                    ri,
                    rj,
                    "ratios of values to tolerances; a tie goes to the middle",
                ))
                .then(compare_exact(
                    (j as f64 - middle).abs(),
                    (i as f64 - middle).abs(),
                    "distances of sample indices from the middle, exact small integers",
                ))
        })
        .expect("an edge has samples");
    let (_, level, _) = judged[worst_index];
    let (lo, hi) = around(worst_index);
    let (t, value) = Extremum::maximize(|t| value_at(level, t), lo, hi, refinement);
    let worst = Worst {
        t,
        point: edge.point(t),
        level,
        value,
    };
    let edge_status = judged.iter().map(|(s, _, _)| *s).max().unwrap_or(ContinuityStatus::Ok);
    Ok(EdgeContinuity {
        edge: edge.id(),
        faces,
        beside,
        kind: EdgeKind::Judged,
        status: Some(edge_status),
        length,
        max,
        worst: Some(worst),
        samples,
    })
}

/// The continuity of `edges` of `world`: see [`crate::AnalysisWorld::continuity`].
pub(crate) fn continuity(
    world: &World,
    edges: &[EdgeId],
    required: Continuity,
    tolerances: &ContinuityTolerances,
    segments: usize,
) -> Vec<Result<EdgeContinuity, SolveError>> {
    assert_judgeable(tolerances, segments);
    map_slots(Module::Analysis, edges, |&e| {
        edge_continuity(world.edge(e), required, tolerances, segments)
    })
}

/// Aborts for settings of a judgement that break its preconditions.
fn assert_judgeable(tolerances: &ContinuityTolerances, segments: usize) {
    assert!(segments >= 1, "an edge is sampled in at least one segment");
    for level in Continuity::ALL {
        let tolerance = tolerances.of(level);
        assert!(
            tolerance.is_finite() && exceeds(tolerance, 0.0),
            "a tolerance of continuity is positive and finite, got {tolerance} for {level:?}"
        );
    }
}

/// The continuity across `joints` of `world`: see [`crate::AnalysisWorld::continuity_beside`].
pub(crate) fn continuity_beside(
    world: &World,
    joints: &[OpenJoint],
    required: Continuity,
    tolerances: &ContinuityTolerances,
    segments: usize,
) -> Vec<Result<EdgeContinuity, SolveError>> {
    assert_judgeable(tolerances, segments);
    map_slots(Module::Analysis, joints, |&joint| {
        beside_continuity(lanes_of(world, joint), required, tolerances, segments)
    })
}

/// The open joints of `bodies`: see [`crate::AnalysisWorld::open_joints`].
pub(crate) fn open_joints(world: &World, bodies: &[BodyId]) -> Vec<OpenJoint> {
    let open: Vec<LaneRef<'_>> = bodies
        .iter()
        .flat_map(|&body| world.body(body).edges())
        .filter_map(only_lane)
        .collect();
    let boxes = open
        .iter()
        .map(|lane| lane.edge().bounding_box(&Transform::IDENTITY))
        .collect();
    let tree = BoxTree::new(boxes);
    map_slots(Module::Analysis, &open, |&lane| joint_of(lane, &open, &tree))
        .into_iter()
        .flatten()
        .collect()
}

/// The joint of the open edge of `lane` with the nearest of `open` it lies along, `tree` holding the boxes of their
/// edges; none where it lies along none. The nearest is the one whose largest distance over the probes is the least, of
/// equally near ones the first made.
fn joint_of(lane: LaneRef<'_>, open: &[LaneRef<'_>], tree: &BoxTree) -> Option<OpenJoint> {
    let edge = lane.edge();
    let places: Vec<f64> = part_bounds(edge.t0(), edge.t1(), CONTINUITY_NEAR_SMOOTH_PROBES - 1).collect();
    let points: Vec<Vec3> = places.iter().map(|&t| edge.point(t)).collect();
    let length: f64 = points.windows(2).map(|pair| pair[0].dist(pair[1])).sum();
    let reach = length * CONTINUITY_BESIDE_SHARE;
    let middle = points[points.len() / 2];
    let mut nearest: Option<(LaneRef<'_>, f64)> = None;
    for found in tree.query(&Box3::from_point(middle).expanded(reach)) {
        let target = open[found];
        if target.face().id() == lane.face().id() {
            continue;
        }
        let beside = target.edge();
        let distance = largest_exact(
            points.iter().map(|&p| {
                let (nearest, _) = beside.curve().project(p, beside.t0(), beside.t1());
                beside.point(nearest).dist(p)
            }),
            0.0,
            "distances of the probes of one edge, the largest decides",
        );
        if exceeds(distance, reach) {
            continue;
        }
        let nearer = nearest.is_none_or(|(other, least)| {
            compare_exact(
                distance,
                least,
                "distances of candidates; a tie goes to the edge made first",
            )
            .then(beside.id().cmp(&other.edge().id()))
                == Ordering::Less
        });
        if nearer {
            nearest = Some((target, distance));
        }
    }
    nearest.map(|(target, _)| OpenJoint {
        edge: edge.id(),
        beside: target.edge().id(),
        near_smooth: places
            .iter()
            .any(|&t| !exceeds(against(lane, target, t).angle, CONTINUITY_NEAR_SMOOTH_ANGLE)),
    })
}

/// Whether the faces of `edge` come within [`CONTINUITY_NEAR_SMOOTH_ANGLE`] of each other at one of
/// [`CONTINUITY_NEAR_SMOOTH_PROBES`] probes: see [`crate::AnalysisEdgeRef::joins_near_smoothly`].
pub(crate) fn joins_near_smoothly(edge: EdgeRef<'_>) -> bool {
    let mut lanes = edge.lanes();
    let two = matches!((lanes.next(), lanes.next(), lanes.next()), (Some(_), Some(_), None));
    if !two || edge.is_slit() {
        return false;
    }
    let (t0, t1) = (edge.t0(), edge.t1());
    (0..CONTINUITY_NEAR_SMOOTH_PROBES).any(|k| {
        let t = t0 + (t1 - t0) * k as f64 / (CONTINUITY_NEAR_SMOOTH_PROBES - 1) as f64;
        match edge.convexity(t) {
            Convexity::Smooth => true,
            Convexity::Convex(angle) | Convexity::Concave(angle) => !exceeds(angle, CONTINUITY_NEAR_SMOOTH_ANGLE),
        }
    })
}
