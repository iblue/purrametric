//! Blend surfaces as data, for the tests of the evaluation: the surface is its definition and its data, and its
//! evaluation does not depend on how the data came about. A fixture holds what the build computes of one surface (its
//! chunks, each with its fit, and where the data end); the test builds the definition from code and puts the surface
//! together through the seam ([`BlendBuild::finished`], [`BlendSurface::with_chunks`], [`SectionFit::new`],
//! [`Pieces::from_power`]), bit for bit the surface the build gave.
//!
//! **Format**, one text file per surface, one record per line, fields separated by single spaces, every `f64` as the
//! 16 hexadecimal digits of its bits, a limit as the name of its [`DomainLimit`] or `-` for none; lines starting with
//! `#` are comments:
//! - `definition <hex>`: the bit hash of the definition ([`BitHash`] with [`StableHasher`]) the data belong to;
//! - `data <core> <end before> <end beyond>`: the index of the core among the chunks and why the data end;
//! - per chunk along u, `chunk <lo> <hi> <limit> <error> <contact error left> <contact error right>`, then
//!   `winding <13 coordinates>`, `breaks <breaks>` and per piece `piece <6 × 13 coordinates>` (the coefficients in the
//!   power basis, [`Pieces::coefficients`], each point by its coordinates, [`FitPoint::coordinate`]).
//!
//! Only surfaces without run-outs and without a continuation of the edge: the data hold nothing else then (the arc
//! length follows from the definition again).
//!
//! A fixture does not follow the bits of the build: it is a valid surface of its definition as long as it puts itself
//! together through the seam and its cross sections and the contact points they carry lie within the accuracy of the
//! fit at the exact ones, which the tests of the build check (`blend_fixtures` in the crate of the geometric
//! algorithms), not whether the build would write it again bit for bit. The definitions are built from code on both
//! sides, here and by the writer; the hash in the file binds them, and a fixture without it is not read.
//!
//! When to write the files (`fixtures/*.txt`) again: deliberately, when the layout of the data changes, when the check
//! of validity fails, or when the hash of a definition no longer matches. For example, the edge of `hole_rim` is a
//! spline built in code ([`Pieces::interpolating`], [`NurbsCurve::from_c2_quintics`]): a later change of how those
//! round changes the bits of the edge and with them the hash of the definition, the reading stops, and the fixtures
//! are written again with `cargo test -p pm-geometric-algorithms blend_fixtures -- --ignored`.
//!
//! Two readers: this one and the one of the tests of the build, which reads the files back for its checks. No test
//! crate lies below both, and the reader is to be no public function, so each keeps its own, in the same shape (the
//! same functions in the same order); a change of the format changes both readers and the writer.

use std::f64::consts::PI;
use std::hash::Hasher;
use std::sync::Arc;

use pm_numerics::{BitHash, StableHasher, Vec2, Vec3, VectorSpace, sin_cos, sqrt};

use super::{BlendBuild, BlendDefinition, BlendStart, BlendSurface, SectionFit, SectionPoint};
use crate::blend::{BlendSection, BlendSupport, Law, NormalSide, Sample};
use crate::circle::Circle;
use crate::curve::Curve;
use crate::cylinder::Cylinder;
use crate::domain::DomainLimit;
use crate::eval::CurveEval;
use crate::fit::FitPoint;
use crate::frame::Frame;
use crate::line::Line;
use crate::nurbs::NurbsCurve;
use crate::pieces::{PIECE_POINTS, Pieces, SplineEnds};
use crate::surface::Surface;
use crate::test_support::plane;

/// The radius of the round of [`round_and_hole`].
const ROUND_RADIUS: f64 = 20.0;

/// The radius of the hole of [`round_and_hole`].
const HOLE_RADIUS: f64 = 37.071_018_924;

/// The angle of the generator of the hole of [`round_and_hole`] through the seed of its edge on the top of the
/// round, near (106.564, 39.330, 62.221).
const HOLE_RIM_SEED_ANGLE: f64 = 2.162_766_630_510_821;

/// How far the angle of the generator turns per unit of the parameter of the edge of [`round_and_hole`]: over the
/// first 44 mm of the edge it turns by 1.08312, measured along it, so that the parameter is about the arc length.
const HOLE_RIM_ANGLE_PER_LENGTH: f64 = 1.083_12 / 44.0;

/// The range of the edge of [`round_and_hole`]: the range [0, 44] of its blends with room at both ends.
const HOLE_RIM_REACH: (f64, f64) = (-4.0, 48.0);

/// The spacing of the nodes of the edge of [`round_and_hole`], in its parameter.
const HOLE_RIM_NODE_SPACING: f64 = 0.5;

/// The cross section of a blend with a constant or varying radius.
pub(crate) fn circular(law: Law) -> Arc<BlendSection> {
    Arc::new(BlendSection::Circular(law))
}

/// The parameters of edge(t0) on both supports, as the operation finds them on the curves of the edge.
pub(crate) fn seeds(left: &Surface, right: &Surface, edge: &Curve, t0: f64) -> [Vec2; 2] {
    let p = edge.eval(t0);
    [left, right].map(|s| s.uv_of(p, Vec2::ZERO).expect("an analytic support"))
}

/// The front y = 0 and the top z = 10 of a box with their edge along x.
pub(crate) fn box_parts() -> (Surface, Surface, Curve) {
    let top = plane(Vec3::new(0.0, 0.0, 10.0), Vec3::Z);
    let front = plane(Vec3::ZERO, -Vec3::Y);
    (front, top, Curve::Line(Line::new(Vec3::new(0.0, 0.0, 10.0), Vec3::X)))
}

/// The mantle of radius 5 of a cylinder about z, its top z = 3 and the rim between them.
pub(crate) fn rim_parts() -> (Surface, Surface, Curve) {
    let top = plane(Vec3::new(0.0, 0.0, 3.0), Vec3::Z);
    let mantle = Surface::Cylinder(Cylinder::new(
        Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("a frame"),
        5.0,
    ));
    let rim = Curve::Circle(Circle::new(
        Frame::new(Vec3::new(0.0, 0.0, 3.0), Vec3::Z, Vec3::X).expect("a frame"),
        5.0,
    ));
    (mantle, top, rim)
}

/// The corner round and the hole of a part whose blend failed: a cylinder of radius 20 along the x axis, its
/// material inside, and a cylinder of radius 37.071 tilted by 37.8° about the y axis, its material outside, which
/// cuts deep into the round. The edge is the curve where they meet, seeded at its point on the top of the round.
pub(crate) fn round_and_hole() -> (Surface, Surface, Curve) {
    let round_axis = Vec3::new(0.0, 39.398_581_645, 42.221_532_227);
    let round = Surface::Cylinder(Cylinder::new(
        Frame::new(round_axis, -Vec3::X, Vec3::Z).expect("a frame"),
        ROUND_RADIUS,
    ));
    let axis = Vec3::new(-0.612_823_886_9, 0.0, 0.790_219_516_1);
    let frame = Frame::new(
        Vec3::new(171.723_328_253, 18.644_913_367, -71.998_924_902),
        axis,
        -Vec3::Y,
    )
    .expect("a frame");
    let hole = Surface::Cylinder(Cylinder::new(frame, HOLE_RADIUS));
    // The generator of the hole at the angle θ has no part along y, the axis of the round runs along x: it meets the
    // top of the round where z − z₀ = √(r² − (y − y₀)²). θ runs from that of the seed, and the parameter of the edge
    // is θ scaled to about the arc length, with the edge running along the normal of the round across that of the
    // hole, as the trace of the intersection runs.
    // The point and its derivative by t, in closed form: q the point of the generator on the circle of the hole at the
    // end of its frame, s how far along the axis it meets the top of the round.
    let at = |t: f64| -> (Vec3, Vec3) {
        let (sin, cos) = sin_cos(HOLE_RIM_SEED_ANGLE + t * HOLE_RIM_ANGLE_PER_LENGTH);
        let q = frame.origin() + (frame.x() * cos + frame.y() * sin) * HOLE_RADIUS;
        let dq = (frame.y() * cos - frame.x() * sin) * (HOLE_RADIUS * HOLE_RIM_ANGLE_PER_LENGTH);
        let dy = q.y - round_axis.y;
        let height = sqrt(ROUND_RADIUS * ROUND_RADIUS - dy * dy);
        let (z, dz) = (round_axis.z + height, -dy * dq.y / height);
        let along = frame.z();
        (q + along * ((z - q.z) / along.z), dq + along * ((dz - dq.z) / along.z))
    };
    // The quintic spline C3 through the points and their derivatives at nodes every half a millimetre: its error,
    // O(h⁶), lies far below the accuracy of the fits of the blend.
    let nodes = ((HOLE_RIM_REACH.1 - HOLE_RIM_REACH.0) / HOLE_RIM_NODE_SPACING).round() as usize;
    let ts: Vec<f64> = (0..=nodes)
        .map(|k| HOLE_RIM_REACH.0 + (HOLE_RIM_REACH.1 - HOLE_RIM_REACH.0) * k as f64 / nodes as f64)
        .collect();
    let (values, rates): (Vec<Vec3>, Vec<Vec3>) = ts.iter().map(|&t| at(t)).unzip();
    let (pieces, _) = Pieces::interpolating(&ts, &values, &rates, SplineEnds::Open([None, None])).expect("well spaced");
    let bezier: Vec<_> = (0..nodes).map(|i| pieces.bezier(i)).collect();
    let edge = NurbsCurve::from_c2_quintics(&ts, &bezier, None).expect("the edge is regular");
    (round, hole, Curve::Nurbs(Arc::new(edge)))
}

/// The definition of the blend of `section` between `left` and `right` along `edge` over [t0, t1], started at the
/// edge: that of the surface of the build the fixture was written from.
fn definition(
    (left, left_side): (Surface, NormalSide),
    (right, right_side): (Surface, NormalSide),
    section: Arc<BlendSection>,
    edge: Curve,
    (t0, t1): (f64, f64),
) -> BlendDefinition {
    let start = BlendStart::Edge(seeds(&left, &right, &edge, t0));
    BlendDefinition::new(
        BlendSupport::Surface(left, left_side),
        BlendSupport::Surface(right, right_side),
        section,
        edge,
        (t0, t1),
        start,
    )
    .expect("a circle")
}

/// The round of radius 2 of the edge of a box over [0, 10].
pub(crate) fn box_round() -> BlendSurface {
    let (front, top, edge) = box_parts();
    let negative = |s: Surface| (s, NormalSide::Negative);
    let d = definition(
        negative(front),
        negative(top),
        circular(Law::Constant(2.0)),
        edge,
        (0.0, 10.0),
    );
    surface_from(d, include_str!("fixtures/box_round.txt"))
}

/// The round of the edge of a box over [0, 10] whose radius grows linearly from 1 to 3.
pub(crate) fn growing() -> BlendSurface {
    let (front, top, edge) = box_parts();
    let negative = |s: Surface| (s, NormalSide::Negative);
    let law = Law::linear(vec![Sample { at: 0.0, value: 1.0 }, Sample { at: 1.0, value: 3.0 }]);
    let d = definition(negative(front), negative(top), circular(law), edge, (0.0, 10.0));
    surface_from(d, include_str!("fixtures/growing.txt"))
}

/// The round of radius 1 of the rim of a cylinder over [0, 2] of its turn.
pub(crate) fn rim_round() -> BlendSurface {
    let (mantle, top, rim) = rim_parts();
    let negative = |s: Surface| (s, NormalSide::Negative);
    let d = definition(
        negative(mantle),
        negative(top),
        circular(Law::Constant(1.0)),
        rim,
        (0.0, 2.0),
    );
    surface_from(d, include_str!("fixtures/rim_round.txt"))
}

/// The round of radius 1 of the whole rim of a cylinder, a closed edge.
pub(crate) fn closed_rim() -> BlendSurface {
    let (mantle, top, rim) = rim_parts();
    let negative = |s: Surface| (s, NormalSide::Negative);
    let d = definition(
        negative(mantle),
        negative(top),
        circular(Law::Constant(1.0)),
        rim,
        (0.0, 2.0 * PI),
    );
    surface_from(d, include_str!("fixtures/closed_rim.txt"))
}

/// The round of radius 1.5 of the whole rim of a cylinder.
pub(crate) fn closed_rim_of_one_and_a_half() -> BlendSurface {
    let (mantle, top, rim) = rim_parts();
    let negative = |s: Surface| (s, NormalSide::Negative);
    let d = definition(
        negative(mantle),
        negative(top),
        circular(Law::Constant(1.5)),
        rim,
        (0.0, 2.0 * PI),
    );
    surface_from(d, include_str!("fixtures/closed_rim_of_one_and_a_half.txt"))
}

/// The round of radius 1 of the edge where the hole meets the corner round ([`round_and_hole`]) over [0, 44].
pub(crate) fn hole_rim() -> BlendSurface {
    let (round, hole, edge) = round_and_hole();
    let d = definition(
        (round, NormalSide::Negative),
        (hole, NormalSide::Positive),
        circular(Law::Constant(1.0)),
        edge,
        (0.0, 44.0),
    );
    surface_from(d, include_str!("fixtures/hole_rim.txt"))
}

/// The round of radius 1 between the mantle of a cylinder of radius 5 and a floor through its axis, along the line
/// where they meet over [0, 1], extended to [0, 3.5]: the band folds beyond.
pub(crate) fn folding() -> BlendSurface {
    let (mantle, _, _) = rim_parts();
    let floor = plane(Vec3::ZERO, Vec3::Z);
    let d = definition(
        (mantle, NormalSide::Negative),
        (floor, NormalSide::Positive),
        circular(Law::Constant(1.0)),
        Curve::Line(Line::new(Vec3::new(0.0, 5.0, 0.0), Vec3::X)),
        (0.0, 1.0),
    );
    surface_from(d, include_str!("fixtures/folding.txt"))
}

/// The bit hash of a definition, which a fixture names.
fn definition_hash(definition: &BlendDefinition) -> u64 {
    let mut hasher = StableHasher::new();
    definition.bit_hash(&mut hasher);
    hasher.finish()
}

/// The name a fixture writes for a limit, that of its variant: a `match` without a default arm, so that a new limit
/// stops the build here and not the reading of a fixture.
fn limit_name(limit: DomainLimit) -> &'static str {
    match limit {
        DomainLimit::Pole => "Pole",
        DomainLimit::Folds => "Folds",
        DomainLimit::Singular => "Singular",
        DomainLimit::ModelExtent => "ModelExtent",
        DomainLimit::Loop => "Loop",
        DomainLimit::NoSection => "NoSection",
        DomainLimit::EndOfData => "EndOfData",
    }
}

/// The number of a hexadecimal field: the bits of an `f64`.
fn number(field: &str) -> f64 {
    f64::from_bits(u64::from_str_radix(field, 16).expect("16 hexadecimal digits"))
}

/// The limit of a field: `-` for none, else the limit of that name ([`limit_name`]).
fn limit(field: &str) -> Option<DomainLimit> {
    let limit = match field {
        "-" => return None,
        "Pole" => DomainLimit::Pole,
        "Folds" => DomainLimit::Folds,
        "Singular" => DomainLimit::Singular,
        "ModelExtent" => DomainLimit::ModelExtent,
        "Loop" => DomainLimit::Loop,
        "NoSection" => DomainLimit::NoSection,
        "EndOfData" => DomainLimit::EndOfData,
        other => panic!("the name of a limit, got {other}"),
    };
    assert_eq!(
        limit_name(limit),
        field,
        "a limit is read by the name it is written with"
    );
    Some(limit)
}

/// The points of the hexadecimal fields `fields`, 13 coordinates each.
fn points(fields: &[&str]) -> Vec<SectionPoint> {
    let numbers: Vec<f64> = fields.iter().map(|f| number(f)).collect();
    numbers
        .chunks(SectionPoint::COORDINATES)
        .map(SectionPoint::from_coordinates)
        .collect()
}

/// A chunk as read: its range, limit, errors, winding, breaks and pieces, before it is put together.
type ChunkFields = (
    f64,
    f64,
    Option<DomainLimit>,
    f64,
    [f64; 2],
    SectionPoint,
    Vec<f64>,
    Vec<[SectionPoint; PIECE_POINTS]>,
);

/// The surface of `definition` with the data of the fixture `text`: the reader of the tests of the geometric algorithms
/// in the same shape.
///
/// # Preconditions
/// `text` is a fixture of a surface of `definition` (its bit hash is checked).
fn surface_from(definition: BlendDefinition, text: &str) -> BlendSurface {
    let hash = definition_hash(&definition);
    let mut read: Vec<ChunkFields> = Vec::new();
    let (mut bound, mut data) = (false, None);
    // Each record by its name and the number of its fields: a record with more or fewer fields is no record.
    for line in text.lines().filter(|l| !l.starts_with('#') && !l.is_empty()) {
        let fields: Vec<&str> = line.split(' ').collect();
        let last = read.len().wrapping_sub(1);
        match fields.as_slice() {
            ["definition", named] => {
                assert_eq!(*named, format!("{hash:016x}"), "a fixture of this definition");
                bound = true;
            }
            ["data", core, before, beyond] => {
                let core: usize = core.parse().expect("the index of the core");
                data = Some((core, [limit(before), limit(beyond)]));
            }
            ["chunk", lo, hi, l, error, left, right] => read.push((
                number(lo),
                number(hi),
                limit(l),
                number(error),
                [number(left), number(right)],
                SectionPoint::ZERO,
                Vec::new(),
                Vec::new(),
            )),
            ["winding", coordinates @ ..] if coordinates.len() == SectionPoint::COORDINATES => {
                read[last].5 = points(coordinates)[0];
            }
            ["breaks", breaks @ ..] => read[last].6 = breaks.iter().map(|f| number(f)).collect(),
            ["piece", coordinates @ ..] if coordinates.len() == PIECE_POINTS * SectionPoint::COORDINATES => {
                read[last].7.push(points(coordinates).try_into().expect("six points"));
            }
            other => panic!("a record of a fixture, got {other:?}"),
        }
    }
    assert!(bound, "a fixture names the definition it belongs to");
    let (core, ends) = data.expect("a fixture names its core and why its data end");
    let mut chunks: Vec<Arc<SectionFit>> = read
        .into_iter()
        .map(|(lo, hi, l, error, contact_error, winding, breaks, pieces)| {
            let spline = Pieces::from_power(breaks, pieces);
            Arc::new(SectionFit::new(lo, hi, spline, winding, error, contact_error, l))
        })
        .collect();
    let build = BlendBuild::new(definition, None).expect("the hull of a fixture");
    let core_fit = Arc::into_inner(chunks.remove(core)).expect("the only holder of the core");
    let surface = build.finished(core_fit);
    if chunks.is_empty() && ends == surface.data().ends() {
        return surface;
    }
    chunks.insert(core, surface.data().chunks()[0].clone());
    surface.with_chunks(chunks, core, ends)
}
