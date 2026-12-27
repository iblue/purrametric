//! Blend surfaces as data, for the tests of the evaluation, and the parts of the blends of the tests: the surface is
//! its definition and its data, and its evaluation does not depend on how the data came about. A fixture holds what the
//! build computes of one surface (its chunks, each with its fit, and where the data end); the test builds the
//! definition from code and puts the surface together through the seam ([`BlendBuild::finished`],
//! [`BlendSurface::with_chunks`], [`SectionFit::new`], [`Pieces::from_power`]) the surface the build gave.
//!
//! **Format**, one text file per surface, one record per line, fields separated by single spaces, every `f64` as the
//! 16 hexadecimal digits of its bits, a limit as the name of its [`DomainLimit`] or `-` for none; lines starting with
//! `#` are comments:
//! - `data <core> <end before> <end beyond>`: the index of the core among the chunks and why the data end;
//! - per chunk along u, `chunk <lo> <hi> <limit> <error> <contact error left> <contact error right>`, then
//!   `winding <13 coordinates>`, `breaks <breaks>` and per piece `piece <6 × 13 coordinates>` (the coefficients in the
//!   power basis, [`Pieces::coefficients`], each point by its coordinates, [`FitPoint::coordinate`]).
//!
//! Only surfaces without run-outs and without a continuation of the edge: the data hold nothing else then (the arc
//! length follows from the definition again).
//!
//! **The nine files**, each with the range of its edge and the reach of its data (whole chunks, see
//! [`BlendDefinition::chunk_end`]):
//! - `box_round`: radius 2 along the edge of a box over [0, 10], the data over [0, 10];
//! - `box_round_beyond`: the same surface extended to a third of its edge beyond its end, the data over [0, 17.5];
//! - `growing`: the radius growing from 1 to 3 along the same edge, extended as far, the data over [0, 17.5];
//! - `rim_round`: radius 1 along the rim of a cylinder over [0, 2] of its turn, the data over [0, 2];
//! - `rim_round_beyond`: the same surface extended to a third of its edge beyond its end, the data over [0, 3.5];
//! - `closed_rim`, `closed_rim_of_one_and_a_half`: radius 1 and 1.5 around the whole rim, the data one period of the
//!   closed edge;
//! - `hole_rim`: radius 1 where a hole meets a corner round, over [0, 44], extended to a third beyond its end, the
//!   data over [0, 59.75], where its cross sections end ([`DomainLimit::NoSection`]);
//! - `folding`: radius 1 between a mantle and a floor over [0, 1], extended to 3.5, the data over [0, 3.998] short of
//!   the fold at 4, where the cross sections end as far as the march reaches them ([`DomainLimit::NoSection`]).
//!
//! Two surfaces in two versions: the test of the contact curves on the supports reads the chunks beyond the end of an
//! open edge, and the tests of curves and pieces on a surface whose data end at the end of its edge (the held range of
//! a curve, a piece that reaches beyond the data) need that end where it is. The chunk over the edge is the same in
//! both versions.
//!
//! A fixture need not be what the build writes today: it is a valid surface of its definition as long as it puts
//! itself together through the seam and its cross sections and the contact points they carry lie within the accuracy
//! of the fit at the exact ones, which the tests of the build check. The definitions are built from code on both
//! sides, here and by the writer; that check binds a fixture to its definition.
//!
//! When to write the files (`blend_fixtures/*.txt`) again: deliberately, when the layout of the data changes or when
//! the check of validity fails, with `cargo test -p pm-geometric-algorithms blend_fixtures -- --ignored`. A change of
//! how a definition rounds, e.g. of the spline built in code that is the edge of `hole_rim`
//! ([`Pieces::interpolating`], [`NurbsCurve::from_c2_quintics`]), leaves a fixture valid.
//!
//! The reader is this module; the writer and the checks of the fixtures are those of the tests of the build
//! (`blend_fixtures` in the crate of the geometric algorithms), which read the files back with this reader. With the
//! parts of the blends both crates test, it is public with the feature `test-support`.

use std::f64::consts::PI;
use std::sync::Arc;

use pm_numerics::{Range, Vec2, Vec3, VectorSpace, sin_cos, sqrt};

#[cfg(test)]
use crate::Sample;
use crate::test_support::{StraightContinuation, plane, straight_data};
use crate::{
    BlendBuild, BlendDefinition, BlendSection, BlendStart, BlendSupport, BlendSurface, Circle, Circle2, ContactError,
    Curve, CurveEval, CurveSupport, Cylinder, DomainLimit, Ellipse, FitPoint, Frame, Law, Line, NormalSide, NurbsCurve,
    PCurve, PIECE_POINTS, Pieces, SectionFit, SectionPoint, SplineEnds, Surface,
};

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
pub fn circular(law: Law) -> Arc<BlendSection> {
    Arc::new(BlendSection::circular(law))
}

/// The parameters of edge(t0) on both supports, as the operation finds them on the curves of the edge.
pub fn seeds(left: &Surface, right: &Surface, edge: &Curve, t0: f64) -> [Vec2; 2] {
    let p = edge.eval(t0);
    [left, right].map(|s| s.uv_of(p, Vec2::ZERO).expect("an analytic support"))
}

/// The front y = 0 and the top z = 10 of a box with their edge along x.
pub fn box_parts() -> (Surface, Surface, Curve) {
    let top = plane(Vec3::new(0.0, 0.0, 10.0), Vec3::Z);
    let front = plane(Vec3::ZERO, -Vec3::Y);
    (front, top, Curve::Line(Line::new(Vec3::new(0.0, 0.0, 10.0), Vec3::X)))
}

/// The oblique rim of radius 5 at height 3, with slope angle 0.35 radians.
/// Both supports vary in relative orientation without approaching tangency.
///
/// # Preconditions
/// None.
pub fn oblique_rim() -> (Surface, Surface, Curve) {
    inclined_cylinder(5.0, 3.0, 0.35)
}

/// A cylinder about z cut by a plane through (0, 0, height), tilted
/// by `tilt` radians about y, and the ellipse of intersection. The
/// material is inside the cylinder and below the plane.
///
/// # Preconditions
/// Positive radius, finite height, 0 ≤ tilt < π/2.
pub fn inclined_cylinder(radius: f64, height: f64, tilt: f64) -> (Surface, Surface, Curve) {
    let mantle = Surface::Cylinder(Cylinder::new(
        Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("a frame"),
        radius,
    ));
    let (s, c) = sin_cos(tilt);
    let origin = Vec3::Z * height;
    let normal = Vec3::new(s, 0.0, c);
    let cut = plane(origin, normal);
    let frame = Frame::new(origin, normal, Vec3::new(c, 0.0, -s)).expect("a frame");
    (mantle, cut, Curve::Ellipse(Ellipse::new(frame, radius / c, radius)))
}

/// The mantle of radius 5 of a cylinder about z, its top z = 3 and the rim between them.
pub fn rim_parts() -> (Surface, Surface, Curve) {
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
pub fn round_and_hole() -> (Surface, Surface, Curve) {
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

/// The round of radius 2 of the edge of a box over [0, 10], its data ending there.
pub fn box_round() -> BlendSurface {
    let (front, top, edge) = box_parts();
    let negative = |s: Surface| (s, NormalSide::Negative);
    let d = definition(
        negative(front),
        negative(top),
        circular(Law::Constant(2.0)),
        edge,
        (0.0, 10.0),
    );
    surface_from(d, include_str!("blend_fixtures/box_round.txt"))
}

/// [`box_round`] with its data up to a third of its edge beyond its end, the same chunk over the edge.
#[cfg(test)]
pub(crate) fn box_round_beyond() -> BlendSurface {
    let (front, top, edge) = box_parts();
    let negative = |s: Surface| (s, NormalSide::Negative);
    let d = definition(
        negative(front),
        negative(top),
        circular(Law::Constant(2.0)),
        edge,
        (0.0, 10.0),
    );
    surface_from(d, include_str!("blend_fixtures/box_round_beyond.txt"))
}

/// The round of the edge of a box over [0, 10] whose radius grows linearly from 1 to 3, its data up to a third of it
/// beyond its end.
#[cfg(test)]
pub(crate) fn growing() -> BlendSurface {
    let (front, top, edge) = box_parts();
    let negative = |s: Surface| (s, NormalSide::Negative);
    let law = Law::linear(Sample { at: 0.0, value: 1.0 }, Sample { at: 1.0, value: 3.0 });
    let d = definition(negative(front), negative(top), circular(law), edge, (0.0, 10.0));
    surface_from(d, include_str!("blend_fixtures/growing.txt"))
}

/// The round of radius 1 of the rim of a cylinder over [0, 2] of its turn, its data ending there.
#[cfg(test)]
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
    surface_from(d, include_str!("blend_fixtures/rim_round.txt"))
}

/// [`rim_round`] with its data up to a third of its edge beyond its end, the same chunk over the edge.
#[cfg(test)]
pub(crate) fn rim_round_beyond() -> BlendSurface {
    let (mantle, top, rim) = rim_parts();
    let negative = |s: Surface| (s, NormalSide::Negative);
    let d = definition(
        negative(mantle),
        negative(top),
        circular(Law::Constant(1.0)),
        rim,
        (0.0, 2.0),
    );
    surface_from(d, include_str!("blend_fixtures/rim_round_beyond.txt"))
}

/// The round of radius 1 of the whole rim of a cylinder, a closed edge.
#[cfg(test)]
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
    surface_from(d, include_str!("blend_fixtures/closed_rim.txt"))
}

/// The round of radius 1.5 of the whole rim of a cylinder.
#[cfg(test)]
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
    surface_from(d, include_str!("blend_fixtures/closed_rim_of_one_and_a_half.txt"))
}

/// The round of radius 1 of the edge where the hole meets the corner round ([`round_and_hole`]) over [0, 44], its data
/// extended to a third of the edge beyond its end, where its cross sections end.
#[cfg(test)]
pub(crate) fn hole_rim() -> BlendSurface {
    let (round, hole, edge) = round_and_hole();
    let d = definition(
        (round, NormalSide::Negative),
        (hole, NormalSide::Positive),
        circular(Law::Constant(1.0)),
        edge,
        (0.0, 44.0),
    );
    surface_from(d, include_str!("blend_fixtures/hole_rim.txt"))
}

/// The round of radius 1 between the mantle of a cylinder of radius 5 and a floor through its axis, along the line
/// where they meet over [0, 1], extended to [0, 3.5]: the band folds beyond.
#[cfg(test)]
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
    surface_from(d, include_str!("blend_fixtures/folding.txt"))
}

/// The name a fixture writes for a limit, that of its variant: a `match` without a default arm, so that a new limit
/// stops the build here and not the reading of a fixture.
pub fn limit_name(limit: DomainLimit) -> &'static str {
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
/// `text` is a fixture of a surface of `definition`.
pub fn surface_from(definition: BlendDefinition, text: &str) -> BlendSurface {
    let mut read: Vec<ChunkFields> = Vec::new();
    let mut data = None;
    // Each record by its name and the number of its fields: a record with more or fewer fields is no record.
    for line in text.lines().filter(|l| !l.starts_with('#') && !l.is_empty()) {
        let fields: Vec<&str> = line.split(' ').collect();
        let last = read.len().wrapping_sub(1);
        match fields.as_slice() {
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
    let (core, ends) = data.expect("a fixture names its core and why its data end");
    let mut chunks: Vec<Arc<SectionFit>> = read
        .into_iter()
        .map(|(lo, hi, l, error, contact_error, winding, breaks, pieces)| {
            let spline = Pieces::from_power(breaks, pieces);
            let contact_error = contact_error.map(ContactError::on_support);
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

/// The radius of the round blends of the tests of blends.
pub const R: f64 = 2.0;

/// The circular cross section of the constant radius `radius`.
pub fn section(radius: f64) -> Arc<BlendSection> {
    Arc::new(BlendSection::circular(Law::Constant(radius)))
}

/// The support of a blend on `surface`, its centre on the side `side` of the normal.
pub fn support(surface: &Surface, side: NormalSide) -> BlendSupport {
    BlendSupport::Surface(surface.clone(), side)
}

/// The rim of radius 19 of a bore in the plane z = 0, as a support of a blend.
pub fn rim_of_a_bore() -> CurveSupport {
    rim_of_a_bore_over(0.0..2.0 * PI)
}

/// [`rim_of_a_bore`] for a blend over `range`. Visible to this crate alone, whose tests are its only callers besides
/// [`rim_of_a_bore`], which the feature compiles as well.
pub(crate) fn rim_of_a_bore_over(range: std::ops::Range<f64>) -> CurveSupport {
    let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("frame");
    CurveSupport::new(
        Curve::Circle(Circle::new(frame, 19.0)),
        Surface::Plane(crate::Plane::new(frame)),
        PCurve::Circle2(Circle2::new(crate::Frame2::new(Vec2::ZERO, Vec2::X, Vec2::Y), 19.0)),
        range,
    )
}

/// The chamfer of the constant offsets `left` and `right` from its supports.
pub fn chamfer(left: f64, right: f64) -> Arc<BlendSection> {
    Arc::new(BlendSection::Chamfer(Law::Constant(left), Law::Constant(right)))
}

/// A rod of `radius` about z with its top at z = 3, and the circle of its rim.
pub fn rod(radius: f64) -> (Surface, Surface, Curve) {
    let height = 3.0;
    let top = plane(Vec3::new(0.0, 0.0, height), Vec3::Z);
    let mantle = Surface::Cylinder(Cylinder::new(
        Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("frame"),
        radius,
    ));
    let rim = Curve::Circle(Circle::new(
        Frame::new(Vec3::new(0.0, 0.0, height), Vec3::Z, Vec3::X).expect("frame"),
        radius,
    ));
    (mantle, top, rim)
}

/// The front y = 0 and the top z = 10 of a box, and their edge along x as data over [0, 10], continued along the
/// line as far as `reach`.
pub fn box_edge_as_data(reach: (f64, f64)) -> (Surface, Surface, Curve, Arc<StraightContinuation>) {
    let (front, top, _) = box_parts();
    let origin = Vec3::new(0.0, 0.0, 10.0);
    let edge = Curve::Nurbs(Arc::new(straight_data(
        origin,
        Vec3::X,
        (0.0, 10.0),
        [DomainLimit::EndOfData; 2],
    )));
    let continuation = StraightContinuation::new(origin, Vec3::X, [&front, &top], (0.0, 10.0), reach);
    (front, top, edge, Arc::new(continuation))
}

/// Blends whose cross sections move in every way, with places inside their ranges: the box edge, the rim of a
/// cylinder (the frame turns), the growing radius (the circle tilts and shrinks), the rim of a hole in a round (the
/// edge an intersection curve, both supports curved). `surfaces` gives them in this order; one list of places for
/// their fixtures and the surfaces the build makes (in the tests of the build).
pub fn moving_blends_of(surfaces: [BlendSurface; 4]) -> Vec<(BlendSurface, Vec<f64>)> {
    let places = [
        vec![1.0, 6.3],
        vec![0.3, 1.7],
        vec![0.5, 4.0, 9.2],
        vec![3.0, 20.0, 41.0],
    ];
    surfaces.into_iter().zip(places).collect()
}

/// The blends of constant radius with the range of u their tube is asked over and places u inside it: straight,
/// along a curved edge, around a closed edge, and towards the fold of `folding` at u = 4, extended to [0, 3.5].
/// `surfaces` gives them in this order; one list of ranges and places for the surfaces the build makes (in the tests
/// of the build) and their fixtures.
pub fn tubes_of(surfaces: [BlendSurface; 4]) -> Vec<(BlendSurface, Range, Vec<f64>)> {
    let asked = [
        (Range::new(0.0, 10.0), vec![0.5, 3.3, 9.5]),
        (Range::new(0.0, 2.0), vec![0.3, 1.1, 1.8]),
        (Range::new(-1.0, 7.0), vec![0.0, 1.5, 3.0, 6.0]),
        (Range::new(0.0, 3.5), vec![0.5, 2.5, 3.2]),
    ];
    surfaces
        .into_iter()
        .zip(asked)
        .map(|(s, (us, places))| (s, us, places))
        .collect()
}

#[cfg(test)]
mod inclined_tests {
    use super::*;
    use crate::SurfaceEval;
    use pm_numerics::{LINEAR_RESOLUTION, part_bounds};
    use std::f64::consts::TAU;

    #[test]
    fn the_ellipse_is_the_common_rim_including_a_horizontal_cut() {
        for (mantle, cut, rim) in [oblique_rim(), inclined_cylinder(5.0, 3.0, 0.0)] {
            for t in part_bounds(0.0, TAU, 16) {
                let p = rim.eval(t);
                for surface in [&mantle, &cut] {
                    let uv = surface.uv_of(p, Vec2::ZERO).unwrap();
                    assert!(p.dist(surface.eval(uv.x, uv.y)) <= LINEAR_RESOLUTION);
                }
            }
        }
    }
}
