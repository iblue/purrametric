//! The fixtures of the tests of the evaluation of a blend surface, written from the surfaces the build makes: the
//! writer, its reader, and the checks that a fixture is still a valid surface of its definition. The format and why
//! there are two readers are described once, in the module of the fixtures of the geometry crate
//! (`blend_surface/fixtures.rs` there); the files lie beside it.
//!
//! A fixture does not depend on the bits of the build: the tests of the evaluation run on it as on any surface of its
//! definition. It is checked here for what makes it one (it puts itself together through the seam, and its cross
//! sections lie within the accuracy of the fit at the exact ones the build solves today), not for being what the build
//! would write today. Writing the files again is a deliberate step: when the layout of the data changes, or when the
//! check of validity fails, run `cargo test -p pm-geometric-algorithms blend_fixtures -- --ignored` and commit the
//! files it writes.

use std::f64::consts::PI;
use std::fmt::Write as _;
use std::hash::Hasher;
use std::sync::Arc;

use pm_geometry::{
    BlendBuild, BlendDefinition, BlendSection, BlendStart, BlendSupport, BlendSurface, Circle, Curve, CurveEval,
    Cylinder, DomainLimit, FitPoint, Frame, Law, Line, NormalSide, NurbsCurve, PIECE_POINTS, Pieces, Plane, Sample,
    SectionFit, SectionPoint, SplineEnds, Surface, SurfaceEval,
};
use pm_numerics::{
    BitHash, CORRECTOR_TARGET, Comparison, StableHasher, Vec2, Vec3, VectorSpace, compare_with_tolerance,
    largest_exact, sin_cos, sqrt,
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

/// How many places per chunk the round trip compares the derivatives of the surface read back with those of the
/// surface written: the ends and the inner places between; the bits of the data are compared in full besides.
const ROUND_TRIP_PLACES: usize = 16;

/// A plane through `origin` with the normal `normal`, its x axis any direction perpendicular to the normal: as the
/// tests of the geometry crate build their planes, so that the surfaces are those their tests ran on.
fn plane(origin: Vec3, normal: Vec3) -> Surface {
    Surface::Plane(Plane::new(
        Frame::new(origin, normal, normal.any_perpendicular()).expect("a frame"),
    ))
}

/// The cross section of a blend with a constant or varying radius.
fn circular(law: Law) -> Arc<BlendSection> {
    Arc::new(BlendSection::Circular(law))
}

/// The parameters of edge(t0) on both supports, as the operation finds them on the curves of the edge.
fn seeds(left: &Surface, right: &Surface, edge: &Curve, t0: f64) -> [Vec2; 2] {
    let p = edge.eval(t0);
    [left, right].map(|s| s.uv_of(p, Vec2::ZERO).expect("an analytic support"))
}

/// The front y = 0 and the top z = 10 of a box with their edge along x.
fn box_parts() -> (Surface, Surface, Curve) {
    let top = plane(Vec3::new(0.0, 0.0, 10.0), Vec3::Z);
    let front = plane(Vec3::ZERO, -Vec3::Y);
    (front, top, Curve::Line(Line::new(Vec3::new(0.0, 0.0, 10.0), Vec3::X)))
}

/// The mantle of radius 5 of a cylinder about z, its top z = 3 and the rim between them.
fn rim_parts() -> (Surface, Surface, Curve) {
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
fn round_and_hole() -> (Surface, Surface, Curve) {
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
    // The point of the generator at the angle of t and its derivative by t, in closed form (see the geometry crate).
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

/// The blend surface of `section` between `left` and `right` along `edge` over [t0, t1], started at the edge.
fn blend(
    (left, left_side): (Surface, NormalSide),
    (right, right_side): (Surface, NormalSide),
    section: Arc<BlendSection>,
    edge: Curve,
    (t0, t1): (f64, f64),
) -> BlendSurface {
    let start = BlendStart::Edge(seeds(&left, &right, &edge, t0));
    BlendSurface::new(
        BlendSupport::Surface(left, left_side),
        BlendSupport::Surface(right, right_side),
        section,
        edge,
        t0,
        t1,
        start,
    )
    .expect("a cross section everywhere")
}

/// The surfaces of the fixtures, by the names of their files: those the tests of the evaluation run on.
fn fixture_surfaces() -> Vec<(&'static str, BlendSurface)> {
    let (front, top, edge) = box_parts();
    let (mantle, rim_top, rim) = rim_parts();
    let (round, hole, hole_edge) = round_and_hole();
    let growing = Law::linear(vec![Sample { at: 0.0, value: 1.0 }, Sample { at: 1.0, value: 3.0 }]);
    let folding_floor = plane(Vec3::ZERO, Vec3::Z);
    let negative = |s: &Surface| (s.clone(), NormalSide::Negative);
    vec![
        (
            "box_round",
            blend(
                negative(&front),
                negative(&top),
                circular(Law::Constant(2.0)),
                edge.clone(),
                (0.0, 10.0),
            ),
        ),
        (
            "growing",
            blend(negative(&front), negative(&top), circular(growing), edge, (0.0, 10.0)),
        ),
        (
            "rim_round",
            blend(
                negative(&mantle),
                negative(&rim_top),
                circular(Law::Constant(1.0)),
                rim.clone(),
                (0.0, 2.0),
            ),
        ),
        (
            "closed_rim",
            blend(
                negative(&mantle),
                negative(&rim_top),
                circular(Law::Constant(1.0)),
                rim.clone(),
                (0.0, 2.0 * PI),
            ),
        ),
        (
            "closed_rim_of_one_and_a_half",
            blend(
                negative(&mantle),
                negative(&rim_top),
                circular(Law::Constant(1.5)),
                rim,
                (0.0, 2.0 * PI),
            ),
        ),
        (
            "hole_rim",
            blend(
                negative(&round),
                (hole, NormalSide::Positive),
                circular(Law::Constant(1.0)),
                hole_edge,
                (0.0, 44.0),
            ),
        ),
        (
            "folding",
            blend(
                negative(&mantle),
                (folding_floor, NormalSide::Positive),
                circular(Law::Constant(1.0)),
                Curve::Line(Line::new(Vec3::new(0.0, 5.0, 0.0), Vec3::X)),
                (0.0, 1.0),
            )
            .extended(0.0, 3.5),
        ),
    ]
}

/// The directory of the fixtures, beside their reader in the geometry crate.
fn fixture_directory() -> String {
    format!("{}/../geometry/src/blend_surface/fixtures", env!("CARGO_MANIFEST_DIR"))
}

/// The bit hash of a definition, which a fixture names.
fn definition_hash(definition: &BlendDefinition) -> u64 {
    let mut hasher = StableHasher::new();
    definition.bit_hash(&mut hasher);
    hasher.finish()
}

/// The hexadecimal field of a number: the bits of an `f64`.
fn field(x: f64) -> String {
    format!("{:016x}", x.to_bits())
}

/// The field of a limit: `-` for none, else the name of the limit ([`limit_name`]).
fn limit_field(limit: Option<DomainLimit>) -> &'static str {
    limit.map_or("-", limit_name)
}

/// The fields of a point, its 13 coordinates.
fn point_fields(p: &SectionPoint) -> String {
    (0..SectionPoint::COORDINATES)
        .map(|i| field(p.coordinate(i)))
        .collect::<Vec<_>>()
        .join(" ")
}

/// The fixture of `surface` (see the format in the geometry crate).
///
/// # Preconditions
/// The surface neither runs out nor continues its edge.
fn fixture_of(surface: &BlendSurface, name: &str) -> String {
    let data = surface.data();
    assert!(
        data.run_outs().iter().all(Option::is_none) && !data.continues(),
        "a fixture holds no run-outs and no continuation of the edge"
    );
    let mut out = format!("# The blend surface {name} as data, written by the tests of the geometric algorithms.\n");
    let ends = data.ends();
    let _ = writeln!(out, "definition {:016x}", definition_hash(surface.definition()));
    let _ = writeln!(
        out,
        "data {} {} {}",
        data.core(),
        limit_field(ends[0]),
        limit_field(ends[1])
    );
    for chunk in data.chunks() {
        let [left, right] = chunk.contact_error();
        let _ = writeln!(
            out,
            "chunk {} {} {} {} {} {}",
            field(chunk.lo()),
            field(chunk.hi()),
            limit_field(chunk.limit()),
            field(chunk.error()),
            field(left),
            field(right)
        );
        let _ = writeln!(out, "winding {}", point_fields(&chunk.winding()));
        let breaks: Vec<String> = chunk.spline().breaks().iter().map(|&b| field(b)).collect();
        let _ = writeln!(out, "breaks {}", breaks.join(" "));
        for piece in chunk.spline().coefficients() {
            let points: Vec<String> = piece.iter().map(point_fields).collect();
            let _ = writeln!(out, "piece {}", points.join(" "));
        }
    }
    out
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

/// The surface of `definition` with the data of the fixture `text`: the reader of the geometry crate in the same shape.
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

/// Whether two surfaces hold the same data, bit for bit: the same definition, the same chunks with the same fits, and
/// the same arc length of the edge.
fn same_data(a: &BlendSurface, b: &BlendSurface) -> bool {
    let (da, db) = (a.data(), b.data());
    a == b
        && (da.core(), da.ends(), da.chunks().len()) == (db.core(), db.ends(), db.chunks().len())
        && da.length().to_bits() == db.length().to_bits()
        && da.chunks().iter().zip(db.chunks()).all(|(x, y)| {
            (x.lo().to_bits(), x.hi().to_bits(), x.limit(), x.error().to_bits())
                == (y.lo().to_bits(), y.hi().to_bits(), y.limit(), y.error().to_bits())
                && x.contact_error().map(f64::to_bits) == y.contact_error().map(f64::to_bits)
                && point_bits(&x.winding()) == point_bits(&y.winding())
                && spline_bits(x.spline()) == spline_bits(y.spline())
        })
}

/// The bits of the coordinates of a point.
fn point_bits(p: &SectionPoint) -> Vec<u64> {
    (0..SectionPoint::COORDINATES)
        .map(|i| p.coordinate(i).to_bits())
        .collect()
}

/// The bits of the breaks and of the coefficients of a fit.
fn spline_bits(s: &Pieces<SectionPoint>) -> Vec<u64> {
    let breaks = s.breaks().iter().map(|b| b.to_bits());
    let coefficients = s
        .coefficients()
        .iter()
        .flat_map(|piece| piece.iter().flat_map(point_bits));
    breaks.chain(coefficients).collect()
}

#[test]
#[ignore = "writes the fixtures of the geometry crate: run when the layout of the data changes or a fixture is invalid"]
fn the_fixtures_are_written_from_the_surfaces_of_the_build() {
    for (name, surface) in fixture_surfaces() {
        let path = format!("{}/{name}.txt", fixture_directory());
        std::fs::write(&path, fixture_of(&surface, name)).expect("the directory of the fixtures");
    }
}

#[test]
fn a_fixture_written_and_read_again_is_the_surface_bit_for_bit() {
    for (name, surface) in fixture_surfaces() {
        let again = surface_from(surface.definition().clone(), &fixture_of(&surface, name));
        assert!(same_data(&again, &surface), "{name}");
        for chunk in surface.data().chunks() {
            for k in 0..=ROUND_TRIP_PLACES {
                let u = chunk.lo() + (chunk.hi() - chunk.lo()) * k as f64 / ROUND_TRIP_PLACES as f64;
                assert_eq!(
                    again.derivatives(u, 0.4, 2),
                    surface.derivatives(u, 0.4, 2),
                    "{name} at {u}"
                );
            }
        }
    }
}

#[test]
fn the_fixtures_are_valid_surfaces_of_their_definitions() {
    // At the middle of every span of every chunk, where the fit measured itself against the exact cross section: the
    // fitted circle and the contact points it carries against the exact cross section of today's build. The bound of
    // the circle is the true accuracy of a fit, not the accuracy it met there, because today's exact cross section
    // may lie elsewhere than the one the fit was measured against, by up to the target of its Newton; that of a
    // contact point is the error the chunk recorded for it, the largest over its exact cross sections.
    for (name, built) in fixture_surfaces() {
        let path = format!("{}/{name}.txt", fixture_directory());
        let text = std::fs::read_to_string(&path).expect("a fixture for every surface");
        let surface = surface_from(built.definition().clone(), &text);
        for chunk in surface.data().chunks() {
            for w in chunk.spline().breaks().windows(2) {
                let u = (w[0] + w[1]) / 2.0;
                let fitted = surface.fitted_point(u);
                let exact = built.section_at(u).expect("a cross section of the definition");
                // The measure of the fit: the centre and the axes together, a bound over all v.
                let deviation = fitted.centre.dist(exact.centre)
                    + sqrt((fitted.x - exact.x).dot(fitted.x - exact.x) + (fitted.y - exact.y).dot(fitted.y - exact.y));
                match compare_with_tolerance(deviation, pm_geometry::FIT_TRUE_ACCURACY, CORRECTOR_TARGET) {
                    Comparison::Less | Comparison::Within => {}
                    Comparison::Greater => panic!("{name} at {u}: the fit lies {deviation} off its cross section"),
                }
                for side in 0..2 {
                    // As the fit measures a contact point: on the support and on the fitted circle.
                    let (carried, on_circle) = surface.definition().carried_contact(&fitted, side);
                    let at = exact.contacts[side].position;
                    let off = largest_exact(
                        [carried.position.dist(at), on_circle.dist(at)],
                        0.0,
                        "distances, the largest of which bounds both; a tie changes nothing",
                    );
                    match compare_with_tolerance(off, chunk.contact_error()[side], CORRECTOR_TARGET) {
                        Comparison::Less | Comparison::Within => {}
                        Comparison::Greater => panic!(
                            "{name} at {u}: the contact point {side} lies {off} off, beyond the error of its chunk {}",
                            chunk.contact_error()[side]
                        ),
                    }
                }
            }
        }
    }
}
