//! The fixtures of the tests of the evaluation of a blend surface, written from the surfaces the build makes: the
//! writer, and the checks that a fixture read back is the surface written and still a valid surface of its definition.
//! The format and the reader are those of the geometry crate (`test_support::blend_fixtures` there, with the feature
//! `test-support`); the files lie beside the reader.
//!
//! A fixture does not depend on what the build computes today: the tests of the evaluation run on it as on any surface
//! of its definition. It is checked here for what makes it one (it puts itself together through the seam, and its cross
//! sections lie within the accuracy of the fit at the exact ones the build solves today), not for being what the build
//! would write today. Writing the files again is a deliberate step: when the layout of the data changes, or when the
//! check of validity fails, run `cargo test -p pm-geometric-algorithms blend_fixtures -- --ignored` and commit the
//! files it writes.

use std::f64::consts::PI;
use std::fmt::Write as _;
use std::sync::Arc;

use pm_geometry::test_support::blend_fixtures::{
    box_parts, circular, limit_name, rim_parts, round_and_hole, seeds, surface_from,
};
use pm_geometry::test_support::{check_same_derivatives, plane, same_value};
use pm_geometry::{
    BlendSection, BlendStart, BlendSupport, BlendSurface, Curve, DomainLimit, FitPoint, Law, Line, NormalSide, Pieces,
    Sample, SectionPoint, Surface, SurfaceEval,
};
use pm_numerics::{CORRECTOR_TARGET, Comparison, Vec3, compare_with_tolerance, largest_exact, sqrt};

use crate::GeometricAlgorithmsBlendSurface;

/// How many places per chunk the round trip compares the derivatives of the surface read back with those of the
/// surface written: the ends and the inner places between; the data are compared in full besides ([`same_data`]).
const ROUND_TRIP_PLACES: usize = 16;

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

/// How far the fixtures of the blends of an open edge whose cross sections move reach beyond the end t1 of their edge
/// (`growing`, `hole_rim`, and `box_round_beyond` and `rim_round_beyond` beside the rounds whose data end at t1), in
/// lengths of [t0, t1]: a third, as far as the test of the evaluation of the contact curves on the supports reaches
/// into the chunks of the fit beyond the edge.
const BEYOND_THE_EDGE_DIVISOR: f64 = 3.0;

/// `surface` extended to [t0, t1 + (t1 − t0) / [`BEYOND_THE_EDGE_DIVISOR`]]: the same surface with the chunks beyond
/// the end of its edge up to that window, the bits of its core unchanged.
fn beyond_the_edge(surface: BlendSurface) -> BlendSurface {
    let (t0, t1) = surface.range();
    let reach = (t1 - t0) / BEYOND_THE_EDGE_DIVISOR;
    surface.extended(t0, t1 + reach)
}

/// The surfaces of the fixtures, by the names of their files: those the tests of the evaluation run on.
fn fixture_surfaces() -> Vec<(&'static str, BlendSurface)> {
    let (front, top, edge) = box_parts();
    let (mantle, rim_top, rim) = rim_parts();
    let (round, hole, hole_edge) = round_and_hole();
    let growing = Law::linear(Sample { at: 0.0, value: 1.0 }, Sample { at: 1.0, value: 3.0 });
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
            "box_round_beyond",
            beyond_the_edge(blend(
                negative(&front),
                negative(&top),
                circular(Law::Constant(2.0)),
                edge.clone(),
                (0.0, 10.0),
            )),
        ),
        (
            "growing",
            beyond_the_edge(blend(
                negative(&front),
                negative(&top),
                circular(growing),
                edge,
                (0.0, 10.0),
            )),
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
            "rim_round_beyond",
            beyond_the_edge(blend(
                negative(&mantle),
                negative(&rim_top),
                circular(Law::Constant(1.0)),
                rim.clone(),
                (0.0, 2.0),
            )),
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
            beyond_the_edge(blend(
                negative(&round),
                (hole, NormalSide::Positive),
                circular(Law::Constant(1.0)),
                hole_edge,
                (0.0, 44.0),
            )),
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
    format!(
        "{}/../geometry/src/test_support/blend_fixtures",
        env!("CARGO_MANIFEST_DIR")
    )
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
    let _ = writeln!(
        out,
        "data {} {} {}",
        data.core(),
        limit_field(ends[0]),
        limit_field(ends[1])
    );
    for chunk in data.chunks() {
        let [left, right] = chunk.contact_error().map(|error| error.off);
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

/// Whether two surfaces hold the same data: the same definition, the same chunks with the same limits and fits, and
/// the same arc length of the edge; every number of the data the same value ([`same_value`]).
fn same_data(a: &BlendSurface, b: &BlendSurface) -> bool {
    let (da, db) = (a.data(), b.data());
    a == b
        && (da.core(), da.ends(), da.chunks().len()) == (db.core(), db.ends(), db.chunks().len())
        && same_value(da.length(), db.length())
        && da.chunks().iter().zip(db.chunks()).all(|(x, y)| {
            x.limit() == y.limit()
                && same_value(x.lo(), y.lo())
                && same_value(x.hi(), y.hi())
                && same_value(x.error(), y.error())
                && x.contact_error()
                    .iter()
                    .zip(y.contact_error())
                    .all(|(p, q)| same_value(p.off, q.off))
                && same_point(&x.winding(), &y.winding())
                && same_spline(x.spline(), y.spline())
        })
}

/// Whether two points of a cross section hold the same coordinates ([`same_value`]).
fn same_point(p: &SectionPoint, q: &SectionPoint) -> bool {
    (0..SectionPoint::COORDINATES).all(|i| same_value(p.coordinate(i), q.coordinate(i)))
}

/// Whether two fits have as many pieces with the same breaks ([`same_value`]) and coefficients ([`same_point`]).
fn same_spline(a: &Pieces<SectionPoint>, b: &Pieces<SectionPoint>) -> bool {
    a.breaks().len() == b.breaks().len()
        && a.breaks().iter().zip(b.breaks()).all(|(x, y)| same_value(*x, *y))
        && a.coefficients()
            .iter()
            .zip(b.coefficients())
            .all(|(x, y)| x.iter().zip(y).all(|(p, q)| same_point(p, q)))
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
fn a_fixture_written_and_read_again_is_the_surface() {
    // The data and the derivatives within the accuracy of a measurement.
    for (name, surface) in fixture_surfaces() {
        let again = surface_from(surface.definition().clone(), &fixture_of(&surface, name));
        assert!(same_data(&again, &surface), "{name}");
        for chunk in surface.data().chunks() {
            for k in 0..=ROUND_TRIP_PLACES {
                let u = chunk.lo() + (chunk.hi() - chunk.lo()) * k as f64 / ROUND_TRIP_PLACES as f64;
                check_same_derivatives(
                    &again.derivatives(u, 0.4, 2),
                    &surface.derivatives(u, 0.4, 2),
                    &format!("{name} at {u}"),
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
                    match compare_with_tolerance(off, chunk.contact_error()[side].off, CORRECTOR_TARGET) {
                        Comparison::Less | Comparison::Within => {}
                        Comparison::Greater => panic!(
                            "{name} at {u}: the contact point {side} lies {off} off, beyond the error of its chunk {}",
                            chunk.contact_error()[side].off
                        ),
                    }
                }
            }
        }
    }
}
