//! Tests of the loft feature through several chains of curves of one sketch, each a section of its own: a sheet between
//! two splines of one 3D sketch along two guides, straight chains of a planar sketch, closed chains of a 3D sketch, the
//! order of the sections, what start and connections address, the names, and the choices that are no sections.

use std::sync::Arc;

use pm_analysis::prelude::*;
use pm_geometry::{CubicEnds, Frame};
use pm_naming::{Name, Reference, Token};
use pm_numerics::{LINEAR_RESOLUTION, Vec3, sqrt};
use pm_operations::LoftError;
use pm_sketch::{
    ControlPointSplineEntity, EntityGeometry, InterpolatingSplineEntity, LineEntity, Sketch, SketchEdit, SketchError,
};
use pm_topology::FaceId;

use crate::loft_tests::{
    above_top, assert_close, connectors_of, faces_with_role, loft_as, parallel_to, profile_point, reference,
    sheet_areas, sketch_on,
};
use crate::surface_tests::polyline;
use crate::tests::{Collect, created, rectangle, region_reference};
use crate::{
    BasePlane, Feature, FeatureError, LoftConnection, LoftFeature, LoftPoints, OperationError, ParameterError, Part,
    PlaneChoice, ProfileResult, SketchFeature,
};

/// The control points of the cubic on Front, in the coordinates of the sketch: x is x of the world, y its z.
const FRONT: [(f64, f64); 4] = [
    (-82.33394833948338, 0.0),
    (-46.70205258071979, 59.640222819074644),
    (46.7020525807198, 59.640222819074644),
    (82.3339483394834, 0.0),
];

/// The control points of the uniform clamped cubic `DEPTH` behind Front, about 5 outside the curve of [`FRONT`].
const OFFSET: [(f64, f64); 35] = [
    (-86.62623913421739, 2.564418017030739),
    (-85.45108293062695, 4.531384189471434),
    (-82.98046076812984, 8.344381378398703),
    (-78.93697548154817, 13.698048780199665),
    (-74.57966190516095, 18.683437184379763),
    (-69.93243622005069, 23.298753697697126),
    (-65.01922458270595, 27.542850673347534),
    (-59.863816476218574, 31.415175566897652),
    (-54.48974831392755, 34.91567759710944),
    (-48.92023000088105, 38.04469805492825),
    (-43.17810794106901, 40.80285353231009),
    (-37.285860884805494, 43.1909261178969),
    (-31.265619615080276, 45.20976602150775),
    (-25.1392034762199, 46.86021080231743),
    (-18.92816683965189, 48.14302133910302),
    (-12.653850792854206, 49.05883363526655),
    (-6.337436712575771, 49.608124358543186),
    (1.0784421340927558e-15, 49.79118807488823),
    (6.337436712575802, 49.60812435854315),
    (12.653850792854199, 49.05883363526659),
    (18.92816683965191, 48.14302133910303),
    (25.13920347621994, 46.86021080231744),
    (31.265619615080254, 45.20976602150771),
    (37.28586088480556, 43.19092611789696),
    (43.178107941068966, 40.802853532309946),
    (48.92023000088108, 38.044698054928425),
    (54.48974831392758, 34.91567759710932),
    (59.863816476218496, 31.41517556689775),
    (65.01922458270609, 27.542850673347434),
    (69.93243622005059, 23.29875369769723),
    (74.57966190516107, 18.68343718437965),
    (78.93697548154815, 13.698048780199743),
    (82.98046076812975, 8.344381378398644),
    (85.45108293062708, 4.531384189471468),
    (86.62623913421736, 2.5644180170307327),
];

/// How far behind Front the curve of [`OFFSET`] lies, at y = `DEPTH`.
const DEPTH: f64 = 6.0;

/// The middle fit points of the two splines of the 3D sketch, which join the ends of the curves of [`OFFSET`] and
/// [`FRONT`] on the left and on the right.
const MIDDLES: [Vec3; 2] = [
    Vec3::new(-83.05058467684205, 3.4501318166204147, 0.9908410304474806),
    Vec3::new(84.56793123760758, 3.4827999098091382, 0.0),
];

/// The number of places along a curve or a sheet at which a test compares or sums.
const SAMPLES: usize = 64;

/// Inserts a 3D sketch with the edits `edits` (in the coordinates of the world) and regenerates it; its index and the
/// names each edit created.
fn spatial_sketch(part: &mut Part, edits: &[SketchEdit]) -> (usize, Vec<Vec<Name>>) {
    let name = part.new_feature_name(Token::SpatialSketch);
    let world = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("the axes of the world");
    let (sketch, names) = Sketch::new_spatial(name.clone(), world)
        .edit(edits)
        .expect("the sketch solves");
    let at = part.insert(Feature::Sketch(SketchFeature::spatial(name, sketch)));
    part.regenerate(at).expect("the 3D sketch regenerates");
    (at, names)
}

/// The edits of the chains `chains` of lines, each through its corners in the order given and, for `true`, back to the
/// first: per chain its points, then its lines; and per chain the numbers of the edits of its lines.
fn chains_of_lines(chains: &[(&[Vec3], bool)]) -> (Vec<SketchEdit>, Vec<Vec<usize>>) {
    let mut edits = Vec::new();
    let mut lines = Vec::new();
    for &(corners, closed) in chains {
        let (first, n) = (edits.len(), corners.len());
        edits.extend(corners.iter().map(|&position| SketchEdit::AddPoint { position }));
        let count = if closed { n } else { n - 1 };
        lines.push((edits.len()..edits.len() + count).collect());
        edits.extend((0..count).map(|i| SketchEdit::AddEntity {
            geometry: EntityGeometry::Line(LineEntity {
                start: created(first + i),
                end: created(first + (i + 1) % n),
            }),
            construction: false,
        }));
    }
    (edits, lines)
}

/// The references to what the edits `edits` of the sketch at `at` created, whose names are `names`.
fn references(part: &Part, at: usize, names: &[Vec<Name>], edits: &[usize]) -> Vec<Reference> {
    edits.iter().map(|&edit| reference(part, at, &names[edit][0])).collect()
}

/// The point of the uniform clamped cubic B-spline of the control points `points` at `t` in [0, 1], by the recursion
/// of de Boor: the reference for the curves of the sketches.
fn cubic(points: &[(f64, f64)], t: f64) -> (f64, f64) {
    let spans = points.len() - 3;
    let knot = |i: usize| (i.saturating_sub(3).min(spans) as f64) / spans as f64;
    let span = 3 + ((t * spans as f64) as usize).min(spans - 1);
    let mut d: Vec<(f64, f64)> = points[span - 3..=span].to_vec();
    for r in 1..=3 {
        for j in (r..=3).rev() {
            let (lo, hi) = (knot(j + span - 3), knot(j + 1 + span - r));
            let a = (t - lo) / (hi - lo);
            d[j] = (d[j - 1].0 * (1.0 - a) + d[j].0 * a, d[j - 1].1 * (1.0 - a) + d[j].1 * a);
        }
    }
    d[3]
}

/// The point and the derivative at `t` in [0, 1] of the natural cubic spline through three points at centripetal
/// parameters, from the one second derivative that does not vanish, at the middle point: the reference for the splines
/// of the 3D sketch.
fn natural(points: [Vec3; 3], t: f64) -> (Vec3, Vec3) {
    let [a, b, c] = points;
    let (p, q) = (sqrt(a.dist(b)), sqrt(b.dist(c)));
    let (h, k) = (p / (p + q), q / (p + q));
    let bend = ((c - b) * (1.0 / k) - (b - a) * (1.0 / h)) * (3.0 / (h + k));
    let (from, to, width, s, rising) = match t < h {
        true => (a, b, h, t, true),
        false => (b, c, k, t - h, false),
    };
    // On either side the cubic term belongs to the bend at the middle point, which lies at its end or its start.
    let x = if rising { s } else { width - s };
    let sign = if rising { 1.0 } else { -1.0 };
    let point = from + (to - from) * (s / width) + bend * ((x * x * x / width - width * x) / 6.0);
    let derivative = (to - from) * (1.0 / width) + bend * (sign * (3.0 * x * x / width - width) / 6.0);
    (point, derivative)
}

/// The part with the curves of [`FRONT`] and [`OFFSET`] in two sketches and one 3D sketch of two splines that join
/// their ends on the left and on the right; the references to the two splines, and to the two curves.
fn frame_of_four() -> (Part, Vec<Reference>, Vec<Reference>) {
    let mut part = Part::new(Arc::new(Collect::default()));
    let mut guides = Vec::new();
    let back = parallel_to(&mut part, BasePlane::Front, -DEPTH);
    for (placement, points) in [(PlaneChoice::Base(BasePlane::Front), &FRONT[..]), (back, &OFFSET[..])] {
        let mut edits: Vec<SketchEdit> = points
            .iter()
            .map(|&(x, y)| SketchEdit::AddPoint {
                position: Vec3::new(x, y, 0.0),
            })
            .collect();
        edits.push(SketchEdit::AddEntity {
            geometry: EntityGeometry::ControlPointSpline(ControlPointSplineEntity {
                points: (0..points.len()).map(created).collect(),
                degree: 3,
                closed: false,
                knots: None,
            }),
            construction: false,
        });
        let (at, names) = sketch_on(&mut part, placement, &edits);
        guides.extend(references(&part, at, &names, &[points.len()]));
    }
    let mut edits = Vec::new();
    for side in splines() {
        let first = edits.len();
        edits.extend(side.map(|position| SketchEdit::AddPoint { position }));
        edits.push(SketchEdit::AddEntity {
            geometry: EntityGeometry::InterpolatingSpline(InterpolatingSplineEntity {
                points: (first..first + 3).map(created).collect(),
                ends: CubicEnds::Open([None, None]),
                nodes: None,
            }),
            construction: false,
        });
    }
    let (at, names) = spatial_sketch(&mut part, &edits);
    let sections = references(&part, at, &names, &[3, 7]);
    (part, sections, guides)
}

/// The fit points of the two splines of the 3D sketch of [`frame_of_four`], the left one from the back to the front,
/// the right one from the front to the back.
fn splines() -> [[Vec3; 3]; 2] {
    let front = |i: usize| Vec3::new(FRONT[i].0, 0.0, FRONT[i].1);
    let back = |i: usize| Vec3::new(OFFSET[i].0, DEPTH, OFFSET[i].1);
    [
        [back(0), MIDDLES[0], front(0)],
        [front(3), MIDDLES[1], back(OFFSET.len() - 1)],
    ]
}

/// The surface loft of `profile` along `guides` through `connections` from `start`, inserted and regenerated.
fn surface(
    part: &mut Part,
    profile: Vec<Reference>,
    start: Option<Reference>,
    connections: Vec<LoftConnection>,
    guides: Vec<Reference>,
) -> Result<usize, FeatureError> {
    let name = part.new_feature_name(Token::Loft);
    let result = ProfileResult::Surface;
    let feature = LoftFeature::new(name, profile, start, connections, guides, LoftPoints::NONE, result);
    let at = part.insert(Feature::Loft(feature));
    part.regenerate(at).map(|()| at).map_err(|f| f.error)
}

/// The farthest that one of `points` lies from the faces of the state after the feature at `at`.
fn farthest(part: &Part, at: usize, points: impl Iterator<Item = Vec3>) -> f64 {
    let world = part.state_after(at).expect("computed").world();
    let faces: Vec<FaceId> = world.faces().iter().map(|(id, _)| id).collect();
    points
        .map(|p| world.nearest_on_faces(p, &faces).expect("one nearest point").distance)
        .fold(0.0, f64::max)
}

/// The places in [0, 1] at which a test samples a curve, both ends among them.
fn places() -> impl Iterator<Item = f64> {
    (0..=SAMPLES).map(|i| i as f64 / SAMPLES as f64)
}

#[test]
fn two_splines_of_one_3d_sketch_loft_along_the_two_curves_that_join_their_ends() {
    let (part, sections, guides) = frame_of_four();
    for chosen in [&[][..], &[0], &[1], &[0, 1]] {
        let mut part = part.clone();
        let along = chosen.iter().map(|&g: &usize| guides[g].clone()).collect();
        let at = surface(&mut part, sections.clone(), None, Vec::new(), along).expect("the loft regenerates");
        assert_eq!(sheet_areas(&part, at).len(), 1, "one sheet along {chosen:?}");
        let world = part.state_after(at).expect("computed").world();
        let faces: Vec<FaceId> = world.faces().iter().map(|(id, _)| id).collect();
        assert_eq!(world.check_faces(&faces), Vec::new());
        for side in splines() {
            let off = farthest(&part, at, places().map(|t| natural(side, t).0));
            assert!(off <= LINEAR_RESOLUTION, "{off} off a section along {chosen:?}");
        }
        for &guide in chosen {
            let (points, y) = [(&FRONT[..], 0.0), (&OFFSET[..], DEPTH)][guide];
            let on = |t: f64| {
                let (x, z) = cubic(points, t);
                Vec3::new(x, y, z)
            };
            let off = farthest(&part, at, places().map(on));
            assert!(off <= LINEAR_RESOLUTION, "{off} off the guide {guide} along {chosen:?}");
        }
    }
}

#[test]
fn without_guides_the_sheet_between_two_splines_of_one_3d_sketch_is_ruled() {
    let (mut part, sections, _) = frame_of_four();
    let at = surface(&mut part, sections, None, Vec::new(), Vec::new()).expect("the loft regenerates");
    // The lines between points of equal parameter, the right spline run from the back to the front as the left one:
    // the area is the integral of |((1 − v) A′ + v B′) × (B − A)|, by the rule of Simpson in each spline span.
    let [left, right] = splines();
    let right = [right[2], right[1], right[0]];
    let knot = |[a, b, c]: [Vec3; 3]| sqrt(a.dist(b)) / (sqrt(a.dist(b)) + sqrt(b.dist(c)));
    let mut cuts = [0.0, knot(left), knot(right), 1.0];
    cuts.sort_by(f64::total_cmp);
    let simpson = |lo: f64, hi: f64, f: &dyn Fn(f64) -> f64| {
        let step = (hi - lo) / SAMPLES as f64;
        let weight = |i: usize| match i {
            0 | SAMPLES => 1.0,
            i if i % 2 == 1 => 4.0,
            _ => 2.0,
        };
        (0..=SAMPLES).map(|i| weight(i) * f(lo + i as f64 * step)).sum::<f64>() * step / 3.0
    };
    let across = |u: f64| {
        let ((a, along_a), (b, along_b)) = (natural(left, u), natural(right, u));
        simpson(0.0, 1.0, &|v| (along_a * (1.0 - v) + along_b * v).cross(b - a).length())
    };
    let area: f64 = cuts.windows(2).map(|w| simpson(w[0], w[1], &across)).sum();
    assert_close(sheet_areas(&part, at)[0], area);
}

#[test]
fn straight_chains_of_a_planar_sketch_loft_in_the_order_of_the_choice_under_names_of_their_own() {
    // Three parallel lines on Top, of the lengths 4, 2 and 4, 3 apart: the width between them is the natural cubic
    // through 4, 2 and 4, whose second derivative at the middle one is 3 / (2 · 3) · (2/3 + 2/3) = 2/3. It takes
    // 2/3 · 3³ / 24 on either side from the two trapezia of the area 9.
    let mut part = Part::new(Arc::new(Collect::default()));
    let line = |x: f64, half: f64| [Vec3::new(x, -half, 0.0), Vec3::new(x, half, 0.0)];
    let (a, b, c) = (line(0.0, 2.0), line(3.0, 1.0), line(6.0, 2.0));
    let (edits, lines) = chains_of_lines(&[(&b, false), (&c, false), (&a, false)]);
    let (at, names) = sketch_on(&mut part, PlaneChoice::Base(BasePlane::Top), &edits);
    let chosen = [lines[2][0], lines[0][0], lines[1][0]];
    let profile = references(&part, at, &names, &chosen);
    let lofted = loft_as(&mut part, profile, None, ProfileResult::Surface).expect("the loft regenerates");
    assert_close(sheet_areas(&part, lofted)[0], 2.0 * (9.0 - 0.75));
    let feature = part.features()[lofted].name().clone();
    let name = |role: Token, edits: &[usize]| {
        let sources = edits.iter().map(|&edit| names[edit][0].clone()).collect();
        Name::created(feature.clone(), role, sources)
    };
    assert_eq!(
        faces_with_role(&part, lofted, Token::Side),
        vec![name(Token::Side, &chosen)]
    );
    let world = part.state_after(lofted).expect("computed").world();
    let mut edges: Vec<Name> = world
        .edges()
        .iter()
        .map(|(id, _)| world.edge(id).name().expect("the edges of the state are named").clone())
        .collect();
    edges.sort();
    // The points of each chain are the two edits before its line.
    let ends = |back: usize| chosen.map(|line| line - back);
    let mut expected = vec![
        name(Token::StartEdge, &chosen[..1]),
        name(Token::EndEdge, &chosen[2..]),
        name(Token::SideEdge, &ends(2)),
        name(Token::SideEdge, &ends(1)),
    ];
    expected.sort();
    assert_eq!(edges, expected);
}

/// The corners of the square [-half, half]² at the height `z`, counterclockwise from its lower left one.
fn square(half: f64, z: f64) -> [Vec3; 4] {
    [(-half, -half), (half, -half), (half, half), (-half, half)].map(|(x, y)| Vec3::new(x, y, z))
}

/// A part with a 3D sketch of the squares of the sides 4 and 2 at the heights 1 and 11, each a closed chain; the index
/// of the sketch, the names of its edits and per square the edits of its lines.
fn squares_in_space() -> (Part, usize, Vec<Vec<Name>>, Vec<Vec<usize>>) {
    let mut part = Part::new(Arc::new(Collect::default()));
    let (edits, lines) = chains_of_lines(&[(&square(2.0, 1.0), true), (&square(1.0, 11.0), true)]);
    let (at, names) = spatial_sketch(&mut part, &edits);
    (part, at, names, lines)
}

/// The area of the walls between the squares of [`squares_in_space`]: four trapezia of the sides 4 and 2 and the slant
/// height √(10² + 1²).
fn walls_area() -> f64 {
    4.0 * (4.0 + 2.0) / 2.0 * sqrt(101.0)
}

#[test]
fn closed_chains_of_one_3d_sketch_loft_from_a_corner_and_through_a_connection_of_either() {
    let (part, sketch, names, lines) = squares_in_space();
    let profile = references(&part, sketch, &names, &lines.concat());
    // The points of the upper square are the four edits before its lines.
    let corner = |k: usize| reference(&part, sketch, &names[lines[1][0] - 4 + k][0]);
    let through = |of: [usize; 2]| LoftConnection {
        points: of
            .map(|line| profile_point(&part, sketch, &names[line][0], 0.0))
            .to_vec(),
    };
    let straight = through([lines[0][0], lines[1][0]]);
    for (start, connections) in [(None, vec![]), (Some(corner(2)), vec![]), (None, vec![straight])] {
        let mut part = part.clone();
        let at = surface(&mut part, profile.clone(), start, connections, Vec::new()).expect("the loft regenerates");
        assert_close(sheet_areas(&part, at)[0], walls_area());
        assert_eq!(faces_with_role(&part, at, Token::Side).len(), 4);
        let connectors = connectors_of(&part, at);
        assert!(connectors.closed);
        let heights: Vec<f64> = connectors
            .outlines
            .iter()
            .map(|outline| outline[0].position.z)
            .collect();
        assert_eq!(heights, vec![1.0, 11.0], "an outline per chain");
    }
    // Both points on the lower square: the second is none of the second section.
    let mut part = part.clone();
    let crossed = through([lines[0][0], lines[0][1]]);
    let error = surface(&mut part, profile, None, vec![crossed], Vec::new()).expect_err("off its section");
    assert!(
        matches!(
            error,
            FeatureError::Parameter(ParameterError::ConnectionNotOnSection { connection: 0 })
        ),
        "{error:?}"
    );
}

#[test]
fn an_open_chain_beside_a_closed_one_of_the_same_sketch_fails() {
    let (mut part, sketch, names, lines) = squares_in_space();
    let mut chosen = lines.concat();
    chosen.pop();
    let profile = references(&part, sketch, &names, &chosen);
    let error = loft_as(&mut part, profile, None, ProfileResult::Surface).expect_err("open and closed");
    assert!(
        matches!(error, FeatureError::Parameter(ParameterError::SectionsOpenAndClosed)),
        "{error:?}"
    );
}

#[test]
fn one_chain_of_a_sketch_is_one_section_and_three_curves_at_a_point_are_none() {
    let (mut part, sketch, names, lines) = squares_in_space();
    let profile = references(&part, sketch, &names, &lines[0]);
    let error = loft_as(&mut part, profile, None, ProfileResult::Surface).expect_err("one section");
    assert!(
        matches!(error, FeatureError::Parameter(ParameterError::TooFewSections)),
        "{error:?}"
    );
    let ends = [Vec3::ZERO, Vec3::X, Vec3::Y, Vec3::Z];
    let mut edits: Vec<SketchEdit> = ends.map(|position| SketchEdit::AddPoint { position }).to_vec();
    edits.extend((1..4).map(|end| SketchEdit::AddEntity {
        geometry: EntityGeometry::Line(LineEntity {
            start: created(0),
            end: created(end),
        }),
        construction: false,
    }));
    let mut part = Part::new(Arc::new(Collect::default()));
    let (sketch, names) = spatial_sketch(&mut part, &edits);
    let profile = references(&part, sketch, &names, &[4, 5, 6]);
    let error = loft_as(&mut part, profile, None, ProfileResult::Surface).expect_err("a branch");
    assert!(
        matches!(error, FeatureError::Sketch(SketchError::NotAChain(_))),
        "{error:?}"
    );
}

#[test]
fn chains_that_cross_without_a_common_point_are_two_sections_that_do_not_loft() {
    // Two diagonals of a square, once in one plane and once with the ends of the second bent up beside the first: their
    // centroids are one point, so the second lies in every plane through the first. The second is two lines of unequal
    // length, whose centroid carries a rounding: it gives the loft no direction.
    let places = [Vec3::ZERO, Vec3::new(0.1, 0.7, 0.3), Vec3::new(1234.1, -77.7, 5.3)];
    for (rise, at) in [0.0, 1.0].into_iter().flat_map(|rise| places.map(|at| (rise, at))) {
        let diagonal = [Vec3::new(-1.0, -1.0, 0.0), Vec3::new(1.0, 1.0, 0.0)].map(|p| p + at);
        let [start, end] = [Vec3::new(-1.0, 1.0, -rise), Vec3::new(1.0, -1.0, rise)].map(|p| p + at);
        let other = [start, start + (end - start) * 0.3, end];
        let (edits, lines) = chains_of_lines(&[(&diagonal, false), (&other, false)]);
        let mut part = Part::new(Arc::new(Collect::default()));
        let (sketch, names) = spatial_sketch(&mut part, &edits);
        let profile = references(&part, sketch, &names, &lines.concat());
        let error = loft_as(&mut part, profile, None, ProfileResult::Surface).expect_err("the lines cross");
        let FeatureError::Operation(failure) = &error else {
            panic!("{error:?}");
        };
        let expected = OperationError::Loft(Box::new(LoftError::TooShort(1)));
        assert_eq!(failure.error, expected, "rise {rise} at {at:?}");
    }
    // A line and a bent chain through one point of it, off the middle of either, where neither plane holds the course.
    let line = [Vec3::new(0.0, -1.0, 0.0), Vec3::new(0.0, 3.0, 0.0)];
    let bent = [Vec3::new(2.0, -2.0, 1.0), Vec3::ZERO, Vec3::new(2.0, 2.0, -1.0)];
    let (edits, lines) = chains_of_lines(&[(&line, false), (&bent, false)]);
    let mut part = Part::new(Arc::new(Collect::default()));
    let (sketch, names) = spatial_sketch(&mut part, &edits);
    let profile = references(&part, sketch, &names, &lines.concat());
    let error = loft_as(&mut part, profile, None, ProfileResult::Surface).expect_err("the chains cross");
    assert!(
        matches!(&error, FeatureError::Operation(failure)
            if matches!(&failure.error, OperationError::Loft(e) if matches!(**e, LoftError::Folds { .. }))),
        "{error:?}"
    );
}

#[test]
fn bent_chains_of_a_planar_sketch_lie_in_one_plane_and_the_failure_names_the_curve() {
    let mut part = Part::new(Arc::new(Collect::default()));
    let bent = |x: f64| [(x, 0.0), (x + 1.0, 1.0), (x, 2.0)].map(|(x, y)| Vec3::new(x, y, 0.0));
    let (edits, lines) = chains_of_lines(&[(&bent(0.0), false), (&bent(5.0), false)]);
    let (sketch, names) = sketch_on(&mut part, PlaneChoice::Base(BasePlane::Top), &edits);
    let profile = references(&part, sketch, &names, &lines.concat());
    let error = loft_as(&mut part, profile, None, ProfileResult::Surface).expect_err("one plane");
    let FeatureError::Operation(failure) = &error else {
        panic!("{error:?}");
    };
    assert_eq!(failure.error, OperationError::Loft(Box::new(LoftError::TooShort(1))));
    assert_eq!(failure.objects, vec![names[lines[1][0]][0].clone()]);
}

#[test]
fn a_chain_of_a_sketch_of_two_and_one_of_another_sketch_loft_in_the_order_of_the_choice() {
    // Two lines of a 3D sketch at the heights 0 and 10 and one of a planar sketch between them, all of the length 4 in
    // the plane x = 0: a rectangle of the height 10 where the planar one is chosen second.
    let mut part = Part::new(Arc::new(Collect::default()));
    let line = |z: f64| [Vec3::new(0.0, 0.0, z), Vec3::new(0.0, 4.0, z)];
    let (edits, lines) = chains_of_lines(&[(&line(0.0), false), (&line(10.0), false)]);
    let (spatial, names) = spatial_sketch(&mut part, &edits);
    let plane = above_top(&mut part, 5.0);
    let (planar, between) = sketch_on(&mut part, plane, &polyline(&[(0.0, 0.0), (0.0, 4.0)]));
    let mut profile = references(&part, spatial, &names, &lines.concat());
    profile.insert(1, reference(&part, planar, &between[2][0]));
    let at = loft_as(&mut part, profile, None, ProfileResult::Surface).expect("the loft regenerates");
    assert_close(sheet_areas(&part, at)[0], 40.0);
}

#[test]
fn a_region_and_a_curve_of_one_sketch_are_no_two_sections() {
    let mut part = Part::new(Arc::new(Collect::default()));
    let (at, names) = sketch_on(
        &mut part,
        PlaneChoice::Base(BasePlane::Top),
        &rectangle(0.0, 0.0, 2.0, 2.0),
    );
    let sketch = part.features()[at].name().clone();
    let profile = vec![region_reference(&part, at, 0), reference(&part, at, &names[4][0])];
    let error = loft_as(&mut part, profile, None, ProfileResult::Surface).expect_err("a region and a curve");
    assert!(
        matches!(&error, FeatureError::Parameter(ParameterError::SectionNotConnected { sketch: s }) if *s == sketch),
        "{error:?}"
    );
}
