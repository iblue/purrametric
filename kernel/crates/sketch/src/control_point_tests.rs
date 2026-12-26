//! Tests of splines by control points: their curves and control polygons, the points they lose, their pieces.

use pm_geometric_algorithms::prelude::*;
use pm_geometry::{Curve, CurveEval};
use pm_naming::Name;
use pm_numerics::Vec3;

use crate::constraint::{Constraint, GeometricConstraint};
use crate::edit::{SketchEdit, SplitPlace};
use crate::entity::{ControlPointSplineEntity, EntityGeometry, LineEntity};
use crate::error::SketchError;
use crate::sketch::Sketch;
use crate::test_support::{SOLVED, build, created, entity_id, ground, line_edits, named, position, sketch_name};

/// How far a piece may lie from the curve it was cut from, in mm: far below the linear resolution, as it is the same
/// polynomial up to the rounding of the knot insertion.
const EXACT: f64 = 1e-10;

/// The edits of a spline by control points through `points` of `degree`, its points first, then the spline: the
/// points are the edits 0 to n − 1, the spline n.
fn spline_edits(points: &[Vec3], degree: usize, closed: bool, knots: Option<Vec<f64>>) -> Vec<SketchEdit> {
    let mut edits: Vec<SketchEdit> = points
        .iter()
        .map(|&position| SketchEdit::AddPoint { position })
        .collect();
    edits.push(SketchEdit::AddEntity {
        geometry: EntityGeometry::ControlPointSpline(ControlPointSplineEntity {
            points: (0..points.len()).map(|i| created(i, 0)).collect(),
            degree,
            closed,
            knots,
        }),
        construction: false,
    });
    edits
}

/// The six control points of the open spline of the tests, a wave along x.
fn wave() -> [Vec3; 6] {
    [
        Vec3::new(0.0, 0.0, 0.0),
        Vec3::new(2.0, 4.0, 0.0),
        Vec3::new(5.0, 5.0, 0.0),
        Vec3::new(8.0, -1.0, 0.0),
        Vec3::new(11.0, 0.0, 0.0),
        Vec3::new(13.0, 3.0, 0.0),
    ]
}

/// The curve of the entity `name` of `s`.
fn curve_of(s: &Sketch, name: &Name) -> crate::EntityCurve {
    s.entity_curve(entity_id(s, name)).expect("valid").expect("a curve")
}

/// The spline `name` of `s`.
fn spline_of(s: &Sketch, name: &Name) -> ControlPointSplineEntity<crate::SketchPointId> {
    match &s.entity(entity_id(s, name)).geometry {
        EntityGeometry::ControlPointSpline(spline) => spline.clone(),
        other => panic!("{} is a spline by control points, got {other:?}", name.to_text()),
    }
}

/// The construction lines of `s` as pairs of the names of their points, each in the order of its points.
fn legs(s: &Sketch) -> Vec<[Name; 2]> {
    s.entities()
        .filter_map(|(_, e)| match (&e.geometry, e.construction) {
            (EntityGeometry::Line(l), true) => Some([s.point(l.start).name.clone(), s.point(l.end).name.clone()]),
            _ => None,
        })
        .collect()
}

/// The names of the points of the spline `name` of `s`, in its order.
fn point_names(s: &Sketch, name: &Name) -> Vec<Name> {
    spline_of(s, name)
        .points
        .iter()
        .map(|&p| s.point(p).name.clone())
        .collect()
}

/// The pairs of neighbouring names, of a closed polygon the last and the first too.
fn neighbours(names: &[Name], closed: bool) -> Vec<[Name; 2]> {
    let mut pairs: Vec<[Name; 2]> = names.windows(2).map(|w| [w[0].clone(), w[1].clone()]).collect();
    if closed {
        pairs.push([names[names.len() - 1].clone(), names[0].clone()]);
    }
    pairs
}

/// The largest distance of the curve of `piece` across the curve `whole` of `of`: what a projection, exact to the linear
/// resolution along a curve, leaves along it does not count.
fn off(piece: &Sketch, name: &Name, of: &Sketch, whole: &Name) -> f64 {
    let (part, whole) = (curve_of(piece, name), curve_of(of, whole));
    (0..=200)
        .map(|i| {
            let p = part.curve.eval(part.t0 + (part.t1 - part.t0) * f64::from(i) / 200.0);
            let (t, _) = whole.curve.project(p, whole.t0, whole.t1);
            let along = whole.curve.derivative(t);
            (p - whole.curve.eval(t)).cross(along).length() / along.length()
        })
        .fold(0.0, f64::max)
}

#[test]
fn the_curve_runs_from_the_first_control_point_to_the_last_along_its_polygon() {
    let points = wave();
    let (s, c) = build(&spline_edits(&points, 3, false, None));
    let spline = &c[6][0];
    let curve = curve_of(&s, spline);
    assert!(matches!(curve.curve, Curve::Nurbs(_)));
    assert_eq!((curve.t0, curve.t1, curve.closed), (0.0, 1.0, false));
    assert!(curve.curve.eval(0.0).dist(points[0]) < 1e-12);
    assert!(curve.curve.eval(1.0).dist(points[5]) < 1e-12);
    // Uniform knots over three spans: at the start the derivative is p / (1/3) times the first leg.
    assert!(curve.curve.derivative(0.0).dist((points[1] - points[0]) * 9.0) < 1e-9);
    // Adding it added its control polygon, a construction line between each two neighbours.
    let names: Vec<Name> = (0..6).map(|i| c[i][0].clone()).collect();
    assert_eq!(legs(&s), neighbours(&names, false));
    assert_eq!(c[6].len(), 6, "the spline and its five legs");
}

#[test]
fn a_closed_spline_by_control_points_closes_its_polygon_and_bounds_its_inside() {
    let points = [
        Vec3::new(0.0, 0.0, 0.0),
        Vec3::new(10.0, 0.0, 0.0),
        Vec3::new(10.0, 8.0, 0.0),
        Vec3::new(4.0, 10.0, 0.0),
        Vec3::new(-2.0, 6.0, 0.0),
    ];
    let (s, c) = build(&spline_edits(&points, 3, true, None));
    let curve = curve_of(&s, &c[5][0]);
    assert!(curve.closed);
    assert!(curve.curve.eval(0.0).dist(curve.curve.eval(1.0)) < 1e-12);
    let names: Vec<Name> = (0..5).map(|i| c[i][0].clone()).collect();
    assert_eq!(legs(&s), neighbours(&names, true));
    // The legs are construction lines: the spline alone bounds a region.
    let regions = s.regions().expect("regions");
    assert_eq!(regions.len(), 1);
    assert!(regions[0].loops[0].signed_area().expect("converges") > 0.0);
}

#[test]
fn too_few_points_knots_that_do_not_fit_or_a_point_twice_are_degenerate() {
    let spline = |points: Vec<u32>, degree, closed, knots| {
        EntityGeometry::ControlPointSpline(ControlPointSplineEntity {
            points,
            degree,
            closed,
            knots,
        })
    };
    assert!(!spline(vec![1, 2, 3, 4, 5], 3, false, None).is_degenerate());
    assert!(!spline(vec![1, 2, 3], 2, false, None).is_degenerate());
    assert!(!spline(vec![1, 2, 3, 4], 3, true, None).is_degenerate());
    // A cubic of three points, a parabola of four (C1 at its inner knot), a closed parabola, too few for a closed one.
    assert!(spline(vec![1, 2, 3], 3, false, None).is_degenerate());
    assert!(spline(vec![1, 2, 3, 4], 2, false, None).is_degenerate());
    assert!(spline(vec![1, 2, 3, 4], 2, true, None).is_degenerate());
    assert!(spline(vec![1, 2, 3], 2, true, None).is_degenerate());
    // Knots of another number of points, beyond [0, 1], or falling.
    let knots = |k: &[f64]| Some(k.to_vec());
    let open = [0.0, 0.0, 0.0, 0.0, 0.4, 1.0, 1.0, 1.0, 1.0];
    assert!(!spline(vec![1, 2, 3, 4, 5], 3, false, knots(&open)).is_degenerate());
    assert!(spline(vec![1, 2, 3, 4, 5, 6], 3, false, knots(&open)).is_degenerate());
    let beyond = [0.0, 0.0, 0.0, 0.0, 0.4, 2.0, 2.0, 2.0, 2.0];
    assert!(spline(vec![1, 2, 3, 4, 5], 3, false, knots(&beyond)).is_degenerate());
    assert!(spline(vec![1, 2, 3, 4, 5], 3, true, knots(&[0.0, 0.5, 0.25, 0.75, 0.9, 1.0])).is_degenerate());
    assert!(spline(vec![1, 2, 3, 2, 5], 3, false, None).is_degenerate());
}

#[test]
fn a_control_point_deleted_takes_one_knot_and_its_neighbours_get_a_leg() {
    // Own knots: the Greville abscissa of the third point is (0 + 0.3 + 0.6) / 3 = 0.3, the knot that goes.
    let knots = vec![0.0, 0.0, 0.0, 0.0, 0.3, 0.6, 1.0, 1.0, 1.0, 1.0];
    let (s, c) = build(&spline_edits(&wave(), 3, false, Some(knots)));
    let spline = &c[6][0];
    let (s, _) = s
        .edit(&[SketchEdit::RemovePoint { point: named(&c[2][0]) }])
        .expect("deletes");
    let left = spline_of(&s, spline);
    assert_eq!(left.degree, 3);
    assert_eq!(left.knots, Some(vec![0.0, 0.0, 0.0, 0.0, 0.6, 1.0, 1.0, 1.0, 1.0]));
    let names = point_names(&s, spline);
    assert_eq!(names, [0, 1, 3, 4, 5].map(|i| c[i][0].clone()));
    assert_eq!(legs(&s).len(), 4);
    for pair in neighbours(&names, false) {
        assert!(legs(&s).contains(&pair), "a leg on {pair:?}");
    }
    // Uniform knots stay uniform; down to four points a cubic, below that the degree follows the points.
    let (s, c) = build(&spline_edits(&wave(), 3, false, None));
    let spline = &c[6][0];
    let mut s = s;
    for (k, degree) in [(1, 3), (2, 3), (3, 2), (4, 1)] {
        (s, _) = s
            .edit(&[SketchEdit::RemovePoint { point: named(&c[k][0]) }])
            .expect("deletes");
        let left = spline_of(&s, spline);
        assert_eq!((left.degree, left.knots.clone()), (degree, None));
        assert!(s.entity_curve(entity_id(&s, spline)).is_ok());
    }
    // A line of two control points needs both.
    let (s, _) = s
        .edit(&[SketchEdit::RemovePoint { point: named(&c[0][0]) }])
        .expect("deletes");
    assert!(s.object(spline).is_err());
}

#[test]
fn a_closed_spline_that_loses_its_knot_at_0_starts_at_the_next_one() {
    // The fourth point acts most at (0.8 + 1 + 1.2) / 3 = 1, which is 0 around the period.
    let spline = ControlPointSplineEntity {
        points: vec![10, 11, 12, 13, 14],
        degree: 3,
        closed: true,
        knots: Some(vec![0.0, 0.2, 0.4, 0.6, 0.8, 1.0]),
    };
    let left = spline.without(3).expect("four points are enough");
    assert_eq!(left.points, [11, 12, 14, 10]);
    let knots = left.knots.clone().expect("its own");
    // Moved by the knot at 0.2, up to the rounding of the differences.
    for (k, expected) in knots.iter().zip([0.0, 0.2, 0.4, 0.6, 1.0]) {
        assert!((k - expected).abs() < 1e-15, "{knots:?}");
    }
    assert!(left.has_valid_knots());
    // The last point acts most at 1.2, 0.2 around the period: the knot there goes, and nothing moves.
    let left = spline.without(4).expect("four points are enough");
    assert_eq!(left.points, [10, 11, 12, 13]);
    assert_eq!(left.knots, Some(vec![0.0, 0.4, 0.6, 0.8, 1.0]));
}

#[test]
fn the_pieces_of_a_split_spline_are_its_curve_and_stay_curvature_continuous_at_the_cut() {
    let (s, c) = build(&spline_edits(&wave(), 3, false, None));
    let spline = c[6][0].clone();
    let at = curve_of(&s, &spline).curve.eval(0.45);
    let (cut, made) = s
        .edit(&[SketchEdit::Split {
            entity: named(&spline),
            at: SplitPlace::Nearest(at),
        }])
        .expect("splits");
    let pieces: Vec<Name> = made[0]
        .iter()
        .filter(|name| {
            cut.object(name).is_ok_and(|_| {
                cut.entities()
                    .any(|(_, e)| e.name == **name && matches!(e.geometry, EntityGeometry::ControlPointSpline(_)))
            })
        })
        .cloned()
        .collect();
    assert_eq!(pieces.len(), 2);
    for piece in &pieces {
        assert!(
            off(&cut, piece, &s, &spline) < EXACT,
            "{} off the curve",
            piece.to_text()
        );
        let names = point_names(&cut, piece);
        for pair in neighbours(&names, false) {
            assert!(legs(&cut).contains(&pair), "a leg on {pair:?}");
        }
    }
    // The ends of the original stay the ends of the pieces; their neighbours, far from the cut, stay as well.
    let (first, second) = (point_names(&cut, &pieces[0]), point_names(&cut, &pieces[1]));
    assert_eq!((&first[0], &second[second.len() - 1]), (&c[0][0], &c[5][0]));
    assert_eq!(first[1], c[1][0]);
    assert_eq!(second[second.len() - 2], c[4][0]);
    // The pieces are curvature continuous at the cut, which holds their tangents; the old legs no piece has are gone.
    let continuous = cut.constraints().filter(|(_, k)| {
        matches!(
            k.constraint,
            Constraint::Geometric(GeometricConstraint::CurvatureContinuous { .. })
        )
    });
    assert_eq!(continuous.count(), 1);
    assert_eq!(
        legs(&cut).len(),
        first.len() - 1 + second.len() - 1,
        "the legs of both pieces and no others"
    );
}

#[test]
fn a_spline_deleted_takes_its_polygon_and_its_points_that_nothing_else_uses() {
    let mut edits = spline_edits(&wave(), 3, false, None);
    // A line of the user from the last point on keeps that point.
    edits.push(SketchEdit::AddPoint {
        position: Vec3::new(20.0, 3.0, 0.0),
    });
    edits.push(SketchEdit::AddEntity {
        geometry: EntityGeometry::Line(LineEntity {
            start: created(5, 0),
            end: created(7, 0),
        }),
        construction: false,
    });
    let (s, c) = build(&edits);
    let (s, _) = s
        .edit(&[SketchEdit::RemoveEntity {
            entity: named(&c[6][0]),
        }])
        .expect("deletes");
    assert!(legs(&s).is_empty());
    assert!((0..5).all(|i| s.object(&c[i][0]).is_err()));
    assert!(s.object(&c[5][0]).is_ok());
}

#[test]
fn a_spline_by_control_points_lies_in_space_in_a_spatial_sketch() {
    let points = [
        Vec3::new(0.0, 0.0, 0.0),
        Vec3::new(3.0, 1.0, 4.0),
        Vec3::new(6.0, -2.0, 5.0),
        Vec3::new(9.0, 0.0, 1.0),
    ];
    let (s, c) = Sketch::new_spatial(sketch_name(), ground())
        .edit(&spline_edits(&points, 3, false, None))
        .expect("solves");
    let curve = curve_of(&s, &c[4][0]);
    // One span: the cubic Bézier curve of its points, its middle the mean (1, 3, 3, 1) / 8.
    let middle = (points[0] + points[1] * 3.0 + points[2] * 3.0 + points[3]) * (1.0 / 8.0);
    assert!(curve.curve.eval(0.5).dist(middle) < 1e-12);
    assert!(position(&s, &c[1][0]).dist(points[1]) < 1e-12);
    assert_eq!(legs(&s).len(), 3);
}

/// The splines by control points among the names `made` in `s`.
fn splines_among(s: &Sketch, made: &[Name]) -> Vec<Name> {
    made.iter()
        .filter(|name| {
            s.entities()
                .any(|(_, e)| e.name == **name && matches!(e.geometry, EntityGeometry::ControlPointSpline(_)))
        })
        .cloned()
        .collect()
}

#[test]
fn the_polygon_of_a_spline_does_not_cut_it() {
    // An S, which crosses the middle leg of its polygon in the middle.
    let s_shape = [(0.0, 0.0), (4.0, 6.0), (8.0, -6.0), (12.0, 0.0)].map(|(x, y)| Vec3::new(x, y, 0.0));
    let (s, names) = build(&spline_edits(&s_shape, 3, false, None));
    let spline = names[4][0].clone();
    assert_eq!(legs(&s).len(), 3);
    let trim = |spline: &Name, pick: Vec3| SketchEdit::Trim {
        entity: named(spline),
        pick,
    };
    let refused = s.edit(&[trim(&spline, Vec3::ZERO)]).err();
    assert_eq!(refused, Some(SketchError::NoIntersection(spline.clone())));
    // A line across it at x = 9 does, and what is left goes on over the middle.
    let mut edits = spline_edits(&s_shape, 3, false, None);
    edits.extend(line_edits(5, 9.0, -8.0, 9.0, 8.0));
    let (s, names) = build(&edits);
    let (trimmed, made) = s.edit(&[trim(&names[4][0], s_shape[3])]).expect("trims");
    let pieces = splines_among(&trimmed, &made[0]);
    let ends = |piece: &Name| {
        let (start, end) = trimmed
            .entity(entity_id(&trimmed, piece))
            .geometry
            .ends()
            .expect("open");
        [start, end].map(|p| trimmed.point(p).position)
    };
    assert_eq!(pieces.len(), 1);
    let [start, end] = ends(&pieces[0]);
    assert!(
        start.dist(s_shape[0]) < SOLVED && (end.x - 9.0).abs() < SOLVED,
        "{start:?} {end:?}"
    );
}

#[test]
fn a_spline_by_control_points_is_trimmed_between_two_lines_open_or_closed() {
    // The wave, crossed by two vertical lines; the middle trimmed away.
    let mut edits = spline_edits(&wave(), 3, false, None);
    for x in [4.0, 9.0] {
        let first = edits.len();
        edits.push(SketchEdit::AddPoint {
            position: Vec3::new(x, -10.0, 0.0),
        });
        edits.push(SketchEdit::AddPoint {
            position: Vec3::new(x, 10.0, 0.0),
        });
        edits.push(SketchEdit::AddEntity {
            geometry: EntityGeometry::Line(LineEntity {
                start: created(first, 0),
                end: created(first + 1, 0),
            }),
            construction: false,
        });
    }
    let (s, c) = build(&edits);
    let spline = c[6][0].clone();
    let middle = curve_of(&s, &spline).curve.eval(0.5);
    let (trimmed, made) = s
        .edit(&[SketchEdit::Trim {
            entity: named(&spline),
            pick: middle,
        }])
        .expect("trims");
    let pieces = splines_among(&trimmed, &made[0]);
    assert_eq!(pieces.len(), 2);
    for piece in &pieces {
        assert!(off(&trimmed, piece, &s, &spline) < EXACT);
    }
    // Closed: a ring around the origin, crossed by a line through it; the part beyond it, which holds the start of the
    // ring, trimmed away. What is left runs on across the knot at 0 as one open piece.
    let ring = [
        Vec3::new(6.0, 0.0, 0.0),
        Vec3::new(4.0, 5.0, 0.0),
        Vec3::new(-3.0, 5.0, 0.0),
        Vec3::new(-6.0, 0.0, 0.0),
        Vec3::new(-3.0, -5.0, 0.0),
        Vec3::new(4.0, -5.0, 0.0),
    ];
    let mut edits = spline_edits(&ring, 3, true, None);
    edits.push(SketchEdit::AddPoint {
        position: Vec3::new(2.0, -10.0, 0.0),
    });
    edits.push(SketchEdit::AddPoint {
        position: Vec3::new(2.0, 10.0, 0.0),
    });
    edits.push(SketchEdit::AddEntity {
        geometry: EntityGeometry::Line(LineEntity {
            start: created(7, 0),
            end: created(8, 0),
        }),
        construction: false,
    });
    let (s, c) = build(&edits);
    let spline = c[6][0].clone();
    let (trimmed, made) = s
        .edit(&[SketchEdit::Trim {
            entity: named(&spline),
            pick: curve_of(&s, &spline).curve.eval(0.0),
        }])
        .expect("trims");
    let pieces = splines_among(&trimmed, &made[0]);
    assert_eq!(pieces.len(), 1);
    assert!(!spline_of(&trimmed, &pieces[0]).closed);
    assert!(off(&trimmed, &pieces[0], &s, &spline) < EXACT);
    // Its ends lie on the line.
    let piece = curve_of(&trimmed, &pieces[0]);
    for t in [piece.t0, piece.t1] {
        assert!((piece.curve.eval(t).x - 2.0).abs() < 1e-9);
    }
}

/// The largest distance between the curves of the entity `name` of `a` and of `b` at the same parameters.
fn apart(a: &Sketch, b: &Sketch, name: &Name) -> f64 {
    let (p, q) = (curve_of(a, name), curve_of(b, name));
    (0..=200)
        .map(|i| p.t0 + (p.t1 - p.t0) * f64::from(i) / 200.0)
        .map(|t| p.curve.eval(t).dist(q.curve.eval(t)))
        .fold(0.0, f64::max)
}

/// `s` after the one edit `edit`, and the names it made.
fn after(s: &Sketch, edit: SketchEdit) -> (Sketch, Vec<Name>) {
    let (s, made) = s.edit(&[edit]).expect("applies");
    (s, made[0].clone())
}

#[test]
fn a_control_point_inserted_keeps_the_curve_and_the_points_that_stay() {
    let (s, c) = build(&spline_edits(&wave(), 3, false, None));
    let spline = c[6][0].clone();
    let near = curve_of(&s, &spline).curve.eval(0.4) + Vec3::new(0.0, 0.3, 0.0);
    let (more, made) = after(
        &s,
        SketchEdit::InsertSplinePoint {
            entity: named(&spline),
            near,
        },
    );
    assert!(apart(&s, &more, &spline) < EXACT);
    let names = point_names(&more, &spline);
    assert_eq!(names.len(), 7);
    let knots = spline_of(&more, &spline).knots.expect("its own");
    assert_eq!(knots.len(), 7 + 3 + 1);
    // The ends and the points far from the knot stay; Boehm's insertion moves degree − 1 = 2 of them, which are new
    // points as is the one more.
    assert_eq!((&names[0], &names[6]), (&c[0][0], &c[5][0]));
    assert_eq!(
        names.iter().filter(|n| c[..6].iter().any(|old| old[0] == **n)).count(),
        4
    );
    // The new points first, then the legs of the new pairs; the old points nothing uses went with their legs.
    assert!(made.len() >= 3);
    let pairs = neighbours(&names, false);
    for pair in &pairs {
        assert!(legs(&more).contains(pair), "a leg on {pair:?}");
    }
    assert_eq!(legs(&more).len(), 6);
    assert_eq!(more.points().count(), s.points().count() + 1);
}

#[test]
fn a_point_is_refused_where_the_knot_would_cost_continuity_or_lies_at_an_end() {
    // A parabola is one span: a knot inside would leave it C1.
    let parabola = [Vec3::ZERO, Vec3::new(3.0, 4.0, 0.0), Vec3::new(6.0, 0.0, 0.0)];
    let (s, c) = build(&spline_edits(&parabola, 2, false, None));
    let insert = |s: &Sketch, near| {
        s.edit(&[SketchEdit::InsertSplinePoint {
            entity: named(&c[3][0]),
            near,
        }])
        .err()
    };
    assert_eq!(
        insert(&s, Vec3::new(3.0, 2.0, 0.0)),
        Some(crate::SketchError::KnotMultiplicity(c[3][0].clone()))
    );
    // Raised to a cubic, it takes the point.
    let (cubic, _) = after(
        &s,
        SketchEdit::RaiseSplineDegree {
            entity: named(&c[3][0]),
        },
    );
    assert_eq!(insert(&cubic, Vec3::new(3.0, 2.0, 0.0)), None);
    assert_eq!(
        insert(&cubic, Vec3::new(-1.0, -1.0, 0.0)),
        Some(crate::SketchError::Degenerate(c[3][0].clone()))
    );
}

#[test]
fn the_degree_raised_keeps_the_curve_and_its_ends_up_to_the_highest() {
    let (s, c) = build(&spline_edits(&wave(), 3, false, None));
    let spline = c[6][0].clone();
    let (raised, _) = after(&s, SketchEdit::RaiseSplineDegree { entity: named(&spline) });
    assert!(apart(&s, &raised, &spline) < EXACT);
    let quartic = spline_of(&raised, &spline);
    assert_eq!(quartic.degree, 4);
    // Every span gets a point more: three spans, from six to nine points.
    assert_eq!(quartic.points.len(), 9);
    let names = point_names(&raised, &spline);
    assert_eq!((&names[0], &names[8]), (&c[0][0], &c[5][0]));
    assert_eq!(legs(&raised).len(), 8);
    // A closed one too.
    let ring = [
        Vec3::new(6.0, 0.0, 0.0),
        Vec3::new(0.0, 5.0, 0.0),
        Vec3::new(-6.0, 0.0, 0.0),
        Vec3::new(0.0, -5.0, 0.0),
    ];
    let (s, c) = build(&spline_edits(&ring, 3, true, None));
    let (raised, _) = after(
        &s,
        SketchEdit::RaiseSplineDegree {
            entity: named(&c[4][0]),
        },
    );
    assert!(apart(&s, &raised, &c[4][0]) < EXACT);
    // At the highest degree of the kernel no more.
    let line: Vec<Vec3> = (0..=pm_geometry::MAX_NURBS_DEGREE)
        .map(|i| Vec3::new(i as f64, if i % 2 == 0 { 0.0 } else { 1.0 }, 0.0))
        .collect();
    let (s, c) = build(&spline_edits(&line, pm_geometry::MAX_NURBS_DEGREE, false, None));
    let spline = &c[line.len()][0];
    assert_eq!(
        s.edit(&[SketchEdit::RaiseSplineDegree { entity: named(spline) }]).err(),
        Some(crate::SketchError::DegreeLimit(spline.clone()))
    );
}

#[test]
fn a_spline_converts_to_the_other_kind_and_back_with_its_curve() {
    use crate::entity::InterpolatingSplineEntity;
    use pm_geometry::CubicEnds;

    // Through four points with a handle at the start: by control points, the same curve; back again, its fit points
    // where they were, and a handle at each end.
    let fit = [(0.0, 0.0), (4.0, 3.0), (9.0, 1.0), (12.0, 5.0)];
    let mut edits = crate::test_support::spline_edits(0, &fit, CubicEnds::Open([Some(created(4, 0)), None]));
    edits.insert(
        4,
        SketchEdit::AddPoint {
            position: Vec3::new(1.0, 4.0, 0.0),
        },
    );
    let (s, c) = build(&edits);
    let spline = c[5][0].clone();
    let (by_control, _) = after(&s, SketchEdit::ConvertSpline { entity: named(&spline) });
    assert!(apart(&s, &by_control, &spline) < EXACT);
    let control = spline_of(&by_control, &spline);
    assert_eq!((control.degree, control.points.len()), (3, 6));
    let names = point_names(&by_control, &spline);
    assert_eq!((&names[0], &names[5]), (&c[0][0], &c[3][0]));
    assert_eq!(legs(&by_control), neighbours(&names, false));
    let (through, _) = after(&by_control, SketchEdit::ConvertSpline { entity: named(&spline) });
    assert!(apart(&s, &through, &spline) < EXACT);
    let EntityGeometry::InterpolatingSpline(InterpolatingSplineEntity { points, ends, .. }) =
        &through.entity(entity_id(&through, &spline)).geometry
    else {
        panic!("a spline through points")
    };
    for (&p, &(x, y)) in points.iter().zip(&fit) {
        assert!(through.point(p).position.dist(Vec3::new(x, y, 0.0)) < 1e-9);
    }
    assert!(matches!(ends, CubicEnds::Open([Some(_), Some(_)])));
    assert_eq!(legs(&through).len(), 2);
    // A closed one by control points through points and back.
    let ring = [
        Vec3::new(6.0, 0.0, 0.0),
        Vec3::new(4.0, 5.0, 0.0),
        Vec3::new(-3.0, 5.0, 0.0),
        Vec3::new(-6.0, 0.0, 0.0),
        Vec3::new(-3.0, -5.0, 0.0),
    ];
    let (s, c) = build(&spline_edits(&ring, 3, true, None));
    let spline = c[5][0].clone();
    let (through, _) = after(&s, SketchEdit::ConvertSpline { entity: named(&spline) });
    assert!(apart(&s, &through, &spline) < EXACT);
    assert!(legs(&through).is_empty());
    let (back, _) = after(&through, SketchEdit::ConvertSpline { entity: named(&spline) });
    assert!(apart(&s, &back, &spline) < EXACT);
    // A quartic is no spline through points.
    let (quartic, _) = after(&s, SketchEdit::RaiseSplineDegree { entity: named(&spline) });
    assert_eq!(
        quartic
            .edit(&[SketchEdit::ConvertSpline { entity: named(&spline) }])
            .err(),
        Some(crate::SketchError::NotCubic(spline.clone()))
    );
}
