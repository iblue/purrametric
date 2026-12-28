//! Tests of a point held on a spline of the sketch, which moves with its points: in the plane and in space, on splines
//! through points and by control points, open and closed, while it is dragged and through the edits that cut the spline
//! or keep its shape.

use pm_geometric_algorithms::prelude::*;
use pm_geometry::{CubicEnds, CurveEval};
use pm_naming::Name;
use pm_numerics::Vec3;

use crate::constraint::GeometricConstraint as G;
use crate::edit::{SketchEdit, SketchRef, SplitPlace};
use crate::entity::{ControlPointSplineEntity, EntityGeometry, InterpolatingSplineEntity};
use crate::pattern::{LinearStep, PatternDirection, PatternSpec, Spacing, StepSpec};
use crate::sketch::Sketch;
use crate::test_support::{
    SOLVED, assert_rows_match_quotients, condition, created, empty, entity_id, ground, line_edits, named, position,
    sketch_name,
};

/// Which spline is drawn through or by the points.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Made {
    /// Through the points, with natural ends.
    Through,
    /// Through the points, closed.
    ThroughClosed,
    /// By the points as control points, as a cubic.
    Controls,
    /// By the points as control points, as a closed cubic.
    ControlsClosed,
}

impl Made {
    const ALL: [Made; 4] = [Made::Through, Made::ThroughClosed, Made::Controls, Made::ControlsClosed];

    /// Those with two ends.
    const OPEN: [Made; 2] = [Made::Through, Made::Controls];

    fn geometry(self, points: Vec<SketchRef>) -> EntityGeometry<SketchRef> {
        let through = |points, ends| {
            EntityGeometry::InterpolatingSpline(InterpolatingSplineEntity {
                points,
                ends,
                nodes: None,
            })
        };
        let by_controls = |points, closed| {
            EntityGeometry::ControlPointSpline(ControlPointSplineEntity {
                points,
                degree: 3,
                closed,
                knots: None,
            })
        };
        match self {
            Made::Through => through(points, CubicEnds::Open([None, None])),
            Made::ThroughClosed => through(points, CubicEnds::Closed),
            Made::Controls => by_controls(points, false),
            Made::ControlsClosed => by_controls(points, true),
        }
    }
}

/// The points of the spline of [`drawn`], bent out of their plane in a spatial sketch.
const POINTS: [Vec3; 5] = [
    Vec3::new(0.0, 0.0, 1.0),
    Vec3::new(8.0, 9.0, -2.0),
    Vec3::new(18.0, 11.0, 3.0),
    Vec3::new(27.0, 6.0, 0.0),
    Vec3::new(33.0, -2.0, 2.0),
];

/// The spline by [`POINTS`] in `sketch`, with the names of its points and its own.
fn drawn(sketch: &Sketch, made: Made) -> (Sketch, Vec<Name>, Name) {
    let mut edits: Vec<SketchEdit> = POINTS
        .iter()
        .map(|&position| SketchEdit::AddPoint { position })
        .collect();
    edits.push(SketchEdit::AddEntity {
        geometry: made.geometry((0..POINTS.len()).map(|k| created(k, 0)).collect()),
        construction: false,
    });
    let (s, names) = sketch.edit(&edits).expect("a spline");
    let points = names[..POINTS.len()].iter().map(|n| n[0].clone()).collect();
    (s, points, names[POINTS.len()][0].clone())
}

/// `sketch` with a point at `at` held on `curve`.
fn with_point_on(sketch: &Sketch, curve: &Name, at: Vec3) -> (Sketch, Name) {
    let (s, names) = sketch
        .edit(&[
            SketchEdit::AddPoint { position: at },
            condition(G::PointOnCurve {
                point: created(0, 0),
                curve: named(curve),
            }),
        ])
        .expect("a point is held on a spline");
    (s, names[0][0].clone())
}

/// The place at `t` on the spline `name`.
fn place(s: &Sketch, name: &Name, t: f64) -> Vec3 {
    let curve = s.entity_curve(entity_id(s, name)).expect("a curve").expect("a curve");
    curve.curve.eval(t)
}

/// How far `at` lies from the spline `name` between its ends.
fn off(s: &Sketch, name: &Name, at: Vec3) -> f64 {
    let curve = s.entity_curve(entity_id(s, name)).expect("a curve").expect("a curve");
    curve.curve.project(at, curve.t0, curve.t1).1
}

/// The curves that hold the point `point` by a constraint.
fn holders(s: &Sketch, point: &Name) -> Vec<Name> {
    let id = s.point_id(point).expect("the point is there");
    s.constraints()
        .filter_map(|(_, c)| c.constraint.held_on_curve())
        .filter(|&(p, _)| p == id)
        .map(|(_, on)| s.entity(on).name.clone())
        .collect()
}

fn planar_and_spatial() -> [Sketch; 2] {
    [empty(), Sketch::new_spatial(sketch_name(), ground())]
}

#[test]
fn the_rows_match_difference_quotients_in_the_plane_and_in_space() {
    for sketch in planar_and_spatial() {
        for made in Made::ALL {
            let (s, _, spline) = drawn(&sketch, made);
            // Off the spline, so that the foot turns with the tangent: the relation is not solved yet.
            let mut s = s;
            let at = place(&s, &spline, 0.4) + s.placed(Vec3::new(0.7, -0.9, 0.6));
            let (point, _) = s.insert_point(at);
            let curve = entity_id(&s, &spline);
            crate::test_support::constrain(
                &mut s,
                crate::constraint::Constraint::Geometric(G::PointOnCurve { point, curve }),
            );
            assert_rows_match_quotients(&s);
        }
    }
}

#[test]
fn a_point_comes_to_lie_on_a_spline_with_the_freedom_along_it() {
    for sketch in planar_and_spatial() {
        for made in Made::ALL {
            let (s, _, spline) = drawn(&sketch, made);
            let beside = place(&s, &spline, 0.4) + Vec3::new(0.3, -0.5, 0.0);
            let (held, point) = with_point_on(&s, &spline, beside);
            let distance = off(&held, &spline, position(&held, &point));
            assert!(distance < SOLVED, "{made:?}: {distance} off the spline");
            let free = |s: &Sketch| s.analysis().degrees_of_freedom;
            assert_eq!(free(&held), free(&s) + 1, "{made:?} in {} dimensions", s.dimension());
        }
    }
}

#[test]
fn a_point_stays_on_a_spline_whose_points_are_dragged_and_is_dragged_along_it() {
    for sketch in planar_and_spatial() {
        for made in Made::ALL {
            let (s, points, spline) = drawn(&sketch, made);
            let (s, point) = with_point_on(&s, &spline, place(&s, &spline, 0.4));
            let pulled = position(&s, &points[2]) + Vec3::new(3.0, 7.0, 0.0);
            let bent = s.drag(&points[2], pulled).expect("solves");
            assert!(
                position(&bent, &points[2]).dist(pulled) < 1e-2,
                "{made:?}: the point is dragged"
            );
            assert!(
                off(&bent, &spline, position(&bent, &point)) < SOLVED,
                "{made:?} is bent"
            );
            let goal = place(&s, &spline, 0.7);
            let along = s.drag(&point, goal).expect("solves");
            assert!(position(&along, &point).dist(goal) < 1e-2, "{made:?}: along the spline");
            assert!(off(&along, &spline, position(&along, &point)) < SOLVED);
        }
    }
}

#[test]
fn a_point_is_dragged_over_the_place_where_a_closed_spline_closes() {
    for made in [Made::ThroughClosed, Made::ControlsClosed] {
        let (s, _, spline) = drawn(&empty(), made);
        for (from, to) in [(0.03, 0.96), (0.96, 0.03)] {
            let (s, point) = with_point_on(&s, &spline, place(&s, &spline, from));
            let goal = place(&s, &spline, to);
            let dragged = s.drag(&point, goal).expect("solves");
            let at = position(&dragged, &point);
            assert!(at.dist(goal) < 1e-2, "{made:?} from {from} to {to}: {at:?}");
            assert!(off(&dragged, &spline, at) < SOLVED);
        }
    }
}

#[test]
fn a_point_of_the_spline_itself_is_on_it_without_a_conflict() {
    // The points of a spline through points lie on it wherever they are.
    let (s, points, spline) = drawn(&empty(), Made::Through);
    for point in &points {
        let on = condition(G::PointOnCurve {
            point: named(point),
            curve: named(&spline),
        });
        let (held, _) = s.edit(&[on]).expect("holds already");
        assert_eq!(
            held.analysis().degrees_of_freedom,
            s.analysis().degrees_of_freedom,
            "{point:?}"
        );
    }
}

#[test]
fn a_split_hands_a_point_to_the_piece_it_lies_on() {
    for sketch in planar_and_spatial() {
        for made in Made::OPEN {
            for t in [0.2, 0.8] {
                let (s, _, spline) = drawn(&sketch, made);
                let (s, point) = with_point_on(&s, &spline, place(&s, &spline, t));
                let at = position(&s, &point);
                let cut = SplitPlace::Nearest(place(&s, &spline, 0.5));
                let (split, pieces) = s.split(&spline, cut).expect("splits");
                let piece = &pieces[usize::from(t > 0.5)];
                assert_eq!(holders(&split, &point), std::slice::from_ref(piece), "{made:?} at {t}");
                assert!(position(&split, &point).dist(at) < SOLVED, "{made:?} at {t}: it stays");
            }
        }
    }
}

#[test]
fn a_trim_lets_go_of_a_point_on_the_part_that_goes_and_keeps_one_on_the_part_that_stays() {
    for made in Made::OPEN {
        let (s, _, spline) = drawn(&empty(), made);
        let (s, kept) = with_point_on(&s, &spline, place(&s, &spline, 0.2));
        let (s, gone) = with_point_on(&s, &spline, place(&s, &spline, 0.9));
        let (s, _) = s.edit(&line_edits(0, 16.0, -30.0, 16.0, 30.0)).expect("adds");
        let pick = place(&s, &spline, 0.8);
        let before = [&kept, &gone].map(|p| position(&s, p));
        let (rest, names) = s
            .edit(&[SketchEdit::Trim {
                entity: named(&spline),
                pick,
            }])
            .expect("trims");
        let piece = &names[0][0];
        assert_eq!(holders(&rest, &kept), std::slice::from_ref(piece), "{made:?}");
        assert!(holders(&rest, &gone).is_empty(), "{made:?}: nothing holds it any more");
        for (p, was) in [&kept, &gone].into_iter().zip(before) {
            assert!(position(&rest, p).dist(was) < SOLVED, "{made:?}: {p:?} stays");
        }
    }
}

#[test]
fn a_curve_cut_by_a_spline_ends_on_it_and_follows_it() {
    for made in Made::ALL {
        let (s, points, spline) = drawn(&empty(), made);
        // Picked close above the spline, below the legs of one by control points, which cut the line as well.
        let crossing = place(&s, &spline, 0.4);
        let (s, c) = s
            .edit(&line_edits(0, crossing.x, -30.0, crossing.x, 30.0))
            .expect("adds");
        let (rest, _) = s
            .edit(&[SketchEdit::Trim {
                entity: named(&c[2][0]),
                pick: crossing + Vec3::new(0.0, 0.1, 0.0),
            }])
            .expect("trims");
        // Where the line comes back out of a closed one, the part that went ended on it as well.
        let on_spline: Vec<Name> = rest
            .points()
            .map(|(_, p)| p.name.clone())
            .filter(|p| holders(&rest, p).contains(&spline))
            .collect();
        let is_at_crossing = |p: &Name| position(&rest, p).dist(crossing) < SOLVED;
        assert!(on_spline.iter().any(is_at_crossing), "{made:?}");
        let pulled = position(&rest, &points[2]) + Vec3::new(-1.0, 4.0, 0.0);
        let bent = rest.drag(&points[2], pulled).expect("solves");
        for end in &on_spline {
            assert!(off(&bent, &spline, position(&bent, end)) < SOLVED, "{made:?}: {end:?}");
        }
    }
}

/// A spline through points with a loop: up to the right, round over the top and down to the right again across its
/// first leg.
fn looped() -> (Sketch, Name) {
    let loop_of = [(0.0, 0.0), (20.0, 12.0), (10.0, 22.0), (0.0, 12.0), (20.0, 0.0)];
    let mut edits: Vec<SketchEdit> = loop_of
        .iter()
        .map(|&(x, y)| SketchEdit::AddPoint {
            position: Vec3::new(x, y, 0.0),
        })
        .collect();
    edits.push(SketchEdit::AddEntity {
        geometry: Made::Through.geometry((0..loop_of.len()).map(|k| created(k, 0)).collect()),
        construction: false,
    });
    let (s, c) = empty().edit(&edits).expect("a loop");
    let spline = c[loop_of.len()][0].clone();
    (s, spline)
}

#[test]
fn a_spline_that_crosses_itself_is_cut_there_and_holds_no_end_of_its_own() {
    let (s, spline) = looped();
    for pick in [Vec3::new(10.0, 22.0, 0.0), Vec3::new(0.0, 0.0, 0.0)] {
        let (rest, names) = s
            .edit(&[SketchEdit::Trim {
                entity: named(&spline),
                pick,
            }])
            .expect("trims");
        assert!(
            !rest.constraints().any(|(_, c)| c.constraint.held_on_curve().is_some()),
            "{pick:?}: no end is held on the curve it ends"
        );
        for name in &names[0] {
            assert!(rest.object(name).is_ok(), "{pick:?}: {name:?} is there");
        }
    }
}

#[test]
fn a_point_near_where_a_spline_crosses_itself_stays_on_its_branch() {
    // Held on the leg up and on the leg down, a little before and behind the crossing, while the top is pulled up.
    let (s, spline) = looped();
    for t in [0.08, 0.92] {
        let (held, point) = with_point_on(&s, &spline, place(&s, &spline, t));
        let top = held.entity(entity_id(&held, &spline)).geometry.points()[2];
        let top = held.point(top).name.clone();
        let goal = position(&held, &top) + Vec3::new(2.0, 6.0, 0.0);
        let pulled = held.drag(&top, goal).expect("solves");
        let curve = pulled.entity_curve(entity_id(&pulled, &spline));
        let curve = curve.expect("a curve").expect("a curve");
        let (at, distance) = curve.curve.project(position(&pulled, &point), curve.t0, curve.t1);
        assert!(distance < SOLVED, "at {t}: {distance} off");
        assert_eq!(at < 0.5, t < 0.5, "at {t}: it went to {at}");
    }
}

#[test]
fn a_point_is_held_on_a_repeated_spline_and_moves_with_the_original() {
    /// How far apart the instances lie along x, in mm: more than the spline is long.
    const STEP: f64 = 100.0;
    for made in Made::ALL {
        let (s, points, spline) = drawn(&empty(), made);
        let (row, _) = s
            .edit(&[SketchEdit::AddPattern {
                seeds: vec![named(&spline)],
                layout: PatternSpec::Linear {
                    first: PatternDirection {
                        step: StepSpec::New(LinearStep {
                            along: None,
                            reverse: false,
                            distance: STEP,
                        }),
                        spacing: Spacing::Step,
                        count: 2,
                    },
                    second: None,
                },
                expressions: Default::default(),
                skipped: Vec::new(),
            }])
            .expect("repeats");
        let mut repeated = row
            .entities()
            .filter(|(_, e)| e.instance.is_some() && e.geometry.is_spline());
        let copy = repeated.next().expect("the repeated spline").1.name.clone();
        let at = place(&s, &spline, 0.4) + Vec3::X * STEP;
        let (held, point) = with_point_on(&row, &copy, at);
        assert!(position(&held, &point).dist(at) < SOLVED, "{made:?}");
        let goal = position(&held, &points[2]) + Vec3::new(2.0, 5.0, 0.0);
        let bent = held.drag(&points[2], goal).expect("solves");
        assert!(
            position(&bent, &points[2]).dist(goal) < 1e-2,
            "{made:?}: the original is bent"
        );
        assert!(off(&bent, &copy, position(&bent, &point)) < SOLVED, "{made:?}");
    }
}

#[test]
fn edits_that_keep_the_shape_of_a_spline_keep_a_point_on_it() {
    for made in Made::OPEN {
        let (s, _, spline) = drawn(&empty(), made);
        let (s, point) = with_point_on(&s, &spline, place(&s, &spline, 0.3));
        let at = position(&s, &point);
        let mut edits = vec![
            SketchEdit::InsertSplinePoint {
                entity: named(&spline),
                near: place(&s, &spline, 0.6),
            },
            SketchEdit::ConvertSpline { entity: named(&spline) },
        ];
        if made == Made::Controls {
            edits.push(SketchEdit::RaiseSplineDegree { entity: named(&spline) });
        }
        for edit in edits {
            let (edited, _) = s.edit(std::slice::from_ref(&edit)).expect("keeps its shape");
            let on = holders(&edited, &point);
            assert_eq!(on.len(), 1, "{made:?} {edit:?}");
            // A conversion through points is close to the curve, not on it, and the point goes with it.
            assert!(
                off(&edited, &on[0], position(&edited, &point)) < SOLVED,
                "{made:?} {edit:?}"
            );
            assert!(position(&edited, &point).dist(at) < 0.1, "{made:?} {edit:?}");
        }
    }
}

#[test]
fn a_line_between_two_points_on_a_spline_bounds_a_region_with_it() {
    for made in Made::ALL {
        let (s, _, spline) = drawn(&empty(), made);
        let (s, from) = with_point_on(&s, &spline, place(&s, &spline, 0.25));
        let (s, to) = with_point_on(&s, &spline, place(&s, &spline, 0.65));
        let without = s.regions().expect("regions").len();
        let (closed, _) = s
            .edit(&[SketchEdit::AddEntity {
                geometry: EntityGeometry::Line(crate::entity::LineEntity {
                    start: named(&from),
                    end: named(&to),
                }),
                construction: false,
            }])
            .expect("a line");
        assert_eq!(closed.regions().expect("regions").len(), without + 1, "{made:?}");
    }
}
