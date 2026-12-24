//! What the kernel offers in a sketch is what it accepts: every point a pointer can snap to and every dimension a
//! selection allows is placed as the app places it, on the references the kernel named. The point then lies where it
//! was offered, and a dimension of the value it measures moves nothing.

use pm_naming::Name;
use pm_numerics::{Vec2, Vec3};
use pm_protocol::NameId;
use pm_protocol::sketch::{ConstraintSpec as C, CurvePoint, SketchOp, SketchRef as R, SnapAxisView, SnapKindView};
use pm_sketch::{Sketch, SketchContent, SketchSpace};

use crate::bench::{Bench, circle, con, created, geometry, line, position, pt};

/// How far a point may lie from where it was offered, and a point of the sketch from where it was before a dimension of
/// the value it measures was added, in mm.
const STAYS: f64 = 1e-6;

/// The geometry a user has drawn in the sketch, off every symmetry of the scenes: a line, and in the plane a circle,
/// which a 3D sketch has not got.
pub struct Drawn {
    line: Name,
    start: Name,
    circle: Option<Name>,
}

/// Draws it.
pub fn drawn(bench: &mut Bench, sketch: &Name) -> Drawn {
    let mut ops = vec![
        pt(Vec2::new(-13.0, 4.0)),
        pt(Vec2::new(17.0, 9.5)),
        line(created(0), created(1)),
        pt(Vec2::new(7.0, -11.0)),
    ];
    if bench.solved(sketch).space() == SketchSpace::Planar {
        ops.push(circle(created(3), Vec2::new(7.0, -5.0)));
    }
    let made = bench.edited(sketch, &ops);
    Drawn {
        line: made[2][0].clone(),
        start: made[0][0].clone(),
        circle: made.get(4).map(|names| names[0].clone()),
    }
}

/// The operations by which the app places an offered point, and the operation that makes it or the reference it is.
fn placed(kind: &SnapKindView, at: Vec2, start: R) -> Vec<SketchOp> {
    let name = |&name: &NameId| R::Name { name };
    let center = |&curve: &NameId| R::PointOf {
        curve,
        role: CurvePoint::Center,
    };
    let on = |curve: R| {
        con(C::PointOnCurve {
            point: created(0),
            curve,
        })
    };
    match kind {
        SnapKindView::Center { curve } => vec![pt(at + Vec2::new(3.0, 2.0)), line(center(curve), created(0))],
        SnapKindView::ArcMiddle { curve } => {
            let middle = R::PointOf {
                curve: *curve,
                role: CurvePoint::Mid,
            };
            vec![pt(at + Vec2::new(3.0, 2.0)), line(middle, created(0))]
        }
        SnapKindView::Midpoint { curve } => {
            let curve = name(curve);
            vec![
                pt(at),
                con(C::Midpoint {
                    point: created(0),
                    curve,
                }),
            ]
        }
        SnapKindView::Intersection { curve_a, curve_b, .. } => vec![pt(at), on(name(curve_a)), on(name(curve_b))],
        SnapKindView::Quadrant { curve, axis } => {
            let (a, b) = (created(0), center(curve));
            let aligned = match axis {
                SnapAxisView::Horizontal => C::HorizontalPoints { a, b },
                SnapAxisView::Vertical => C::VerticalPoints { a, b },
            };
            vec![pt(at), on(name(curve)), con(aligned)]
        }
        // A line from where the user starts, touching the curve or standing perpendicular on it.
        SnapKindView::Tangent { curve } => {
            let (curve_a, curve_b) = (created(1), name(curve));
            let touches = con(C::Tangent { curve_a, curve_b });
            vec![pt(at), line(start, created(0)), on(name(curve)), touches]
        }
        SnapKindView::Foot { curve, round } => {
            let stands = match round {
                true => con(C::PointOnCurve {
                    point: center(curve),
                    curve: created(1),
                }),
                false => con(C::Perpendicular {
                    line_a: created(1),
                    line_b: name(curve),
                }),
            };
            vec![pt(at), line(start, created(0)), on(name(curve)), stands]
        }
    }
}

/// Places every point offered in a sketch, each in a copy of the part; how many there were, and what went wrong.
pub fn snaps(bench: &mut Bench, sketch: &Name, drawn: &Drawn) -> (usize, Vec<String>) {
    let anchor = position(bench.solved(sketch), &drawn.start);
    let offered = bench.snap_points(sketch, Some(anchor));
    let mut wrong = Vec::new();
    for point in &offered {
        let (at, start) = (Vec3::from(point.position), bench.n(&drawn.start));
        let mut bench = bench.clone();
        let is_named = matches!(point.kind, SnapKindView::Center { .. } | SnapKindView::ArcMiddle { .. });
        let found = match bench.edit(sketch, &placed(&point.kind, at.xy(), start)) {
            Err(refusal) => Err(format!("refused: {refusal:?}")),
            Ok(made) => match bench.update() {
                Err(e) => Err(format!("does not regenerate: {:?}", e.error)),
                Ok(()) => {
                    let solved = bench.solved(sketch);
                    let there = match is_named {
                        true => position(solved, &geometry(solved, &made[1][0]).line().start),
                        false => position(solved, &made[0][0]),
                    };
                    match there.dist(at) < STAYS {
                        true => Ok(()),
                        false => Err(format!("offered at {at:?}, but lies at {there:?}")),
                    }
                }
            },
        };
        wrong.extend(found.err().map(|e| format!("{:?}: {e}", point.kind)));
    }
    (offered.len(), wrong)
}

/// The largest move of a point both states have.
fn moved(before: &SketchContent, after: &Sketch) -> f64 {
    let moves = before.points.iter().map(|p| position(after, &p.name).dist(p.position));
    moves.fold(0.0, f64::max)
}

/// Adds every dimension the selection of an object outside the sketch allows, alone, with what is drawn and with each
/// of the `others`, each in a copy of the part; how many there were, and what went wrong.
pub fn dimensions(
    bench: &mut Bench,
    sketch: &Name,
    drawn: &Drawn,
    object: &Name,
    others: &[Name],
) -> (usize, Vec<String>) {
    let (mut count, mut wrong) = (0, Vec::new());
    let own = [&drawn.line, &drawn.start].into_iter().chain(&drawn.circle);
    let with = std::iter::once(None).chain(own.chain(others).map(Some));
    for other in with {
        let mut picks = vec![bench.id(object)];
        picks.extend(other.map(|other| bench.id(other)));
        for constraint in bench.candidates(sketch, &picks) {
            count += 1;
            let before = bench.solved(sketch).content();
            let mut bench = bench.clone();
            let found = match bench.edit(sketch, &[con(constraint.clone())]) {
                Err(refusal) => Err(format!("refused: {refusal:?}")),
                Ok(_) => match bench.update() {
                    Err(e) => Err(format!("does not regenerate: {:?}", e.error)),
                    Ok(()) => match moved(&before, bench.solved(sketch)) {
                        by if by < STAYS => Ok(()),
                        by => Err(format!("moves something by {by}")),
                    },
                },
            };
            let of = other.map(Name::to_text).unwrap_or_default();
            wrong.extend(
                found
                    .err()
                    .map(|e| format!("{constraint:?} of {} and {of}: {e}", object.to_text())),
            );
        }
    }
    (count, wrong)
}
