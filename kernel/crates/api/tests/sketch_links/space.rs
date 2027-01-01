//! The links of a 3D sketch to an object outside it: every relation, every dimension and every way to draw onto the
//! object that space knows, each with a check that measures the solved sketch against the object itself. A 3D sketch
//! takes an object as it is, so its image is the object, and the frame of the sketch is that of the world.

use pm_geometry::CurveEval;
use pm_naming::Name;
use pm_numerics::{Vec3, cos, sin};
use pm_protocol::sketch::{
    ConstraintSpec as C, CurvePoint, DerivationKindSpec, EntitySpec, SketchOp, SketchRef as R, SplineEndsSpec,
};
use pm_protocol::sketch_pattern::{SketchAngularStepSpec, SketchPatternSpec, SketchSpacing, SketchTurnSpec};
use pm_sketch::{EntityGeometry, SketchObject};

use crate::bench::{Refused, con, created, derive, geometry, line, position};
use crate::link::{
    ANGLE, COLLAPSED, Check, DISTANCE, Found, HALVES, INSTANCES, Link, Target, View, by, is_near, near, repeat_along,
};
use crate::shape::{Image, Kind};
use crate::smooth::{can_be_continued, continued};

/// Where a link puts its own points beside the object, in mm: off every symmetry and every plane of the scenes.
const BESIDE: Vec3 = Vec3 { x: 3.0, y: 2.0, z: 1.3 };

/// Adds a point in space.
pub fn pt(at: Vec3) -> SketchOp {
    SketchOp::AddPoint { position: at.into() }
}

/// The ends of a curve of the sketch.
fn ends(view: &View<'_>, entity: &Name) -> [Vec3; 2] {
    let (a, b) = geometry(view.sketch, entity).ends().expect("a curve with ends");
    [position(view.sketch, &a), position(view.sketch, &b)]
}

fn at_place(what: &str, got: Vec3, want: Vec3) -> Found {
    near(&format!("the distance of {what}"), got.dist(want), 0.0)
}

/// The direction from the first to the second place.
fn along([a, b]: [Vec3; 2]) -> Result<Vec3, String> {
    match a.dist(b) > COLLAPSED {
        true => Ok((b - a).normalized().expect("a direction")),
        false => Err("the line collapsed".to_string()),
    }
}

/// How far `p` lies from the line of the object, which runs on beyond its ends.
fn off_line(image: &Image, p: Vec3) -> f64 {
    let [from, to] = image.ends();
    let d = (to - from).normalized().expect("a line");
    (p - from).cross(d).length()
}

/// The direction of the object where it starts.
fn tangent(image: &Image) -> Vec3 {
    let (curve, a, _) = image.curve();
    curve.derivative(a).normalized().expect("a direction")
}

/// A direction across `d` that no plane of the scenes holds.
fn across(d: Vec3) -> Vec3 {
    d.cross(Vec3::new(0.3, 0.5, 0.8)).normalized().expect("not along it")
}

/// Makes a line beside the object and the relation of it to the object that `relate` gives for the two.
fn by_line(
    t: &mut Target<'_>,
    relate: fn(R, R) -> C<R>,
    check: impl Fn(&View<'_>, [Vec3; 2]) -> Found + 'static,
) -> Option<Result<Check, Refused>> {
    let (src, q) = (t.src(), t.image.middle());
    let ops = [
        pt(q + BESIDE),
        pt(q + BESIDE * 4.0 + Vec3::Y * 2.0),
        line(created(0), created(1)),
        con(relate(created(2), src)),
    ];
    by(t, &ops, move |v, n| check(v, ends(v, &n[2])))
}

/// The ends of the entity the pattern repeats, each with where it lies in the third instance.
fn seed_to_third(view: &View<'_>) -> [[Vec3; 2]; 2] {
    let [[a, b], [c, d]] = view.seed_and_third().map(|entity| ends(view, &entity));
    [[a, c], [b, d]]
}

/// Repeats a line beside the object about it, in a full turn or by `angle` to the next instance, and checks that the
/// third one lies as far along the object and as far from it as the first; `turned` compares the ways to the two from
/// the object.
fn repeated_about(
    t: &mut Target<'_>,
    angle: Option<f64>,
    turned: fn(Vec3, Vec3) -> Found,
) -> Option<Result<Check, Refused>> {
    let (axis, q) = (t.src(), t.image.middle());
    let turn = angle.map(|angle| SketchTurnSpec {
        step: SketchAngularStepSpec::New { reverse: false, angle },
        spacing: SketchSpacing::Step,
    });
    let ops = [
        pt(q + BESIDE),
        pt(q + BESIDE * 2.0 + Vec3::Y),
        line(created(0), created(1)),
        SketchOp::AddPattern {
            seeds: vec![created(2)],
            layout: SketchPatternSpec::CircularAboutLine {
                axis,
                count: INSTANCES,
                turn,
            },
            expressions: Default::default(),
            skipped: Vec::new(),
        },
    ];
    by(t, &ops, move |v, _| {
        let (from, along) = (v.image.ends()[0], tangent(v.image));
        for places in seed_to_third(v) {
            let ways = places.map(|p| p - from);
            near("the way along the object", ways[1].dot(along), ways[0].dot(along))?;
            let [seed, third] = ways.map(|way| way - along * way.dot(along));
            near("the distance from the object", third.length(), seed.length())?;
            if seed.length() > COLLAPSED {
                turned(seed, third)?;
            }
        }
        Ok(())
    })
}

fn is_point(image: &Image) -> bool {
    image.kind_in_space() == Kind::Point
}

fn is_line(image: &Image) -> bool {
    image.kind_in_space() == Kind::Line
}

fn is_plane(image: &Image) -> bool {
    image.kind_in_space() == Kind::Plane
}

fn is_curve(image: &Image) -> bool {
    !is_point(image) && !is_plane(image)
}

/// Whether the object is a curve that ends.
fn has_end(image: &Image) -> bool {
    is_curve(image) && !image.is_closed()
}

/// Whether a 3D sketch takes the object as an arc, whose centre and middle are points of it: a full circle and an
/// ellipse are fixed curves there, without a centre.
fn is_arc(image: &Image) -> bool {
    image.kind_in_space() == Kind::Arc
}

/// Every link of the tests in space.
pub const SPACE_LINKS: &[Link] = &[
    Link {
        name: "coincident",
        fits: is_point,
        on_end: false,
        make: |t| {
            let (keep, q) = (t.src(), t.image.middle());
            let ops = [
                pt(q + BESIDE),
                pt(q + BESIDE * 3.0),
                line(created(0), created(1)),
                SketchOp::MergePoints {
                    keep,
                    remove: created(0),
                },
            ];
            by(t, &ops, |v, n| {
                at_place("the start", ends(v, &n[2])[0], v.image.middle())
            })
        },
    },
    Link {
        name: "drawn onto",
        fits: is_point,
        on_end: false,
        make: |t| {
            let (src, q) = (t.src(), t.image.middle());
            by(t, &[pt(q + BESIDE), line(src, created(0))], |v, n| {
                at_place("the start", ends(v, &n[1])[0], v.image.middle())
            })
        },
    },
    Link {
        name: "point entity",
        fits: is_point,
        on_end: false,
        make: |t| {
            let ops = [SketchOp::AddEntity {
                geometry: EntitySpec::Point { point: t.src() },
                construction: true,
            }];
            by(t, &ops, |v, n| match geometry(v.sketch, &n[0]) {
                EntityGeometry::Point(p) => at_place("the point", position(v.sketch, &p.point), v.image.middle()),
                other => Err(format!("no point: {other:?}")),
            })
        },
    },
    Link {
        name: "distance",
        fits: is_point,
        on_end: false,
        make: |t| {
            let (a, b, value) = (t.src(), created(0), DISTANCE);
            let beside = pt(t.image.middle() + BESIDE);
            by(t, &[beside, con(C::PointPointDistance { a, b, value })], |v, n| {
                near(
                    "the distance",
                    position(v.sketch, &n[0]).dist(v.image.middle()),
                    DISTANCE,
                )
            })
        },
    },
    Link {
        name: "distances along the axes",
        fits: is_point,
        on_end: false,
        make: |t| {
            let (a, b, value) = (t.src(), created(0), DISTANCE);
            let ops = [
                pt(t.image.middle() + Vec3::new(BESIDE.x, -BESIDE.y, BESIDE.z)),
                con(C::HorizontalDistance { a, b, value }),
                con(C::VerticalDistance { a, b, value }),
                con(C::DepthDistance { a, b, value }),
            ];
            by(t, &ops, |v, n| {
                let d = position(v.sketch, &n[0]) - v.image.middle();
                near("the distance in x", d.x, DISTANCE)?;
                near("the distance in y", d.y, -DISTANCE)?;
                near("the distance in z", d.z, DISTANCE)
            })
        },
    },
    Link {
        name: "aligned",
        fits: is_point,
        on_end: false,
        make: |t| {
            let (a, q) = (t.src(), t.image.middle());
            let ops = [
                pt(q + BESIDE),
                pt(q + BESIDE * 2.0),
                pt(q + BESIDE * 3.0),
                con(C::HorizontalPoints { a, b: created(0) }),
                con(C::VerticalPoints { a, b: created(1) }),
                con(C::DepthPoints { a, b: created(2) }),
            ];
            by(t, &ops, |v, n| {
                let off = |k: usize| position(v.sketch, &n[k]) - v.image.middle();
                near("the way across x", off(0).cross(Vec3::X).length(), 0.0)?;
                near("the way across y", off(1).cross(Vec3::Y).length(), 0.0)?;
                near("the way across z", off(2).cross(Vec3::Z).length(), 0.0)
            })
        },
    },
    Link {
        name: "symmetric with",
        fits: is_point,
        on_end: false,
        make: |t| {
            let (a, q) = (t.src(), t.image.middle());
            let ops = [
                pt(q + Vec3::new(5.0, -10.0, 2.0)),
                pt(q + Vec3::new(5.0, 10.0, -3.0)),
                line(created(0), created(1)),
                con(C::Fix { point: created(0) }),
                con(C::Fix { point: created(1) }),
                pt(q + Vec3::new(9.0, 1.0, 1.0)),
                con(C::Symmetric {
                    a,
                    b: created(5),
                    line: created(2),
                }),
            ];
            by(t, &ops, |v, n| {
                let (axis, p, q) = (ends(v, &n[2]), position(v.sketch, &n[5]), v.image.middle());
                let d = along(axis)?;
                near(
                    "the middle from the axis",
                    ((p + q) * 0.5 - axis[0]).cross(d).length(),
                    0.0,
                )?;
                near("the way along the axis", (p - q).dot(d), 0.0)
            })
        },
    },
    Link {
        name: "point on curve",
        fits: is_curve,
        on_end: false,
        make: |t| {
            let (curve, start) = (t.src(), t.image.middle() + BESIDE * 0.3);
            let ops = [
                pt(start),
                con(C::PointOnCurve {
                    point: created(0),
                    curve,
                }),
            ];
            by(t, &ops, |v, n| {
                let p = position(v.sketch, &n[0]);
                match is_line(v.image) {
                    true => near("the point from the line", off_line(v.image, p), 0.0),
                    // Beyond its ends a curve without a closed form runs on for a point on it.
                    false if v.image.runs_on_to(p) => Ok(()),
                    false => near("the point from the curve", v.image.nearest_in_space(p).1, 0.0),
                }
            })
        },
    },
    Link {
        name: "midpoint",
        fits: has_end,
        on_end: false,
        make: |t| {
            let (curve, start) = (t.src(), t.image.middle() + BESIDE);
            let ops = [
                pt(start),
                con(C::Midpoint {
                    point: created(0),
                    curve,
                }),
            ];
            by(t, &ops, |v, n| {
                let p = position(v.sketch, &n[0]);
                let (_, a, b) = v.image.curve();
                let (at, apart) = v.image.nearest_in_space(p);
                near("the middle from the curve", apart, 0.0)?;
                let halves = v.image.length_in_space(a, at) - v.image.length_in_space(at, b);
                is_near("the difference of the halves", halves, 0.0, HALVES)
            })
        },
    },
    Link {
        name: "parallel",
        fits: is_line,
        on_end: false,
        make: |t| {
            by_line(
                t,
                |line_a, line_b| C::Parallel { line_a, line_b },
                |v, ends| near("the sine", along(ends)?.cross(tangent(v.image)).length(), 0.0),
            )
        },
    },
    Link {
        name: "perpendicular",
        fits: is_line,
        on_end: false,
        make: |t| {
            by_line(
                t,
                |line_a, line_b| C::Perpendicular {
                    curve_a: line_a,
                    curve_b: line_b,
                },
                |v, ends| near("the cosine", along(ends)?.dot(tangent(v.image)), 0.0),
            )
        },
    },
    Link {
        name: "collinear",
        fits: is_line,
        on_end: false,
        make: |t| {
            by_line(
                t,
                |line_a, line_b| C::Collinear { line_a, line_b },
                |v, ends| {
                    along(ends)?;
                    near("the start from the line", off_line(v.image, ends[0]), 0.0)?;
                    near("the end from the line", off_line(v.image, ends[1]), 0.0)
                },
            )
        },
    },
    Link {
        name: "equal length",
        fits: is_line,
        on_end: false,
        make: |t| {
            by_line(
                t,
                |line_a, line_b| C::EqualLength { line_a, line_b },
                |v, [a, b]| {
                    let [from, to] = v.image.ends();
                    near("the length", a.dist(b), from.dist(to))
                },
            )
        },
    },
    Link {
        name: "symmetric about",
        fits: is_line,
        on_end: false,
        make: |t| {
            let (line, q) = (t.src(), t.image.middle());
            let side = across(tangent(&t.image));
            let ops = [
                pt(q + side * 4.0),
                pt(q - side * 3.0 + BESIDE * 0.2),
                con(C::Symmetric {
                    a: created(0),
                    b: created(1),
                    line,
                }),
            ];
            by(t, &ops, |v, n| {
                let (a, b) = (position(v.sketch, &n[0]), position(v.sketch, &n[1]));
                near("the middle from the line", off_line(v.image, (a + b) * 0.5), 0.0)?;
                near("the way across", along([a, b])?.dot(tangent(v.image)), 0.0)
            })
        },
    },
    Link {
        name: "distance from a line",
        fits: is_line,
        on_end: false,
        make: |t| {
            let (line, q) = (t.src(), t.image.middle());
            let start = q + across(tangent(&t.image)) * 4.0;
            let (point, value) = (created(0), DISTANCE);
            by(
                t,
                &[pt(start), con(C::PointLineDistance { point, line, value })],
                |v, n| near("the distance", off_line(v.image, position(v.sketch, &n[0])), DISTANCE),
            )
        },
    },
    Link {
        name: "distance of a line",
        fits: is_line,
        on_end: false,
        make: |t| {
            let (line_a, q, d) = (t.src(), t.image.middle(), tangent(&t.image));
            let side = across(d);
            let ops = [
                pt(q + side * 4.0),
                pt(q + side * 4.0 + d * 6.0),
                line(created(0), created(1)),
                con(C::LineLineDistance {
                    line_a,
                    line_b: created(2),
                    value: DISTANCE,
                }),
            ];
            by(t, &ops, |v, n| {
                let ends = ends(v, &n[2]);
                along(ends)?;
                near("the distance of the start", off_line(v.image, ends[0]), DISTANCE)?;
                near("the distance of the end", off_line(v.image, ends[1]), DISTANCE)?;
                near("the sine", along(ends)?.cross(tangent(v.image)).length(), 0.0)
            })
        },
    },
    Link {
        name: "angle",
        fits: is_line,
        on_end: false,
        make: |t| {
            by_line(
                t,
                |line_a, line_b| C::Angle {
                    line_a,
                    line_b,
                    value: ANGLE,
                    supplementary: false,
                },
                |v, ends| {
                    // Either way along the object, whose direction in the sketch is its own.
                    let d = along(ends)?;
                    let (cosine, sine) = (d.dot(tangent(v.image)), d.cross(tangent(v.image)).length());
                    near("the cosine of the angle", cosine.abs(), cos(ANGLE))?;
                    near("the sine of the angle", sine, sin(ANGLE))
                },
            )
        },
    },
    Link {
        name: "repeated along",
        fits: is_line,
        on_end: false,
        make: |t| {
            let (along, q) = (t.src(), t.image.middle());
            let ops = [
                pt(q + BESIDE),
                pt(q + BESIDE * 2.0 + Vec3::Y),
                line(created(0), created(1)),
                repeat_along(vec![created(2)], Some(along), DISTANCE),
            ];
            by(t, &ops, |v, _| {
                for [from, to] in seed_to_third(v) {
                    let way = to - from;
                    near("the way", way.length(), 2.0 * DISTANCE)?;
                    near("the way across the line", way.cross(tangent(v.image)).length(), 0.0)?;
                }
                Ok(())
            })
        },
    },
    Link {
        name: "repeated about",
        fits: is_line,
        on_end: false,
        make: |t| {
            repeated_about(t, None, |from, to| {
                near("the turn of the third of four", from.angle(to), std::f64::consts::PI)
            })
        },
    },
    Link {
        name: "repeated about by an angle",
        fits: is_line,
        on_end: false,
        make: |t| repeated_about(t, Some(ANGLE), |from, to| near("the turn", from.angle(to), 2.0 * ANGLE)),
    },
    Link {
        name: "line tangent where the curve starts",
        fits: has_end,
        on_end: true,
        make: |t| {
            let (end, curve_b) = (t.end.clone()?, t.src());
            let (end, p, d) = (t.bench.n(&end), t.image.ends()[0], tangent(&t.image));
            let ops = [
                pt(p - d * 6.0 + across(d) * 1.5),
                line(end, created(0)),
                con(C::Tangent {
                    curve_a: created(1),
                    curve_b,
                }),
            ];
            by(t, &ops, |v, n| {
                let ends = ends(v, &n[1]);
                at_place("the end", ends[0], v.image.ends()[0])?;
                near(
                    "the sine at the end",
                    along(ends)?.cross(tangent(v.image)).length(),
                    0.0,
                )
            })
        },
    },
    Link {
        name: "line perpendicular where the curve starts",
        fits: has_end,
        on_end: true,
        make: |t| {
            let (end, curve_b) = (t.end.clone()?, t.src());
            let (end, p, d) = (t.bench.n(&end), t.image.ends()[0], tangent(&t.image));
            let ops = [
                pt(p - d * 1.5 + across(d) * 6.0),
                line(end, created(0)),
                con(C::Perpendicular {
                    curve_a: created(1),
                    curve_b,
                }),
            ];
            by(t, &ops, |v, n| {
                let ends = ends(v, &n[1]);
                at_place("the end", ends[0], v.image.ends()[0])?;
                near("the cosine at the end", along(ends)?.dot(tangent(v.image)), 0.0)
            })
        },
    },
    Link {
        name: "spline tangent where the curve starts",
        fits: has_end,
        on_end: true,
        make: |t| {
            let (end, curve_b) = (t.end.clone()?, t.src());
            let (end, p, d) = (t.bench.n(&end), t.image.ends()[0], tangent(&t.image));
            let side = across(d);
            let spline = EntitySpec::InterpolatingSpline {
                points: vec![end, created(0), created(1)],
                ends: SplineEndsSpec::Open { start: None, end: None },
                nodes: None,
            };
            let ops = [
                pt(p - d * 6.0 + side * 1.5),
                pt(p - d * 12.0 - side * 1.5),
                SketchOp::AddEntity {
                    geometry: spline,
                    construction: false,
                },
                con(C::Tangent {
                    curve_a: created(2),
                    curve_b,
                }),
            ];
            by(t, &ops, |v, n| {
                let EntityGeometry::InterpolatingSpline(spline) = geometry(v.sketch, &n[2]) else {
                    return Err("no spline".to_string());
                };
                let handle = spline.handles()[0].cloned().ok_or("the end has no handle")?;
                let from = position(v.sketch, &spline.points[0]);
                at_place("the end", from, v.image.ends()[0])?;
                let along = along([from, position(v.sketch, &handle)])?;
                near("the sine at the end", along.cross(tangent(v.image)).length(), 0.0)
            })
        },
    },
    Link {
        name: "spline by control points tangent where the curve starts",
        fits: |i| can_be_continued(i.kind_in_space(), i),
        on_end: true,
        make: |t| continued(t, 1, false),
    },
    Link {
        name: "spline G2 where the curve starts",
        fits: |i| can_be_continued(i.kind_in_space(), i),
        on_end: true,
        make: |t| continued(t, 2, false),
    },
    Link {
        name: "spline G3 where the curve starts",
        fits: |i| can_be_continued(i.kind_in_space(), i),
        on_end: true,
        make: |t| continued(t, 3, false),
    },
    Link {
        name: "drawn onto the centre",
        fits: is_arc,
        on_end: false,
        make: |t| {
            let (center, curve) = (t.image.center_in_space()?, t.bench.id(&t.source.clone()));
            let role = CurvePoint::Center;
            by(
                t,
                &[pt(center + BESIDE), line(R::PointOf { curve, role }, created(0))],
                |v, n| {
                    let center = v.image.center_in_space().ok_or("no centre")?;
                    at_place("the start", ends(v, &n[1])[0], center)
                },
            )
        },
    },
    Link {
        name: "drawn onto the middle",
        fits: is_arc,
        on_end: false,
        make: |t| {
            let (middle, curve) = (t.image.middle(), t.bench.id(&t.source.clone()));
            let role = CurvePoint::Mid;
            by(
                t,
                &[pt(middle + BESIDE), line(R::PointOf { curve, role }, created(0))],
                |v, n| at_place("the start", ends(v, &n[1])[0], v.image.middle()),
            )
        },
    },
    Link {
        name: "point on a plane",
        fits: is_plane,
        on_end: false,
        make: |t| {
            let (plane, start) = (t.src(), t.image.middle() + BESIDE);
            let ops = [
                pt(start),
                con(C::PointOnPlane {
                    point: created(0),
                    plane,
                }),
            ];
            by(t, &ops, |v, n| {
                near(
                    "the height over the plane",
                    v.image.height(position(v.sketch, &n[0])),
                    0.0,
                )
            })
        },
    },
    Link {
        name: "line on a plane",
        fits: is_plane,
        on_end: false,
        make: |t| {
            let (plane, q) = (t.src(), t.image.middle());
            let ops = [
                pt(q + BESIDE),
                pt(q + BESIDE * 4.0 + Vec3::Y * 2.0),
                line(created(0), created(1)),
                con(C::LineOnPlane {
                    line: created(2),
                    plane,
                }),
            ];
            by(t, &ops, |v, n| {
                let ends = ends(v, &n[2]);
                along(ends)?;
                near("the height of the start", v.image.height(ends[0]), 0.0)?;
                near("the height of the end", v.image.height(ends[1]), 0.0)
            })
        },
    },
    Link {
        name: "converted",
        fits: |i| !is_plane(i),
        on_end: false,
        make: |t| {
            let (id, sketch) = (t.bench.id(&t.source.clone()), t.sketch.clone());
            let made = match t.edit(&[derive(DerivationKindSpec::Convert, &[id], false)]) {
                Ok(made) => made,
                Err(e) => return Some(Err(e)),
            };
            t.bench.update().expect("converts");
            let solved = t.bench.solved(&sketch);
            let is_a_point = |n: &&Name| matches!(solved.object(n), Ok(SketchObject::Point(_)));
            // A closed curve of space has no point.
            let first = made[0].iter().find(is_a_point)?.clone();
            let from = position(solved, &first);
            let start = t.bench.n(&first);
            by(t, &[pt(from + BESIDE), line(start, created(0))], |v, n| {
                let start = ends(v, &n[1])[0];
                let places: Vec<Vec3> = match is_point(v.image) {
                    true => vec![v.image.middle()],
                    false => v.image.ends().into_iter().chain(v.image.center_in_space()).collect(),
                };
                let apart = places.into_iter().map(|p| p.dist(start));
                near(
                    "the start from a point of the curve",
                    apart.fold(f64::INFINITY, f64::min),
                    0.0,
                )
            })
        },
    },
];
