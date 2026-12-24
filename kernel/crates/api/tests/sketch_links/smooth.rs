//! The curvature continuous links (G2 and G3): a spline by control points that continues the object from the vertex
//! where it starts. The check compares the derivatives of both curves by their arc length there, in the plane of the
//! sketch or in space.

use pm_geometry::CurveEval;
use pm_numerics::Vec3;
use pm_protocol::sketch::{ConstraintSpec as C, EntitySpec, SketchOp};
use pm_sketch::SketchObject;

use crate::bench::{Refused, con, created};
use crate::link::{Check, Target, by, is_near, near};
use crate::shape::{Image, Kind};

/// How far the second derivatives by arc length may differ, in 1/mm, and the third in 1/mm²: what the target of the
/// solver leaves of them on curves of the size of the scenes.
const BENT: f64 = 1e-5;

/// The degree of the spline: that of a curve whose first four points a G3 sets, with two more that stay free.
const DEGREE: u32 = 5;

/// The derivatives of a curve by its arc length, first to third, from those by its parameter.
fn by_length([d1, d2, d3]: [Vec3; 3]) -> [Vec3; 3] {
    let speed = d1.length();
    let along = d1 * (1.0 / speed);
    let gain = d1.dot(d2) / speed;
    let jerk = (d2.dot(d2) + d1.dot(d3) - gain * gain) / speed;
    let second = (d2 - along * gain) * (1.0 / (speed * speed));
    let third = (d3 - second * (3.0 * speed * gain) - along * jerk) * (1.0 / (speed * speed * speed));
    [along, second, third]
}

/// The derivatives of the object by arc length where it starts, as the sketch has it: its image in the plane, or itself
/// in space.
fn object_there(image: &Image, is_flat: bool) -> [Vec3; 3] {
    let (curve, a, _) = image.curve();
    let at = curve.derivatives(a, 3);
    by_length([1, 2, 3].map(|k| match is_flat {
        true => {
            let local = image.frame.local_vector(at.at(k));
            Vec3::new(local.x, local.y, 0.0)
        }
        false => at.at(k),
    }))
}

/// Whether the object is a curve that a spline continues with its curvature: a line, an arc or a fixed curve that ends.
/// The image of a curve without a closed form that lies straight is a line which may turn back beyond its end.
pub fn can_be_continued(kind: Kind, image: &Image) -> bool {
    match kind {
        Kind::Line | Kind::Arc => !image.is_closed(),
        Kind::Free => !image.is_closed() && !image.is_straight(),
        _ => false,
    }
}

/// Draws a spline by control points from the vertex where the object starts, away from it, and makes it continue the
/// object: tangent (`level` 1), G2 or G3.
pub fn continued(t: &mut Target<'_>, level: usize, is_flat: bool) -> Option<Result<Check, Refused>> {
    let (end, curve_b) = (t.end.clone()?, t.src());
    let end_ref = t.bench.n(&end);
    let [along, ..] = object_there(&t.image, is_flat);
    let start = t.image.curve().0.eval(t.image.range().0);
    let start = match is_flat {
        true => t.image.frame.local(start).xy().with_z(0.0),
        false => start,
    };
    let side = match is_flat {
        true => Vec3::Z.cross(along),
        false => along
            .cross(Vec3::new(0.3, 0.5, 0.8))
            .normalized()
            .expect("not along it"),
    };
    let mut ops: Vec<SketchOp> = (1..=DEGREE)
        .map(|k| {
            let off = side * (0.4 * f64::from(k * k));
            let position = start - along * (3.0 * f64::from(k)) + off;
            SketchOp::AddPoint {
                position: position.into(),
            }
        })
        .collect();
    let points = std::iter::once(end_ref).chain((0..DEGREE).map(created)).collect();
    ops.push(SketchOp::AddEntity {
        geometry: EntitySpec::ControlPointSpline {
            points,
            degree: DEGREE,
            closed: false,
            knots: None,
        },
        construction: false,
    });
    let curve_a = created(DEGREE);
    ops.push(con(match level {
        1 => C::Tangent { curve_a, curve_b },
        2 => C::CurvatureContinuous { curve_a, curve_b },
        _ => C::G3 { curve_a, curve_b },
    }));
    by(t, &ops, move |v, n| {
        let spline = &n[DEGREE as usize];
        let Ok(SketchObject::Entity(id)) = v.sketch.object(spline) else {
            return Err("no spline".to_string());
        };
        let drawn = v
            .sketch
            .entity_curve(id)
            .map_err(|e| format!("{e:?}"))?
            .ok_or("no curve")?;
        let at = drawn.curve.derivatives(drawn.t0, 3);
        let start = v.image.curve().0.eval(v.image.range().0);
        let start = match is_flat {
            true => v.image.frame.local(start).xy().with_z(0.0),
            false => start,
        };
        near("the distance of the end", at.at(0).dist(start), 0.0)?;
        // The spline runs away from the object: the odd derivatives turn round.
        let (own, other) = (by_length([1, 2, 3].map(|k| at.at(k))), object_there(v.image, is_flat));
        near("the way the spline leaves", own[0].dist(-other[0]), 0.0)?;
        if level > 1 {
            is_near("the difference of the curvatures", own[1].dist(other[1]), 0.0, BENT)?;
        }
        if level > 2 {
            is_near("the difference of their changes", own[2].dist(-other[2]), 0.0, BENT)?;
        }
        Ok(())
    })
}
