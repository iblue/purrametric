//! The links of a conic: each of its four points on a vertex or a point of the model, an end that runs on from a curve
//! of the model or ends on one, and its image at a line of the model. The checks measure the conic by its triangle and
//! by how full it is, which nothing here asks to change.

use pm_naming::Name;
use pm_numerics::Vec2;
use pm_protocol::sketch::{ConstraintSpec as C, ShapeSpec, SketchOp, SketchRef as R};
use pm_sketch::EntityGeometry;

use crate::bench::{Refused, con, created, pt};
use crate::link::{COLLAPSED, Check, Found, Target, View, at_place, by, near, reflected};
use crate::shape::Kind;

/// How full the conics are drawn.
const RHO: f64 = 0.6;

/// The corners of the conic a link draws, seen from the place it is drawn at, in mm.
const CORNERS: Corners = Corners {
    start: Vec2 { x: 3.0, y: 2.0 },
    end: Vec2 { x: 18.0, y: 4.0 },
    apex: Vec2 { x: 8.0, y: 15.0 },
};

/// The corners of the triangle of a conic.
#[derive(Clone, Copy, Debug)]
struct Corners {
    start: Vec2,
    end: Vec2,
    apex: Vec2,
}

impl Corners {
    /// The point of the way from the middle of the chord to the apex at the fraction `rho`.
    fn shoulder(&self, rho: f64) -> Vec2 {
        let middle = (self.start + self.end) * 0.5;
        middle + (self.apex - middle) * rho
    }

    /// The doubled area, with the sign of the side of the chord on which the apex lies.
    fn area(&self) -> f64 {
        (self.end - self.start).cross(self.apex - self.start)
    }

    /// Moved by `by`.
    fn moved(&self, by: Vec2) -> Corners {
        Corners {
            start: self.start + by,
            end: self.end + by,
            apex: self.apex + by,
        }
    }

    /// The operation that draws the conic of these corners on points that are there.
    fn drawn(&self, start: R, end: R, apex: R) -> SketchOp {
        let shoulder = self.shoulder(RHO);
        SketchOp::AddShape {
            shape: ShapeSpec::Conic {
                start,
                end,
                apex,
                shoulder: [shoulder.x, shoulder.y, 0.0],
            },
            construction: false,
        }
    }
}

/// The corner of the triangle that lies on the object.
#[derive(Clone, Copy, Debug)]
pub enum Corner {
    Start,
    Apex,
}

/// The corners of a conic of the sketch, after checking that it is one: its triangle has not collapsed nor turned over
/// against `side`, the sign of its area as drawn, and it is as full as drawn.
fn whole(v: &View<'_>, conic: &Name, side: f64) -> Result<Corners, String> {
    let EntityGeometry::Conic(c) = v.geometry(conic) else {
        return Err("no conic".to_string());
    };
    let corners = Corners {
        start: v.at(&c.start),
        end: v.at(&c.end),
        apex: v.at(&c.apex),
    };
    let chord = (corners.end - corners.start).length();
    let height = corners.area() * side.signum() / chord;
    if !(chord > COLLAPSED && height > COLLAPSED) {
        return Err(format!("the triangle has the chord {chord} and the height {height}"));
    }
    at_place("the shoulder", v.at(&c.shoulder), corners.shoulder(RHO))?;
    Ok(corners)
}

/// A conic with a corner on the object, a point.
pub fn drawn_onto(t: &mut Target<'_>, corner: Corner) -> Option<Result<Check, Refused>> {
    let src = t.src();
    let on = match corner {
        Corner::Start => CORNERS.start,
        Corner::Apex => CORNERS.apex,
    };
    let corners = CORNERS.moved(t.image.point() - on);
    let ops = match corner {
        Corner::Start => [
            pt(corners.end),
            pt(corners.apex),
            corners.drawn(src, created(0), created(1)),
        ],
        Corner::Apex => [
            pt(corners.start),
            pt(corners.end),
            corners.drawn(created(0), created(1), src),
        ],
    };
    by(t, &ops, move |v, n| {
        let corners = whole(v, &n[2], CORNERS.area())?;
        let on = match corner {
            Corner::Start => corners.start,
            Corner::Apex => corners.apex,
        };
        at_place("the corner", on, v.image.point())
    })
}

/// A conic drawn beside the object, a point, whose shoulder is put onto it afterwards.
pub fn shoulder_onto(t: &mut Target<'_>) -> Option<Result<Check, Refused>> {
    let keep = t.src();
    let corners = CORNERS.moved(t.image.point());
    let ops = [
        pt(corners.start),
        pt(corners.end),
        pt(corners.apex),
        corners.drawn(created(0), created(1), created(2)),
    ];
    let drawn = match t.edit(&ops) {
        Ok(created) => created[3].clone(),
        Err(refused) => return Some(Err(refused)),
    };
    let put = SketchOp::MergePoints {
        keep,
        remove: t.bench.n(&drawn[1]),
    };
    by(t, &[put], move |v, _| {
        let EntityGeometry::Conic(c) = v.geometry(&drawn[0]) else {
            return Err("no conic".to_string());
        };
        at_place("the shoulder", v.at(&c.shoulder), v.image.point())
    })
}

/// A conic from the vertex where the object starts, which runs on from it.
pub fn runs_on(t: &mut Target<'_>) -> Option<Result<Check, Refused>> {
    let (end, curve_b, a) = (t.end.clone()?, t.src(), t.image.range().0);
    let (end, from, d) = (t.bench.n(&end), t.image.at(a), t.image.tangent(a));
    let corners = Corners {
        start: from,
        end: from - d * 14.0 + d.perpendicular() * 9.0,
        // A little beside the way on, onto which the tangency puts it.
        apex: from - d * 10.0 + d.perpendicular() * 0.4,
    };
    let ops = [
        pt(corners.end),
        pt(corners.apex),
        corners.drawn(end, created(0), created(1)),
        con(C::Tangent {
            curve_a: created(2),
            curve_b,
        }),
    ];
    by(t, &ops, move |v, n| {
        let is = whole(v, &n[2], corners.area())?;
        let from = v.image.range().0;
        at_place("the end", is.start, v.image.at(from))?;
        let leg = (is.apex - is.start).normalized().ok_or("the leg collapsed")?;
        at_place("the way it leaves", leg, -v.image.tangent(from))
    })
}

/// A conic whose one end lies on the object, a line or a circle, and is tangent to it there.
pub fn ends_on(t: &mut Target<'_>) -> Option<Result<Check, Refused>> {
    let (curve, on) = (t.src(), t.image.halfway());
    let d = match t.image.kind() {
        Kind::Circle | Kind::Arc => t.image.tangent(t.image.nearest(on).0),
        _ => t.image.direction(),
    };
    let corners = Corners {
        start: on + d.perpendicular() * 0.3,
        end: on + d * 14.0 + d.perpendicular() * 9.0,
        apex: on + d * 10.0 + d.perpendicular() * 0.5,
    };
    let ops = [
        pt(corners.start),
        pt(corners.end),
        pt(corners.apex),
        corners.drawn(created(0), created(1), created(2)),
        con(C::PointOnCurve {
            point: created(0),
            curve,
        }),
        con(C::Tangent {
            curve_a: created(3),
            curve_b: t.src(),
        }),
    ];
    by(t, &ops, move |v, n| {
        let is = whole(v, &n[3], corners.area())?;
        let leg = (is.apex - is.start).normalized().ok_or("the leg collapsed")?;
        match v.image.kind() {
            Kind::Circle | Kind::Arc => {
                let out = is.start - v.center();
                near(
                    "the distance of the end from the centre",
                    out.length(),
                    v.image.radius(),
                )?;
                near("the sine at the end", leg.dot(out) / out.length(), 0.0)
            }
            _ => {
                let (from, along) = (v.image.span()[0], v.image.direction());
                near(
                    "the distance of the end from the line",
                    (is.start - from).cross(along),
                    0.0,
                )?;
                near("the sine at the end", leg.cross(along), 0.0)
            }
        }
    })
}

/// The mirror image of a conic at the object, a line.
pub fn mirrored_at(t: &mut Target<'_>) -> Option<Result<Check, Refused>> {
    let axis = t.src();
    let corners = CORNERS.moved(t.image.point());
    let ops = [
        pt(corners.start),
        pt(corners.end),
        pt(corners.apex),
        corners.drawn(created(0), created(1), created(2)),
        SketchOp::Mirror {
            entities: vec![created(3)],
            line: axis,
        },
    ];
    by(t, &ops, |v, n| {
        let is = whole(v, &n[3], CORNERS.area())?;
        let image = whole(v, &n[4], -CORNERS.area())?;
        let (on, along) = (v.image.span()[0], v.image.direction());
        let pairs = [(is.start, image.start), (is.end, image.end), (is.apex, image.apex)];
        pairs
            .into_iter()
            .try_for_each(|(p, q)| -> Found { at_place("a corner of the image", q, reflected(p, on, along)) })
    })
}
