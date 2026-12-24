//! The links of the tools that make geometry from what is drawn: a line of the model as the axis of a mirror, a curve
//! of the model as its source, a vertex of the model as the corner of a chamfer, and the points and ends of a conic.

use pm_numerics::Vec2;
use pm_protocol::sketch::{DerivationKindSpec, SketchChamferSpec, SketchOp, SketchRef as R};
use pm_sketch::EntityGeometry;

use crate::bench::{Refused, created, derive, line, pt};
use crate::conic::{Corner, drawn_onto, ends_on, mirrored_at, runs_on, shoulder_onto};
use crate::link::{BESIDE, Check, Link, Target, at_place, by, is_line, is_point, is_round, near, reflected};
use crate::shape::Kind;
use crate::smooth::can_be_continued;

/// How much a chamfer cuts off each of its lines, in mm.
const CUT: f64 = 2.0;

/// Where the two ends of the axis of a mirror lie beside the image of what it mirrors, in mm: beyond every object of
/// the scenes, at a slant.
const AXIS: [Vec2; 2] = [Vec2 { x: 70.0, y: -10.0 }, Vec2 { x: 80.0, y: 30.0 }];

/// The mirror image of the source, taken into the sketch, at a line of the user beside it. The image keeps the kind it
/// starts with, so there is a link per kind.
fn mirrored_from(t: &mut Target<'_>) -> Option<Result<Check, Refused>> {
    let (id, q) = (t.bench.id(&t.source.clone()), t.image.point());
    let ops = [
        pt(q + AXIS[0]),
        pt(q + AXIS[1]),
        line(created(0), created(1)),
        derive(DerivationKindSpec::Convert, &[id], false),
        SketchOp::Mirror {
            entities: vec![R::Created { op: 3, index: 1 }],
            line: created(2),
        },
    ];
    by(t, &ops, |v, n| {
        let [on, to] = v.ends(&n[2]);
        let along = (to - on).normalized().ok_or("the axis collapsed")?;
        let geometry = v.geometry(&n[4]);
        if let EntityGeometry::Circle(c) = &geometry {
            near("the radius", c.radius, v.image.radius())?;
        }
        let places = match v.image.kind() {
            Kind::EndOn => vec![v.image.point()],
            Kind::Line | Kind::EdgeOn => v.image.span().to_vec(),
            _ if v.image.is_closed() => vec![v.center()],
            _ => {
                let (a, b) = v.image.range();
                vec![v.image.at(a), v.image.at(b), v.center()]
            }
        };
        let points: Vec<Vec2> = geometry.points().iter().map(|p| v.at(p)).collect();
        for place in places {
            let there = reflected(place, on, along);
            let apart = points.iter().map(|p| (*p - there).length());
            near("a point of the image", apart.fold(f64::INFINITY, f64::min), 0.0)?;
        }
        Ok(())
    })
}

/// Every link of the tools.
pub const TOOLS: &[Link] = &[
    Link {
        name: "mirrored at",
        fits: is_line,
        on_end: false,
        make: |t| {
            let (axis, q) = (t.src(), t.image.point());
            let ops = [
                pt(q + BESIDE),
                pt(q + BESIDE * 2.0 + Vec2::X),
                line(created(0), created(1)),
                SketchOp::Mirror {
                    entities: vec![created(2)],
                    line: axis,
                },
            ];
            by(t, &ops, |v, n| {
                let (source, image) = (v.ends(&n[2]), v.ends(&n[3]));
                let (on, along) = (v.image.span()[0], v.image.direction());
                at_place("the start of the image", image[0], reflected(source[0], on, along))?;
                at_place("the end of the image", image[1], reflected(source[1], on, along))
            })
        },
    },
    Link {
        name: "line mirrored from",
        fits: is_line,
        on_end: false,
        make: mirrored_from,
    },
    Link {
        name: "circle mirrored from",
        fits: |i| i.kind() == Kind::Circle,
        on_end: false,
        make: mirrored_from,
    },
    Link {
        name: "arc mirrored from",
        fits: |i| i.kind() == Kind::Arc,
        on_end: false,
        make: mirrored_from,
    },
    Link {
        name: "ellipse mirrored from",
        fits: |i| i.kind() == Kind::Ellipse,
        on_end: false,
        make: mirrored_from,
    },
    Link {
        name: "chamfered at",
        fits: is_point,
        on_end: false,
        make: |t| {
            let q = t.image.point();
            let (first, second) = (t.src(), t.src());
            let ops = [
                pt(q + Vec2::new(12.0, 1.0)),
                pt(q + Vec2::new(2.0, 11.0)),
                line(first, created(0)),
                line(second, created(1)),
                SketchOp::Chamfer {
                    corner: t.src(),
                    first: created(2),
                    size: SketchChamferSpec::Equal { distance: CUT },
                },
            ];
            by(t, &ops, |v, n| {
                let (corner, cut) = (v.image.point(), v.ends(&n[4]));
                for (end, far) in cut.into_iter().zip([v.at(&n[0]), v.at(&n[1])]) {
                    near("the distance from the corner", (end - corner).length(), CUT)?;
                    let away = (far - corner).normalized().ok_or("a line collapsed")?;
                    at_place("the end of the chamfer from its line", end, corner + away * CUT)?;
                }
                Ok(())
            })
        },
    },
    Link {
        name: "conic from",
        fits: is_point,
        on_end: false,
        make: |t| drawn_onto(t, Corner::Start),
    },
    Link {
        name: "conic with its apex on",
        fits: is_point,
        on_end: false,
        make: |t| drawn_onto(t, Corner::Apex),
    },
    Link {
        name: "conic with its shoulder on",
        fits: is_point,
        on_end: false,
        make: shoulder_onto,
    },
    Link {
        name: "conic running on where the curve starts",
        fits: |i| can_be_continued(i.kind(), i),
        on_end: true,
        make: runs_on,
    },
    Link {
        name: "conic ending on",
        fits: |i| is_line(i) || is_round(i),
        on_end: false,
        make: ends_on,
    },
    Link {
        name: "conic mirrored at",
        fits: is_line,
        on_end: false,
        make: mirrored_at,
    },
];
