//! Tests that what runs on from an image of an edge, or stands on it, still does on the side it did where the edge
//! turns: from an instance of a pattern and from a mirror image, of the edge itself and of what runs on from it.

use std::f64::consts::FRAC_PI_4;

use pm_geometric_algorithms::prelude::*;
use pm_geometry::CurveEval;
use pm_naming::Name;
use pm_numerics::{Transform, Vec3};

use crate::constraint::{GeometricConstraint as G, ValueConstraint as V};
use crate::edit::{SketchEdit, SketchRef};
use crate::entity::{ControlPointSplineEntity, EntityGeometry, LineEntity};
use crate::id::SketchPointId;
use crate::pattern::{
    AngularStep, LinearStep, PatternAngle, PatternAxis, PatternDirection, PatternSpec, Spacing, StepSpec,
};
use crate::runs_on_tests::{ALIKE, EDGE, Edge, JOINT, LENGTH, add, at, drawn, motions, taken};
use crate::sketch::{Sketch, SketchSpace};
use crate::test_support::{Nowhere, condition, dimension, entity_id, named, position};

/// The motions a case is moved by at once: every turn with a shift, turns about both ends of the edge, which leave one
/// of them where it is, and shifts in every direction by 20 and by 60, farther than the first points of a spline of the
/// cases lie apart.
pub(crate) fn every_motion() -> Vec<Transform> {
    let ways = (0..8).map(|k| Transform::from_rotation(Vec3::Z, f64::from(k) * FRAC_PI_4).apply_vector(Vec3::X));
    let shifts = ways.flat_map(|way| [20.0, 60.0].map(|far| Transform::from_translation(way * far)));
    let in_place = [80.0, 110.0, 180.0, 250.0].into_iter().flat_map(|angle: f64| {
        [Vec3::ZERO, -Vec3::X * LENGTH].map(|end| Transform::from_rotation_about(end, Vec3::Z, angle.to_radians()))
    });
    motions(SketchSpace::Planar)
        .into_iter()
        .chain(shifts)
        .chain(in_place)
        .collect()
}

/// How the images of a case lie.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) enum Images {
    /// In a row to the right.
    Row,
    /// About a held point, one every 50°.
    Ring,
    /// About a held point, in a full turn.
    FullTurn,
    /// Mirrored at a held upright line.
    Mirrored,
}

pub(crate) const IMAGES: [Images; 4] = [Images::Row, Images::Ring, Images::FullTurn, Images::Mirrored];

/// The number of instances of a pattern, and the one the cases draw on.
const COUNT: u32 = 4;
const THIRD: (u32, u32) = (3, 1);

/// The distance of the instances of a row.
const APART: f64 = 70.0;

/// A row of so many instances, `along` a line or horizontal, so far apart.
fn row(along: Option<SketchRef>, distance: f64) -> PatternSpec<SketchRef, SketchRef> {
    PatternSpec::Linear {
        first: PatternDirection {
            step: StepSpec::New(LinearStep {
                along,
                reverse: false,
                distance,
            }),
            spacing: Spacing::Step,
            count: COUNT,
        },
        second: None,
    }
}

/// The least share of its length a curve keeps: the closest solution turns a line by up to nearly a right angle and
/// leaves the cosine of it.
const LEFT: f64 = 0.02;

/// The relation of two curves at a point on both.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) enum Relation {
    Tangent,
    Collinear,
    Perpendicular,
    G2,
    G3,
}

impl Relation {
    fn between(self, a: &Name, b: &Name) -> SketchEdit {
        let (curve_a, curve_b) = (named(a), named(b));
        condition(match self {
            Relation::Tangent => G::Tangent { curve_a, curve_b },
            Relation::Collinear => G::Collinear {
                line_a: curve_a,
                line_b: curve_b,
            },
            Relation::Perpendicular => G::Perpendicular {
                line_a: curve_a,
                line_b: curve_b,
            },
            Relation::G2 => G::CurvatureContinuous { curve_a, curve_b },
            Relation::G3 => G::G3 { curve_a, curve_b },
        })
    }
}

/// A sketch as it is drawn on an edge of the model, one edit after the other, with the pairs of curves whose sides are
/// looked at.
pub(crate) struct Drawing {
    pub(crate) s: Sketch,
    pub(crate) edge: Name,
    pub(crate) joint: Name,
    pairs: Vec<(Name, Name)>,
}

impl Drawing {
    pub(crate) fn on(edge: Edge) -> Drawing {
        let (s, c) = drawn(SketchSpace::Planar, edge, Vec::new());
        Drawing {
            s,
            edge: c[0][EDGE].clone(),
            joint: c[0][JOINT].clone(),
            pairs: Vec::new(),
        }
    }

    pub(crate) fn edit(&mut self, edit: SketchEdit) -> Vec<Name> {
        let (s, mut c) = self.s.edit(&[edit]).unwrap_or_else(|e| panic!("refused: {e:?}"));
        self.s = s;
        c.remove(0)
    }

    pub(crate) fn point(&mut self, p: Vec3) -> Name {
        self.edit(at(p.x, p.y)).remove(0)
    }

    pub(crate) fn line(&mut self, start: &Name, end: &Name) -> Name {
        let (start, end) = (named(start), named(end));
        self.edit(add(EntityGeometry::Line(LineEntity { start, end })))
            .remove(0)
    }

    pub(crate) fn spline(&mut self, points: &[Name], degree: usize) -> Name {
        let geometry = EntityGeometry::ControlPointSpline(ControlPointSplineEntity {
            points: points.iter().map(named).collect(),
            degree,
            closed: false,
            knots: None,
        });
        self.edit(add(geometry)).remove(0)
    }

    pub(crate) fn held(&mut self, p: Vec3) -> Name {
        let point = self.point(p);
        self.edit(condition(G::Fix { point: named(&point) }));
        point
    }

    /// Holds two curves at each other and looks at their sides from now on.
    pub(crate) fn relate(&mut self, relation: Relation, a: &Name, b: &Name) {
        self.edit(relation.between(a, b));
        self.pairs.push((a.clone(), b.clone()));
    }

    /// Makes images of `seeds`; the one a case draws on, of each.
    pub(crate) fn repeat(&mut self, seeds: &[&Name], images: Images) -> Vec<Name> {
        let sources: Vec<SketchRef> = seeds.iter().map(|&n| named(n)).collect();
        let layout = match images {
            Images::Mirrored => {
                let (low, high) = (
                    self.held(Vec3::new(45.0, -60.0, 0.0)),
                    self.held(Vec3::new(45.0, 60.0, 0.0)),
                );
                let line = self.line(&low, &high);
                let made = self.edit(SketchEdit::Mirror {
                    entities: sources,
                    line: named(&line),
                });
                return made[..seeds.len()].to_vec();
            }
            Images::Row => row(None, APART),
            Images::Ring | Images::FullTurn => PatternSpec::Circular {
                axis: PatternAxis::Center(named(&self.held(Vec3::new(5.0, -70.0, 0.0)))),
                count: COUNT,
                turn: (images == Images::Ring).then_some(PatternAngle {
                    step: StepSpec::New(AngularStep {
                        reverse: false,
                        angle: 50_f64.to_radians(),
                    }),
                    spacing: Spacing::Step,
                }),
            },
        };
        let pattern = self
            .edit(SketchEdit::AddPattern {
                seeds: sources,
                layout,
                expressions: Default::default(),
                skipped: Vec::new(),
            })
            .remove(0);
        seeds
            .iter()
            .map(|&seed| Sketch::instance_name(&pattern, seed, THIRD))
            .collect()
    }

    /// The end of the curve where it ends as its source does at `end`, with the direction out of the curve there.
    pub(crate) fn end_of(&self, curve: &Name, is_start: bool) -> (Name, Vec3) {
        let entity = entity_id(&self.s, curve);
        let (start, end) = self.s.entity(entity).geometry.ends().expect("open");
        let point = if is_start { start } else { end };
        (self.s.point(point).name.clone(), -direction(&self.s, curve, point))
    }

    /// Draws a line of 15 from an end of `curve`, `relation` to it, and gives its name and its far end.
    pub(crate) fn line_from(&mut self, curve: &Name, is_start: bool, relation: Relation) -> (Name, Name) {
        let (from, out) = self.end_of(curve, is_start);
        let way = match relation {
            Relation::Perpendicular => Vec3::Z.cross(out),
            _ => out,
        };
        let far = self.point(position(&self.s, &from) + way * 15.0);
        let line = self.line(&from, &far);
        self.relate(relation, curve, &line);
        (line, far)
    }

    /// The sketch with the edge moved by `motion`.
    pub(crate) fn moved(&self, edge: Edge, motion: &Transform, case: &str) -> Sketch {
        self.s
            .with_derived(&[taken(SketchSpace::Planar, edge, motion)], &Nowhere)
            .unwrap_or_else(|e| panic!("{case}: {e:?}"))
    }

    /// Moves the edge by every motion and checks that every pair keeps its sides and no curve of one vanishes.
    pub(crate) fn check_moved(&self, edge: Edge, case: &str) {
        let directions = |s: &Sketch, (a, b): &(Name, Name)| {
            let shared = s.common_point(entity_id(s, a), entity_id(s, b));
            let shared = shared.expect("a point on both");
            (direction(s, a, shared), direction(s, b, shared))
        };
        let extent = |s: &Sketch, name: &Name| {
            let (a, b) = s.entity(entity_id(s, name)).geometry.ends().expect("open");
            s.point(a).position.dist(s.point(b).position)
        };
        for (k, motion) in every_motion().iter().enumerate() {
            let moved = self.moved(edge, motion, &format!("{case}, motion {k}"));
            for (i, pair) in self.pairs.iter().enumerate() {
                let ((a, b), (c, d)) = (directions(&self.s, pair), directions(&moved, pair));
                let off = (a.dot(b) - c.dot(d)).abs() + (a.cross(b) - c.cross(d)).length();
                assert!(off < ALIKE, "{case}, motion {k}, pair {i}: {off}");
                for name in [&pair.0, &pair.1] {
                    let (was, is) = (extent(&self.s, name), extent(&moved, name));
                    assert!(is > was * LEFT, "{case}, motion {k}, pair {i}: from {was} to {is}");
                }
            }
        }
    }
}

/// The direction in which a curve leaves a point on it, a unit vector: into it at its ends, else along it.
fn direction(s: &Sketch, curve: &Name, from: SketchPointId) -> Vec3 {
    let entity = entity_id(s, curve);
    let curve = s.entity_curve(entity).expect("valid").expect("a curve");
    let along = if curve.start == Some(from) {
        curve.curve.derivative(curve.t0)
    } else if curve.end == Some(from) {
        -curve.curve.derivative(curve.t1)
    } else {
        let at = curve.curve.project(s.point(from).position, curve.t0, curve.t1).0;
        curve.curve.derivative(at)
    };
    along.normalized().expect("a direction")
}

#[test]
fn a_line_runs_on_from_an_image_of_an_edge() {
    for images in IMAGES {
        for relation in [Relation::Tangent, Relation::Collinear, Relation::Perpendicular] {
            for is_start in [false, true] {
                let mut d = Drawing::on(Edge::Line);
                let edge = d.edge.clone();
                let image = d.repeat(&[&edge], images).remove(0);
                d.line_from(&image, is_start, relation);
                d.check_moved(Edge::Line, &format!("{images:?}, {relation:?}, start {is_start}"));
            }
        }
    }
}

#[test]
fn a_spline_runs_on_from_an_image_of_an_edge() {
    for images in IMAGES {
        for relation in [Relation::Tangent, Relation::G2, Relation::G3] {
            let mut d = Drawing::on(Edge::Line);
            let edge = d.edge.clone();
            let image = d.repeat(&[&edge], images).remove(0);
            let (from, out) = d.end_of(&image, false);
            let origin = position(&d.s, &from);
            let mut points = vec![from];
            for (x, y) in [(3.0, 0.4), (6.0, 1.6), (9.0, 3.6), (12.0, 6.4), (15.0, 10.0)] {
                points.push(d.point(origin + out * x + Vec3::Z.cross(out) * y));
            }
            let spline = d.spline(&points, 5);
            d.relate(relation, &image, &spline);
            d.check_moved(Edge::Line, &format!("{images:?}, {relation:?}"));
        }
    }
}

#[test]
fn a_seed_that_runs_on_turns_with_its_images_and_what_runs_on_from_them() {
    for edge in [Edge::Line, Edge::Bent] {
        for images in IMAGES {
            for relation in [Relation::Tangent, Relation::Perpendicular] {
                let mut d = Drawing::on(edge);
                let taken = d.edge.clone();
                let (seed, _) = d.line_from(&taken, false, Relation::Tangent);
                let image = d.repeat(&[&seed], images).remove(0);
                d.line_from(&image, false, relation);
                d.check_moved(edge, &format!("{edge:?}, {images:?}, {relation:?}"));
            }
        }
    }
}

#[test]
fn what_stands_in_the_middle_of_what_runs_on_turns_with_it() {
    for images in [None].into_iter().chain(IMAGES.map(Some)) {
        for on_curve in [false, true] {
            let mut d = Drawing::on(Edge::Line);
            let edge = d.edge.clone();
            let (seed, _) = d.line_from(&edge, false, Relation::Tangent);
            let image = match images {
                Some(images) => d.repeat(&[&seed], images).remove(0),
                None => seed,
            };
            let (end, out) = d.end_of(&image, false);
            let foot = position(&d.s, &end) - out * 6.0;
            let (from, to) = (d.point(foot), d.point(foot + Vec3::Z.cross(out) * 12.0));
            let line = d.line(&from, &to);
            let (point, curve) = (named(&from), named(&image));
            d.edit(match on_curve {
                true => condition(G::PointOnCurve { point, curve }),
                false => dimension(V::CurveFraction {
                    point,
                    curve,
                    value: 0.6,
                }),
            });
            d.relate(Relation::Perpendicular, &image, &line);
            d.check_moved(Edge::Line, &format!("{images:?}, on curve {on_curve}"));
        }
    }
}

#[test]
fn an_image_held_on_an_edge_turns_with_it_through_its_original() {
    for images in IMAGES {
        let mut d = Drawing::on(Edge::Line);
        let edge = d.edge.clone();
        // The seed where its image comes to lie next to the edge, along it.
        let (start, end) = match images {
            Images::Row => (Vec3::new(-160.0, 0.0, 0.0), Vec3::new(-145.0, 0.0, 0.0)),
            Images::Ring => (Vec3::new(-80.0, -80.0, 0.0), Vec3::new(-80.0, -65.0, 0.0)),
            Images::FullTurn => (Vec3::new(20.0, -140.0, 0.0), Vec3::new(5.0, -140.0, 0.0)),
            Images::Mirrored => (Vec3::new(100.0, 0.0, 0.0), Vec3::new(85.0, 0.0, 0.0)),
        };
        let (start, end) = (d.point(start), d.point(end));
        let seed = d.line(&start, &end);
        let image = d.repeat(&[&seed], images).remove(0);
        let (from, _) = d.end_of(&image, true);
        d.edit(dimension(V::CurveFraction {
            point: named(&from),
            curve: named(&edge),
            value: 0.7,
        }));
        d.relate(Relation::Tangent, &edge, &image);
        d.check_moved(Edge::Line, &format!("{images:?}"));
    }
}

/// A wave from the end of the edge that runs on from instance to instance, `relation` between the second and the third,
/// and tangent to the edge if it is to be; the row lies along the edge, or is held horizontal.
fn wave(relation: Relation, from_edge: bool, along_edge: bool) -> Drawing {
    let mut d = Drawing::on(Edge::Line);
    let (edge, joint) = (d.edge.clone(), d.joint.clone());
    let mut points = vec![joint];
    for (x, y) in [(8.0, 0.0), (16.0, 14.0), (24.0, -14.0), (32.0, 0.0), (40.0, 0.0)] {
        points.push(d.point(Vec3::new(x, y, 0.0)));
    }
    let wave = d.spline(&points, 3);
    if from_edge {
        d.relate(Relation::Tangent, &edge, &wave);
    }
    let along = along_edge.then(|| named(&edge));
    let made = d.edit(SketchEdit::AddPattern {
        seeds: vec![named(&wave)],
        layout: row(along, 40.0),
        expressions: Default::default(),
        skipped: Vec::new(),
    });
    // The end of the wave is where its start lies in the next instance: the end of the step.
    d.edit(SketchEdit::MergePoints {
        keep: named(&made[2]),
        remove: named(&points[5]),
    });
    let [second, third] = [(2, 1), THIRD].map(|index| Sketch::instance_name(&made[0], &wave, index));
    d.relate(relation, &second, &third);
    d
}

#[test]
fn a_chain_from_instance_to_instance_runs_on_where_it_did() {
    for relation in [Relation::Tangent, Relation::G2] {
        for from_edge in [false, true] {
            for along_edge in [false, true] {
                let case = format!("{relation:?}, from the edge {from_edge}, along it {along_edge}");
                wave(relation, from_edge, along_edge).check_moved(Edge::Line, &case);
            }
        }
    }
}

#[test]
fn a_half_that_runs_on_is_closed_with_its_mirror_image() {
    // From the edge to the held axis and back in the image: a line on from the edge and one to the axis, both mirrored.
    let mut d = Drawing::on(Edge::Line);
    let edge = d.edge.clone();
    let (seed, end) = d.line_from(&edge, false, Relation::Tangent);
    let foot = d.point(Vec3::new(45.0, 20.0, 0.0));
    let second = d.line(&end, &foot);
    let image = d.repeat(&[&edge, &seed, &second], Images::Mirrored);
    d.pairs.push((image[0].clone(), image[1].clone()));
    d.check_moved(Edge::Line, "mirrored");
}

#[test]
fn a_spline_between_an_edge_and_a_held_line_bends_with_the_edge() {
    for relation in [Relation::Tangent, Relation::G2] {
        let mut d = Drawing::on(Edge::Line);
        let (edge, joint) = (d.edge.clone(), d.joint.clone());
        let (near, far) = (d.held(Vec3::new(40.0, 10.0, 0.0)), d.held(Vec3::new(60.0, 10.0, 0.0)));
        let held = d.line(&near, &far);
        let mut points = vec![joint];
        for (x, y) in [(8.0, 0.0), (16.0, 0.0), (24.0, 10.0), (32.0, 10.0)] {
            points.push(d.point(Vec3::new(x, y, 0.0)));
        }
        points.push(near);
        let spline = d.spline(&points, 3);
        d.relate(relation, &edge, &spline);
        d.relate(relation, &spline, &held);
        d.check_moved(Edge::Line, &format!("{relation:?}"));
    }
}

#[test]
fn a_spline_from_one_end_of_an_edge_to_the_other_goes_along_whole() {
    // On from the start of the edge and around to its end, where no relation holds the direction.
    let mut d = Drawing::on(Edge::Line);
    let (edge, end) = (d.edge.clone(), d.joint.clone());
    let (start, _) = d.end_of(&edge, end == d.end_of(&edge, false).0);
    let mut points = vec![start];
    for (x, y) in [(-48.0, 0.0), (-60.0, 30.0), (20.0, 30.0), (8.0, 6.0)] {
        points.push(d.point(Vec3::new(x, y, 0.0)));
    }
    points.push(end);
    let spline = d.spline(&points, 3);
    d.relate(Relation::Tangent, &edge, &spline);
    // The start of the edge passes the point next to it on the spline.
    let motion = Transform::from_translation(-Vec3::X * 60.0);
    let moved = d.moved(Edge::Line, &motion, "passing");
    for point in &points {
        let expected = motion.apply_point(position(&d.s, point));
        assert!(position(&moved, point).dist(expected) < ALIKE, "{}", point.to_text());
    }
}

#[test]
fn what_hangs_on_an_instance_goes_along_with_the_row() {
    // A line from the end of the edge to a held point, repeated along the edge: the row turns, the line stays.
    let mut d = Drawing::on(Edge::Line);
    let (edge, joint) = (d.edge.clone(), d.joint.clone());
    let held = d.held(Vec3::new(0.0, 30.0, 0.0));
    let seed = d.line(&joint, &held);
    let made = d.edit(SketchEdit::AddPattern {
        seeds: vec![named(&seed)],
        layout: row(Some(named(&edge)), APART),
        expressions: Default::default(),
        skipped: Vec::new(),
    });
    let third = Sketch::instance_name(&made[0], &seed, THIRD);
    let (_, far) = d.line_from(&third, false, Relation::Tangent);
    let half = Transform::from_rotation(Vec3::Z, std::f64::consts::PI);
    let moved = d.moved(Edge::Line, &half, "turned");
    let expected = position(&d.s, &far) - Vec3::X * (4.0 * APART);
    let is = position(&moved, &far);
    assert!(is.dist(expected) < ALIKE, "{is:?}");
}

#[test]
fn what_hangs_on_an_instance_goes_along_where_the_spacing_changes() {
    let mut d = Drawing::on(Edge::Line);
    let (left, right) = (d.point(Vec3::new(10.0, 20.0, 0.0)), d.point(Vec3::new(25.0, 20.0, 0.0)));
    let seed = d.line(&left, &right);
    let third = d.repeat(&[&seed], Images::Row).remove(0);
    let (_, far) = d.line_from(&third, false, Relation::Tangent);
    let (_, pattern) = d.s.patterns().next().expect("one");
    let step = *pattern.layout.steps().next().expect("a step");
    let spacing = d.s.step_dimension(step).expect("a dimension");
    let spacing = d.s.constraint(spacing).name.clone();
    // The end of the third instance passes the far end of the line on from it.
    let wider = 30.0;
    let changed = d.s.set_value(&spacing, APART + wider).expect("solves");
    for (point, way) in [(&left, 0.0), (&right, 0.0), (&far, 2.0 * wider)] {
        let (was, is) = (position(&d.s, point), position(&changed, point));
        assert!(
            is.dist(was + Vec3::X * way) < ALIKE,
            "{}: from {was:?} to {is:?}",
            point.to_text()
        );
    }
}
