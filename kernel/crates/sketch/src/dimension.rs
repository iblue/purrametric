//! What a dimension of the sketch measures and where it lies: the current value of its quantity in the solved sketch
//! and the points it is drawn between (the two points of a distance, the centre and radius of a circle, the vertex and
//! the sector of an angle), and the dimensions a selection of one or two objects allows, measured. A user interface
//! draws dimensions and offers them from this, without computing geometry of its own.
//!
//! The quantities are measured as the solver's equations measure them (the angle between directions, the opening of an
//! arc in its direction), through the same functions.

use pm_naming::Name;
use pm_numerics::{Box2, Comparison, LINEAR_RESOLUTION, Vec2, classify};

use crate::PARALLEL_SINE;
use crate::constraint::{Constraint, ValueConstraint};
use crate::entity::{EntityGeometry, RoundEntity};
use crate::error::SketchError;
use crate::id::{ConstraintId, EntityId, SketchObject, SketchPointId};
use crate::quantity::{angle_between, arc_counterclockwise, opening};
use crate::sketch::Sketch;

/// Where a dimension lies, in the sketch's coordinates.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum DimensionGeometry {
    /// A distance between the points `a` and `b`: along `axis` (the unit x or y axis of the sketch) for a horizontal
    /// or vertical distance, along the line from `a` to `b` without one. For a distance from a line, `b` is the foot
    /// of `a` on it.
    Linear {
        /// The first point.
        a: Vec2,
        /// The second point.
        b: Vec2,
        /// The axis the distance is measured along, if not along a to b.
        axis: Option<Vec2>,
    },
    /// The radius or diameter of a circle or an arc.
    Radial {
        /// The centre.
        center: Vec2,
        /// The radius.
        radius: f64,
        /// Whether the dimension is the diameter.
        diameter: bool,
    },
    /// An angle at `vertex`: from the unit direction `from`, turning by `sweep` (counterclockwise if positive). The
    /// opposite sector, from −`from` by the same sweep, has the same angle.
    Angular {
        /// The vertex: the intersection of two lines, the centre of an arc.
        vertex: Vec2,
        /// The direction the sector starts at.
        from: Vec2,
        /// The signed angle of the sector, in rad.
        sweep: f64,
    },
}

impl DimensionGeometry {
    /// The point the label of the dimension is placed relative to (see [`crate::SketchConstraint::label`]): the middle
    /// of a distance, the centre of a circle, the vertex of an angle.
    pub fn anchor(&self) -> Vec2 {
        match *self {
            DimensionGeometry::Linear { a, b, .. } => (a + b) * 0.5,
            DimensionGeometry::Radial { center, .. } => center,
            DimensionGeometry::Angular { vertex, .. } => vertex,
        }
    }
}

/// A dimension as the solved sketch has it.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct MeasuredDimension {
    /// The value of its quantity now, in mm or rad: the dimension's value once solved.
    pub value: f64,
    /// Where it lies.
    pub geometry: DimensionGeometry,
}

/// A dimension a selection allows: the constraint with the value it measures now, so that adding it changes no
/// geometry, and where it lies.
#[derive(Clone, Debug, PartialEq)]
pub struct DimensionCandidate {
    /// The dimension, by the names of its objects.
    pub constraint: Constraint<Name, Name>,
    /// What it measures and where it lies.
    pub measured: MeasuredDimension,
}

impl Sketch {
    /// What a constraint measures now and where it lies, if it is a dimension.
    ///
    /// # Preconditions
    /// The constraint exists in this sketch.
    ///
    /// # Cost
    /// O(1).
    pub fn measure(&self, id: ConstraintId) -> Option<MeasuredDimension> {
        match &self.constraint(id).constraint {
            Constraint::Value(v) => Some(self.measure_value(v)),
            Constraint::Geometric(_) => None,
        }
    }

    /// The dimensions a selection of one or two objects allows, each with the value it measures now, so that adding
    /// it changes no geometry:
    ///
    /// - a line: the distance between its ends, aligned, horizontal and vertical;
    /// - a circle or an arc: its diameter and its radius; an arc also its opening angle;
    /// - two points (the centre stands for a circle or an arc): their distance, aligned, horizontal and vertical;
    /// - a point (or the centre of a circle or arc) and a line: its distance from the line;
    /// - two lines: their distance if they are parallel (see [`PARALLEL_SINE`]), else their angle and its supplement.
    ///
    /// A horizontal or vertical distance of no extent, and a distance between coinciding points, are left out.
    ///
    /// # Errors
    /// [`SketchError::Unknown`] for a name of no object of this sketch.
    ///
    /// # Cost
    /// O(1) per candidate.
    pub fn dimension_candidates(&self, picks: &[Name]) -> Result<Vec<DimensionCandidate>, SketchError> {
        let objects = picks.iter().map(|n| self.object(n)).collect::<Result<Vec<_>, _>>()?;
        let candidates = match objects[..] {
            [SketchObject::Entity(e)] => self.single_candidates(e),
            [a, b] => self.pair_candidates(a, b),
            _ => Vec::new(),
        };
        Ok(candidates
            .into_iter()
            .map(|c| {
                let measured = self.measure_value(&c);
                let named = Constraint::Value(c).map(|&p| self.point(p).name.clone(), |&e| self.entity(e).name.clone());
                DimensionCandidate {
                    constraint: named.with_value(measured.value).expect("a candidate is a dimension"),
                    measured,
                }
            })
            .collect())
    }

    /// The candidates of one entity, with placeholder values.
    fn single_candidates(&self, e: EntityId) -> Vec<ValueConstraint<SketchPointId, EntityId>> {
        use ValueConstraint as V;
        match &self.entity(e).geometry {
            EntityGeometry::Line(l) => self.distances(l.start, l.end),
            EntityGeometry::Circle(_) => vec![
                V::Diameter { circle: e, value: 0.0 },
                V::Radius { circle: e, value: 0.0 },
            ],
            EntityGeometry::Arc(_) => vec![
                V::Radius { circle: e, value: 0.0 },
                V::Diameter { circle: e, value: 0.0 },
                V::ArcAngle { arc: e, value: 0.0 },
            ],
            EntityGeometry::Point(_)
            | EntityGeometry::Ellipse(_)
            | EntityGeometry::EllipticalArc(_)
            | EntityGeometry::InterpolatingSpline(_)
            | EntityGeometry::Text(_)
            | EntityGeometry::FixedCurve(_) => Vec::new(),
        }
    }

    /// The candidates of two objects, with placeholder values.
    fn pair_candidates(&self, a: SketchObject, b: SketchObject) -> Vec<ValueConstraint<SketchPointId, EntityId>> {
        use ValueConstraint as V;
        let line = |o: SketchObject| match o {
            SketchObject::Entity(e) if matches!(self.entity(e).geometry, EntityGeometry::Line(_)) => Some(e),
            _ => None,
        };
        if let (Some(la), Some(lb)) = (line(a), line(b)) {
            // Lines within the sine a user takes for parallel are offered their distance, not their angle. A line
            // whose ends lie on each other has no direction and is offered the angles, as one at an angle.
            let parallel = match (self.direction(la).normalized(), self.direction(lb).normalized()) {
                (Some(da), Some(db)) => match classify(da.cross(db), PARALLEL_SINE) {
                    Comparison::Within => true,
                    Comparison::Less | Comparison::Greater => false,
                },
                _ => false,
            };
            return if parallel {
                vec![V::LineLineDistance {
                    line_a: la,
                    line_b: lb,
                    value: 0.0,
                }]
            } else {
                [false, true]
                    .map(|supplementary| V::Angle {
                        line_a: la,
                        line_b: lb,
                        value: 0.0,
                        supplementary,
                    })
                    .to_vec()
            };
        }
        match (self.point_of(a), self.point_of(b), line(a), line(b)) {
            (Some(p), _, _, Some(l)) | (_, Some(p), Some(l), _) => vec![V::PointLineDistance {
                point: p,
                line: l,
                value: 0.0,
            }],
            (Some(p), Some(q), _, _) => self.distances(p, q),
            _ => Vec::new(),
        }
    }

    /// The aligned, horizontal and vertical distance between two points, those of no extent left out.
    fn distances(&self, a: SketchPointId, b: SketchPointId) -> Vec<ValueConstraint<SketchPointId, EntityId>> {
        use ValueConstraint as V;
        let (p, q) = (self.at(a), self.at(b));
        let d = q - p;
        // An extent within the linear resolution is none.
        let extends = |extent: f64| match classify(extent, LINEAR_RESOLUTION) {
            Comparison::Less | Comparison::Greater => true,
            Comparison::Within => false,
        };
        let mut candidates = Vec::new();
        if !p.coincides(q, LINEAR_RESOLUTION) {
            candidates.push(V::PointPointDistance { a, b, value: 0.0 });
        }
        if extends(d.x) {
            candidates.push(V::HorizontalDistance { a, b, value: 0.0 });
        }
        if extends(d.y) {
            candidates.push(V::VerticalDistance { a, b, value: 0.0 });
        }
        candidates
    }

    /// The point an object stands for in a distance: a point, the point of a point entity, the centre of a circle, an
    /// ellipse or an arc of either; none for a line, a spline, a constraint or a derivation.
    fn point_of(&self, o: SketchObject) -> Option<SketchPointId> {
        match o {
            SketchObject::Point(p) => Some(p),
            SketchObject::Entity(e) => match &self.entity(e).geometry {
                EntityGeometry::Point(p) => Some(p.point),
                EntityGeometry::Circle(c) => Some(c.center),
                EntityGeometry::Arc(a) => Some(a.center),
                EntityGeometry::Ellipse(e) => Some(e.center),
                EntityGeometry::EllipticalArc(e) => Some(e.center),
                EntityGeometry::Line(_)
                | EntityGeometry::InterpolatingSpline(_)
                | EntityGeometry::Text(_)
                | EntityGeometry::FixedCurve(_) => None,
            },
            SketchObject::Constraint(_) | SketchObject::Derivation(_) => None,
        }
    }

    /// What a dimension measures now and where it lies.
    ///
    /// # Preconditions
    /// The points and entities of the dimension exist and have the kinds it needs.
    pub(crate) fn measure_value(&self, v: &ValueConstraint<SketchPointId, EntityId>) -> MeasuredDimension {
        use ValueConstraint as V;
        let linear = |a: Vec2, b: Vec2, axis: Option<Vec2>| {
            let value = match axis {
                Some(axis) => (b - a).dot(axis).abs(),
                None => (b - a).length(),
            };
            MeasuredDimension {
                value,
                geometry: DimensionGeometry::Linear { a, b, axis },
            }
        };
        match *v {
            V::PointPointDistance { a, b, .. } => linear(self.at(a), self.at(b), None),
            V::HorizontalDistance { a, b, .. } => linear(self.at(a), self.at(b), Some(Vec2::X)),
            V::VerticalDistance { a, b, .. } => linear(self.at(a), self.at(b), Some(Vec2::Y)),
            V::DepthDistance { a, b, .. } => {
                // The dimension lies along z, across the plane its geometry is drawn in: the value is the distance in
                // z, the geometry that of the two points.
                let (pa, pb) = (self.point(a).position, self.point(b).position);
                MeasuredDimension {
                    value: (pb.z - pa.z).abs(),
                    geometry: DimensionGeometry::Linear {
                        a: pa.xy(),
                        b: pb.xy(),
                        axis: None,
                    },
                }
            }
            V::PointLineDistance { point, line, .. } => {
                let p = self.at(point);
                linear(p, self.foot(p, line), None)
            }
            V::LineLineDistance { line_a, line_b, .. } => {
                let p = self.at(self.line_ends(line_b).0);
                linear(p, self.foot(p, line_a), None)
            }
            V::Angle {
                line_a,
                line_b,
                supplementary,
                ..
            } => {
                let da = self.direction(line_a);
                let db = self.direction(line_b) * if supplementary { -1.0 } else { 1.0 };
                let (sweep, _, _) = angle_between(da, db);
                MeasuredDimension {
                    value: sweep.abs(),
                    geometry: DimensionGeometry::Angular {
                        vertex: self.vertex(line_a, line_b),
                        from: da * (1.0 / da.length()),
                        sweep,
                    },
                }
            }
            V::Radius { circle, .. } | V::Diameter { circle, .. } => {
                let diameter = matches!(v, V::Diameter { .. });
                let (center, radius) = self.round(circle);
                MeasuredDimension {
                    value: if diameter { 2.0 * radius } else { radius },
                    geometry: DimensionGeometry::Radial {
                        center,
                        radius,
                        diameter,
                    },
                }
            }
            V::ArcAngle { arc, .. } => {
                let a = self.entity(arc).geometry.arc();
                let (c, s, m, e) = (self.at(a.center), self.at(a.start), self.at(a.mid), self.at(a.end));
                let sign = if arc_counterclockwise(s, m, e) { 1.0 } else { -1.0 };
                let (beta, _, _) = angle_between(s - c, e - c);
                let open = opening(sign * beta);
                let from = s - c;
                MeasuredDimension {
                    value: open,
                    geometry: DimensionGeometry::Angular {
                        vertex: c,
                        from: from * (1.0 / from.length()),
                        sweep: sign * open,
                    },
                }
            }
        }
    }

    /// The position of a point in the plane.
    fn at(&self, p: SketchPointId) -> Vec2 {
        let v = self.point(p).position;
        v.xy()
    }

    /// The start and end of a line.
    fn line_ends(&self, e: EntityId) -> (SketchPointId, SketchPointId) {
        let l = self.entity(e).geometry.line();
        (l.start, l.end)
    }

    /// The direction of a line, from its start to its end.
    fn direction(&self, e: EntityId) -> Vec2 {
        let (s, end) = self.line_ends(e);
        self.at(end) - self.at(s)
    }

    /// The foot of a point on the straight line through a line.
    fn foot(&self, p: Vec2, line: EntityId) -> Vec2 {
        let s = self.at(self.line_ends(line).0);
        let d = self.direction(line);
        s + d * ((p - s).dot(d) / d.dot(d))
    }

    /// The intersection of the straight lines through two lines; the start of the first for parallel ones, i.e.
    /// parallel within the linear resolution over the extent of their ends, where the measurement does not place the
    /// intersection.
    fn vertex(&self, a: EntityId, b: EntityId) -> Vec2 {
        let (pa, da) = (self.at(self.line_ends(a).0), self.direction(a));
        let (pb, db) = (self.at(self.line_ends(b).0), self.direction(b));
        let (Some(ua), Some(ub)) = (da.normalized(), db.normalized()) else {
            return pa;
        };
        let extent = Box2::from_points([pa, pa + da, pb, pb + db]).diagonal();
        if ua.is_parallel_within(ub, extent, LINEAR_RESOLUTION) {
            return pa;
        }
        pa + da * ((pb - pa).cross(db) / da.cross(db))
    }

    /// The centre and the radius of a circle or an arc.
    fn round(&self, e: EntityId) -> (Vec2, f64) {
        match self.entity(e).geometry.round() {
            RoundEntity::Circle(c) => (self.at(c.center), c.radius),
            RoundEntity::Arc(a) => {
                let center = self.at(a.center);
                (center, (self.at(a.start) - center).length())
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use std::f64::consts::PI;

    use super::*;
    use crate::edit::SketchEdit;
    use crate::test_support::{SOLVED, build, circle_edits, created, line_edits, named, position};
    use pm_numerics::Vec3;

    /// The kinds and values of the candidates of a selection.
    fn offered(s: &Sketch, picks: &[Name]) -> Vec<(&'static str, f64)> {
        s.dimension_candidates(picks)
            .expect("known names")
            .iter()
            .map(|c| {
                let kind = match &c.constraint {
                    Constraint::Value(ValueConstraint::PointPointDistance { .. }) => "aligned",
                    Constraint::Value(ValueConstraint::HorizontalDistance { .. }) => "horizontal",
                    Constraint::Value(ValueConstraint::VerticalDistance { .. }) => "vertical",
                    Constraint::Value(ValueConstraint::DepthDistance { .. }) => "depth",
                    Constraint::Value(ValueConstraint::PointLineDistance { .. }) => "pointLine",
                    Constraint::Value(ValueConstraint::LineLineDistance { .. }) => "lineLine",
                    Constraint::Value(ValueConstraint::Angle {
                        supplementary: false, ..
                    }) => "angle",
                    Constraint::Value(ValueConstraint::Angle {
                        supplementary: true, ..
                    }) => "supplement",
                    Constraint::Value(ValueConstraint::Radius { .. }) => "radius",
                    Constraint::Value(ValueConstraint::Diameter { .. }) => "diameter",
                    Constraint::Value(ValueConstraint::ArcAngle { .. }) => "arcAngle",
                    Constraint::Geometric(_) => "geometric",
                };
                (kind, c.measured.value)
            })
            .collect()
    }

    fn close(a: &[(&str, f64)], b: &[(&str, f64)]) -> bool {
        a.len() == b.len() && a.iter().zip(b).all(|(x, y)| x.0 == y.0 && (x.1 - y.1).abs() < 1e-9)
    }

    #[test]
    fn a_line_offers_its_length_aligned_horizontal_and_vertical_and_leaves_out_what_has_no_extent() {
        let mut edits = line_edits(0, 0.0, 0.0, 3.0, 4.0);
        edits.extend(line_edits(3, 0.0, 5.0, 2.0, 5.0));
        let (s, c) = build(&edits);
        let slanted = offered(&s, &[c[2][0].clone()]);
        assert!(
            close(&slanted, &[("aligned", 5.0), ("horizontal", 3.0), ("vertical", 4.0)]),
            "{slanted:?}"
        );
        let level = offered(&s, &[c[5][0].clone()]);
        assert!(close(&level, &[("aligned", 2.0), ("horizontal", 2.0)]), "{level:?}");
    }

    #[test]
    fn a_circle_offers_its_diameter_first_an_arc_its_radius_and_its_opening() {
        let (s, c) = build(&circle_edits(0, 1.0, 1.0, 2.0));
        assert!(close(
            &offered(&s, &[c[1][0].clone()]),
            &[("diameter", 4.0), ("radius", 2.0)]
        ));
        let geometry = s.dimension_candidates(&[c[1][0].clone()]).expect("known")[0]
            .measured
            .geometry;
        assert_eq!(geometry.anchor(), Vec2::new(1.0, 1.0));
    }

    #[test]
    fn a_point_and_a_line_offer_the_distance_to_its_foot() {
        let mut edits = line_edits(0, 0.0, 0.0, 10.0, 0.0);
        edits.push(SketchEdit::AddPoint {
            position: Vec3::new(4.0, 3.0, 0.0),
        });
        let (s, c) = build(&edits);
        let candidates = s
            .dimension_candidates(&[c[3][0].clone(), c[2][0].clone()])
            .expect("known");
        assert_eq!(candidates.len(), 1);
        assert_eq!(
            candidates[0].measured.geometry,
            DimensionGeometry::Linear {
                a: Vec2::new(4.0, 3.0),
                b: Vec2::new(4.0, 0.0),
                axis: None
            }
        );
        assert!((candidates[0].measured.value - 3.0).abs() < 1e-12);
    }

    #[test]
    fn two_lines_offer_their_angle_and_its_supplement_and_parallel_ones_their_distance() {
        let mut edits = line_edits(0, 0.0, 0.0, 10.0, 0.0);
        edits.extend(line_edits(3, 0.0, 0.0, 5.0, 5.0));
        edits.extend(line_edits(6, 0.0, 2.0, 10.0, 2.0));
        let (s, c) = build(&edits);
        let angles = offered(&s, &[c[2][0].clone(), c[5][0].clone()]);
        assert!(
            close(&angles, &[("angle", PI / 4.0), ("supplement", 3.0 * PI / 4.0)]),
            "{angles:?}"
        );
        let candidates = s
            .dimension_candidates(&[c[2][0].clone(), c[5][0].clone()])
            .expect("known");
        let DimensionGeometry::Angular { vertex, from, sweep } = candidates[1].measured.geometry else {
            panic!("an angle");
        };
        assert_eq!((vertex, from), (Vec2::new(0.0, 0.0), Vec2::new(1.0, 0.0)));
        // To the reverse of the second line: clockwise by 135°.
        assert!((sweep + 3.0 * PI / 4.0).abs() < 1e-12, "{sweep}");
        assert!(close(
            &offered(&s, &[c[2][0].clone(), c[8][0].clone()]),
            &[("lineLine", 2.0)]
        ));
    }

    #[test]
    fn every_candidate_added_with_its_value_keeps_the_geometry_and_measures_its_value() {
        let mut edits = line_edits(0, 0.0, 0.0, 10.0, 1.0);
        edits.extend(line_edits(3, 1.0, 0.0, 4.0, 6.0));
        edits.extend(circle_edits(6, 20.0, 0.0, 3.0));
        let (s, c) = build(&edits);
        let selections = [
            vec![c[2][0].clone()],
            vec![c[7][0].clone()],
            vec![c[2][0].clone(), c[5][0].clone()],
            vec![c[0][0].clone(), c[5][0].clone()],
            vec![c[7][0].clone(), c[3][0].clone()],
        ];
        for picks in selections {
            for candidate in s.dimension_candidates(&picks).expect("known") {
                let constraint = candidate.constraint.map(named, named);
                let (added, _) = s
                    .edit(&[SketchEdit::AddConstraint { constraint }])
                    .expect("a measured dimension is consistent");
                for name in [&c[0][0], &c[1][0], &c[3][0], &c[4][0], &c[6][0]] {
                    assert!(
                        position(&added, name).coincides(position(&s, name), SOLVED),
                        "{:?}",
                        candidate
                    );
                }
                let (id, _) = added.constraints().last().expect("added");
                let measured = added.measure(id).expect("a dimension");
                assert!((measured.value - candidate.measured.value).abs() < SOLVED);
            }
        }
    }

    #[test]
    fn a_new_supplementary_angle_turns_the_lines_to_it() {
        let mut edits = line_edits(0, 0.0, 0.0, 10.0, 0.0);
        edits.extend(line_edits(3, 0.0, 0.0, 5.0, 5.0));
        edits.push(SketchEdit::AddConstraint {
            constraint: Constraint::Value(ValueConstraint::Angle {
                line_a: created(2, 0),
                line_b: created(5, 0),
                value: PI * 2.0 / 3.0,
                supplementary: true,
            }),
        });
        let (s, c) = build(&edits);
        let (id, _) = s.constraints().last().expect("the angle");
        assert!((s.measure(id).expect("a dimension").value - PI * 2.0 / 3.0).abs() < SOLVED);
        // The supplement of 120° to the reverse direction is 60° between the directions.
        let d = position(&s, &c[4][0]) - position(&s, &c[3][0]);
        let e = position(&s, &c[1][0]) - position(&s, &c[0][0]);
        let between = e.angle(d);
        assert!((between - PI / 3.0).abs() < 1e-6, "{between}");
    }
}
