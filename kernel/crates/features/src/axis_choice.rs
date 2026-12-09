//! The choice of a direction or an axis a pattern runs along or turns about: a base axis, or an object of the model
//! that gives a line or a normal. Resolving the choice to what it gives happens here and nowhere else.

use pm_analysis::prelude::*;
use pm_analysis::{Element, Shape};
use pm_geometry::{Curve, Line};
use pm_naming::{EntityKind, Name, Reference};
use pm_numerics::{Comparison, LINEAR_RESOLUTION, Transform, Vec3, classify};
use pm_sketch::DimensionGeometry;

use crate::error::{FeatureError, ParameterError};
use crate::reference::{Located, Resolution};
use crate::state::State;

/// One of the three axes of the world through its origin.
///
/// The base axes are values, not objects, like the base planes: they never change and need neither a reference nor a
/// name.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum BaseAxis {
    /// The x axis.
    X,
    /// The y axis.
    Y,
    /// The z axis.
    Z,
}

impl BaseAxis {
    /// The line of the axis: through the origin along its unit vector.
    ///
    /// # Examples
    /// ```
    /// use pm_features::BaseAxis;
    /// use pm_numerics::Vec3;
    ///
    /// let z = BaseAxis::Z.line();
    /// assert_eq!((z.origin(), z.direction()), (Vec3::ZERO, Vec3::Z));
    /// ```
    pub fn line(self) -> Line {
        let direction = match self {
            BaseAxis::X => Vec3::X,
            BaseAxis::Y => Vec3::Y,
            BaseAxis::Z => Vec3::Z,
        };
        Line::new(Vec3::ZERO, direction)
    }
}

/// What a chosen object gives as a direction: a line with its place, or only a normal.
///
/// Invariant: the direction of the line and the normal are unit vectors. Established by `AxisChoice::chosen`.
///
/// # Cost
/// 48 bytes, `Copy`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum ChosenAxis {
    /// A line: a base axis, a straight edge or line of a sketch, the axis of a circle or of a face of revolution.
    Line(Line),
    /// Only a direction: the normal of a planar face, a construction plane or a sketch, which gives no place for an
    /// axis.
    Normal(Vec3),
}

impl ChosenAxis {
    /// The unit direction: that of the line or the normal.
    pub fn direction(&self) -> Vec3 {
        match self {
            ChosenAxis::Line(line) => line.direction(),
            ChosenAxis::Normal(normal) => *normal,
        }
    }

    /// The line, none for a normal.
    pub fn line(&self) -> Option<Line> {
        match self {
            ChosenAxis::Line(line) => Some(*line),
            ChosenAxis::Normal(_) => None,
        }
    }

    /// The axis carried by the rigid motion `motion`: a line through the image of its origin along the image of its
    /// direction, a normal turned with the motion. What an axis chosen in the coordinates of a part is in those of an
    /// assembly the part lies in.
    ///
    /// # Preconditions
    /// `motion` is rigid ([`Transform::is_rigid`]), so that a unit direction stays one.
    ///
    /// # Examples
    /// ```
    /// use pm_features::{BaseAxis, ChosenAxis};
    /// use pm_numerics::{Transform, Vec3};
    ///
    /// let moved = ChosenAxis::Line(BaseAxis::Z.line()).transformed(&Transform::from_translation(Vec3::X));
    /// assert_eq!(moved.line().map(|l| l.origin()), Some(Vec3::X));
    /// assert_eq!(moved.direction(), Vec3::Z);
    /// ```
    pub fn transformed(&self, motion: &Transform) -> ChosenAxis {
        assert!(
            motion.is_rigid(),
            "an axis is carried only by a rigid motion, got {motion:?}"
        );
        match self {
            ChosenAxis::Line(line) => ChosenAxis::Line(Line::new(
                motion.apply_point(line.origin()),
                motion.apply_direction(line.direction()),
            )),
            ChosenAxis::Normal(normal) => ChosenAxis::Normal(motion.apply_direction(*normal)),
        }
    }
}

/// The choice of a direction or an axis: a base axis or an object of the model.
///
/// Invariant: none beyond its fields; whether the object gives a direction is decided when it is resolved
/// (`AxisChoice::chosen`).
#[derive(Clone, Debug, PartialEq)]
pub enum AxisChoice {
    /// One of the axes of the world.
    Base(BaseAxis),
    /// An edge, an entity of a sketch, a face, a construction plane or a sketch, resolved with [`crate::Need::One`].
    On(Reference),
    /// A dimension of a sketch, by the name of its constraint (e.g. Sketch 3 / Constraint 12), found in the sketch of
    /// that name in the state.
    Dimension(Name),
}

impl AxisChoice {
    /// The kinds of objects [`AxisChoice::On`] takes.
    pub const KINDS: [EntityKind; 5] = [
        EntityKind::Edge,
        EntityKind::SketchEntity,
        EntityKind::Face,
        EntityKind::Plane,
        EntityKind::Sketch,
    ];

    /// The reference of [`AxisChoice::On`]; none for a base axis.
    pub fn reference(&self) -> Option<&Reference> {
        match self {
            AxisChoice::Base(_) | AxisChoice::Dimension(_) => None,
            AxisChoice::On(reference) => Some(reference),
        }
    }

    /// The dimension of [`AxisChoice::Dimension`]; none otherwise.
    pub fn dimension(&self) -> Option<&Name> {
        match self {
            AxisChoice::Dimension(dimension) => Some(dimension),
            AxisChoice::Base(_) | AxisChoice::On(_) => None,
        }
    }

    /// The reference of [`AxisChoice::On`] to write, when it is refreshed; none for a base axis.
    pub(crate) fn reference_mut(&mut self) -> Option<&mut Reference> {
        match self {
            AxisChoice::Base(_) | AxisChoice::Dimension(_) => None,
            AxisChoice::On(reference) => Some(reference),
        }
    }

    /// What the choice gives in `input`, by one rule: an object gives a line where it has one, a normal where it has
    /// only that, and nothing otherwise.
    ///
    /// | Object | Gives |
    /// |---|---|
    /// | base axis | its line through the origin ([`BaseAxis::line`]) |
    /// | straight edge, line of a sketch | the line of the curve, along rising parameter |
    /// | circular edge, circle or arc of a sketch | the axis of the circle: through its centre along the normal of its plane |
    /// | face on a cylinder, a cone or a torus | the axis of the surface ([`Shape::axis`]) |
    /// | planar face | its normal out of the material |
    /// | construction plane | the z axis of its frame |
    /// | sketch | the normal of its plane, the z axis of its frame |
    /// | linear dimension of a sketch | the line from its first point to its second, along its axis for a horizontal or vertical distance ([`pm_sketch::DimensionGeometry`]) |
    /// | angle, radius or diameter of a sketch | the line through the vertex or the centre along the normal of the sketch |
    /// | anything else (a free form, an ellipse, a sphere, a distance of no extent) | nothing |
    ///
    /// `resolve` lets the caller resolve the reference as it must: inside a regeneration through
    /// [`crate::Regeneration`], which notes the resolution for refreshing.
    ///
    /// # Preconditions
    /// The resolution `resolve` returns is that of this reference in `input`, of the kinds [`AxisChoice::KINDS`].
    ///
    /// # Returns
    /// The line or the normal, and the name of the object for an error that names it; `Ok((None, object))` if the
    /// object gives nothing, `object` none for a base axis.
    ///
    /// # Errors
    /// Those of `resolve`; [`FeatureError::Sketch`] if an entity of a sketch gives no curve at its solved position;
    /// [`ParameterError::NoSuchParameter`] for a dimension that is not a dimension of a sketch of `input`.
    ///
    /// # Cost
    /// The resolution; O(1) for a curve, the range of the face for a face of revolution.
    pub fn chosen(
        &self,
        input: &State,
        resolve: impl FnOnce(&Reference) -> Result<Resolution, FeatureError>,
    ) -> Result<(Option<ChosenAxis>, Option<Name>), FeatureError> {
        let reference = match self {
            AxisChoice::Base(axis) => return Ok((Some(ChosenAxis::Line(axis.line())), None)),
            AxisChoice::Dimension(dimension) => {
                return Ok((dimension_axis(input, dimension)?, Some(dimension.clone())));
            }
            AxisChoice::On(reference) => reference,
        };
        let hit = resolve(reference)?.hits[0];
        let chosen = match hit {
            Located::Edge(_) | Located::SketchEntity(..) => match input.curve_of(hit)? {
                Some((Curve::Line(line), ..)) => Some(ChosenAxis::Line(line)),
                Some((Curve::Circle(circle), ..)) => {
                    Some(ChosenAxis::Line(Line::new(circle.frame().origin(), circle.frame().z())))
                }
                _ => None,
            },
            Located::Face(face) => match input.world().shape(Element::Face(face)) {
                Shape::Plane { normal, .. } => Some(ChosenAxis::Normal(normal)),
                Shape::Cylinder { centre, axis, .. }
                | Shape::Cone { centre, axis, .. }
                | Shape::Torus { centre, axis, .. } => Some(ChosenAxis::Line(Line::new(centre, axis))),
                Shape::Sphere { .. } | Shape::Line { .. } | Shape::Circle { .. } | Shape::Point(_) | Shape::Free => {
                    None
                }
            },
            Located::Plane(p) => Some(ChosenAxis::Normal(input.plane_at(p).frame.z())),
            Located::Sketch(s) => input
                .sketch_at(s)
                .place()
                .to_world()
                .map(|place| ChosenAxis::Normal(place.apply_vector(Vec3::Z))),
            other => panic!("a reference of the kinds of an axis choice resolves to them, not to {other:?}"),
        };
        Ok((chosen, Some(input.name_of(hit))))
    }
}

/// What the dimension `dimension` gives in `input` (see [`AxisChoice::chosen`]): where the dimension lies in its
/// solved sketch ([`pm_sketch::Sketch::measure`]), carried into space by the frame of the sketch; nothing for a
/// dimension of a Surface Sketch.
///
/// # Errors
/// [`ParameterError::NoSuchParameter`] for a name of no dimension of a sketch of `input`.
fn dimension_axis(input: &State, dimension: &Name) -> Result<Option<ChosenAxis>, FeatureError> {
    let missing = || {
        FeatureError::Parameter(ParameterError::NoSuchParameter {
            feature: dimension.clone(),
        })
    };
    let entry = dimension
        .owning_feature()
        .and_then(|sketch| input.sketch(&sketch))
        .ok_or_else(missing)?;
    let sketch = &entry.sketch;
    let id = sketch
        .constraints()
        .find(|(_, c)| c.name == *dimension)
        .map(|(id, _)| id)
        .ok_or_else(missing)?;
    let measured = sketch.measure(id).ok_or_else(missing)?;
    // A dimension of a Surface Sketch lies in its flat, which no frame carries into space.
    let Some(place) = entry.place().to_world() else {
        return Ok(None);
    };
    Ok(match measured.geometry {
        DimensionGeometry::Linear { a, b, axis } => {
            let along = match axis {
                Some(axis) => match classify((b - a).dot(axis), LINEAR_RESOLUTION) {
                    Comparison::Less => -axis,
                    Comparison::Within | Comparison::Greater => axis,
                },
                None => b - a,
            };
            place
                .apply_vector(along)
                .normalized()
                .map(|direction| ChosenAxis::Line(Line::new(place.apply_point(a), direction)))
        }
        DimensionGeometry::Radial { center, normal, .. }
        | DimensionGeometry::Angular {
            vertex: center, normal, ..
        } => place
            .apply_vector(normal)
            .normalized()
            .map(|direction| ChosenAxis::Line(Line::new(place.apply_point(center), direction))),
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_base_axes_run_through_the_origin_along_the_axes_of_the_world() {
        for (axis, direction) in [(BaseAxis::X, Vec3::X), (BaseAxis::Y, Vec3::Y), (BaseAxis::Z, Vec3::Z)] {
            let line = axis.line();
            assert_eq!(line.origin(), Vec3::ZERO);
            assert_eq!(line.direction(), direction);
            assert_eq!(ChosenAxis::Line(line).direction(), direction);
            assert_eq!(ChosenAxis::Line(line).line(), Some(line));
        }
    }

    #[test]
    fn a_normal_gives_a_direction_but_no_line() {
        let normal = ChosenAxis::Normal(Vec3::Y);
        assert_eq!(normal.direction(), Vec3::Y);
        assert_eq!(normal.line(), None);
    }

    #[test]
    fn a_moved_axis_is_the_axis_through_the_moved_points() {
        let motion = Transform::from_rotation_about(Vec3::new(1.0, 2.0, 3.0), Vec3::Y, 0.7);
        let line = Line::new(Vec3::new(0.5, -1.0, 2.0), Vec3::X);
        let moved = ChosenAxis::Line(line).transformed(&motion);
        let ahead = line.origin() + line.direction() * 3.0;
        let on = moved.line().expect("a line stays a line");
        assert!(on.origin().dist(motion.apply_point(line.origin())) < 1e-14);
        assert!((on.origin() + on.direction() * 3.0).dist(motion.apply_point(ahead)) < 1e-14);
        let normal = ChosenAxis::Normal(Vec3::Z).transformed(&motion);
        assert_eq!(normal.line(), None);
        assert!(normal.direction().dist(motion.apply_direction(Vec3::Z)) < 1e-15);
    }

    #[test]
    #[should_panic(expected = "only by a rigid motion")]
    fn an_axis_is_not_scaled() {
        let _ = ChosenAxis::Normal(Vec3::Z).transformed(&Transform::from_scale(2.0));
    }

    #[test]
    fn a_base_axis_needs_no_resolution() {
        let state = State::empty();
        let chosen = AxisChoice::Base(BaseAxis::Y).chosen(&state, |_| panic!("a base axis is not resolved"));
        assert_eq!(chosen.unwrap(), (Some(ChosenAxis::Line(BaseAxis::Y.line())), None));
        assert_eq!(AxisChoice::Base(BaseAxis::Y).reference(), None);
    }
}
