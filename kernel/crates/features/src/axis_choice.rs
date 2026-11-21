//! The choice of a direction or an axis a pattern runs along or turns about: a base axis, or an object of the model
//! that gives a line or a normal. Resolving the choice to what it gives happens here and nowhere else.

use pm_analysis::prelude::*;
use pm_analysis::{Element, Shape};
use pm_geometry::{Curve, Line};
use pm_naming::{EntityKind, Reference};
use pm_numerics::Vec3;

use crate::error::FeatureError;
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
    /// Only a direction: the normal of a planar face or a construction plane, which gives no place for an axis.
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
}

/// The choice of a direction or an axis: a base axis or an object of the model.
///
/// Invariant: none beyond its fields; whether the object gives a direction is decided when it is resolved
/// (`AxisChoice::chosen`).
#[derive(Clone, Debug, PartialEq)]
pub enum AxisChoice {
    /// One of the axes of the world.
    Base(BaseAxis),
    /// An edge, an entity of a sketch, a face or a construction plane, resolved with [`crate::Need::One`].
    On(Reference),
}

impl AxisChoice {
    /// The kinds of objects [`AxisChoice::On`] takes.
    pub const KINDS: [EntityKind; 4] = [
        EntityKind::Edge,
        EntityKind::SketchEntity,
        EntityKind::Face,
        EntityKind::Plane,
    ];

    /// The reference of [`AxisChoice::On`]; none for a base axis.
    pub fn reference(&self) -> Option<&Reference> {
        match self {
            AxisChoice::Base(_) => None,
            AxisChoice::On(reference) => Some(reference),
        }
    }

    /// The reference of [`AxisChoice::On`] to write, when it is refreshed; none for a base axis.
    pub(crate) fn reference_mut(&mut self) -> Option<&mut Reference> {
        match self {
            AxisChoice::Base(_) => None,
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
    /// | anything else (a free form, an ellipse, a sphere) | nothing |
    ///
    /// `resolve` lets the caller resolve the reference as it must: inside a regeneration through
    /// [`crate::Regeneration`], which notes the resolution for refreshing.
    ///
    /// # Preconditions
    /// The resolution `resolve` returns is that of this reference in `input`, of the kinds [`AxisChoice::KINDS`].
    ///
    /// # Returns
    /// The line or the normal, and the object for an error that names it; `Ok((None, object))` if the object gives
    /// nothing, `object` none for a base axis.
    ///
    /// # Errors
    /// Those of `resolve`; [`FeatureError::Sketch`] if an entity of a sketch gives no curve at its solved position.
    ///
    /// # Cost
    /// The resolution; O(1) for a curve, the range of the face for a face of revolution.
    pub(crate) fn chosen(
        &self,
        input: &State,
        resolve: impl FnOnce(&Reference) -> Result<Resolution, FeatureError>,
    ) -> Result<(Option<ChosenAxis>, Option<Located>), FeatureError> {
        let reference = match self {
            AxisChoice::Base(axis) => return Ok((Some(ChosenAxis::Line(axis.line())), None)),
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
            other => panic!("a reference of the kinds of an axis choice resolves to them, not to {other:?}"),
        };
        Ok((chosen, Some(hit)))
    }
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
    fn a_base_axis_needs_no_resolution() {
        let state = State::empty();
        let chosen = AxisChoice::Base(BaseAxis::Y).chosen(&state, |_| panic!("a base axis is not resolved"));
        assert_eq!(chosen.unwrap(), (Some(ChosenAxis::Line(BaseAxis::Y.line())), None));
        assert_eq!(AxisChoice::Base(BaseAxis::Y).reference(), None);
    }
}
