//! Points of a sketch on objects outside it: what a sketch says about where its points lie on the model, so that the
//! features can cut an edge where a point of a sketch lies on it.
//!
//! **Rule.** A point lies on an object outside the sketch by what the sketch says if a derivation yields it from that
//! object alone (e.g. where an edge pierces the plane of the sketch), or if it lies on a curve a derivation yields
//! from that object alone by the structure of the sketch ([`Sketch::points_on`]: a point a constraint holds on the
//! curve, as `PointOnCurve`, `Midpoint` and `CurveFraction` do, of a converted edge, also the end of a curve held
//! there). The object is named as the derivation names its source. A point yielded from several sources together, or held on a curve yielded so,
//! lies on none of them alone, and a point that only lies near such a curve lies on nothing: the sketch says it, a
//! search for coincidences does not. Whether the point lies on the object in space (a point on the projection of an
//! edge into the plane of a sketch lies on the edge only where the edge lies in that plane) is for whoever knows the
//! object to decide.
//!
//! **Cost** for p points and c constraints: O(p + c) and a sort of the points found, one allocation.

use pm_naming::{Name, NameBody};

use crate::id::SketchPointId;
use crate::sketch::Sketch;

/// A point of a sketch that the sketch puts on an object outside it (see the module).
///
/// Invariant: `point` is a point of the sketch it was found in. Established by [`Sketch::points_on_sources`].
///
/// # Cost
/// An ID and a shared name, about 16 bytes.
#[derive(Clone, Debug, PartialEq)]
pub struct PointOnSource {
    /// The point.
    pub point: SketchPointId,
    /// The object it lies on, as the derivation names its source, e.g. an edge of a body.
    pub source: Name,
}

impl Sketch {
    /// The points the sketch puts on objects outside it, each with the object (see the module), sorted by point and
    /// by the name of the object, each pair once: a point held on two curves yielded from one object counts once.
    ///
    /// # Cost
    /// See the module.
    ///
    /// # Examples
    /// ```
    /// use std::sync::Arc;
    ///
    /// use pm_geometry::{Circle, Curve, CurveEval, Frame};
    /// use pm_naming::{EntityKind, Name, Reference, Token};
    /// use pm_numerics::Vec3;
    /// use pm_sketch::{
    ///     Constraint, DerivationKind, Derived, DerivedKey, EntityGeometry, FixedCurveEntity, GeometricConstraint,
    ///     Sketch, SketchEdit, SketchRef, SketchSpace,
    /// };
    ///
    /// // Edge 1 of the model, a circle of radius 5, converted into a spatial sketch, and a point held on it.
    /// let edge = Name::numbered(None, Token::Import, 1);
    /// let circle = Curve::Circle(Circle::new(Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("a frame"), 5.0));
    /// let mut derived = Derived::in_space(SketchSpace::Spatial);
    /// derived.entity(
    ///     DerivedKey::new(Token::Projected, vec![edge.clone()]),
    ///     EntityGeometry::FixedCurve(FixedCurveEntity {
    ///         curve: Arc::new(circle.clone()),
    ///         t0: 0.0,
    ///         t1: std::f64::consts::TAU,
    ///         ends: None,
    ///         on_faces: None,
    ///     }),
    /// );
    /// let edits = [
    ///     SketchEdit::AddDerivation {
    ///         kind: DerivationKind::Convert,
    ///         sources: vec![Reference::restore(EntityKind::Edge, edge.clone())],
    ///         construction: true,
    ///         derived,
    ///     },
    ///     SketchEdit::AddPoint { position: Vec3::new(4.0, 3.5, 0.5) },
    ///     SketchEdit::AddConstraint {
    ///         constraint: Constraint::Geometric(GeometricConstraint::PointOnCurve {
    ///             point: SketchRef::Created { edit: 1, index: 0 },
    ///             curve: SketchRef::Created { edit: 0, index: 1 },
    ///         }),
    ///     },
    /// ];
    /// let sketch_name = Name::numbered(None, Token::Sketch, 1);
    /// let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("a frame");
    /// let (sketch, _) = Sketch::new_spatial(sketch_name, frame).edit(&edits).expect("solves");
    /// let on = sketch.points_on_sources();
    /// assert_eq!(on.len(), 1);
    /// assert_eq!(on[0].source, edge);
    /// let at = sketch.point(on[0].point).position;
    /// // On the circle, as far as the solver solves.
    /// assert!((at.length() - 5.0).abs() < 1e-6 && at.z.abs() < 1e-6);
    /// ```
    pub fn points_on_sources(&self) -> Vec<PointOnSource> {
        let mut found: Vec<PointOnSource> = self
            .points()
            .filter(|(_, p)| p.is_taken() && !self.follows_own(&p.derivations))
            .filter_map(|(point, p)| one_source(&p.name).map(|source| PointOnSource { point, source }))
            .collect();
        for (entity, e) in self.own_entities() {
            if e.is_taken()
                && !self.follows_own(&e.derivations)
                && let Some(source) = one_source(&e.name)
            {
                found.extend(self.points_on(entity).map(|point| PointOnSource {
                    point,
                    source: source.clone(),
                }));
            }
        }
        found.sort_by(|a, b| a.point.cmp(&b.point).then_with(|| a.source.cmp(&b.source)));
        found.dedup();
        found
    }
}

/// The one source a derivation yielded the object named `name` from: the source of its created stem if it has exactly
/// one; none for an object yielded from several sources together and for a name that no derivation gave.
///
/// # Cost
/// O(links of the name), a clone of a shared name.
fn one_source(name: &Name) -> Option<Name> {
    match name.stem().body() {
        NameBody::Created { sources, .. } if sources.len() == 1 => Some(sources[0].clone()),
        _ => None,
    }
}
