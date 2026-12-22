//! The translation of the old reference geometry: the old `plane` by its mode, and the old references to an axis.
//!
//! | Old mode | The old plane | Plane of the kernel | Fields the mode reads |
//! |---|---|---|---|
//! | `offset`, also without a mode | the base moved by `offset` along its normal, against it with `flip`, which reverses the normal as well | Offset, its distance following the expression of the offset | `base`, `offset`, `flip` |
//! | `angle` | through `axis`, the normal of `base` turned about it by `angle` degrees, the other way with `flip` | At an angle about the axis, from the base | `base`, `axis`, `angle`, `flip` |
//! | `perpendicular` | through `axis`, perpendicular to `base`, the normal reversed with `flip` | At an angle about the axis, from the base, by a right angle | `base`, `axis`, `flip` |
//! | `normal` | normal to the path at its start, at its end with `atEnd`: a curve feature, the first open chain of a sketch, or the path of a 3D sketch; the normal its tangent there, reversed with `flip` | Normal to curve: the curve the curve feature or the entity of the sketch at that end, through the point there | `path`, `atEnd`, `flip` |
//! | `normalCurve` | normal to the first of `curves` at the first of `points`, else at its start or, with `atEnd`, its end; the normal reversed with `flip` | Normal to curve: that curve, through the point, else through the point at that end | `curves`, `points`, `atEnd`, `flip` |
//! | `curve` | the plane of planar curves moved by `offset` along its normal, reversed with `flip` | Three points of their vertices; where no three span it (a circle without vertices), normal to the axis of the first circle or arc through a hidden construction point at its start; and an Offset from it for an offset or a `flip` | `curves`, `offset`, `flip` |
//! | `linePoint` | through `axis` and the first of `points`, reversed with `flip` | Three points of the vertices of the edge and the point | `axis`, `points`, `flip` |
//! | `mid`, `parallel`, `threePoints`, `tangent` | | unsupported: no file of the corpus has the first three, and the kernel has no plane tangent to a face | |
//!
//! The old editor writes `base`, `offset`, `flip`, `axis`, `angle`, `base2` and `curves` into every plane, also where
//! its mode does not read them; the old regeneration took only the fields of the mode, so the others say nothing about
//! the plane and are judged as unused ([`unread_by_plane_mode`]).
//!
//! **A plane is verified against the old one.** The earlier code base locates the frame each plane had after it
//! (`located.after.plane`). Where the mode leaves the side of the normal of the kernel's plane open (at an angle,
//! perpendicular, normal to a curve), the Plane is inserted, and its normal is turned to the old one; a Plane that is
//! not the old plane (the old origin off it, or the normals across each other) is not translated. A curve feature,
//! the chain of a sketch and the first point of a 3D sketch need not run the way the old ones ran, so the end of the
//! path is the one at the old origin, not the one `atEnd` names.
//!
//! An old axis reference names an axis of the world (`{"kind": "axis", "axis": "x" | "y" | "z"}`), a line of a sketch
//! (`sketchLine`), an Edge, a face, or an axis or plane feature. A pattern takes the first two, whose directions are the
//! old ones (a line of a sketch runs from its first point to its second in both kernels); a plane at an angle takes an
//! Edge and a face of revolution as well, the side of its turn found from the old frame.

use std::cmp::Ordering;
use std::f64::consts::FRAC_PI_2;

use pm_expression::NumberKind;
use pm_features::prelude::*;
use pm_features::{
    AngleFrom, AxisChoice, BaseAxis, ChosenAxis, Feature, FeatureError, FeatureParameter, Located, Need, PlaneChoice,
    PlaneDefinition, PlaneFeature, PointChoice, PointDefinition, PointFeature,
};
use pm_geometry::{Curve, CurveEval, Frame};
use pm_naming::{Name, Reference, Token};
use pm_numerics::{Comparison, LINEAR_RESOLUTION, Vec3, classify, compare_exact};
use serde_json::Value;

use super::document::{Fields, OldFeature, old_edge};
use super::sketch::{PLANE_LEVER, located_frame};
use super::solids::{against, side};
use super::{Builder, Step, locate, reference, unsupported};
use crate::TranslationError;

/// The share of the length of a curve at its start, where the construction point of the plane of a circle lies
/// ([`Builder::plane_of_circle`]): any point of the circle gives its plane.
const CURVE_START: f64 = 0.0;

/// The old plane as the earlier code base located it after the feature `f`.
///
/// # Errors
/// [`TranslationError::Unresolved`] for a plane the earlier code base did not locate.
fn old_frame(f: &OldFeature<'_>) -> Result<Frame, TranslationError> {
    f.located()
        .and_then(|l| l.get("after"))
        .and_then(|a| a.get("plane"))
        .and_then(located_frame)
        .ok_or_else(|| TranslationError::Unresolved(format!("the plane {} is not located", f.id())))
}

/// Three of `points` that span a plane, by their indices: the first, the one farthest from it, the one farthest from
/// their line, ordered so that the normal of a plane through three points, (third − first) × (second − first), runs
/// along `normal`; none where they lie on one line within the linear resolution.
fn spanning<T>(points: &[(Vec3, T)], normal: Vec3) -> Option<[usize; 3]> {
    let farthest = |measure: &dyn Fn(Vec3) -> f64| -> Option<(usize, f64)> {
        points
            .iter()
            .enumerate()
            .map(|(i, (p, _))| (i, measure(*p)))
            .max_by(|x, y| compare_exact(x.1, y.1, "measured distances, the farthest taken; a tie takes either"))
    };
    let a = points.first()?.0;
    let (b, _) = farthest(&|p| (p - a).length())?;
    let along = (points[b].0 - a).normalized()?;
    let (c, off) = farthest(&|p| (p - a).cross(along).length())?;
    match classify(off, LINEAR_RESOLUTION) {
        Comparison::Less | Comparison::Within => return None,
        Comparison::Greater => {}
    }
    let turned = (points[c].0 - a).cross(points[b].0 - a).normalized()?.dot(normal);
    // The points lie in the plane of `normal`: the normal through them is `normal` or its opposite. One across it is a
    // plane the points do not lie in.
    match classify(turned, LINEAR_RESOLUTION) {
        Comparison::Less => Some([0, c, b]),
        Comparison::Greater => Some([0, b, c]),
        Comparison::Within => None,
    }
}

/// The fields of an old plane that its mode `mode` did not read, of those the modes the translation maps take (the
/// last column of the table of the module). What a field of another mode holds the user set before choosing this one,
/// and it changes nothing the plane is. Another mode: none.
fn unread_by_plane_mode(mode: &str) -> &'static [&'static str] {
    match mode {
        "offset" => &[
            "base2", "axis", "angle", "path", "atEnd", "curves", "points", "face", "at", "second",
        ],
        "angle" => &[
            "base2", "offset", "path", "atEnd", "curves", "points", "face", "at", "second",
        ],
        "perpendicular" => &[
            "base2", "offset", "angle", "path", "atEnd", "curves", "points", "face", "at", "second",
        ],
        "curve" => &["base", "base2", "angle", "path", "atEnd", "face", "at", "second"],
        "linePoint" => &[
            "base", "base2", "offset", "angle", "path", "atEnd", "face", "at", "second",
        ],
        "normal" => &[
            "base", "base2", "axis", "offset", "angle", "curves", "points", "face", "at", "second",
        ],
        "normalCurve" => &[
            "base", "base2", "axis", "offset", "angle", "path", "face", "at", "second",
        ],
        _ => &[],
    }
}

impl Builder {
    /// An old `plane` by its mode (see the table of the module); the fields its mode does not read are judged as
    /// unused ([`unread_by_plane_mode`]).
    pub(super) fn plane(&mut self, f: &OldFeature<'_>) -> Step {
        let mode = f.text("mode").unwrap_or("offset");
        f.unused(unread_by_plane_mode(mode));
        match mode {
            "offset" => self.plane_offset(f),
            "angle" => self.plane_about_axis(f, false),
            "perpendicular" => self.plane_about_axis(f, true),
            "curve" => self.plane_through(f, true),
            "linePoint" => self.plane_through(f, false),
            "normal" => self.plane_normal_to_path(f),
            "normalCurve" => self.plane_normal_to_curve(f),
            other => Err(unsupported(format!("a plane of the mode {other}"))),
        }
    }

    /// An old plane offset from a plane (mode `offset`) as a Plane, its normal that of the old plane, its distance
    /// following the expression of the offset.
    ///
    /// # Errors
    /// [`TranslationError::Malformed`] for a plane without a base; those of [`Builder::plane_choice`] and of the
    /// offset.
    fn plane_offset(&mut self, f: &OldFeature<'_>) -> Step {
        let base = f
            .get("base")
            .ok_or_else(|| TranslationError::Malformed("the base of a plane".into()))?;
        let (base, turned) = self.plane_choice(f, base)?;
        let flip = f.flag("flip");
        let values = self.part.variable_values();
        let offset = f.driven_number("offset", 0.0, NumberKind::Length, values)?;
        // The old plane lies at the offset along the old normal of the base, reversed with `flip`, and its normal is
        // that normal, reversed with `flip`. The distance of the kernel is the offset where it runs the same way.
        let against_base = flip != turned;
        let along = if against_base { -offset.real() } else { offset.real() };
        let (_, reverse) = side(along);
        let distance = if against_base == reverse {
            offset
        } else {
            offset.negated(values)?
        };
        let name = self.part.new_feature_name(Token::Plane);
        self.planes.insert(f.id().to_string(), name.clone());
        let definition = PlaneDefinition::Offset {
            base,
            distance: distance.real(),
            reverse,
        };
        let mut plane = Feature::Plane(PlaneFeature::new(name, definition, against_base));
        plane.set_drivers(distance.driver(FeatureParameter::Distance).into_iter().collect());
        Ok(self.add(plane))
    }

    /// An old plane through an axis at an angle to its base (mode `angle`), or perpendicular to it (`perpendicular`,
    /// a right angle), as a Plane at an angle about the line of the axis ([`Builder::line`]) from the base: at the
    /// angle 0 the kernel's plane is the base turned onto the line, as the old one, and it turns about the line as the
    /// old one turned about the old axis, the other way where the line of the kernel runs against the old axis (the x
    /// axis of the old frame, reversed in a perpendicular plane with `flip`, whose frame `flip` turns about its y axis)
    /// and where an old plane at an angle has `flip`. The angle follows its expression; its normal is turned to the old
    /// one by [`Builder::add_as_located`].
    ///
    /// The old plane at an angle turned the normal of the base about the axis, which keeps its part along the axis: the
    /// old plane passes through the axis only where the axis lies in the base plane, and only there is it a plane of
    /// the kernel, which always passes through its line.
    ///
    /// # Errors
    /// [`TranslationError::Malformed`] for a plane without a base or an axis; [`TranslationError::Unsupported`] for an
    /// axis that does not lie in the old plane; those of [`Builder::plane_choice`], [`Builder::line`], of the angle and
    /// of [`Builder::add_as_located`].
    fn plane_about_axis(&mut self, f: &OldFeature<'_>, right_angle: bool) -> Step {
        let base = f
            .get("base")
            .ok_or_else(|| TranslationError::Malformed("the base of a plane".into()))?;
        let (base, _) = self.plane_choice(f, base)?;
        let axis = f
            .object("axis")
            .ok_or_else(|| TranslationError::Malformed("the axis of a plane".into()))?;
        let (line, direction) = self.line(f, &axis)?;
        let old = old_frame(f)?;
        if !old
            .z()
            .is_perpendicular_within(direction, PLANE_LEVER, LINEAR_RESOLUTION)
        {
            return Err(unsupported(
                "a plane at an angle about an axis that does not lie in its base plane",
            ));
        }
        let flip = f.flag("flip");
        let old_axis = if right_angle && flip { -old.x() } else { old.x() };
        let turned = against(direction, old_axis);
        let values = self.part.variable_values();
        let (angle, driver) = if right_angle {
            (FRAC_PI_2, None)
        } else {
            let angle = f.driven_number("angle", 0.0, NumberKind::Angle, values)?;
            (angle.real(), angle.driver(FeatureParameter::Angle))
        };
        let definition = PlaneDefinition::AtAngle {
            line,
            from: Some(AngleFrom::Plane(base)),
            angle,
            reverse: (flip && !right_angle) != turned,
        };
        self.add_as_located(f, [definition], driver)
    }

    /// An old plane through objects (mode `curve`: the plane of planar edges, moved by `offset` along its normal;
    /// `linePoint`: through a straight edge and a point) as a Plane through three of their points: the vertices of the
    /// edges and the points named, the first of them, the one farthest from it and the one farthest from their line.
    /// Its normal is turned to that of the old plane (as the earlier code base locates it after the feature, before
    /// `flip`); an offset or a `flip` is a second Plane, offset from the first.
    ///
    /// # Errors
    /// [`TranslationError::Unsupported`] where the objects give no three points that span a plane (a single circular
    /// edge without vertices) or a curve is no edge; [`TranslationError::Unresolved`] for a reference that does not
    /// resolve or a plane the earlier code base did not locate.
    fn plane_through(&mut self, f: &OldFeature<'_>, offsets: bool) -> Step {
        let state = self.state();
        let mut edges = Vec::new();
        for curve in f.list("curves") {
            if curve.text("kind") != Some("edge") {
                return Err(unsupported("a plane through a curve that is no edge"));
            }
            edges.push(self.edge(f, &old_edge(&curve)?)?);
        }
        if let Some(axis) = f.object("axis") {
            if axis.text("kind").is_some_and(|kind| kind != "edge") {
                return Err(unsupported("a plane through a line that is no edge"));
            }
            edges.push(self.edge(f, &old_edge(&axis)?)?);
        }
        let mut points: Vec<(Vec3, Reference)> = Vec::new();
        for e in &edges {
            let Some(Located::Edge(edge)) = state.locate(e.name()) else {
                return Err(TranslationError::Unresolved(
                    "an edge of a plane that is not there".into(),
                ));
            };
            for v in state.world().edge(edge).vertices() {
                points.push((v.point(), reference(state, state.name_of(Located::Vertex(v.id())))?));
            }
        }
        for p in f.get("points").and_then(Value::as_array).into_iter().flatten() {
            let r = self.point(p)?;
            let Some(Located::Vertex(v)) = state.locate(r.name()) else {
                return Err(unsupported("a plane through a point that is no vertex"));
            };
            points.push((state.world().vertex(v).point(), r));
        }
        let old = old_frame(f)?;
        let flip = f.flag("flip");
        let offset = if offsets { f.number("offset", 0.0)? } else { 0.0 };
        let moved = compare_exact(offset, 0.0, "a distance as the old file gives it: 0 is none") != Ordering::Equal;
        // The old plane through the objects, before `flip` reversed its normal and the offset moved it along it.
        let normal = if flip { -old.z() } else { old.z() };
        let along = if flip { -offset } else { offset };
        let built = match spanning(&points, normal) {
            Some([a, b, c]) => {
                let points = [a, b, c].map(|i| PointChoice::On(points[i].1.clone()));
                let name = self.part.new_feature_name(Token::Plane);
                self.planes.insert(f.id().to_string(), name.clone());
                self.add(Feature::Plane(PlaneFeature::new(
                    name,
                    PlaneDefinition::ThreePoints { points },
                    false,
                )))
            }
            None => self.plane_of_circle(f, &edges, old.origin() - normal * along, normal)?,
        };
        if !moved && !flip || built.is_err() {
            return Ok(built);
        }
        let (distance, reverse) = side(along);
        let name = self.planes[f.id()].clone();
        let base = PlaneChoice::On(reference(self.state(), name)?);
        let second = self.part.new_feature_name(Token::Plane);
        self.planes.insert(f.id().to_string(), second.clone());
        let definition = PlaneDefinition::Offset {
            base,
            distance,
            reverse,
        };
        Ok(self.add(Feature::Plane(PlaneFeature::new(second, definition, flip))))
    }

    /// The plane of the first circle or arc among `edges`, which no three of their points span: a hidden construction
    /// point at the start of the Edge and a Plane through it normal to the axis of the circle, through `point` with the
    /// unit normal `normal` ([`Builder::add_as`]).
    ///
    /// # Errors
    /// [`TranslationError::Unsupported`] where no Edge is a circle or an arc; those of [`Builder::add_as`].
    fn plane_of_circle(&mut self, f: &OldFeature<'_>, edges: &[Reference], point: Vec3, normal: Vec3) -> Step {
        let state = self.state();
        let circle = edges.iter().find(|e| {
            matches!(state.locate(e.name()), Some(object @ Located::Edge(_))
                if matches!(state.curve_of(object), Ok(Some((Curve::Circle(_), ..)))))
        });
        let circle = circle
            .ok_or_else(|| unsupported("a plane through objects without three points that span it"))?
            .clone();
        let name = self.part.new_feature_name(Token::ConstructionPoint);
        let start = PointFeature::new(
            name.clone(),
            PointDefinition::OnCurve {
                curve: circle.clone(),
                share: CURVE_START,
            },
        );
        let mut start = Feature::Point(start);
        start.set_hidden(true);
        if let Err(failure) = self.add(start) {
            return Ok(Err(failure));
        }
        let definition = PlaneDefinition::NormalToLine {
            line: circle,
            point: PointChoice::On(reference(self.state(), name)?),
        };
        self.add_as(f, point, normal, [definition], None)
    }

    /// An old plane normal to a path (mode `normal`) as a Plane normal to a curve at the end of the path where the old
    /// plane lay (the old origin): of a curve feature its translated curve at its start or its end; of a sketch or a 3D
    /// sketch an entity of the kernel's sketch, but construction geometry, that ends there, through a point of the
    /// sketch there ([`Builder::normal_at_ends`]).
    ///
    /// # Errors
    /// [`TranslationError::Malformed`] for a plane without a path; [`TranslationError::Unresolved`] for a path that is
    /// not there, a plane the earlier code base did not locate, and one at no end of the path; those of
    /// [`Builder::add_as_located`].
    fn plane_normal_to_path(&mut self, f: &OldFeature<'_>) -> Step {
        let id = f
            .text("path")
            .ok_or_else(|| TranslationError::Malformed("the path of a plane normal to it".into()))?;
        // Which end of the path the old plane lay at and the way its normal ran are taken from the located plane, the
        // frame the old regeneration left after `atEnd` and `flip`.
        f.unused(&["atEnd", "flip"]);
        let curves = match self.sketches.get(id) {
            Some(sketch) => {
                let state = self.state();
                let entry = state
                    .sketch(&sketch.feature)
                    .ok_or_else(|| TranslationError::Unresolved("a sketch that did not regenerate".into()))?;
                let mut curves = Vec::new();
                for name in sketch.entities.values() {
                    let Ok(pm_sketch::SketchObject::Entity(e)) = entry.sketch.object(name) else {
                        continue;
                    };
                    if !entry.sketch.entity(e).construction {
                        curves.push(reference(state, name.clone())?);
                    }
                }
                curves
            }
            None => vec![self.curve_feature(id)?],
        };
        self.normal_at_ends(f, &curves)
    }

    /// An old plane normal to a curve (mode `normalCurve`): normal to the first of its `curves` ([`Builder::curve`]),
    /// through the first of its `points` where it has one ([`Builder::point`]), else at the end of the curve where the
    /// old plane lay ([`Builder::normal_at_ends`]).
    ///
    /// # Errors
    /// [`TranslationError::Malformed`] for a plane without a curve; those of [`Builder::curve`], [`Builder::point`],
    /// [`Builder::normal_at_ends`] and [`Builder::add_as_located`].
    fn plane_normal_to_curve(&mut self, f: &OldFeature<'_>) -> Step {
        let curves = f.list("curves");
        let curve = curves
            .first()
            .ok_or_else(|| TranslationError::Malformed("the curve of a plane normal to it".into()))?;
        let curve = self.curve(f, curve)?;
        // The end of the curve and the way the normal ran are taken from the located plane, as for a path.
        f.unused(&["atEnd", "flip"]);
        match f
            .get("points")
            .and_then(Value::as_array)
            .and_then(|points| points.first())
        {
            Some(point) => {
                let point = PointChoice::On(self.point(point)?);
                self.add_as_located(f, [PlaneDefinition::NormalToCurve { curve, point }], None)
            }
            None => self.normal_at_ends(f, &[curve]),
        }
    }

    /// A Plane normal to one of `curves` (entities of a sketch, Edges or construction curves) at an end of it that lies
    /// at the origin of the old plane, within the reach of a point of a reference ([`locate::reach`]): through a point
    /// there, a point of the sketch of the entity, a Vertex of the Edge, the start or end of the construction curve.
    /// Each such pair is a candidate, and the first that gives the old plane is taken ([`Builder::add_as_located`]).
    ///
    /// # Errors
    /// [`TranslationError::Unresolved`] for a plane the earlier code base did not locate and one at no end of the
    /// curves; those of [`Builder::add_as_located`].
    fn normal_at_ends(&mut self, f: &OldFeature<'_>, curves: &[Reference]) -> Step {
        let origin = old_frame(f)?.origin();
        let state = self.state();
        let reach = locate::reach(state);
        let at_origin = |p: Vec3| match classify((p - origin).length(), reach) {
            Comparison::Less | Comparison::Within => true,
            Comparison::Greater => false,
        };
        let mut definitions = Vec::new();
        for curve in curves {
            let Some(object) = state.locate(curve.name()) else {
                continue;
            };
            let points: Vec<Name> = match object {
                Located::Curve(c) => {
                    let entry = state.curve_at(c);
                    let last = entry.point_names().len() - 1;
                    let ends = if entry.chain().is_closed() {
                        vec![0]
                    } else {
                        vec![0, last]
                    };
                    ends.into_iter()
                        .filter(|&i| at_origin(entry.point(i)))
                        .map(|i| entry.point_names()[i].clone())
                        .collect()
                }
                Located::Edge(e) => state
                    .world()
                    .edge(e)
                    .vertices()
                    .filter(|v| at_origin(v.point()))
                    .map(|v| state.name_of(Located::Vertex(v.id())))
                    .collect(),
                Located::SketchEntity(s, _) => {
                    let ends = match state.curve_of(object) {
                        Ok(Some((piece, t0, t1))) => [piece.eval(t0), piece.eval(t1)],
                        _ => continue,
                    };
                    if !ends.into_iter().any(at_origin) {
                        continue;
                    }
                    let entry = state.sketch_at(s);
                    entry
                        .sketch
                        .points()
                        .map(|(id, _)| Located::SketchPoint(s, id))
                        .filter(|&p| matches!(state.point_of(p), Ok(Some(at)) if at_origin(at)))
                        .map(|p| state.name_of(p))
                        .collect()
                }
                _ => continue,
            };
            for point in points {
                definitions.push(PlaneDefinition::NormalToCurve {
                    curve: curve.clone(),
                    point: PointChoice::On(reference(state, point)?),
                });
            }
        }
        if definitions.is_empty() {
            return Err(TranslationError::Unresolved(format!(
                "the plane {} lies at no end of its curve",
                f.id()
            )));
        }
        self.add_as_located(f, definitions, None)
    }

    /// Inserts the first of `definitions` that gives the old plane of `f` (`located.after.plane`) as a Plane, its
    /// normal turned to the old one, with the driver `driver` ([`Builder::add_as`]).
    ///
    /// # Errors
    /// [`TranslationError::Unresolved`] for a plane the earlier code base did not locate; those of
    /// [`Builder::add_as`].
    fn add_as_located(
        &mut self,
        f: &OldFeature<'_>,
        definitions: impl IntoIterator<Item = PlaneDefinition>,
        driver: Option<(FeatureParameter, pm_expression::Expression)>,
    ) -> Step {
        let old = old_frame(f)?;
        self.add_as(f, old.origin(), old.z(), definitions, driver)
    }

    /// Inserts the first of `definitions` that gives the plane through `point` with the unit normal `normal` as a
    /// Plane, its normal turned to `normal`, with the driver `driver`: a candidate gives it where its Plane is built,
    /// `point` lies in it within the reach of a point of a reference ([`locate::reach`]), and its normal lies along
    /// `normal` within the linear resolution over [`PLANE_LEVER`], as the plane of a sketch on it is checked. The Plane
    /// is the plane of `f` for the features after it.
    ///
    /// # Errors
    /// [`TranslationError::Unresolved`] where no candidate gives the plane.
    fn add_as(
        &mut self,
        f: &OldFeature<'_>,
        point: Vec3,
        normal: Vec3,
        definitions: impl IntoIterator<Item = PlaneDefinition>,
        driver: Option<(FeatureParameter, pm_expression::Expression)>,
    ) -> Step {
        let name = self.part.new_feature_name(Token::Plane);
        for definition in definitions {
            let at = self.part.features().len();
            let mut plane = Feature::Plane(PlaneFeature::new(name.clone(), definition.clone(), false));
            plane.set_drivers(driver.clone().into_iter().collect());
            let built = self.add(plane).is_ok();
            let frame = built
                .then(|| self.state().plane(&name).map(|entry| entry.frame))
                .flatten();
            let side = frame.and_then(|frame| {
                let off = frame.z().dot(point - frame.origin());
                let lies = match classify(off, locate::reach(self.state())) {
                    Comparison::Within => true,
                    Comparison::Less | Comparison::Greater => false,
                };
                (lies && frame.z().is_parallel_within(normal, PLANE_LEVER, LINEAR_RESOLUTION))
                    .then(|| against(frame.z(), normal))
            });
            self.part.remove(at);
            let Some(flip) = side else {
                continue;
            };
            self.planes.insert(f.id().to_string(), name.clone());
            let mut plane = Feature::Plane(PlaneFeature::new(name, definition, flip));
            plane.set_drivers(driver.into_iter().collect());
            return Ok(self.add(plane));
        }
        Err(TranslationError::Unresolved(format!(
            "no plane of the kernel is the old plane {}",
            f.id()
        )))
    }

    /// The line of an old axis reference for a plane through it, as the choice of an axis of the kernel, and the
    /// direction of the line in the current state ([`AxisChoice::chosen`]): an axis of the world, a line of a sketch
    /// (`sketchLine`), an Edge (`edge`) and a face (`face`) of revolution for its axis.
    ///
    /// # Errors
    /// [`TranslationError::Unresolved`] for a reference that does not resolve or an object that gives no line;
    /// [`TranslationError::Unsupported`] for another kind.
    fn line(&self, f: &OldFeature<'_>, axis: &Fields<'_>) -> Result<(AxisChoice, Vec3), TranslationError> {
        let kind = axis.text("kind");
        let choice = match kind {
            Some("edge") => AxisChoice::On(self.edge(f, &old_edge(axis)?)?),
            Some("face") => {
                let id = axis.text("id").unwrap_or_default();
                match self.faces(f, id)?.as_slice() {
                    [face] => AxisChoice::On(face.clone()),
                    faces => {
                        return Err(TranslationError::Unresolved(format!(
                            "the axis {id} is {} faces",
                            faces.len()
                        )));
                    }
                }
            }
            _ => self.axis(Some(axis))?,
        };
        let state = self.state();
        let chosen = choice.chosen(state, |r| {
            r.resolve(state, Need::One)
                .map_err(|error| FeatureError::Reference(0, error))
        });
        match chosen {
            Ok((Some(ChosenAxis::Line(line)), _)) => Ok((choice, line.direction())),
            _ => Err(TranslationError::Unresolved(format!(
                "the axis of the kind {kind:?} gives no line"
            ))),
        }
    }

    /// The axis of an old reference whose direction is the old one: an axis of the world
    /// `{"kind": "axis", "axis": "x" | "y" | "z"}`, or a line of a sketch `{"kind": "sketchLine", "sketch", "entity"}`,
    /// which runs from its first point to its second in both kernels.
    ///
    /// # Errors
    /// [`TranslationError::Malformed`] for no reference; [`TranslationError::Unresolved`] for a line of a sketch that
    /// is not there; [`TranslationError::Unsupported`] for another kind.
    pub(super) fn axis(&self, value: Option<&Fields<'_>>) -> Result<AxisChoice, TranslationError> {
        let Some(line) = value.filter(|v| v.text("kind") == Some("sketchLine")) else {
            return world_axis(value);
        };
        let sketch = self.old_sketch(line.text("sketch"))?;
        let entity = line.text("entity").unwrap_or_default();
        let name = sketch
            .entities
            .get(entity)
            .cloned()
            .ok_or_else(|| TranslationError::Unresolved(format!("no sketch line {entity}")))?;
        Ok(AxisChoice::On(reference(self.state(), name)?))
    }
}

/// Resolves an axis of the old world in the coordinates of a part or assembly.
///
/// # Errors
/// [`TranslationError::Malformed`] for no reference, [`TranslationError::Unsupported`] for any other axis.
pub(super) fn world_axis(value: Option<&Fields<'_>>) -> Result<AxisChoice, TranslationError> {
    let value = value.ok_or_else(|| TranslationError::Malformed("an axis".into()))?;
    match value.text("kind") {
        Some("axis") => match value.text("axis") {
            Some("x") => Ok(AxisChoice::Base(BaseAxis::X)),
            Some("y") => Ok(AxisChoice::Base(BaseAxis::Y)),
            Some("z") => Ok(AxisChoice::Base(BaseAxis::Z)),
            axis => Err(unsupported(format!("the world axis {axis:?}"))),
        },
        kind => Err(unsupported(format!("an axis of the kind {kind:?}"))),
    }
}

#[cfg(test)]
mod tests;
