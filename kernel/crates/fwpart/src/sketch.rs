//! The translation of an old sketch: its points at the positions the old regeneration solved them to, carried through
//! space from the old frame of the sketch into the frame the kernel gives the sketch on the same plane, and its
//! entities on them. The constraints are not translated: the geometry is that of the old part, which is what the
//! features after it build on.
//!
//! | Old entity | Entity of the kernel |
//! |---|---|
//! | `line` (p1, p2) | Line |
//! | `circle` (c, r) | Circle |
//! | `arc` (c, p1, p2), counterclockwise from p1 to p2 in the old frame | Arc from p1 over its middle to p2 |
//! | `ellipse` (c, p the end of one semi-axis, r the other semi-axis) | Ellipse |
//! | `spline` (pts), cubic through the points by chord length, natural ends | Spline through the points at the chord-length nodes |
//! | `cvspline` (pts, degree, knots), by control points; its legs (`leg`) left out | Spline by control points, knots in [0, 1] |
//! | `point` (p) | Point |
//!
//! An old 3D sketch (`sketch3d`) becomes a spatial sketch with its points where it has them, the old world being the
//! kernel's: its lines, its arcs (the minor arc from p1 to p2 about c, its middle where the sum of the radii to its
//! ends points), its splines of both kinds and its point entities. Its references to the model (`ref`) take a
//! derivation, which a translation of the geometry alone does not make: unsupported.
//!
//! Ends of entities that lie within [`JOIN_DISTANCE`] of each other in the kernel's frame are one point, so that the
//! regions close where the old profiles did.

use std::cmp::Ordering;
use std::collections::BTreeMap;
use std::f64::consts::TAU;

use pm_features::{BasePlane, Feature, FeatureFailure, PlaneChoice, SketchFeature};
use pm_geometry::{CubicEnds, Frame};
use pm_naming::{Name, Token};
use pm_numerics::{
    ANGULAR_RESOLUTION, Comparison, LINEAR_RESOLUTION, MIN_FEATURE_FACTOR, Vec3, atan2, compare_exact,
    compare_with_tolerance, sin_cos,
};
use pm_sketch::{
    ArcEntity, CircleEntity, ControlPointSplineEntity, EllipseEntity, EntityGeometry, InterpolatingSplineEntity,
    LineEntity, PointEntity, Sketch, SketchEdit, SketchRef, SketchSpace,
};
use serde_json::Value;

use super::document::{OldFeature, number, vec3};
use super::{Builder, Step, locate, reference, unsupported};
use crate::TranslationError;

/// The distance within which two ends of entities of a translated sketch are one point of it: the minimum size of an
/// edge at the linear resolution, `MIN_FEATURE_FACTOR` · `LINEAR_RESOLUTION`, 10⁻⁴ mm. A gap narrower than that is no
/// edge the kernel could build between the ends.
pub const JOIN_DISTANCE: f64 = MIN_FEATURE_FACTOR * LINEAR_RESOLUTION;

/// The lever over which the normal of an old sketch and that of the kernel's sketch on the same plane are compared, in
/// mm: a millimetre of the plane, so that the linear resolution bounds the angle between them. Both come from the same
/// plane, so they agree far closer; the check catches a sketch placed on another plane.
const PLANE_LEVER: f64 = 1.0;

/// A sketch of the old part as the kernel has it.
///
/// Invariant: `entities` and `points` name objects of the sketch of `feature`; `old` and `kernel` lie in one plane, or
/// both are the frame of the world for a spatial sketch. Established by [`Builder::sketch`] and [`Builder::sketch3d`].
#[derive(Clone, Debug)]
pub(super) struct OldSketch {
    /// The name of the sketch feature of the kernel.
    pub feature: Name,
    /// Per id of an old entity the name of the entity of the kernel.
    pub entities: BTreeMap<String, Name>,
    /// Per id of an old point the name of the point of the kernel.
    pub points: BTreeMap<String, Name>,
    /// The frame of the old sketch, in which its coordinates are given.
    pub old: Frame,
    /// The frame the kernel gives the sketch.
    pub kernel: Frame,
    /// The space of the sketch: an old 3D sketch is spatial, spans no plane and has no profile.
    pub space: SketchSpace,
}

/// The frame of an old standard plane: `front` the x-y plane, `top` the x-z plane with the normal +Y, `right` the y-z
/// plane with the normal +X.
pub(super) fn standard_frame(id: &str) -> Option<Frame> {
    let frame = |x: Vec3, y: Vec3, z: Vec3| Frame::from_axes(Vec3::ZERO, x, y, z);
    match id {
        "front" => Some(frame(Vec3::X, Vec3::Y, Vec3::Z)),
        "top" => Some(frame(Vec3::X, -Vec3::Z, Vec3::Y)),
        "right" => Some(frame(-Vec3::Z, Vec3::Y, Vec3::X)),
        _ => None,
    }
}

/// The base plane of the kernel in the plane of an old standard plane: front Top, top Front, right Right.
fn standard_plane(id: &str) -> Option<BasePlane> {
    match id {
        "front" => Some(BasePlane::Top),
        "top" => Some(BasePlane::Front),
        "right" => Some(BasePlane::Right),
        _ => None,
    }
}

/// The frame `{"origin", "x", "y", "z"}` of the block `located`.
fn located_frame(value: &Value) -> Option<Frame> {
    let axis = |key: &str| value.get(key).and_then(vec3);
    Some(Frame::from_axes(axis("origin")?, axis("x")?, axis("y")?, axis("z")?))
}

/// The points of an old sketch as the kernel's frame has them, joined within [`JOIN_DISTANCE`], with the edits that
/// create them.
struct Points {
    /// The edits so far.
    edits: Vec<SketchEdit>,
    /// The points created so far: their position and the edit that creates them.
    placed: Vec<(Vec3, usize)>,
}

impl Points {
    /// The point at `p`: one created before within [`JOIN_DISTANCE`], or a new one.
    fn at(&mut self, p: Vec3) -> SketchRef {
        let near = self.placed.iter().find(|(q, _)| q.coincides(p, JOIN_DISTANCE));
        let edit = match near {
            Some(&(_, edit)) => edit,
            None => {
                let edit = self.edits.len();
                self.edits.push(SketchEdit::AddPoint { position: p });
                self.placed.push((p, edit));
                edit
            }
        };
        SketchRef::Created { edit, index: 0 }
    }

    /// A point of its own at `p`, joined with none: the middle of an arc, an inner control point.
    fn own(&mut self, p: Vec3) -> SketchRef {
        let edit = self.edits.len();
        self.edits.push(SketchEdit::AddPoint { position: p });
        SketchRef::Created { edit, index: 0 }
    }
}

/// An old sketch while its entities are read: its points in the old frame and the carrying into the kernel's.
///
/// Invariant: for a planar sketch the old points have z = 0 and `from` and `to` lie in one plane; for a spatial one
/// both frames are that of the world. Established by [`Builder::sketch`] and [`Builder::sketch3d`].
struct Reading<'a> {
    /// The old points by id, in the old frame.
    old: BTreeMap<&'a str, Vec3>,
    /// The frame of the old sketch.
    from: Frame,
    /// The frame of the kernel.
    to: Frame,
    /// The space of the sketch, on which what the old format means by an arc depends.
    space: SketchSpace,
}

impl Reading<'_> {
    /// The position of the old point `id` in the old frame.
    fn old(&self, id: Option<&str>) -> Result<Vec3, TranslationError> {
        id.and_then(|id| self.old.get(id).copied())
            .ok_or_else(|| TranslationError::Malformed(format!("a sketch point {id:?}")))
    }

    /// The point `p` of the old frame in the kernel's, in a planar sketch on its plane.
    fn carry(&self, p: Vec3) -> Vec3 {
        let local = self.to.local(self.from.global(p));
        match self.space {
            SketchSpace::Planar => Vec3::new(local.x, local.y, 0.0),
            SketchSpace::Spatial => local,
        }
    }

    /// The old point `id` in the kernel's frame.
    fn at(&self, id: Option<&str>) -> Result<Vec3, TranslationError> {
        Ok(self.carry(self.old(id)?))
    }

    /// The old points the list `pts` of the entity `e` names, in the kernel's frame.
    fn listed(&self, e: &Value) -> Result<Vec<Vec3>, TranslationError> {
        let ids = e.get("pts").and_then(Value::as_array).into_iter().flatten();
        ids.map(|id| self.at(id.as_str())).collect()
    }
}

impl Builder {
    /// Translates the old sketch `f` into a sketch feature: on the base plane, the plane feature or the face it lies
    /// on, its points carried into the kernel's frame, its entities on them.
    pub(super) fn sketch(&mut self, f: &OldFeature<'_>) -> Step {
        let plane = f
            .get("plane")
            .ok_or_else(|| TranslationError::Malformed("the plane of a sketch".into()))?;
        let id = plane.get("id").and_then(Value::as_str).unwrap_or_default();
        let (placement, standard) = match plane.get("kind").and_then(Value::as_str) {
            Some("std") => {
                let base = standard_plane(id).ok_or_else(|| unsupported(format!("the standard plane {id}")))?;
                (PlaneChoice::Base(base), standard_frame(id))
            }
            Some("feature") => {
                let name = self
                    .planes
                    .get(id)
                    .cloned()
                    .ok_or_else(|| TranslationError::Unresolved(format!("no plane {id}")))?;
                (PlaneChoice::On(reference(self.state(), name)?), None)
            }
            Some("face") => {
                let faces = locate::faces_at(self.state(), &f.face_points(id)?)?;
                let [face] = faces.as_slice() else {
                    return Err(TranslationError::Unresolved(format!(
                        "the face {id} is {} faces",
                        faces.len()
                    )));
                };
                let name = self.state().world().face(*face).name().clone();
                (PlaneChoice::On(reference(self.state(), name)?), None)
            }
            other => return Err(unsupported(format!("a sketch on {other:?}"))),
        };
        let old = f
            .located()
            .and_then(|l| l.get("frame"))
            .and_then(located_frame)
            .or(standard)
            .ok_or_else(|| TranslationError::Unresolved(format!("no frame of the sketch {}", f.id())))?;
        let name = self.part.new_feature_name(Token::Sketch);
        let blank = Sketch::new(name.clone(), BasePlane::Top.frame(false));
        let kernel = match SketchFeature::new(name.clone(), placement.clone(), false, blank.clone()).frame(self.state())
        {
            Ok(frame) => frame,
            Err(_) => {
                // The plane does not resolve: the sketch fails as it regenerates, with the reason.
                let feature = SketchFeature::new(name, placement, false, blank);
                return Ok(self.add(Feature::Sketch(feature)));
            }
        };
        if !old.z().is_parallel_within(kernel.z(), PLANE_LEVER, LINEAR_RESOLUTION) {
            return Err(TranslationError::Unresolved(format!(
                "the plane of the sketch {} is another",
                f.id()
            )));
        }
        let solved = f.located().and_then(|l| l.get("points"));
        let mut positions: BTreeMap<&str, Vec3> = BTreeMap::new();
        for p in f.get("points").and_then(Value::as_array).into_iter().flatten() {
            let Some(pid) = p.get("id").and_then(Value::as_str) else {
                return Err(TranslationError::Malformed("a sketch point without id".into()));
            };
            let at = solved
                .and_then(|s| s.get(pid))
                .and_then(Value::as_array)
                .and_then(|xy| Some(Vec3::new(xy.first()?.as_f64()?, xy.get(1)?.as_f64()?, 0.0)));
            let at = match at {
                Some(at) => at,
                None => Vec3::new(
                    number(p.get("x"), 0.0).map_err(|()| unsupported("an expression in a sketch point"))?,
                    number(p.get("y"), 0.0).map_err(|()| unsupported("an expression in a sketch point"))?,
                    0.0,
                ),
            };
            positions.insert(pid, at);
        }
        let reading = Reading {
            old: positions,
            from: old,
            to: kernel,
            space: SketchSpace::Planar,
        };
        self.translate_sketch(f, name, blank, reading, |name, sketch| {
            SketchFeature::new(name, placement, false, sketch)
        })
    }

    /// Translates the old 3D sketch `f` into a spatial sketch: its points where the old sketch has them (the old world
    /// and the kernel's are one), and its entities on them (see the module).
    pub(super) fn sketch3d(&mut self, f: &OldFeature<'_>) -> Step {
        let name = self.part.new_feature_name(Token::SpatialSketch);
        let world = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("the axes of the world are a frame");
        let mut positions: BTreeMap<&str, Vec3> = BTreeMap::new();
        for p in f.get("points").and_then(Value::as_array).into_iter().flatten() {
            let Some(pid) = p.get("id").and_then(Value::as_str) else {
                return Err(TranslationError::Malformed("a sketch point without id".into()));
            };
            let coordinate = |key: &str| {
                number(p.get(key), 0.0).map_err(|()| unsupported("an expression in a point of a 3D sketch"))
            };
            positions.insert(pid, Vec3::new(coordinate("x")?, coordinate("y")?, coordinate("z")?));
        }
        let reading = Reading {
            old: positions,
            from: world,
            to: world,
            space: SketchSpace::Spatial,
        };
        let blank = Sketch::new_spatial(name.clone(), world);
        self.translate_sketch(f, name, blank, reading, SketchFeature::spatial)
    }

    /// Adds the sketch feature `feature` makes of `name` and the sketch `blank` with the entities of the old sketch `f`
    /// on it, read by `reading`: per old entity the entity of the kernel ([`entity`]), a leg of a control polygon left
    /// to the kernel, which makes the polygon with its spline. Records the old sketch with its entities and points.
    ///
    /// # Errors
    /// [`TranslationError::Malformed`] for an entity without id or the fields of its kind;
    /// [`TranslationError::Unsupported`] for an entity the kernel lacks. A sketch the kernel refuses is the failure of
    /// the feature.
    fn translate_sketch(
        &mut self,
        f: &OldFeature<'_>,
        name: Name,
        blank: Sketch,
        reading: Reading<'_>,
        feature: impl FnOnce(Name, Sketch) -> SketchFeature,
    ) -> Step {
        let mut points = Points {
            edits: Vec::new(),
            placed: Vec::new(),
        };
        let mut entities: Vec<(String, usize)> = Vec::new();
        for e in f.get("entities").and_then(Value::as_array).into_iter().flatten() {
            let eid = e
                .get("id")
                .and_then(Value::as_str)
                .ok_or_else(|| TranslationError::Malformed("a sketch entity without id".into()))?;
            if e.get("leg").is_some() {
                continue;
            }
            let construction = e.get("construction").and_then(Value::as_bool) == Some(true);
            let Some(geometry) = entity(e, &reading, &mut points)? else {
                continue;
            };
            entities.push((eid.to_string(), points.edits.len()));
            points.edits.push(SketchEdit::AddEntity { geometry, construction });
        }
        let (sketch, names) = match blank.edit(&points.edits) {
            Ok(solved) => solved,
            Err(error) => {
                return Ok(Err(FeatureFailure {
                    feature: self.part.features().len(),
                    feature_name: name,
                    error: pm_features::FeatureError::Sketch(error),
                }));
            }
        };
        let entities: BTreeMap<String, Name> = entities
            .into_iter()
            .map(|(id, edit)| (id, names[edit][0].clone()))
            .collect();
        let mut named_points = BTreeMap::new();
        for (&id, &p) in &reading.old {
            let carried = reading.carry(p);
            if let Some(&(_, edit)) = points.placed.iter().find(|(q, _)| q.coincides(carried, JOIN_DISTANCE)) {
                named_points.insert(id.to_string(), names[edit][0].clone());
            }
        }
        self.sketches.insert(
            f.id().to_string(),
            OldSketch {
                feature: name.clone(),
                entities,
                points: named_points,
                old: reading.from,
                kernel: reading.to,
                space: reading.space,
            },
        );
        Ok(self.add(Feature::Sketch(feature(name, sketch))))
    }
}

/// The entity of the kernel for the old entity `e`, its points from `points`; none for an entity that has no curve
/// in the kernel's frame (a line whose ends are one point). The old format has circles and ellipses only in a planar
/// sketch, and two arcs: counterclockwise in the plane of a planar sketch, the minor arc ([`minor_arc`]) in a 3D one.
///
/// # Errors
/// [`TranslationError::Malformed`] for an entity whose points are missing; [`TranslationError::Unsupported`] for a kind
/// of entity the kernel lacks or the sketch does not have, an expression in a dimension of a circle or an ellipse,
/// and those of [`minor_arc`], [`spline`] and [`control_point_spline`].
fn entity(
    e: &Value,
    r: &Reading<'_>,
    points: &mut Points,
) -> Result<Option<EntityGeometry<SketchRef>>, TranslationError> {
    let key = |k: &str| e.get(k).and_then(Value::as_str);
    let closed = e.get("closed").and_then(Value::as_bool) == Some(true);
    let geometry = match (e.get("type").and_then(Value::as_str), r.space) {
        (Some("line"), _) => {
            let (start, end) = (points.at(r.at(key("p1"))?), points.at(r.at(key("p2"))?));
            if start == end {
                return Ok(None);
            }
            EntityGeometry::Line(LineEntity { start, end })
        }
        (Some("circle"), SketchSpace::Planar) => {
            let center = points.at(r.at(key("c"))?);
            let radius = number(e.get("r"), 0.0)
                .map_err(|()| unsupported("an expression in a circle"))?
                .abs();
            EntityGeometry::Circle(CircleEntity { center, radius })
        }
        (Some("arc"), SketchSpace::Planar) => {
            let (c, a, b) = (r.old(key("c"))?, r.old(key("p1"))?, r.old(key("p2"))?);
            let a0 = atan2(a.y - c.y, a.x - c.x);
            let sweep = (atan2(b.y - c.y, b.x - c.x) - a0).rem_euclid(TAU);
            // An arc from a point back to it runs all the way round, as the old sketch draws it.
            let sweep = match compare_with_tolerance(sweep, 0.0, ANGULAR_RESOLUTION) {
                Comparison::Within | Comparison::Less => TAU,
                Comparison::Greater => sweep,
            };
            let (sin, cos) = sin_cos(a0 + sweep / 2.0);
            let mid = c + Vec3::new(cos, sin, 0.0) * (a - c).length();
            EntityGeometry::Arc(ArcEntity {
                center: points.at(r.carry(c)),
                start: points.at(r.carry(a)),
                mid: points.own(r.carry(mid)),
                end: points.at(r.carry(b)),
            })
        }
        (Some("arc"), SketchSpace::Spatial) => minor_arc(r.at(key("c"))?, r.at(key("p1"))?, r.at(key("p2"))?, points)?,
        (Some("ellipse"), SketchSpace::Planar) => {
            let (c, p) = (r.old(key("c"))?, r.old(key("p"))?);
            let minor = number(e.get("r"), 0.0)
                .map_err(|()| unsupported("an expression in an ellipse"))?
                .abs();
            let along = (p - c) * (1.0 / (p - c).length());
            let q = c + Vec3::new(-along.y, along.x, 0.0) * minor;
            EntityGeometry::Ellipse(EllipseEntity {
                center: points.at(r.carry(c)),
                major: points.at(r.carry(p)),
                minor: points.at(r.carry(q)),
            })
        }
        (Some("spline"), _) => spline(&r.listed(e)?, closed, points)?,
        (Some("cvspline"), _) => control_point_spline(e, &r.listed(e)?, points)?,
        (Some("point"), _) => EntityGeometry::Point(PointEntity {
            point: points.at(r.at(key("p"))?),
        }),
        (other, space) => return Err(unsupported(format!("the entity {other:?} of a {space:?} sketch"))),
    };
    Ok(Some(geometry))
}

/// The arc of an old 3D sketch about `c` from `a` to `b` (in the kernel's frame): the minor arc, its middle where the
/// sum of the radii to its ends points.
///
/// # Errors
/// [`TranslationError::Unsupported`] where the centre and the ends lie on one line within the linear resolution over
/// the radius (a half circle, an arc back to its start, one without radius): they span no plane for the arc.
fn minor_arc(c: Vec3, a: Vec3, b: Vec3, points: &mut Points) -> Result<EntityGeometry<SketchRef>, TranslationError> {
    let (ra, rb) = (a - c, b - c);
    let radius = ra.length();
    let spans = match (ra.normalized(), rb.normalized()) {
        (Some(ua), Some(ub)) => !ua.is_parallel_within(ub, radius, LINEAR_RESOLUTION),
        _ => false,
    };
    if !spans {
        return Err(unsupported(
            "an arc of a 3D sketch whose centre and ends lie on one line",
        ));
    }
    let towards = (ra + rb)
        .normalized()
        .expect("the radii to the ends of an arc whose points span a plane are not opposite");
    Ok(EntityGeometry::Arc(ArcEntity {
        center: points.at(c),
        start: points.at(a),
        mid: points.own(c + towards * radius),
        end: points.at(b),
    }))
}

/// The most control points of an open spline that the old sketch makes one Bézier span by default (degree n − 1).
const OLD_BEZIER_POINTS: usize = 8;

/// The degree the old sketch gives an open spline of more control points than [`OLD_BEZIER_POINTS`] by default.
const OLD_SPLINE_DEGREE: usize = 5;

/// The degree the old sketch gives a closed spline by default, at most the number of points less one.
const OLD_CLOSED_DEGREE: usize = 3;

/// The spline by control points `carried` (in the kernel's frame) of the old entity `e` as the old sketch draws it: of
/// the degree it stores, or the one it gives by default (an open spline of up to [`OLD_BEZIER_POINTS`] points one
/// Bézier span, of more [`OLD_SPLINE_DEGREE`], a closed one [`OLD_CLOSED_DEGREE`]); its knots, where it stores them,
/// scaled to [0, 1] (of an open spline the whole clamped vector, of a closed one the knots of one period), else
/// uniform. Its ends join the points of other curves; its inner control points are points of their own.
///
/// # Errors
/// [`TranslationError::Unsupported`] for a spline the kernel does not take: one that is not C2 everywhere (a degree
/// 1 or 2 over several spans, a knot too often), too few points, or knots that do not fit its points.
fn control_point_spline(
    e: &Value,
    carried: &[Vec3],
    points: &mut Points,
) -> Result<EntityGeometry<SketchRef>, TranslationError> {
    let closed = e.get("closed").and_then(Value::as_bool) == Some(true);
    let degree = e
        .get("degree")
        .and_then(Value::as_u64)
        .map(|d| usize::try_from(d).unwrap_or(usize::MAX));
    let knots: Option<Vec<f64>> = e
        .get("knots")
        .and_then(Value::as_array)
        .map(|l| l.iter().filter_map(Value::as_f64).collect())
        .filter(|k: &Vec<f64>| !k.is_empty());
    let n = carried.len();
    let degree = degree.unwrap_or(if closed {
        OLD_CLOSED_DEGREE.min(n.saturating_sub(1))
    } else if n <= OLD_BEZIER_POINTS {
        n.saturating_sub(1)
    } else {
        OLD_SPLINE_DEGREE
    });
    let knots = match knots.as_deref() {
        None => None,
        Some(k) => {
            let (lo, hi) = if closed {
                (k[0], k[k.len() - 1])
            } else {
                (k[degree.min(k.len() - 1)], k[n.min(k.len() - 1)])
            };
            if compare_exact(hi, lo, "two knots of the vector the old sketch stores") != Ordering::Greater {
                return Err(unsupported("a spline by control points whose knots span no range"));
            }
            let scaled = k
                .iter()
                .enumerate()
                .map(|(i, &x)| match (closed, i <= degree, i + degree + 1 >= k.len()) {
                    (false, true, _) => 0.0,
                    (false, false, true) => 1.0,
                    _ => (x - lo) / (hi - lo),
                });
            Some(scaled.collect::<Vec<f64>>())
        }
    };
    let indexed = EntityGeometry::ControlPointSpline(ControlPointSplineEntity {
        points: (0..n).collect(),
        degree,
        closed,
        knots: knots.clone(),
    });
    if indexed.is_degenerate() {
        return Err(unsupported(
            "a spline by control points that is not C2 everywhere or does not fit its knots",
        ));
    }
    let refs = carried
        .iter()
        .enumerate()
        .map(|(i, &p)| {
            if !closed && (i == 0 || i + 1 == n) {
                points.at(p)
            } else {
                points.own(p)
            }
        })
        .collect();
    Ok(EntityGeometry::ControlPointSpline(ControlPointSplineEntity {
        points: refs,
        degree,
        closed,
        knots,
    }))
}

/// The spline through `carried` (the fit points in the kernel's frame) as the old sketch draws it: open with natural
/// ends at the chord-length nodes, or closed at the kernel's centripetal nodes, which the kernel takes for a closed
/// spline; a point repeated in a row is dropped.
///
/// # Errors
/// [`TranslationError::Unsupported`] for fewer than two distinct points, three for a closed spline.
fn spline(carried: &[Vec3], closed: bool, points: &mut Points) -> Result<EntityGeometry<SketchRef>, TranslationError> {
    let mut fit: Vec<Vec3> = Vec::with_capacity(carried.len());
    for &p in carried {
        let repeated = fit.last().is_some_and(|q: &Vec3| q.coincides(p, JOIN_DISTANCE));
        if !repeated {
            fit.push(p);
        }
    }
    if closed && fit.len() > 2 {
        let (first, last) = (fit[0], fit[fit.len() - 1]);
        if first.coincides(last, JOIN_DISTANCE) {
            fit.pop();
        }
    }
    if fit.len() < 2 || closed && fit.len() < 3 {
        return Err(unsupported("a spline through too few points"));
    }
    let (ends, nodes) = if closed {
        (CubicEnds::Closed, None)
    } else {
        let mut lengths = vec![0.0];
        for pair in fit.windows(2) {
            let last = lengths[lengths.len() - 1];
            lengths.push(last + (pair[1] - pair[0]).length());
        }
        let total = lengths[lengths.len() - 1];
        (
            CubicEnds::Open([None, None]),
            Some(lengths.iter().map(|l| l / total).collect()),
        )
    };
    let refs: Vec<SketchRef> = fit.iter().map(|&p| points.at(p)).collect();
    Ok(EntityGeometry::InterpolatingSpline(InterpolatingSplineEntity {
        points: refs,
        ends,
        nodes,
    }))
}

#[cfg(test)]
mod tests {
    use serde_json::json;

    use super::*;

    #[test]
    fn the_old_standard_planes_lie_in_the_planes_of_the_base_planes_they_become() {
        for id in ["front", "top", "right"] {
            let old = standard_frame(id).expect("a standard plane");
            let base = standard_plane(id).expect("a standard plane");
            assert!(
                old.z().is_parallel_within(base.normal(), 1.0, ANGULAR_RESOLUTION),
                "{id}"
            );
            assert_eq!(old.x().cross(old.y()), old.z(), "{id} is right-handed");
        }
        assert!(standard_frame("bottom").is_none());
    }

    #[test]
    fn a_point_is_carried_through_space_from_the_old_frame_into_the_kernels() {
        // The old top plane and the kernel's Front plane: the same plane with opposite normals.
        let reading = Reading {
            old: BTreeMap::new(),
            from: standard_frame("top").expect("a standard plane"),
            to: BasePlane::Front.frame(false),
            space: SketchSpace::Planar,
        };
        let p = Vec3::new(3.0, 4.0, 0.0);
        let space = reading.from.global(p);
        let carried = reading.carry(p);
        assert_eq!(carried.z, 0.0, "on the plane of the kernel's sketch");
        assert!((reading.to.global(carried) - space).length() < 1e-12);
        // In a spatial sketch both frames are the world's, and a point stays where it is.
        let world = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("the axes of the world");
        let spatial = Reading {
            old: BTreeMap::new(),
            from: world,
            to: world,
            space: SketchSpace::Spatial,
        };
        let q = Vec3::new(3.0, 4.0, 5.0);
        assert_eq!(spatial.carry(q), q);
    }

    #[test]
    fn the_arc_of_a_3d_sketch_is_the_minor_arc_and_needs_a_plane() {
        let mut points = Points {
            edits: Vec::new(),
            placed: Vec::new(),
        };
        let c = Vec3::new(1.0, 1.0, 1.0);
        let (a, b) = (c + Vec3::new(0.0, 2.0, 0.0), c + Vec3::new(0.0, 0.0, 2.0));
        let EntityGeometry::Arc(arc) = minor_arc(c, a, b, &mut points).expect("an arc") else {
            panic!("an arc");
        };
        let SketchRef::Created { edit, .. } = arc.mid else {
            panic!("a point of its own");
        };
        let SketchEdit::AddPoint { position } = points.edits[edit] else {
            panic!("a point");
        };
        let half = std::f64::consts::SQRT_2;
        assert!(position.dist(c + Vec3::new(0.0, half, half)) < 1e-12, "{position:?}");
        // A half circle, an arc back to its start and one without radius span no plane.
        assert!(minor_arc(c, a, c - Vec3::new(0.0, 2.0, 0.0), &mut points).is_err());
        assert!(minor_arc(c, a, a, &mut points).is_err());
        assert!(minor_arc(c, c, b, &mut points).is_err());
    }

    #[test]
    fn ends_within_the_join_distance_are_one_point_and_a_middle_is_a_point_of_its_own() {
        let mut points = Points {
            edits: Vec::new(),
            placed: Vec::new(),
        };
        let a = points.at(Vec3::new(1.0, 1.0, 0.0));
        let b = points.at(Vec3::new(1.0, 1.0, JOIN_DISTANCE / 2.0));
        assert_eq!(a, b);
        let c = points.at(Vec3::new(1.0, 1.0 + 2.0 * JOIN_DISTANCE, 0.0));
        assert_ne!(a, c);
        let mid = points.own(Vec3::new(1.0, 1.0, 0.0));
        assert_ne!(a, mid);
        assert_eq!(points.edits.len(), 3);
    }

    #[test]
    fn an_open_spline_takes_the_chord_length_nodes_and_drops_a_repeated_point() {
        let mut points = Points {
            edits: Vec::new(),
            placed: Vec::new(),
        };
        let fit = [
            Vec3::new(0.0, 0.0, 0.0),
            Vec3::new(1.0, 0.0, 0.0),
            Vec3::new(1.0, 0.0, 0.0),
            Vec3::new(4.0, 0.0, 0.0),
        ];
        let EntityGeometry::InterpolatingSpline(s) = spline(&fit, false, &mut points).expect("a spline") else {
            panic!("a spline");
        };
        assert_eq!(s.points.len(), 3);
        assert_eq!(s.nodes, Some(vec![0.0, 0.25, 1.0]));
        assert_eq!(s.ends, CubicEnds::Open([None, None]));
        assert!(spline(&fit[..1], false, &mut points).is_err());
    }

    #[test]
    fn a_spline_by_control_points_keeps_its_degree_and_its_knots_scaled_or_takes_the_old_defaults() {
        let mut points = Points {
            edits: Vec::new(),
            placed: Vec::new(),
        };
        let polygon: Vec<Vec3> = (0..6).map(|i| Vec3::new(i as f64, (i % 2) as f64, 0.0)).collect();
        // Stored: a cubic over [0, 3] with its inner knots at 1 and 2.5, scaled to [0, 1].
        let stored = json!({"degree": 3, "knots": [0, 0, 0, 0, 1, 2.5, 3, 3, 3, 3]});
        let EntityGeometry::ControlPointSpline(s) =
            control_point_spline(&stored, &polygon, &mut points).expect("a spline")
        else {
            panic!("a spline by control points");
        };
        let expected = [0.0, 0.0, 0.0, 0.0, 1.0 / 3.0, 2.5 / 3.0, 1.0, 1.0, 1.0, 1.0];
        let knots = s.knots.expect("its own");
        assert!(
            knots.iter().zip(expected).all(|(k, e)| (k - e).abs() < 1e-15),
            "{knots:?}"
        );
        // By default: six points of the old sketch are one Bézier span of degree 5, a closed one cubic.
        let EntityGeometry::ControlPointSpline(bezier) =
            control_point_spline(&json!({}), &polygon, &mut points).expect("a spline")
        else {
            panic!("a spline by control points");
        };
        assert_eq!((bezier.degree, bezier.knots), (5, None));
        let EntityGeometry::ControlPointSpline(ring) =
            control_point_spline(&json!({"closed": true}), &polygon, &mut points).expect("a spline")
        else {
            panic!("a spline by control points");
        };
        assert_eq!(ring.degree, 3);
        // A parabola over several spans is only C1 at its knots: the kernel takes none; nor knots without a range.
        assert!(control_point_spline(&json!({"degree": 2}), &polygon, &mut points).is_err());
        let flat = json!({"degree": 3, "knots": [1, 1, 1, 1, 1, 1, 1, 1, 1, 1]});
        assert!(control_point_spline(&flat, &polygon, &mut points).is_err());
    }
}
