//! The translation of an old sketch: its points at the positions the old regeneration solved them to, carried through
//! space from the old frame of the sketch into the frame the kernel gives the sketch on the same plane, its entities
//! on them, and what its solver held as constraints of the kernel (module `constraints`). The sketch is written as the
//! content of a stored sketch, which the kernel reads without a solve and solves when its feature regenerates: a
//! solved old sketch is a solution of the kernel's constraints, so its geometry stays that of the old part, which is
//! what the features after it build on.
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
//! | `ref` of the kind edge, with its points (`pts`) | the Convert of the edge, its yielded points the old points |
//!
//! An old 3D sketch (`sketch3d`) becomes a spatial sketch with its points where it has them, the old world being the
//! kernel's: its lines, its arcs (the minor arc from p1 to p2 about c, its middle where the sum of the radii to its
//! ends points), its splines of both kinds and its point entities. Its references to the model (`ref`) take a
//! derivation, which a translation of the geometry alone does not make: unsupported.
//!
//! A face a feature names as a plane (the face of a sketch, the neutral plane of a draft, the plane of a mirror) is the
//! face of that old name in the plane the old kernel resolved it to ([`Builder::plane_face`]): the name can have pieces
//! in several planes (a cap cut in two at different heights), of which the old kernel took one.
//!
//! Ends of entities that lie within [`JOIN_DISTANCE`] of each other in the kernel's frame are one point, so that the
//! regions close where the old profiles did; so are two points the old sketch relates as coincident, and a free end of
//! a curve within [`PROFILE_GAP`] of the end of another, which the old profile ended there. The old origin (`O`) is
//! the origin of the kernel's sketch where it lies there, and a point at its place joins it as it joins any point.

use std::cmp::Ordering;
use std::collections::BTreeMap;
use std::f64::consts::TAU;

use pm_features::{BasePlane, Feature, FeatureFailure, Located, Part, PlaneChoice, SketchFeature};
use pm_geometry::{CubicEnds, Frame};
use pm_naming::{Name, Token};
use pm_numerics::{
    ANGULAR_RESOLUTION, Comparison, LINEAR_RESOLUTION, MIN_FEATURE_FACTOR, Vec3, atan2, classify, compare_exact,
    compare_with_tolerance, largest_exact, sin_cos,
};
use pm_sketch::{
    ArcEntity, CircleEntity, ControlPointSplineEntity, DerivationKind, EllipseEntity, EntityGeometry,
    InterpolatingSplineEntity, LineEntity, PointEntity, Sketch, SketchEdit, SketchRef, SketchSpace,
};
use pm_topology::FaceId;
use serde_json::Value;

use super::constraints::{self, Axes, ORIGIN, ShapedEnd, Translated};
use super::document::{OldFeature, number, old_edge_in, vec3};
use super::{Builder, Step, locate, reference, unsupported};
use crate::TranslationError;

/// The distance within which two ends of entities of a translated sketch are one point of it: the minimum size of an
/// edge at the linear resolution, `MIN_FEATURE_FACTOR` · `LINEAR_RESOLUTION`, 10⁻⁴ mm. A gap narrower than that is no
/// edge the kernel could build between the ends.
pub const JOIN_DISTANCE: f64 = MIN_FEATURE_FACTOR * LINEAR_RESOLUTION;

/// The distance within which the profile of an old sketch ended a free end of a curve at the end of another, in mm: 1
/// micron, a value of the old format. Its regions closed such a gap, which no snap of the old sketch closed (a curve
/// converted from an edge of the model ending a third of a micron beside the vertex the next line was snapped to).
pub const PROFILE_GAP: f64 = 1e-3;

/// The lever over which the normal of an old sketch and that of the kernel's sketch on the same plane are compared, in
/// mm: a millimetre of the plane, so that the linear resolution bounds the angle between them. Both come from the same
/// plane, so they agree far closer; the check catches a sketch placed on another plane.
pub(super) const PLANE_LEVER: f64 = 1.0;

/// A sketch of the old part as the kernel has it.
///
/// Invariant: `entities` and `points` name objects of the sketch of `feature`, whose entities stand in the order of
/// the old file; `old` and `kernel` lie in one plane, or both are the frame of the world for a spatial sketch.
/// Established by [`Builder::sketch`] and [`Builder::sketch3d`].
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
pub(super) fn standard_plane(id: &str) -> Option<BasePlane> {
    match id {
        "front" => Some(BasePlane::Top),
        "top" => Some(BasePlane::Front),
        "right" => Some(BasePlane::Right),
        _ => None,
    }
}

/// The frame `{"origin", "x", "y", "z"}` of the block `located`.
pub(super) fn located_frame(value: &Value) -> Option<Frame> {
    let axis = |key: &str| value.get(key).and_then(vec3);
    Some(Frame::from_axes(axis("origin")?, axis("x")?, axis("y")?, axis("z")?))
}

/// A point of the old sketch as an entity or a constraint names it: its id and its place in the kernel's frame.
#[derive(Clone, Copy, Debug, PartialEq)]
struct OldPoint<'a> {
    /// The id of the point in the old sketch.
    id: &'a str,
    /// Its place, carried into the kernel's frame.
    at: Vec3,
}

/// The plane the old kernel resolved the face name `id` to for the old feature `f`, which names the face as a plane
/// (`planes` of its block `located`); none where the file does not give it.
pub(super) fn located_plane(f: &OldFeature<'_>, id: &str) -> Option<Frame> {
    f.located()?.get("planes")?.get(id).and_then(located_frame)
}

/// Whether a located face, by its point `at` and its outward normal `normal`, lies in the plane of the frame `plane`
/// and faces the way of its normal: the point within the linear resolution of the plane, the normals along each other
/// over [`PLANE_LEVER`].
fn lies_in(plane: &Frame, at: Vec3, normal: Vec3) -> bool {
    let off = plane.z().dot(at - plane.origin());
    match classify(off, LINEAR_RESOLUTION) {
        Comparison::Within => normal.is_same_direction_within(plane.z(), PLANE_LEVER, LINEAR_RESOLUTION),
        Comparison::Less | Comparison::Greater => false,
    }
}

impl Builder {
    /// The face of the kernel the old feature `f` names as a plane by the old face name `id`. The name can have pieces
    /// in several planes (a cap cut in two at different heights), of which the old kernel took one: with the plane it
    /// resolved the name to (`plane`), the faces of the name that lie in that plane and face its normal, of which the
    /// first gives the plane, as every one of them does; without it, the one face of the name.
    ///
    /// # Errors
    /// [`TranslationError::Unresolved`] if the feature does not locate the name, no face of the name lies in the
    /// plane, or, without a plane, the name has several faces; those of [`locate::faces_at`].
    pub(super) fn plane_face(
        &self,
        f: &OldFeature<'_>,
        id: &str,
        plane: Option<Frame>,
    ) -> Result<FaceId, TranslationError> {
        let Some(plane) = plane else {
            let faces = self.face_ids(f, id)?;
            return match faces.as_slice() {
                [face] => Ok(*face),
                _ => Err(TranslationError::Unresolved(format!(
                    "the face {id} is {} faces",
                    faces.len()
                ))),
            };
        };
        let in_plane: Vec<Vec3> = f
            .face_normals(id)?
            .into_iter()
            .filter(|&(at, normal)| lies_in(&plane, at, normal))
            .map(|(at, _)| at)
            .collect();
        let faces = locate::faces_at(self.state(), &in_plane, &self.makers(id))?;
        faces.first().copied().ok_or_else(|| {
            TranslationError::Unresolved(format!(
                "no face {id} in the plane the old part took it as, for {}",
                f.id()
            ))
        })
    }
}

/// The points of an old sketch as the kernel's sketch has them, with the edits that create them. An old point is one
/// point of the kernel, whatever names it; the ends of entities that lie within [`JOIN_DISTANCE`] of each other are
/// one point as well.
///
/// Invariant: every point of `by_id` and `placed` is the origin of the sketch or one an edit of `edits` creates.
/// Established by its methods.
struct Points<'a> {
    /// The edits so far.
    edits: Vec<SketchEdit>,
    /// The places that join: their position and the point there, one an edit creates or the origin of the sketch.
    placed: Vec<(Vec3, SketchRef)>,
    /// Per id of an old point the point of the kernel it is.
    by_id: BTreeMap<&'a str, SketchRef>,
}

impl<'a> Points<'a> {
    /// No points yet.
    fn new() -> Points<'a> {
        Points {
            edits: Vec::new(),
            placed: Vec::new(),
            by_id: BTreeMap::new(),
        }
    }

    /// The point of the kernel that the old point `p` is where it joins others: the one its id has already, else the
    /// one placed within [`JOIN_DISTANCE`] of it, else a new one. Its place joins from then on.
    fn at(&mut self, p: OldPoint<'a>) -> SketchRef {
        let there = self.placed.iter().find(|(q, _)| q.coincides(p.at, JOIN_DISTANCE));
        let there = there.map(|(_, point)| point.clone());
        let point = match (self.by_id.get(p.id), &there) {
            (Some(known), _) => known.clone(),
            (None, Some(there)) => there.clone(),
            (None, None) => self.own(p.at),
        };
        if there.is_none() {
            self.placed.push((p.at, point.clone()));
        }
        self.by_id.insert(p.id, point.clone());
        point
    }

    /// The point of the kernel that the old point `p` is where it joins none by its place: an inner control point,
    /// which stays a point of its own even where another point lies. The one its id has already, else a new one.
    fn inner(&mut self, p: OldPoint<'a>) -> SketchRef {
        if let Some(known) = self.by_id.get(p.id) {
            return known.clone();
        }
        let point = self.own(p.at);
        self.by_id.insert(p.id, point.clone());
        point
    }

    /// A new point at `at` that no old point is: the middle of an arc, the end of the second semi-axis of an ellipse.
    fn own(&mut self, at: Vec3) -> SketchRef {
        let edit = self.edits.len();
        self.edits.push(SketchEdit::AddPoint { position: at });
        SketchRef::Created { edit, index: 0 }
    }

    /// The name of `point` as the batch named its objects in `names`.
    fn name(point: &SketchRef, names: &[Vec<Name>]) -> Name {
        match point {
            SketchRef::Created { edit, index } => names[*edit][*index].clone(),
            SketchRef::Name(name) => name.clone(),
            SketchRef::OnTurn { .. } => panic!("a translated sketch has no points on other turns"),
        }
    }

    /// The point of the kernel the old point `p` is, as the batch named its objects in `names`: the one its id has,
    /// else the one placed within [`JOIN_DISTANCE`] of it; none for a point nothing of the sketch was built on.
    fn name_of(&self, p: OldPoint<'_>, names: &[Vec<Name>]) -> Option<Name> {
        let by_place = || self.placed.iter().find(|(q, _)| q.coincides(p.at, JOIN_DISTANCE));
        let point = self.by_id.get(p.id).or_else(|| by_place().map(|(_, point)| point))?;
        Some(Points::name(point, names))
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
    /// Per id of an open spline through points, the `tangent` that shaped each of its ends
    /// ([`constraints::shaped_ends`]).
    shaped: BTreeMap<&'a str, [Option<ShapedEnd<'a>>; 2]>,
}

impl<'a> Reading<'a> {
    /// The position of the old point `id` in the old frame.
    fn old(&self, id: Option<&str>) -> Result<Vec3, TranslationError> {
        id.and_then(|id| self.old.get(id).copied())
            .ok_or_else(|| TranslationError::Malformed(format!("a sketch point {id:?}")))
    }

    /// The old point `id` with its place in the kernel's frame.
    fn point(&self, id: Option<&str>) -> Result<OldPoint<'a>, TranslationError> {
        let found = id.and_then(|id| self.old.get_key_value(id));
        let (&id, &at) = found.ok_or_else(|| TranslationError::Malformed(format!("a sketch point {id:?}")))?;
        Ok(OldPoint { id, at: self.carry(at) })
    }

    /// The point `p` of the old frame in the kernel's, in a planar sketch on its plane.
    fn carry(&self, p: Vec3) -> Vec3 {
        let local = self.to.local(self.from.global(p));
        match self.space {
            SketchSpace::Planar => Vec3::new(local.x, local.y, 0.0),
            SketchSpace::Spatial => local,
        }
    }

    /// The old points the list `pts` of the entity `e` names, with their places in the kernel's frame.
    fn listed(&self, e: &Value) -> Result<Vec<OldPoint<'a>>, TranslationError> {
        let ids = e.get("pts").and_then(Value::as_array).into_iter().flatten();
        ids.map(|id| self.point(id.as_str())).collect()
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
                // The plane the old kernel resolved the name to, which the frame of the old sketch lies in.
                let frame = f.located().and_then(|l| l.get("frame")).and_then(located_frame);
                let face = self.plane_face(f, id, located_plane(f, id).or(frame))?;
                (PlaneChoice::On(self.face_reference(face)?), None)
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
            shaped: constraints::shaped_ends(f, SketchSpace::Planar),
        };
        self.translate_sketch(f, name, blank, reading, |name, sketch| {
            SketchFeature::new(name, placement, false, sketch)
        })
    }

    /// Translates the old 3D sketch `f` into a spatial sketch: its points where the old regeneration solved them (the
    /// block `located`, which has a point attached to the model where the model put it), else where the old sketch
    /// has them (the old world and the kernel's are one), and its entities on them (see the module).
    pub(super) fn sketch3d(&mut self, f: &OldFeature<'_>) -> Step {
        let name = self.part.new_feature_name(Token::SpatialSketch);
        let world = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("the axes of the world are a frame");
        let solved = f.located().and_then(|l| l.get("points"));
        let mut positions: BTreeMap<&str, Vec3> = BTreeMap::new();
        for p in f.get("points").and_then(Value::as_array).into_iter().flatten() {
            let Some(pid) = p.get("id").and_then(Value::as_str) else {
                return Err(TranslationError::Malformed("a sketch point without id".into()));
            };
            let coordinate = |key: &str| {
                number(p.get(key), 0.0).map_err(|()| unsupported("an expression in a point of a 3D sketch"))
            };
            let at = match solved.and_then(|s| s.get(pid)).and_then(vec3) {
                Some(at) => at,
                None => Vec3::new(coordinate("x")?, coordinate("y")?, coordinate("z")?),
            };
            positions.insert(pid, at);
        }
        let reading = Reading {
            old: positions,
            from: world,
            to: world,
            space: SketchSpace::Spatial,
            shaped: constraints::shaped_ends(f, SketchSpace::Spatial),
        };
        let blank = Sketch::new_spatial(name.clone(), world);
        self.translate_sketch(f, name, blank, reading, SketchFeature::spatial)
    }

    /// The old entity `e` of the sketch `f` that refers to an edge of the model (`ref`: an old Convert Entities,
    /// the curve of the edge kept in the sketch as the old sketch drew it), as the Convert of that edge, construction
    /// geometry where the old entity is: the edit that adds the derivation and the place of its entity among the
    /// objects of the edit. The old points of the entity (`pts`) are the points the derivation yields where they lie,
    /// and join the entities that end there.
    ///
    /// # Errors
    /// [`TranslationError::Unsupported`] for a reference to an object other than an edge, for an edge the kernel
    /// cannot take into the sketch and for an old point of the entity that is no point the derivation yields;
    /// [`TranslationError::Malformed`] for an entity without its reference; those of [`Builder::edge_id`].
    ///
    /// # Cost
    /// A resolution of the edge and its projection into the sketch; a comparison per old point and derived point.
    fn reference_entity<'a>(
        &self,
        f: &OldFeature<'a>,
        e: &'a Value,
        reading: &Reading<'a>,
        points: &mut Points<'a>,
    ) -> Result<(usize, usize), TranslationError> {
        let eid = e.get("id").and_then(Value::as_str).unwrap_or_default();
        let construction = e.get("construction").and_then(Value::as_bool) == Some(true);
        let reference = e
            .get("ref")
            .filter(|r| r.is_object())
            .ok_or_else(|| TranslationError::Malformed(format!("the reference of the entity {eid}")))?;
        match reference.get("kind").and_then(Value::as_str) {
            Some("edge") => {}
            other => return Err(unsupported(format!("a reference of a sketch to {other:?}"))),
        }
        // The old curve of the edge (`curve`) is not read: the derivation takes it anew from the edge.
        let edge = self.edge_id(f, &old_edge_in(reference)?)?;
        let derived = self
            .state()
            .derived(
                DerivationKind::Convert,
                &[Located::Edge(edge)],
                &reading.to,
                reading.space,
                None,
            )
            .map_err(|e| unsupported(format!("the edge of the entity {eid} in the sketch: {e:?}")))?;
        let [_] = derived.entities.as_slice() else {
            return Err(unsupported(format!(
                "the edge of the entity {eid} as {} entities",
                derived.entities.len()
            )));
        };
        let edit = points.edits.len();
        // The derivation itself comes first among the objects of its edit, then its entities, then its points.
        let first_point = 1 + derived.entities.len();
        let ids = e
            .get("pts")
            .and_then(Value::as_array)
            .into_iter()
            .flatten()
            .filter_map(Value::as_str);
        for (k, id) in ids.enumerate() {
            let old = reading.point(Some(id))?;
            let j = derived
                .points
                .iter()
                .position(|p| p.position.coincides(old.at, JOIN_DISTANCE))
                .ok_or_else(|| unsupported(format!("the point {k} of the entity {eid} off its edge")))?;
            let point = SketchRef::Created {
                edit,
                index: first_point + j,
            };
            points.by_id.insert(old.id, point.clone());
            points.placed.push((old.at, point));
        }
        points.edits.push(SketchEdit::AddDerivation {
            kind: DerivationKind::Convert,
            sources: vec![self.edge_reference(edge)?],
            construction,
            derived,
        });
        Ok((edit, 1))
    }

    /// Adds the sketch feature `feature` makes of `name` and the sketch `blank` with the old sketch `f` on it, read by
    /// `reading`:
    ///
    /// 1. **Points:** the points the old sketch relates as coincident take one place ([`constraints::unite`]); in a
    ///    planar sketch the gaps its old profile closed are closed ([`close_gaps`]); the old origin is the origin of
    ///    the kernel's sketch where it lies there.
    /// 2. **Geometry:** per old entity the entity of the kernel ([`entity`]), a leg of a control polygon left to the
    ///    kernel, which makes the polygon with its spline; then the points only constraints name.
    /// 3. **Constraints:** what the old solver held ([`Translated::held`]), added to the content of the sketch, which
    ///    the kernel reads as a stored sketch, without a solve.
    ///
    /// Records the old sketch with its entities and points.
    ///
    /// # Errors
    /// [`TranslationError::Malformed`] for an entity without id or the fields of its kind, and those of the
    /// constraints; [`TranslationError::Unsupported`] for an entity the kernel lacks and for a condition of the old
    /// solver without a counterpart. A sketch the kernel refuses is the failure of the feature.
    fn translate_sketch<'a>(
        &mut self,
        f: &OldFeature<'a>,
        name: Name,
        blank: Sketch,
        mut reading: Reading<'a>,
        feature: impl FnOnce(Name, Sketch) -> SketchFeature,
    ) -> Step {
        let listed = |key: &str| f.get(key).and_then(Value::as_array).into_iter().flatten();
        let text = |e: &'a Value, key: &str| e.get(key).and_then(Value::as_str);
        // The point a constraint means by an entity: the centre of a circle, an arc or an ellipse, the point of a
        // point entity.
        let centers: BTreeMap<&str, &str> = listed("entities")
            .filter_map(|e| Some((text(e, "id")?, text(e, "c").or_else(|| text(e, "p"))?)))
            .collect();
        constraints::unite(f, reading.space, &mut reading.old, &|id| centers.get(id).copied())?;
        if reading.space == SketchSpace::Planar {
            close_gaps(f, &mut reading.old);
        }
        let origin = Sketch::origin_name(&name);
        let mut points = Points::new();
        if let Ok(old_origin) = reading.point(Some(ORIGIN))
            && old_origin.at.coincides(Vec3::ZERO, JOIN_DISTANCE)
        {
            points.placed.push((Vec3::ZERO, SketchRef::Name(origin.clone())));
            points.by_id.insert(old_origin.id, SketchRef::Name(origin.clone()));
        }
        // Per old entity the edit that makes it and its place among the objects of that edit.
        let mut entities: Vec<(String, usize, usize)> = Vec::new();
        let mut legs: Vec<(&str, OldPoint<'a>, OldPoint<'a>)> = Vec::new();
        for e in listed("entities") {
            let eid = text(e, "id").ok_or_else(|| TranslationError::Malformed("a sketch entity without id".into()))?;
            if e.get("leg").is_some() {
                legs.push((eid, reading.point(text(e, "p1"))?, reading.point(text(e, "p2"))?));
                continue;
            }
            let construction = e.get("construction").and_then(Value::as_bool) == Some(true);
            if text(e, "type") == Some("ref") {
                let (edit, index) = self.reference_entity(f, e, &reading, &mut points)?;
                entities.push((eid.to_string(), edit, index));
                continue;
            }
            let Some(geometry) = entity(e, &reading, &mut points)? else {
                continue;
            };
            entities.push((eid.to_string(), points.edits.len(), 0));
            points.edits.push(SketchEdit::AddEntity { geometry, construction });
        }
        for id in constraints::named_points(f, &reading.old) {
            points.at(reading.point(Some(id))?);
        }
        let refused = |part: &Part, name: Name, error| {
            Ok(Err(FeatureFailure {
                feature: part.features().len(),
                feature_name: name,
                error: pm_features::FeatureError::Sketch(error),
            }))
        };
        let (sketch, names) = match blank.edit(&points.edits) {
            Ok(solved) => solved,
            Err(error) => return refused(&self.part, name, error),
        };
        let mut entities: BTreeMap<String, Name> = entities
            .into_iter()
            .map(|(id, edit, index)| (id, names[edit][index].clone()))
            .collect();
        let mut named_points = BTreeMap::new();
        let mut size = Vec::with_capacity(reading.old.len());
        for (&id, &p) in &reading.old {
            let at = reading.carry(p);
            size.push(at.length());
            if let Some(point) = points.name_of(OldPoint { id, at }, &names) {
                named_points.insert(id.to_string(), point);
            }
        }
        let content = sketch.content();
        // The legs the kernel made, by the two control points each joins.
        let mut taken: Vec<&Name> = entities.values().collect();
        let mut made = Vec::new();
        for (id, a, b) in legs {
            let ends = (points.name_of(a, &names), points.name_of(b, &names));
            if let (Some(a), Some(b)) = ends
                && let Some(leg) = constraints::leg(&content, &a, &b, &taken)
            {
                taken.push(leg);
                made.push((id.to_string(), leg.clone()));
            }
        }
        entities.extend(made);
        let size = largest_exact(
            size,
            0.0,
            "the distances of the points of a sketch from its origin: at a tie either",
        );
        let held = Translated {
            points: &named_points,
            entities: &entities,
            content: &content,
            origin,
            space: reading.space,
            axes: Axes::of(&reading.from, &reading.to, size),
            values: self.part.variable_values(),
            shaped: &reading.shaped,
        }
        .held(f)?;
        let sketch = if held.is_empty() {
            sketch
        } else {
            let frame = *sketch.frame();
            let content = constraints::with_constraints(content, &name, held);
            match Sketch::from_content(name.clone(), frame, content) {
                Ok(read) => read,
                Err(error) => return refused(&self.part, name, error),
            }
        };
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
fn entity<'a>(
    e: &Value,
    r: &Reading<'a>,
    points: &mut Points<'a>,
) -> Result<Option<EntityGeometry<SketchRef>>, TranslationError> {
    let key = |k: &str| e.get(k).and_then(Value::as_str);
    let closed = e.get("closed").and_then(Value::as_bool) == Some(true);
    let geometry = match (e.get("type").and_then(Value::as_str), r.space) {
        (Some("line"), _) => {
            let (start, end) = (points.at(r.point(key("p1"))?), points.at(r.point(key("p2"))?));
            if start == end {
                return Ok(None);
            }
            EntityGeometry::Line(LineEntity { start, end })
        }
        (Some("circle"), SketchSpace::Planar) => {
            let center = points.at(r.point(key("c"))?);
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
                center: points.at(r.point(key("c"))?),
                start: points.at(r.point(key("p1"))?),
                mid: points.own(r.carry(mid)),
                end: points.at(r.point(key("p2"))?),
            })
        }
        (Some("arc"), SketchSpace::Spatial) => {
            minor_arc(r.point(key("c"))?, r.point(key("p1"))?, r.point(key("p2"))?, points)?
        }
        (Some("ellipse"), SketchSpace::Planar) => {
            let (c, p) = (r.old(key("c"))?, r.old(key("p"))?);
            let minor = number(e.get("r"), 0.0)
                .map_err(|()| unsupported("an expression in an ellipse"))?
                .abs();
            let along = (p - c) * (1.0 / (p - c).length());
            let q = c + Vec3::new(-along.y, along.x, 0.0) * minor;
            EntityGeometry::Ellipse(EllipseEntity {
                center: points.at(r.point(key("c"))?),
                major: points.at(r.point(key("p"))?),
                minor: points.own(r.carry(q)),
            })
        }
        (Some("spline"), _) => {
            // The way the line of a shaping tangent runs on beyond the end it shares with the spline.
            let beyond = |end: Option<ShapedEnd<'a>>| -> Result<Option<Vec3>, TranslationError> {
                end.map(|end| Ok(r.point(Some(end.shared))?.at - r.point(Some(end.far))?.at))
                    .transpose()
            };
            let shaped = key("id").and_then(|id| r.shaped.get(id)).copied().unwrap_or_default();
            spline(&r.listed(e)?, closed, [beyond(shaped[0])?, beyond(shaped[1])?], points)?
        }
        (Some("cvspline"), _) => control_point_spline(e, &r.listed(e)?, points)?,
        (Some("point"), _) => EntityGeometry::Point(PointEntity {
            point: points.at(r.point(key("p"))?),
        }),
        (other, space) => return Err(unsupported(format!("the entity {other:?} of a {space:?} sketch"))),
    };
    Ok(Some(geometry))
}

/// Closes in `positions` (the places of the points of the old sketch `f` by id) the gaps its old profile closed: an end
/// of a curve that no other end shares (a free end) and that lies within [`PROFILE_GAP`] of the end of another curve
/// takes the place of the nearest such end, and so does every point at its place. As in the old profile, the free ends
/// of lines go first and those of other curves after them, each in the order of the file, and an end that is joined is
/// no longer free. A curve whose free end lies within the gap of its own other end hangs off by less than it: it stays
/// as it is, and both its ends count as gone, as the old profile dropped it.
///
/// The ends are those of lines, arcs and open splines of both kinds that are not construction geometry; ends within
/// [`JOIN_DISTANCE`] of each other are one, as [`Points`] joins them. **Limit:** an end that lies on the inside of
/// another curve counts as free here, where the old profile split that curve at it.
///
/// # Cost
/// O(ends²) per gap closed, over the few ends of a sketch.
fn close_gaps<'a>(f: &OldFeature<'a>, positions: &mut BTreeMap<&'a str, Vec3>) {
    // Per end of a curve: its point, the index of its curve and whether that is a line.
    let mut ends: Vec<(&'a str, usize, bool)> = Vec::new();
    for (k, e) in f
        .get("entities")
        .and_then(Value::as_array)
        .into_iter()
        .flatten()
        .enumerate()
    {
        let text = |key: &str| e.get(key).and_then(Value::as_str);
        let flag = |key: &str| e.get(key).and_then(Value::as_bool) == Some(true);
        if e.get("leg").is_some() || flag("construction") {
            continue;
        }
        let listed = || e.get("pts").and_then(Value::as_array).into_iter().flatten();
        let (first, last, line) = match text("type") {
            Some("line") => (text("p1"), text("p2"), true),
            Some("arc") => (text("p1"), text("p2"), false),
            Some("spline" | "cvspline") if !flag("closed") => (
                listed().next().and_then(Value::as_str),
                listed().last().and_then(Value::as_str),
                false,
            ),
            _ => continue,
        };
        for id in [first, last].into_iter().flatten() {
            if let Some((&id, _)) = positions.get_key_value(id) {
                ends.push((id, k, line));
            }
        }
    }
    // Per end the first end at its place, which stands for the place, and per such end the number of ends there.
    let mut node: Vec<usize> = (0..ends.len()).collect();
    for i in 0..ends.len() {
        let at = positions[ends[i].0];
        if let Some(j) = (0..i).find(|&j| node[j] == j && positions[ends[j].0].coincides(at, JOIN_DISTANCE)) {
            node[i] = j;
        }
    }
    // Per place the number of ends there, and per end whether its curve is left (not dropped as hanging off).
    let mut degree = vec![0usize; ends.len()];
    for &n in &node {
        degree[n] += 1;
    }
    let mut left = vec![true; ends.len()];
    loop {
        // The place nearest to the free end `i` within the gap, of the ends still there; of two at one distance the
        // first, as either closes the gap.
        let nearest = |i: usize| {
            let at = positions[ends[i].0];
            let mut best: Option<(usize, f64)> = None;
            for n in (0..ends.len()).filter(|&n| node[n] == n && n != node[i] && degree[n] > 0) {
                let distance = positions[ends[n].0].dist(at);
                // A gap as wide as the old bound to the resolution is closed: a region that closes is what the old
                // profile made of such a sketch.
                let within = match compare_with_tolerance(distance, PROFILE_GAP, LINEAR_RESOLUTION) {
                    Comparison::Less | Comparison::Within => true,
                    Comparison::Greater => false,
                };
                let nearer = best.is_none_or(|(_, d)| match compare_with_tolerance(distance, d, LINEAR_RESOLUTION) {
                    Comparison::Less => true,
                    Comparison::Within | Comparison::Greater => false,
                });
                if within && nearer {
                    best = Some((n, distance));
                }
            }
            best.map(|(n, _)| n)
        };
        let free = |line: bool| {
            (0..ends.len())
                .filter(|&i| left[i] && ends[i].2 == line && degree[node[i]] == 1)
                .find_map(|i| nearest(i).map(|n| (i, n)))
        };
        let Some((i, n)) = free(true).or_else(|| free(false)) else {
            break;
        };
        let other = (0..ends.len()).find(|&j| j != i && ends[j].1 == ends[i].1);
        if let Some(j) = other.filter(|&j| node[j] == n) {
            degree[node[i]] -= 1;
            degree[n] -= 1;
            (left[i], left[j]) = (false, false);
            continue;
        }
        let (from, to) = (positions[ends[i].0], positions[ends[n].0]);
        for place in positions.values_mut() {
            if place.coincides(from, JOIN_DISTANCE) {
                *place = to;
            }
        }
        let gone = node[i];
        degree[n] += degree[gone];
        degree[gone] = 0;
        for at in &mut node {
            if *at == gone {
                *at = n;
            }
        }
    }
}

/// The arc of an old 3D sketch about `c` from `a` to `b` (in the kernel's frame): the minor arc, its middle where the
/// sum of the radii to its ends points.
///
/// # Errors
/// [`TranslationError::Unsupported`] where the centre and the ends lie on one line within the linear resolution over
/// the radius (a half circle, an arc back to its start, one without radius): they span no plane for the arc.
fn minor_arc<'a>(
    c: OldPoint<'a>,
    a: OldPoint<'a>,
    b: OldPoint<'a>,
    points: &mut Points<'a>,
) -> Result<EntityGeometry<SketchRef>, TranslationError> {
    let (ra, rb) = (a.at - c.at, b.at - c.at);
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
        mid: points.own(c.at + towards * radius),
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
fn control_point_spline<'a>(
    e: &Value,
    carried: &[OldPoint<'a>],
    points: &mut Points<'a>,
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
                points.inner(p)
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

/// The spline through `carried` (the fit points in the kernel's frame) as the old sketch draws it: open at the
/// chord-length nodes, or closed at the kernel's centripetal nodes, which the kernel takes for a closed spline; a point
/// repeated in a row is dropped. An end of an open spline is natural, but where `beyond` gives the way a line runs on
/// beyond it (start, end), along which the old curve left that end at the speed 1 by the chord length: there it gets a
/// handle that gives it that derivative by the parameter of the kernel, the chord length over the whole, L times the
/// unit vector, L the sum of the chords ([`InterpolatingSplineEntity::handle_place`]).
///
/// # Errors
/// [`TranslationError::Unsupported`] for fewer than two distinct points, three for a closed spline.
fn spline<'a>(
    carried: &[OldPoint<'a>],
    closed: bool,
    beyond: [Option<Vec3>; 2],
    points: &mut Points<'a>,
) -> Result<EntityGeometry<SketchRef>, TranslationError> {
    let mut fit: Vec<OldPoint<'a>> = Vec::with_capacity(carried.len());
    for &p in carried {
        let repeated = fit.last().is_some_and(|q| q.at.coincides(p.at, JOIN_DISTANCE));
        if !repeated {
            fit.push(p);
        }
    }
    if closed && fit.len() > 2 {
        let (first, last) = (fit[0], fit[fit.len() - 1]);
        if first.at.coincides(last.at, JOIN_DISTANCE) {
            fit.pop();
        }
    }
    if fit.len() < 2 || closed && fit.len() < 3 {
        return Err(unsupported("a spline through too few points"));
    }
    let refs: Vec<SketchRef> = fit.iter().map(|&p| points.at(p)).collect();
    let (ends, nodes) = if closed {
        (CubicEnds::Closed, None)
    } else {
        let mut lengths = vec![0.0];
        for pair in fit.windows(2) {
            let last = lengths[lengths.len() - 1];
            lengths.push(last + (pair[1].at - pair[0].at).length());
        }
        let total = lengths[lengths.len() - 1];
        let at = [fit[0].at, fit[fit.len() - 1].at];
        let handle = |k: usize, points: &mut Points<'a>| {
            // Leaving the start along the line, arriving at the end against it.
            let along = beyond[k]?.normalized()? * if k == 0 { total } else { -total };
            Some(points.own(InterpolatingSplineEntity::handle_place(k, at[k], along)))
        };
        let handles = [handle(0, points), handle(1, points)];
        (
            CubicEnds::Open(handles),
            Some(lengths.iter().map(|l| l / total).collect()),
        )
    };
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

    /// Old points at `places`, named `p0`, `p1` and so on.
    fn old_points(places: &[Vec3]) -> Vec<OldPoint<'static>> {
        const IDS: [&str; 6] = ["p0", "p1", "p2", "p3", "p4", "p5"];
        places.iter().zip(IDS).map(|(&at, id)| OldPoint { id, at }).collect()
    }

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
            shaped: BTreeMap::new(),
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
            shaped: BTreeMap::new(),
        };
        let q = Vec3::new(3.0, 4.0, 5.0);
        assert_eq!(spatial.carry(q), q);
    }

    #[test]
    fn the_arc_of_a_3d_sketch_is_the_minor_arc_and_needs_a_plane() {
        let mut points = Points::new();
        let c = Vec3::new(1.0, 1.0, 1.0);
        let (a, b) = (c + Vec3::new(0.0, 2.0, 0.0), c + Vec3::new(0.0, 0.0, 2.0));
        let old = |id, at| OldPoint { id, at };
        let arc = minor_arc(old("c", c), old("a", a), old("b", b), &mut points).expect("an arc");
        let EntityGeometry::Arc(arc) = arc else {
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
        let opposite = old("d", c - Vec3::new(0.0, 2.0, 0.0));
        assert!(minor_arc(old("c", c), old("a", a), opposite, &mut points).is_err());
        assert!(minor_arc(old("c", c), old("a", a), old("a", a), &mut points).is_err());
        assert!(minor_arc(old("c", c), old("c", c), old("b", b), &mut points).is_err());
    }

    #[test]
    fn ends_within_the_join_distance_are_one_point_and_a_middle_is_a_point_of_its_own() {
        let mut points = Points::new();
        let old = |id, at| OldPoint { id, at };
        let a = points.at(old("a", Vec3::new(1.0, 1.0, 0.0)));
        let b = points.at(old("b", Vec3::new(1.0, 1.0, JOIN_DISTANCE / 2.0)));
        assert_eq!(a, b);
        let c = points.at(old("c", Vec3::new(1.0, 1.0 + 2.0 * JOIN_DISTANCE, 0.0)));
        assert_ne!(a, c);
        let mid = points.own(Vec3::new(1.0, 1.0, 0.0));
        assert_ne!(a, mid);
        assert_eq!(points.edits.len(), 3);
    }

    #[test]
    fn an_old_point_is_one_point_whatever_names_it_and_an_inner_control_point_joins_none_by_its_place() {
        let mut points = Points::new();
        let old = |id, at| OldPoint { id, at };
        let place = Vec3::new(2.0, 3.0, 0.0);
        // An inner control point at the place of an end stays a point of its own.
        let end = points.at(old("end", place));
        let inner = points.inner(old("cv", place));
        assert_ne!(end, inner);
        // Named again, as an inner point or as an end, each old point is the point it was.
        assert_eq!(points.inner(old("cv", place)), inner);
        assert_eq!(points.at(old("cv", place)), inner);
        assert_eq!(points.inner(old("end", place)), end);
        assert_eq!(points.edits.len(), 2);
        // After the batch every old point has the name of its point, and one nothing was built on has none.
        let named = |number| vec![Name::numbered(None, Token::SketchPoint, number)];
        let names = vec![named(1), named(2)];
        assert_eq!(points.name_of(old("end", place), &names), Some(names[0][0].clone()));
        assert_eq!(points.name_of(old("cv", place), &names), Some(names[1][0].clone()));
        assert_eq!(points.name_of(old("elsewhere", Vec3::ZERO), &names), None);
    }

    #[test]
    fn an_open_spline_takes_the_chord_length_nodes_and_drops_a_repeated_point() {
        let mut points = Points::new();
        let fit = old_points(&[
            Vec3::new(0.0, 0.0, 0.0),
            Vec3::new(1.0, 0.0, 0.0),
            Vec3::new(1.0, 0.0, 0.0),
            Vec3::new(4.0, 0.0, 0.0),
        ]);
        let EntityGeometry::InterpolatingSpline(s) = spline(&fit, false, [None, None], &mut points).expect("a spline")
        else {
            panic!("a spline");
        };
        assert_eq!(s.points.len(), 3);
        assert_eq!(s.nodes, Some(vec![0.0, 0.25, 1.0]));
        assert_eq!(s.ends, CubicEnds::Open([None, None]));
        assert!(spline(&fit[..1], false, [None, None], &mut points).is_err());
    }

    #[test]
    fn an_end_a_line_runs_on_beyond_gets_the_handle_of_the_old_speed_along_the_line() {
        // Chords of 1 and 3: the derivative by the kernel's parameter is 4 times the unit vector, a third of it the leg.
        let mut points = Points::new();
        let fit = old_points(&[
            Vec3::new(0.0, 0.0, 0.0),
            Vec3::new(1.0, 0.0, 0.0),
            Vec3::new(4.0, 0.0, 0.0),
        ]);
        let beyond = [Some(Vec3::new(0.0, -2.0, 0.0)), Some(Vec3::new(0.0, 0.0, 5.0))];
        let EntityGeometry::InterpolatingSpline(s) = spline(&fit, false, beyond, &mut points).expect("a spline") else {
            panic!("a spline");
        };
        let place = |point: &SketchRef| match point {
            SketchRef::Created { edit, .. } => match &points.edits[*edit] {
                SketchEdit::AddPoint { position } => *position,
                other => panic!("a point, not {other:?}"),
            },
            other => panic!("a created point, not {other:?}"),
        };
        let CubicEnds::Open([Some(start), Some(end)]) = &s.ends else {
            panic!("two handles");
        };
        // The start leaves along −y, as the line it continues; the end arrives along −z into the line, which runs on
        // from it down, so its handle lies above it.
        assert!(place(start).dist(Vec3::new(0.0, -4.0 / 3.0, 0.0)) < 1e-15);
        assert!(place(end).dist(Vec3::new(4.0, 0.0, 4.0 / 3.0)) < 1e-15);
        // A closed spline has no ends to shape.
        let ring = old_points(&[Vec3::ZERO, Vec3::X, Vec3::Y]);
        let EntityGeometry::InterpolatingSpline(closed) = spline(&ring, true, beyond, &mut points).expect("a spline")
        else {
            panic!("a spline");
        };
        assert_eq!(closed.ends, CubicEnds::Closed);
    }

    #[test]
    fn a_spline_by_control_points_keeps_its_degree_and_its_knots_scaled_or_takes_the_old_defaults() {
        let mut points = Points::new();
        let polygon: Vec<Vec3> = (0..6).map(|i| Vec3::new(i as f64, (i % 2) as f64, 0.0)).collect();
        let polygon = old_points(&polygon);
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
