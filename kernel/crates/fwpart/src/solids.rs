//! The translation of the old features of the solid and of construction: extrudes and revolves (solid and surface),
//! sweeps, lofts, fillets, chamfers, planes, shells, moved and drafted faces, ribs, and the features that move,
//! mirror, pattern and delete bodies.
//!
//! Directions are carried through space: an old extrude goes along the normal of its old sketch frame (a cut against
//! it, both reversed with `flip`), the kernel's along the normal of its frame, reversed with `flip` where the two
//! differ; an offset of the start follows the old normal in the same way.

use pm_face_algorithms::FaceAlgorithmsFaceRef;
use pm_features::Located;
use pm_oriented_geometry::prelude::*;
use std::cmp::Ordering;
use std::f64::consts::{FRAC_PI_2, PI};

use pm_expression::{Expression, NumberKind};
use pm_features::{
    AngularSpacing, AxisChoice, BaseAxis, BasePlane, ChamferFeature, ChamferMeasure, ChamferSet, CircularDirection,
    ControlPlace, DEFAULT_CURVATURE_SHAPE, DeleteBodyFeature, Draft, DraftFeature, EndCondition, EndObject,
    ExtrudeExtent, ExtrudeFeature, ExtrudeStart, Feature, FilletControl, FilletCrossSection, FilletFeature, FilletSet,
    HollowFeature, HollowSide, LinearDirection, LipFeature, LipKind, LoftFeature, LoftPoints, MirrorFeature, Motion,
    MoveFaceFeature, ParameterError, PatternFeature, PatternLayout, PlaneChoice, PlaneDefinition, PlaneFeature,
    PointChoice, ProfileResult, RevolveExtent, RevolveFeature, RibFeature, Seed, SizeKind, SweepFeature, ThinWall,
    ToolOperation, TransformFeature,
};
use pm_features::{FeatureParameter, OfTwo};
use pm_geometry::Surface;
use pm_naming::{Name, Reference, Token};
use pm_numerics::{
    Comparison, LINEAR_RESOLUTION, Vec2, Vec3, classify, compare_exact, compare_with_tolerance, larger_exact,
};
use pm_sketch::{ContourFoot, ContourSide, EntityGeometry, SketchContour, SketchSpace};
use pm_topology::{BodyKind, EdgeId, FaceId};
use serde_json::Value;

use super::document::{Fields, OldFeature, old_edge, vec3};
use super::sketch::{OldSketch, located_plane};
use super::{Builder, Step, locate, reference, unsupported};
use crate::TranslationError;

/// A wall of an old thin feature and the curves it thickens ([`Builder::walls`]).
type OldWall = (ThinWall, Vec<Reference>);

/// The blind length of the trial extrusion whose first length tells the kernel's direction of an extrude of curves
/// ([`Builder::extrude_curves`]): any positive length gives the same line.
const TRIAL_LENGTH: f64 = 1.0;

/// The chain of `contours` that the block `located` names by the point `at` of it, in the coordinates of the sketch:
/// the chain nearest to `at`, with the foot of `at` on its nearest segment ([`SketchContour::normals_towards`],
/// towards its front).
///
/// # Errors
/// [`TranslationError::Unresolved`] for no chain, a point that no chain comes within `reach` of, and one that two
/// chains come equally near.
fn located_chain(contours: &[SketchContour], at: Vec3, reach: f64) -> Result<(usize, ContourFoot), TranslationError> {
    let mut feet: Vec<(usize, ContourFoot)> = contours
        .iter()
        .enumerate()
        .flat_map(|(c, contour)| {
            contour
                .normals_towards(ContourSide::Front, at)
                .into_iter()
                .map(move |f| (c, f))
        })
        .collect();
    feet.sort_by(|a, b| {
        compare_exact(
            a.1.distance,
            b.1.distance,
            "distances sorted for the nearest; ties are checked below",
        )
    });
    let Some(&(c, foot)) = feet.first() else {
        return Err(TranslationError::Unresolved("no chains".into()));
    };
    let tied = feet[1..].iter().any(|&(other, f)| {
        other != c && compare_with_tolerance(f.distance, foot.distance, LINEAR_RESOLUTION) == Comparison::Within
    });
    if tied || compare_with_tolerance(foot.distance, reach, LINEAR_RESOLUTION) == Comparison::Greater {
        return Err(TranslationError::Unresolved(format!("no one chain at {at:?}")));
    }
    Ok((c, foot))
}

/// An old end of one direction of an extrude, as the kernel ends it, and the driver of its depth, the number `depth`
/// of the feature, where the end is blind and its depth follows variables. Of the depth, the point, the face and the
/// offset of the end the old regeneration read the ones its kind takes (the depth of a blind end, the point of an end
/// up to a point, the face and the offset of an end at a face, which the kernel does not map); the others hold what
/// the user set before choosing another end.
fn end_condition(
    builder: &Builder,
    spec: &Fields<'_>,
    depth: FeatureParameter,
) -> Result<(EndCondition, Driver), TranslationError> {
    let end = spec.text("end").unwrap_or("blind");
    match end {
        "blind" => {
            spec.unused(&["point", "face", "offset"]);
            let length = spec.driven_number("depth", 0.0, NumberKind::Length, builder.part.variable_values())?;
            Ok((EndCondition::Blind(length.real()), length.driver(depth)))
        }
        "through" | "throughBoth" => {
            spec.unused(&["depth", "point", "face", "offset"]);
            Ok((EndCondition::ThroughAll, None))
        }
        "upToPoint" => {
            spec.unused(&["depth", "face", "offset"]);
            let point = spec
                .get("point")
                .ok_or_else(|| TranslationError::Malformed("the point of an end".into()))?;
            Ok((EndCondition::up_to(EndObject::Vertex(builder.point(point)?)), None))
        }
        "upToNext" => {
            spec.unused(&["depth", "point", "face", "offset"]);
            Ok((EndCondition::up_to(EndObject::Next), None))
        }
        other => Err(unsupported(format!("the extrude end {other}"))),
    }
}

/// The driver of a number of a feature: the number and the expression of variables it follows, none for a number
/// that follows none.
type Driver = Option<(FeatureParameter, Expression)>;

/// The draft of an old end, `None` where it has none: the angle in degrees, positive inward, `draftOut` outward.
fn draft(spec: &Fields<'_>) -> Result<Option<Draft>, TranslationError> {
    let degrees = spec.number("draft", 0.0)?;
    let out = spec.flag("draftOut");
    Ok(
        match compare_exact(
            degrees,
            0.0,
            "an angle as the old file gives it: 0 is no draft, its sign the side",
        ) {
            Ordering::Equal => None,
            Ordering::Greater => Some(Draft {
                angle: degrees.to_radians(),
                outward: out,
            }),
            Ordering::Less => Some(Draft {
                angle: (-degrees).to_radians(),
                outward: !out,
            }),
        },
    )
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

/// Whether the kernel's direction `kernel` runs against the old `old`; both are unit vectors along one line, e.g. two
/// normals of one plane or the kernel's direction along an old picked one.
pub(super) fn against(kernel: Vec3, old: Vec3) -> bool {
    compare_exact(
        kernel.dot(old),
        0.0,
        "two unit vectors along one line, e.g. normals of one plane: their product is near 1 or -1",
    ) == Ordering::Less
}

/// The start of an old extrude: its `from` an offset along `axis`, the old direction of the profile without the old
/// `flip` (reversed with the offset's own `flip`), measured along the kernel's `direction`; otherwise the profile,
/// which the old regeneration took without the offset and the face that `from` may still hold.
///
/// # Errors
/// [`TranslationError::Unsupported`] for an offset by an expression and a start at anything but an offset or the
/// plane of the sketch.
fn extrude_start(f: &OldFeature<'_>, axis: Vec3, direction: Vec3) -> Result<ExtrudeStart, TranslationError> {
    let Some(from) = f.object("from") else {
        return Ok(ExtrudeStart::Sketch);
    };
    match from.text("kind") {
        Some("offset") => {
            from.unused(&["face"]);
            let offset = from.number("offset", 0.0)?;
            let reversed = from.flag("flip");
            let along = axis * if reversed { -offset } else { offset };
            Ok(ExtrudeStart::Offset(along.dot(direction)))
        }
        Some("sketchPlane") | None => {
            from.unused(&["offset", "flip", "face"]);
            Ok(ExtrudeStart::Sketch)
        }
        other => Err(unsupported(format!("an extrude from {other:?}"))),
    }
}

/// The distance and the side (true: against the normal) of the offset `along` as the old file gives it, along the
/// normal where it is positive.
fn side(along: f64) -> (f64, bool) {
    match compare_exact(
        along,
        0.0,
        "a distance or an angle as the old file gives it: its sign the side",
    ) {
        Ordering::Less => (-along, true),
        Ordering::Equal | Ordering::Greater => (along, false),
    }
}

/// The faces of an old draft that one Draft of the kernel takes: those drafted to the same angle against the pull.
struct DraftGroup {
    /// The angle of the Draft, in (0, π/2) ([`drafted_angle`]).
    angle: f64,
    /// Whether the Draft reverses the pull.
    reversed: bool,
    /// The longest diagonal of the boxes of its faces: the lever its angle is compared over.
    lever: f64,
    /// The names of its faces, in the order they came.
    faces: Vec<Name>,
}

impl DraftGroup {
    /// Whether a face whose diagonal is `lever` drafted to `angle` with `reversed` belongs to the group: the same side
    /// of the pull and the two angles the same within the linear resolution over the larger diagonal.
    fn takes(&self, angle: f64, reversed: bool, lever: f64) -> bool {
        let lever = larger_exact(
            self.lever,
            lever,
            "two diagonals, the larger the lever; a tie takes either",
        );
        reversed == self.reversed && classify((angle - self.angle) * lever, LINEAR_RESOLUTION) == Comparison::Within
    }
}

/// The angle `gamma` against the pull d at which an old draft left a face, as a Draft of the kernel writes it: its
/// angle and whether it reverses the pull; none where no Draft gives it.
///
/// The drafted face runs from its neutral curve along cos γ · d − sin γ · m (m the outward normal of the curve in the
/// neutral plane), a line that γ ± π gives as well, and the reversed pull with −γ. So γ is reduced into (−π/2, π/2),
/// and a negative angle is the reversed pull with its magnitude. At 0 the face runs along the pull and at a right
/// angle across it, which no angle of a Draft gives: both within the linear resolution over `lever`, the diagonal of
/// the face.
///
/// # Preconditions
/// `gamma` lies in (−π, π).
pub(super) fn drafted_angle(gamma: f64, lever: f64) -> Option<(f64, bool)> {
    let off = |target: f64| classify((gamma - target) * lever, LINEAR_RESOLUTION);
    let reduced = match (off(-FRAC_PI_2), off(FRAC_PI_2)) {
        (Comparison::Within, _) | (_, Comparison::Within) => return None,
        (Comparison::Less, _) => gamma + PI,
        (_, Comparison::Greater) => gamma - PI,
        (Comparison::Greater, Comparison::Less) => gamma,
    };
    match classify(reduced * lever, LINEAR_RESOLUTION) {
        Comparison::Within => None,
        Comparison::Greater => Some((reduced, false)),
        Comparison::Less => Some((-reduced, true)),
    }
}

/// A full turn in degrees, the angle of an old revolve or circular pattern that gives none.
const FULL_TURN_DEGREES: f64 = 360.0;

/// The angle of an old chamfer by a distance and an angle that gives none, in degrees: the old default, a symmetric
/// chamfer.
const DEFAULT_CHAMFER_DEGREES: f64 = 45.0;

/// The place of the shoulder of an old conic fillet that gives no `rho`: the old default, the parabola.
const DEFAULT_RHO: f64 = 0.5;

/// The fields of an old plane that its mode `mode` did not read, of those the modes the translation maps take: the
/// old plane offset from a plane (`offset`, the default) read `base`, `offset` and `flip`; through planar curves
/// (`curve`) `curves`, `offset` and `flip`; through a line and a point (`linePoint`) `axis`, `points` and `flip`;
/// normal to a path (`normal`) `path`, `atEnd` and `flip`. What a field of another mode holds the user set before
/// choosing this one, and it changes nothing the plane is. Another mode: none, its translation judges its fields.
fn unread_by_plane_mode(mode: &str) -> &'static [&'static str] {
    match mode {
        "offset" => &[
            "base2", "axis", "angle", "path", "atEnd", "curves", "points", "face", "at", "second",
        ],
        "curve" => &["base", "base2", "angle", "path", "atEnd", "face", "at", "second"],
        "linePoint" => &[
            "base", "base2", "offset", "angle", "path", "atEnd", "face", "at", "second",
        ],
        "normal" => &[
            "base", "base2", "axis", "offset", "angle", "curves", "points", "face", "at", "second",
        ],
        _ => &[],
    }
}

impl Builder {
    /// The kernel's sketch of the old sketch `id`.
    ///
    /// # Errors
    /// [`TranslationError::Unresolved`] if the old part has no such sketch.
    pub(super) fn old_sketch(&self, id: Option<&str>) -> Result<&OldSketch, TranslationError> {
        id.and_then(|id| self.sketches.get(id))
            .ok_or_else(|| TranslationError::Unresolved(format!("no sketch {id:?}")))
    }

    /// The kernel's sketch of the old sketch `id` as the profile of a feature that sweeps it.
    ///
    /// # Errors
    /// [`TranslationError::Unresolved`] if the old part has no such sketch; [`TranslationError::Unsupported`] for an
    /// old 3D sketch, whose curves the old part extruded along the plane they happen to lie in or along a direction,
    /// which the kernel does not: its profiles lie in the plane of a sketch.
    fn profile_sketch(&self, id: Option<&str>) -> Result<OldSketch, TranslationError> {
        let sketch = self.old_sketch(id)?;
        match sketch.space {
            SketchSpace::Planar => Ok(sketch.clone()),
            SketchSpace::Spatial => Err(unsupported("a profile of a 3D sketch")),
        }
    }

    /// The references to the regions of the profile of the old sketch: those the even-odd rule takes.
    ///
    /// # Errors
    /// [`TranslationError::Unresolved`] if the sketch has no region or one does not resolve.
    fn regions(&self, sketch: &OldSketch) -> Result<Vec<Reference>, TranslationError> {
        let entry = self
            .state()
            .sketch(&sketch.feature)
            .ok_or_else(|| TranslationError::Unresolved("a sketch that did not regenerate".into()))?;
        let names: Vec<Name> = entry
            .regions
            .iter()
            .filter(|r| r.in_sketch_profile())
            .map(|r| r.name.clone())
            .collect();
        if names.is_empty() {
            return Err(TranslationError::Unresolved("a sketch without a closed profile".into()));
        }
        names.into_iter().map(|n| reference(self.state(), n)).collect()
    }

    /// The references to the curves of the old sketch, its entities but construction geometry and points, as an old
    /// surface sweeps them; without `skip`.
    pub(super) fn curves(&self, sketch: &OldSketch, skip: Option<&str>) -> Result<Vec<Reference>, TranslationError> {
        let entry = self
            .state()
            .sketch(&sketch.feature)
            .ok_or_else(|| TranslationError::Unresolved("a sketch that did not regenerate".into()))?;
        let mut out = Vec::new();
        for (id, name) in &sketch.entities {
            if Some(id.as_str()) == skip {
                continue;
            }
            let Ok(pm_sketch::SketchObject::Entity(e)) = entry.sketch.object(name) else {
                continue;
            };
            let entity = entry.sketch.entity(e);
            if entity.construction || matches!(entity.geometry, EntityGeometry::Point(_)) {
                continue;
            }
            out.push(reference(self.state(), name.clone())?);
        }
        if out.is_empty() {
            return Err(TranslationError::Unresolved("a sketch without curves".into()));
        }
        Ok(out)
    }

    /// The reference to an old point `{"kind": "sketchPoint", "sketch", "point"}` or `{"kind": "vertex", "at"}`: of a
    /// vertex the vertex of the kernel nearest to the point the old regeneration resolved it to (`vertex`, which the
    /// earlier code base adds when it locates the part), else to the point of the reference (`at`), which may be
    /// stale.
    ///
    /// # Errors
    /// [`TranslationError::Unresolved`] if it does not resolve; [`TranslationError::Unsupported`] for another kind.
    pub(super) fn point(&self, point: &Value) -> Result<Reference, TranslationError> {
        match point.get("kind").and_then(Value::as_str) {
            Some("sketchPoint") => {
                let sketch = self.old_sketch(point.get("sketch").and_then(Value::as_str))?;
                let id = point.get("point").and_then(Value::as_str).unwrap_or_default();
                let name = sketch
                    .points
                    .get(id)
                    .cloned()
                    .ok_or_else(|| TranslationError::Unresolved(format!("no sketch point {id}")))?;
                reference(self.state(), name)
            }
            Some("vertex") => {
                let at = point
                    .get("vertex")
                    .or_else(|| point.get("at"))
                    .and_then(vec3)
                    .ok_or_else(|| TranslationError::Malformed("the point of a vertex".into()))?;
                let state = self.state();
                let world = state.world();
                let vertex = state
                    .bodies()
                    .iter()
                    .flat_map(|&b| world.body(b).vertices())
                    .map(|v| ((v.point() - at).length(), v.id()))
                    .filter(|(d, _)| match classify(*d, locate::reach(state)) {
                        Comparison::Less | Comparison::Within => true,
                        Comparison::Greater => false,
                    })
                    .min_by(|a, b| compare_exact(a.0, b.0, "measured distances, ordered to take the nearest"))
                    .ok_or_else(|| TranslationError::Unresolved(format!("no vertex at {at:?}")))?;
                reference(state, state.name_of(Located::Vertex(vertex.1)))
            }
            other => Err(unsupported(format!("a point of the kind {other:?}"))),
        }
    }

    /// The reference to the old edge `edge` in the current state ([`locate::edge_at`]): the edge between the faces it
    /// names where the feature locates them all.
    pub(super) fn edge(
        &self,
        f: &OldFeature<'_>,
        edge: &super::document::OldEdge,
    ) -> Result<Reference, TranslationError> {
        self.edge_reference(self.edge_id(f, edge)?)
    }

    /// The reference to the edge `edge` of the current state by its name.
    pub(super) fn edge_reference(&self, edge: EdgeId) -> Result<Reference, TranslationError> {
        let state = self.state();
        reference(state, state.name_of(Located::Edge(edge)))
    }

    /// The edge of the old edge `edge` in the current state, as [`Builder::edge`] refers to it: per face it names the
    /// faces of this kernel at the points of its pieces, unknown where the feature does not locate the name, the old
    /// part has no face of it or a point finds no face.
    ///
    /// # Errors
    /// Those of [`locate::edge_at`].
    pub(super) fn edge_id(
        &self,
        f: &OldFeature<'_>,
        edge: &super::document::OldEdge,
    ) -> Result<EdgeId, TranslationError> {
        let state = self.state();
        let named: Vec<Option<Vec<FaceId>>> = edge
            .faces
            .iter()
            .map(|face| {
                f.face_points(face)
                    .ok()
                    .filter(|points| !points.is_empty())
                    .and_then(|points| locate::faces_at(state, &points).ok())
            })
            .collect();
        locate::edge_at(state, edge.at, &named)
    }

    /// The references to the faces of this kernel at the points of the old face `name` of `f`.
    pub(super) fn faces(&self, f: &OldFeature<'_>, name: &str) -> Result<Vec<Reference>, TranslationError> {
        self.face_ids(f, name)?
            .into_iter()
            .map(|face| self.face_reference(face))
            .collect()
    }

    /// The faces of this kernel at the points of the old face `name` of `f`, each once ([`locate::faces_at`]).
    pub(super) fn face_ids(&self, f: &OldFeature<'_>, name: &str) -> Result<Vec<FaceId>, TranslationError> {
        locate::faces_at(self.state(), &f.face_points(name)?)
    }

    /// The reference to the face `face` of the current state by its name.
    pub(super) fn face_reference(&self, face: FaceId) -> Result<Reference, TranslationError> {
        let state = self.state();
        reference(state, state.world().face(face).name().clone())
    }

    /// The plane choice of an old plane reference: a standard plane, a plane feature or a face, and whether its
    /// normal runs against the old one (only the old top plane, whose normal is +Y where Front's is −Y).
    pub(super) fn plane_choice(
        &self,
        f: &OldFeature<'_>,
        plane: &Value,
    ) -> Result<(PlaneChoice, bool), TranslationError> {
        let id = plane.get("id").and_then(Value::as_str).unwrap_or_default();
        match plane.get("kind").and_then(Value::as_str) {
            Some("std") => match id {
                "front" => Ok((PlaneChoice::Base(BasePlane::Top), false)),
                "top" => Ok((PlaneChoice::Base(BasePlane::Front), true)),
                "right" => Ok((PlaneChoice::Base(BasePlane::Right), false)),
                other => Err(unsupported(format!("the standard plane {other}"))),
            },
            Some("feature") => {
                let name = self
                    .planes
                    .get(id)
                    .cloned()
                    .ok_or_else(|| TranslationError::Unresolved(format!("no plane {id}")))?;
                Ok((PlaneChoice::On(reference(self.state(), name)?), false))
            }
            Some("face") => {
                let face = self.plane_face(f, id, located_plane(f, id))?;
                Ok((PlaneChoice::On(self.face_reference(face)?), false))
            }
            other => Err(unsupported(format!("a plane of the kind {other:?}"))),
        }
    }

    /// The walls of the old feature `f` with the block `thin` (absent, `null` or `false`: none) of the curves of
    /// `sketch` but `skip` ([`Builder::curves`]): per wall the curves it thickens.
    ///
    /// The old wall lay on the old front of every chain (`side` `front`, the default), on its back (`back`), or half
    /// on each (`both`), `thickness` thick (0 where it is missing, which the old regeneration refused). The old front
    /// is right of the old direction of travel of a chain as the front here, but the old and the new direction of a
    /// chain need not agree. `both` is one wall `Symmetric(t)` of all curves. Otherwise the block `located` gives per
    /// chain a point in the middle of its first piece and the unit vector towards its old front there (`chains`); the
    /// new chain nearest the point (its contour, [`pm_sketch::Sketch::contours`]) has its front on the same side
    /// ([`pm_sketch::SketchContour::normals_towards`] at the nearest segment) or on the other one. The curves of the
    /// chains whose fronts agree keep the old side, the others take the opposite one: one wall per side that has
    /// curves, the agreeing ones first.
    ///
    /// # Errors
    /// [`TranslationError::Malformed`] for a thickness or a side that cannot be read; [`TranslationError::Unresolved`]
    /// for chains that cannot be formed, a chain the block does not locate, a point that no chain comes within the
    /// reach of ([`locate::reach`]) or that two come equally near, and fronts that do not decide.
    fn walls(
        &self,
        f: &OldFeature<'_>,
        sketch: &OldSketch,
        skip: Option<&str>,
    ) -> Result<Option<Vec<OldWall>>, TranslationError> {
        let Some(thin) = f.object("thin") else {
            return match f.get("thin") {
                None | Some(Value::Bool(false)) => Ok(None),
                Some(other) => Err(TranslationError::Malformed(format!("the walls {other}"))),
            };
        };
        let curves = self.curves(sketch, skip)?;
        let thickness = thin
            .number("thickness", 0.0)
            .map_err(|_| TranslationError::Malformed("a thickness".into()))?;
        let (on_front, on_back) = match thin.text("side").unwrap_or("front") {
            "both" => return Ok(Some(vec![(ThinWall::Symmetric(thickness), curves)])),
            "front" => (ThinWall::Front(thickness), ThinWall::Back(thickness)),
            "back" => (ThinWall::Back(thickness), ThinWall::Front(thickness)),
            other => return Err(TranslationError::Malformed(format!("the side {other} of a wall"))),
        };
        let contours = self.chains(sketch, &curves)?;
        let state = self.state();
        let reach = locate::reach(state);
        let mut agrees: Vec<Option<bool>> = vec![None; contours.len()];
        for chain in f
            .located()
            .and_then(|l| l.get("chains"))
            .and_then(Value::as_array)
            .into_iter()
            .flatten()
        {
            let (Some(at), Some(front)) = (chain.get("at").and_then(vec3), chain.get("front").and_then(vec3)) else {
                return Err(TranslationError::Malformed("a located chain".into()));
            };
            let (c, foot) = located_chain(&contours, sketch.kernel.local(at), reach)?;
            let size = contours[c].bounding_box().diagonal();
            agrees[c] = match foot
                .normal
                .side_within(sketch.kernel.local_vector(front), size, LINEAR_RESOLUTION)
            {
                Comparison::Greater => Some(true),
                Comparison::Less => Some(false),
                Comparison::Within => {
                    return Err(TranslationError::Unresolved(format!(
                        "a front across its chain at {at:?}"
                    )));
                }
            };
        }
        let mut sides: [(ThinWall, Vec<Reference>); 2] = [(on_front, Vec::new()), (on_back, Vec::new())];
        for (contour, agree) in contours.iter().zip(agrees) {
            let agree = agree.ok_or_else(|| TranslationError::Unresolved("a chain of a wall is not located".into()))?;
            for source in &contour.sources {
                sides[usize::from(!agree)].1.push(reference(state, source.clone())?);
            }
        }
        Ok(Some(
            sides.into_iter().filter(|(_, curves)| !curves.is_empty()).collect(),
        ))
    }

    /// The chains of `curves` of the old sketch `sketch` in the kernel's sketch ([`pm_sketch::Sketch::contours`]).
    ///
    /// # Errors
    /// [`TranslationError::Unresolved`] for a sketch that did not regenerate and chains that cannot be formed.
    fn chains(&self, sketch: &OldSketch, curves: &[Reference]) -> Result<Vec<SketchContour>, TranslationError> {
        let entry = self
            .state()
            .sketch(&sketch.feature)
            .ok_or_else(|| TranslationError::Unresolved("a sketch that did not regenerate".into()))?;
        let entities: Vec<_> = curves
            .iter()
            .filter_map(|r| match entry.sketch.object(r.name()) {
                Ok(pm_sketch::SketchObject::Entity(e)) => Some(e),
                _ => None,
            })
            .collect();
        entry
            .sketch
            .contours(&[], &entities)
            .map_err(|e| TranslationError::Unresolved(format!("the chains of {}: {e:?}", sketch.feature.to_text())))
    }

    /// An old `rib`: material grown from the open chains of its sketch up to the solid, as Ribs on every solid, one
    /// per side the chains grow to.
    ///
    /// The curves are those of the open chains of the sketch ([`Builder::curves`], chained by
    /// [`pm_sketch::Sketch::contours`]); a closed chain, which the old rib left out, is left out. The thickness
    /// (`thickness`, 0 where it is missing, which the old regeneration refused) lies half on each side of the plane
    /// ([`ThinWall::Symmetric`]). The old rib grew to one side of a chain, or to the other where that one was open:
    /// which side it built only the block `located` tells, per chain a point `at` of the chain and a point `inside`
    /// of the piece the old rib kept (`ribs`), in space. The new chain the point `at` lies on ([`located_chain`])
    /// grows to the side of `inside` at the foot of `inside` on it: to its front where the signed distance of `inside`
    /// along the front normal there lies above the linear resolution, to its back where it lies below. The chains
    /// that grow to their front make one Rib, those that grow to their back a second one after it.
    ///
    /// # Errors
    /// [`TranslationError::Malformed`] for a located rib that cannot be read; [`TranslationError::Unresolved`] for a
    /// sketch without open chains, a chain the block does not locate, a point `inside` on its chain, and those of
    /// [`located_chain`] and [`Builder::chains`]; [`TranslationError::Unsupported`] for an expression at the thickness
    /// and a 3D sketch.
    pub(super) fn rib(&mut self, f: &OldFeature<'_>) -> Step {
        let sketch = self.profile_sketch(f.get("sketch").and_then(Value::as_str))?;
        let thickness = f.number("thickness", 0.0)?;
        let curves = self.curves(&sketch, None)?;
        let open: Vec<SketchContour> = self
            .chains(&sketch, &curves)?
            .into_iter()
            .filter(|c| c.ends.is_some())
            .collect();
        if open.is_empty() {
            return Err(TranslationError::Unresolved("a rib without open chains".into()));
        }
        let reach = locate::reach(self.state());
        let mut flips: Vec<Option<bool>> = vec![None; open.len()];
        for rib in f
            .located()
            .and_then(|l| l.get("ribs"))
            .and_then(Value::as_array)
            .into_iter()
            .flatten()
        {
            let (Some(at), Some(inside)) = (rib.get("at").and_then(vec3), rib.get("inside").and_then(vec3)) else {
                return Err(TranslationError::Malformed("a located rib".into()));
            };
            let (c, _) = located_chain(&open, sketch.kernel.local(at), reach)?;
            let inside = sketch.kernel.local(inside);
            let foot = open[c]
                .normals_towards(ContourSide::Front, inside)
                .into_iter()
                .min_by(|a, b| compare_exact(a.distance, b.distance, "the nearest foot; equally near ones agree"))
                .expect("an open chain has a segment");
            flips[c] = Some(match classify(foot.normal.dot(inside - foot.foot), LINEAR_RESOLUTION) {
                Comparison::Greater => false,
                Comparison::Less => true,
                Comparison::Within => {
                    return Err(TranslationError::Unresolved(format!(
                        "a rib inside its chain at {inside:?}"
                    )));
                }
            });
        }
        let mut sides: [Vec<Name>; 2] = [Vec::new(), Vec::new()];
        for (contour, flip) in open.iter().zip(flips) {
            let flip = flip.ok_or_else(|| TranslationError::Unresolved("a chain of a rib is not located".into()))?;
            sides[usize::from(flip)].extend(contour.sources.iter().cloned());
        }
        for (side, entities) in sides.into_iter().enumerate().filter(|(_, e)| !e.is_empty()) {
            let profile = entities
                .into_iter()
                .map(|n| reference(self.state(), n))
                .collect::<Result<Vec<_>, _>>()?;
            let name = self.part.new_feature_name(Token::Rib);
            let wall = ThinWall::Symmetric(thickness);
            let rib = RibFeature::new(name, profile, wall, side == 1, self.solids()?);
            if let Err(failure) = self.add(Feature::Rib(rib)) {
                return Ok(Err(failure));
            }
        }
        Ok(Ok(()))
    }

    /// An old `extrude` (solid, `op` add or cut) or `surfaceExtrude` (`surface`) as an Extrude, a thin one as an
    /// Extrude of walls ([`Builder::walls`]); a `surfaceExtrude` of `curves` without a sketch as an Extrude of those
    /// curves ([`Builder::extrude_curves`]).
    pub(super) fn extrude(&mut self, f: &OldFeature<'_>, surface: bool) -> Step {
        let of_curves = f.get("curves").is_some_and(|c| !c.is_null()) && f.text("sketch").is_none();
        if surface && of_curves {
            return self.extrude_curves(f);
        }
        for key in ["direction", "curves", "face"] {
            if f.get(key).is_some() {
                return Err(unsupported(format!("an extrude with {key}")));
            }
        }
        let sketch = self.profile_sketch(f.text("sketch"))?;
        let cut = !surface && f.text("op") == Some("cut");
        let sign = if cut != f.flag("flip") { -1.0 } else { 1.0 };
        let old_direction = sketch.old.z() * sign;
        let kernel_flip = against(sketch.kernel.z(), old_direction);
        let kernel_direction = sketch.kernel.z() * if kernel_flip { -1.0 } else { 1.0 };
        let (extent, drivers) = self.extrude_extent(f)?;
        let start = extrude_start(f, sketch.old.z(), kernel_direction)?;
        let first_draft = draft(f)?;
        // The draft of the second side: of its own end, `dir2`; through all both ways the old extrusion drafted both
        // sides by the first.
        let second_draft = match (&extent, f.text("end")) {
            (ExtrudeExtent::TwoSides { .. }, Some("throughBoth")) => first_draft,
            (ExtrudeExtent::TwoSides { .. }, _) => match f.object("dir2") {
                Some(second) => draft(&second)?,
                None => None,
            },
            _ => None,
        };
        let make = |name: Name, profile: Vec<Reference>, result: ProfileResult| {
            let mut feature = Feature::Extrude(
                ExtrudeFeature::new(name, profile, extent.clone(), kernel_flip, result)
                    .with_start(start)
                    .with_drafts(first_draft, second_draft),
            );
            feature.set_drivers(drivers.clone());
            feature
        };
        if surface {
            let curves = self.curves(&sketch, None)?;
            return self.swept(f, Token::Extrude, surface, curves, &make);
        }
        if let Some(walls) = self.walls(f, &sketch, None)? {
            return self.thin(f, Token::Extrude, walls, &make);
        }
        let regions = self.regions(&sketch)?;
        self.swept(f, Token::Extrude, surface, regions, &make)
    }

    /// An old `surfaceExtrude` of `curves` without a sketch as a surface Extrude of those curves, each as
    /// [`Builder::curve`] takes it: the Edge, the entity of a sketch, the construction curve the old curve feature
    /// became; the kernel joins Edges at their Vertices and every construction curve is a contour of its own. The old
    /// `direction` is the Extrude's chosen direction ([`Builder::old_direction`]). `flip` is set so that the kernel's
    /// direction, the line of the first length of the Extrude regenerated at a trial length with `flip` false
    /// ([`Feature::parameter_locations`]), runs along the old one: the picked direction with its sign, reversed with
    /// the old `flip`, where the file tells the sign, otherwise `located.direction`, the unit vector the first side of
    /// the old extrusion went along. Where the trial finds no direction the Extrude is inserted with `flip` false and
    /// fails as the kernel fails it. An offset of the start is measured along the kernel's direction.
    ///
    /// # Errors
    /// [`TranslationError::Unsupported`] for curves of a sketch mixed with curves of the model, a draft, a start at a
    /// face, a direction the kernel cannot name, and an end at an object with a picked direction: the old feature
    /// trimmed the sheet at the plane across the direction where the kernel ends it at the plane parallel to the
    /// profile, the same plane only for a direction across the profile. [`TranslationError::Unresolved`] for a curve
    /// that does not resolve and for no old direction (neither a `direction` that tells its sign nor
    /// `located.direction`).
    fn extrude_curves(&mut self, f: &OldFeature<'_>) -> Step {
        if f.get("curves").and_then(Value::as_array).is_none() {
            return Err(TranslationError::Malformed("the curves of an extrude".into()));
        }
        let curves = f.list("curves");
        let of_sketch = curves.iter().filter(|c| c.text("kind") == Some("sketchCurve")).count();
        if of_sketch != 0 && of_sketch != curves.len() {
            return Err(unsupported(
                "an extrude of curves of a sketch beside edges or curve features",
            ));
        }
        if draft(f)?.is_some() {
            return Err(unsupported("a draft of an extrude of curves"));
        }
        let profile = curves.iter().map(|c| self.curve(f, c)).collect::<Result<Vec<_>, _>>()?;
        let (direction, picked) = match f.object("direction") {
            None => (None, None),
            Some(value) => {
                let (choice, vector) = self.old_direction(f, &value)?;
                (Some(choice), vector)
            }
        };
        let (extent, drivers) = self.extrude_extent(f)?;
        let at_object = |end: &EndCondition| matches!(end, EndCondition::UpTo { .. });
        let ends_at_object = match &extent {
            ExtrudeExtent::OneSide(end) => at_object(end),
            ExtrudeExtent::TwoSides { first, second } => at_object(first) || at_object(second),
            ExtrudeExtent::Symmetric(_) => false,
        };
        if direction.is_some() && ends_at_object {
            return Err(unsupported(
                "an end at an object of an extrude of curves along a picked direction",
            ));
        }
        // The old direction of the profile without the old `flip`, and with it.
        let sign = if f.flag("flip") { -1.0 } else { 1.0 };
        let axis = match picked {
            Some(vector) => vector,
            None => {
                let located = f
                    .located()
                    .and_then(|l| l.get("direction"))
                    .and_then(vec3)
                    .ok_or_else(|| {
                        TranslationError::Unresolved("an extrude of curves without its located direction".into())
                    })?;
                located * sign
            }
        };
        let old = axis * sign;
        let name = self.part.new_feature_name(Token::Extrude);
        let build = |flip: bool, extent: ExtrudeExtent, start: ExtrudeStart| {
            ExtrudeFeature::new(name.clone(), profile.clone(), extent, flip, ProfileResult::Surface)
                .with_start(start)
                .with_direction(direction.clone())
        };
        let trial = Feature::Extrude(build(
            false,
            ExtrudeExtent::OneSide(EndCondition::Blind(TRIAL_LENGTH)),
            ExtrudeStart::Sketch,
        ));
        let kernel = trial
            .parameter_locations(self.state())
            .ok()
            .and_then(|locations| locations.first().map(|l| l.geometry.point(1.0) - l.geometry.point(0.0)))
            .and_then(Vec3::normalized);
        let old_direction = old.normalized().unwrap_or(old);
        let (kernel_flip, kernel_direction) = match kernel {
            Some(kernel) if against(kernel, old_direction) => (true, -kernel),
            Some(kernel) => (false, kernel),
            None => (false, old_direction),
        };
        let start = extrude_start(f, axis, kernel_direction)?;
        let mut feature = Feature::Extrude(build(kernel_flip, extent, start));
        feature.set_drivers(drivers);
        Ok(self.add_surface(f, feature))
    }

    /// The chosen direction of an old `direction` and the vector it was picked as, where the file tells its sign: a
    /// world axis `{"kind": "axis", "axis"}` as the base axis, its sign positive; a line of a sketch
    /// `{"kind": "sketchLine", "sketch", "entity"}` as the entity, from its first point to its second; an Edge
    /// `{"kind": "edge", ...}` as the Edge, whose old sign follows the old curve, which the file does not record.
    ///
    /// # Errors
    /// [`TranslationError::Unsupported`] for a standard plane, a plane or axis feature and a Face, which the
    /// translation does not name as a direction yet; [`TranslationError::Unresolved`] for a line or an Edge that does
    /// not resolve.
    fn old_direction(
        &self,
        f: &OldFeature<'_>,
        value: &Fields<'_>,
    ) -> Result<(AxisChoice, Option<Vec3>), TranslationError> {
        match value.text("kind") {
            Some("axis") => {
                let choice = self.axis(Some(value))?;
                let vector = match value.text("axis") {
                    Some("x") => Vec3::X,
                    Some("y") => Vec3::Y,
                    _ => Vec3::Z,
                };
                Ok((choice, Some(vector)))
            }
            Some("sketchLine") => {
                let sketch = value.text("sketch").unwrap_or_default();
                let entity = value.text("entity").unwrap_or_default();
                let old = self.old_sketch(Some(sketch))?;
                let name = old
                    .entities
                    .get(entity)
                    .cloned()
                    .ok_or_else(|| TranslationError::Unresolved(format!("no line {entity} of {sketch}")))?;
                let line = reference(self.state(), name)?;
                let Some(Located::SketchEntity(at, id)) = self.state().locate(line.name()) else {
                    return Err(TranslationError::Unresolved(format!("the line {entity} of {sketch}")));
                };
                let sketch = &self.state().sketch_at(at).sketch;
                let vector = match &sketch.entity(id).geometry {
                    EntityGeometry::Line(l) => {
                        let (a, b) = (sketch.point(l.start).position, sketch.point(l.end).position);
                        sketch.frame().to_world().apply_vector(b - a)
                    }
                    _ => return Err(unsupported(format!("a direction along {entity}, which is no line"))),
                };
                Ok((AxisChoice::On(line), Some(vector)))
            }
            Some("edge") => Ok((AxisChoice::On(self.edge(f, &old_edge(value)?)?), None)),
            other => Err(unsupported(format!(
                "an extrude along a direction of the kind {other:?}"
            ))),
        }
    }

    /// The extent of an old extrude and the drivers of its lengths: `mid` symmetric, `throughBoth` through all both
    /// ways, `dir2` two sides, otherwise one side, each end as [`end_condition`] maps it.
    ///
    /// # Errors
    /// Those of [`end_condition`] and of a driven depth.
    fn extrude_extent(
        &mut self,
        f: &OldFeature<'_>,
    ) -> Result<(ExtrudeExtent, Vec<(FeatureParameter, Expression)>), TranslationError> {
        let (extent, drivers) = match f.text("end").unwrap_or("blind") {
            "mid" => {
                // The old symmetric extrusion took the depth of its first side; a second side and a point it did not
                // read.
                f.unused(&["dir2", "point", "offset"]);
                let depth = f.driven_number("depth", 0.0, NumberKind::Length, self.part.variable_values())?;
                (
                    ExtrudeExtent::Symmetric(depth.real()),
                    vec![depth.driver(FeatureParameter::Extent)],
                )
            }
            "throughBoth" => {
                // Through all both ways: the old extrusion read no depth, point or second side.
                f.unused(&["dir2", "depth", "point", "offset"]);
                (
                    ExtrudeExtent::TwoSides {
                        first: EndCondition::ThroughAll,
                        second: EndCondition::ThroughAll,
                    },
                    Vec::new(),
                )
            }
            _ => match f.object("dir2") {
                Some(second) => {
                    let (first, first_driver) = end_condition(self, f, FeatureParameter::First)?;
                    let (second, second_driver) = end_condition(self, &second, FeatureParameter::Second)?;
                    (
                        ExtrudeExtent::TwoSides { first, second },
                        vec![first_driver, second_driver],
                    )
                }
                None => {
                    // A second side the old regeneration took as none: no `dir2`, or `false`.
                    if let Some(other) = f.get("dir2").filter(|d| d.as_bool() != Some(false)) {
                        return Err(TranslationError::Malformed(format!("the second side {other}")));
                    }
                    let (end, driver) = end_condition(self, f, FeatureParameter::Extent)?;
                    (ExtrudeExtent::OneSide(end), vec![driver])
                }
            },
        };
        Ok((extent, drivers.into_iter().flatten().collect()))
    }

    /// An old `revolve` or `surfaceRevolve` (`surface`) about a line of its sketch as a Revolve, a thin one as a
    /// Revolve of walls of the curves but the axis ([`Builder::walls`]).
    pub(super) fn revolve(&mut self, f: &OldFeature<'_>, surface: bool) -> Step {
        let sketch = self.profile_sketch(f.text("sketch"))?;
        let axis_id = f
            .text("axis")
            .ok_or_else(|| TranslationError::Malformed("the axis of a revolve".into()))?;
        let axis = sketch
            .entities
            .get(axis_id)
            .cloned()
            .ok_or_else(|| TranslationError::Unresolved(format!("no axis {axis_id}")))?;
        let axis = reference(self.state(), axis)?;
        let angle = f.number("angle", FULL_TURN_DEGREES)?.to_radians();
        let extent = if f.text("end") == Some("mid") {
            // The old symmetric revolve did not read a second side.
            f.unused(&["dir2"]);
            RevolveExtent::Symmetric(angle)
        } else if let Some(second) = f.object("dir2") {
            RevolveExtent::TwoSides {
                first: angle,
                second: second.number("angle", 0.0)?.to_radians(),
            }
        } else {
            RevolveExtent::OneSide(angle)
        };
        let flip = f.flag("flip");
        let make = |name: Name, profile: Vec<Reference>, result: ProfileResult| {
            Feature::Revolve(RevolveFeature::new(
                name,
                profile,
                axis.clone(),
                extent.clone(),
                flip,
                result,
            ))
        };
        if surface {
            let curves = self.curves(&sketch, Some(axis_id))?;
            return self.swept(f, Token::Revolve, surface, curves, &make);
        }
        if let Some(walls) = self.walls(f, &sketch, Some(axis_id))? {
            return self.thin(f, Token::Revolve, walls, &make);
        }
        let regions = self.regions(&sketch)?;
        self.swept(f, Token::Revolve, surface, regions, &make)
    }

    /// An old `sweep` of the profile of a sketch along the curves of another or along a curve feature as a Sweep.
    ///
    /// # Errors
    /// [`TranslationError::Unsupported`] for a sweep along guides (`guides`, which the Sweep does not take) and a path
    /// of another kind.
    pub(super) fn sweep(&mut self, f: &OldFeature<'_>) -> Step {
        if f.get("guides").and_then(Value::as_array).is_some_and(|g| !g.is_empty()) {
            return Err(unsupported("a sweep along guides"));
        }
        // The mode of the guides the old sweep read only along guides.
        f.unused(&["guideMode"]);
        let path = f
            .object("path")
            .ok_or_else(|| TranslationError::Malformed("the path of a sweep".into()))?;
        let path = match path.text("kind") {
            Some("sketch") => {
                let sketch = self.old_sketch(path.text("id"))?.clone();
                self.curves(&sketch, None)?
            }
            Some("curve") => vec![self.curve(f, &path)?],
            _ => return Err(unsupported("a sweep along anything but a sketch or a curve feature")),
        };
        let sketch = self.profile_sketch(f.text("sketch"))?;
        let twist = f.number("twist", 0.0)?.to_radians();
        let surface = f.flag("surface");
        let profile = if surface {
            self.curves(&sketch, None)?
        } else {
            self.regions(&sketch)?
        };
        let make = |name: Name, profile: Vec<Reference>, result: ProfileResult| {
            Feature::Sweep(SweepFeature::new(name, profile, path.clone(), twist, result))
        };
        self.swept(f, Token::Sweep, surface, profile, &make)
    }

    /// An old `loft` through the profiles of sketches, without guides, as a Loft.
    ///
    /// # Errors
    /// [`TranslationError::Unsupported`] for guides, edge profiles, a centre line, connectors (`connectors`, a start
    /// point on a profile) and a condition at an end (`startNormal`, `startTangent`, `endNormal`, `endTangent` other
    /// than none or `false`), which the translation does not map.
    pub(super) fn loft(&mut self, f: &OldFeature<'_>) -> Step {
        let listed = |key: &str| f.get(key).and_then(Value::as_array).is_some_and(|l| !l.is_empty());
        if listed("guides") || f.get("profiles").is_some() || f.get("centreLine").is_some() {
            return Err(unsupported("a loft with guides, edge profiles or a centre line"));
        }
        if f.get("connectors")
            .and_then(Value::as_array)
            .is_some_and(|c| c.iter().any(|x| !x.is_null()))
        {
            return Err(unsupported("a loft with connectors"));
        }
        for key in ["startNormal", "startTangent", "endNormal", "endTangent"] {
            if f.get(key).is_some_and(|v| v.as_bool() != Some(false)) {
                return Err(unsupported(format!("a loft with {key}")));
            }
        }
        // The continuity at an end the old loft read only with a tangent there, the following of the normal only
        // along a centre line.
        f.unused(&["startContinuity", "endContinuity", "followNormal"]);
        let surface = f.flag("surface");
        let mut profile = Vec::new();
        for id in f.strings("sketches") {
            let sketch = self.old_sketch(Some(id))?.clone();
            profile.extend(if surface {
                self.curves(&sketch, None)?
            } else {
                self.regions(&sketch)?
            });
        }
        let make = |name: Name, profile: Vec<Reference>, result: ProfileResult| {
            Feature::Loft(LoftFeature::new(
                name,
                profile,
                None,
                Vec::new(),
                Vec::new(),
                LoftPoints::NONE,
                result,
            ))
        };
        self.swept(f, Token::Loft, surface, profile, &make)
    }

    /// Inserts the feature `make` builds for the old feature `f` that sweeps `profile`: as a surface, its sheets the
    /// old sheet of `f`; as a solid, a tool of the old operation on the solid ([`Builder::add_tool`]).
    fn swept(
        &mut self,
        f: &OldFeature<'_>,
        token: Token,
        surface: bool,
        profile: Vec<Reference>,
        make: &dyn Fn(Name, Vec<Reference>, ProfileResult) -> Feature,
    ) -> Step {
        if surface {
            // A sheet joins nothing: the old surface features did not read their operation.
            f.unused(&["op"]);
            let name = self.part.new_feature_name(token);
            return Ok(self.add_surface(f, make(name, profile, ProfileResult::Surface)));
        }
        let operation = self.operation(f.text("op").unwrap_or("add"))?;
        let tool = |name: Name, profile: Vec<Reference>, operation: ToolOperation| {
            make(name, profile, ProfileResult::Solid(operation))
        };
        Ok(self.add_tool(&tool, token, profile, operation))
    }

    /// Inserts `feature`, a surface feature, for the old feature `f`: the bodies it makes are the old sheet of `f`.
    fn add_surface(&mut self, f: &OldFeature<'_>, feature: Feature) -> Result<(), pm_features::FeatureFailure> {
        let before = self.body_names();
        let result = self.add(feature);
        let made = self.left(&before, &[]);
        self.surfaces.insert(f.id().to_string(), made);
        result
    }

    /// Inserts the features `make` builds for the old thin feature `f`, one per wall of `walls`, each a tool of the old
    /// operation on the solid ([`Builder::add_tool`]) as [`Builder::swept`] inserts a solid: the second adds to or
    /// removes from what the first left, as the old feature did with all its chains at once. The first that fails
    /// ends the step.
    fn thin(
        &mut self,
        f: &OldFeature<'_>,
        token: Token,
        walls: Vec<OldWall>,
        make: &dyn Fn(Name, Vec<Reference>, ProfileResult) -> Feature,
    ) -> Step {
        for (wall, curves) in walls {
            let operation = self.operation(f.text("op").unwrap_or("add"))?;
            let tool = |name: Name, profile: Vec<Reference>, operation: ToolOperation| {
                make(name, profile, ProfileResult::Thin { operation, wall })
            };
            let built = self.add_tool(&tool, token, curves, operation);
            if built.is_err() {
                return Ok(built);
            }
        }
        Ok(Ok(()))
    }

    /// An old `fillet` of edges with one size, circular, conic, curvature continuous (by the radius of its middle, with
    /// its `shape` and `g3`) or a chord width (whose width the file gives as the radius), as a Fillet; tangent edges
    /// are taken along.
    pub(super) fn fillet(&mut self, f: &OldFeature<'_>) -> Step {
        let (size_kind, cross_section) = match f.text("profile") {
            None | Some("circular") => (SizeKind::Radius, FilletCrossSection::Circular),
            Some("conic") => (
                SizeKind::Radius,
                FilletCrossSection::Conic {
                    rho: f.number("rho", DEFAULT_RHO)?,
                },
            ),
            Some("chord") => (SizeKind::ChordWidth, FilletCrossSection::Circular),
            Some("curvature") => (
                SizeKind::Radius,
                FilletCrossSection::Curvature {
                    shape: f.number("shape", DEFAULT_CURVATURE_SHAPE)?,
                    g3: f.flag("g3"),
                },
            ),
            Some(other) => return Err(unsupported(format!("a fillet profile {other}"))),
        };
        // The numbers of the other profiles the old fillet did not read.
        match cross_section {
            FilletCrossSection::Circular => f.unused(&["rho", "shape", "g3"]),
            FilletCrossSection::Conic { .. } => f.unused(&["shape", "g3"]),
            FilletCrossSection::Curvature { .. } => f.unused(&["rho"]),
        }
        // The fields of a chamfer the feature was switched from, which the old fillet did not read.
        f.unused(&["distance", "distance2", "chamferType", "angle", "flip"]);
        let full_round = ["side1", "center", "side2"];
        let set = match f.text("filletType").unwrap_or("constant") {
            "constant" => {
                // The radii of a variable fillet and the faces of a full round the old constant fillet did not read.
                f.unused(&["radii", "rhos"]);
                f.unused(&full_round);
                FilletSet {
                    targets: f
                        .edges("edges")?
                        .iter()
                        .map(|e| self.edge(f, e))
                        .collect::<Result<Vec<_>, _>>()?,
                    size: f.number("radius", 0.0)?,
                    controls: Vec::new(),
                }
            }
            "variable" => {
                // The radius of a constant fillet and the faces of a full round the old variable fillet did not read.
                f.unused(&["radius"]);
                f.unused(&full_round);
                self.variable_set(f, matches!(cross_section, FilletCrossSection::Conic { .. }))?
            }
            other => return Err(unsupported(format!("a fillet of the type {other}"))),
        };
        // The old fillet propagated unless the file says it does not.
        let propagate = f.get("propagate").and_then(Value::as_bool) != Some(false);
        let name = self.part.new_feature_name(Token::Fillet);
        Ok(self.add(Feature::Fillet(
            FilletFeature::new(name, vec![set], propagate)
                .with_size_kind(size_kind)
                .with_cross_section(cross_section),
        )))
    }

    /// The set of an old variable fillet: its one edge, with a control at each of its vertices, the first value of
    /// `radii` (and of `rhos` for a conic, `conic`) at the start of the old law and the second at its end; the radius
    /// of the set the first value, which the controls cover. The start of the old law is the end of the old edge
    /// nearer the point the user picked it at; the two ends of the old law in the block `located` (`law.start`,
    /// `law.end`) name the vertices where the file has them.
    ///
    /// # Errors
    /// [`TranslationError::Unsupported`] for other than one edge; [`TranslationError::Malformed`] for `radii` or `rhos`
    /// that are not two numbers, or an edge reference without the point it was picked at;
    /// [`TranslationError::Unresolved`] for an edge without two vertices, an end of the old law at neither vertex, and
    /// a pick that is not nearer to one vertex than to the other by more than the reach of the state; those of
    /// [`Builder::edge`].
    fn variable_set(&self, f: &OldFeature<'_>, conic: bool) -> Result<FilletSet, TranslationError> {
        let pair = |key: &str| -> Result<Option<[f64; 2]>, TranslationError> {
            let Some(values) = f.get(key) else {
                return Ok(None);
            };
            let syntax = || TranslationError::Malformed(format!("{key} of a variable fillet: two numbers"));
            let numbers: Vec<f64> = values
                .as_array()
                .ok_or_else(syntax)?
                .iter()
                .filter_map(Value::as_f64)
                .collect();
            match numbers[..] {
                [a, b] if values.as_array().is_some_and(|l| l.len() == 2) => Ok(Some([a, b])),
                _ => Err(syntax()),
            }
        };
        let radii =
            pair("radii")?.ok_or_else(|| TranslationError::Malformed("the radii of a variable fillet".into()))?;
        let rhos = if conic {
            pair("rhos")?
        } else {
            // The radii of the shoulder the old fillet read for a conic profile only.
            f.unused(&["rhos"]);
            None
        };
        let edges = f.edges("edges")?;
        let [old] = &edges[..] else {
            return Err(unsupported(format!("a variable fillet of {} edges", edges.len())));
        };
        let state = self.state();
        let edge = self.edge_id(f, old)?;
        let x = state.world().edge(edge);
        let (Some(first), Some(second)) = (x.start(), x.end()) else {
            return Err(TranslationError::Unresolved(
                "a variable fillet of an edge without two vertices".into(),
            ));
        };
        let reach = locate::reach(state);
        let ends = [first, second];
        let law = f.located().and_then(|l| l.get("law"));
        let start = match law {
            Some(law) => {
                let at = |key: &str| -> Result<usize, TranslationError> {
                    let point = law
                        .get(key)
                        .and_then(vec3)
                        .ok_or_else(|| TranslationError::Malformed(format!("the {key} of the old law")))?;
                    ends.iter()
                        .position(|v| v.point().coincides(point, reach))
                        .ok_or_else(|| {
                            TranslationError::Unresolved(format!("no vertex of the edge at the {key} of the old law"))
                        })
                };
                let (start, end) = (at("start")?, at("end")?);
                if start == end {
                    return Err(TranslationError::Unresolved(
                        "both ends of the old law at one vertex".into(),
                    ));
                }
                start
            }
            None => {
                let pick = old.pick.ok_or_else(|| {
                    TranslationError::Malformed("the point a variable fillet's edge was picked at".into())
                })?;
                match compare_with_tolerance(first.point().dist(pick), second.point().dist(pick), reach) {
                    Comparison::Less => 0,
                    Comparison::Greater => 1,
                    Comparison::Within => {
                        return Err(TranslationError::Unresolved(
                            "the pick of a variable fillet is as near to both vertices of its edge".into(),
                        ));
                    }
                }
            }
        };
        let vertex = |v: pm_topology::VertexRef<'_>| reference(state, state.name_of(Located::Vertex(v.id())));
        let controls = [ends[start], ends[1 - start]]
            .into_iter()
            .enumerate()
            .map(|(k, v)| {
                Ok(FilletControl {
                    place: ControlPlace::Vertex(vertex(v)?),
                    size: Some(radii[k]),
                    rho: rhos.map(|r| r[k]),
                })
            })
            .collect::<Result<Vec<_>, TranslationError>>()?;
        Ok(FilletSet {
            targets: vec![reference(state, state.name_of(Located::Edge(edge)))?],
            size: radii[0],
            controls,
        })
    }

    /// An old `chamfer` of edges (equal, two distances or distance and angle) as a Chamfer; tangent edges are taken
    /// along unless `propagate` is `false`.
    pub(super) fn chamfer(&mut self, f: &OldFeature<'_>) -> Step {
        let targets = f
            .edges("edges")?
            .iter()
            .map(|e| self.edge(f, e))
            .collect::<Result<Vec<_>, _>>()?;
        let width = f.number("distance", 0.0)?;
        let flip = f.flag("flip");
        // The radius of a fillet the feature was switched from, which the old chamfer did not read.
        f.unused(&["radius"]);
        // Of the second distance and the angle the old chamfer read the one of its type.
        let measure = match f.text("chamferType").unwrap_or("equal") {
            "equal" => {
                f.unused(&["distance2", "angle"]);
                ChamferMeasure::Equal { width }
            }
            "distance" | "distances" => {
                f.unused(&["angle"]);
                ChamferMeasure::TwoOffsets {
                    first: width,
                    second: f.number("distance2", width)?,
                    flip,
                }
            }
            "angle" => {
                f.unused(&["distance2"]);
                ChamferMeasure::OffsetAngle {
                    width,
                    angle: f.number("angle", DEFAULT_CHAMFER_DEGREES)?.to_radians(),
                    flip,
                }
            }
            other => return Err(unsupported(format!("a chamfer of the type {other}"))),
        };
        // The old chamfer propagated unless the file says it does not, as the old fillet.
        let propagate = f.get("propagate").and_then(Value::as_bool) != Some(false);
        let name = self.part.new_feature_name(Token::Chamfer);
        Ok(self.add(Feature::Chamfer(ChamferFeature::new(
            name,
            vec![ChamferSet { targets, measure }],
            propagate,
        ))))
    }

    /// An old `plane` offset from a plane (mode `offset`) as a Plane, its normal that of the old plane; through
    /// objects ([`Builder::plane_through`]) or normal to a curve feature ([`Builder::plane_normal_to_curve`]).
    pub(super) fn plane(&mut self, f: &OldFeature<'_>) -> Step {
        let mode = f.text("mode").unwrap_or("offset");
        f.unused(unread_by_plane_mode(mode));
        match mode {
            "offset" => {}
            "curve" => return self.plane_through(f, true),
            "linePoint" => return self.plane_through(f, false),
            "normal" => return self.plane_normal_to_curve(f),
            other => return Err(unsupported(format!("a plane of the mode {other}"))),
        }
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
        let old = f
            .located()
            .and_then(|l| l.get("after"))
            .and_then(|a| a.get("plane"))
            .and_then(|p| p.get("z"))
            .and_then(vec3)
            .ok_or_else(|| TranslationError::Unresolved(format!("the plane {} is not located", f.id())))?;
        let flip = f.flag("flip");
        // The old plane through the objects, before `flip` reversed its normal.
        let normal = if flip { -old } else { old };
        let [a, b, c] = spanning(&points, normal)
            .ok_or_else(|| unsupported("a plane through objects without three points that span it"))?;
        let points = [a, b, c].map(|i| PointChoice::On(points[i].1.clone()));
        let name = self.part.new_feature_name(Token::Plane);
        let offset = if offsets { f.number("offset", 0.0)? } else { 0.0 };
        let moved = compare_exact(offset, 0.0, "a distance as the old file gives it: 0 is none") != Ordering::Equal;
        self.planes.insert(f.id().to_string(), name.clone());
        let through = Feature::Plane(PlaneFeature::new(
            name.clone(),
            PlaneDefinition::ThreePoints { points },
            false,
        ));
        if !moved && !flip {
            return Ok(self.add(through));
        }
        if let Err(failure) = self.add(through) {
            return Ok(Err(failure));
        }
        let along = if flip { -offset } else { offset };
        let (distance, reverse) = side(along);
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

    /// An old `shell`: the solid hollowed, open at the faces named, as a Hollow.
    pub(super) fn shell(&mut self, f: &OldFeature<'_>) -> Step {
        if f.get("walls").and_then(Value::as_array).is_some_and(|w| !w.is_empty()) {
            return Err(unsupported("a shell with walls of their own thickness"));
        }
        let mut faces = Vec::new();
        for name in f.strings("faces") {
            faces.extend(self.faces(f, name)?);
        }
        let bodies = if faces.is_empty() { self.solids()? } else { Vec::new() };
        let side = if f.flag("outward") {
            HollowSide::Outside
        } else {
            HollowSide::Inside
        };
        let name = self.part.new_feature_name(Token::Hollow);
        let thickness = f.number("thickness", 0.0)?;
        Ok(self.add(Feature::Hollow(HollowFeature::new(
            name, faces, bodies, thickness, side,
        ))))
    }

    /// An old `moveFace`: the faces named moved along their normals, as a Move Face. The old distance is signed and
    /// `flip` negates it; the kernel's is its magnitude, and `flip` (into the material) where the two together point
    /// into it. An expression of the old distance drives the distance, composed as `-(…)` where the kernel's distance
    /// is the old one negated. An old distance of 0, which failed there, is translated as it is and moves nothing.
    pub(super) fn move_face(&mut self, f: &OldFeature<'_>) -> Step {
        let mut faces = Vec::new();
        for name in f.strings("faces") {
            faces.extend(self.faces(f, name)?);
        }
        if faces.is_empty() {
            return Err(TranslationError::Unresolved("a move face without faces".into()));
        }
        let values = self.part.variable_values();
        let along = f.driven_number("distance", 0.0, NumberKind::Length, values)?;
        let negates = f.flag("flip");
        let (_, flip) = side(if negates { -along.real() } else { along.real() });
        let distance = if flip == negates { along } else { along.negated(values)? };
        let name = self.part.new_feature_name(Token::MoveFace);
        let mut moved = Feature::MoveFace(MoveFaceFeature::new(name, faces, distance.real(), flip));
        moved.set_drivers(distance.driver(FeatureParameter::Distance).into_iter().collect());
        Ok(self.add(moved))
    }

    /// An old `lip`: a band of rim faces along a chain of edges raised or sunk, as a Lip. The kind is `groove` or a
    /// lip; the rim the faces named, or where none is named the faces the old feature took: per edge the one of its two
    /// faces that lies on a plane where exactly one does. Each edge by [`Builder::edge`]. The width and the height as
    /// they were, 0 where absent (which fails as it failed there), each driven by its expression; `propagate` absent
    /// is on.
    ///
    /// # Errors
    /// [`TranslationError::Unresolved`] for a reference that does not resolve; those of an expression without a value.
    pub(super) fn lip(&mut self, f: &OldFeature<'_>) -> Step {
        let kind = match f.text("kind") {
            Some("groove") => LipKind::Groove,
            _ => LipKind::Lip,
        };
        let mut rim: Vec<Reference> = Vec::new();
        for name in f.strings("faces") {
            rim.extend(self.faces(f, name)?);
        }
        let mut edges: Vec<Reference> = Vec::new();
        let mut planar: Vec<Name> = Vec::new();
        for old in f.edges("edges")? {
            let edge = self.edge_id(f, &old)?;
            let state = self.state();
            let faces: Vec<_> = state.world().edge(edge).faces().collect();
            let mut on_planes = faces.iter().filter(|face| matches!(face.surface(), Surface::Plane(_)));
            if let (Some(face), None) = (on_planes.next(), on_planes.next())
                && !planar.contains(face.name())
            {
                planar.push(face.name().clone());
            }
            edges.push(reference(state, state.name_of(Located::Edge(edge)))?);
        }
        if rim.is_empty() {
            let state = self.state();
            rim = planar
                .into_iter()
                .map(|name| reference(state, name))
                .collect::<Result<_, _>>()?;
        }
        let values = self.part.variable_values();
        let width = f.driven_number("width", 0.0, NumberKind::Length, values)?;
        let height = f.driven_number("height", 0.0, NumberKind::Length, values)?;
        let propagate = f.get("propagate").and_then(Value::as_bool).unwrap_or(true);
        let name = self.part.new_feature_name(Token::Lip);
        let mut lip = Feature::Lip(LipFeature::new(
            name,
            kind,
            rim,
            edges,
            width.real(),
            height.real(),
            propagate,
        ));
        let drivers = [
            height.driver(FeatureParameter::Height),
            width.driver(FeatureParameter::Width),
        ];
        lip.set_drivers(drivers.into_iter().flatten().collect());
        Ok(self.add(lip))
    }

    /// An old `draft`: faces tilted about a neutral plane, as Drafts.
    ///
    /// The old pull is the normal of the old plane, against it from a face (into the material) and the other way with
    /// `flip`; the kernel's is the same rule on its normal, which runs against the old one only for the old top plane,
    /// so that its `flip` is the old one, reversed there. The old angle α was relative to each face, the kernel's is
    /// absolute: a face whose outward normal leans by β towards the pull was drafted to β + α. The faces drafted to one
    /// angle ([`DraftGroup::takes`]) are one Draft without `propagate`, the groups in the order their first faces came,
    /// each angle as [`drafted_angle`] writes it; with `propagate` the faces are those chosen and their smooth closure.
    /// Where every β is 0 (within the linear resolution over the diagonal of its face) all faces are one group, and the
    /// Draft is the old feature as it was: the faces chosen, α, `propagate`. So is a draft the old regeneration refused
    /// for its angle (|α| outside (0, π/2)) or its neutral face (no plane), which the kernel refuses likewise.
    ///
    /// An expression of the old angle drives the angle of that one Draft, composed as `-(…)` where the Draft takes the
    /// old angle negated. The angle of a group of leaning faces is the old one plus a measured lean, which is no
    /// expression of the old angle.
    ///
    /// # Errors
    /// [`TranslationError::Unresolved`] for a draft without a neutral plane or without faces, or a reference that does
    /// not resolve; [`TranslationError::Unsupported`] for an angle whose expression has no value or no angle, an
    /// expression as the angle of leaning faces, or a face drafted along the pull or across it, which no Draft gives.
    pub(super) fn draft(&mut self, f: &OldFeature<'_>) -> Step {
        let plane = f
            .get("neutral")
            .filter(|plane| !plane.is_null())
            .ok_or_else(|| TranslationError::Unresolved("a draft without a neutral plane".into()))?;
        let (neutral, turned) = self.plane_choice(f, plane)?;
        let flip = f.flag("flip") != turned;
        let values = self.part.variable_values();
        let old = f.driven_number("angle", 0.0, NumberKind::Angle, values)?;
        let alpha = old.real();
        let propagate = f.flag("propagate");
        let pull = match ParameterError::check_draft_angle(alpha.abs()) {
            Ok(()) => self.draft_pull(&neutral, flip)?,
            Err(_) => None,
        };
        let state = self.state();
        let world = state.world();
        let mut chosen: Vec<FaceId> = Vec::new();
        for name in f.strings("faces") {
            for face in locate::faces_at(state, &f.face_points(name)?)? {
                if !chosen.contains(&face) {
                    chosen.push(face);
                }
            }
        }
        if chosen.is_empty() {
            return Err(TranslationError::Unresolved("a draft without faces".into()));
        }
        // Without a pull the draft is refused as it stands, which is the old feature as it was.
        let mut upright = true;
        let mut groups: Vec<DraftGroup> = Vec::new();
        if let Some(pull) = pull {
            let mut all = chosen.clone();
            if propagate {
                all.extend(world.smooth_closure(&chosen).reachable);
            }
            for face in all.iter().map(|&face| world.face(face)) {
                let lever = face.space_box().diagonal();
                let lean = FRAC_PI_2 - face.normal(face.inner_point()).angle(pull);
                upright &= classify(lean * lever, LINEAR_RESOLUTION) == Comparison::Within;
                let (angle, reversed) = drafted_angle(lean + alpha, lever)
                    .ok_or_else(|| unsupported("a face drafted along the pull or across it"))?;
                let name = face.name().clone();
                match groups.iter_mut().find(|group| group.takes(angle, reversed, lever)) {
                    Some(group) => {
                        group.lever = larger_exact(group.lever, lever, "two diagonals, the larger the lever");
                        group.faces.push(name);
                    }
                    None => groups.push(DraftGroup {
                        angle,
                        reversed,
                        lever,
                        faces: vec![name],
                    }),
                }
            }
        }
        // Per Draft its angle, the driver of it, whether it reverses the pull, its faces and whether it propagates.
        type Drafted = (f64, Option<(FeatureParameter, Expression)>, bool, Vec<Name>, bool);
        let drafts: Vec<Drafted> = if upright {
            let (_, reversed) = side(alpha);
            let angle = if reversed { old.negated(values)? } else { old };
            let faces = chosen.iter().map(|&face| world.face(face).name().clone()).collect();
            let driver = angle.driver(FeatureParameter::Draft);
            vec![(angle.real(), driver, flip != reversed, faces, propagate)]
        } else if old.driver(FeatureParameter::Draft).is_some() {
            return Err(unsupported("an expression as the angle of leaning faces"));
        } else {
            groups
                .into_iter()
                .map(|group| (group.angle, None, flip != group.reversed, group.faces, false))
                .collect()
        };
        for (angle, driver, flip, faces, propagate) in drafts {
            let faces = faces
                .into_iter()
                .map(|name| reference(self.state(), name))
                .collect::<Result<Vec<_>, _>>()?;
            let name = self.part.new_feature_name(Token::Draft);
            let mut draft = Feature::Draft(DraftFeature::new(name, neutral.clone(), faces, angle, flip, propagate));
            draft.set_drivers(driver.into_iter().collect());
            if let Err(failure) = self.add(draft) {
                return Ok(Err(failure));
            }
        }
        Ok(Ok(()))
    }

    /// The pull of a Draft about `neutral` with `flip` in the current state, as the kernel takes it: the normal of the
    /// plane, against it for a face (whose normal points out of the material), the other way with `flip`; none for a
    /// face that is no plane, which has no normal to take.
    ///
    /// # Errors
    /// [`TranslationError::Unresolved`] if the reference of the plane names no face and no construction plane.
    fn draft_pull(&self, neutral: &PlaneChoice, flip: bool) -> Result<Option<Vec3>, TranslationError> {
        let state = self.state();
        let (normal, on_face) = match neutral {
            PlaneChoice::Base(plane) => (plane.normal(), false),
            PlaneChoice::On(r) => match state.locate(r.name()) {
                Some(Located::Plane(p)) => (state.plane_at(p).frame.z(), false),
                Some(Located::Face(face)) => {
                    let face = state.world().face(face);
                    let Surface::Plane(_) = face.surface() else {
                        return Ok(None);
                    };
                    (face.normal(Vec2::ZERO), true)
                }
                _ => return Err(TranslationError::Unresolved(format!("no plane {}", r.name().to_text()))),
            },
        };
        Ok(Some(if on_face != flip { -normal } else { normal }))
    }

    /// The references to the old bodies `{"face", "at"}` (the body of the face at the point) or `{"surface"}` (the
    /// sheets of that key); none named: every body.
    fn old_bodies(&self, f: &OldFeature<'_>) -> Result<Vec<Reference>, TranslationError> {
        let list = f.get("bodies").and_then(Value::as_array).cloned().unwrap_or_default();
        if list.is_empty() {
            return self
                .body_names()
                .into_iter()
                .map(|n| reference(self.state(), n))
                .collect();
        }
        let mut out: Vec<Reference> = Vec::new();
        for b in &list {
            if let Some(key) = b.get("surface").and_then(Value::as_str) {
                out.extend(self.surface(key)?);
                continue;
            }
            let at = b
                .get("at")
                .and_then(vec3)
                .ok_or_else(|| TranslationError::Malformed("a body reference".into()))?;
            let body = locate::body_at(self.state(), at)?;
            let name = self.state().world().body(body).name().clone();
            if !out.iter().any(|r| r.name() == &name) {
                out.push(reference(self.state(), name)?);
            }
        }
        Ok(out)
    }

    /// The old keys of sheets among `bodies`: the keys whose sheets are all among them.
    pub(super) fn keys_of(&self, bodies: &[Reference]) -> Vec<String> {
        self.surfaces
            .iter()
            .filter(|(_, names)| !names.is_empty() && names.iter().all(|n| bodies.iter().any(|r| r.name() == n)))
            .map(|(k, _)| k.clone())
            .collect()
    }

    /// An old `moveBody` by a translation as a Transform, in place or as copies.
    pub(super) fn move_body(&mut self, f: &OldFeature<'_>) -> Step {
        let angle = f.number("angle", 0.0)?;
        let turned = compare_exact(angle, 0.0, "an angle as the old file gives it: 0 is no turn") != Ordering::Equal;
        if f.get("axis").is_some() && turned {
            return Err(unsupported("a move by a rotation"));
        }
        let bodies = self.old_bodies(f)?;
        let keys = self.keys_of(&bodies);
        let copy = f.flag("copy");
        let motion = Motion::Translate(Vec3::new(
            f.number("dx", 0.0)?,
            f.number("dy", 0.0)?,
            f.number("dz", 0.0)?,
        ));
        let name = self.part.new_feature_name(Token::Transform);
        let before = self.body_names();
        let result = self.add(Feature::Transform(TransformFeature::new(name, bodies, motion, copy)));
        if copy {
            // The copies of sheets are one sheet of the feature's own.
            let made: Vec<Name> = self
                .left(&before, &[])
                .into_iter()
                .filter(|n| {
                    self.body_named(n)
                        .is_some_and(|b| self.state().world().body(b).kind() == BodyKind::Sheet)
                })
                .collect();
            if !keys.is_empty() {
                self.surfaces.insert(f.id().to_string(), made);
            }
        }
        Ok(result)
    }

    /// The seed of an old mirror or pattern: its sheets by their keys as bodies, its other features as features.
    fn seed(&self, f: &OldFeature<'_>) -> Result<(Seed, Vec<String>), TranslationError> {
        let seeds = f.strings("seeds");
        let (sheets, features): (Vec<&str>, Vec<&str>) = seeds.iter().partition(|s| self.surfaces.contains_key(**s));
        match (sheets.is_empty(), features.is_empty()) {
            (false, true) => {
                let mut bodies = Vec::new();
                for key in &sheets {
                    bodies.extend(self.surface(key)?);
                }
                Ok((
                    Seed::Bodies {
                        bodies,
                        operation: ToolOperation::NewBody,
                    },
                    sheets.iter().map(|s| s.to_string()).collect(),
                ))
            }
            (true, false) => {
                let mut names = Vec::new();
                for id in features {
                    names.extend(
                        self.features
                            .get(id)
                            .cloned()
                            .ok_or_else(|| TranslationError::Unresolved(format!("no feature {id}")))?,
                    );
                }
                Ok((Seed::Features(names), Vec::new()))
            }
            (true, true) => Err(TranslationError::Unresolved("a mirror or pattern of nothing".into())),
            (false, false) => Err(unsupported("a seed of sheets and features together")),
        }
    }

    /// An old `mirror` of features or sheets in a plane as a Mirror; the images of sheets knit to them with `merge`
    /// (the default), a solid where that closes them.
    pub(super) fn mirror(&mut self, f: &OldFeature<'_>) -> Step {
        if f.flag("body") || f.get("bodies").and_then(Value::as_array).is_some_and(|b| !b.is_empty()) {
            return Err(unsupported("a mirror of bodies"));
        }
        let plane = f
            .get("plane")
            .ok_or_else(|| TranslationError::Malformed("the plane of a mirror".into()))?;
        let (plane, _) = self.plane_choice(f, plane)?;
        let (seed, keys) = self.seed(f)?;
        let on_image = f.located().and_then(|l| l.get("onImage")).and_then(Value::as_array);
        if on_image.is_some_and(|list| {
            list.iter()
                .any(|k| k.as_str().is_some_and(|k| keys.iter().any(|s| s == k)))
        }) {
            // The old mirror trims such a sheet again with the mirrored tool of the trim that made it.
            return Err(unsupported("a mirror of a sheet that lies on its own image"));
        }
        // The old mirror laid the image over a sheet on its own image where later features named faces of that
        // image (`imagesNamed`); such a sheet is refused above, and for every other seed the field changes nothing.
        f.unused(&["imagesNamed"]);
        let name = self.part.new_feature_name(Token::Mirror);
        let before = self.body_names();
        let seeds: Vec<Name> = keys.iter().flat_map(|k| self.surfaces[k].clone()).collect();
        if let Err(failure) = self.add(Feature::Mirror(MirrorFeature::new(name, plane, seed, false))) {
            return Ok(Err(failure));
        }
        if keys.is_empty() {
            // The old mirror merged the images of sheets and of the whole body only.
            f.unused(&["merge"]);
            return Ok(Ok(()));
        }
        let images = self.left(&before, &[]);
        let merge = f.get("merge").and_then(Value::as_bool) != Some(false);
        if !merge {
            for k in &keys {
                self.surfaces.remove(k);
            }
            let mut all = seeds;
            all.extend(images);
            self.surfaces.insert(f.id().to_string(), all);
            return Ok(Ok(()));
        }
        let mut sheets = seeds;
        sheets.extend(images);
        for k in &keys {
            self.surfaces.remove(k);
        }
        self.knit_closing(f.id(), sheets)
    }

    /// An old circular pattern `cpattern` about a base axis as a Circular Pattern.
    pub(super) fn circular_pattern(&mut self, f: &OldFeature<'_>) -> Step {
        let axis = self.axis(f.object("axis").as_ref())?;
        let count = f.driven_number("count", 1.0, NumberKind::Count, self.part.variable_values())?;
        let angle = f.number("angle", FULL_TURN_DEGREES)?.to_radians();
        let spacing = if f.get("equal").and_then(Value::as_bool) != Some(false) {
            AngularSpacing::Equal(angle)
        } else {
            AngularSpacing::Instance(angle)
        };
        let layout = PatternLayout::Circular {
            axis,
            flip: f.flag("reverse"),
            first: CircularDirection {
                spacing,
                count: count.count(),
                increment: 0.0,
            },
            second: None,
        };
        self.pattern(
            f,
            layout,
            Token::CircularPattern,
            count.driver(FeatureParameter::Count(OfTwo::First)),
        )
    }

    /// An old linear pattern `lpattern` along a base axis in one direction as a Linear Pattern.
    pub(super) fn linear_pattern(&mut self, f: &OldFeature<'_>) -> Step {
        if f.get("dir2").is_some() {
            return Err(unsupported("a linear pattern in two directions"));
        }
        // The count, spacing and side of a second direction the old pattern read only with that direction.
        f.unused(&["count2", "spacing2", "reverse2"]);
        let direction = self.axis(f.object("dir").as_ref())?;
        let count = f.driven_number("count", 1.0, NumberKind::Count, self.part.variable_values())?;
        let layout = PatternLayout::Linear {
            first: LinearDirection {
                direction,
                flip: f.flag("reverse"),
                spacing: f.number("spacing", 0.0)?,
                count: count.count(),
                up_to: None,
                increment: 0.0,
                vary_sketch: false,
            },
            second: None,
            seed_only: false,
        };
        self.pattern(
            f,
            layout,
            Token::LinearPattern,
            count.driver(FeatureParameter::Count(OfTwo::First)),
        )
    }

    /// Inserts the pattern of `layout` of the seed of `f`, its count following the expression of `count` where it has
    /// one; the copies of sheets are sheets of the feature's own.
    fn pattern(&mut self, f: &OldFeature<'_>, layout: PatternLayout, token: Token, count: Driver) -> Step {
        if !f.strings("skip").is_empty() {
            return Err(unsupported("a pattern with skipped instances"));
        }
        if f.get("bodies").and_then(Value::as_array).is_some_and(|b| !b.is_empty()) {
            return Err(unsupported("a pattern of bodies"));
        }
        let (seed, keys) = self.seed(f)?;
        let name = self.part.new_feature_name(token);
        let before = self.body_names();
        let mut pattern = Feature::Pattern(PatternFeature::new(name, layout, seed, Vec::new(), false));
        pattern.set_drivers(count.into_iter().collect());
        let result = self.add(pattern);
        if !keys.is_empty() {
            let made = self.left(&before, &[]);
            self.surfaces.insert(f.id().to_string(), made);
        }
        Ok(result)
    }

    /// The axis of an old reference `{"kind": "axis", "axis": "x" | "y" | "z"}`.
    fn axis(&self, value: Option<&Fields<'_>>) -> Result<AxisChoice, TranslationError> {
        let value = value.ok_or_else(|| TranslationError::Malformed("an axis".into()))?;
        match (value.text("kind"), value.text("axis")) {
            (Some("axis"), Some("x")) => Ok(AxisChoice::Base(BaseAxis::X)),
            (Some("axis"), Some("y")) => Ok(AxisChoice::Base(BaseAxis::Y)),
            (Some("axis"), Some("z")) => Ok(AxisChoice::Base(BaseAxis::Z)),
            (Some("axis"), axis) => Err(unsupported(format!("the world axis {axis:?}"))),
            (kind, _) => Err(unsupported(format!("an axis of the kind {kind:?}"))),
        }
    }

    /// An old `deleteBody` as a Delete Body; the mode `keep` (delete the others) is unsupported.
    pub(super) fn delete_body(&mut self, f: &OldFeature<'_>) -> Step {
        if f.text("mode") == Some("keep") {
            return Err(unsupported("a delete body that keeps the bodies named"));
        }
        let bodies = self.old_bodies(f)?;
        for key in self.keys_of(&bodies) {
            self.surfaces.remove(&key);
        }
        let name = self.part.new_feature_name(Token::DeleteBody);
        Ok(self.add(Feature::DeleteBody(DeleteBodyFeature::new(name, bodies))))
    }
}
