//! The translation of the old features of sheets: fills, deleted faces, knits, trims, cuts of solids at sheets,
//! thickening, planar and offset surfaces, extended surfaces.
//!
//! The side of a sheet (the front its normals point to) decides a trim, a thickening and an offset. The two kernels
//! need not orient a sheet alike, so the side is carried by the normals: the block `located` gives the old normal at
//! points of the sheet or the face, and where the face of this kernel there faces the other way, the side is turned.

use std::cmp::Ordering;

use pm_analysis::prelude::*;
use pm_face_algorithms::FaceAlgorithmsEdgeRef;
use pm_features::Located;
use pm_features::{
    BooleanFeature, BooleanSpec, CopyOf, CutWithSurfaceFeature, DeleteBodyFeature, DeleteFaceFeature, DeleteFaceOption,
    ExtendEnd, ExtendShape, ExtendSurfaceFeature, Fairing, Feature, FeatureFailure, KnitFeature, KnitResult,
    MeowBoundary, MeowNurbsFeature, MirrorFeature, Motion, OffsetSurfaceFeature, PlanarSurfaceFeature, PlaneChoice,
    Seed, ThickenFeature, ThickenSide, TransformFeature, TrimKeep, TrimSurfaceFeature, TrimTool,
};
use pm_geometric_algorithms::GeometricAlgorithmsSurface;
use pm_geometry::Continuity;
use pm_naming::{Name, Reference, Token};
use pm_numerics::{Comparison, LINEAR_RESOLUTION, Vec3, compare_exact, compare_with_tolerance};
use pm_operations::prelude::*;
use pm_operations::{KnitError, MAX_KNIT_TOLERANCE, MEOW_STRENGTH_DEFAULT};
use pm_oriented_geometry::prelude::*;
use pm_topology::{BodyId, BodyKind, Closedness, EdgeId, FaceId, VertexId};
use serde_json::Value;

use super::document::{OldFeature, fill_continuity};
use super::{Builder, Step, locate, reference, unsupported};
use crate::TranslationError;

/// How an old sheet faces against the sheet of this kernel at its points.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Facing {
    /// The normals point the same way.
    Same,
    /// The normals point opposite ways.
    Opposite,
}

/// A trim at a sheet as the kernel built it, for a mirror that does it again: the old mirror of a sheet that lies on
/// its own image trimmed that sheet again with the mirrored tool of the trim that made it.
///
/// Invariant: `trim` names a Trim Surface of the part, `tool` the features of the part that built its tool sheet,
/// `bodies` the bodies of that sheet as the trim took them. Established by [`Builder::trim_surface`].
#[derive(Clone, Debug)]
pub(super) struct Trimmed {
    /// The Trim Surface.
    trim: Name,
    /// The features of the old feature that made the tool sheet.
    tool: Vec<Name>,
    /// The bodies of the tool sheet.
    bodies: Vec<Name>,
}

/// Whether `failure` is a Knit that leaves boundary edges where a solid was asked for.
fn left_open(failure: &FeatureFailure) -> bool {
    matches!(
        &failure.error,
        pm_features::FeatureError::Operation(op)
            if matches!(&op.error, pm_features::OperationError::Knit(e) if matches!(**e, KnitError::NotClosed(_)))
    )
}

/// The old keys of sheets in the order they were made: a feature's own sheets `<id>`, `<id>.2`, `<id>.3` … after one
/// another, the features by their ids as numbers would order them (a shorter id first, then by its text), as the old
/// Delete Face ordered its sheets.
pub(super) fn creation_order(a: &str, b: &str) -> Ordering {
    let split = |key: &str| match key.split_once('.') {
        Some((id, k)) => (id.len(), id.to_string(), k.parse::<usize>().unwrap_or(0)),
        None => (key.len(), key.to_string(), 1),
    };
    split(a).cmp(&split(b))
}

/// The positions of the old Delete Faces of `features` that took one sheet's faces at a time (`oneBody`), as the old
/// regeneration marked them before it ran a part from before: those whose faces a later Delete Face names again, a
/// shorter list all of whose names it has. The old Delete Face deleted on one sheet then and left the faces of the
/// others to the later one; the whole list decides, also beyond a rollback.
///
/// # Cost
/// O(n² · f²) for n Delete Faces of f faces each.
pub(super) fn one_body(features: &[Value]) -> Vec<usize> {
    let lists: Vec<Option<Vec<&str>>> = features
        .iter()
        .map(|f| {
            (f.get("type").and_then(Value::as_str) == Some("deleteFace")).then(|| {
                f.get("faces")
                    .and_then(Value::as_array)
                    .into_iter()
                    .flatten()
                    .filter_map(Value::as_str)
                    .collect()
            })
        })
        .collect();
    (0..features.len())
        .filter(|&i| {
            lists[i].as_ref().is_some_and(|mine| {
                lists[i + 1..].iter().flatten().any(|later| {
                    !later.is_empty() && later.len() < mine.len() && later.iter().all(|r| mine.contains(r))
                })
            })
        })
        .collect()
}

impl Builder {
    /// How the faces of this kernel at the points `located` (each with its old normal) of old faces that the features
    /// `makers` made ([`locate::face_at`]) face against the old ones.
    ///
    /// # Errors
    /// [`TranslationError::Unresolved`] if a point names no face, or the faces face both ways.
    fn facing(&self, located: &[(Vec3, Vec3)], makers: &[Name]) -> Result<Facing, TranslationError> {
        self.facing_by(located, |state, at| locate::face_at(state, at, makers))
    }

    /// How the sheets `sheets` face against the old sheet whose points and normals `located` gives, compared at the
    /// face of the sheets nearest to each point. The sheets are those the key of the old sheet became, so a point only
    /// tells where to compare, not which face is meant, and it may lie off the sheets by what the two kernels build
    /// differently, the surface of a fill.
    ///
    /// # Errors
    /// [`TranslationError::Unresolved`] if a sheet is not there, a normal stands across the old one, or the faces face
    /// both ways.
    fn sheet_facing(&self, sheets: &[Reference], located: &[(Vec3, Vec3)]) -> Result<Facing, TranslationError> {
        let bodies = sheets
            .iter()
            .map(|r| {
                self.body_named(r.name())
                    .ok_or_else(|| TranslationError::Unresolved(format!("no sheet {}", r.name().to_text())))
            })
            .collect::<Result<Vec<_>, _>>()?;
        self.facing_by(located, |state, at| locate::nearest_face(state, &bodies, at))
    }

    /// How the faces `face_of` gives at the points `located` (each with its old normal) face against the old ones.
    ///
    /// # Errors
    /// Those of `face_of`; [`TranslationError::Unresolved`] if a normal stands across the old one or the faces face
    /// both ways.
    fn facing_by(
        &self,
        located: &[(Vec3, Vec3)],
        face_of: impl Fn(&pm_features::State, Vec3) -> Result<FaceId, TranslationError>,
    ) -> Result<Facing, TranslationError> {
        let state = self.state();
        let mut found: Option<Facing> = None;
        for &(at, old) in located {
            let face = state.world().face(face_of(state, at)?);
            let (uv, _) = face.surface().project(at, face.uv_box());
            let facing = match compare_with_tolerance(face.normal(uv).dot(old), 0.0, LINEAR_RESOLUTION) {
                Comparison::Greater => Facing::Same,
                Comparison::Less => Facing::Opposite,
                Comparison::Within => {
                    return Err(TranslationError::Unresolved(format!(
                        "a normal across the old one at {at:?}"
                    )));
                }
            };
            match found {
                Some(f) if f != facing => {
                    return Err(TranslationError::Unresolved(
                        "a sheet that faces both ways against the old one".into(),
                    ));
                }
                _ => found = Some(facing),
            }
        }
        found.ok_or_else(|| TranslationError::Unresolved("a sheet without located points".into()))
    }

    /// Unites every solid of `made` with the solids it touches, as the old solid takes every solid it gains. These
    /// unions are the only Booleans of a translation.
    pub(super) fn join_solids(&mut self, made: &[Name]) -> Result<(), FeatureFailure> {
        for name in made {
            let state = self.state();
            let Some(body) = self.body_named(name) else {
                continue;
            };
            if state.world().body(body).kind() != BodyKind::Solid {
                continue;
            }
            let touched: Vec<Name> = state
                .bodies()
                .iter()
                .copied()
                .filter(|&b| b != body && state.world().body(b).kind() == BodyKind::Solid)
                .filter(|&b| state.world().bodies_touch(body, b))
                .map(|b| state.world().body(b).name().clone())
                .collect();
            if touched.is_empty() {
                continue;
            }
            let mut bodies = vec![name.clone()];
            bodies.extend(touched);
            let Ok(refs) = bodies
                .into_iter()
                .map(|n| reference(self.state(), n))
                .collect::<Result<Vec<_>, _>>()
            else {
                continue;
            };
            let union = self.part.new_feature_name(Token::Boolean);
            self.add(Feature::Boolean(BooleanFeature::new(union, BooleanSpec::Unite(refs))))?;
        }
        Ok(())
    }

    /// Knits `sheets` as an old knit joined its sheets: where their boundary edges lie on each other, the rest kept
    /// as pieces of its one body, which are bodies of their own here. Each group of the sheets that hang together
    /// through boundary edges they share ([`OperationsWorld::knit_survey`], within `tolerance` where it is given)
    /// becomes one Knit with `result` and `tolerance`, the groups and their sheets in the order of `sheets`. Where
    /// `result` is a sheet, a group of one sheet stays as it is, and so does a group two of whose sheets cross or lie
    /// on each other in a face: the old knit joined them along their edges into a sheet that crossed itself, which no
    /// body of this kernel is, so its sheets stay the pieces of the old sheet. Where `result` is a solid, a group of
    /// one sheet is knit alone (a closed sheet becomes the solid, an open one fails as the old knit failed), and a
    /// group whose sheets cross fails as crossing. Sheets the kernel cannot group (a body that is no sheet, a failure
    /// of the table of the arrangement) are one group, whose Knit fails with that error.
    ///
    /// # Returns
    /// The names of the bodies the sheets became, or the failure of a Knit, which ends the part.
    ///
    /// # Errors
    /// [`TranslationError::Unresolved`] for a sheet that is not in the state.
    fn knit_groups(
        &mut self,
        sheets: &[Name],
        result: KnitResult,
        tolerance: Option<f64>,
    ) -> Result<Result<Vec<Name>, FeatureFailure>, TranslationError> {
        let bodies = sheets
            .iter()
            .map(|n| {
                self.body_named(n)
                    .ok_or_else(|| TranslationError::Unresolved(format!("no sheet {}", n.to_text())))
            })
            .collect::<Result<Vec<BodyId>, _>>()?;
        let world = self.state().world();
        let all_sheets = bodies.iter().all(|&b| world.body(b).kind() == BodyKind::Sheet);
        // Per group its sheets and whether two of them cross.
        let groups: Vec<(Vec<BodyId>, bool)> = match all_sheets.then(|| world.knit_survey(&bodies, tolerance)) {
            Some(Ok(survey)) => {
                let sheet_of = |face: FaceId| {
                    bodies
                        .iter()
                        .copied()
                        .find(|&b| world.body(b).faces().any(|f| f.id() == face))
                };
                let crossing: Vec<(Option<BodyId>, Option<BodyId>)> = survey
                    .crossings
                    .iter()
                    .map(|&(a, b)| (sheet_of(a), sheet_of(b)))
                    .collect();
                survey
                    .groups
                    .into_iter()
                    .map(|group| {
                        let inside = |sheet: Option<BodyId>| sheet.is_some_and(|s| group.contains(&s));
                        let crosses = crossing.iter().any(|&(a, b)| inside(a) && inside(b));
                        (group, crosses)
                    })
                    .collect()
            }
            _ => vec![(bodies.clone(), false)],
        };
        let groups: Vec<(Vec<Name>, bool)> = groups
            .iter()
            .map(|(group, crosses)| (group.iter().map(|&b| world.body(b).name().clone()).collect(), *crosses))
            .collect();
        let before = self.body_names();
        for (group, crosses) in groups {
            if (group.len() == 1 || crosses) && result == KnitResult::Sheet {
                continue;
            }
            let refs = group
                .iter()
                .map(|n| reference(self.state(), n.clone()))
                .collect::<Result<Vec<_>, _>>()?;
            let name = self.part.new_feature_name(Token::Knit);
            let knit = KnitFeature::new(name, refs, result).with_tolerance(tolerance);
            if let Err(failure) = self.add(Feature::Knit(knit)) {
                return Ok(Err(failure));
            }
        }
        Ok(Ok(self.left(&before, sheets)))
    }

    /// Knits `sheets` as the old fills, mirrors and deleted faces joined their sheets ([`Builder::knit_groups`]): into
    /// sheets, and into solids where every sheet that leaves is closed. The sheets are the old sheet `key`; the solids
    /// join the solid.
    pub(super) fn knit_closing(&mut self, key: &str, sheets: Vec<Name>) -> Step {
        let first = self.part.features().len();
        let made = match self.knit_groups(&sheets, KnitResult::Sheet, None)? {
            Ok(made) => made,
            Err(failure) => return Ok(Err(failure)),
        };
        let closed = !made.is_empty()
            && made.iter().all(|n| {
                self.body_named(n).is_some_and(|b| {
                    self.state()
                        .world()
                        .body(b)
                        .shells()
                        .all(|s| s.closedness() == Closedness::Closed)
                })
            });
        if !closed {
            self.surfaces.insert(key.to_string(), made);
            return Ok(Ok(()));
        }
        while self.part.features().len() > first {
            self.part.remove(self.part.features().len() - 1);
        }
        match self.knit_groups(&sheets, KnitResult::Solid, None)? {
            Ok(made) => Ok(self.join_solids(&made)),
            Err(failure) => Ok(Err(failure)),
        }
    }

    /// The guides of an old fill (`guides`: curves of sketches and edges) and their strength (`guideStrength`, by
    /// default the strength of meowNURBS, which is the old default). The old fill drew only meowNURBS toward its
    /// guides: of a fill by the thin plate they are judged and change nothing.
    fn guides(&self, f: &OldFeature<'_>, fairing: Fairing) -> Result<(Vec<Reference>, f64), TranslationError> {
        if fairing == Fairing::ThinPlate {
            f.unused(&["guides", "guideStrength"]);
            return Ok((Vec::new(), MEOW_STRENGTH_DEFAULT));
        }
        let mut guides = Vec::new();
        for g in f.list("guides") {
            guides.push(self.curve(f, &g)?);
        }
        Ok((guides, f.number("guideStrength", MEOW_STRENGTH_DEFAULT)?))
    }

    /// The continuity of the old feature `f` as a whole: `continuity`, G0 where it gives none or the continuity of
    /// the context ([`fill_continuity`]).
    fn feature_continuity(f: &OldFeature<'_>) -> Result<Continuity, TranslationError> {
        Ok(f.text("continuity")
            .map(fill_continuity)
            .transpose()?
            .flatten()
            .unwrap_or(Continuity::G0))
    }

    /// The fairing of an old fill or of the fills of an old Delete Face (`fairing`, and `tension`, which the old fill
    /// read for the minimum variation only): the thin plate, which the old fill took where the file names none or
    /// names `plate`, is the thin plate of the kernel, and meowNURBS meowNURBS. The minimum curvature and the minimum
    /// variation, of which the kernel builds neither, are translated as meowNURBS, as before: they are the old thin
    /// plate but for the energy of a height field (not decided).
    ///
    /// # Errors
    /// [`TranslationError::Unsupported`] for a fairing the old fill did not know.
    fn fairing(f: &OldFeature<'_>) -> Result<Fairing, TranslationError> {
        f.unused(&["tension"]);
        match f.text("fairing") {
            None | Some("plate") => Ok(Fairing::ThinPlate),
            Some("meowNURBS" | "curvature" | "variation") => Ok(Fairing::MeowNurbs),
            Some(other) => Err(unsupported(format!("the fairing {other}"))),
        }
    }

    /// An old `fill` as a meowNURBS through its edges (each with its continuity, else the feature's) and curves of
    /// sketches (G0), faired as the old one, drawn toward its guides by meowNURBS; with `merge`, knit to the sheets its
    /// edges lie on.
    pub(super) fn fill(&mut self, f: &OldFeature<'_>) -> Step {
        let fairing = Builder::fairing(f)?;
        let default = Builder::feature_continuity(f)?;
        let mut boundary = Vec::new();
        let mut bordered: Vec<Name> = Vec::new();
        for entry in f.list("edges") {
            let piece = self.curve(f, &entry)?;
            let is_curve = matches!(entry.text("kind"), Some("sketchCurve" | "curve"));
            let continuity = match entry.text("continuity") {
                _ if is_curve => Continuity::G0,
                Some(c) => fill_continuity(c)?.unwrap_or(default),
                None => default,
            };
            if !is_curve && let Some(Located::Edge(e)) = self.state().locate(piece.name()) {
                for face in self.state().world().edge(e).faces() {
                    let body = face.body();
                    if body.kind() == BodyKind::Sheet && !bordered.contains(body.name()) {
                        bordered.push(body.name().clone());
                    }
                }
            }
            boundary.push(MeowBoundary { piece, continuity });
        }
        if boundary.is_empty() {
            return Err(TranslationError::Unresolved("a fill without edges".into()));
        }
        let (guides, strength) = self.guides(f, fairing)?;
        let name = self.part.new_feature_name(Token::MeowNurbs);
        let before = self.body_names();
        let fill = MeowNurbsFeature::new(name, boundary, guides, strength).with_fairing(fairing);
        if let Err(failure) = self.add(Feature::MeowNurbs(fill)) {
            return Ok(Err(failure));
        }
        let fill = self.left(&before, &[]);
        if !f.flag("merge") || bordered.is_empty() {
            self.surfaces.insert(f.id().to_string(), fill);
            return Ok(Ok(()));
        }
        let refs: Vec<Reference> = bordered
            .iter()
            .map(|n| reference(self.state(), n.clone()))
            .collect::<Result<_, _>>()?;
        for key in self.keys_of(&refs) {
            self.surfaces.remove(&key);
        }
        let mut sheets = bordered;
        sheets.extend(fill);
        self.knit_closing(f.id(), sheets)
    }

    /// The faces an old `deleteFace` deletes: those of its names on the solids, else on the sheets; with `oneBody`
    /// ([`one_body`]) those on the one sheet whose old key was made last of the sheets they lie on, as the old Delete
    /// Face of a part from before took them ([`creation_order`]).
    fn deleted_faces(&self, f: &OldFeature<'_>) -> Result<Vec<FaceId>, TranslationError> {
        let state = self.state();
        let mut faces = Vec::new();
        for name in f.strings("faces") {
            for face in self.face_ids(f, name)? {
                if !faces.contains(&face) {
                    faces.push(face);
                }
            }
        }
        let on_solid: Vec<FaceId> = faces
            .iter()
            .copied()
            .filter(|&x| state.world().face(x).body().kind() == BodyKind::Solid)
            .collect();
        if !on_solid.is_empty() {
            // The old Delete Face took the solid alone where it had any of the faces, whatever `oneBody` says.
            f.unused(&["oneBody"]);
            return Ok(on_solid);
        }
        if !f.flag("oneBody") {
            return Ok(faces);
        }
        // The latest old key of the sheet of a face: the keys of the old sheets it is, the one made last.
        let latest_key = |face: FaceId| {
            let body = state.world().face(face).body().name().clone();
            self.surfaces
                .iter()
                .filter(|(_, names)| names.contains(&body))
                .map(|(key, _)| key.as_str())
                .max_by(|a, b| creation_order(a, b))
        };
        let Some(last) = faces
            .iter()
            .filter_map(|&x| latest_key(x))
            .max_by(|a, b| creation_order(a, b))
        else {
            return Ok(faces);
        };
        let body_of = |face: FaceId| state.world().face(face).body().id();
        let kept = faces
            .iter()
            .copied()
            .find(|&x| latest_key(x) == Some(last))
            .map(body_of)
            .expect("the latest key is one of the faces'");
        Ok(faces.into_iter().filter(|&x| body_of(x) == kept).collect())
    }

    /// An old `deleteFace`: Delete Face with the mode `delete`, "Delete and Patch" with `patch`; with `fill` the holes
    /// filled and knit back ([`Builder::delete_and_fill`]). The sheets it leaves get the keys the old one numbered
    /// its sheets by ([`Builder::number_sheets`]).
    pub(super) fn delete_face(&mut self, f: &OldFeature<'_>) -> Step {
        let faces = self.deleted_faces(f)?;
        if faces.is_empty() {
            return Err(TranslationError::Unresolved("a delete face without faces".into()));
        }
        let state = self.state();
        let mut touched: Vec<Name> = Vec::new();
        for &face in &faces {
            let body = state.world().face(face).body().name().clone();
            if !touched.contains(&body) {
                touched.push(body);
            }
        }
        // An old key is one old sheet, and the old Delete Face left the rest of every sheet it deleted from: its
        // bodies here that keep all their faces belong to that rest as well.
        let mut targets = touched.clone();
        for names in self.surfaces.values() {
            if names.iter().any(|n| touched.contains(n)) {
                for name in names {
                    if !targets.contains(name) {
                        targets.push(name.clone());
                    }
                }
            }
        }
        let target_refs: Vec<Reference> = targets
            .iter()
            .map(|n| reference(state, n.clone()))
            .collect::<Result<_, _>>()?;
        let solid = state.world().face(faces[0]).body().kind() == BodyKind::Solid;
        let keys = self.keys_of(&target_refs);
        let refs: Vec<Reference> = faces
            .iter()
            .map(|&x| reference(state, state.world().face(x).name().clone()))
            .collect::<Result<_, _>>()?;
        let mode = f.text("mode").unwrap_or("delete");
        let option = match mode {
            "delete" | "fill" => DeleteFaceOption::Delete,
            "patch" => DeleteFaceOption::Patch,
            other => return Err(unsupported(format!("a delete face of the mode {other}"))),
        };
        if mode == "fill" {
            return self.delete_and_fill(f, &faces, refs, targets, keys, solid);
        }
        // How the old feature filled the holes, which it read in the mode `fill` only.
        f.unused(&["continuity", "edges", "fairing", "tension", "guides", "guideStrength"]);
        let name = self.part.new_feature_name(Token::DeleteFace);
        let before = self.body_names();
        let result = self.add(Feature::DeleteFace(DeleteFaceFeature::new(name, refs, option)));
        for key in &keys {
            self.surfaces.remove(key);
        }
        let rest: Vec<Name> = self
            .left(&before, &targets)
            .into_iter()
            .filter(|n| {
                self.body_named(n)
                    .is_some_and(|b| self.state().world().body(b).kind() == BodyKind::Sheet)
            })
            .collect();
        if !rest.is_empty() {
            self.number_sheets(f.id(), rest);
        }
        Ok(result)
    }

    /// An old `deleteFace` of the mode `fill`: the faces deleted, each hole they leave filled by a meowNURBS, and the
    /// rest knit with the fills: a solid where the body was one. The two holes of one region of deleted faces are one
    /// band through both where they border different pieces of the rest; where they border one piece, a patch each,
    /// unless a patch fails or the patches cross each other or the rest (the knit would meet them in the interior of a
    /// face, [`OperationsWorld::knit_survey`]), then the band, as the old Delete Face filled them.
    fn delete_and_fill(
        &mut self,
        f: &OldFeature<'_>,
        faces: &[FaceId],
        refs: Vec<Reference>,
        targets: Vec<Name>,
        keys: Vec<String>,
        solid: bool,
    ) -> Step {
        let regions = deleted_regions(self.state(), faces);
        let was_open = open_middles(self.state(), &targets);
        let name = self.part.new_feature_name(Token::DeleteFace);
        let before = self.body_names();
        if let Err(failure) = self.add(Feature::DeleteFace(DeleteFaceFeature::new(
            name,
            refs,
            DeleteFaceOption::Delete,
        ))) {
            return Ok(Err(failure));
        }
        for key in &keys {
            self.surfaces.remove(key);
        }
        let rest = self.left(&before, &targets);
        let holes = holes(self.state(), &rest, &was_open);
        if holes.is_empty() {
            return Err(TranslationError::Unresolved(
                "a delete and fill that leaves no hole".into(),
            ));
        }
        let state = self.state();
        let hole_region: Vec<Option<usize>> = holes
            .iter()
            .map(|h| {
                let m = state.world().edge(h[0]).middle();
                regions
                    .iter()
                    .position(|r| r.iter().any(|q| q.coincides(m, LINEAR_RESOLUTION)))
            })
            .collect();
        let piece = |h: &[EdgeId]| {
            let face = state
                .world()
                .edge(h[0])
                .faces()
                .next()
                .expect("a hole edge bounds a face");
            face.shell().id()
        };
        // The fills: per group of holes the holes it fills.
        let mut groups: Vec<(Vec<usize>, bool)> = Vec::new();
        let mut done = vec![false; holes.len()];
        for i in 0..holes.len() {
            if done[i] {
                continue;
            }
            let same: Vec<usize> = match hole_region[i] {
                Some(r) => (0..holes.len()).filter(|&j| hole_region[j] == Some(r)).collect(),
                None => vec![i],
            };
            if let [a, b] = same.as_slice() {
                // A band where the holes border different pieces of the rest; else a patch each, a band only where
                // the patches fail or cross.
                let band = piece(&holes[*a]) != piece(&holes[*b]);
                groups.push((vec![*a, *b], band));
                done[*a] = true;
                done[*b] = true;
            } else {
                groups.push((vec![i], true));
                done[i] = true;
            }
        }
        let fairing = Builder::fairing(f)?;
        let default = Builder::feature_continuity(f)?;
        let spec = f.edges("edges")?;
        let (guides, strength) = self.guides(f, fairing)?;
        let continuity_of = |state: &pm_features::State, e: EdgeId| -> Continuity {
            let reach = locate::reach(state);
            spec.iter()
                .filter(|s| s.continuity.is_some())
                .find(|s| {
                    let (_, d) = state.world().edge(e).project(s.at);
                    matches!(
                        compare_with_tolerance(d, reach, LINEAR_RESOLUTION),
                        Comparison::Less | Comparison::Within
                    )
                })
                .and_then(|s| s.continuity)
                .unwrap_or(default)
        };
        let mut fills: Vec<Name> = Vec::new();
        for (members, band) in groups {
            let together: Vec<Vec<usize>> = if band || members.len() == 1 {
                vec![members.clone()]
            } else {
                members.iter().map(|&m| vec![m]).collect()
            };
            let at = self.part.features().len();
            let mut made = Vec::new();
            let mut failed = None;
            for hs in &together {
                let state = self.state();
                let boundary = hs
                    .iter()
                    .flat_map(|&h| holes[h].iter().copied())
                    .map(|e| {
                        Ok(MeowBoundary {
                            piece: reference(state, state.name_of(Located::Edge(e)))?,
                            continuity: continuity_of(state, e),
                        })
                    })
                    .collect::<Result<Vec<_>, TranslationError>>()?;
                let name = self.part.new_feature_name(Token::MeowNurbs);
                let before = self.body_names();
                let feature = MeowNurbsFeature::new(name, boundary, guides.clone(), strength).with_fairing(fairing);
                if let Err(failure) = self.add(Feature::MeowNurbs(feature)) {
                    failed = Some(failure);
                    break;
                }
                made.extend(self.left(&before, &[]));
            }
            if let Some(failure) = &failed
                && together.len() == 1
            {
                return Ok(Err(failure.clone()));
            }
            if failed.is_some() || (together.len() > 1 && self.cross(&rest, &made)) {
                // The patches fail or cross: the band through both holes instead.
                while self.part.features().len() > at {
                    self.part.remove(self.part.features().len() - 1);
                }
                let state = self.state();
                let boundary = members
                    .iter()
                    .flat_map(|&h| holes[h].iter().copied())
                    .map(|e| {
                        Ok(MeowBoundary {
                            piece: reference(state, state.name_of(Located::Edge(e)))?,
                            continuity: continuity_of(state, e),
                        })
                    })
                    .collect::<Result<Vec<_>, TranslationError>>()?;
                let name = self.part.new_feature_name(Token::MeowNurbs);
                let before = self.body_names();
                let feature = MeowNurbsFeature::new(name, boundary, guides.clone(), strength).with_fairing(fairing);
                if let Err(failure) = self.add(Feature::MeowNurbs(feature)) {
                    return Ok(Err(failure));
                }
                made = self.left(&before, &[]);
            }
            fills.extend(made);
        }
        let mut sheets: Vec<Name> = rest.into_iter().filter(|n| self.body_named(n).is_some()).collect();
        sheets.extend(fills);
        if !solid {
            let step = self.knit_closing(f.id(), sheets);
            if let Some(made) = self.surfaces.get(f.id()).cloned() {
                self.number_sheets(f.id(), made);
            }
            return step;
        }
        Ok(self.knit_groups(&sheets, KnitResult::Solid, None)?.map(|_| ()))
    }

    /// Whether the sheets `fills` cross each other or the sheets `rest` (those of them that are in the state): a knit of
    /// them all would meet two faces in the interior of one ([`OperationsWorld::knit_survey`]). Sheets the kernel
    /// cannot survey (a failure of the table of the arrangement) count as not crossing; their Knit fails with that
    /// error.
    fn cross(&self, rest: &[Name], fills: &[Name]) -> bool {
        let bodies: Vec<BodyId> = rest.iter().chain(fills).filter_map(|n| self.body_named(n)).collect();
        let world = self.state().world();
        bodies.iter().all(|&b| world.body(b).kind() == BodyKind::Sheet)
            && world
                .knit_survey(&bodies, None)
                .is_ok_and(|survey| !survey.crossings.is_empty())
    }

    /// An old `knit` of sheets by their keys as Knits of the sheets that hang together ([`Builder::knit_groups`]),
    /// solids with `solid`, with the `tolerance` of the old knit as theirs; the solids join the solid. The old knit
    /// took a tolerance of 0 for none.
    pub(super) fn knit(&mut self, f: &OldFeature<'_>) -> Step {
        // The old knit joined within its `tolerance`, at least within that of its edges; 0 asked for no more.
        let tolerance = Some(f.number("tolerance", 0.0)?).filter(|&t| {
            compare_exact(t, 0.0, "a tolerance of the file, of which 0 is the old default") != Ordering::Equal
        });
        let keys = f.strings("surfaces");
        let mut sheets = Vec::new();
        for key in &keys {
            if let Some(names) = self.surfaces.get(*key) {
                sheets.extend(names.iter().cloned());
            }
        }
        if sheets.is_empty() {
            return Err(TranslationError::Unresolved("a knit of no surface".into()));
        }
        let result = if f.flag("solid") {
            KnitResult::Solid
        } else {
            KnitResult::Sheet
        };
        let at = self.part.features().len();
        let made = match self.knit_groups(&sheets, result, tolerance)? {
            Ok(made) => made,
            // A solid asked for without a tolerance of its own that stays open: the old knit knit it again at its
            // automatic gap of a micrometre (a sliver below it being no opening anyone drew) and kept that where it
            // closed. The Knit of this kernel takes a tolerance up to its largest, a little below that gap, which the
            // translation asks for.
            Err(failure) if tolerance.is_none() && result == KnitResult::Solid && left_open(&failure) => {
                while self.part.features().len() > at {
                    self.part.remove(self.part.features().len() - 1);
                }
                match self.knit_groups(&sheets, result, Some(MAX_KNIT_TOLERANCE))? {
                    Ok(made) => made,
                    Err(_) => return Ok(Err(failure)),
                }
            }
            Err(failure) => return Ok(Err(failure)),
        };
        for key in &keys {
            self.surfaces.remove(*key);
        }
        match result {
            KnitResult::Solid => Ok(self.join_solids(&made)),
            KnitResult::Sheet => {
                self.surfaces.insert(f.id().to_string(), made);
                Ok(Ok(()))
            }
        }
    }

    /// An old `trimSurface`: the sheets of its keys (`surfaces`, or `surface` in old files) trimmed at the sheet
    /// `toolSurface`, else at the `plane`, as a Trim Surface that keeps the pieces on the side the old tool faces (the
    /// other with `flip`); with `mutual` and a tool sheet both sheets trimmed at each other ([`Builder::trim_mutual`]).
    /// With `deleteTool` a tool sheet is deleted after the trim; a plane is no body, and the old regeneration only took
    /// it from later references, which then failed there. `flipTool` concerns the tool of a mutual trim only, and a
    /// `plane` beside a tool sheet is not used, as in the old regeneration. A trim at a tool sheet that is not mutual
    /// is recorded for a mirror that does it again ([`Builder::mirror_on_image`]).
    ///
    /// # Errors
    /// [`TranslationError::Unresolved`] for a key without sheets, a trim without a tool or a side that is not read;
    /// those of [`Builder::plane_choice`] and [`Builder::trim_mutual`].
    pub(super) fn trim_surface(&mut self, f: &OldFeature<'_>) -> Step {
        let keys = trimmed_keys(f);
        let (flip, flip_tool, mutual, delete_tool) = (
            f.flag("flip"),
            f.flag("flipTool"),
            f.flag("mutual"),
            f.flag("deleteTool"),
        );
        let tool_surface = f.text("toolSurface");
        if tool_surface.is_some() {
            // A plane the old trim read only without a tool surface.
            f.unused(&["plane"]);
        }
        let (tool, facing, tool_key) = match tool_surface {
            Some(tool_key) if mutual => return self.trim_mutual(f, &keys, tool_key, flip, flip_tool),
            Some(tool_key) => {
                let tools = self.surface(tool_key)?;
                let facing = self.sheet_facing(&tools, &f.sheet_normals(tool_key)?)?;
                (TrimTool::Bodies(tools), facing, Some(tool_key))
            }
            None => {
                let plane = f
                    .get("plane")
                    .ok_or_else(|| TranslationError::Unresolved("a trim without a tool".into()))?;
                let (choice, turned) = self.plane_choice(f, plane)?;
                let facing = if turned { Facing::Opposite } else { Facing::Same };
                (TrimTool::Plane(choice), facing, None)
            }
        };
        let mut targets = Vec::new();
        for key in &keys {
            targets.extend(self.surface(key)?);
        }
        let target_names: Vec<Name> = targets.iter().map(|r| r.name().clone()).collect();
        let tool_bodies = match &tool {
            TrimTool::Bodies(b) => b.clone(),
            TrimTool::Plane(_) => Vec::new(),
        };
        let name = self.part.new_feature_name(Token::TrimSurface);
        let before = self.body_names();
        let trim = TrimSurfaceFeature::new(name.clone(), targets, tool, kept_side(flip, facing));
        if let Err(failure) = self.add(Feature::TrimSurface(trim)) {
            return Ok(Err(failure));
        }
        for key in &keys {
            self.surfaces.remove(*key);
        }
        let made = self.left(&before, &target_names);
        self.surfaces.insert(f.id().to_string(), made);
        if let Some(key) = tool_key {
            let trimmed = Trimmed {
                trim: name,
                tool: self.features.get(key).cloned().unwrap_or_default(),
                bodies: tool_bodies.iter().map(|r| r.name().clone()).collect(),
            };
            self.trims.insert(f.id().to_string(), trimmed);
        }
        if let (true, Some(key)) = (delete_tool, tool_key) {
            self.surfaces.remove(key);
            let name = self.part.new_feature_name(Token::DeleteBody);
            return Ok(self.add(Feature::DeleteBody(DeleteBodyFeature::new(name, tool_bodies))));
        }
        Ok(Ok(()))
    }

    /// An old mutual trim of the sheet `key` and the tool sheet `tool_key`: each keeps its pieces on the side of the
    /// other that its flag names (the target the side the tool faces, the other with `flip`; the tool the side the
    /// target faces, the other with `flip_tool`), and the two are joined into one sheet. As features of the kernel: a
    /// copy of the target in place (Transform), Trim Surface of the target at the tool, Trim Surface of the tool at the
    /// copy, Delete Body of the copy, and a Knit of both into a sheet. Where one sheet does not divide the other, the
    /// old trim left that one whole and joined the two where they met; here its Trim Surface fails, since a Knit does
    /// not join a rim that ends inside a face.
    ///
    /// # Errors
    /// [`TranslationError::Unsupported`] for several sheets to trim, which the old regeneration refused as well;
    /// [`TranslationError::Unresolved`] for a key without sheets or a side that is not read.
    fn trim_mutual(&mut self, f: &OldFeature<'_>, keys: &[&str], tool_key: &str, flip: bool, flip_tool: bool) -> Step {
        let [key] = keys else {
            return Err(unsupported("a mutual trim of several surfaces"));
        };
        let targets = self.surface(key)?;
        let tools = self.surface(tool_key)?;
        let target_facing = self.sheet_facing(&targets, &f.sheet_normals(key)?)?;
        let tool_facing = self.sheet_facing(&tools, &f.sheet_normals(tool_key)?)?;
        let target_names: Vec<Name> = targets.iter().map(|r| r.name().clone()).collect();
        let tool_names: Vec<Name> = tools.iter().map(|r| r.name().clone()).collect();
        let name = self.part.new_feature_name(Token::Transform);
        let before = self.body_names();
        let in_place = Motion::Translate(Vec3::new(0.0, 0.0, 0.0));
        let copy = TransformFeature::new(name, targets.clone(), in_place, true);
        if let Err(failure) = self.add(Feature::Transform(copy)) {
            return Ok(Err(failure));
        }
        let copies = self.references_to(&self.left(&before, &[]))?;
        let name = self.part.new_feature_name(Token::TrimSurface);
        let before = self.body_names();
        let trim = TrimSurfaceFeature::new(name, targets, TrimTool::Bodies(tools), kept_side(flip, tool_facing));
        if let Err(failure) = self.add(Feature::TrimSurface(trim)) {
            return Ok(Err(failure));
        }
        let mut sheets = self.left(&before, &target_names);
        let name = self.part.new_feature_name(Token::TrimSurface);
        let before = self.body_names();
        let tool = TrimTool::Bodies(copies.clone());
        let trim = TrimSurfaceFeature::new(
            name,
            self.references_to(&tool_names)?,
            tool,
            kept_side(flip_tool, target_facing),
        );
        if let Err(failure) = self.add(Feature::TrimSurface(trim)) {
            return Ok(Err(failure));
        }
        sheets.extend(self.left(&before, &tool_names));
        let name = self.part.new_feature_name(Token::DeleteBody);
        if let Err(failure) = self.add(Feature::DeleteBody(DeleteBodyFeature::new(name, copies))) {
            return Ok(Err(failure));
        }
        self.surfaces.remove(*key);
        self.surfaces.remove(tool_key);
        let name = self.part.new_feature_name(Token::Knit);
        let before = self.body_names();
        let knit = KnitFeature::new(name, self.references_to(&sheets)?, KnitResult::Sheet);
        if let Err(failure) = self.add(Feature::Knit(knit)) {
            return Ok(Err(failure));
        }
        let made = self.left(&before, &sheets);
        self.surfaces.insert(f.id().to_string(), made);
        Ok(Ok(()))
    }

    /// An old `mirror` in `plane` of the sheets `keys`, of which those `on_image` lie on their own images. The old
    /// mirror made no image of such a sheet: it trimmed the sheet again with the mirrored tool of the trim that made
    /// it, and the sheet is the mirror's own. So it is a Mirror of the features of those trims and of the features
    /// that built their tools ([`Builder::trim_again`]): the tool regenerated as its mirror image, the trim done again
    /// with it on the same sheet (a feature that is not a seed stays where it is). The images of the tools, which the
    /// old mirror never made bodies, are deleted after it ([`Builder::delete_tool_copies`]). The sheets are the old
    /// sheet of the mirror.
    ///
    /// # Errors
    /// [`TranslationError::Unsupported`] where only some of the sheets lie on their images, and those of
    /// [`Builder::trim_again`].
    pub(super) fn mirror_on_image(
        &mut self,
        f: &OldFeature<'_>,
        plane: PlaneChoice,
        keys: &[String],
        on_image: &[String],
    ) -> Step {
        if keys.iter().any(|k| !on_image.contains(k)) {
            return Err(unsupported(
                "a mirror of sheets of which only some lie on their own images",
            ));
        }
        // The old mirror merged images, and here it makes none.
        f.unused(&["merge"]);
        let mut seeds: Vec<Name> = Vec::new();
        let mut tools: Vec<Name> = Vec::new();
        for key in keys {
            let (features, bodies) = self.trim_again(key)?;
            for feature in features {
                if !seeds.contains(&feature) {
                    seeds.push(feature);
                }
            }
            tools.extend(bodies);
        }
        let sheets: Vec<Name> = keys.iter().flat_map(|k| self.surfaces[k].clone()).collect();
        let name = self.part.new_feature_name(Token::Mirror);
        let before = self.body_names();
        let mirror = MirrorFeature::new(name.clone(), plane, Seed::Features(seeds), false);
        if let Err(failure) = self.add(Feature::Mirror(mirror)) {
            return Ok(Err(failure));
        }
        if let Err(failure) = self.delete_tool_copies(&name, &tools)? {
            return Ok(Err(failure));
        }
        for key in keys {
            self.surfaces.remove(key);
        }
        let made = self.left(&before, &sheets);
        self.surfaces.insert(f.id().to_string(), made);
        Ok(Ok(()))
    }

    /// What does again the trim at a sheet that made the sheet `key`, where a mirror or a pattern copies it: the
    /// features of the trim as seeds, those that built its tool and the trim itself; and the bodies of the tool, which
    /// every copy of those features copies.
    ///
    /// # Errors
    /// [`TranslationError::Unsupported`] for a sheet that no trim at a sheet made (a trim at a plane, whose plane a
    /// copy does not regenerate, or a mutual trim), and for a trim whose tool sheet no feature of the part built.
    pub(super) fn trim_again(&self, key: &str) -> Result<(Vec<Name>, Vec<Name>), TranslationError> {
        let trimmed = self
            .trims
            .get(key)
            .ok_or_else(|| unsupported("a copy of a trimmed sheet that no trim at a sheet made"))?;
        if trimmed.tool.is_empty() {
            return Err(unsupported("a copy of a trimmed sheet whose tool no feature built"));
        }
        let mut features = trimmed.tool.clone();
        features.push(trimmed.trim.clone());
        Ok((features, trimmed.bodies.clone()))
    }

    /// Whether a trim at a sheet made the sheet `key` ([`Builder::trim_again`]).
    pub(super) fn trimmed_at_sheet(&self, key: &str) -> bool {
        self.trims.contains_key(key)
    }

    /// Records the sheet `to` as made by the trim that made the sheet `from`: the trim a later copy of `to` does again,
    /// as the old pattern of a trimmed sheet left the sheet of the pattern with the trim of its seed.
    ///
    /// # Preconditions
    /// A trim at a sheet made `from` ([`Builder::trimmed_at_sheet`]).
    pub(super) fn trimmed_like(&mut self, to: &str, from: &str) {
        let trimmed = self.trims[from].clone();
        self.trims.insert(to.to_string(), trimmed);
    }

    /// Deletes the copies the mirror or pattern `owner` made of the tool bodies `tools`, as the copies of the
    /// features of a trim leave them ([`Builder::trim_again`]): the old copies of a trimmed sheet never made bodies
    /// of the tools they trimmed it with.
    ///
    /// # Returns
    /// Whether there were copies: a copy of the features of a trim that is made copies the tool of the trim, and one
    /// in which the trim cut nothing is not made (the feature warns).
    ///
    /// # Errors
    /// [`TranslationError::Unresolved`] for a copy that cannot be referred to; the failure of the Delete Body.
    pub(super) fn delete_tool_copies(
        &mut self,
        owner: &Name,
        tools: &[Name],
    ) -> Result<Result<bool, FeatureFailure>, TranslationError> {
        let copies: Vec<Name> = self
            .body_names()
            .into_iter()
            .filter(|n| {
                CopyOf::of_name(n).is_some_and(|(copy, original)| copy.owner == *owner && tools.contains(&original))
            })
            .collect();
        if copies.is_empty() {
            return Ok(Ok(false));
        }
        let copies = self.references_to(&copies)?;
        let delete = self.part.new_feature_name(Token::DeleteBody);
        Ok(self
            .add(Feature::DeleteBody(DeleteBodyFeature::new(delete, copies)))
            .map(|()| true))
    }

    /// An old `cutWithSurface`: the solids cut at the sheet `surface`, as a Cut With Surface that keeps the part
    /// behind the side the old sheet faces (in front of it with `flip`). The sheet stays.
    ///
    /// # Errors
    /// [`TranslationError::Malformed`] for a cut without a sheet; [`TranslationError::Unresolved`] for a key without
    /// sheets, a part without a solid or a side that is not read.
    pub(super) fn cut_with_surface(&mut self, f: &OldFeature<'_>) -> Step {
        let key = f
            .text("surface")
            .ok_or_else(|| TranslationError::Malformed("the surface of a cut with surface".into()))?;
        let tools = self.surface(key)?;
        let facing = self.sheet_facing(&tools, &f.sheet_normals(key)?)?;
        let targets = self.solids()?;
        if targets.is_empty() {
            return Err(TranslationError::Unresolved(
                "a cut with surface without a solid".into(),
            ));
        }
        let name = self.part.new_feature_name(Token::CutWithSurface);
        let keep = kept_side(!f.flag("flip"), facing);
        Ok(self.add(Feature::CutWithSurface(CutWithSurfaceFeature::new(
            name,
            targets,
            TrimTool::Bodies(tools),
            keep,
        ))))
    }

    /// The references to the bodies named `names` in the current state.
    ///
    /// # Errors
    /// [`TranslationError::Unresolved`] if a name does not resolve.
    fn references_to(&self, names: &[Name]) -> Result<Vec<Reference>, TranslationError> {
        names.iter().map(|n| reference(self.state(), n.clone())).collect()
    }

    /// An old `thicken` of a sheet (front, back or both, the old thickness over both) as a Thicken; the solid joins
    /// the solid.
    pub(super) fn thicken(&mut self, f: &OldFeature<'_>) -> Step {
        if f.text("op").is_some_and(|op| op != "add") {
            return Err(unsupported("a thicken that cuts"));
        }
        let key = f
            .text("surface")
            .ok_or_else(|| TranslationError::Malformed("the surface of a thicken".into()))?;
        let sheets = self.surface(key)?;
        let facing = self.sheet_facing(&sheets, &f.sheet_normals(key)?)?;
        let thickness = f.number("thickness", 0.0)?;
        let (side, thickness) = match (f.text("side").unwrap_or("front"), facing) {
            ("both", _) => (ThickenSide::Both, thickness / 2.0),
            ("back", Facing::Same) | ("front", Facing::Opposite) => (ThickenSide::Behind, thickness),
            ("front", Facing::Same) | ("back", Facing::Opposite) => (ThickenSide::Front, thickness),
            (other, _) => return Err(unsupported(format!("a thicken to the side {other}"))),
        };
        let names: Vec<Name> = sheets.iter().map(|r| r.name().clone()).collect();
        let name = self.part.new_feature_name(Token::Thicken);
        if let Err(failure) = self.add(Feature::Thicken(ThickenFeature::new(name, sheets, thickness, side))) {
            return Ok(Err(failure));
        }
        self.surfaces.remove(key);
        Ok(self.join_solids(&names))
    }

    /// An old `surfacePlanar` of a sketch as a Planar Surface per region of its profile, the regions as an extrude
    /// takes them (curves that cross divide them). The old one built a face per region, each with its own rim, where
    /// one Planar Surface of several regions unites those that touch into one face; a later reference to an edge of
    /// such a face (a section of a loft) names the rim of the region.
    pub(super) fn planar_surface(&mut self, f: &OldFeature<'_>) -> Step {
        let sketch = self
            .sketches
            .get(f.text("sketch").unwrap_or_default())
            .cloned()
            .ok_or_else(|| TranslationError::Unresolved("no sketch of a planar surface".into()))?;
        let before = self.body_names();
        for region in self.regions(&sketch)? {
            let name = self.part.new_feature_name(Token::PlanarSurface);
            if let Err(failure) = self.add(Feature::PlanarSurface(PlanarSurfaceFeature::new(name, vec![region]))) {
                return Ok(Err(failure));
            }
        }
        let made = self.left(&before, &[]);
        self.surfaces.insert(f.id().to_string(), made);
        Ok(Ok(()))
    }

    /// An old `surfaceOffset` of faces as an Offset Surface, along the old normals of the faces (against them with
    /// `flip`, and once more against them for a negative distance, which the old offset took as the other side); by 0
    /// a copy of the faces.
    pub(super) fn offset_surface(&mut self, f: &OldFeature<'_>) -> Step {
        let mut faces = Vec::new();
        let mut located = Vec::new();
        let mut makers = Vec::new();
        for name in f.strings("faces") {
            faces.extend(self.faces(f, name)?);
            located.extend(f.face_normals(name)?);
            makers.extend(self.makers(name));
        }
        let distance = f.number("distance", 0.0)?;
        let behind = compare_exact(
            distance,
            0.0,
            "a distance as the old file gives it: its sign is the side",
        ) == Ordering::Less;
        let flip = match self.facing(&located, &makers)? {
            Facing::Same => f.flag("flip") != behind,
            Facing::Opposite => f.flag("flip") == behind,
        };
        let distance = distance.abs();
        let name = self.part.new_feature_name(Token::OffsetSurface);
        let before = self.body_names();
        let result = self.add(Feature::OffsetSurface(OffsetSurfaceFeature::new(
            name, faces, distance, flip,
        )));
        let made = self.left(&before, &[]);
        self.surfaces.insert(f.id().to_string(), made);
        Ok(result)
    }

    /// An old `extend` of edges of one sheet as an Extend Surface: its `shape` (`same`, the default, `linear` or `soft`)
    /// and its `end`: `distance` (the default) by its `distance`, or `surface` up to the plane `target`, which the old
    /// extension crossed and was trimmed at (`trim` absent or true). Each linear section then ends where it reaches the
    /// plane, as the old trimmed one did. Unsupported: the shape `reflective`, the end up to a vertex, up to a surface
    /// with the same surface or the soft shape (the old soft sections all had one length, cut at the target, where those
    /// of this kernel end at it each with its own), up to a sheet or a curved face, and an extension up to a surface
    /// left untrimmed.
    pub(super) fn extend(&mut self, f: &OldFeature<'_>) -> Step {
        let shape = match f.text("shape") {
            None | Some("same") => ExtendShape::SameSurface,
            Some("linear") => ExtendShape::Linear,
            Some("soft") => ExtendShape::Soft,
            Some(other) => return Err(unsupported(format!("an extend of the shape {other}"))),
        };
        let end = match f.text("end") {
            None | Some("distance") => {
                // The target, the trim and the point of the other ends, which the old extension read only there.
                f.unused(&["target", "trim", "point"]);
                ExtendEnd::Distance(f.number("distance", 0.0)?)
            }
            Some("surface") => {
                if shape != ExtendShape::Linear {
                    return Err(unsupported("an extend up to a surface of another shape than linear"));
                }
                // The old extension was trimmed at its target unless `trim` is false.
                if f.get("trim").and_then(Value::as_bool) == Some(false) {
                    return Err(unsupported("an extend up to a surface that is not trimmed at it"));
                }
                // The distance and the point of the other ends, which the old extension read only there.
                f.unused(&["distance", "point"]);
                let target = f
                    .get("target")
                    .ok_or_else(|| TranslationError::Malformed("an extend up to a surface without a target".into()))?;
                match target.get("kind").and_then(Value::as_str) {
                    Some("std" | "feature" | "face") => ExtendEnd::UpToSurface(self.plane_choice(f, target)?.0),
                    other => return Err(unsupported(format!("an extend up to a target of the kind {other:?}"))),
                }
            }
            Some(other) => return Err(unsupported(format!("an extend up to a {other}"))),
        };
        let edges = f
            .edges("edges")?
            .iter()
            .map(|e| self.edge(f, e))
            .collect::<Result<Vec<_>, _>>()?;
        let state = self.state();
        let mut sheets: Vec<Name> = Vec::new();
        for e in &edges {
            if let Some(Located::Edge(edge)) = state.locate(e.name())
                && let Some(face) = state.world().edge(edge).faces().next()
                && !sheets.contains(face.body().name())
            {
                sheets.push(face.body().name().clone());
            }
        }
        let sheet_refs: Vec<Reference> = sheets
            .iter()
            .map(|n| reference(state, n.clone()))
            .collect::<Result<_, _>>()?;
        let keys = self.keys_of(&sheet_refs);
        let name = self.part.new_feature_name(Token::ExtendSurface);
        let before = self.body_names();
        let result = self.add(Feature::ExtendSurface(ExtendSurfaceFeature::new(
            name, edges, shape, end,
        )));
        for key in &keys {
            self.surfaces.remove(key);
        }
        let made = self.left(&before, &sheets);
        self.surfaces.insert(f.id().to_string(), made);
        Ok(result)
    }
}

/// The keys of the sheets an old trim trims, each once: `surfaces`, or where that list is empty the one `surface` of a
/// file from before the list, which the old trim read only then.
fn trimmed_keys<'a>(f: &OldFeature<'a>) -> Vec<&'a str> {
    let mut keys: Vec<&str> = Vec::new();
    for key in f.strings("surfaces") {
        if !keys.contains(&key) {
            keys.push(key);
        }
    }
    if keys.is_empty() {
        keys.extend(f.text("surface"));
    } else {
        f.unused(&["surface"]);
    }
    keys
}

/// The pieces a trim of the kernel keeps for an old trim that kept the side its tool faces (the other with `flip`),
/// the tool of the kernel facing as `facing` says against the old one.
fn kept_side(flip: bool, facing: Facing) -> TrimKeep {
    match (flip, facing) {
        (false, Facing::Same) | (true, Facing::Opposite) => TrimKeep::Front,
        (true, Facing::Same) | (false, Facing::Opposite) => TrimKeep::Behind,
    }
}

/// The middles of the edges between a face of `faces` and a face not among them, per connected region of `faces`
/// (faces joined by an edge between two of them).
fn deleted_regions(state: &pm_features::State, faces: &[FaceId]) -> Vec<Vec<Vec3>> {
    let world = state.world();
    let mut region: Vec<usize> = (0..faces.len()).collect();
    fn root(region: &mut [usize], i: usize) -> usize {
        let mut r = i;
        while region[r] != r {
            r = region[r];
        }
        region[i] = r;
        r
    }
    let mut borders: Vec<(usize, Vec3)> = Vec::new();
    for (i, &face) in faces.iter().enumerate() {
        for edge in world.face(face).edges() {
            let others: Vec<FaceId> = edge.faces().map(|x| x.id()).filter(|&x| x != face).collect();
            match others.iter().find_map(|o| faces.iter().position(|x| x == o)) {
                Some(j) => {
                    let (a, b) = (root(&mut region, i), root(&mut region, j));
                    region[a] = b;
                }
                None if !others.is_empty() => borders.push((i, edge.middle())),
                None => {}
            }
        }
    }
    let mut out: Vec<(usize, Vec<Vec3>)> = Vec::new();
    for (i, m) in borders {
        let r = root(&mut region, i);
        match out.iter_mut().find(|(x, _)| *x == r) {
            Some((_, list)) => list.push(m),
            None => out.push((r, vec![m])),
        }
    }
    out.into_iter().map(|(_, list)| list).collect()
}

/// The middles of the boundary edges (one face) of the bodies `bodies` of `state`.
fn open_middles(state: &pm_features::State, bodies: &[Name]) -> Vec<Vec3> {
    let world = state.world();
    state
        .bodies()
        .iter()
        .map(|&b| world.body(b))
        .filter(|b| bodies.contains(b.name()))
        .flat_map(|b| b.edges())
        .filter(|e| e.lanes().count() == 1)
        .map(|e| e.middle())
        .collect()
}

/// The holes in the bodies `rest` of `state`: the closed chains of their boundary edges that were not boundary edges
/// before (their middles not among `was_open`), each in the order of the chain.
fn holes(state: &pm_features::State, rest: &[Name], was_open: &[Vec3]) -> Vec<Vec<EdgeId>> {
    let world = state.world();
    let new: Vec<EdgeId> = state
        .bodies()
        .iter()
        .map(|&b| world.body(b))
        .filter(|b| rest.contains(b.name()))
        .flat_map(|b| b.edges())
        .filter(|e| e.lanes().count() == 1)
        .filter(|e| !was_open.iter().any(|q| q.coincides(e.middle(), LINEAR_RESOLUTION)))
        .map(|e| e.id())
        .collect();
    let mut used = vec![false; new.len()];
    let mut out = Vec::new();
    for start in 0..new.len() {
        if used[start] {
            continue;
        }
        used[start] = true;
        let mut chain = vec![new[start]];
        let mut stack: Vec<VertexId> = world.edge(new[start]).vertices().map(|v| v.id()).collect();
        while let Some(v) = stack.pop() {
            for (k, &e) in new.iter().enumerate() {
                if !used[k] && world.edge(e).vertices().any(|w| w.id() == v) {
                    used[k] = true;
                    chain.push(e);
                    stack.extend(world.edge(e).vertices().map(|w| w.id()));
                }
            }
        }
        out.push(chain);
    }
    out
}

#[cfg(test)]
mod shape_tests;
#[cfg(test)]
mod tests;

#[cfg(test)]
mod fill_tests;
