//! The translation of the old features of sheets: fills, deleted faces, knits, trims, thickening, planar and offset
//! surfaces, extended surfaces.
//!
//! The side of a sheet (the front its normals point to) decides a trim, a thickening and an offset. The two kernels
//! need not orient a sheet alike, so the side is carried by the normals: the block `located` gives the old normal at
//! points of the sheet or the face, and where the face of this kernel there faces the other way, the side is turned.

use pm_analysis::prelude::*;
use pm_face_algorithms::FaceAlgorithmsEdgeRef;
use pm_features::Located;
use pm_features::{
    BooleanFeature, BooleanSpec, DeleteBodyFeature, DeleteFaceFeature, DeleteFaceOption, ExtendSurfaceFeature, Feature,
    FeatureFailure, KnitFeature, KnitResult, MeowBoundary, MeowNurbsFeature, OffsetSurfaceFeature,
    PlanarSurfaceFeature, ThickenFeature, ThickenSide, TrimKeep, TrimSurfaceFeature, TrimTool,
};
use pm_geometric_algorithms::GeometricAlgorithmsSurface;
use pm_geometry::Continuity;
use pm_naming::{Name, Reference, Token};
use pm_numerics::{Comparison, LINEAR_RESOLUTION, Vec3, compare_with_tolerance};
use pm_operations::MEOW_STRENGTH_DEFAULT;
use pm_oriented_geometry::prelude::*;
use pm_topology::{BodyKind, Closedness, EdgeId, FaceId, VertexId};

use super::document::{OldFeature, continuity};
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

impl Builder {
    /// How the faces of this kernel at the points `located` (each with its old normal) face against the old ones.
    ///
    /// # Errors
    /// [`TranslationError::Unresolved`] if a point names no face, or the faces face both ways.
    fn facing(&self, located: &[(Vec3, Vec3)]) -> Result<Facing, TranslationError> {
        let state = self.state();
        let mut found: Option<Facing> = None;
        for &(at, old) in located {
            let face = state.world().face(locate::face_at(state, at)?);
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

    /// Unites every solid of `made` with the solids it touches, as the old solid takes every solid it gains.
    fn join_solids(&mut self, made: &[Name]) -> Result<(), FeatureFailure> {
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

    /// Knits `sheets` into one sheet, a solid where the knit sheet is closed, as the old fills and mirrors join their
    /// sheets: the sheet is the old sheet `key`, a solid joins the solid.
    pub(super) fn knit_closing(&mut self, key: &str, sheets: Vec<Name>) -> Step {
        let refs = sheets
            .iter()
            .map(|n| reference(self.state(), n.clone()))
            .collect::<Result<Vec<_>, _>>()?;
        let name = self.part.new_feature_name(Token::Knit);
        let before = self.body_names();
        let at = self.part.insert(Feature::Knit(KnitFeature::new(
            name.clone(),
            refs.clone(),
            KnitResult::Sheet,
        )));
        if let Err(failure) = self.part.regenerate(at) {
            return Ok(Err(failure));
        }
        let made = self.left(&before, &sheets);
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
        self.part
            .replace(at, Feature::Knit(KnitFeature::new(name, refs, KnitResult::Solid)));
        if let Err(failure) = self.part.regenerate(at) {
            return Ok(Err(failure));
        }
        let made = self.left(&before, &sheets);
        Ok(self.join_solids(&made))
    }

    /// The guides of an old fill (`guides`: curves of sketches and edges) and their strength (`guideStrength`, by
    /// default the strength of meowNURBS, which is the old default).
    fn guides(&self, f: &OldFeature<'_>) -> Result<(Vec<Reference>, f64), TranslationError> {
        let mut guides = Vec::new();
        for g in f.list("guides") {
            guides.push(self.curve(f, &g)?);
        }
        Ok((guides, f.number("guideStrength", MEOW_STRENGTH_DEFAULT)?))
    }

    /// The continuity of the old feature `f` as a whole: `continuity`, G0 where it gives none.
    fn feature_continuity(f: &OldFeature<'_>) -> Result<Continuity, TranslationError> {
        f.text("continuity").map_or(Ok(Continuity::G0), continuity)
    }

    /// Judges the fairing of an old fill or of the fills of an old Delete Face (`fairing`, and `tension`, which the
    /// old fill read for the minimum variation only): every fairing is translated as meowNURBS, the fill of this
    /// kernel. Of the others (the thin plate, which the old fill took where the file names none, the minimum
    /// curvature, the minimum variation) the kernel builds none; the surface of meowNURBS differs from theirs except
    /// where every fairing gives the same, as on a planar hole.
    fn fairing(f: &OldFeature<'_>) {
        f.unused(&["fairing", "tension"]);
    }

    /// An old `fill` as a meowNURBS through its edges (each with its continuity, else the feature's) and curves of
    /// sketches (G0), drawn toward its guides; with `merge`, knit to the sheets its edges lie on.
    pub(super) fn fill(&mut self, f: &OldFeature<'_>) -> Step {
        Builder::fairing(f);
        let default = Builder::feature_continuity(f)?;
        let mut boundary = Vec::new();
        let mut bordered: Vec<Name> = Vec::new();
        for entry in f.list("edges") {
            let piece = self.curve(f, &entry)?;
            let is_curve = matches!(entry.text("kind"), Some("sketchCurve" | "curve"));
            let continuity = match entry.text("continuity") {
                _ if is_curve => Continuity::G0,
                Some(c) => continuity(c)?,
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
        let (guides, strength) = self.guides(f)?;
        let name = self.part.new_feature_name(Token::MeowNurbs);
        let before = self.body_names();
        if let Err(failure) = self.add(Feature::MeowNurbs(MeowNurbsFeature::new(
            name, boundary, guides, strength,
        ))) {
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

    /// The faces an old `deleteFace` deletes: those of its names on the solids, else on the sheets.
    fn deleted_faces(&self, f: &OldFeature<'_>) -> Result<Vec<FaceId>, TranslationError> {
        let state = self.state();
        let mut faces = Vec::new();
        for name in f.strings("faces") {
            for face in locate::faces_at(state, &f.face_points(name)?)? {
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
        Ok(if on_solid.is_empty() { faces } else { on_solid })
    }

    /// An old `deleteFace`: Delete Face with the mode `delete`, "Delete and Patch" with `patch`; with `fill` the holes
    /// filled and knit back ([`Builder::delete_and_fill`]).
    pub(super) fn delete_face(&mut self, f: &OldFeature<'_>) -> Step {
        let faces = self.deleted_faces(f)?;
        if faces.is_empty() {
            return Err(TranslationError::Unresolved("a delete face without faces".into()));
        }
        let state = self.state();
        let mut targets: Vec<Name> = Vec::new();
        for &face in &faces {
            let body = state.world().face(face).body().name().clone();
            if !targets.contains(&body) {
                targets.push(body);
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
            self.surfaces.insert(f.id().to_string(), rest);
        }
        Ok(result)
    }

    /// An old `deleteFace` of the mode `fill`: the faces deleted, each hole they leave filled by a meowNURBS (two
    /// holes of one region of deleted faces bordering different pieces of the rest by one band through both), and the
    /// rest knit with the fills: a solid where the body was one.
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
                // the patches fail.
                let band = piece(&holes[*a]) != piece(&holes[*b]);
                groups.push((vec![*a, *b], band));
                done[*a] = true;
                done[*b] = true;
            } else {
                groups.push((vec![i], true));
                done[i] = true;
            }
        }
        Builder::fairing(f);
        let default = Builder::feature_continuity(f)?;
        let spec = f.edges("edges")?;
        let (guides, strength) = self.guides(f)?;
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
                let feature = MeowNurbsFeature::new(name, boundary, guides.clone(), strength);
                if let Err(failure) = self.add(Feature::MeowNurbs(feature)) {
                    failed = Some(failure);
                    break;
                }
                made.extend(self.left(&before, &[]));
            }
            if let Some(failure) = failed {
                if together.len() == 1 {
                    return Ok(Err(failure));
                }
                // The patches fail: the band through both holes instead.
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
                let feature = MeowNurbsFeature::new(name, boundary, guides.clone(), strength);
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
            return self.knit_closing(f.id(), sheets);
        }
        let refs = sheets
            .iter()
            .map(|n| reference(self.state(), n.clone()))
            .collect::<Result<Vec<_>, _>>()?;
        let name = self.part.new_feature_name(Token::Knit);
        Ok(self.add(Feature::Knit(KnitFeature::new(name, refs, KnitResult::Solid))))
    }

    /// An old `knit` of sheets by their keys as a Knit, a solid with `solid`; the solid joins the solid.
    pub(super) fn knit(&mut self, f: &OldFeature<'_>) -> Step {
        if f.get("tolerance").is_some() {
            return Err(unsupported("a knit with a tolerance of its own"));
        }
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
        let refs = sheets
            .iter()
            .map(|n| reference(self.state(), n.clone()))
            .collect::<Result<Vec<_>, _>>()?;
        let result = if f.flag("solid") {
            KnitResult::Solid
        } else {
            KnitResult::Sheet
        };
        let name = self.part.new_feature_name(Token::Knit);
        let before = self.body_names();
        if let Err(failure) = self.add(Feature::Knit(KnitFeature::new(name, refs, result))) {
            return Ok(Err(failure));
        }
        for key in &keys {
            self.surfaces.remove(*key);
        }
        let made = self.left(&before, &sheets);
        match result {
            KnitResult::Solid => Ok(self.join_solids(&made)),
            KnitResult::Sheet => {
                self.surfaces.insert(f.id().to_string(), made);
                Ok(Ok(()))
            }
        }
    }

    /// An old `trimSurface` of sheets at a sheet or a plane as a Trim Surface, the side the old tool faces kept
    /// (the other with `flip`); the tool sheet deleted after it with `deleteTool`. Trimming the tool too (`mutual`)
    /// the kernel does not.
    pub(super) fn trim_surface(&mut self, f: &OldFeature<'_>) -> Step {
        if f.flag("mutual") {
            return Err(unsupported("a trim of both surfaces (mutual)"));
        }
        let mut keys: Vec<&str> = f.strings("surfaces");
        if keys.is_empty() {
            keys.extend(f.text("surface"));
        } else {
            // The one surface of a part from before the list, which the old trim read only without the list.
            f.unused(&["surface"]);
        }
        // Which side of the tool the old trim kept of the tool, which it read only trimming both (refused above).
        f.unused(&["flipTool"]);
        let mut targets = Vec::new();
        for key in &keys {
            targets.extend(self.surface(key)?);
        }
        let target_names: Vec<Name> = targets.iter().map(|r| r.name().clone()).collect();
        let (tool, facing, tool_key) = match f.text("toolSurface") {
            Some(key) => {
                // A plane the old trim read only without a tool surface.
                f.unused(&["plane"]);
                let facing = self.facing(&f.sheet_normals(key)?)?;
                (TrimTool::Bodies(self.surface(key)?), facing, Some(key))
            }
            None => {
                let plane = f
                    .get("plane")
                    .ok_or_else(|| TranslationError::Unresolved("a trim without a tool".into()))?;
                let (choice, turned) = self.plane_choice(f, plane)?;
                (
                    TrimTool::Plane(choice),
                    if turned { Facing::Opposite } else { Facing::Same },
                    None,
                )
            }
        };
        let tool_bodies = match &tool {
            TrimTool::Bodies(b) => b.clone(),
            TrimTool::Plane(_) => Vec::new(),
        };
        let keep = match (f.flag("flip"), facing) {
            (false, Facing::Same) | (true, Facing::Opposite) => TrimKeep::Front,
            (true, Facing::Same) | (false, Facing::Opposite) => TrimKeep::Behind,
        };
        let name = self.part.new_feature_name(Token::TrimSurface);
        let before = self.body_names();
        if let Err(failure) = self.add(Feature::TrimSurface(TrimSurfaceFeature::new(name, targets, tool, keep))) {
            return Ok(Err(failure));
        }
        for key in &keys {
            self.surfaces.remove(*key);
        }
        let made = self.left(&before, &target_names);
        self.surfaces.insert(f.id().to_string(), made);
        if let (true, Some(key)) = (f.flag("deleteTool"), tool_key) {
            self.surfaces.remove(key);
            let name = self.part.new_feature_name(Token::DeleteBody);
            return Ok(self.add(Feature::DeleteBody(DeleteBodyFeature::new(name, tool_bodies))));
        }
        Ok(Ok(()))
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
        let facing = self.facing(&f.sheet_normals(key)?)?;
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

    /// An old `surfacePlanar` of the curves of a sketch as a Planar Surface.
    pub(super) fn planar_surface(&mut self, f: &OldFeature<'_>) -> Step {
        let sketch = self
            .sketches
            .get(f.text("sketch").unwrap_or_default())
            .cloned()
            .ok_or_else(|| TranslationError::Unresolved("no sketch of a planar surface".into()))?;
        let boundary = self.curves(&sketch, None)?;
        let name = self.part.new_feature_name(Token::PlanarSurface);
        let before = self.body_names();
        let result = self.add(Feature::PlanarSurface(PlanarSurfaceFeature::new(name, boundary)));
        let made = self.left(&before, &[]);
        self.surfaces.insert(f.id().to_string(), made);
        Ok(result)
    }

    /// An old `surfaceOffset` of faces as an Offset Surface, along the old normals of the faces (against them with
    /// `flip`).
    pub(super) fn offset_surface(&mut self, f: &OldFeature<'_>) -> Step {
        let mut faces = Vec::new();
        let mut located = Vec::new();
        for name in f.strings("faces") {
            faces.extend(self.faces(f, name)?);
            located.extend(f.face_normals(name)?);
        }
        let flip = match self.facing(&located)? {
            Facing::Same => f.flag("flip"),
            Facing::Opposite => !f.flag("flip"),
        };
        let name = self.part.new_feature_name(Token::OffsetSurface);
        let before = self.body_names();
        let distance = f.number("distance", 0.0)?;
        let result = self.add(Feature::OffsetSurface(OffsetSurfaceFeature::new(
            name, faces, distance, flip,
        )));
        let made = self.left(&before, &[]);
        self.surfaces.insert(f.id().to_string(), made);
        Ok(result)
    }

    /// An old `extend` of edges of a sheet by a distance as an Extend Surface; other shapes and ends are unsupported.
    pub(super) fn extend(&mut self, f: &OldFeature<'_>) -> Step {
        if f.text("shape").is_some_and(|s| s != "same") || f.text("end").is_some_and(|e| e != "distance") {
            return Err(unsupported("an extend of another shape or end"));
        }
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
        let distance = f.number("distance", 0.0)?;
        let result = self.add(Feature::ExtendSurface(ExtendSurfaceFeature::new(name, edges, distance)));
        for key in &keys {
            self.surfaces.remove(key);
        }
        let made = self.left(&before, &sheets);
        self.surfaces.insert(f.id().to_string(), made);
        Ok(result)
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
