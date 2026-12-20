//! The Faces of a Surface Sketch laid into its flat for drawing it unwrapped, and for moving between the Faces and the
//! flat: per Face its mesh on the main turn, with the point on the Face and the point in the flat of every corner, and
//! its outline; the Edges between the Faces inside the main turn; and where the main turn ends.
//!
//! **Meshes.** The mesh of a Face ([`AnalysisWorld::meshes`] in the state the placement was laid on) is laid by the
//! flattening ([`Flattening::laid_mesh`](pm_geometric_algorithms::Flattening::laid_mesh)): cut where the main turn
//! ends, every piece moved onto it. A corner made on a side of a triangle takes its point and its normal from the two
//! corners of that side, as the triangle of the mesh has them between its corners. The normals at the middles of the
//! sides are those of the Face there ([`AnalysisFaceRef::side_normals`]), as the meshes of the view have them, at the
//! parameters the mesh of the Face gives the corners.
//!
//! **Edges.** A lane of a Face that belongs to a join runs along an Edge between two Faces of the sketch. Both sides
//! lie on each other on the main turn, so the Edge is drawn once, from the first side, laid onto the main turn as the
//! Faces are ([`Flattening::laid_polyline`](pm_geometric_algorithms::Flattening::laid_polyline)). The sides of the laid
//! triangles along the ends of the main turn are drawn as its ends. A lane that joins nothing is the boundary of the
//! Faces, which the sketch draws as the curves of its boundary.
//!
//! **Stages.** Between the Faces and the flat the laid Faces are shown at a stage s from 0 (on the Faces) to 1 (in the
//! flat, laid into the plane of the sketch), every corner at its place at that stage, and with it its place on every
//! turn around the main one, on which the curves of the sketch on that turn are drawn. Where every Face has a
//! development in closed form, they bend through shapes that keep their lengths
//! ([`Flattening::bending`](pm_geometric_algorithms::Flattening::bending)): a corner lies where its parameters lie on
//! its bent Face, moved by R_s to the power by which R takes the point of its parameters onto the main turn
//! ([`LaidMesh::turns`]), and on the turn k by R_sᵏ more; at the stage 0 it lies on its Face, where a corner on a side
//! of a triangle of the Face's mesh lies off that side by at most the chord tolerance of the mesh. Where a development
//! is computed, no such bending is known, and every corner moves straight from its point on the Faces to its point in
//! the flat, on every turn its point on that turn.
//!
//! **Regions.** A region of the sketch ([`SurfaceRegions`]) is laid on the laid Faces: it consists of their triangles,
//! whole where its boundary does not touch them and cut where it does ([`OverlayBase::within`]). Each corner of a
//! region has weights in one of those triangles. Interpolating with the same weights in the flat, on the Faces and at
//! every stage keeps the region on the triangles the view shows, so a region is as fine as the laid Faces are and needs
//! no mesh of its own: only its boundary, the lanes of its Faces of the imprint sampled to the quality of the view
//! ([`AnalysisWorld::boundary_meshes`]), translated by whole periods into the parameter layout of the patch and laid
//! onto the main turn ([`Flattening::laid_region`](pm_geometric_algorithms::Flattening::laid_region)). All regions
//! share the samples, so that two beside each other meet. Where two sides of the boundary of a Face cross in the flat,
//! because they lie closer than the chord, that Face asks for its boundary from a finer chord, as a Face whose loops
//! cross in its parameters does ([`finer_boundary_chord`]), until none cross. A Face with the same boundary before and
//! after the imprint is the laid Face, whose triangles are its pieces.
//!
//! **Cost** per Face its mesh and that of [`Flattening::laid_mesh`](pm_geometric_algorithms::Flattening::laid_mesh),
//! three normals per laid triangle, and per Edge of a join one polyline laid
//! ([`Flattening::laid_polyline`](pm_geometric_algorithms::Flattening::laid_polyline)); everything is allocated anew. A
//! stage costs one point and one normal per corner, three normals per triangle and one point per corner and turn. The
//! regions cost per laid Face the curves cut the preparation of its triangles, and per Face of the imprint on it the
//! triangulation of its boundary and the cut of the triangles its boundary touches; no other Face of the Body costs
//! anything.

use std::cmp::Ordering;
use std::collections::BTreeMap;

use pm_analysis::{AnalysisFaceRef, AnalysisWorld, MeshQuality, finer_boundary_chord};
use pm_errors::{Bug, BugKind};
use pm_geometric_algorithms::{LaidMesh, LargestChange, Overlay, OverlayBase, OverlayCorner, TriangulationError};
use pm_numerics::{Transform, Vec2, Vec3, compare_exact, equal_exact};
use pm_topology::{Direction, EdgeId, FaceId, FaceRef, World};
use pm_trace::Module;

use crate::reference::Located;
use crate::state::State;
use crate::surface_placement::SurfacePlacement;
use crate::surface_regions::SurfaceRegions;

/// One Face of a Surface Sketch laid into the flat on the main turn.
///
/// Invariant: `uvs`, `flat`, `turns`, `points` and `normals` have one entry per corner, `side_normals` three per
/// triangle; every index of `triangles` and `outline` is below the number of corners. Established by
/// [`SurfacePlacement::laid_faces`].
#[derive(Clone, Debug, PartialEq)]
pub struct LaidFace {
    /// The index of the Face among [`SurfacePlacement::faces`].
    pub face: usize,
    /// Per corner its parameters on the surface of the Face, as its mesh has them ([`LaidMesh::uvs`]): where the
    /// flattening maps them, as they continue, moved by R to the power `turns`, to `flat`.
    pub uvs: Vec<Vec2>,
    /// Per corner its point in the flat, on the main turn.
    pub flat: Vec<Vec2>,
    /// Per corner the power of R that takes the point of its parameters, as they continue, onto the main turn
    /// ([`LaidMesh::turns`]).
    pub turns: Vec<i32>,
    /// Per corner its point on the Face.
    pub points: Vec<Vec3>,
    /// Per corner the normal of the Face, out of the material.
    pub normals: Vec<Vec3>,
    /// The normal of the Face, out of the material, at the middle of every side of every triangle, three per triangle
    /// in the order of its sides (corner 0 to 1, 1 to 2, 2 to 0).
    pub side_normals: Vec<Vec3>,
    /// Indices into the corners, three per triangle, counterclockwise seen from outside the Face.
    pub triangles: Vec<u32>,
    /// The outline of the triangles in the flat ([`LaidMesh::outline`]): closed chains of corners.
    pub outline: Vec<Vec<u32>>,
    /// Per corner how much the flat changes lengths and angles of the Face there
    /// ([`Flattening::stretches`](pm_geometric_algorithms::Flattening::stretches)): none on a Face that is unrolled.
    pub changes: Vec<LargestChange>,
}

/// The Faces of a Surface Sketch laid into the flat (module doc).
#[derive(Clone, Debug, Default, PartialEq)]
pub struct LaidFaces {
    /// The Faces, in the order of [`SurfacePlacement::faces`].
    pub faces: Vec<LaidFace>,
    /// The Edges between two Faces, each once, as polylines in the flat on the main turn.
    pub joins: Vec<Vec<Vec2>>,
    /// Where the main turn ends and the next begins, as polylines in the flat.
    pub ends: Vec<Vec<Vec2>>,
}

impl SurfacePlacement {
    /// The Faces laid into the flat (module doc), from their meshes in `state` at `quality`. A Face that `state` does
    /// not hold by its name is left out.
    ///
    /// # Preconditions
    /// `state` is the state this placement was laid on.
    ///
    /// # Cost
    /// See the module.
    pub fn laid_faces(&self, state: &State, quality: MeshQuality) -> LaidFaces {
        let ids: Vec<Option<FaceId>> = self
            .faces()
            .iter()
            .map(|placed| match state.locate(&placed.name) {
                Some(Located::Face(id)) => Some(id),
                _ => None,
            })
            .collect();
        self.laid_faces_in(state.world(), &ids, quality)
    }

    /// [`SurfacePlacement::laid_faces`] of the Faces `ids` of `world`, one per Face of the placement; a Face without
    /// one is left out.
    ///
    /// # Preconditions
    /// Each Face lies on the surface of its patch, as in the state this placement was laid on.
    ///
    /// # Cost
    /// See the module.
    pub(crate) fn laid_faces_in(&self, world: &World, ids: &[Option<FaceId>], quality: MeshQuality) -> LaidFaces {
        let flattening = self.flattening();
        let mut laid = LaidFaces::default();
        let present: Vec<(usize, FaceId)> = ids.iter().enumerate().filter_map(|(f, id)| Some((f, (*id)?))).collect();
        let faces: Vec<FaceId> = present.iter().map(|&(_, id)| id).collect();
        for (&(f, id), mesh) in present.iter().zip(world.meshes(&faces, quality)) {
            let LaidMesh {
                uvs: laid_uvs,
                flat,
                turns,
                sources,
                triangles,
                outline,
                ends,
            } = flattening.laid_mesh(f, &mesh.uvs, &mesh.triangles);
            let between =
                |values: &[Vec3], (a, b, w): (u32, u32, f64)| values[a as usize] * (1.0 - w) + values[b as usize] * w;
            let points = sources.iter().map(|&s| between(&mesh.points, s)).collect();
            let normals = sources
                .iter()
                .map(|&s| {
                    between(&mesh.normals, s)
                        .normalized()
                        .unwrap_or(mesh.normals[s.0 as usize])
                })
                .collect();
            laid.ends.extend(
                ends.iter()
                    .map(|chain| chain.iter().map(|&c| flat[c as usize]).collect()),
            );
            let face = world.face(id);
            let side_normals = face.side_normals(&laid_uvs, &triangles);
            let lanes: Vec<_> = face
                .loops()
                .enumerate()
                .flat_map(|(l, lp)| lp.lanes().enumerate().map(move |(i, lane)| (l, i, lane.edge().id())))
                .collect();
            for edge in &mesh.edges {
                // A Face runs along an Edge once; where it ran along it twice, both lanes would be the sides of one
                // join.
                let Some(&(l, i, _)) = lanes.iter().find(|(_, _, e)| *e == edge.edge) else {
                    continue;
                };
                let Some(j) = flattening.patches()[f].loops[l][i].join else {
                    continue;
                };
                if flattening.joins()[j].sides[0] != (f, l, i) {
                    continue;
                }
                let uvs: Vec<Vec2> = edge.indices.iter().map(|&k| mesh.uvs[k as usize]).collect();
                laid.joins.extend(flattening.laid_polyline(f, &uvs));
            }
            let changes = laid_uvs
                .iter()
                .map(|&uv| LargestChange::of_stretches(flattening.stretches(f, uv)))
                .collect();
            laid.faces.push(LaidFace {
                face: f,
                uvs: laid_uvs,
                flat,
                turns,
                points,
                normals,
                side_normals,
                triangles,
                outline,
                changes,
            });
        }
        laid
    }

    /// The Faces `laid` at the stage `stage` between the Faces and the flat (module doc), with their corners on the
    /// turns `turns`.
    ///
    /// # Preconditions
    /// `laid` are the Faces of this placement laid ([`SurfacePlacement::laid_faces`]); 0 ≤ `stage` ≤ 1; `turns` holds
    /// no turn where the flat does not go around.
    ///
    /// # Cost
    /// See the module.
    pub fn bent_stage(&self, laid: &LaidFaces, turns: &[i32], stage: f64) -> BentStage {
        assert!(
            compare_exact(stage, 0.0, "a stage as given") != Ordering::Less
                && compare_exact(stage, 1.0, "a stage as given") != Ordering::Greater,
            "a stage lies in [0, 1], not {stage}"
        );
        let flattening = self.flattening();
        assert!(
            turns.is_empty() || flattening.turns().motion().is_some(),
            "a flat that does not go around has no turns {turns:?}"
        );
        let faces = match flattening.bending() {
            Some(bending) => {
                let bent = &bending.at(stage);
                let next = bent.next_turn();
                let power = |k: i32| match k {
                    0 => Transform::IDENTITY,
                    _ => next.expect("a flat that goes around has a next turn").power(k),
                };
                let motions: Vec<Transform> = turns.iter().map(|&k| power(k)).collect();
                laid.faces
                    .iter()
                    .map(|face| {
                        let f = face.face;
                        // Every piece of a triangle lies on one turn: its corners and the middles of its sides move
                        // with that turn's power of R_s.
                        let onto_main: Vec<Transform> = face.turns.iter().map(|&k| power(k)).collect();
                        let onto_main = &onto_main;
                        let points: Vec<Vec3> = face
                            .uvs
                            .iter()
                            .zip(onto_main)
                            .map(|(&uv, m)| m.apply_point(bent.point(f, uv)))
                            .collect();
                        let side_normals = face
                            .triangles
                            .as_chunks::<3>()
                            .0
                            .iter()
                            .flat_map(|t| {
                                (0..3).map(move |i| {
                                    let (a, b) = (t[i] as usize, t[(i + 1) % 3] as usize);
                                    onto_main[a].apply_vector(bent.normal(f, (face.uvs[a] + face.uvs[b]) * 0.5))
                                })
                            })
                            .collect();
                        BentFace {
                            on_turns: motions
                                .iter()
                                .map(|m| points.iter().map(|&p| m.apply_point(p)).collect())
                                .collect(),
                            normals: face
                                .uvs
                                .iter()
                                .zip(onto_main)
                                .map(|(&uv, m)| m.apply_vector(bent.normal(f, uv)))
                                .collect(),
                            points,
                            side_normals,
                        }
                    })
                    .collect()
            }
            None => {
                let frame = self.frame();
                let in_plane = |p: Vec2| frame.origin() + frame.x() * p.x + frame.y() * p.y;
                let straight = |from: Vec3, to: Vec3| from * (1.0 - stage) + to * stage;
                // A normal turns from the Face's to the plane's as the corner moves; halfway between opposite normals
                // the sum vanishes, and the plane's stands for it.
                let turning = |from: Vec3| straight(from, frame.z()).normalized().unwrap_or(frame.z());
                laid.faces
                    .iter()
                    .map(|face| BentFace {
                        points: face
                            .points
                            .iter()
                            .zip(&face.flat)
                            .map(|(&p, &q)| straight(p, in_plane(q)))
                            .collect(),
                        normals: face.normals.iter().map(|&n| turning(n)).collect(),
                        side_normals: face.side_normals.iter().map(|&n| turning(n)).collect(),
                        on_turns: turns
                            .iter()
                            .map(|&k| {
                                let r = flattening.turns().power(k);
                                face.points
                                    .iter()
                                    .zip(&face.flat)
                                    .map(|(&p, &q)| straight(p, in_plane(r.apply(q))))
                                    .collect()
                            })
                            .collect(),
                    })
                    .collect()
            }
        };
        BentStage { stage, faces }
    }
}

/// A region of a Surface Sketch laid on the laid Faces of its placement (module doc): pieces of their triangles.
///
/// Invariant: every index of `triangles` is below the number of corners; every corner names a laid Face and one of its
/// triangles, and the three corners of a triangle the same. Established by [`SurfaceRegions::laid`].
#[derive(Clone, Debug, Default, PartialEq)]
pub struct LaidRegion {
    /// Per corner the laid Face it lies on, by its index among [`LaidFaces::faces`], and its place in a triangle of
    /// that Face.
    pub corners: Vec<(usize, OverlayCorner)>,
    /// Indices into the corners, three per triangle.
    pub triangles: Vec<u32>,
}

impl LaidRegion {
    /// Per corner its point in the flat, on the main turn.
    ///
    /// # Preconditions
    /// `laid` are the laid Faces this region was laid on.
    ///
    /// # Cost
    /// O(corners); the points are allocated.
    pub fn flat(&self, laid: &LaidFaces) -> Vec<Vec2> {
        self.corners
            .iter()
            .map(|(face, corner)| corner.interpolated(&laid.faces[*face].flat, &laid.faces[*face].triangles))
            .collect()
    }

    /// Per corner its point on the Faces, on the triangles of their meshes.
    ///
    /// # Preconditions
    /// As [`LaidRegion::flat`].
    ///
    /// # Cost
    /// O(corners); the points are allocated.
    pub fn points(&self, laid: &LaidFaces) -> Vec<Vec3> {
        self.corners
            .iter()
            .map(|(face, corner)| corner.interpolated(&laid.faces[*face].points, &laid.faces[*face].triangles))
            .collect()
    }
}

impl SurfaceRegions {
    /// The regions laid on `laid`, the Faces of `placement` laid into the flat, each in the order of
    /// [`SurfaceRegions::regions`] (module doc), their boundaries sampled at `quality`. A Face of a region on a patch
    /// whose Face `laid` leaves out is left out of it.
    ///
    /// # Preconditions
    /// These regions were found on `placement`, and `laid` are its Faces laid in the state they were found on.
    ///
    /// # Cost
    /// See the module.
    pub fn laid(&self, placement: &SurfacePlacement, laid: &LaidFaces, quality: MeshQuality) -> Vec<LaidRegion> {
        let place_of = |patch: usize| laid.faces.iter().position(|l| l.face == patch);
        let cut: Vec<CutFace> = self
            .regions()
            .iter()
            .flat_map(|region| &region.faces)
            .filter(|&&(face, patch)| !same_boundary(self.input().face(self.faces()[patch]), self.world().face(face)))
            .filter_map(|&(face, patch)| {
                let place = place_of(patch)?;
                Some(CutFace { face, patch, place })
            })
            .collect();
        let cut = self.cut(placement, laid, &cut, quality);
        self.regions()
            .iter()
            .map(|region| {
                let mut laid_region = LaidRegion::default();
                for &(face, patch) in &region.faces {
                    let Some(place) = place_of(patch) else {
                        continue;
                    };
                    // A Face the curves do not cut is the Face as it was: its mesh is that of the laid Face, whose
                    // triangles are the pieces.
                    let uncut;
                    let pieces = match cut.get(&face) {
                        Some(pieces) => pieces,
                        None => {
                            uncut = whole(&laid.faces[place].triangles);
                            &uncut
                        }
                    };
                    let first = laid_region.corners.len() as u32;
                    laid_region.corners.extend(pieces.corners.iter().map(|&c| (place, c)));
                    laid_region
                        .triangles
                        .extend(pieces.triangles.iter().map(|&i| first + i));
                }
                laid_region
            })
            .collect()
    }

    /// The pieces of the laid Faces under the Faces `faces` of the imprint, by Face: their boundaries sampled together
    /// at `quality`, a Face whose boundary crosses itself in the flat again from a finer chord
    /// ([`finer_boundary_chord`]) until none does (module doc).
    ///
    /// Raises [`BugKind::Inconsistent`] with the names of the Faces whose boundaries still cross at the finest chord,
    /// at which the loops of a valid Face do not.
    fn cut(
        &self,
        placement: &SurfacePlacement,
        laid: &LaidFaces,
        faces: &[CutFace],
        quality: MeshQuality,
    ) -> BTreeMap<FaceId, Overlay> {
        let mut bases: BTreeMap<usize, OverlayBase> = BTreeMap::new();
        for cut in faces {
            let on = &laid.faces[cut.place];
            bases
                .entry(cut.place)
                .or_insert_with(|| OverlayBase::new(&on.flat, &on.triangles));
        }
        let mut asked: Vec<(FaceId, f64)> = faces.iter().map(|cut| (cut.face, quality.chord())).collect();
        loop {
            let boundaries = self.world().boundary_meshes(&asked, quality);
            let mut pieces = BTreeMap::new();
            let mut finest = Vec::new();
            let mut crossed = false;
            for ((cut, mut boundary), (_, chord)) in faces.iter().zip(boundaries).zip(&mut asked) {
                if let Some(shift) = self.mesh_shift(cut.face) {
                    for uv in &mut boundary.uvs {
                        *uv = *uv + shift;
                    }
                }
                let region = placement
                    .flattening()
                    .laid_region(cut.patch, &boundary.uvs, &boundary.triangles);
                let base = bases
                    .get(&cut.place)
                    .expect("every laid Face under a cut Face has its base");
                match base.within(&region) {
                    Ok(overlay) => {
                        pieces.insert(cut.face, overlay);
                    }
                    Err(TriangulationError::Crossing) => {
                        crossed = true;
                        match finer_boundary_chord(*chord) {
                            Some(finer) => *chord = finer,
                            None => finest.push(self.world().face(cut.face).name().clone()),
                        }
                    }
                    Err(TriangulationError::Open) => Bug::raise(
                        BugKind::Inconsistent,
                        Module::Features,
                        vec![self.world().face(cut.face).name().clone()],
                        "a laid triangle cut by the boundary of a region bounds nothing".to_string(),
                    ),
                }
            }
            if !finest.is_empty() {
                Bug::raise(
                    BugKind::Inconsistent,
                    Module::Features,
                    finest,
                    "the boundaries of regions cross in the flat at the finest chord".to_string(),
                );
            }
            if !crossed {
                return pieces;
            }
        }
    }

    /// The Faces of `placement` laid into the flat ([`SurfacePlacement::laid_faces`]) as they lie in the state these
    /// regions were found on, at `quality`: those the regions lie on wherever the sketch is shown.
    ///
    /// # Preconditions
    /// These regions were found on `placement`.
    ///
    /// # Cost
    /// See the module.
    pub fn laid_faces(&self, placement: &SurfacePlacement, quality: MeshQuality) -> LaidFaces {
        placement.laid_faces_in(
            self.input(),
            &self.faces().iter().copied().map(Some).collect::<Vec<_>>(),
            quality,
        )
    }
}

/// A Face of the imprint that the curves of the sketch cut out of a Face of the placement: the patch that Face is, and
/// its place among the laid Faces.
#[derive(Clone, Copy, Debug)]
struct CutFace {
    face: FaceId,
    patch: usize,
    place: usize,
}

/// True if the Faces `a` and `b`, of one surface, have the same boundary: loops of the same lanes in their order, each
/// along an Edge of the same ID over the same range. Their meshes are then the same.
///
/// # Cost
/// O(lanes).
fn same_boundary(a: FaceRef<'_>, b: FaceRef<'_>) -> bool {
    let loops = |face: FaceRef<'_>| -> Vec<Vec<(EdgeId, Direction, f64, f64)>> {
        face.loops()
            .map(|lp| {
                lp.lanes()
                    .map(|lane| {
                        let edge = lane.edge();
                        (edge.id(), lane.direction(), edge.t0(), edge.t1())
                    })
                    .collect()
            })
            .collect()
    };
    equal_exact(
        &loops(a),
        &loops(b),
        "lanes of one Face and of its copy: the imprint leaves the Edges it does not split as they are",
    )
}

/// The overlay of the triangles `triangles` of a mesh with themselves: every triangle one piece, its corners the corners
/// of the triangle.
fn whole(triangles: &[u32]) -> Overlay {
    let corners = (0..triangles.len() as u32 / 3).flat_map(|triangle| {
        [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]].map(|weights| OverlayCorner { triangle, weights })
    });
    Overlay {
        corners: corners.collect(),
        triangles: (0..triangles.len() as u32).collect(),
    }
}

/// A laid Face of a Surface Sketch at one stage between the Faces and the flat (module doc).
///
/// Invariant: as [`LaidFace`]: `points` and `normals` one per corner, `side_normals` three per triangle; one entry of
/// `on_turns` per turn asked for, with one point per corner. Established by [`SurfacePlacement::bent_stage`].
#[derive(Clone, Debug, PartialEq)]
pub struct BentFace {
    /// Per corner its point.
    pub points: Vec<Vec3>,
    /// Per corner the normal, out of the material.
    pub normals: Vec<Vec3>,
    /// The normal at the middle of every side of every triangle, three per triangle in the order of its sides, as
    /// [`LaidFace::side_normals`].
    pub side_normals: Vec<Vec3>,
    /// Per turn asked for, in its order, the point of every corner on that turn.
    pub on_turns: Vec<Vec<Vec3>>,
}

/// The laid Faces of a Surface Sketch at one stage between the Faces and the flat (module doc).
///
/// Invariant: one Face per laid Face, in their order. Established by [`SurfacePlacement::bent_stage`].
#[derive(Clone, Debug, PartialEq)]
pub struct BentStage {
    /// The stage: 0 on the Faces, 1 in the flat laid into the plane of the sketch.
    pub stage: f64,
    /// The Faces, in the order of [`LaidFaces::faces`].
    pub faces: Vec<BentFace>,
}
