//! The Faces of a Surface Sketch laid into its flat for drawing it unwrapped, and for moving between the Faces and the
//! flat: per Face its mesh on the main turn, with the point on the Face and the point in the flat of every corner, and
//! its outline; the Edges between the Faces inside the main turn; and where the main turn ends.
//!
//! **Meshes.** The mesh of a Face ([`AnalysisFaceRef::mesh`] in the state the placement was laid on) is laid by the
//! flattening
//! ([`Flattening::laid_mesh`]): a Face that winds is cut where its window ends, every piece moved into it. A corner made
//! on a side of a triangle takes its point and its normal from the two corners of that side, as the triangle of the
//! mesh has them between its corners. The normals at the middles of the sides are those of the Face there
//! ([`AnalysisFaceRef::side_normals`]), as the meshes of the view have them, at the parameters the mesh of the Face
//! gives the corners.
//!
//! **Edges.** A lane of a Face that belongs to a join runs along an Edge between two Faces of the sketch. Where the
//! turn across the join is 0 ([`Flattening::join_turn`]), both sides lie on each other inside the main turn: the Edge
//! is drawn once, from the first side. Otherwise the main turn ends there and the next turn begins: both sides are
//! cuts. The lines where a Face that winds is cut are cuts too. A lane that joins nothing is the boundary of the Faces,
//! which the sketch draws as the curves of its boundary.
//!
//! **Cost** per Face its mesh and that of [`Flattening::laid_mesh`], three normals per laid triangle, and per lane of a join one polyline laid
//! ([`Flattening::laid_polyline`]); everything is allocated anew.

use pm_analysis::{AnalysisFaceRef, MeshQuality};
use pm_geometric_algorithms::LaidMesh;
use pm_numerics::{Vec2, Vec3};

use crate::reference::Located;
use crate::state::State;
use crate::surface_placement::SurfacePlacement;

/// One Face of a Surface Sketch laid into the flat on the main turn.
///
/// Invariant: `flat`, `points` and `normals` have one entry per corner, `side_normals` three per triangle; every index
/// of `triangles` and `outline` is below the number of corners. Established by [`SurfacePlacement::laid_faces`].
#[derive(Clone, Debug, PartialEq)]
pub struct LaidFace {
    /// The index of the Face among [`SurfacePlacement::faces`].
    pub face: usize,
    /// Per corner its point in the flat, on the main turn.
    pub flat: Vec<Vec2>,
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
}

/// The Faces of a Surface Sketch laid into the flat (module doc).
#[derive(Clone, Debug, Default, PartialEq)]
pub struct LaidFaces {
    /// The Faces, in the order of [`SurfacePlacement::faces`].
    pub faces: Vec<LaidFace>,
    /// The Edges between two Faces that lie on each other inside the main turn, each once, as polylines in the flat.
    pub joins: Vec<Vec<Vec2>>,
    /// Where the main turn ends and the next begins, as polylines in the flat.
    pub cuts: Vec<Vec<Vec2>>,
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
        let flattening = self.flattening();
        let world = state.world();
        let mut laid = LaidFaces::default();
        for (f, placed) in self.faces().iter().enumerate() {
            let Some(Located::Face(id)) = state.locate(&placed.name) else {
                continue;
            };
            let mesh = world.face(id).mesh(quality);
            let LaidMesh {
                flat,
                sources,
                triangles,
                outline,
                cuts,
                ..
            } = flattening.laid_mesh(f, &mesh.uvs, &mesh.triangles);
            let between =
                |values: &[Vec3], (a, b, w): (u32, u32, f64)| values[a as usize] * (1.0 - w) + values[b as usize] * w;
            let points = sources.iter().map(|&s| between(&mesh.points, s)).collect();
            // The parameters of the corners as the mesh of the Face has them, in the domain of its surface: those of
            // the laid mesh may lie a period beyond, in the window of a Face that winds.
            let uvs: Vec<Vec2> = sources
                .iter()
                .map(|&(a, b, w)| mesh.uvs[a as usize] * (1.0 - w) + mesh.uvs[b as usize] * w)
                .collect();
            let normals = sources
                .iter()
                .map(|&s| {
                    between(&mesh.normals, s)
                        .normalized()
                        .unwrap_or(mesh.normals[s.0 as usize])
                })
                .collect();
            laid.cuts.extend(
                cuts.iter()
                    .map(|chain| chain.iter().map(|&c| flat[c as usize]).collect()),
            );
            let face = world.face(id);
            let side_normals = face.side_normals(&uvs, &triangles);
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
                let inside = flattening.join_turn(j) == 0;
                if inside && flattening.joins()[j].sides[0] != (f, l, i) {
                    continue;
                }
                let uvs: Vec<Vec2> = edge.indices.iter().map(|&k| mesh.uvs[k as usize]).collect();
                let parts = flattening.laid_polyline(f, &uvs);
                if inside {
                    laid.joins.extend(parts);
                } else {
                    laid.cuts.extend(parts);
                }
            }
            laid.faces.push(LaidFace {
                face: f,
                flat,
                points,
                normals,
                side_normals,
                triangles,
                outline,
            });
        }
        laid
    }
}
