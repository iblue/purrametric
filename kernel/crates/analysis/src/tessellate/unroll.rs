//! The mesh of a face from its triangulation.
//!
//! The triangulation has one vertex per point of the face; the mesh has one (u, v) per point. Inside one sheet the
//! two are the same. Where the face closes around a period, a vertex has its (u, v) on the smallest sheet a triangle
//! takes it from, and a triangle that takes it from another sheet (one that reaches across the line where the period
//! ends) takes a copy of it there: the same place of the face, the same normal, another (u, v). This is where the
//! seam of a periodic surface is, and the only place: it follows sides the triangulation has anyway and adds no
//! triangle, no side and no place to the mesh. The copies are recorded ([`FaceMesh::copies`]), with the points on one
//! pole, which are one place at every value of the coordinate along the pole.
//!
//! A vertex that no triangle of the face takes is a point of the mesh only where a lane passes it. Where the face is
//! narrower than the chord between two edges that both run straight there as far as the chord tells, their sides are
//! one line, and no triangle lies between them: the mesh of such a face has the points of its lanes and no triangle
//! there, and the meshes of the faces across the two edges meet along that line. Any other vertex without a triangle
//! lies beyond the face: a point the refinement put next to a side on a lane, which the side was led past when its
//! edge took a sample there.

use std::cmp::Ordering;
use std::collections::{BTreeMap, BTreeSet};

use pm_geometric_algorithms::{Sheet, Triangulation};
use pm_geometry::CurveEval;
use pm_numerics::{Vec3, compare_exact};
use pm_oriented_geometry::prelude::*;
use pm_topology::{FaceRef, LaneRef};

use super::handler::Handler;
use super::is_descending;
use super::refine::Mesher;
use crate::mesh::{FaceMesh, MeshEdge, MeshVertex};

/// A lane on the triangulation of its face: the parameters of its samples in the order in which the face lies left in
/// (u, v), the vertex of each and the sheet the vertex lies on there.
///
/// Invariant: `ts`, `vertices` and `sheets` have one entry per sample; two neighbouring samples are joined by a side
/// of the rim that leads from the first to the second on the difference of their sheets. Established by the rounds.
#[derive(Clone, Debug)]
pub(crate) struct LaneOnMesh<'w> {
    pub(crate) lane: LaneRef<'w>,
    pub(crate) ts: Vec<f64>,
    pub(crate) vertices: Vec<u32>,
    pub(crate) sheets: Vec<[i32; 2]>,
}

impl LaneOnMesh<'_> {
    /// The sheet of sample `j + 1` counted from sample `j`.
    pub(crate) fn sheet_between(&self, j: usize) -> Sheet {
        let across = |d: usize| {
            i8::try_from(self.sheets[j + 1][d] - self.sheets[j][d])
                .expect("two neighbouring samples lie a period apart at most")
        };
        [across(0), across(1)]
    }
}

/// The mesh of `face` from its refined triangulation `mesher` and its lanes on it.
///
/// # Cost
/// O(points · log points) for the copies; one normal per side of a triangle, an inner side once for both its
/// triangles; per sample of a lane the tangent and the curvature of its curve.
pub(crate) fn face_mesh<'w, H: Handler>(
    face: FaceRef<'w>,
    mesher: &Mesher<FaceRef<'w>, H>,
    lanes: &[LaneOnMesh<'w>],
) -> FaceMesh {
    let tri = mesher.triangulation();
    // The sheet of each vertex in the mesh: the smallest a triangle takes it from; for a vertex of a lane that no
    // triangle takes the one of its (u, v). Any other vertex no triangle takes lies beyond the face and is no point of
    // the mesh.
    let mut home: Vec<Option<Sheet>> = vec![None; mesher.uvs().len()];
    for t in tri.triangles() {
        let (c, sheets) = (tri.corners(t), tri.sheets(t));
        for k in 0..3 {
            let v = c[k] as usize;
            home[v] = Some(home[v].map_or(sheets[k], |least| least.min(sheets[k])));
        }
    }
    for &v in lanes.iter().flat_map(|lane| &lane.vertices) {
        home[v as usize].get_or_insert([0, 0]);
    }
    // The vertices of the mesh, in their order, and the point of each vertex among them.
    let kept: Vec<u32> = (0..home.len() as u32).filter(|&v| home[v as usize].is_some()).collect();
    let mut point_of: Vec<Option<u32>> = vec![None; home.len()];
    for (p, &v) in kept.iter().enumerate() {
        point_of[v as usize] = Some(p as u32);
    }
    let count = kept.len();
    let home_of = |v: u32| home[v as usize].expect("a vertex of a triangle or of a lane is a point of the mesh");
    // Every other sheet a triangle takes a vertex from is a copy, numbered after the vertices in the order of the
    // triangles.
    let mut copies: BTreeMap<(u32, Sheet), u32> = BTreeMap::new();
    let mut copied: Vec<(u32, Sheet)> = Vec::new();
    let index_of = |copies: &BTreeMap<(u32, Sheet), u32>, v: u32, sheet: Sheet| {
        if home_of(v) == sheet {
            point_of[v as usize].expect("a vertex with a sheet in the mesh has a point")
        } else {
            *copies
                .get(&(v, sheet))
                .expect("a copy of a vertex is made with its triangle")
        }
    };
    for t in tri.triangles() {
        let (c, sheets) = (tri.corners(t), tri.sheets(t));
        for k in 0..3 {
            if home_of(c[k]) != sheets[k] && !copies.contains_key(&(c[k], sheets[k])) {
                copies.insert((c[k], sheets[k]), (count + copied.len()) as u32);
                copied.push((c[k], sheets[k]));
            }
        }
    }
    let lay = mesher.lay();
    let on_sheet =
        |v: u32, sheet: Sheet| lay.on_sheet(mesher.uvs()[v as usize], [i32::from(sheet[0]), i32::from(sheet[1])]);
    let mut points: Vec<Vec3> = kept.iter().map(|&v| mesher.points()[v as usize]).collect();
    let mut normals: Vec<Vec3> = kept.iter().map(|&v| mesher.normals()[v as usize]).collect();
    let mut uvs: Vec<_> = kept.iter().map(|&v| on_sheet(v, home_of(v))).collect();
    for &(v, sheet) in &copied {
        points.push(mesher.points()[v as usize]);
        normals.push(mesher.normals()[v as usize]);
        uvs.push(on_sheet(v, sheet));
    }
    let mirrored = face.is_uv_mirrored();
    let order: Vec<u32> = tri.triangles().collect();
    let mut triangles = Vec::with_capacity(3 * order.len());
    let mut side_normals = Vec::with_capacity(3 * order.len());
    // Where the triangles written so far begin among the side normals, by their numbers.
    let mut written: Vec<Option<usize>> = vec![None; order.last().map_or(0, |&t| t as usize + 1)];
    for &t in &order {
        let (c, sheets) = (tri.corners(t), tri.sheets(t));
        // The corners in the order of the mesh: counterclockwise seen from outside.
        let turned = if mirrored { [0, 2, 1] } else { [0, 1, 2] };
        let corners = turned.map(|k| index_of(&copies, c[k], sheets[k]));
        let start = side_normals.len();
        for i in 0..3 {
            // The side from this corner to the next lies opposite the third: side `opposite` of the triangulation.
            let (from, to) = (corners[i], corners[(i + 1) % 3]);
            let opposite = turned[(i + 2) % 3];
            // The triangle across it has measured the same middle if it takes the same two points.
            let shared = tri.across(t, opposite).and_then(|(n, j)| {
                let begun = written[n as usize]?;
                let (cn, sn) = (tri.corners(n), tri.sheets(n));
                let turned_n = if mirrored { [0, 2, 1] } else { [0, 1, 2] };
                let k = (0..3).find(|&k| turned_n[(k + 2) % 3] == j)?;
                let ends = [turned_n[k], turned_n[(k + 1) % 3]].map(|e| index_of(&copies, cn[e], sn[e]));
                (ends == [to, from]).then(|| side_normals[begun + k])
            });
            side_normals.push(
                shared.unwrap_or_else(|| OrientedFaceRef::normal(face, (uvs[from as usize] + uvs[to as usize]) * 0.5)),
            );
        }
        written[t as usize] = Some(start);
        triangles.extend(corners);
    }
    let vertex_of_point = |p: u32| {
        if (p as usize) < count {
            kept[p as usize]
        } else {
            copied[p as usize - count].0
        }
    };
    let poles: Vec<Option<usize>> = mesher.poles().collect();
    let point_copies = point_copies(
        points.len(),
        copied.iter().enumerate().map(|(k, &(v, _))| {
            let of = point_of[v as usize].expect("a copy is of a vertex of the mesh");
            ((count + k) as u32, of)
        }),
        (0..points.len() as u32).map(|p| poles[vertex_of_point(p) as usize]),
    );
    let mut edges = Vec::with_capacity(lanes.len());
    let mut vertices = Vec::new();
    let mut seen = BTreeSet::new();
    for on_mesh in lanes {
        let lane = on_mesh.lane;
        // The parameters of the lane are the samples of its edge, ascending along the curve, reversed where the chain
        // runs the curve backwards.
        let (s, t) = lane.uv_range();
        let n = on_mesh.ts.len();
        let sample = |j: usize| (if is_descending(s, t) { n - 1 - j } else { j }) as u32;
        let mut flat: Vec<(u32, f64, u32)> = Vec::with_capacity(n);
        let put = |flat: &mut Vec<(u32, f64, u32)>, index: u32, j: usize| {
            if flat
                .last()
                .is_none_or(|&(last, _, at)| last != index || at != sample(j))
            {
                flat.push((index, on_mesh.ts[j], sample(j)));
            }
        };
        for j in 0..n - 1 {
            let (x, y) = (on_mesh.vertices[j], on_mesh.vertices[j + 1]);
            // The copies of its ends that the triangle on the side takes; a side without a triangle (two samples at
            // one vertex, or a face narrower than the chord there) the vertices themselves.
            let ends = side_on_rim(tri, x, y, on_mesh.sheet_between(j));
            let (from, to) = ends.unwrap_or((home_of(x), home_of(y)));
            put(&mut flat, index_of(&copies, x, from), j);
            put(&mut flat, index_of(&copies, y, to), j + 1);
        }
        let (start, _) = lane.range();
        let reversed = compare_exact(
            s,
            start,
            "the start of the range in the direction of travel, one of the ends of the range itself: equal exactly \
             where the lane runs along its edge",
        ) != Ordering::Equal;
        if reversed {
            flat.reverse();
        }
        edges.push(mesh_edge(lane, &flat));
        if let Some(v) = lane.start_vertex()
            && seen.insert(v.id())
        {
            vertices.push(MeshVertex {
                vertex: v.id(),
                index: flat[0].0,
            });
        }
    }
    FaceMesh {
        face: face.id(),
        points,
        normals,
        uvs,
        triangles,
        side_normals,
        edges,
        vertices,
        complete: mesher.complete(),
        copies: point_copies,
    }
}

/// The sheets from which the triangle on the side of the rim from the vertex `x` to the vertex `y` (which lies on the
/// sheet `sheet` against `x`) takes the two; none if the rim has no such side.
fn side_on_rim(tri: &Triangulation, x: u32, y: u32, sheet: Sheet) -> Option<(Sheet, Sheet)> {
    let (t, i) = tri.rim_side_between(x, y, sheet)?;
    let sheets = tri.sheets(t);
    Some((sheets[(i + 1) % 3], sheets[(i + 2) % 3]))
}

/// The copies of points of the mesh of a face ([`FaceMesh::copies`]) among its `n` points: every pair of `copied` (a
/// point and the point it is a copy of), and all points on one pole (`poles`, per point), each a class with every
/// point linked to the others; per point that is not the smallest of its class, the point and the smallest, in
/// ascending order of the points.
///
/// # Cost
/// O(n + pairs), an index per point.
fn point_copies(
    n: usize,
    copied: impl Iterator<Item = (u32, u32)>,
    poles: impl Iterator<Item = Option<usize>>,
) -> Vec<(u32, u32)> {
    let mut first: Vec<u32> = (0..n as u32).collect();
    fn root(first: &mut [u32], mut v: u32) -> u32 {
        while first[v as usize] != v {
            let up = first[first[v as usize] as usize];
            first[v as usize] = up;
            v = up;
        }
        v
    }
    let link = |first: &mut [u32], a: u32, b: u32| {
        let (x, y) = (root(first, a), root(first, b));
        first[x.max(y) as usize] = x.min(y);
    };
    for (copy, of) in copied {
        link(&mut first, copy, of);
    }
    let mut on_pole: BTreeMap<usize, u32> = BTreeMap::new();
    for (v, pole) in poles.enumerate() {
        if let Some(pole) = pole {
            let one = *on_pole.entry(pole).or_insert(v as u32);
            link(&mut first, one, v as u32);
        }
    }
    (0..n as u32)
        .filter_map(|v| {
            let r = root(&mut first, v);
            (r != v).then_some((v, r))
        })
        .collect()
}

/// The polyline of a lane from its points (mesh index, parameter and the position of the parameter among the samples of
/// the edge) in the direction of travel.
fn mesh_edge(lane: LaneRef<'_>, flat: &[(u32, f64, u32)]) -> MeshEdge {
    let edge = lane.edge();
    let mut tangents = Vec::with_capacity(flat.len());
    let mut curvatures = Vec::with_capacity(flat.len());
    for &(_, t, _) in flat {
        tangents.push(lane.tangent(t).normalized().unwrap_or(Vec3::ZERO));
        let d = edge.curve().derivatives(t, 2);
        curvatures.push(d.curvature().unwrap_or(Vec3::ZERO));
    }
    MeshEdge {
        edge: edge.id(),
        indices: flat.iter().map(|&(i, _, _)| i).collect(),
        samples: flat.iter().map(|&(_, _, k)| k).collect(),
        tangents,
        curvatures,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_copies_of_a_place_name_its_smallest_point() {
        // Five points: 3 is a copy of 1, 4 a copy of 3, and 0 and 2 lie on one pole.
        let copies = point_copies(
            5,
            [(3, 1), (4, 3)].into_iter(),
            [Some(0), None, Some(0), None, None].into_iter(),
        );
        assert_eq!(copies, vec![(2, 0), (3, 1), (4, 1)]);
        assert!(point_copies(3, std::iter::empty(), [None, None, None].into_iter()).is_empty());
    }
}
