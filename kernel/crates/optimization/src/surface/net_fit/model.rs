//! The adjacency, the mirror images and the fixed coordinates of a control net.

use super::*;
use pm_numerics::{Box3, BoxTree};
use pm_subd::{EdgeIndex, FaceIndex};

/// Limit the index and adjacency storage of one fit.
const CONTROL_LIMIT: usize = 60_000;

/// The incidence data of one edge of the closed model.
#[derive(Clone, Copy)]
pub(super) struct Side {
    pub(super) ends: [usize; 2],
    pub(super) faces: [usize; 2],
    pub(super) sharp: bool,
}

impl Model {
    pub(super) fn new(boundary: &Boundary, grid: &Grid) -> Option<Self> {
        let cage = &boundary.cage;
        let n = cage.vertex_count();
        if grid.polar() || n == 0 || n > CONTROL_LIMIT {
            return None;
        }
        let topology = cage.try_topology().ok()?;
        if topology.half_edge_count() != 2 * topology.edge_count() {
            return None;
        }
        let mut labels = DisjointSets::new(cage.face_count());
        for i in 0..cage.edge_count() {
            let e = EdgeIndex::from_at(i);
            let (f, g) = topology.edge_faces(e);
            match cage.edge_sharpness(e) {
                Sharpness::Smooth => labels.union(f.at(), g?.at()),
                Sharpness::Crease => {}
                Sharpness::Semi(_) => return None,
            }
        }
        let mut faces = Vec::with_capacity(cage.face_count());
        for (f, &id) in topology.face_ids().iter().enumerate() {
            let ids: Vec<_> = topology.face_vertices(FaceIndex::from_at(f)).map(|v| v.at()).collect();
            faces.push(Quad {
                ids: ids.try_into().ok()?,
                region: labels.find(f),
                source: boundary.sources.get(&cage.face(id).number()).copied(),
            });
        }
        let points: Vec<_> = cage.positions().into_iter().map(|p| grid.frame.local(p)).collect();
        let tree = grid
            .mirror
            .contains(&true)
            .then(|| BoxTree::new(points.iter().copied().map(Box3::from_point).collect()));
        let mut moveable = vec![boundary.before_projection.is_empty(); n];
        for &(id, _) in &boundary.before_projection {
            moveable[topology.vertex_index(id)?.at()] = true;
        }
        // A labelled patch retains the exact controls of its analytic interface.
        for q in &faces {
            if q.source.is_some() {
                for &v in &q.ids {
                    moveable[v] = false;
                }
            }
        }
        let mut vertices = Vec::with_capacity(n);
        for (i, &id) in topology.vertex_ids().iter().enumerate() {
            let p = points[i];
            let mut images = [i; 3];
            if let Some(tree) = &tree {
                for (a, &active) in grid.mirror.iter().enumerate() {
                    if !active {
                        continue;
                    }
                    let q = Vec3::from(array::from_fn(|b| if a == b { -p[b] } else { p[b] }));
                    if p.coincides(q, LINEAR_RESOLUTION) {
                        continue;
                    }
                    // Distinct controls can coincide at the end of a sharp
                    // strip. Match the tag and fan size as well as position.
                    let valence = |i| topology.valence(pm_subd::VertexIndex::from_at(i));
                    images[a] = tree
                        .nearest_first(q)
                        .take_while(|&j| points[j].coincides(q, LINEAR_RESOLUTION))
                        .find(|&j| {
                            let other = cage.vertex(topology.vertex_ids()[j]);
                            other.is_corner() == cage.vertex(id).is_corner() && valence(i) == valence(j)
                        })?;
                }
            }
            let v = cage.vertex(id);
            let fixed = array::from_fn(|a| {
                v.is_corner()
                    || v.is_frozen()
                    || !moveable[i]
                    || (grid.mirror[a] && images[a] == i)
                    || Self::beyond(grid, p, a)
            });
            vertices.push(Vertex {
                images,
                fixed,
                corner: v.is_corner(),
            });
        }
        let mut result = Self {
            cage: cage.clone(),
            points,
            vertices,
            faces,
            rings: Vec::new(),
            sharp: Vec::new(),
            mirrors: grid.mirror,
        };
        result.check()?;
        // A crease along a planar stock interface may slide on that plane.
        for e in result.sides().filter(|e| e.sharp).collect::<Vec<_>>() {
            let [i, j] = e.ends;
            for a in 0..3 {
                for at in [0, grid.n[a]] {
                    let plane = grid.at(a, at);
                    if e.ends.iter().all(|&v| {
                        matches!(
                            classify(result.points[v][a] - plane, LINEAR_RESOLUTION),
                            Comparison::Within
                        )
                    }) {
                        result.vertices[i].fixed[a] = true;
                        result.vertices[j].fixed[a] = true;
                    }
                }
            }
        }
        result.lock_images();
        Some(result)
    }

    /// The allowed directions are common to every member of an orbit.
    fn lock_images(&mut self) {
        for (axis, &active) in self.mirrors.iter().enumerate() {
            if active {
                for i in 0..self.vertices.len() {
                    let j = self.vertices[i].images[axis];
                    let fixed = array::from_fn(|a| self.vertices[i].fixed[a] || self.vertices[j].fixed[a]);
                    self.vertices[i].fixed = fixed;
                    self.vertices[j].fixed = fixed;
                }
            }
        }
    }

    pub(super) fn sides(&self) -> impl Iterator<Item = Side> + '_ {
        let topology = self.cage.topology();
        (0..topology.edge_count()).map(|i| {
            let e = EdgeIndex::from_at(i);
            let (first, second) = topology.edge_faces(e);
            Side {
                ends: topology.edge_ends(e).map(|v| v.at()),
                faces: [first.at(), second.expect("closed net").at()],
                sharp: self.cage.is_sharp_edge(e),
            }
        })
    }

    /// The native cage checks orientation and connected fans. In addition
    /// reflected quads must exist and no two quads may share more than one edge.
    fn check(&mut self) -> Option<()> {
        if self.cage.topology().half_edge_count() != 2 * self.cage.edge_count() {
            return None;
        }
        let mut keys = BTreeSet::new();
        let key = |mut q: [usize; SIDES]| {
            q.sort_unstable();
            q
        };
        for q in &self.faces {
            if !keys.insert(key(q.ids)) {
                return None;
            }
        }
        for (axis, &active) in self.mirrors.iter().enumerate() {
            if !active {
                continue;
            }
            for (i, v) in self.vertices.iter().enumerate() {
                let j = v.images[axis];
                if self.vertices[j].images[axis] != i {
                    return None;
                }
                for b in 0..axis {
                    if self.vertices[j].images[b] != self.vertices[v.images[b]].images[axis] {
                        return None;
                    }
                }
            }
            for q in &self.faces {
                if !keys.contains(&key(q.ids.map(|i| self.vertices[i].images[axis]))) {
                    return None;
                }
            }
        }
        let n = self.vertices.len();
        let mut sharp = vec![0; n];
        let mut seen = BTreeSet::new();
        let mut rings = vec![Vec::new(); n];
        for e in self.sides() {
            let mut pair = e.faces;
            pair.sort_unstable();
            if !seen.insert(pair) {
                return None;
            }
            let [a, b] = pair.map(|i| self.faces[i].region);
            if e.sharp != (a != b) {
                return None;
            }
            if e.sharp {
                for v in e.ends {
                    sharp[v] += 1;
                }
            }
        }
        for e in self.sides() {
            let [a, b] = e.ends;
            for (i, j) in [(a, b), (b, a)] {
                if sharp[i] == 0 || e.sharp {
                    rings[i].push(j);
                }
            }
        }
        for (i, v) in self.vertices.iter().enumerate() {
            if !matches!(sharp[i], 0 | 2) && !(v.corner && sharp[i] <= 3) {
                return None;
            }
        }
        self.rings = rings;
        self.sharp = sharp;
        Some(())
    }
}
