//! The vertices and faces of a disc by local number: rings of quads around a middle or a hole, before any vertex has a
//! place.

use crate::ops::centre::Centre;

/// The net of a disc: the faces over local vertex numbers, and the rings the numbers are in.
///
/// The numbers run from 0: the innermost ring first (the outline of the middle with the vertices inside it, or the circle
/// of the hole), then the rings of the disc from the inside out, each from the vertex 0 of its circle counter-clockwise
/// seen from +z. The faces list the faces of the middle first, then ring by ring, around each ring from the vertex 0.
///
/// Invariants (established by [`DiscNet::new`]): every vertex is in at least one face when the disc has a middle; the
/// faces are counter-clockwise seen from +z; every ring but the innermost has `around` vertices; the vertices of the
/// outermost ring are the last `around` numbers.
///
/// # Cost
/// O(vertices) memory: a list per face.
#[derive(Clone, Debug)]
pub(crate) struct DiscNet {
    /// The number of vertices.
    pub(crate) vertices: usize,
    /// The faces, each a list of at least 3 local vertex numbers.
    pub(crate) faces: Vec<Vec<usize>>,
    /// The vertices of each ring, from the innermost (the outline of the middle, or the circle of the hole) to the
    /// outermost; `rings[0]` has the vertices of the outline or the hole, the others `around`.
    pub(crate) rings: Vec<Vec<usize>>,
}

impl DiscNet {
    /// The net of a disc of `around` faces around and `rings` rings of quads between its innermost ring and its outer
    /// circle.
    ///
    /// The first ring is joined to the innermost ring vertex by vertex: the vertex `k` of its circle to the vertex of
    /// the outline of the middle that [`Centre::partner`] gives, so that two vertices of the circle that share a vertex of
    /// the outline are the base of a triangle; with a hole, to the vertex `k` of the circle of the hole. Every other ring
    /// is joined to the one before it vertex by vertex.
    ///
    /// # Parameters
    /// - `around`: the number of faces around.
    /// - `rings`: the number of rings of faces around the innermost ring.
    /// - `centre`: the middle, made for `around`, or nothing for a hole.
    ///
    /// # Preconditions
    /// `around` is at least 3, `rings` at least 1, and a middle was made for `around`.
    pub(crate) fn new(around: usize, rings: usize, centre: Option<Centre>) -> DiscNet {
        assert!(
            around >= 3 && rings >= 1,
            "a disc has at least 3 faces around and one ring"
        );
        let (mut vertices, mut faces, inner) = match centre {
            Some(centre) => {
                let net = centre.net();
                (net.vertices, net.faces, net.outline)
            }
            None => (around, Vec::new(), (0..around).collect()),
        };
        let partner = |k: usize| centre.map_or(k, |centre| centre.partner(k));
        let mut all = vec![inner];
        for ring in 1..=rings {
            let previous = &all[ring - 1];
            let outer: Vec<usize> = (vertices..vertices + around).collect();
            vertices += around;
            for k in 0..around {
                let next = (k + 1) % around;
                // The first ring is joined to the innermost ring, whose vertices are paired with those of the circle by
                // `partner`; every other ring to the ring before it, vertex by vertex.
                let (inside, inside_next) = if ring == 1 {
                    (partner(k), partner(next))
                } else {
                    (k, next)
                };
                // Two vertices of the circle joined to the same vertex of the ring inside are the base of a triangle.
                if inside == inside_next {
                    faces.push(vec![previous[inside], outer[k], outer[next]]);
                } else {
                    faces.push(vec![previous[inside], outer[k], outer[next], previous[inside_next]]);
                }
            }
            all.push(outer);
        }
        DiscNet {
            vertices,
            faces,
            rings: all,
        }
    }

    /// The vertices of the outermost ring, from the vertex 0 of the circle.
    pub(crate) fn outer(&self) -> &[usize] {
        self.rings.last().expect("a net has an innermost ring")
    }
}

#[cfg(test)]
#[path = "disc_net_tests.rs"]
mod tests;
