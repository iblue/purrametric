//! The incidences of the complex: its vertices, the edges between them and the edges along every side of every face.
//!
//! A face lists the sites of the vertices of its mesh along each of its four sides, in the direction in which the
//! parameter of the side rises ([`Chain`]). The **vertices** of the complex are the sites that are corners of faces. A
//! side is cut at every vertex on it, including the vertices that a finer face has on a coarser side: halving the side
//! (the middle of two sites is a site, [`Sites`]) finds the vertices of finer levels on it. The pieces of the sides
//! between two cuts are the **edges**; the pieces of the two faces beside an edge are the same piece of the surface, so
//! they have the same key: the ends and the vertices of the first mesh between them, which every face that runs along
//! the piece passes, whatever its level. A side that closes on itself without a vertex on it is a ring edge.
//!
//! The curve of an edge is taken from one of its faces, the owner: the face with the lower degree, else with the smaller
//! key. The other faces use it forward or backward.

use std::collections::{BTreeMap, BTreeSet};

use crate::complex::{CellKey, SideEdge};
use pm_numerics::Range;

use crate::sites::Sites;

/// The sides of a face in the order they are listed: the bottom at the least v with u rising, the right at the greatest
/// u with v rising, the top at the greatest v with u falling, the left at the least u with v falling. Whether the
/// listing runs against the rising parameter of the side.
pub(crate) const LISTING_REVERSED: [bool; 4] = [false, false, true, true];

/// The sites along a side of a face, in the direction in which the parameter of the side rises, one per step of one unit
/// of the parameter.
///
/// Invariant: an open chain has at least two sites and one flag per step between them; a ring has at least three sites
/// and one flag per step including the one from the last site to the first. `sharp[k]` says that the step k is along a
/// sharp edge. Established by the construction of the faces.
#[derive(Clone, Debug, PartialEq)]
pub(crate) struct Chain {
    pub(crate) sites: Vec<u32>,
    pub(crate) sharp: Vec<bool>,
    pub(crate) ring: bool,
}

/// What the incidences need of a face: the chains of its four sides (empty across a periodic direction), its degree
/// and its key.
#[derive(Clone, Debug)]
pub(crate) struct Boundary {
    pub(crate) chains: [Option<Chain>; 4],
    pub(crate) degree: usize,
    pub(crate) key: CellKey,
}

/// An edge of the complex: where its curve comes from and where it runs.
///
/// Invariant: `t0` < `t1` are parameters of the curve of the side `side` of the face `owner` (for a ring `t1` may pass
/// the period); `ends` are the vertices at `t0` and `t1`, absent for a ring.
#[derive(Clone, Debug, PartialEq)]
pub(crate) struct EdgeSpec {
    pub(crate) owner: u32,
    pub(crate) side: u8,
    pub(crate) t0: f64,
    pub(crate) t1: f64,
    pub(crate) ends: Option<[u32; 2]>,
    pub(crate) sharp: bool,
}

/// A vertex of the complex: the corner of a face where it is at the point.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) struct VertexSpec {
    pub(crate) site: u32,
    pub(crate) patch: u32,
    pub(crate) corner: u8,
}

/// The vertices and edges of a complex and the edges along the sides of every face.
#[derive(Clone, Debug)]
pub(crate) struct Joints {
    pub(crate) edges: Vec<EdgeSpec>,
    pub(crate) vertices: Vec<VertexSpec>,
    pub(crate) sides: Vec<[Vec<SideEdge>; 4]>,
}

/// A piece of a side between two cuts.
struct Piece {
    patch: usize,
    side: usize,
    t0: f64,
    t1: f64,
    /// The sites at the two ends, and the sites of the first mesh strictly between them, in the direction of the
    /// parameter.
    sequence: Vec<u32>,
    ring: bool,
    sharp: bool,
    /// For a ring without a vertex: the sites of `sequence` with the parameters at which the side has them. Empty
    /// otherwise.
    anchors: Vec<(u32, f64)>,
}

/// The key of an edge: whether it is a ring, and its sites in the one of the two directions (for a ring: and from the
/// one of its starts) that gives the smaller list.
type EdgeKey = (bool, Vec<u32>);

/// The incidences of the faces with the given boundaries.
///
/// # Parameters
/// - `faces`: the boundary of every face.
/// - `sites`: the sites of the layout.
///
/// # Returns
/// The vertices (the sites that are corners of faces, ascending by site), the edges, and per face the edges along its
/// sides.
///
/// # Cost
/// O(boundary steps · log) plus the halving of every side step down to the finest level beside it.
pub(crate) fn joints(faces: &[Boundary], sites: &Sites) -> Joints {
    // The vertices: the corners of faces, the first and last site of every side that does not close.
    let mut corners: BTreeSet<u32> = BTreeSet::new();
    for face in faces {
        for chain in face.chains.iter().flatten().filter(|chain| !chain.ring) {
            corners.insert(chain.sites[0]);
            corners.insert(*chain.sites.last().expect("a chain has sites"));
        }
    }
    let vertex_of: BTreeMap<u32, u32> = corners.iter().enumerate().map(|(k, &s)| (s, k as u32)).collect();
    let mut vertices: Vec<VertexSpec> = corners
        .iter()
        .map(|&site| VertexSpec {
            site,
            patch: u32::MAX,
            corner: 0,
        })
        .collect();
    for (p, face) in faces.iter().enumerate() {
        // Corner k of the knot rectangle: (umin, vmin), (umax, vmin), (umax, vmax), (umin, vmax).
        let ends = |side: usize, last: bool| {
            face.chains[side].as_ref().filter(|chain| !chain.ring).map(|chain| {
                if last {
                    *chain.sites.last().expect("a chain has sites")
                } else {
                    chain.sites[0]
                }
            })
        };
        for (corner, site) in [
            (0u8, ends(0, false)),
            (1, ends(0, true)),
            (2, ends(2, true)),
            (3, ends(2, false)),
        ] {
            if let Some(site) = site {
                let vertex = &mut vertices[vertex_of[&site] as usize];
                if vertex.patch == u32::MAX {
                    vertex.patch = p as u32;
                    vertex.corner = corner;
                }
            }
        }
    }
    assert!(
        vertices.iter().all(|v| v.patch != u32::MAX),
        "every vertex of the complex is a corner of a face"
    );

    // The pieces of all sides.
    let mut pieces: Vec<Piece> = Vec::new();
    for (p, face) in faces.iter().enumerate() {
        for (s, chain) in face.chains.iter().enumerate() {
            if let Some(chain) = chain {
                cut_chain(p, s, chain, &corners, sites, &mut pieces);
            }
        }
    }

    // The edges: pieces with equal keys are one edge; its owner is the lowest face.
    let key_of = |piece: &Piece| -> EdgeKey { canonical(&piece.sequence, piece.ring) };
    let mut groups: BTreeMap<EdgeKey, Vec<usize>> = BTreeMap::new();
    for (k, piece) in pieces.iter().enumerate() {
        groups.entry(key_of(piece)).or_default().push(k);
    }
    let rank = |piece: &Piece| {
        (
            faces[piece.patch].degree,
            faces[piece.patch].key,
            piece.patch,
            piece.side,
        )
    };
    let mut edges = Vec::with_capacity(groups.len());
    let mut edge_of_piece = vec![(0usize, true); pieces.len()];
    let mut ranges: Vec<(f64, f64)> = pieces.iter().map(|piece| (piece.t0, piece.t1)).collect();
    for members in groups.values() {
        let owner = *members
            .iter()
            .min_by_key(|&&k| rank(&pieces[k]))
            .expect("a group has a piece");
        let o = &pieces[owner];
        let ends = (!o.ring).then(|| {
            [
                vertex_of[&o.sequence[0]],
                vertex_of[o.sequence.last().expect("a piece has sites")],
            ]
        });
        let index = edges.len();
        edges.push(EdgeSpec {
            owner: o.patch as u32,
            side: o.side as u8,
            t0: o.t0,
            t1: o.t1,
            ends,
            sharp: o.sharp,
        });
        for &k in members {
            // The piece runs the way of the edge if its sites are in the order of the owner's, which for a ring is up to
            // the choice of the start.
            let same = same_direction(&o.sequence, &pieces[k].sequence, o.ring);
            edge_of_piece[k] = (index, same);
            if o.ring {
                ranges[k] = ring_range(o, &pieces[k], same);
            }
        }
    }

    // The sides of every face: the pieces of a side in the order of the listing.
    let mut sides: Vec<[Vec<SideEdge>; 4]> = vec![Default::default(); faces.len()];
    for (k, piece) in pieces.iter().enumerate() {
        let (edge, same) = edge_of_piece[k];
        let reversed = LISTING_REVERSED[piece.side];
        sides[piece.patch][piece.side].push(SideEdge {
            edge,
            forward: same != reversed,
            range: Range::new(ranges[k].0, ranges[k].1),
        });
    }
    for face in &mut sides {
        for (s, list) in face.iter_mut().enumerate() {
            if LISTING_REVERSED[s] {
                list.reverse();
            }
        }
    }
    Joints { edges, vertices, sides }
}

/// The range of the side of `piece` that the edge of the ring `owner` covers: the whole ring, starting where the curve of
/// the edge starts, which is the place of the side of `owner` at the parameter 0.
///
/// A site both rings pass fixes the start: the point at the parameter x of the side of the owner is the point at the
/// parameter y₀ + d · r · (x − x₀) of the side of `piece`, with (x₀, y₀) the places of the site on the two sides, r the
/// ratio of their lengths (the rings of one curve at two levels have different numbers of cells) and d the direction.
/// The start is reduced into the first turn of the ring.
///
/// # Preconditions
/// The two pieces are rings without a vertex with the same key, `same` as [`same_direction`] says.
fn ring_range(owner: &Piece, piece: &Piece, same: bool) -> (f64, f64) {
    let (owner_length, length) = (owner.t1 - owner.t0, piece.t1 - piece.t0);
    let (site, at_owner) = owner.anchors[0];
    let at_piece = piece
        .anchors
        .iter()
        .find(|&&(s, _)| s == site)
        .expect("two rings of one edge pass the same sites")
        .1;
    let ratio = length / owner_length;
    // The place of the side of `piece` at which the curve of the edge starts.
    let start = if same {
        at_piece - ratio * (at_owner - owner.t0)
    } else {
        at_piece + ratio * (at_owner - owner.t0)
    };
    let lo = if same { start } else { start - length };
    let lo = lo.rem_euclid(length);
    (lo, lo + length)
}

/// Cuts a chain at the vertices on it and adds the pieces to `pieces`.
fn cut_chain(
    patch: usize,
    side: usize,
    chain: &Chain,
    corners: &BTreeSet<u32>,
    sites: &Sites,
    pieces: &mut Vec<Piece>,
) {
    let steps = chain.sites.len();
    let segments = if chain.ring { steps } else { steps - 1 };
    // The cuts: the vertices along the side with their parameters, found by halving every step.
    let mut cuts: Vec<(u32, f64)> = Vec::new();
    for k in 0..segments {
        let (a, b) = (chain.sites[k], chain.sites[(k + 1) % steps]);
        if corners.contains(&a) {
            cuts.push((a, k as f64));
        }
        halve(a, k as f64, b, (k + 1) as f64, corners, sites, &mut cuts);
    }
    if !chain.ring {
        let last = *chain.sites.last().expect("a chain has sites");
        if corners.contains(&last) {
            cuts.push((last, segments as f64));
        }
    }
    let first_mesh = sites.base();
    let sequence_between = |t0: f64, t1: f64| -> Vec<u32> {
        // The sites of the first mesh at the whole parameters strictly between t0 and t1, going on around a ring: the
        // integers from floor(t0) + 1 to ceil(t1) - 1.
        let (from, to) = (t0.floor() as i64 + 1, t1.ceil() as i64 - 1);
        (from..=to)
            .map(|k| chain.sites[(k as usize) % steps])
            .filter(|&s| s < first_mesh)
            .collect()
    };
    let sharp_at = |t: f64| chain.sharp[(t.floor() as usize) % chain.sharp.len()];
    let mut push = |a: u32, t0: f64, b: u32, t1: f64, ring: bool| {
        let mut sequence = vec![a];
        sequence.extend(sequence_between(t0, t1));
        sequence.push(b);
        pieces.push(Piece {
            patch,
            side,
            t0,
            t1,
            sequence,
            ring,
            sharp: sharp_at(t0),
            anchors: Vec::new(),
        });
    };
    if cuts.is_empty() {
        // A ring without a vertex: one ring edge around.
        assert!(chain.ring, "an open chain ends at vertices");
        let mut anchors: Vec<(u32, f64)> = chain
            .sites
            .iter()
            .enumerate()
            .filter(|&(_, &s)| s < first_mesh)
            .map(|(k, &s)| (s, k as f64))
            .collect();
        if anchors.is_empty() {
            anchors = chain.sites.iter().enumerate().map(|(k, &s)| (s, k as f64)).collect();
        }
        pieces.push(Piece {
            patch,
            side,
            t0: 0.0,
            t1: segments as f64,
            sequence: anchors.iter().map(|&(s, _)| s).collect(),
            ring: true,
            sharp: chain.sharp[0],
            anchors,
        });
        return;
    }
    for pair in cuts.windows(2) {
        push(pair[0].0, pair[0].1, pair[1].0, pair[1].1, false);
    }
    if chain.ring {
        let (first, last) = (cuts[0], cuts[cuts.len() - 1]);
        push(last.0, last.1, first.0, first.1 + segments as f64, false);
    }
}

/// The vertices strictly inside the step from `a` at `ta` to `b` at `tb`, found by halving it as far as the sites go:
/// the middle of the two sites is a site only where a mesh of a finer level has a point there.
fn halve(a: u32, ta: f64, b: u32, tb: f64, corners: &BTreeSet<u32>, sites: &Sites, cuts: &mut Vec<(u32, f64)>) {
    if let Some(m) = sites.find_middle(a, b) {
        let tm = (ta + tb) / 2.0;
        halve(a, ta, m, tm, corners, sites, cuts);
        if corners.contains(&m) {
            cuts.push((m, tm));
        }
        halve(m, tm, b, tb, corners, sites, cuts);
    }
}

/// The key of an edge from the sites along it: for an edge between vertices the sequence or its reverse, whichever is
/// smaller; for a ring the smallest of the rotations of the sequence and of its reverse.
fn canonical(sequence: &[u32], ring: bool) -> EdgeKey {
    let mut reversed = sequence.to_vec();
    reversed.reverse();
    if !ring {
        let backwards: &[u32] = &reversed;
        return (false, std::cmp::min(sequence, backwards).to_vec());
    }
    let n = sequence.len();
    let rotations = |list: &[u32]| -> Vec<u32> {
        (0..n)
            .map(|start| (0..n).map(|k| list[(start + k) % n]).collect::<Vec<u32>>())
            .min()
            .expect("a ring has a site")
    };
    (true, rotations(sequence).min(rotations(&reversed)))
}

/// True if `other` runs the way of `owner`: its sites in the same order, for a ring up to the start.
fn same_direction(owner: &[u32], other: &[u32], ring: bool) -> bool {
    if !ring {
        return owner == other;
    }
    let n = owner.len();
    n == other.len() && (0..n).any(|start| (0..n).all(|k| other[(start + k) % n] == owner[k]))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn an_edge_has_the_same_key_from_both_ends() {
        assert_eq!(canonical(&[5, 2, 9], false), canonical(&[9, 2, 5], false));
        assert_ne!(canonical(&[5, 2, 9], false), canonical(&[5, 3, 9], false));
    }

    #[test]
    fn a_ring_has_the_same_key_from_every_start_and_in_both_directions() {
        let key = canonical(&[4, 7, 1, 8], true);
        assert_eq!(key, canonical(&[1, 8, 4, 7], true));
        assert_eq!(key, canonical(&[8, 1, 7, 4], true));
        assert_ne!(key, canonical(&[4, 7, 8, 1], true));
        assert!(same_direction(&[4, 7, 1, 8], &[1, 8, 4, 7], true));
        assert!(!same_direction(&[4, 7, 1, 8], &[8, 1, 7, 4], true));
    }
}
