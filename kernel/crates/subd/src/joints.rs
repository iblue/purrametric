//! The incidences of the complex: its vertices, the edges between them and the edges along every side of every face.
//!
//! A face lists the sites of the vertices of its mesh along each of its four sides, in the direction in which the
//! parameter of the side rises ([`Chain`], kept in the flat arrays of [`Boundaries`]). The **vertices** of the complex are
//! the sites that are corners of faces. A side is cut at every vertex on it, including the vertices that a finer face has
//! on a coarser side: halving the side (the middle of two sites is a site, [`Sites`]) finds the vertices of finer levels
//! on it. The pieces of the sides between two cuts are the **edges**; the pieces of the two faces beside an edge are the
//! same piece of the surface, so they have the same key: the ends and the vertices of the first mesh between them, which
//! every face that runs along the piece passes, whatever its level. A side that closes on itself without a vertex on it
//! is a ring edge.
//!
//! The Curve of an Edge comes from its owner. Prefer the lower degree, then the smaller key. A compact layout also
//! ranks sides of equal degree by decreasing span count before comparing keys. The longer side can supply the same
//! iso-curve to consecutive pieces along a subdivided joint. The other Faces use it forward or backward.
//!
//! The edges are numbered by their keys in ascending order (an open piece before a ring, the sites along it compared
//! one by one, a list that ends before the other first). Pieces, keys and the sites of the pieces live in flat arrays
//! shared by all of them; no piece owns an allocation.

use std::cmp::Ordering;
use std::ops::Range as IndexRange;

use crate::complex::{CellKey, Partition, SideEdge};
use crate::grid::Side;
use pm_numerics::Range;

use crate::sites::Sites;

/// The sides of a face in the order they are listed: the bottom at the least v with u rising, the right at the greatest
/// u with v rising, the top at the greatest v with u falling, the left at the least u with v falling. Whether the
/// listing runs against the rising parameter of the side.
pub(crate) const LISTING_REVERSED: [bool; 4] = [false, false, true, true];

/// The sides of a face: the bottom, the right, the top and the left, in the order they are listed.
pub(crate) const SIDES: usize = 4;

/// Marks a site that is no vertex of the complex in the table of the vertices.
const NO_VERTEX: u32 = u32::MAX;

/// Marks a site that is a vertex whose number is not given yet, while the table of the vertices is filled.
const UNNUMBERED_VERTEX: u32 = u32::MAX - 1;

/// The number of sites of a key that fit in one 64-bit integer: the sort of the pieces compares these first, packed in
/// one integer, which orders the pieces exactly as those sites do, and orders the pieces that agree on them by the whole
/// key afterwards.
const KEY_PREFIX_SITES: usize = (u64::BITS / u32::BITS) as usize;

/// The sites along a side of a face, in the direction in which the parameter of the side rises, one per step of one unit
/// of the parameter, as a view into [`Boundaries`].
///
/// Invariant: an open chain has at least two sites and one flag per step between them; a ring has at least three sites
/// and one flag per step including the one from the last site to the first. `sharp[k]` says that the step k is along a
/// sharp edge. Established by [`FaceWriter::chain`].
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct Chain<'a> {
    pub(crate) sites: &'a [u32],
    pub(crate) sharp: &'a [bool],
    pub(crate) ring: bool,
}

/// Where the sites and the flags of a chain lie in the arrays of [`Boundaries`], as the half-open ranges of their
/// indices.
#[derive(Clone, Copy, Debug)]
struct Span {
    sites: [u32; 2],
    sharp: [u32; 2],
    ring: bool,
}

/// What the incidences need of a face besides its chains: its degree and its key.
#[derive(Clone, Debug)]
struct FaceChains {
    chains: [Option<Span>; SIDES],
    degree: usize,
    key: CellKey,
}

/// The boundaries of the faces of a layout: for every face the chains of its four sides (absent across a periodic
/// direction), its degree and its key, with the sites and the flags of all chains in two arrays.
///
/// Invariant: every span of a face lies in the arrays and holds a chain as [`Chain`] says. Established by
/// [`Boundaries::begin_face`] and [`FaceWriter::chain`].
///
/// # Cost
/// 4 bytes per site and one per flag, about 100 bytes per face; no allocation per chain.
#[derive(Clone, Debug, Default)]
pub(crate) struct Boundaries {
    sites: Vec<u32>,
    sharp: Vec<bool>,
    faces: Vec<FaceChains>,
}

/// Writes the chains of the face [`Boundaries::begin_face`] started.
pub(crate) struct FaceWriter<'a> {
    boundaries: &'a mut Boundaries,
    face: usize,
}

/// The index in an array of the length `len`, as the `u32` the spans hold.
fn small(len: usize) -> u32 {
    u32::try_from(len).expect("the boundaries of a layout have fewer than u32::MAX entries")
}

impl Boundaries {
    /// Boundaries without a face.
    pub(crate) fn new() -> Boundaries {
        Boundaries::default()
    }

    /// Starts the boundary of a face without chains and returns the writer that gives it its chains.
    ///
    /// # Parameters
    /// - `degree`: the degree of the face.
    /// - `key`: the key of the face.
    pub(crate) fn begin_face(&mut self, degree: usize, key: CellKey) -> FaceWriter<'_> {
        self.faces.push(FaceChains {
            chains: [None; SIDES],
            degree,
            key,
        });
        FaceWriter {
            face: self.faces.len() - 1,
            boundaries: self,
        }
    }

    /// The chain along a side of a face, absent across a periodic direction.
    ///
    /// # Preconditions
    /// `face` is a face of the boundaries and `side` < [`SIDES`].
    pub(crate) fn chain(&self, face: usize, side: usize) -> Option<Chain<'_>> {
        self.faces[face].chains[side].map(|span| Chain {
            sites: &self.sites[span.sites[0] as usize..span.sites[1] as usize],
            sharp: &self.sharp[span.sharp[0] as usize..span.sharp[1] as usize],
            ring: span.ring,
        })
    }

    /// The degree of a face.
    pub(crate) fn degree(&self, face: usize) -> usize {
        self.faces[face].degree
    }

    /// The key of a face.
    pub(crate) fn key(&self, face: usize) -> CellKey {
        self.faces[face].key
    }
}

impl FaceWriter<'_> {
    /// The index of the face in the boundaries.
    pub(crate) fn index(&self) -> usize {
        self.face
    }

    /// Gives the face its chain along `side`.
    ///
    /// # Parameters
    /// - `side`: the side, from 0 (the bottom) to 3 (the left).
    /// - `sites`: the sites along the side, as [`Chain`] says.
    /// - `sharp`: the flag of every step along the side.
    /// - `ring`: whether the chain closes on itself.
    ///
    /// # Preconditions
    /// `side` < [`SIDES`] and the side has no chain yet; the sites and the flags meet the invariant of [`Chain`].
    pub(crate) fn chain(
        &mut self,
        side: usize,
        sites: impl IntoIterator<Item = u32>,
        sharp: impl IntoIterator<Item = bool>,
        ring: bool,
    ) {
        let boundaries = &mut *self.boundaries;
        let (first_site, first_flag) = (boundaries.sites.len(), boundaries.sharp.len());
        boundaries.sites.extend(sites);
        boundaries.sharp.extend(sharp);
        let span = Span {
            sites: [small(first_site), small(boundaries.sites.len())],
            sharp: [small(first_flag), small(boundaries.sharp.len())],
            ring,
        };
        let slot = &mut boundaries.faces[self.face].chains[side];
        assert!(slot.is_none(), "a side of a face has one chain");
        *slot = Some(span);
    }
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
    pub(crate) sides: Vec<[Vec<SideEdge>; SIDES]>,
}

/// A piece of a side between two cuts.
///
/// Its sites and, for a ring without a vertex, its anchors are ranges of the arrays of [`Pieces`].
struct Piece {
    patch: u32,
    side: u8,
    ring: bool,
    sharp: bool,
    t0: f64,
    t1: f64,
    /// The sites at the two ends, and the sites of the first mesh strictly between them, in the direction of the
    /// parameter: the half-open range of their places in [`Pieces::sequences`].
    sequence: [u32; 2],
    /// For a ring without a vertex: the sites of the sequence with the parameters at which the side has them, as the
    /// half-open range of their places in [`Pieces::anchors`]. Empty otherwise.
    anchors: [u32; 2],
}

/// All pieces of all sides, with their sites in one array and their anchors in another.
struct Pieces {
    list: Vec<Piece>,
    sequences: Vec<u32>,
    anchors: Vec<(u32, f64)>,
}

impl Pieces {
    /// The places of the sites of a piece in [`Pieces::sequences`].
    fn range(piece: &Piece) -> IndexRange<usize> {
        piece.sequence[0] as usize..piece.sequence[1] as usize
    }

    /// The sites of a piece.
    fn sequence(&self, piece: &Piece) -> &[u32] {
        &self.sequences[Pieces::range(piece)]
    }

    /// The anchors of a ring without a vertex.
    fn anchors(&self, piece: &Piece) -> &[(u32, f64)] {
        &self.anchors[piece.anchors[0] as usize..piece.anchors[1] as usize]
    }
}

/// The incidences of the faces with the given boundaries.
///
/// # Parameters
/// - `boundaries`: the boundary of every face.
/// - `order`: the face of `boundaries` that is face p of the complex, for every p: the sites of the chains of face p are
///   those of the face `order[p]`.
/// - `sites`: the sites of the layout.
/// - `partition`: the rule for choosing the owner among Faces of equal degree.
///
/// # Returns
/// The vertices (the sites that are corners of faces, ascending by site), the edges, and per face the edges along its
/// sides.
///
/// # Preconditions
/// Every site of a chain is a site of `sites` ([`Sites::count`]); `order` has only faces of `boundaries`.
///
/// # Cost
/// O(boundary steps + sites) for the vertices and the pieces, O(pieces · log pieces) for the numbering of the edges, plus
/// the halving of every side step down to the finest level beside it; no allocation per piece.
pub(crate) fn joints(boundaries: &Boundaries, order: &[u32], sites: &Sites, partition: Partition) -> Joints {
    let face_count = order.len();
    let chain = |p: usize, side: usize| boundaries.chain(order[p] as usize, side);
    let ends_of = |chain: Chain<'_>| (chain.sites[0], *chain.sites.last().expect("a chain has sites"));

    // The vertices: the corners of faces, the first and last site of every side that does not close, numbered by their
    // sites in ascending order.
    let mut vertex_of = vec![NO_VERTEX; sites.count()];
    for p in 0..face_count {
        for side in 0..SIDES {
            if let Some(chain) = chain(p, side).filter(|chain| !chain.ring) {
                let (first, last) = ends_of(chain);
                vertex_of[first as usize] = UNNUMBERED_VERTEX;
                vertex_of[last as usize] = UNNUMBERED_VERTEX;
            }
        }
    }
    let mut vertices: Vec<VertexSpec> = Vec::new();
    for (site, number) in vertex_of.iter_mut().enumerate() {
        if *number == UNNUMBERED_VERTEX {
            *number = small(vertices.len());
            vertices.push(VertexSpec {
                site: small(site),
                patch: u32::MAX,
                corner: 0,
            });
        }
    }
    for p in 0..face_count {
        // Corner k of the knot rectangle: (umin, vmin), (umax, vmin), (umax, vmax), (umin, vmax).
        let ends = |side: usize, last: bool| {
            chain(p, side).filter(|chain| !chain.ring).map(|chain| {
                let (first_site, last_site) = ends_of(chain);
                if last { last_site } else { first_site }
            })
        };
        let (bottom, top) = (Side::Bottom as usize, Side::Top as usize);
        for (corner, site) in [
            (0u8, ends(bottom, false)),
            (1, ends(bottom, true)),
            (2, ends(top, true)),
            (3, ends(top, false)),
        ] {
            if let Some(site) = site {
                let vertex = &mut vertices[vertex_of[site as usize] as usize];
                if vertex.patch == u32::MAX {
                    vertex.patch = small(p);
                    vertex.corner = corner;
                }
            }
        }
    }
    assert!(
        vertices.iter().all(|v| v.patch != u32::MAX),
        "every vertex of the complex is a corner of a face"
    );

    // The pieces of all sides, face by face and side by side.
    let mut pieces = Pieces {
        list: Vec::new(),
        sequences: Vec::new(),
        anchors: Vec::new(),
    };
    let mut cuts: Vec<(u32, f64)> = Vec::new();
    for p in 0..face_count {
        for side in 0..SIDES {
            if let Some(chain) = chain(p, side) {
                cut_chain((p, side), chain, &vertex_of, sites, &mut cuts, &mut pieces);
            }
        }
    }

    // The edges: pieces with equal keys are one edge; its owner is the lowest face.
    let keyed = KeyedPieces::new(&pieces);
    let rank = |piece: &Piece| {
        let face = order[piece.patch as usize] as usize;
        let spans = if partition == Partition::Compact {
            boundaries
                .chain(face, piece.side as usize)
                .expect("a piece lies on a side")
                .sharp
                .len()
        } else {
            0
        };
        (
            boundaries.degree(face),
            std::cmp::Reverse(spans),
            boundaries.key(face),
            piece.patch,
            piece.side,
        )
    };
    let mut edges = Vec::new();
    let mut edge_of_piece = vec![(0u32, true); pieces.list.len()];
    let mut ranges: Vec<(f64, f64)> = pieces.list.iter().map(|piece| (piece.t0, piece.t1)).collect();
    for members in keyed.groups() {
        let owner = members
            .iter()
            .map(|&k| k as usize)
            .reduce(|best, k| {
                if rank(&pieces.list[k]) < rank(&pieces.list[best]) {
                    k
                } else {
                    best
                }
            })
            .expect("a group has a piece");
        let o = &pieces.list[owner];
        let o_sites = pieces.sequence(o);
        let ends = (!o.ring).then(|| {
            [
                vertex_of[o_sites[0] as usize],
                vertex_of[*o_sites.last().expect("a piece has sites") as usize],
            ]
        });
        let index = small(edges.len());
        edges.push(EdgeSpec {
            owner: o.patch,
            side: o.side,
            t0: o.t0,
            t1: o.t1,
            ends,
            sharp: o.sharp,
        });
        for &k in members {
            let k = k as usize;
            let piece = &pieces.list[k];
            // The piece runs the way of the edge if its sites are in the order of the owner's, which for a ring is up to
            // the choice of the start.
            let same = same_direction(o_sites, pieces.sequence(piece), o.ring);
            edge_of_piece[k] = (index, same);
            if o.ring {
                ranges[k] = ring_range(&pieces, o, piece, same);
            }
        }
    }

    // The sides of every face: the pieces of a side in the order of the listing. The pieces of one side of one face are
    // consecutive, in the direction in which the parameter of the side rises.
    let mut sides: Vec<[Vec<SideEdge>; SIDES]> = Vec::with_capacity(face_count);
    let mut next = 0;
    for p in 0..face_count {
        let mut face: [Vec<SideEdge>; SIDES] = Default::default();
        for (side, list) in face.iter_mut().enumerate() {
            let first = next;
            while next < pieces.list.len()
                && pieces.list[next].patch as usize == p
                && pieces.list[next].side as usize == side
            {
                next += 1;
            }
            let side_edge = |k: usize| {
                let (edge, same) = edge_of_piece[k];
                SideEdge {
                    edge: edge as usize,
                    forward: same != LISTING_REVERSED[side],
                    range: Range::new(ranges[k].0, ranges[k].1),
                }
            };
            *list = if LISTING_REVERSED[side] {
                (first..next).rev().map(side_edge).collect()
            } else {
                (first..next).map(side_edge).collect()
            };
        }
        sides.push(face);
    }
    assert_eq!(next, pieces.list.len(), "every piece lies on a side of a face");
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
fn ring_range(pieces: &Pieces, owner: &Piece, piece: &Piece, same: bool) -> (f64, f64) {
    let (owner_length, length) = (owner.t1 - owner.t0, piece.t1 - piece.t0);
    let (site, at_owner) = pieces.anchors(owner)[0];
    let at_piece = pieces
        .anchors(piece)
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
///
/// # Parameters
/// - `place`: the face of the complex and the side the chain lies on.
/// - `chain`: the chain.
/// - `vertex_of`: the number of every site that is a vertex, [`NO_VERTEX`] for the others.
/// - `sites`: the sites of the layout.
/// - `cuts`: room for the cuts of the chain, emptied here and kept by the caller so that it is allocated once.
/// - `pieces`: the pieces made so far, which the new pieces follow.
fn cut_chain(
    place: (usize, usize),
    chain: Chain<'_>,
    vertex_of: &[u32],
    sites: &Sites,
    cuts: &mut Vec<(u32, f64)>,
    pieces: &mut Pieces,
) {
    let (patch, side) = place;
    let is_vertex = |site: u32| vertex_of[site as usize] != NO_VERTEX;
    let steps = chain.sites.len();
    let segments = if chain.ring { steps } else { steps - 1 };
    // The cuts: the vertices along the side with their parameters, found by halving every step.
    cuts.clear();
    for k in 0..segments {
        let (a, b) = (chain.sites[k], chain.sites[(k + 1) % steps]);
        if is_vertex(a) {
            cuts.push((a, k as f64));
        }
        halve(a, k as f64, b, (k + 1) as f64, &is_vertex, sites, cuts);
    }
    if !chain.ring {
        let last = *chain.sites.last().expect("a chain has sites");
        if is_vertex(last) {
            cuts.push((last, segments as f64));
        }
    }
    let first_mesh = sites.base();
    let sharp_at = |t: f64| chain.sharp[(t.floor() as usize) % chain.sharp.len()];
    let push = |pieces: &mut Pieces, a: u32, t0: f64, b: u32, t1: f64| {
        let start = small(pieces.sequences.len());
        pieces.sequences.push(a);
        // The sites of the first mesh at the whole parameters strictly between t0 and t1, going on around a ring: the
        // integers from floor(t0) + 1 to ceil(t1) - 1.
        let (from, to) = (t0.floor() as i64 + 1, t1.ceil() as i64 - 1);
        pieces.sequences.extend(
            (from..=to)
                .map(|k| chain.sites[(k as usize) % steps])
                .filter(|&s| s < first_mesh),
        );
        pieces.sequences.push(b);
        pieces.list.push(Piece {
            patch: small(patch),
            side: u8::try_from(side).expect("a face has four sides"),
            ring: false,
            sharp: sharp_at(t0),
            t0,
            t1,
            sequence: [start, small(pieces.sequences.len())],
            anchors: [0, 0],
        });
    };
    if cuts.is_empty() {
        // A ring without a vertex: one ring edge around.
        assert!(chain.ring, "an open chain ends at vertices");
        let first_anchor = pieces.anchors.len();
        pieces.anchors.extend(
            chain
                .sites
                .iter()
                .enumerate()
                .filter(|&(_, &s)| s < first_mesh)
                .map(|(k, &s)| (s, k as f64)),
        );
        if pieces.anchors.len() == first_anchor {
            pieces
                .anchors
                .extend(chain.sites.iter().enumerate().map(|(k, &s)| (s, k as f64)));
        }
        let anchors = [small(first_anchor), small(pieces.anchors.len())];
        let start = small(pieces.sequences.len());
        pieces
            .sequences
            .extend(pieces.anchors[first_anchor..].iter().map(|&(s, _)| s));
        pieces.list.push(Piece {
            patch: small(patch),
            side: u8::try_from(side).expect("a face has four sides"),
            ring: true,
            sharp: chain.sharp[0],
            t0: 0.0,
            t1: segments as f64,
            sequence: [start, small(pieces.sequences.len())],
            anchors,
        });
        return;
    }
    for pair in cuts.windows(2) {
        push(pieces, pair[0].0, pair[0].1, pair[1].0, pair[1].1);
    }
    if chain.ring {
        let (first, last) = (cuts[0], cuts[cuts.len() - 1]);
        push(pieces, last.0, last.1, first.0, first.1 + segments as f64);
    }
}

/// The vertices strictly inside the step from `a` at `ta` to `b` at `tb`, found by halving it as far as the sites go:
/// the middle of the two sites is a site only where a mesh of a finer level has a point there.
fn halve(
    a: u32,
    ta: f64,
    b: u32,
    tb: f64,
    is_vertex: &impl Fn(u32) -> bool,
    sites: &Sites,
    cuts: &mut Vec<(u32, f64)>,
) {
    if let Some(m) = sites.find_middle(a, b) {
        let tm = (ta + tb) / 2.0;
        halve(a, ta, m, tm, is_vertex, sites, cuts);
        if is_vertex(m) {
            cuts.push((m, tm));
        }
        halve(m, tm, b, tb, is_vertex, sites, cuts);
    }
}

/// The start of the least rotation of a list of `n` entries: the place from which its entries, read around the end back
/// to the start, are least in the order of lists.
///
/// # Parameters
/// - `n`: the number of entries, at least 1.
/// - `at`: the entry at a place below `n`.
///
/// # Cost
/// O(n), no allocation.
fn least_rotation(n: usize, at: impl Fn(usize) -> u32) -> usize {
    let (mut first, mut second, mut matched) = (0, 1, 0);
    while first < n && second < n && matched < n {
        let (a, b) = (at((first + matched) % n), at((second + matched) % n));
        match a.cmp(&b) {
            Ordering::Equal => {
                matched += 1;
                continue;
            }
            Ordering::Greater => first += matched + 1,
            Ordering::Less => second += matched + 1,
        }
        if first == second {
            second += 1;
        }
        matched = 0;
    }
    first.min(second)
}

/// The key of an edge from the sites along it, written to `key`: for an edge between vertices the sequence or its
/// reverse, whichever is smaller; for a ring the smallest of the rotations of the sequence and of its reverse.
///
/// # Preconditions
/// `sequence` is not empty and `key` has its length.
///
/// # Cost
/// O(len), no allocation.
fn canonical_into(sequence: &[u32], ring: bool, key: &mut [u32]) {
    let n = sequence.len();
    let forward = |k: usize| sequence[k];
    let backward = |k: usize| sequence[n - 1 - k];
    if !ring {
        let reversed_is_smaller = (0..n).map(backward).cmp((0..n).map(forward)) == Ordering::Less;
        for (k, slot) in key.iter_mut().enumerate() {
            *slot = if reversed_is_smaller { backward(k) } else { forward(k) };
        }
        return;
    }
    let (a, b) = (least_rotation(n, forward), least_rotation(n, backward));
    let rotated_a = (0..n).map(|k| forward((a + k) % n));
    let rotated_b = (0..n).map(|k| backward((b + k) % n));
    let reversed_is_smaller = rotated_b.cmp(rotated_a) == Ordering::Less;
    for (k, slot) in key.iter_mut().enumerate() {
        *slot = if reversed_is_smaller {
            backward((b + k) % n)
        } else {
            forward((a + k) % n)
        };
    }
}

/// The pieces ordered by their keys, to be read as groups of the pieces that are one edge.
///
/// The key of a piece is whether it is a ring and its canonical list of sites ([`canonical_into`]); the order is that of
/// the rings after the open pieces and then of the lists, a list that is a start of another first, and the pieces of one
/// key in the order they were made.
struct KeyedPieces {
    /// The numbers of the pieces in the order of their keys.
    numbers: Vec<u32>,
    /// The canonical list of every piece, at the place its sites have in [`Pieces::sequences`].
    keys: Vec<u32>,
    /// The place of the list of every piece in `keys`, by its number.
    places: Vec<[u32; 2]>,
    /// Whether every piece is a ring, by its number.
    rings: Vec<bool>,
}

impl KeyedPieces {
    /// The pieces in the order of their keys.
    ///
    /// # Cost
    /// O(sites + pieces · log pieces); the comparisons look at the whole key only for pieces whose first sites agree.
    fn new(pieces: &Pieces) -> KeyedPieces {
        let mut keys = vec![0u32; pieces.sequences.len()];
        let mut order: Vec<(bool, u64, u32)> = Vec::with_capacity(pieces.list.len());
        for (k, piece) in pieces.list.iter().enumerate() {
            let range = Pieces::range(piece);
            canonical_into(&pieces.sequences[range.clone()], piece.ring, &mut keys[range.clone()]);
            let prefix = keys[range]
                .iter()
                .chain(std::iter::repeat(&0))
                .take(KEY_PREFIX_SITES)
                .fold(0u64, |packed, &site| (packed << u32::BITS) | u64::from(site));
            order.push((piece.ring, prefix, small(k)));
        }
        order.sort_unstable();
        let mut keyed = KeyedPieces {
            numbers: Vec::new(),
            keys,
            places: pieces.list.iter().map(|piece| piece.sequence).collect(),
            rings: pieces.list.iter().map(|piece| piece.ring).collect(),
        };
        // The pieces with the same first sites are in the order of their numbers; order them by the whole key, keeping
        // that order for equal keys.
        let mut start = 0;
        while start < order.len() {
            let mut end = start + 1;
            while end < order.len() && order[end].0 == order[start].0 && order[end].1 == order[start].1 {
                end += 1;
            }
            if end - start > 1 {
                order[start..end].sort_by(|a, b| keyed.key(a.2).cmp(keyed.key(b.2)));
            }
            start = end;
        }
        keyed.numbers = order.iter().map(|entry| entry.2).collect();
        keyed
    }

    /// The canonical key of a piece.
    fn key(&self, piece: u32) -> &[u32] {
        let [from, to] = self.places[piece as usize];
        &self.keys[from as usize..to as usize]
    }

    /// The groups of pieces with equal keys, in the order of the keys; the numbers of the pieces of a group ascend.
    fn groups(&self) -> impl Iterator<Item = &[u32]> + '_ {
        let mut start = 0;
        std::iter::from_fn(move || {
            if start == self.numbers.len() {
                return None;
            }
            let first = self.numbers[start];
            let same = |&piece: &u32| {
                self.rings[piece as usize] == self.rings[first as usize] && self.key(piece) == self.key(first)
            };
            let end = start + self.numbers[start..].iter().take_while(|&piece| same(piece)).count();
            let group = &self.numbers[start..end];
            start = end;
            Some(group)
        })
    }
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
    use pm_numerics::SplitMix64;

    use super::*;

    /// The key of a face of these tests.
    fn key(face: u32) -> CellKey {
        CellKey { face, corner: 1 }
    }

    /// A face of a cage of squares by the sites along its four sides, bottom, right, top, left, each in the direction in
    /// which the parameter of the side rises; none of its sides is sharp. Returns the index of the face.
    fn square(boundaries: &mut Boundaries, face: u32, sides: [&[u32]; 4]) -> usize {
        let mut writer = boundaries.begin_face(3, key(face));
        for (side, sites) in sides.into_iter().enumerate() {
            writer.chain(side, sites.iter().copied(), vec![false; sites.len() - 1], false);
        }
        writer.index()
    }

    #[test]
    fn the_boundaries_hold_the_chains_of_every_face_and_none_where_a_side_has_no_chain() {
        let mut boundaries = Boundaries::new();
        let mut face = boundaries.begin_face(5, key(7));
        face.chain(0, [4u32, 5, 6], [false, true], false);
        face.chain(3, [9u32, 8, 7], [true, false, true], true);
        assert_eq!(face.index(), 0);
        assert_eq!(boundaries.begin_face(3, key(8)).index(), 1);
        let bottom = boundaries.chain(0, 0).expect("a chain along the bottom");
        assert_eq!(
            (bottom.sites, bottom.sharp, bottom.ring),
            (&[4, 5, 6][..], &[false, true][..], false)
        );
        let left = boundaries.chain(0, 3).expect("a chain along the left");
        assert_eq!(
            (left.sites, left.sharp, left.ring),
            (&[9, 8, 7][..], &[true, false, true][..], true)
        );
        assert!(boundaries.chain(0, 1).is_none() && boundaries.chain(0, 2).is_none());
        assert!((0..SIDES).all(|side| boundaries.chain(1, side).is_none()));
        assert_eq!((boundaries.degree(0), boundaries.key(0)), (5, key(7)));
        assert_eq!((boundaries.degree(1), boundaries.key(1)), (3, key(8)));
    }

    #[test]
    #[should_panic(expected = "a side of a face has one chain")]
    fn a_side_that_has_a_chain_takes_no_second_one() {
        let mut boundaries = Boundaries::new();
        let mut face = boundaries.begin_face(3, key(1));
        face.chain(0, [0u32, 1], [false], false);
        face.chain(0, [1u32, 2], [false], false);
    }

    #[test]
    fn the_least_rotation_starts_where_the_rotated_list_is_least() {
        for (list, start) in [
            (vec![3u32, 1, 2, 1], 1),
            (vec![2, 2, 2], 0),
            (vec![5], 0),
            (vec![1, 2, 1, 2, 1, 2], 0),
            (vec![9, 8, 7, 6], 3),
            (vec![1, 1, 0, 1, 1, 0, 1], 2),
        ] {
            let found = least_rotation(list.len(), |k| list[k]);
            let rotated = |from: usize| {
                (0..list.len())
                    .map(|k| list[(from + k) % list.len()])
                    .collect::<Vec<u32>>()
            };
            // A list that repeats itself has several starts of its least rotation: the rotation is what is unique.
            assert_eq!(rotated(found), rotated(start), "{list:?}");
        }
    }

    #[test]
    fn two_faces_that_share_a_side_share_its_edge() {
        // Sites 0 1 2 along the bottom row and 3 4 5 along the top row of two squares side by side: 0 1 4 3 and 1 2 5 4.
        let mut boundaries = Boundaries::new();
        square(&mut boundaries, 1, [&[0, 1], &[1, 4], &[3, 4], &[0, 3]]);
        square(&mut boundaries, 2, [&[1, 2], &[2, 5], &[4, 5], &[1, 4]]);
        let joined = joints(
            &boundaries,
            &[0, 1],
            &Sites::new(6),
            Partition::Standard(crate::SubdFaces::Merged),
        );
        // Every site is a vertex, found first at the corner of the first face that has it.
        let vertices: Vec<(u32, u32, u8)> = joined.vertices.iter().map(|v| (v.site, v.patch, v.corner)).collect();
        assert_eq!(
            vertices,
            [(0, 0, 0), (1, 0, 1), (2, 1, 1), (3, 0, 3), (4, 0, 2), (5, 1, 2)]
        );
        // Seven edges, numbered by their sites: the one both faces have is one edge, owned by the first face.
        let owners: Vec<(u32, u8)> = joined.edges.iter().map(|e| (e.owner, e.side)).collect();
        assert_eq!(owners, [(0, 0), (0, 3), (1, 0), (0, 1), (1, 1), (0, 2), (1, 2)]);
        let ends: Vec<Option<[u32; 2]>> = joined.edges.iter().map(|e| e.ends).collect();
        assert_eq!(ends, [[0, 1], [0, 3], [1, 2], [1, 4], [2, 5], [3, 4], [4, 5]].map(Some));
        let (right_of_first, left_of_second) = (joined.sides[0][1][0], joined.sides[1][3][0]);
        assert_eq!(right_of_first.edge, 3);
        assert_eq!(left_of_second.edge, 3);
        // The left side is listed against the rising parameter, so the same curve is used backward there.
        assert!(right_of_first.forward && !left_of_second.forward);
        assert_eq!(joined.sides[0][2][0].edge, 5);
        assert!(
            !joined.sides[0][2][0].forward,
            "the top is listed against the rising parameter"
        );
        assert!(joined.sides.iter().all(|face| face.iter().all(|side| side.len() == 1)));
    }

    #[test]
    fn only_a_compact_layout_prefers_a_continuous_side_to_a_smaller_key() {
        let mut boundaries = Boundaries::new();
        boundaries
            .begin_face(3, key(3))
            .chain(0, [0u32, 1, 2], [true; 2], false);
        boundaries.begin_face(3, key(1)).chain(0, [0u32, 1], [true], false);
        boundaries.begin_face(3, key(2)).chain(0, [1u32, 2], [true], false);
        let owners = |partition| {
            let joined = joints(&boundaries, &[0, 1, 2], &Sites::new(3), partition);
            joined.edges.iter().map(|e| e.owner).collect::<Vec<_>>()
        };
        assert_eq!(owners(Partition::Standard(crate::SubdFaces::Merged)), [1, 2]);
        assert_eq!(owners(Partition::Compact), [0, 0]);
    }

    #[test]
    fn a_coarse_side_is_cut_at_the_vertex_a_finer_face_has_on_it() {
        // The coarse face has the side 0 → 1, the two finer faces beside it the halves 0 → m and m → 1.
        let mut sites = Sites::new(4);
        let middle = sites.middle(0, 1);
        let mut boundaries = Boundaries::new();
        for (face, bottom) in [(1, [0u32, 1]), (2, [0, middle]), (3, [middle, 1])] {
            let mut writer = boundaries.begin_face(3, key(face));
            writer.chain(0, bottom, [false], false);
        }
        let joined = joints(
            &boundaries,
            &[0, 1, 2],
            &sites,
            Partition::Standard(crate::SubdFaces::Merged),
        );
        assert_eq!(
            joined.vertices.iter().map(|v| v.site).collect::<Vec<_>>(),
            [0, 1, middle]
        );
        assert_eq!(joined.edges.len(), 2);
        let coarse = &joined.sides[0][0];
        assert_eq!(coarse.len(), 2, "the coarse side has an edge for each half");
        assert_eq!(coarse[0].edge, joined.sides[1][0][0].edge);
        assert_eq!(coarse[1].edge, joined.sides[2][0][0].edge);
        assert_eq!(
            [coarse[0].range, coarse[1].range],
            [Range::new(0.0, 0.5), Range::new(0.5, 1.0)]
        );
        assert!(coarse.iter().all(|use_of| use_of.forward));
    }

    #[test]
    fn a_side_that_closes_without_a_vertex_is_a_ring_edge_and_a_tube_has_two() {
        // The two rings of a tube, around its bottom and its top.
        let mut boundaries = Boundaries::new();
        let mut face = boundaries.begin_face(3, key(1));
        face.chain(0, [0u32, 1, 2], [false; 3], true);
        face.chain(2, [3u32, 4, 5], [false; 3], true);
        let joined = joints(
            &boundaries,
            &[0],
            &Sites::new(6),
            Partition::Standard(crate::SubdFaces::Merged),
        );
        assert!(joined.vertices.is_empty());
        assert_eq!(joined.edges.len(), 2);
        assert!(joined.edges.iter().all(|edge| edge.ends.is_none()));
        let owners: Vec<(u32, u8)> = joined.edges.iter().map(|e| (e.owner, e.side)).collect();
        assert_eq!(owners, [(0, 0), (0, 2)]);
        assert_eq!(joined.sides[0][0][0].range, Range::new(0.0, 3.0));
        assert_eq!(joined.sides[0][2][0].range, Range::new(0.0, 3.0));
        assert!(joined.sides[0][1].is_empty() && joined.sides[0][3].is_empty());
    }

    /// The key of an edge as a list.
    fn canonical(sequence: &[u32], ring: bool) -> Vec<u32> {
        let mut key = vec![0; sequence.len()];
        canonical_into(sequence, ring, &mut key);
        key
    }

    /// The key by its definition: the least list among the sequence and its reverse, and for a ring among their
    /// rotations too.
    fn canonical_by_definition(sequence: &[u32], ring: bool) -> Vec<u32> {
        let reversed: Vec<u32> = sequence.iter().rev().copied().collect();
        let lists: Vec<Vec<u32>> = [sequence, &reversed]
            .iter()
            .flat_map(|list| {
                let rotations = if ring { list.len() } else { 1 };
                (0..rotations).map(|start| (0..list.len()).map(|k| list[(start + k) % list.len()]).collect())
            })
            .collect();
        lists.into_iter().min().expect("a list")
    }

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

    #[test]
    fn the_key_is_the_least_list_of_its_definition_for_every_sequence() {
        let mut random = SplitMix64::new(7);
        for _ in 0..500 {
            // Few different sites, so that rotations and reversals meet equal lists and ties.
            let length = 1 + random.below(9) as usize;
            let sequence: Vec<u32> = (0..length).map(|_| random.below(4) as u32).collect();
            for ring in [false, true] {
                assert_eq!(
                    canonical(&sequence, ring),
                    canonical_by_definition(&sequence, ring),
                    "{sequence:?} {ring}"
                );
            }
        }
    }

    #[test]
    fn pieces_are_grouped_by_key_in_the_order_of_the_keys() {
        // Sequences made in this order: the third is the second reversed, the fourth the first, and a ring that is the
        // fifth rotated.
        let lists: [(&[u32], bool); 6] = [
            (&[4, 9], false),
            (&[2, 6, 7], false),
            (&[7, 6, 2], false),
            (&[9, 4], false),
            (&[3, 1, 2], true),
            (&[2, 3, 1], true),
        ];
        let mut pieces = Pieces {
            list: Vec::new(),
            sequences: Vec::new(),
            anchors: Vec::new(),
        };
        for (sequence, ring) in lists {
            let start = pieces.sequences.len() as u32;
            pieces.sequences.extend_from_slice(sequence);
            pieces.list.push(Piece {
                patch: 0,
                side: 0,
                ring,
                sharp: false,
                t0: 0.0,
                t1: 1.0,
                sequence: [start, pieces.sequences.len() as u32],
                anchors: [0, 0],
            });
        }
        let groups: Vec<Vec<u32>> = KeyedPieces::new(&pieces).groups().map(<[u32]>::to_vec).collect();
        // The open pieces by their keys [2, 6, 7] and [4, 9], then the ring.
        assert_eq!(groups, vec![vec![1, 2], vec![0, 3], vec![4, 5]]);
    }

    #[test]
    fn pieces_whose_first_sites_agree_are_ordered_by_the_whole_key() {
        let lists: [&[u32]; 4] = [&[1, 2, 9], &[1, 2, 5, 9], &[1, 2], &[1, 2, 5, 8]];
        let mut pieces = Pieces {
            list: Vec::new(),
            sequences: Vec::new(),
            anchors: Vec::new(),
        };
        for sequence in lists {
            let start = pieces.sequences.len() as u32;
            pieces.sequences.extend_from_slice(sequence);
            pieces.list.push(Piece {
                patch: 0,
                side: 0,
                ring: false,
                sharp: false,
                t0: 0.0,
                t1: 1.0,
                sequence: [start, pieces.sequences.len() as u32],
                anchors: [0, 0],
            });
        }
        let groups: Vec<Vec<u32>> = KeyedPieces::new(&pieces).groups().map(<[u32]>::to_vec).collect();
        // [1, 2] < [1, 2, 5, 8] < [1, 2, 5, 9] < [1, 2, 9]; the reverse of [1, 2, 9] is the larger list.
        assert_eq!(groups, vec![vec![2], vec![3], vec![1], vec![0]]);
    }
}
