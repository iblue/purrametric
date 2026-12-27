//! Values of a quantity of a face (its curvatures, its normal) over the triangles of its mesh, laid out so densely that
//! whoever draws the mesh shows the quantity of the surface at every pixel, whatever the triangles are: they follow
//! the chord and the angle of a display, not the quantity.
//!
//! The mesh stays what is drawn. Each triangle has a level, the number m of parts its sides are divided into, which
//! cut it into m² small triangles, and the values at the corners and at the middles of the sides of those: the nodes of
//! the lattice of 2m parts per side ([`lattice_nodes`]). Inside a small triangle the value is the quadratic through
//! its six nodes ([`ValueLattice::at`]). A triangle of level 0 has one value.
//!
//! The value at a node is that of the surface at the foot of the node, a point of the flat triangle, on the surface
//! ([`foot_shown`]): what is drawn at a pixel belongs to the place of the surface that lies there, and the two triangles
//! at a side, on one face or on two, take their values at the same places.
//!
//! The level of a triangle is the first at which the quadratics miss the quantity by no more than its tolerance, as
//! judged at the nodes of the next level ([`Refinement`]). All triangles rise level by level together, and where the
//! values of a level would be more than a display takes, those with the largest error over their area rise ([`rising`]).

use std::cmp::{Ordering, Reverse};

use pm_geometry::{SurfaceDerivatives, SurfaceEval};
use pm_numerics::{
    Box2, Comparison, LINEAR_RESOLUTION, Vec2, Vec3, compare_exact, compare_with_tolerance, floored_tolerance,
    larger_exact, total_order_key,
};
use pm_topology::FaceRef;
use pm_trace::{Module, map_slots};

use crate::mesh::FaceMesh;

/// The levels a triangle may have: the parts of its sides. Each is twice the one before, so that the nodes of a level
/// are nodes of every higher one and are evaluated once. The largest, 16, divides the triangle of a display mesh, which
/// is some tens of pixels long, into parts of a few pixels: what no level reproduces, a jump of the quantity inside a
/// triangle, is blurred over no more than such a part.
pub const LATTICE_LEVELS: [u8; 6] = [0, 1, 2, 4, 8, 16];

/// The largest level.
const LARGEST_LEVEL: u8 = LATTICE_LEVELS[LATTICE_LEVELS.len() - 1];

/// The most values the lattices of one answer hold together where triangles above level 1 are among them: 2²¹, the texels
/// of a texture of 1024 × 2048, which every display can hold. They are 16 MiB for a pair of single-precision numbers and
/// 24 MiB for three.
///
/// Where the limit stops triangles from rising, the tolerance does not hold on them. The values at their nodes are still
/// those of the surface; only what is laid between these misses by more. They are the triangles with the smallest error
/// over their area, so what is missed is spread over many small places instead of standing out on one. Nothing in the
/// lattices tells such a triangle from one that meets the tolerance.
pub const LATTICE_MAX_VALUES: usize = 1 << 21;

/// The triangles evaluated and judged as one item of a parallel phase: enough that the work of an item outweighs its
/// bookkeeping, few enough that the triangles of one large face spread over the threads.
const TRIANGLES_PER_ITEM: usize = 32;

/// By how much the miss between the nodes may exceed the largest one at the places where it is judged, the nodes of the
/// lattice twice as fine: the largest value anywhere in a triangle over that at those nodes, for the error of the
/// quadratic through six nodes of any cubic (1.402, at the weights 0.13, 0.17 and 0.70 of the corners), rounded up. The
/// cubic part is what is left of a smooth quantity in small triangles.
const MISS_BEYOND_JUDGED: f64 = 1.41;

/// The number of nodes of a triangle of level `level`: those of the lattice of 2 · `level` parts per side,
/// (2 · `level` + 1) · (`level` + 1); 1 for level 0.
///
/// # Cost
/// O(1).
///
/// # Examples
/// ```
/// use pm_analysis::lattice_nodes;
///
/// // One value; three corners and three middles; the 45 points of a triangle of 8 parts per side.
/// assert_eq!([0, 1, 4].map(lattice_nodes), [1, 6, 45]);
/// ```
pub const fn lattice_nodes(level: u8) -> usize {
    let m = level as usize;
    (2 * m + 1) * (m + 1)
}

/// The place of the node (a, b) among the nodes of the lattice of `parts` parts per side: a parts towards corner 1 and
/// b towards corner 2, row by row in b, in a row by a.
fn node_index(parts: usize, [a, b]: [usize; 2]) -> usize {
    // Before row b lie the rows 0 to b − 1 with parts + 1, parts, … nodes.
    b * (parts + 1) - b * b.saturating_sub(1) / 2 + a
}

/// The nodes of the lattice of `parts` parts per side, in their order ([`node_index`]).
fn nodes(parts: usize) -> impl Iterator<Item = [usize; 2]> {
    (0..=parts).flat_map(move |b| (0..=parts - b).map(move |a| [a, b]))
}

/// The six nodes of a triangle of level `level` whose values make the one at the place `at`, each with its weight:
/// the corners and the middles of the sides of the small triangle there, by the quadratic Lagrange polynomials.
///
/// # Parameters
/// - `level`: the level.
/// - `at`: the weights of corner 1 and of corner 2 at the place; corner 0 has the rest.
///
/// # Returns
/// The nodes on the lattice of 2 · `level` parts per side, with weights that add up to 1; for level 0 its one node.
fn stencil(level: u8, at: [f64; 2]) -> [([usize; 2], f64); 6] {
    if level == 0 {
        let mut one = [([0, 0], 0.0); 6];
        one[0].1 = 1.0;
        return one;
    }
    let m = usize::from(level);
    let [x, y] = at.map(|w| w * m as f64);
    // The cell of the place; one on the far side of the triangle belongs to the cell before it.
    let column = (x.floor() as usize).min(m - 1);
    let row = (y.floor() as usize).min(m - 1 - column);
    let (f, g) = (x - column as f64, y - row as f64);
    let beyond_diagonal = compare_exact(
        f + g,
        1.0,
        "the half of a cell a place lies in; both give the same value on their common side",
    ) == Ordering::Greater;
    // The upper half of a cell is the lower one turned by half a turn about the middle of the diagonal.
    let turned = beyond_diagonal && column + row + 2 <= m;
    let (w1, w2) = if turned { (1.0 - f, 1.0 - g) } else { (f, g) };
    let w0 = 1.0 - w1 - w2;
    let node = |a: usize, b: usize| {
        if turned {
            [2 * column + 2 - a, 2 * row + 2 - b]
        } else {
            [2 * column + a, 2 * row + b]
        }
    };
    let corner = |w: f64| w * (2.0 * w - 1.0);
    let middle = |v: f64, w: f64| 4.0 * v * w;
    [
        (node(0, 0), corner(w0)),
        (node(2, 0), corner(w1)),
        (node(0, 2), corner(w2)),
        (node(1, 0), middle(w0, w1)),
        (node(1, 1), middle(w1, w2)),
        (node(0, 1), middle(w2, w0)),
    ]
}

/// The sum of `N` numbers per node, each with the weight of its node.
fn weighted<const N: usize>(terms: impl Iterator<Item = ([f64; N], f64)>) -> [f64; N] {
    terms.fold([0.0; N], |sum, (value, weight)| {
        std::array::from_fn(|k| sum[k] + value[k] * weight)
    })
}

/// The values of a quantity of `N` numbers over the triangles of the mesh of one face.
///
/// Invariants: `levels` has one entry per triangle of the mesh, in the order of its triangles, each one of
/// [`LATTICE_LEVELS`]; `values` holds the nodes of the triangles one triangle after the other, [`lattice_nodes`] of its
/// level each. The node a parts towards corner 1 and b parts towards corner 2, of 2 · level parts per side, stands
/// behind those of the rows below b and those of its row with a smaller a. Established by [`lattices_of`].
///
/// # Cost
/// A byte per triangle and 8 · `N` bytes per node.
#[derive(Clone, Debug, PartialEq)]
pub struct ValueLattice<const N: usize> {
    /// The level of each triangle.
    pub levels: Vec<u8>,
    /// The values at the nodes.
    pub values: Vec<[f64; N]>,
}

impl<const N: usize> ValueLattice<N> {
    /// The value a display shows at a place of a triangle: the quadratic through the six nodes of the small triangle
    /// the place lies in.
    ///
    /// # Parameters
    /// - `triangle`: the number of the triangle in the mesh.
    /// - `at`: the weights (barycentric coordinates) of its corners 1 and 2 at the place; corner 0 has the rest.
    ///
    /// # Returns
    /// The value.
    ///
    /// # Preconditions
    /// The mesh has the triangle; the weights are not negative and add up to at most 1.
    ///
    /// # Cost
    /// O(`triangle`) to find its nodes.
    ///
    /// # Examples
    /// ```
    /// use pm_analysis::ValueLattice;
    ///
    /// // One triangle of level 1 with the values of x² at its corners (0, 1, 0) and the middles of its sides, x the
    /// // weight of corner 1: row by row 0, ¼, 1 along the side to corner 1, then 0, ¼, then corner 2.
    /// let values = [0.0, 0.25, 1.0, 0.0, 0.25, 0.0].map(|v| [v]).to_vec();
    /// let lattice = ValueLattice { levels: vec![1], values };
    /// assert!((lattice.at(0, [0.3, 0.6])[0] - 0.09).abs() < 1e-15);
    /// ```
    pub fn at(&self, triangle: usize, at: [f64; 2]) -> [f64; N] {
        let first: usize = self.levels[..triangle].iter().map(|&level| lattice_nodes(level)).sum();
        let level = self.levels[triangle];
        let parts = 2 * usize::from(level);
        weighted(
            stencil(level, at)
                .into_iter()
                .map(|(node, weight)| (self.values[first + node_index(parts, node)], weight)),
        )
    }
}

/// A quantity of `N` numbers of the faces that lattices are made of.
pub(crate) trait Quantity<const N: usize>: Sync {
    /// The highest order of the derivatives of the surface the quantity is made of, at least 1.
    const ORDER: usize;

    /// The one value of the quantity over all of `face` where the type of its surface proves it constant.
    fn constant(&self, face: FaceRef<'_>) -> Option<[f64; N]>;

    /// The value on `face` at `uv`, where its surface has the derivatives `at` up to [`Quantity::ORDER`].
    fn value(&self, face: FaceRef<'_>, uv: Vec2, at: &SurfaceDerivatives) -> [f64; N];

    /// By how many times its tolerance the value `drawn`, laid between nodes, misses the value `exact` of the surface.
    fn miss(&self, drawn: [f64; N], exact: [f64; N]) -> f64;
}

/// A face with the mesh its lattice is laid over.
pub type Meshed<'a> = (FaceRef<'a>, &'a FaceMesh);

/// The mesh of a face, prepared for asking a quantity at the nodes of its triangles.
struct Sampled<'a, Q, const N: usize> {
    face: FaceRef<'a>,
    mesh: &'a FaceMesh,
    quantity: &'a Q,
    /// The value over the whole face where it is constant.
    constant: Option<[f64; N]>,
    /// Where the feet of drawn points are held ([`foot_shown`]).
    region: Box2,
}

impl<'a, Q: Quantity<N>, const N: usize> Sampled<'a, Q, N> {
    fn new((face, mesh): Meshed<'a>, quantity: &'a Q) -> Sampled<'a, Q, N> {
        let mut region = Box2::from_points(mesh.uvs.iter().copied());
        // Along a period the surface goes on beyond every triangle.
        let (around_u, around_v) = face.surface().periods();
        if around_u.is_some() {
            (region.min.x, region.max.x) = (f64::NEG_INFINITY, f64::INFINITY);
        }
        if around_v.is_some() {
            (region.min.y, region.max.y) = (f64::NEG_INFINITY, f64::INFINITY);
        }
        Sampled {
            face,
            mesh,
            quantity,
            constant: quantity.constant(face),
            region,
        }
    }

    /// The point of the flat triangle `triangle` at `node` of the lattice of `parts` parts per side, the (u, v) that lies
    /// as far between those of its corners, and the distance between the corners the point lies between: on a side its
    /// length, 0 at a corner.
    ///
    /// Both are laid from the corner that comes first in the mesh, of the corners with a weight: the two triangles at a
    /// side get the same numbers for a point of it, bit for bit, and a coordinate all these corners share stays that
    /// number, so that a point of a side along the end of a surface or along a pole lies on it.
    fn drawn(&self, triangle: usize, [a, b]: [usize; 2], parts: usize) -> (Vec3, Vec2, f64) {
        let corners = &self.mesh.triangles[3 * triangle..3 * triangle + 3];
        let mut weighted = [(corners[0], parts - a - b), (corners[1], a), (corners[2], b)];
        weighted.sort_unstable_by_key(|&(corner, weight)| (weight == 0, corner));
        let place = |corner: u32| (self.mesh.points[corner as usize], self.mesh.uvs[corner as usize]);
        let (p0, uv0) = place(weighted[0].0);
        weighted[1..].iter().filter(|&&(_, weight)| weight != 0).fold(
            (p0, uv0, 0.0),
            |(p, uv, reach), &(corner, weight)| {
                let share = weight as f64 / parts as f64;
                let (to, to_uv) = place(corner);
                let apart = larger_exact(reach, to.dist(p0), "lengths of sides, a scale; a tie changes nothing");
                (p + (to - p0) * share, uv + (to_uv - uv0) * share, apart)
            },
        )
    }

    /// The value the surface has where `node` of the lattice of `parts` parts per side of `triangle` is drawn.
    fn value(&self, triangle: usize, node: [usize; 2], parts: usize) -> [f64; N] {
        if let Some(value) = self.constant {
            return value;
        }
        let (p, uv, reach) = self.drawn(triangle, node, parts);
        let (uv, at) = foot_shown(self.face, self.region, (p, uv), reach, Q::ORDER);
        self.quantity.value(self.face, uv, &at)
    }

    /// The area of `triangle` in space.
    fn area(&self, triangle: usize) -> f64 {
        let corner = |k: usize| self.mesh.points[self.mesh.triangles[3 * triangle + k] as usize];
        (corner(1) - corner(0)).cross(corner(2) - corner(0)).length() / 2.0
    }

    /// How far the triangle `triangle` misses the quantity at `level`, judged at the nodes `fine` of the lattice of `parts`
    /// parts per side, which the lattice of the level is a part of: the largest miss in tolerances, and the mean one times
    /// the area of the triangle.
    fn judged(&self, triangle: usize, level: u8, fine: &[[f64; N]], parts: usize) -> (f64, f64) {
        // A node of the level lies that many nodes of the finer lattice from the next.
        let step = if level == 0 {
            parts
        } else {
            parts / (2 * usize::from(level))
        };
        let (mut worst, mut sum, mut judged) = (0.0, 0.0, 0_usize);
        for (node, &exact) in nodes(parts).zip(fine) {
            if level != 0 && node.iter().all(|n| n % step == 0) {
                continue;
            }
            let drawn = weighted(
                stencil(level, node.map(|n| n as f64 / parts as f64))
                    .into_iter()
                    .map(|([a, b], weight)| (fine[node_index(parts, [a * step, b * step])], weight)),
            );
            let miss = MISS_BEYOND_JUDGED * self.quantity.miss(drawn, exact);
            worst = larger_exact(
                worst,
                miss,
                "measures of misses, the largest of which counts; a tie changes nothing",
            );
            sum += miss;
            judged += 1;
        }
        (worst, sum / judged as f64 * self.area(triangle))
    }

    /// The triangle `triangle` at level 0 where one value is enough, at level 1 else.
    ///
    /// # Cost
    /// The 15 nodes of level 2; none on a face of a constant quantity.
    fn begun(&self, triangle: usize) -> Refinement<N> {
        if let Some(value) = self.constant {
            return Refinement {
                level: 0,
                values: vec![value],
                missing: None,
            };
        }
        let [flat, first, next, ..] = LATTICE_LEVELS;
        let parts = 2 * usize::from(next);
        let fine: Vec<[f64; N]> = nodes(parts).map(|node| self.value(triangle, node, parts)).collect();
        if is_met(self.judged(triangle, flat, &fine, parts).0) {
            return Refinement {
                level: flat,
                values: vec![fine[0]],
                missing: None,
            };
        }
        let step = parts / (2 * usize::from(first));
        let values = nodes(2 * usize::from(first))
            .map(|node| fine[node_index(parts, node.map(|n| n * step))])
            .collect();
        let (worst, over_area) = self.judged(triangle, first, &fine, parts);
        Refinement {
            level: first,
            values,
            missing: (!is_met(worst)).then_some((over_area, fine)),
        }
    }

    /// What the triangle `triangle` misses at `level`, with the values `values` at its nodes ([`Refinement::missing`]).
    ///
    /// # Cost
    /// The nodes the next level has more; none at the largest level.
    fn missing(&self, triangle: usize, level: u8, values: &[[f64; N]]) -> Option<(f64, Vec<[f64; N]>)> {
        if level == LARGEST_LEVEL {
            return None;
        }
        let coarse = 2 * usize::from(level);
        let parts = 2 * coarse;
        let fine: Vec<[f64; N]> = nodes(parts)
            .map(|node| {
                if node.iter().all(|n| n % 2 == 0) {
                    values[node_index(coarse, node.map(|n| n / 2))]
                } else {
                    self.value(triangle, node, parts)
                }
            })
            .collect();
        let (worst, over_area) = self.judged(triangle, level, &fine, parts);
        (!is_met(worst)).then_some((over_area, fine))
    }
}

/// Whether a miss, in tolerances, lies within the tolerance.
fn is_met(miss: f64) -> bool {
    compare_exact(
        miss,
        1.0,
        "a miss measured in tolerances against one of them: the tolerance is what is allowed, a tie meets it",
    ) != Ordering::Greater
}

/// The most steps towards the foot of a drawn point ([`foot_shown`]). The start lies up to some chords of the mesh from
/// the foot along the surface. A step on the tangent plane leaves of that distance about the share κ · d, κ the
/// curvature and d the height of the surface over the triangle, and what the bend of the parameter lines adds; for a
/// display mesh that is a hundredth. Two steps so leave a ten-thousandth of a few chords, over which no quantity changes
/// visibly.
const FOOT_STEPS: usize = 2;

/// How far from the foot of a drawn point its place on the surface may lie ([`foot_shown`]), as a share of the distance
/// between the corners the point lies between: a five-thousandth. The value of a quantity that runs through all its
/// colours over one triangle is off there by a tenth of the tolerance of a curvature map, and a normal that turns over
/// one triangle by the angle of a display mesh by about a tenth of its tolerance.
const FOOT_SHARE: f64 = 2e-4;

/// The place of the surface of `face` that a point of its mesh shows: the foot of the drawn point on the surface, and the
/// derivatives of the surface there up to `order`.
///
/// The (u, v) laid between those of the corners as the point is between the corners is a place near the foot, but not the
/// foot: the parameters run unevenly over a triangle. On an analytic surface the foot has a closed form
/// ([`pm_geometry::Surface::uv_of`]). On every other it is found from that place by at most [`FOOT_STEPS`] steps of Newton
/// on the tangent plane ([`SurfaceDerivatives::tangent_step_to`]), without a search, until the next step is at most
/// [`FOOT_SHARE`] of `reach`. The foot is held in `region`, in which the face lies: beside an edge at the end of the
/// surface it is the place on that end. The steps end at the last place where the surface has no tangent plane (a pole)
/// or the next place is no nearer to the point; the laid (u, v) itself is the place where that is so for the first step,
/// and where the point lies on the surface there (a corner, or a side along a pole, whose points have their own
/// directions of the normal at the apex of a cone).
///
/// # Parameters
/// - `face`: the face.
/// - `region`: the range of the (u, v) of its mesh, without end along a period.
/// - `(p, uv)`: the drawn point, on a triangle of the mesh, and the (u, v) laid between those of its corners.
/// - `reach`: the distance between the corners the point lies between.
/// - `order`: the order of the derivatives, at least 1.
///
/// # Cost
/// One evaluation of the derivatives where the point lies on the surface at `uv`, two on an analytic surface, at most
/// 1 + [`FOOT_STEPS`] on every other, mostly two.
fn foot_shown(
    face: FaceRef<'_>,
    region: Box2,
    (p, uv): (Vec3, Vec2),
    reach: f64,
    order: usize,
) -> (Vec2, SurfaceDerivatives) {
    let surface = face.surface();
    let at = |uv: Vec2| (uv, surface.derivatives(uv.x, uv.y, order));
    let mut here = at(region.held(uv));
    if here.1.at(0, 0).coincides(p, LINEAR_RESOLUTION) {
        return here;
    }
    if let Some(foot) = surface.uv_of(p, here.0) {
        return at(region.held(foot));
    }
    let near = floored_tolerance(FOOT_SHARE * reach);
    for _ in 0..FOOT_STEPS {
        let Some(step) = here.1.tangent_step_to(p) else {
            break;
        };
        match compare_with_tolerance(here.1.image(step).length(), 0.0, near) {
            Comparison::Less | Comparison::Within => break,
            Comparison::Greater => {}
        }
        let next = at(region.held(here.0 + step));
        match compare_with_tolerance(next.1.at(0, 0).dist(p), here.1.at(0, 0).dist(p), LINEAR_RESOLUTION) {
            Comparison::Less | Comparison::Within => here = next,
            Comparison::Greater => break,
        }
    }
    here
}

/// A triangle on its way to its level.
struct Refinement<const N: usize> {
    /// Its level so far.
    level: u8,
    /// The values at the nodes of the level.
    values: Vec<[f64; N]>,
    /// Where the values between them miss the tolerance and a higher level is left: the error over the area, and the
    /// values at the nodes of the next level.
    missing: Option<(f64, Vec<[f64; N]>)>,
}

/// Which triangles rise to the next level, of those that miss the tolerance, given as pairs of their number and their
/// error over their area: all where at most `room` do, else those with the largest errors. It depends on the errors alone,
/// not on the order of the triangles: those with the same error rise together or not at all.
///
/// The error counts over the area, as it is seen, and as a mean over the triangle: a kink or a jump, whose narrow strip no
/// level clears, so does not come before errors that a level takes away.
///
/// # Cost
/// O(n log n) for n triangles, only where they are more than `room`.
fn rising(missing: Vec<(usize, f64)>, room: usize) -> Vec<usize> {
    let mut largest: Vec<Reverse<i64>> = Vec::new();
    if missing.len() > room {
        largest = missing
            .iter()
            .map(|&(_, error)| Reverse(total_order_key(error)))
            .collect();
        largest.sort_unstable();
    }
    // The largest error there is no room for.
    let left = largest.get(room).copied();
    missing
        .into_iter()
        .filter(|&(_, error)| left.is_none_or(|left| Reverse(total_order_key(error)) < left))
        .map(|(triangle, _)| triangle)
        .collect()
}

/// The lattices of `quantity` over the meshes of `faces`, in their order: every triangle at the first of the
/// [`LATTICE_LEVELS`] at which the values between its nodes miss the quantity by at most its tolerance, or at the largest.
/// Where the triangles that would rise to a level bring the values to more than `most`, only those with the largest error
/// over their area do ([`rising`]). A triangle that needs more than one value has at least those of level 1, also where
/// that takes more than `most`.
///
/// # Preconditions
/// Each mesh is one of its face.
///
/// # Cost
/// Per triangle that ends at level m the nodes of level 2m (at least those of level 2, at most those of the largest
/// level), each once; none on a face of a constant quantity. A node takes up to three evaluations of the derivatives of
/// [`Quantity::ORDER`]. Spread over the threads. While they are made, the lattices hold for every triangle that may still
/// rise the values of its next level besides, about four times those it has.
pub(crate) fn lattices_of<Q: Quantity<N>, const N: usize>(
    faces: &[Meshed<'_>],
    quantity: &Q,
    most: usize,
) -> Vec<ValueLattice<N>> {
    let sampled: Vec<Sampled<'_, Q, N>> = faces.iter().map(|&meshed| Sampled::new(meshed, quantity)).collect();
    let triangles: Vec<(usize, usize)> = faces
        .iter()
        .enumerate()
        .flat_map(|(f, (_, mesh))| (0..mesh.triangles.len() / 3).map(move |t| (f, t)))
        .collect();
    let mut refined: Vec<Refinement<N>> = map_slots(
        Module::Analysis,
        &triangles.chunks(TRIANGLES_PER_ITEM).collect::<Vec<_>>(),
        |chunk| chunk.iter().map(|&(f, t)| sampled[f].begun(t)).collect::<Vec<_>>(),
    )
    .into_iter()
    .flatten()
    .collect();
    for pair in LATTICE_LEVELS[1..].windows(2) {
        let (level, next) = (pair[0], pair[1]);
        let held: usize = refined.iter().map(|r| r.values.len()).sum();
        let missing: Vec<(usize, f64)> = refined
            .iter()
            .enumerate()
            .filter_map(|(i, r)| r.missing.as_ref().map(|&(error, _)| (i, error)))
            .collect();
        let room = most.saturating_sub(held) / (lattice_nodes(next) - lattice_nodes(level));
        let risen = rising(missing, room);
        for &i in &risen {
            let (_, values) = refined[i]
                .missing
                .take()
                .expect("a triangle that rises misses the tolerance");
            (refined[i].level, refined[i].values) = (next, values);
        }
        // What does not rise now stays where it is: its level is behind the ones to come.
        for stays in &mut refined {
            stays.missing = None;
        }
        let missing = map_slots(
            Module::Analysis,
            &risen.chunks(TRIANGLES_PER_ITEM).collect::<Vec<_>>(),
            |chunk| {
                chunk
                    .iter()
                    .map(|&i| {
                        let (f, t) = triangles[i];
                        sampled[f].missing(t, next, &refined[i].values)
                    })
                    .collect::<Vec<_>>()
            },
        );
        for (&i, missing) in risen.iter().zip(missing.into_iter().flatten()) {
            refined[i].missing = missing;
        }
    }
    let mut refined = refined.into_iter();
    faces
        .iter()
        .map(|(_, mesh)| {
            let of_face: Vec<Refinement<N>> = refined.by_ref().take(mesh.triangles.len() / 3).collect();
            ValueLattice {
                levels: of_face.iter().map(|r| r.level).collect(),
                values: of_face.into_iter().flat_map(|r| r.values).collect(),
            }
        })
        .collect()
}

#[cfg(test)]
#[path = "value_lattice_tests.rs"]
mod tests;
