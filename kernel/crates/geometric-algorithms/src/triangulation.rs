//! The constrained Delaunay triangulation of a region bounded by polygons (outer boundaries and holes), with the
//! insertion of further points for refinement. The region lies in a plane, or in a plane that closes along one or both
//! of its axes: unrolled, a strip around a cylinder or a torus.
//!
//! Built incrementally: first triangles around all points, then every point inserted with flips to the Delaunay
//! triangulation, in rounds spread over the input and along a curve within each ([`insertion_order`]), then every
//! side of the polygons forced into it by flipping the sides it crosses out of its way and
//! the sides this makes back to the Delaunay criterion, then the triangles classified by the parity of the polygon
//! sides crossed from the outside. A region is what lies inside an odd number of polygons, so the orientation of the
//! polygons does not matter and a side that occurs twice (a slit) bounds nothing. A plane that closes along both axes
//! has no outside: there the region lies left of the polygons in their direction.
//!
//! **A plane that closes.** Where the plane closes along an axis with the period P, the point one period on is the
//! same point. A vertex is then one point on every sheet (every copy of the period), and a triangle names for each of
//! its corners the sheet it takes it from, so that the corners so placed are the triangle in the plane. A side may join
//! two sheets like any other side; nothing marks where a period begins. A side and a triangle are known by their place
//! (a triangle and the index of its side), never by the vertices at their ends: with few points around a period two
//! sides may join the same two vertices, and a triangle may have one vertex at two of its corners.
//!
//! All decisions are made by the exact predicates, so the result is a function of the input on every platform. Along
//! an axis that closes, the period and every coordinate are whole multiples of one step
//! ([`Triangulation::rounded_period`]), so that a point a few periods on is exact in the numbers of the machine and
//! every predicate decides the same on every sheet. The triangulation lies in a plane without units; whoever calls it
//! (e.g. a tessellation in the parameter plane of a surface) decides what is fine enough.

use std::cmp::Ordering;
use std::collections::VecDeque;

use pm_numerics::{Box2, Vec2, compare_exact, equal_exact, in_circle, larger_exact, orient};

/// No side: across a side on the rim of the triangulation.
const NONE: u32 = u32::MAX;

/// The points beyond the input around which a triangulation in a plane begins: the corners of a triangle.
const ENCLOSING: u32 = 3;

/// The points of each of the two rings beyond the input between which a triangulation begins in a plane that closes
/// along one axis: three, the fewest whose sides are three different sides around the period.
const RING: usize = 3;

/// How far the points beyond the input lie from it, in multiples of the larger side of its box (in a plane that closes
/// along one axis: of the larger of its extent across and the period). Every factor above 2 encloses the box; 16 keeps
/// the triangles at these points far from the input. Exact predicates make a larger factor cost no accuracy; it only
/// has to be finite.
const ENCLOSING_FACTOR: f64 = 16.0;

/// The steps into which the power of two below a period is divided: 2⁵⁰. A coordinate up to eight times that power of
/// two is then a whole number of steps below 2⁵³, exact in a double, so that every point within four periods of the
/// origin moves by whole periods without rounding. The step is about 10⁻¹⁵ of the period.
const PERIOD_STEPS: f64 = 1_125_899_906_842_624.0;

/// How many periods from the origin a point of a plane that closes may lie along the axis of the period: within them a
/// coordinate on the grid of the period is exact (see [`PERIOD_STEPS`]).
const PERIOD_REACH: f64 = 4.0;

/// The sheets from −[`EXACT_SHEETS`] up to, but without, [`EXACT_SHEETS`] hold points within [`PERIOD_REACH`] periods
/// of the origin: a point of the first period moved by that many periods is exact.
const EXACT_SHEETS: i8 = 4;

/// How many sheets either way a side that takes the place of a side crossed by a forced segment is looked for across
/// that segment: the side joins two corners of two triangles the segment crosses, each of which spans a period at
/// most, so that it lies within two periods of the segment.
const FORCED_SHEETS: i8 = 2;

/// The cells per axis of the grid whose Hilbert curve orders the points of a round of insertions, as a power of two:
/// 2¹⁶. Points nearer than a 65536th of the extent of the input fall into one cell and follow each other in the order
/// of the input, a walk of a few triangles; the place of a cell along the curve fits 32 bits.
const CURVE_ORDER: u32 = 16;

/// 2⁶⁴ over the golden ratio, rounded to an odd number. The products of the whole numbers with it, taken modulo 2⁶⁴,
/// are spread evenly over the numbers of 64 bits (the fractional parts of the multiples of the golden ratio are),
/// with no regularity that the order of the points of a polygon could share: the leading zeros of a product are a
/// number that is 0 for half of the indices, 1 for a quarter, 2 for an eighth and so on.
const ROUND_SPREAD: u64 = 0x9E37_79B9_7F4A_7C15;

/// The number of a side for which none is kept: no number at all, which no owner keeps.
const NOT_KEPT: f64 = f64::NAN;

/// The sheet of a corner or a move between sheets: whole periods along x and along y; 0 along an axis that does not
/// close.
pub type Sheet = [i8; 2];

/// The place along the Hilbert curve of the cell (x, y) of a grid of 2^`order` cells per axis: the cells in the order
/// in which the curve passes them, each next to the one before.
///
/// The curve passes the quarters of the square in the order lower left, upper left, upper right, lower right, and
/// each quarter by the same curve, mirrored at the main diagonal in the lower left one and at the other diagonal in
/// the lower right one, so that it enters and leaves every quarter beside the next.
///
/// # Preconditions
/// `order` ≤ 16, so that the place fits 32 bits; `x` and `y` are below 2^`order`.
fn place_along_curve(order: u32, mut x: u32, mut y: u32) -> u32 {
    let side = 1u32 << order;
    let mut place = 0;
    let mut half = side >> 1;
    while half > 0 {
        let (right, upper) = (x & half != 0, y & half != 0);
        let quarter = match (right, upper) {
            (false, false) => 0,
            (false, true) => 1,
            (true, true) => 2,
            (true, false) => 3,
        };
        place += quarter * half * half;
        if !upper {
            if right {
                (x, y) = (side - 1 - x, side - 1 - y);
            }
            (x, y) = (y, x);
        }
        half >>= 1;
    }
    place
}

/// The order in which the points of an input are inserted, as their indices: in rounds, the first of a point or two
/// and each further one about twice as many as the one before, the points of a round along the Hilbert curve of a
/// grid over the box of the input ([`CURVE_ORDER`]); points of one round in one cell in the order of the input.
///
/// A round is spread evenly over the input ([`ROUND_SPREAD`]), so that the points inserted so far are everywhere
/// about as dense as the input and an insertion flips a few sides, also where the input lists one long row of points
/// before the row opposite it; the curve leads from a point to one near it, so that the walk to the next point is
/// short.
///
/// # Cost
/// O(n · log n) for the sort; one allocation.
fn insertion_order(points: &[Vec2]) -> Vec<u32> {
    let bounds = Box2::from_points(points.iter().copied());
    let (lo, width) = if bounds.is_empty() {
        (Vec2::ZERO, Vec2::ZERO)
    } else {
        (bounds.min, bounds.max - bounds.min)
    };
    let cells = 1u32 << CURVE_ORDER;
    // The cell of a coordinate; the conversion takes a quotient without a value (an extent of 0) as 0 and cuts one
    // beyond the range off at its end.
    let cell = |x: f64, lo: f64, width: f64| (((x - lo) / width * f64::from(cells)) as u32).min(cells - 1);
    // As many rounds as the number of points has binary digits: the first one then holds a point or two.
    let rounds = usize::BITS - points.len().leading_zeros();
    let mut keyed: Vec<(u32, u32, u32)> = points
        .iter()
        .enumerate()
        .map(|(k, p)| {
            let before_last = (k as u64).wrapping_mul(ROUND_SPREAD).leading_zeros();
            let round = rounds.saturating_sub(1).saturating_sub(before_last);
            let place = place_along_curve(CURVE_ORDER, cell(p.x, lo.x, width.x), cell(p.y, lo.y, width.y));
            (round, place, k as u32)
        })
        .collect();
    keyed.sort_unstable();
    keyed.into_iter().map(|(_, _, k)| k).collect()
}

/// The sum of two moves between sheets.
fn moved(a: Sheet, b: Sheet) -> Sheet {
    [a[0] + b[0], a[1] + b[1]]
}

/// The move from sheet `b` to sheet `a`.
fn against(a: Sheet, b: Sheet) -> Sheet {
    [a[0] - b[0], a[1] - b[1]]
}

/// The side `i` of triangle `t` as one number.
fn place(t: u32, i: usize) -> u32 {
    t * 3 + i as u32
}

/// The triangle and the index of the side that [`place`] made one number of.
fn placed_at(side: u32) -> (u32, usize) {
    (side / 3, (side % 3) as usize)
}

/// What a side of a triangle is.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum Side {
    /// An inner side, free to flip.
    Interior,
    /// A side of a polygon that only its owner moves, through a point it names ([`Triangulation::bend_side`]), e.g. a
    /// boundary shared with a neighbour.
    Fixed,
    /// A side of a polygon that refinement may split at any of its points ([`Triangulation::put_on_side`]), e.g. a
    /// side along a pole of a surface.
    Splittable,
}

/// A polygon of the input: `points[i]` to `points[i + 1]`, the last back to the first.
///
/// In a plane that closes, a point may be given on another sheet than its coordinates say (`sheets`), and the polygon
/// may close on another sheet than it began on (`turns`): its last side then ends at its first point that many periods
/// on, as the rim of a strip around a cylinder does.
///
/// Invariant: `splittable` has one entry per side, `splittable[i]` for the side from `points[i]`; `sheets` is empty or
/// has one entry per point. Established by the caller.
#[derive(Clone, Debug, PartialEq, Default)]
pub struct Polygon {
    /// The corners in order.
    pub points: Vec<Vec2>,
    /// Per side, whether refinement may split it.
    pub splittable: Vec<bool>,
    /// Per corner the periods along x and y by which it lies beyond its coordinates; empty for none.
    pub sheets: Vec<[i32; 2]>,
    /// The periods along x and y by which the polygon closes beyond its first point; 0 for a closed polygon.
    pub turns: [i32; 2],
}

impl Polygon {
    /// The closed polygon through `points` in a plane, every side to be split by refinement or none.
    pub fn closed(points: Vec<Vec2>, splittable: bool) -> Polygon {
        Polygon {
            splittable: vec![splittable; points.len()],
            points,
            sheets: Vec::new(),
            turns: [0, 0],
        }
    }

    /// The winding number of the polygon around `p`: how often it turns counterclockwise around the point, negative
    /// for clockwise turns, 0 outside. Counted by the crossings of the sides with the ray from `p` towards +x, a side
    /// that starts on the ray's height counting as above it, so that a corner on the ray counts once. A point on a
    /// side gets the count of one of its two neighbourhoods.
    ///
    /// The heights are coordinates of the input, compared exactly by the half-open rule of the ray; the side of the
    /// point against a side of the polygon is the exact orientation ([`orient`]), like every decision of the
    /// triangulation, which has no tolerance.
    ///
    /// # Preconditions
    /// The polygon is closed in a plane: no sheets and no turns.
    ///
    /// # Cost
    /// O(corners), no allocation.
    pub fn winding(&self, p: Vec2) -> i32 {
        assert!(
            self.sheets.is_empty() && self.turns == [0, 0],
            "the winding number is that of a closed polygon in a plane"
        );
        let n = self.points.len();
        let mut winding = 0;
        let above = |y: f64| {
            compare_exact(
                y,
                p.y,
                "heights of input points against that of the ray, half-open: one at its height counts as below it",
            ) == Ordering::Greater
        };
        for i in 0..n {
            let (a, b) = (self.points[i], self.points[(i + 1) % n]);
            let side = orient(a, b, p);
            if !above(a.y) {
                if above(b.y) && side == Ordering::Greater {
                    winding += 1;
                }
            } else if !above(b.y) && side == Ordering::Less {
                winding -= 1;
            }
        }
        winding
    }
}

/// Why a region cannot be triangulated. A failure of the input, not a bug.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum TriangulationError {
    /// Two sides of the polygons cross, or a corner lies inside another side.
    Crossing,
    /// The polygons bound no region of a plane that closes: a way that crosses them an even number of times leads from
    /// inside to outside, as around a strip with a rim on one side only.
    Open,
}

/// A side of a polygon in the triangulation: how often the polygons contain it, and whether refinement may split it.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Default)]
struct Constraint {
    count: u8,
    splittable: bool,
}

impl Constraint {
    /// This constraint with the occurrences of `other` added; a side that is fixed for one polygon stays fixed.
    fn with(self, other: Constraint) -> Constraint {
        Constraint {
            count: self.count.saturating_add(other.count),
            splittable: if self.count == 0 {
                other.splittable
            } else {
                self.splittable && other.splittable
            },
        }
    }
}

/// A vertex on a sheet.
type OnSheet = (u32, Sheet);

/// Where a point lies relative to a triangle that contains it.
enum Location {
    /// At this corner.
    Corner(u32),
    /// On the side with this index.
    OnSide(usize),
    /// Strictly inside.
    Inside,
}

/// Where the insertion of a segment from a vertex begins.
enum Start {
    /// The segment leaves the vertex, corner `k` of triangle `t`, through the triangle and crosses its side opposite:
    /// (t, k).
    Through(u32, usize),
    /// The segment runs along the side `i` of triangle `t`, which begins at the vertex, up to the vertex at its other
    /// end, which lies on the sheet given against the first: (t, i, vertex, sheet).
    Along(u32, usize, u32, Sheet),
}

/// One side of the triangles an operation replaces that the triangles it makes keep: the side as it was, the side that
/// takes its place, the side that lay across it, its constraint and the number kept for it.
struct Kept {
    old: u32,
    new: u32,
    across: u32,
    constraint: Constraint,
    number: f64,
}

/// What a way through the triangulation may not cross ([`Triangulation::travel`]).
#[derive(Clone, Copy, PartialEq, Eq)]
enum Stops {
    /// A side of a polygon.
    Polygons,
    /// Nothing but the rim of the triangulation.
    Nothing,
}

/// Where a way through the triangulation ended ([`Triangulation::travel`]).
enum Travel {
    /// The triangle holding the point, the point among its corners as placed, and the move of the sheets from the
    /// triangle the way began in.
    Reached(u32, Vec2, Sheet),
    /// The way came to a side it may not cross.
    Blocked,
}

/// The triangulation.
///
/// Invariants: the alive triangles tile the plane between the points beyond the input (the enclosing triangle, the two
/// rings of a strip, the whole of a plane that closes along both axes), each counterclockwise with its corners placed
/// on their sheets; `links[t][i]` is the side across side i of t (the side opposite corner i), which names side i of t
/// in turn and runs between the same two points the other way; a side of a polygon carries the same constraint from
/// both triangles; every alive triangle is constrained Delaunay (no corner of a neighbour across an inner side lies
/// inside its circle); `inside` is the parity of the polygon sides between the triangle and the outside; every
/// coordinate along an axis that closes is a whole multiple of its step, in [0, period); the number kept for a side
/// is the same from both of its triangles. Established by [`Triangulation::new`] and [`Triangulation::closing`] and
/// kept by the insertions.
///
/// # Cost
/// Per point about two triangles of 66 bytes plus the point; construction O(n · log n) for the order of the n points,
/// each then a short walk and a few flips ([`insertion_order`]), and O(k²) per side of a polygon for the k sides it
/// crosses.
#[derive(Clone, Debug)]
pub struct Triangulation {
    /// The periods along x and y, 0 along an axis that does not close.
    periods: [f64; 2],
    /// The steps of the grids of the periods, 0 along an axis that does not close.
    steps: [f64; 2],
    /// True if an axis closes.
    wraps: bool,
    /// The number of points beyond the input, which come first.
    beyond: u32,
    points: Vec<Vec2>,
    corners: Vec<[u32; 3]>,
    sheets: Vec<[Sheet; 3]>,
    links: Vec<[u32; 3]>,
    constraints: Vec<[Constraint; 3]>,
    /// Per side the number its owner keeps for it, [`NOT_KEPT`] where none.
    numbers: Vec<[f64; 3]>,
    inside: Vec<bool>,
    alive: Vec<bool>,
    versions: Vec<u32>,
    free: Vec<u32>,
    /// Per vertex a side of a triangle that begins at it.
    at_vertex: Vec<u32>,
    last: u32,
    /// The triangles the last insertion made, in the order they were made.
    changed: Vec<u32>,
    /// True once the triangulation is built: from then on every triangle made is listed in `changed`.
    recorded: bool,
    /// The sides opposite a new vertex still to be checked against the Delaunay criterion, each with the version of
    /// its triangle.
    stack: Vec<(u32, usize, u32)>,
    input: Vec<Vec<u32>>,
    input_sheets: Vec<Vec<[i32; 2]>>,
}

impl Triangulation {
    /// The constrained Delaunay triangulation of the region of a plane inside an odd number of `polygons`. Points that
    /// are equal are one vertex; the vertices are numbered in the order of their first occurrence.
    ///
    /// # Preconditions
    /// Every point is finite; every polygon is closed in the plane (no sheets, no turns) and has as many `splittable`
    /// entries as points.
    ///
    /// # Errors
    /// [`TriangulationError::Crossing`] if two sides cross or a corner lies inside a side.
    ///
    /// # Cost
    /// O(n · log n) for n points and O(k²) per side of a polygon for the k sides it crosses; a few allocations, none
    /// per point.
    pub fn new(polygons: &[Polygon]) -> Result<Triangulation, TriangulationError> {
        Triangulation::closing([None, None], polygons, None)
    }

    /// The length the triangulation takes for a period of `length`: the nearest whole multiple of its step, the 2⁵⁰th
    /// part of the power of two below the length. Whoever maps points into a plane that closes repeats it with this
    /// period, so that a point and its copies are the same numbers.
    ///
    /// # Preconditions
    /// `length` is positive and finite.
    pub fn rounded_period(length: f64) -> f64 {
        let step = Triangulation::step_of(length);
        (length / step).round() * step
    }

    /// The step of the grid of a period of `length` (see [`PERIOD_STEPS`]).
    fn step_of(length: f64) -> f64 {
        assert!(
            length.is_finite()
                && compare_exact(length, 0.0, "a period as given, checked as the precondition") == Ordering::Greater,
            "a period is positive and finite, got {length}"
        );
        // The power of two below a positive number: its sign and exponent without the digits of its mantissa.
        const EXPONENT: u64 = 0xFFF0_0000_0000_0000;
        f64::from_bits(length.to_bits() & EXPONENT) / PERIOD_STEPS
    }

    /// The constrained Delaunay triangulation of the region bounded by `polygons` in a plane that closes along x with
    /// the period `periods[0]` and along y with `periods[1]`, where given. Points that are equal on one sheet are one
    /// vertex; the vertices are numbered in the order of their first occurrence. `seed` is a further point, without
    /// which a plane that closes along both axes and has no polygon has nothing to begin with.
    ///
    /// - No period: the region inside an odd number of polygons, as [`Triangulation::new`].
    /// - One period: the same, the outside lying beyond the polygons across the strip on both sides. A strip is bounded
    ///   on both sides, by polygons that close one period on or by closed ones.
    /// - Two periods: the region left of the polygons in their direction; the whole plane without polygons.
    ///
    /// # Preconditions
    /// Every point is finite and lies within four periods of the origin along an axis that closes; every polygon has
    /// as many `splittable` entries as points and no `sheets` or one per point; a period is positive and finite; a
    /// plane that closes along both axes has a point or a `seed`.
    ///
    /// # Errors
    /// [`TriangulationError::Crossing`] if two sides cross or a corner lies inside a side;
    /// [`TriangulationError::Open`] if the polygons bound no region.
    ///
    /// # Cost
    /// As [`Triangulation::new`].
    pub fn closing(
        periods: [Option<f64>; 2],
        polygons: &[Polygon],
        seed: Option<Vec2>,
    ) -> Result<Triangulation, TriangulationError> {
        for p in polygons.iter().flat_map(|p| &p.points).chain(seed.iter()) {
            assert!(p.is_finite(), "a point to triangulate is finite, got {p:?}");
        }
        let mut t = Triangulation::without_triangles(periods);
        // Every point of the input in its period, with the sheet it lies on.
        let mut rings: Vec<Vec<(Vec2, [i32; 2])>> = Vec::with_capacity(polygons.len());
        for polygon in polygons {
            assert_eq!(
                polygon.points.len(),
                polygon.splittable.len(),
                "a polygon has one entry of splittable per side"
            );
            assert!(
                polygon.sheets.is_empty() || polygon.sheets.len() == polygon.points.len(),
                "a polygon has no sheets or one per point"
            );
            assert!(
                t.wraps || (polygon.sheets.iter().all(|s| *s == [0, 0]) && polygon.turns == [0, 0]),
                "a polygon in a plane lies on one sheet"
            );
            let ring = polygon
                .points
                .iter()
                .enumerate()
                .map(|(i, &p)| {
                    let (c, k) = t.in_period(p);
                    let given = polygon.sheets.get(i).copied().unwrap_or([0, 0]);
                    (c, [given[0] + i32::from(k[0]), given[1] + i32::from(k[1])])
                })
                .collect();
            rings.push(ring);
        }
        let seed = seed.map(|p| t.in_period(p).0);
        let points: Vec<Vec2> = rings.iter().flatten().map(|r| r.0).chain(seed).collect();
        t.begin(points.iter().copied());
        let mut vertex_of = vec![NONE; points.len()];
        for k in insertion_order(&points) {
            vertex_of[k as usize] = t.insert_point(points[k as usize]);
        }
        t.number_as_given(&mut vertex_of);
        let mut next = vertex_of.iter().copied();
        let vertices: Vec<Vec<u32>> = rings
            .iter()
            .map(|ring| next.by_ref().take(ring.len()).collect())
            .collect();
        // The sides in the direction of their polygons, each from a vertex to a vertex on a sheet against it.
        let mut sides: Vec<(u32, u32, Sheet)> = Vec::new();
        for (k, ring) in rings.iter().enumerate() {
            let polygon = &polygons[k];
            let n = ring.len();
            for i in 0..n {
                let j = (i + 1) % n;
                let turns = if j == 0 { polygon.turns } else { [0, 0] };
                let between = |d: usize| {
                    i8::try_from(ring[j].1[d] + turns[d] - ring[i].1[d])
                        .expect("a side of a polygon spans a few periods at most")
                };
                let sheet = [between(0), between(1)];
                let (a, b) = (vertices[k][i], vertices[k][j]);
                if a == b && sheet == [0, 0] {
                    continue;
                }
                let constraint = Constraint {
                    count: 1,
                    splittable: polygon.splittable[i],
                };
                t.insert_segment(a, b, sheet, constraint)?;
                sides.push((a, b, sheet));
            }
        }
        t.input = vertices
            .iter()
            .map(|ring| ring.iter().map(|&v| v - t.beyond).collect())
            .collect();
        t.input_sheets = rings
            .iter()
            .map(|ring| ring.iter().map(|&(_, sheet)| sheet).collect())
            .collect();
        t.classify(&sides)?;
        t.recorded = true;
        Ok(t)
    }

    /// The triangulation without a point or a triangle, in a plane that closes with `periods`.
    fn without_triangles(periods: [Option<f64>; 2]) -> Triangulation {
        Triangulation {
            periods: periods.map(|p| p.map_or(0.0, Triangulation::rounded_period)),
            steps: periods.map(|p| p.map_or(0.0, Triangulation::step_of)),
            wraps: periods.iter().any(|p| p.is_some()),
            beyond: 0,
            points: Vec::new(),
            corners: Vec::new(),
            sheets: Vec::new(),
            links: Vec::new(),
            constraints: Vec::new(),
            numbers: Vec::new(),
            inside: Vec::new(),
            alive: Vec::new(),
            versions: Vec::new(),
            free: Vec::new(),
            at_vertex: Vec::new(),
            last: 0,
            changed: Vec::new(),
            recorded: false,
            stack: Vec::new(),
            input: Vec::new(),
            input_sheets: Vec::new(),
        }
    }

    /// The constrained Delaunay triangulation of the strip between two polygons around a period, with rows of points
    /// between them, built row by row without a search: what [`Triangulation::closing`] gives for the two polygons
    /// and the points of the rows as further points, but for the diagonal chosen among four points on one circle.
    ///
    /// The plane closes along the axis `along` (0 for x, 1 for y) with the period `period` and along no other. Each
    /// of `rims` closes once around that period along one line of constant coordinate across; `rows` are the rows of
    /// points between them, from the rim that runs forwards (it has the strip on its left) to the other, each on one
    /// such line, its points in ascending order along the axis within one period. Neighbouring rows are joined by
    /// the triangles that advance along whichever of the two rows keeps the circle of the triangle empty, and the
    /// sides along the rows are then flipped where the Delaunay criterion asks for it. The vertices are numbered as
    /// by [`Triangulation::closing`]: the points of the first rim, of the second, then those of the rows.
    ///
    /// # Preconditions
    /// `period` is positive and finite; `along` < 2; one rim turns once forwards (`turns[along]` = 1) and the other
    /// once backwards (−1), each with points that all have one coordinate across and follow each other strictly
    /// along its direction within one period, and at least one point; the rim that runs forwards has the other on its
    /// left; every row lies strictly between the rims, in their order, on one line, with points that ascend
    /// strictly within one period; every point is finite and lies within four periods of the origin.
    ///
    /// # Cost
    /// O(points) for the rows and their sides; no search for a point, no forced side.
    pub fn between_rows(period: f64, along: usize, rims: [&Polygon; 2], rows: &[Vec<Vec2>]) -> Triangulation {
        assert!(along < 2, "the plane closes along x or y");
        let across = 1 - along;
        let mut periods = [None, None];
        periods[along] = Some(period);
        let mut t = Triangulation::without_triangles(periods);
        let period = t.periods[along];
        let forwards = usize::from(rims[0].turns[along] != 1);
        assert!(
            rims[forwards].turns[along] == 1 && rims[1 - forwards].turns[along] == -1,
            "one rim turns once forwards around the period, the other once backwards"
        );
        // The points beyond the rims: two rings, as for a strip found by search.
        let level = |points: &[Vec2]| {
            assert!(!points.is_empty(), "a row has a point");
            let level = points[0].component(across);
            assert!(
                points.iter().all(|p| {
                    p.is_finite()
                        && compare_exact(
                            p.component(across),
                            level,
                            "the coordinates across of the points of one row, the same number by the precondition",
                        ) == Ordering::Equal
                }),
                "the points of a row lie on one line across the period"
            );
            level
        };
        let (first, last) = (level(&rims[forwards].points), level(&rims[1 - forwards].points));
        let size = larger_exact(
            larger_exact(
                (last - first).abs(),
                period,
                "the extent of the input across the strip and the period, of which the larger sizes the distance of \
                 the rings; a tie changes nothing",
            ),
            1.0,
            "an extent of the input against the unit, the floor of the distance of the points beyond it; a tie \
             changes nothing",
        ) * ENCLOSING_FACTOR;
        // The strip lies left of the rim that runs forwards: above it along x, towards smaller x along y.
        let outwards = if along == 0 { -size } else { size };
        t.beyond = 2 * RING as u32;
        let mut ring_rows: Vec<Vec<(u32, [i32; 2])>> = Vec::with_capacity(2);
        for level in [first + outwards, last - outwards] {
            let mut ring = Vec::with_capacity(RING);
            for k in 0..RING {
                let at = t.on_grid(Vec2::ZERO.with_component(along, period * (k as f64 / RING as f64)));
                t.points.push(at.with_component(across, level));
                t.at_vertex.push(NONE);
                ring.push(((t.points.len() - 1) as u32, [0, 0]));
            }
            ring_rows.push(ring);
        }
        // The vertices of the input, numbered in the order of the rims as given and of the rows, each with the sheet
        // its point lies on.
        let take = |t: &mut Triangulation, p: Vec2, given: [i32; 2]| -> (u32, [i32; 2]) {
            let (v, k) = t.push_point(p);
            (v, [given[0] + i32::from(k[0]), given[1] + i32::from(k[1])])
        };
        let mut rim_rows: Vec<Vec<(u32, [i32; 2])>> = Vec::with_capacity(2);
        for rim in rims {
            assert_eq!(
                rim.points.len(),
                rim.splittable.len(),
                "a polygon has one entry of splittable per side"
            );
            let row = rim
                .points
                .iter()
                .enumerate()
                .map(|(i, &p)| take(&mut t, p, rim.sheets.get(i).copied().unwrap_or([0, 0])))
                .collect();
            rim_rows.push(row);
        }
        t.input = rim_rows
            .iter()
            .map(|row| row.iter().map(|&(v, _)| v - t.beyond).collect())
            .collect();
        t.input_sheets = rim_rows
            .iter()
            .map(|row| row.iter().map(|&(_, sheet)| sheet).collect())
            .collect();
        // The rows from the ring beyond the rim that runs forwards to the ring beyond the other, each ascending along
        // the axis: the rim that runs backwards the other way round.
        let mut all: Vec<Vec<(u32, [i32; 2])>> = Vec::with_capacity(rows.len() + 4);
        all.push(ring_rows[0].clone());
        all.push(rim_rows[forwards].clone());
        for row in rows.iter().filter(|row| !row.is_empty()) {
            level(row);
            all.push(row.iter().map(|&p| take(&mut t, p, [0, 0])).collect());
        }
        let mut backwards = rim_rows[1 - forwards].clone();
        backwards.reverse();
        all.push(backwards);
        all.push(ring_rows[1].clone());
        let count = all.len();
        // The sides of the triangles along each row: the one of the triangle below the row and the one of the
        // triangle above it, per point of the row for the side from it to the next.
        let mut below: Vec<Vec<u32>> = all.iter().map(|row| vec![NONE; row.len()]).collect();
        let mut above: Vec<Vec<u32>> = below.clone();
        for r in 0..count - 1 {
            // Between the rims the triangles are those of the region.
            let inside = r >= 1 && r + 2 < count;
            t.join_rows(along, &all[r], &all[r + 1], inside, &mut above[r], &mut below[r + 1]);
        }
        for r in 1..count - 1 {
            for i in 0..all[r].len() {
                let (lower, upper) = (placed_at(below[r][i]), placed_at(above[r][i]));
                t.join(lower.0, lower.1, upper.0, upper.1);
            }
        }
        // The sides of the rims are sides of polygons: side i of the rim that runs forwards is the side from its
        // point i; of the other, whose row runs the other way, the side that ends at its point i.
        for (rim, row) in [(forwards, 1), (1 - forwards, count - 2)] {
            let n = all[row].len();
            for (i, &kept) in above[row].iter().enumerate() {
                let side = if rim == forwards { i } else { (2 * n - 2 - i) % n };
                let (k, at) = placed_at(kept);
                let constraint = Constraint {
                    count: 1,
                    splittable: rims[rim].splittable[side],
                };
                let added = t.constraints[k as usize][at].with(constraint);
                t.constrain(k, at, added);
            }
        }
        // The sides along the rows between the rims are checked against the Delaunay criterion, and with every flip
        // the sides around it.
        let mut waiting: Vec<(u32, usize, u32)> = Vec::new();
        for row in above.iter().take(count.saturating_sub(2)).skip(2) {
            for &side in row {
                let (k, at) = placed_at(side);
                waiting.push((k, at, t.versions[k as usize]));
            }
        }
        t.settle(waiting);
        t.recorded = true;
        t
    }

    /// Joins two neighbouring rows of [`Triangulation::between_rows`] by triangles: `lower` and `upper`, each the
    /// vertices of a row with the sheets of their points, ascending along the axis `along` around its period, the
    /// upper one left of the lower one run forwards. From the side between the first point of the lower row and the
    /// point of the upper row nearest to it along the axis, a triangle advances along the lower row unless the next
    /// point of the upper row lies inside its circle, and then along the upper row, until both rows are run once.
    /// Writes the side of each triangle on a row into `above` (the lower row) or `below` (the upper row), at the
    /// point of the row the side begins at.
    fn join_rows(
        &mut self,
        along: usize,
        lower: &[(u32, [i32; 2])],
        upper: &[(u32, [i32; 2])],
        inside: bool,
        above: &mut [u32],
        below: &mut [u32],
    ) {
        let period = self.periods[along];
        let (n, m) = (lower.len() as i64, upper.len() as i64);
        // The point k of a row, counted on around the period beyond its last point and back before its first.
        let on = |row: &[(u32, [i32; 2])], k: i64| -> OnSheet {
            let size = row.len() as i64;
            let (v, sheet) = row[k.rem_euclid(size) as usize];
            let mut sheet = [sheet[0], sheet[1]];
            sheet[along] += k.div_euclid(size) as i32;
            let narrow = |d: usize| i8::try_from(sheet[d]).expect("a row lies within a few periods of the origin");
            (v, [narrow(0), narrow(1)])
        };
        let coordinate = |this: &Triangulation, p: OnSheet| this.at(p.0, p.1).component(along);
        // The point of the upper row nearest to the first of the lower row along the axis, on the sheet next to it.
        let from = coordinate(self, on(lower, 0));
        let mut start = 0;
        let mut nearest = f64::INFINITY;
        for k in 0..m {
            let at = coordinate(self, on(upper, k));
            let turns = ((from - at) / period).round();
            let apart = (at + turns * period - from).abs();
            if compare_exact(
                apart,
                nearest,
                "distances along the axis, the smallest of which is chosen; a tie keeps the first",
            ) == Ordering::Less
            {
                nearest = apart;
                start = k + turns as i64 * m;
            }
        }
        let (mut i, mut j) = (0, start);
        let mut first_back = NONE;
        let mut front = NONE;
        while i < n || j < start + m {
            let (a, b) = (on(lower, i), on(upper, j));
            let along_lower = if i < n && j < start + m {
                let (next_a, next_b) = (on(lower, i + 1), on(upper, j + 1));
                in_circle(
                    self.at(a.0, a.1),
                    self.at(next_a.0, next_a.1),
                    self.at(b.0, b.1),
                    self.at(next_b.0, next_b.1),
                ) != Ordering::Greater
            } else {
                i < n
            };
            // Side 1 of either triangle is the side it was reached by; its side to go on by is side 0 of a triangle
            // along the lower row and side 2 of one along the upper row.
            let (triangle, onwards) = if along_lower {
                let next = on(lower, i + 1);
                let triangle = self.create([a.0, next.0, b.0], [a.1, next.1, b.1], inside);
                above[i.rem_euclid(n) as usize] = place(triangle, 2);
                i += 1;
                (triangle, 0)
            } else {
                let next = on(upper, j + 1);
                let triangle = self.create([a.0, next.0, b.0], [a.1, next.1, b.1], inside);
                below[j.rem_euclid(m) as usize] = place(triangle, 0);
                j += 1;
                (triangle, 2)
            };
            if front == NONE {
                first_back = place(triangle, 1);
            } else {
                let (before, side) = placed_at(front);
                self.join(before, side, triangle, 1);
            }
            front = place(triangle, onwards);
        }
        let ((last, side), (first, back)) = (placed_at(front), placed_at(first_back));
        self.join(last, side, first, back);
        self.last = first;
    }

    /// Restores the Delaunay property at the sides `waiting` (each a triangle, the index of its side and the version
    /// of the triangle): a side that is no side of a polygon and whose triangle has the far corner of the triangle
    /// across inside its circle is flipped, and the four sides around the two triangles this makes are checked in
    /// turn.
    fn settle(&mut self, mut waiting: Vec<(u32, usize, u32)>) {
        while let Some((t, i, version)) = waiting.pop() {
            if !self.alive[t as usize] || self.versions[t as usize] != version {
                continue;
            }
            if self.constraints[t as usize][i].count > 0 || self.links[t as usize][i] == NONE {
                continue;
            }
            if self.far_corner_in_circle(t, i) {
                let (first, second) = self.flip(t, i);
                for (triangle, side) in [(first, 0), (first, 2), (second, 0), (second, 1)] {
                    waiting.push((triangle, side, self.versions[triangle as usize]));
                }
            }
        }
    }

    /// The periods along x and y as the triangulation takes them ([`Triangulation::rounded_period`]); empty along an
    /// axis that does not close.
    pub fn periods(&self) -> [Option<f64>; 2] {
        self.periods.map(|p| {
            (compare_exact(p, 0.0, "a period as stored, exactly 0 where the axis does not close") != Ordering::Equal)
                .then_some(p)
        })
    }

    /// The vertex of every point of the input: `input_vertices()[i][j]` for `polygons[i].points[j]`. Points equal bit
    /// for bit on one sheet share a vertex.
    pub fn input_vertices(&self) -> &[Vec<u32>] {
        &self.input
    }

    /// The sheet of every point of the input against its vertex ([`Triangulation::point`]), as
    /// [`Triangulation::input_vertices`]: the sheet given for it and the periods by which its coordinates lay beyond
    /// the first period. All 0 in a plane.
    pub fn input_sheets(&self) -> &[Vec<[i32; 2]>] {
        &self.input_sheets
    }

    /// The triangles written by the last insertion ([`Triangulation::insert_in`], [`Triangulation::put_on_side`],
    /// [`Triangulation::bend_side`]), in the order they were written, including some that a later flip of the same
    /// insertion replaced again: a flip writes into the slots it has just freed, so a number can stand in the list
    /// more than once. [`Triangulation::contains`] and [`Triangulation::version`] tell which are current. Empty
    /// before the first insertion. For refinement, which has to look at them anew.
    pub fn changed(&self) -> &[u32] {
        &self.changed
    }

    /// The points, in the order of their vertex numbers (the input first, then the inserted ones), each in the first
    /// period of an axis that closes.
    pub fn points(&self) -> &[Vec2] {
        &self.points[self.beyond as usize..]
    }

    /// The point of a vertex, in the first period of an axis that closes.
    ///
    /// # Preconditions
    /// `vertex` < the number of points.
    pub fn point(&self, vertex: u32) -> Vec2 {
        self.points[(vertex + self.beyond) as usize]
    }

    /// The triangles of the region, alive and inside, in the order of their numbers. Numbers are reused after an
    /// insertion; [`Triangulation::version`] tells a reused one from the former.
    pub fn triangles(&self) -> impl Iterator<Item = u32> + '_ {
        (0..self.corners.len() as u32).filter(|&t| self.alive[t as usize] && self.inside[t as usize])
    }

    /// True if the triangle exists and lies in the region.
    pub fn contains(&self, triangle: u32) -> bool {
        (triangle as usize) < self.corners.len() && self.alive[triangle as usize] && self.inside[triangle as usize]
    }

    /// How often the slot of the triangle has been written; a triangle that was replaced has another version.
    pub fn version(&self, triangle: u32) -> u32 {
        self.versions[triangle as usize]
    }

    /// The vertices of the triangle, counterclockwise.
    ///
    /// # Preconditions
    /// The triangle lies in the region ([`Triangulation::contains`]).
    pub fn corners(&self, triangle: u32) -> [u32; 3] {
        assert!(self.contains(triangle), "triangle {triangle} lies in the region");
        self.corners[triangle as usize].map(|v| v - self.beyond)
    }

    /// The sheet from which the triangle takes each of its corners, the smallest along each axis being 0: the corner
    /// lies at the point of its vertex moved by that many periods. All 0 in a plane.
    ///
    /// # Preconditions
    /// The triangle lies in the region.
    pub fn sheets(&self, triangle: u32) -> [Sheet; 3] {
        assert!(self.contains(triangle), "triangle {triangle} lies in the region");
        self.sheets[triangle as usize]
    }

    /// The corners of the triangle as points, each on its sheet ([`Triangulation::sheets`]): the triangle in the
    /// plane, counterclockwise.
    ///
    /// # Preconditions
    /// The triangle lies in the region.
    pub fn placed(&self, triangle: u32) -> [Vec2; 3] {
        assert!(self.contains(triangle), "triangle {triangle} lies in the region");
        self.frame(triangle)
    }

    /// The corners of the triangle as points, seen from a triangle from which the move `shift` of the sheets leads to
    /// it ([`Triangulation::cavity`]): [`Triangulation::placed`] moved back by that many periods.
    ///
    /// # Preconditions
    /// The triangle lies in the region.
    pub fn placed_from(&self, triangle: u32, shift: Sheet) -> [Vec2; 3] {
        assert!(self.contains(triangle), "triangle {triangle} lies in the region");
        self.frame_from(triangle, shift)
    }

    /// The ends of side `i` of a triangle with the corners `c` (as [`Triangulation::corners`] gives them): the side
    /// opposite corner i, from corner i + 1 to corner i + 2, counterclockwise.
    ///
    /// # Preconditions
    /// `i` < 3.
    pub fn side_ends(c: [u32; 3], i: usize) -> (u32, u32) {
        (c[(i + 1) % 3], c[(i + 2) % 3])
    }

    /// What side `i` (opposite corner `i`) of the triangle is.
    ///
    /// # Preconditions
    /// The triangle lies in the region; `i` < 3.
    pub fn side(&self, triangle: u32, i: usize) -> Side {
        assert!(self.contains(triangle), "triangle {triangle} lies in the region");
        let c = self.constraints[triangle as usize][i];
        match (c.count, c.splittable) {
            (0, _) => Side::Interior,
            (_, true) => Side::Splittable,
            (_, false) => Side::Fixed,
        }
    }

    /// The number kept for side `i` of the triangle ([`Triangulation::keep_for_side`]); none where none was kept
    /// since the side was made. A side stays, with its number, as long as it joins its two ends: through the
    /// insertions that leave it alone and through the flips and splits of the triangles at it. A side that a flip
    /// takes away is gone, and one a later flip puts between the same two points is another side.
    ///
    /// For whoever refines the triangulation and measures its sides: what a side measures is found from either of
    /// its triangles without a search, and is dropped with the side.
    ///
    /// # Preconditions
    /// The triangle lies in the region; `i` < 3.
    ///
    /// # Cost
    /// O(1).
    pub fn kept_for_side(&self, triangle: u32, i: usize) -> Option<f64> {
        assert!(self.contains(triangle), "triangle {triangle} lies in the region");
        let number = self.numbers[triangle as usize][i];
        (!number.is_nan()).then_some(number)
    }

    /// Keeps `number` for side `i` of the triangle, from both of its triangles ([`Triangulation::kept_for_side`]).
    ///
    /// # Preconditions
    /// The triangle lies in the region; `i` < 3; `number` is a number.
    ///
    /// # Cost
    /// O(1).
    pub fn keep_for_side(&mut self, triangle: u32, i: usize, number: f64) {
        assert!(self.contains(triangle), "triangle {triangle} lies in the region");
        assert!(!number.is_nan(), "the number kept for a side is a number");
        self.numbers[triangle as usize][i] = number;
        let link = self.links[triangle as usize][i];
        if link != NONE {
            let (n, j) = placed_at(link);
            self.numbers[n as usize][j] = number;
        }
    }

    /// The triangle of the region across side `i` of `triangle` and the index of that side in it; empty on the rim of
    /// the region, where no triangle of it lies across. The side runs the other way in the triangle across.
    ///
    /// # Preconditions
    /// The triangle lies in the region; `i` < 3.
    ///
    /// # Cost
    /// O(1).
    pub fn across(&self, triangle: u32, i: usize) -> Option<(u32, usize)> {
        assert!(self.contains(triangle), "triangle {triangle} lies in the region");
        let link = self.links[triangle as usize][i];
        if link == NONE {
            return None;
        }
        let (n, j) = placed_at(link);
        self.inside[n as usize].then_some((n, j))
    }

    /// Inserts `point`, given among the corners of `triangle` as placed ([`Triangulation::placed`]), into the triangle
    /// and restores the Delaunay property by flips; returns its vertex. Empty if the point does not lie strictly
    /// inside the triangle (on a side or outside), which leaves the triangulation unchanged.
    ///
    /// # Preconditions
    /// The triangle lies in the region; the point is finite.
    ///
    /// # Cost
    /// O(flips), on average a few; no allocation once the buffers have grown.
    pub fn insert_in(&mut self, triangle: u32, point: Vec2) -> Option<u32> {
        assert!(self.contains(triangle), "triangle {triangle} lies in the region");
        let point = self.on_grid(point);
        let [a, b, c] = self.frame(triangle);
        let strictly = [(a, b), (b, c), (c, a)]
            .iter()
            .all(|&(x, y)| orient(x, y, point) == Ordering::Greater);
        if !strictly {
            return None;
        }
        self.changed.clear();
        let (v, sheet) = self.push_point(point);
        self.split_triangle(triangle, v, sheet);
        self.legalize();
        Some(v - self.beyond)
    }

    /// Puts `point`, given among the corners of `triangle` as placed, on side `i` of the triangle: the side and the
    /// two triangles at it become the four at the point, and flips restore the Delaunay property; the halves of a side
    /// of a polygon stay sides of it. Returns the new vertex. Empty, with the triangulation unchanged, if one of the
    /// four triangles would not run counterclockwise: the point lies beside the side by more than the triangles at it
    /// are wide, or at an end of it.
    ///
    /// # Preconditions
    /// The triangle lies in the region; the side is not [`Side::Fixed`]; the point is finite.
    ///
    /// # Cost
    /// O(flips).
    pub fn put_on_side(&mut self, triangle: u32, i: usize, point: Vec2) -> Option<u32> {
        assert!(self.side(triangle, i) != Side::Fixed, "a fixed side is not split");
        let point = self.on_grid(point);
        let f = self.frame(triangle);
        let (p, q, r) = (f[i], f[(i + 1) % 3], f[(i + 2) % 3]);
        if self.links[triangle as usize][i] == NONE {
            return None;
        }
        let (u, j, shift) = self.across_side(triangle, i);
        let s = self.at(self.corners[u as usize][j], against(self.sheets[u as usize][j], shift));
        let turns_left = [(p, q, point), (p, point, r), (s, r, point), (s, point, q)]
            .iter()
            .all(|&(x, y, z)| orient(x, y, z) == Ordering::Greater);
        if !turns_left {
            return None;
        }
        self.changed.clear();
        let (v, sheet) = self.push_point(point);
        self.split_side_at(triangle, i, v, sheet);
        self.legalize();
        Some(v - self.beyond)
    }

    /// Splits side `i` of the triangle at its midpoint, as [`Triangulation::put_on_side`] there.
    ///
    /// # Preconditions
    /// As for [`Triangulation::put_on_side`].
    ///
    /// # Cost
    /// O(flips).
    pub fn split_side(&mut self, triangle: u32, i: usize) -> Option<u32> {
        assert!(self.contains(triangle), "triangle {triangle} lies in the region");
        let f = self.frame(triangle);
        self.put_on_side(triangle, i, (f[(i + 1) % 3] + f[(i + 2) % 3]) * 0.5)
    }

    /// Leads side `i` of the triangle, a side of a polygon, through `point` (given among the corners of `triangle` as
    /// placed), which lies beside it: the side becomes the two sides from its ends to the point, with its constraint,
    /// and what lies between them and the former side changes sides of the region. Returns the vertex of the point and
    /// the sheet on which it lies, counted from the start of the side in its triangle. For a side whose owner samples
    /// it finer, e.g. the chord of a curve that gets a point of the curve between its ends.
    ///
    /// A vertex that lies between the former side and the new ones, where the side moves into the region, lies beyond
    /// the polygon from then on: it stays a vertex, of triangles outside the region alone.
    ///
    /// # Preconditions
    /// The triangle lies in the region; the side is a side of a polygon; the point is finite.
    ///
    /// # Errors
    /// [`TriangulationError::Crossing`] if the point lies beyond another side of a polygon, on one, or at a vertex, if
    /// a new side crosses a side of a polygon, or if a vertex lies on a new side. The triangulation is then no longer
    /// that of its polygons and must not be used.
    ///
    /// # Cost
    /// O(triangles between the side and the point) for the way to the point, the flips of the insertion and those of
    /// the two sides.
    pub fn bend_side(&mut self, triangle: u32, i: usize, point: Vec2) -> Result<(u32, Sheet), TriangulationError> {
        assert!(
            self.side(triangle, i) != Side::Interior,
            "the side led through a point is a side of a polygon"
        );
        let point = self.on_grid(point);
        let (c, sheets, f) = (
            self.corners[triangle as usize],
            self.sheets[triangle as usize],
            self.frame(triangle),
        );
        let (ia, ib) = ((i + 1) % 3, (i + 2) % 3);
        let (a, b): (OnSheet, OnSheet) = ((c[ia], sheets[ia]), (c[ib], sheets[ib]));
        let constraint = self.constraints[triangle as usize][i];
        self.changed.clear();
        if orient(f[ia], f[ib], point) == Ordering::Equal {
            // On the line of the side: between its ends it splits the side in place. The three points are exactly
            // collinear, so the products of the dot products have one sign, which rounding keeps.
            let ahead = |from: Vec2, to: Vec2| {
                compare_exact(
                    (point - from).dot(to - from),
                    0.0,
                    "the dot product of differences of exactly collinear points, whose sign rounding keeps",
                ) == Ordering::Greater
            };
            if !(ahead(f[ia], f[ib]) && ahead(f[ib], f[ia])) {
                return Err(TriangulationError::Crossing);
            }
            let (v, sheet) = self.push_point(point);
            self.split_side_at(triangle, i, v, sheet);
            self.legalize();
            return Ok((v - self.beyond, against(sheet, a.1)));
        }
        // The side is taken out, the point put where it lies, and the two sides through it forced in.
        let region = self.inside[triangle as usize];
        self.constrain(triangle, i, Constraint::default());
        let (holding, among, shift) = match self.travel(triangle, point, Stops::Polygons) {
            Travel::Reached(k, q, shift) => (k, q, shift),
            Travel::Blocked => return Err(TriangulationError::Crossing),
        };
        let h = self.frame(holding);
        let on_corner = h.iter().any(|corner| {
            equal_exact(
                corner,
                &among,
                "a point against the vertices on the grid: copies, or another point",
            )
        });
        if on_corner {
            return Err(TriangulationError::Crossing);
        }
        let on_side = (0..3).find(|&k| orient(h[(k + 1) % 3], h[(k + 2) % 3], among) == Ordering::Equal);
        let (v, in_holding) = self.push_point(among);
        match on_side {
            Some(k) => {
                if self.constraints[holding as usize][k].count > 0 || self.links[holding as usize][k] == NONE {
                    return Err(TriangulationError::Crossing);
                }
                self.split_side_at(holding, k, v, in_holding);
            }
            None => self.split_triangle(holding, v, in_holding),
        }
        self.legalize();
        // The sheet of the point among the corners of the triangle of the side.
        let sheet = against(in_holding, shift);
        self.insert_segment(a.0, v, against(sheet, a.1), constraint)?;
        self.insert_segment(v, b.0, against(b.1, sheet), constraint)?;
        // Each of the two is one side: a vertex on one of them would be a point of the polygon that is none of its
        // owner's.
        let (Some(_), Some((left, _, _))) = (self.side_from(a, (v, sheet)), self.side_from((v, sheet), b)) else {
            return Err(TriangulationError::Crossing);
        };
        // The triangle of the side lay left of it, and so does the one left of the side from the point on.
        self.classify_from(left, region);
        Ok((v - self.beyond, against(sheet, a.1)))
    }

    /// The triangle of the region that holds `point` (given among the corners of `triangle` as placed), inside or on
    /// its rim, and the point as it lies among the corners of that triangle; empty if the point lies outside the
    /// region. Found by the straight way from a corner of `triangle` across whatever lies between, also a hole of
    /// the region. For a point that is not placed from a triangle beside it, e.g. a point of a lattice.
    ///
    /// # Preconditions
    /// The triangle lies in the region; the point is finite and lies between the points beyond the input.
    ///
    /// # Cost
    /// O(triangles crossed), no allocation.
    pub fn find(&self, triangle: u32, point: Vec2) -> Option<(u32, Vec2)> {
        assert!(self.contains(triangle), "triangle {triangle} lies in the region");
        match self.travel(triangle, point, Stops::Nothing) {
            Travel::Reached(k, q, _) => self.inside[k as usize].then_some((k, q)),
            Travel::Blocked => None,
        }
    }

    /// The cavity of `point` (given among the corners of `triangle` as placed), written to `cavity`: the triangles of
    /// the region whose circle holds the point, reached from `triangle` across inner sides, which the insertion of the
    /// point replaces by triangles at the point; each with the move of the sheets that leads to it from `triangle`
    /// ([`Triangulation::placed_from`] gives its corners as the point sees them). The corners of these triangles are
    /// the vertices the point would be joined to, and their sides of polygons the ones it would see. In the order of a
    /// search from `triangle`, so the list is a function of the triangulation and the point.
    ///
    /// # Preconditions
    /// The triangle lies in the region and holds the point (inside or on its rim); the point is finite.
    ///
    /// # Cost
    /// O(triangles of the cavity · their number), on average a few; no allocation once the buffer has grown.
    pub fn cavity(&self, triangle: u32, point: Vec2, cavity: &mut Vec<(u32, Sheet)>) {
        assert!(self.contains(triangle), "triangle {triangle} lies in the region");
        cavity.clear();
        cavity.push((triangle, [0, 0]));
        let mut next = 0;
        while let Some(&(t, shift)) = cavity.get(next) {
            next += 1;
            for i in 0..3 {
                if self.constraints[t as usize][i].count > 0 || self.links[t as usize][i] == NONE {
                    continue;
                }
                let (n, _, step) = self.across_side(t, i);
                let entry = (n, moved(shift, step));
                if !self.inside[n as usize] || cavity.contains(&entry) {
                    continue;
                }
                let [a, b, d] = self.frame_from(n, entry.1);
                if in_circle(a, b, d, point) == Ordering::Greater {
                    cavity.push(entry);
                }
            }
        }
    }

    /// The triangle of the region with the side of a polygon from the vertex `from` to the vertex `to`
    /// (counterclockwise in it), which lies on the sheet `sheet` counted from `from`, and the index of that side; empty
    /// if the region has no such side of a polygon.
    ///
    /// # Preconditions
    /// Both vertices exist.
    ///
    /// # Cost
    /// O(triangles around `from`).
    pub fn rim_side_between(&self, from: u32, to: u32, sheet: Sheet) -> Option<(u32, usize)> {
        let (from, to) = (from + self.beyond, to + self.beyond);
        self.fan(from).find_map(|(t, k)| {
            let next = (k + 1) % 3;
            let i = (k + 2) % 3;
            let found = self.corners[t as usize][next] == to
                && against(self.sheets[t as usize][next], self.sheets[t as usize][k]) == sheet
                && self.constraints[t as usize][i].count > 0
                && self.inside[t as usize];
            found.then_some((t, i))
        })
    }

    /// The sides of polygons that begin at the vertex `from` and have their triangle in the region (in which they run
    /// counterclockwise), each as the vertex at its end and the sheet of that vertex counted from `from`, in the order
    /// of the triangles around `from`.
    ///
    /// # Preconditions
    /// The vertex exists.
    ///
    /// # Cost
    /// O(triangles around `from`).
    pub fn rim_sides_from(&self, from: u32) -> impl Iterator<Item = (u32, Sheet)> + '_ {
        self.fan(from + self.beyond).filter_map(move |(t, k)| {
            let next = (k + 1) % 3;
            let i = (k + 2) % 3;
            (self.constraints[t as usize][i].count > 0 && self.inside[t as usize]).then(|| {
                (
                    self.corners[t as usize][next] - self.beyond,
                    against(self.sheets[t as usize][next], self.sheets[t as usize][k]),
                )
            })
        })
    }

    /// The point of the internal vertex `v` on the sheet `sheet`.
    fn at(&self, v: u32, sheet: Sheet) -> Vec2 {
        let p = self.points[v as usize];
        if !self.wraps {
            return p;
        }
        Vec2::new(
            p.x + f64::from(sheet[0]) * self.periods[0],
            p.y + f64::from(sheet[1]) * self.periods[1],
        )
    }

    /// The corners of triangle `t` as points, each on its sheet.
    fn frame(&self, t: u32) -> [Vec2; 3] {
        let (c, s) = (self.corners[t as usize], self.sheets[t as usize]);
        [self.at(c[0], s[0]), self.at(c[1], s[1]), self.at(c[2], s[2])]
    }

    /// The corners of triangle `t` as points, moved back by the sheets `shift`.
    fn frame_from(&self, t: u32, shift: Sheet) -> [Vec2; 3] {
        let (c, s) = (self.corners[t as usize], self.sheets[t as usize]);
        [0, 1, 2].map(|k| self.at(c[k], against(s[k], shift)))
    }

    /// The side across side `i` of triangle `t`, as its triangle and index, and the move of the sheets from `t` into
    /// that triangle: a point placed among the corners of `t` lies that many periods on among those of the other.
    ///
    /// # Preconditions
    /// A triangle lies across the side.
    fn across_side(&self, t: u32, i: usize) -> (u32, usize, Sheet) {
        let link = self.links[t as usize][i];
        assert_ne!(link, NONE, "a triangle lies across side {i} of triangle {t}");
        let (n, j) = placed_at(link);
        // Side i of t begins at its corner i + 1, which is the end of side j of n, its corner j + 2.
        let shift = against(
            self.sheets[n as usize][(j + 2) % 3],
            self.sheets[t as usize][(i + 1) % 3],
        );
        (n, j, shift)
    }

    /// `p` with its coordinates along the axes that close on the grids of their periods: the nearest whole multiples
    /// of their steps.
    ///
    /// # Preconditions
    /// The point lies within [`PERIOD_REACH`] periods of the origin along an axis that closes.
    fn on_grid(&self, p: Vec2) -> Vec2 {
        if !self.wraps {
            return p;
        }
        let mut q = p;
        for d in 0..2 {
            let step = self.steps[d];
            if compare_exact(step, 0.0, "a step as stored, exactly 0 where the axis does not close") == Ordering::Equal
            {
                continue;
            }
            let x = p.component(d);
            assert!(
                compare_exact(
                    x.abs(),
                    PERIOD_REACH * self.periods[d],
                    "a coordinate as given against the reach of the grid, checked as the precondition"
                ) == Ordering::Less,
                "a point lies within {PERIOD_REACH} periods of the origin, got {p:?}"
            );
            q = q.with_component(d, (x / step).round() * step);
        }
        q
    }

    /// `p` on the grid, moved by whole periods into the first period of every axis that closes, and the sheet it was
    /// on: the periods taken off.
    fn in_period(&self, p: Vec2) -> (Vec2, Sheet) {
        if !self.wraps {
            return (p, [0, 0]);
        }
        let mut q = self.on_grid(p);
        let mut sheet = [0, 0];
        for (d, on) in sheet.iter_mut().enumerate() {
            let period = self.periods[d];
            if compare_exact(
                period,
                0.0,
                "a period as stored, exactly 0 where the axis does not close",
            ) == Ordering::Equal
            {
                continue;
            }
            let x = q.component(d);
            let mut k = (x / period).floor();
            let mut rest = x - k * period;
            // The quotient is rounded, the rest exact: it misses the period by one period at most.
            let low = compare_exact(rest, 0.0, "a coordinate on the grid of the period, exact") == Ordering::Less;
            let high = compare_exact(rest, period, "a coordinate on the grid of the period, exact") != Ordering::Less;
            if low {
                rest += period;
                k -= 1.0;
            } else if high {
                rest -= period;
                k += 1.0;
            }
            q = q.with_component(d, rest);
            *on = k as i8;
        }
        (q, sheet)
    }

    /// The first triangles, around `points`, which lie in their periods: the enclosing triangle of a plane, the band
    /// between two rings of a plane that closes along one axis, the two triangles at the first point of one that
    /// closes along both.
    fn begin(&mut self, mut points: impl Iterator<Item = Vec2> + Clone) {
        let bounds = Box2::from_points(points.clone());
        let (lo, hi) = if bounds.is_empty() {
            (Vec2::ZERO, Vec2::ZERO)
        } else {
            (bounds.min, bounds.max)
        };
        let closes = self.periods().map(|p| p.is_some());
        let far = |extent: f64| {
            larger_exact(
                extent,
                1.0,
                "an extent of the input against the unit, the floor of the distance of the points beyond it; a tie \
                 changes nothing",
            ) * ENCLOSING_FACTOR
        };
        match closes {
            [false, false] => {
                let size = far(larger_exact(
                    hi.x - lo.x,
                    hi.y - lo.y,
                    "extents of the box of the input, of which the larger sizes the enclosing triangle; a tie changes \
                     nothing",
                ));
                let c = (lo + hi) * 0.5;
                self.beyond = ENCLOSING;
                for p in [
                    Vec2::new(c.x - size, c.y - size),
                    Vec2::new(c.x + size, c.y - size),
                    Vec2::new(c.x, c.y + size),
                ] {
                    self.points.push(p);
                    self.at_vertex.push(NONE);
                }
                self.create([0, 1, 2], [[0, 0]; 3], false);
            }
            [true, true] => {
                let first = points
                    .next()
                    .expect("a plane that closes along both axes has a point to begin with");
                self.points.push(first);
                self.at_vertex.push(NONE);
                // The parallelogram of the periods at the point, cut along its diagonal.
                let lower = self.create([0, 0, 0], [[0, 0], [1, 0], [1, 1]], true);
                let upper = self.create([0, 0, 0], [[0, 0], [1, 1], [0, 1]], true);
                self.join(lower, 0, upper, 1);
                self.join(lower, 1, upper, 2);
                self.join(lower, 2, upper, 0);
            }
            _ => {
                let d = if closes[0] { 0 } else { 1 };
                let o = 1 - d;
                let period = self.periods[d];
                let size = far(larger_exact(
                    hi.component(o) - lo.component(o),
                    period,
                    "the extent of the input across the strip and the period, of which the larger sizes the distance \
                     of the rings; a tie changes nothing",
                ));
                // The first ring lies right of the direction of the period, so that the band between the rings runs
                // counterclockwise: below a period along x, beyond the largest x for one along y.
                let (first, second) = if d == 0 {
                    (lo.y - size, hi.y + size)
                } else {
                    (hi.x + size, lo.x - size)
                };
                self.beyond = 2 * RING as u32;
                for across in [first, second] {
                    for k in 0..RING {
                        let along = self.on_grid(Vec2::ZERO.with_component(d, period * (k as f64 / RING as f64)));
                        self.points.push(along.with_component(o, across));
                        self.at_vertex.push(NONE);
                    }
                }
                let on = |k: usize| -> (u32, Sheet) {
                    let mut sheet = [0, 0];
                    sheet[d] = (k / RING) as i8;
                    ((k % RING) as u32, sheet)
                };
                let ring = RING as u32;
                for k in 0..RING {
                    let (a, sa) = on(k);
                    let (b, sb) = on(k + 1);
                    // Triangle 2k has its side 2 on the first ring, triangle 2k + 1 its side 0 on the second.
                    self.create([a, b, a + ring], [sa, sb, sa], false);
                    self.create([b, b + ring, a + ring], [sb, sb, sa], false);
                }
                for k in 0..RING as u32 {
                    let before = (k + ring - 1) % ring;
                    self.join(2 * k, 0, 2 * k + 1, 1);
                    self.join(2 * k, 1, 2 * before + 1, 2);
                }
            }
        }
    }

    /// Renumbers the vertices of the input, which were numbered as they were inserted, in the order of their first
    /// occurrence in `vertex_of`, the vertex of every point of the input in the order given; the points beyond the
    /// input keep their numbers. Writes the new numbers to `vertex_of`.
    ///
    /// # Preconditions
    /// Every vertex that is no point beyond the input occurs in `vertex_of`.
    ///
    /// # Cost
    /// O(points + triangles); two allocations.
    fn number_as_given(&mut self, vertex_of: &mut [u32]) {
        let count = self.points.len();
        let mut number: Vec<u32> = (0..count as u32)
            .map(|v| if v < self.beyond { v } else { NONE })
            .collect();
        let mut next = self.beyond;
        for &v in vertex_of.iter() {
            if number[v as usize] == NONE {
                number[v as usize] = next;
                next += 1;
            }
        }
        assert_eq!(
            next as usize, count,
            "every vertex is a point of the input or one beyond it"
        );
        let mut points = self.points.clone();
        let mut at_vertex = self.at_vertex.clone();
        for (old, &new) in number.iter().enumerate() {
            points[new as usize] = self.points[old];
            at_vertex[new as usize] = self.at_vertex[old];
        }
        self.points = points;
        self.at_vertex = at_vertex;
        for corners in &mut self.corners {
            *corners = corners.map(|v| number[v as usize]);
        }
        for v in vertex_of.iter_mut() {
            *v = number[*v as usize];
        }
    }

    /// Makes the sides `i` of triangle `t` and `j` of triangle `n` the sides across each other.
    fn join(&mut self, t: u32, i: usize, n: u32, j: usize) {
        self.links[t as usize][i] = place(n, j);
        self.links[n as usize][j] = place(t, i);
    }

    /// Appends `point`, which lies anywhere on the grid, as a vertex in its period; returns the vertex and the sheet
    /// the point lies on.
    fn push_point(&mut self, point: Vec2) -> (u32, Sheet) {
        let (p, sheet) = self.in_period(point);
        self.points.push(p);
        self.at_vertex.push(NONE);
        ((self.points.len() - 1) as u32, sheet)
    }

    /// Inserts a point of the input, which lies in its period: an existing vertex if equal, otherwise a new one inside
    /// a triangle or on a side, followed by the flips.
    fn insert_point(&mut self, p: Vec2) -> u32 {
        let (t, location, sheet) = self.locate(p);
        match location {
            Location::Corner(v) => v,
            Location::Inside => {
                let (v, _) = self.push_point(p);
                self.split_triangle(t, v, sheet);
                self.legalize();
                v
            }
            Location::OnSide(i) => {
                let (v, _) = self.push_point(p);
                self.split_side_at(t, i, v, sheet);
                self.legalize();
                v
            }
        }
    }

    /// The triangle containing `p`, which lies in its period, and the sheet on which `p` lies among the corners of that
    /// triangle, by a walk from the last triangle towards the copy of the point nearest to it: across every side of
    /// which the point lies on the outer side. Terminates on a Delaunay triangulation, which this is while points are
    /// inserted (before any polygon side is forced in).
    fn locate(&mut self, p: Vec2) -> (u32, Location, Sheet) {
        let mut t = self.last;
        let mut sheet: Sheet = [0, 0];
        if self.wraps {
            let from = self.frame(t)[0];
            for (d, on) in sheet.iter_mut().enumerate() {
                let period = self.periods[d];
                if compare_exact(
                    period,
                    0.0,
                    "a period as stored, exactly 0 where the axis does not close",
                ) != Ordering::Equal
                {
                    *on = ((from.component(d) - p.component(d)) / period).round() as i8;
                }
            }
        }
        'walk: loop {
            let f = self.frame(t);
            let q = self.at_sheet(p, sheet);
            for i in 0..3 {
                if orient(f[(i + 1) % 3], f[(i + 2) % 3], q) == Ordering::Less {
                    let (n, _, shift) = self.across_side(t, i);
                    sheet = moved(sheet, shift);
                    t = n;
                    continue 'walk;
                }
            }
            self.last = t;
            for (k, corner) in f.iter().enumerate() {
                if equal_exact(
                    corner,
                    &q,
                    "a point of the input against the vertices made of it: copies, or another point",
                ) {
                    return (t, Location::Corner(self.corners[t as usize][k]), sheet);
                }
            }
            for i in 0..3 {
                if orient(f[(i + 1) % 3], f[(i + 2) % 3], q) == Ordering::Equal {
                    return (t, Location::OnSide(i), sheet);
                }
            }
            return (t, Location::Inside, sheet);
        }
    }

    /// The point `p` of the first period moved onto the sheet `sheet`.
    fn at_sheet(&self, p: Vec2, sheet: Sheet) -> Vec2 {
        if !self.wraps {
            return p;
        }
        Vec2::new(
            p.x + f64::from(sheet[0]) * self.periods[0],
            p.y + f64::from(sheet[1]) * self.periods[1],
        )
    }

    /// Replaces triangle t by three around the vertex v inside it, which lies on the sheet `sheet` among its corners:
    /// each keeps one side of t and has v as its last corner, in the order of the sides they keep (the side from the
    /// first corner of t to the second, then on around it). Their sides opposite v wait for
    /// [`Triangulation::legalize`].
    ///
    /// # Cost
    /// O(1): three triangles written, the three sides around t pointed at them.
    fn split_triangle(&mut self, t: u32, v: u32, sheet: Sheet) {
        let [a, b, c] = self.corners[t as usize];
        let [sa, sb, sc] = self.sheets[t as usize];
        let inside = self.inside[t as usize];
        let around = self.links[t as usize];
        let kept = self.constraints[t as usize];
        let numbers = self.numbers[t as usize];
        self.retire(t);
        let t0 = self.create([a, b, v], [sa, sb, sheet], inside);
        let t1 = self.create([b, c, v], [sb, sc, sheet], inside);
        let t2 = self.create([c, a, v], [sc, sa, sheet], inside);
        // Side 0 of each lies opposite its first corner and side 1 opposite its second, both at v; side 2 is the
        // side of t it keeps.
        self.join(t0, 0, t1, 1);
        self.join(t1, 0, t2, 1);
        self.join(t2, 0, t0, 1);
        self.keep(&[
            Kept {
                old: place(t, 2),
                new: place(t0, 2),
                across: around[2],
                constraint: kept[2],
                number: numbers[2],
            },
            Kept {
                old: place(t, 0),
                new: place(t1, 2),
                across: around[0],
                constraint: kept[0],
                number: numbers[0],
            },
            Kept {
                old: place(t, 1),
                new: place(t2, 2),
                across: around[1],
                constraint: kept[1],
                number: numbers[1],
            },
        ]);
        for new in [t0, t1, t2] {
            self.stack.push((new, 2, self.versions[new as usize]));
        }
        self.last = t0;
    }

    /// Replaces triangle t and the triangle across its side i by four around the vertex v on that side, which lies on
    /// the sheet `sheet` among the corners of t; the halves of a constrained side keep its constraint. The sides
    /// opposite v wait for [`Triangulation::legalize`].
    ///
    /// # Preconditions
    /// A triangle lies across side i of t.
    fn split_side_at(&mut self, t: u32, i: usize, v: u32, sheet: Sheet) {
        let (u, j, shift) = self.across_side(t, i);
        let (ct, st) = (self.corners[t as usize], self.sheets[t as usize]);
        let (p, q, r) = (ct[i], ct[(i + 1) % 3], ct[(i + 2) % 3]);
        let (sp, sq, sr) = (st[i], st[(i + 1) % 3], st[(i + 2) % 3]);
        let s = self.corners[u as usize][j];
        let ss = against(self.sheets[u as usize][j], shift);
        let constraint = self.constraints[t as usize][i];
        let (ti, ui) = (self.inside[t as usize], self.inside[u as usize]);
        // The sides the four keep: of t the one from r to p and the one from p to q, of u the one from q to s and the
        // one from s to r, each with the side across it and its constraint.
        let (rp, pq) = ((i + 1) % 3, (i + 2) % 3);
        let (qs, sr_side) = ((j + 1) % 3, (j + 2) % 3);
        let around = [(t, pq), (t, rp), (u, sr_side), (u, qs)].map(|(of, side)| self.side_as_kept(of, side));
        self.retire(t);
        self.retire(u);
        let t0 = self.create([p, q, v], [sp, sq, sheet], ti);
        let t1 = self.create([p, v, r], [sp, sheet, sr], ti);
        let t2 = self.create([s, r, v], [ss, sr, sheet], ui);
        let t3 = self.create([s, v, q], [ss, sheet, sq], ui);
        // Side 0 of each is its half of the split side, which keeps the constraint of the whole.
        self.join(t0, 0, t3, 0);
        self.join(t1, 0, t2, 0);
        self.join(t0, 1, t1, 2);
        self.join(t2, 1, t3, 2);
        for new in [t0, t1, t2, t3] {
            self.constraints[new as usize][0] = constraint;
        }
        let new = [place(t0, 2), place(t1, 1), place(t2, 2), place(t3, 1)];
        let kept = [0, 1, 2, 3].map(|k| Kept {
            new: new[k],
            ..around[k]
        });
        self.keep(&kept);
        for (new, side) in [(t0, 2), (t1, 1), (t2, 2), (t3, 1)] {
            self.stack.push((new, side, self.versions[new as usize]));
        }
        self.last = t0;
    }

    /// Replaces triangle t and the triangle across its side i, which is no side of a polygon, by the two triangles on
    /// the other diagonal of their quadrilateral: with v the corner i of t, the side from q to r and d the corner
    /// across, the triangles (v, q, d) and (v, d, r), which it returns in this order.
    ///
    /// # Preconditions
    /// A triangle lies across side i of t, and the quadrilateral is strictly convex.
    ///
    /// # Cost
    /// O(1): two triangles written, the four sides around the quadrilateral pointed at them.
    fn flip(&mut self, t: u32, i: usize) -> (u32, u32) {
        let (n, j, shift) = self.across_side(t, i);
        let (ct, st) = (self.corners[t as usize], self.sheets[t as usize]);
        let (v, q, r) = (ct[i], ct[(i + 1) % 3], ct[(i + 2) % 3]);
        let (sv, sq, sr) = (st[i], st[(i + 1) % 3], st[(i + 2) % 3]);
        let d = self.corners[n as usize][j];
        let sd = against(self.sheets[n as usize][j], shift);
        let inside = self.inside[t as usize];
        // The sides of the quadrilateral: of t the one from r to v and the one from v to q, of n the one from q to d
        // and the one from d to r, each with the side across it and its constraint.
        let (rv, vq) = ((i + 1) % 3, (i + 2) % 3);
        let (qd, dr) = ((j + 1) % 3, (j + 2) % 3);
        let around = [(n, qd), (t, vq), (n, dr), (t, rv)].map(|(of, side)| self.side_as_kept(of, side));
        self.retire(t);
        self.retire(n);
        let first = self.create([v, q, d], [sv, sq, sd], inside);
        let second = self.create([v, d, r], [sv, sd, sr], inside);
        self.join(first, 1, second, 2);
        let new = [place(first, 0), place(first, 2), place(second, 0), place(second, 1)];
        let kept = [0, 1, 2, 3].map(|k| Kept {
            new: new[k],
            ..around[k]
        });
        self.keep(&kept);
        self.last = first;
        (first, second)
    }

    /// Side `i` of triangle `t` as a triangle that takes the place of `t` keeps it: with the side across it, its
    /// constraint and its number; the side that takes its place is still to be named.
    fn side_as_kept(&self, t: u32, i: usize) -> Kept {
        Kept {
            old: place(t, i),
            new: NONE,
            across: self.links[t as usize][i],
            constraint: self.constraints[t as usize][i],
            number: self.numbers[t as usize][i],
        }
    }

    /// Gives every side of `kept` that takes the place of a former side its constraint, its number and the side
    /// across it: the side that lay across the former one, or, where that is itself a former side of `kept` (the
    /// triangles replaced met along more than one side), the side that takes its place.
    fn keep(&mut self, kept: &[Kept]) {
        for side in kept {
            let (t, i) = placed_at(side.new);
            self.constraints[t as usize][i] = side.constraint;
            self.numbers[t as usize][i] = side.number;
            let across = match kept.iter().find(|other| other.old == side.across) {
                Some(other) => other.new,
                None => side.across,
            };
            self.links[t as usize][i] = across;
            if across != NONE {
                let (n, j) = placed_at(across);
                self.links[n as usize][j] = side.new;
            }
        }
    }

    /// Takes triangle t out of the triangulation: its slot is free for the next triangle made, with another version.
    fn retire(&mut self, t: u32) {
        self.alive[t as usize] = false;
        self.versions[t as usize] += 1;
        self.free.push(t);
    }

    /// Makes a triangle with the corners on the sheets and the side of the region given, in the slot freed last or
    /// else a new one: without sides across and constraints, a triangle of each of its corners, and listed in
    /// `changed` once the triangulation is built. Its sheets are counted from the smallest along each axis. Returns
    /// its number.
    fn create(&mut self, corners: [u32; 3], sheets: [Sheet; 3], inside: bool) -> u32 {
        let least = |d: usize| sheets[0][d].min(sheets[1][d]).min(sheets[2][d]);
        let from = [least(0), least(1)];
        let sheets = sheets.map(|s| against(s, from));
        let t = match self.free.pop() {
            Some(t) => {
                let i = t as usize;
                self.corners[i] = corners;
                self.sheets[i] = sheets;
                self.links[i] = [NONE; 3];
                self.constraints[i] = [Constraint::default(); 3];
                self.numbers[i] = [NOT_KEPT; 3];
                self.inside[i] = inside;
                self.alive[i] = true;
                self.versions[i] += 1;
                t
            }
            None => {
                self.corners.push(corners);
                self.sheets.push(sheets);
                self.links.push([NONE; 3]);
                self.constraints.push([Constraint::default(); 3]);
                self.numbers.push([NOT_KEPT; 3]);
                self.inside.push(inside);
                self.alive.push(true);
                self.versions.push(0);
                (self.corners.len() - 1) as u32
            }
        };
        // The side that begins at corner k lies opposite corner k + 2.
        for (k, &v) in corners.iter().enumerate() {
            self.at_vertex[v as usize] = place(t, (k + 2) % 3);
        }
        if self.recorded {
            self.changed.push(t);
        }
        t
    }

    /// Restores the Delaunay property around a new vertex: every side waiting on the stack, each opposite the vertex,
    /// whose neighbour has its far corner inside the circle of the triangle is flipped, and the sides opposite the
    /// vertex in the two triangles this makes are checked in turn: one in each, and where the plane closes and the
    /// flip joined the vertex to itself a period on, the side opposite each of its two corners there. Sides of
    /// polygons are never flipped.
    fn legalize(&mut self) {
        while let Some((t, i, version)) = self.stack.pop() {
            if !self.alive[t as usize] || self.versions[t as usize] != version {
                continue;
            }
            if self.constraints[t as usize][i].count > 0 || self.links[t as usize][i] == NONE {
                continue;
            }
            if self.far_corner_in_circle(t, i) {
                let vertex = self.corners[t as usize][i];
                let (first, second) = self.flip(t, i);
                for made in [first, second] {
                    for k in 0..3 {
                        if self.corners[made as usize][k] == vertex {
                            self.stack.push((made, k, self.versions[made as usize]));
                        }
                    }
                }
            }
        }
    }

    /// True if the corner of the triangle across side `i` of triangle `t` that is not on the side lies strictly inside
    /// the circle of `t`.
    ///
    /// # Preconditions
    /// A triangle lies across the side.
    fn far_corner_in_circle(&self, t: u32, i: usize) -> bool {
        let (n, j, shift) = self.across_side(t, i);
        let [a, b, c] = self.frame(t);
        let d = self.at(self.corners[n as usize][j], against(self.sheets[n as usize][j], shift));
        in_circle(a, b, c, d) == Ordering::Greater
    }

    /// Gives side `i` of triangle `t` the constraint `constraint`, from both of its triangles.
    fn constrain(&mut self, t: u32, i: usize, constraint: Constraint) {
        self.constraints[t as usize][i] = constraint;
        let link = self.links[t as usize][i];
        if link != NONE {
            let (n, j) = placed_at(link);
            self.constraints[n as usize][j] = constraint;
        }
    }

    /// The triangles around vertex `x`, each with the index of the corner at which it has `x`: counterclockwise from
    /// the one it was last placed in, and, where that way ends at the rim of the triangulation (`x` is one of the
    /// points beyond the input), then clockwise from there to the rim on the other side. A triangle that has `x` at
    /// two corners comes once for each.
    fn fan(&self, x: u32) -> impl Iterator<Item = (u32, usize)> + '_ {
        // The side kept for a vertex begins at it: it lies opposite the corner before the vertex.
        let (first, side) = placed_at(self.at_vertex[x as usize]);
        let start = (first, (side + 1) % 3);
        let mut next = Some(start);
        let mut clockwise = false;
        std::iter::from_fn(move || {
            let (t, k) = next?;
            if !clockwise {
                // The next triangle counterclockwise around x lies across the side that ends at x, opposite the
                // corner after x; the side across it begins at x.
                let link = self.links[t as usize][(k + 1) % 3];
                if link != NONE {
                    let (n, j) = placed_at(link);
                    let around = (n, (j + 1) % 3);
                    next = (around != start).then_some(around);
                    return Some((t, k));
                }
                // The rim: on from the first triangle the other way round.
                clockwise = true;
                next = self.before(start);
                return Some((t, k));
            }
            next = self.before((t, k));
            Some((t, k))
        })
    }

    /// The triangle before triangle `at.0` clockwise around its corner `at.1`, with the index of that vertex among its
    /// corners; none at the rim of the triangulation.
    fn before(&self, (t, k): (u32, usize)) -> Option<(u32, usize)> {
        // It lies across the side that begins at the vertex, opposite the corner before it; the side across that one
        // ends at the vertex.
        let link = self.links[t as usize][(k + 2) % 3];
        (link != NONE).then(|| {
            let (n, j) = placed_at(link);
            (n, (j + 2) % 3)
        })
    }

    /// The side from the vertex `x` to the vertex `y`, each on its sheet, as its triangle (in which it runs
    /// counterclockwise) and index, with the move that takes the sheets of that triangle to those of `x` and `y`;
    /// empty if no side joins them there.
    fn side_from(&self, x: OnSheet, y: OnSheet) -> Option<(u32, usize, Sheet)> {
        self.fan(x.0).find_map(|(t, k)| {
            let next = (k + 1) % 3;
            let by = against(x.1, self.sheets[t as usize][k]);
            let found = self.corners[t as usize][next] == y.0 && moved(self.sheets[t as usize][next], by) == y.1;
            found.then_some((t, (k + 2) % 3, by))
        })
    }

    /// Forces the side from the vertex `a` to the vertex `b` on the sheet `sheet` against it into the triangulation,
    /// through collinear vertices piece by piece, and adds `constraint` to each piece.
    fn insert_segment(
        &mut self,
        mut a: u32,
        b: u32,
        mut sheet: Sheet,
        constraint: Constraint,
    ) -> Result<(), TriangulationError> {
        while a != b || sheet != [0, 0] {
            let (t, i, reached, at) = match self.find_start(a, b, sheet)? {
                Start::Along(t, i, reached, at) => (t, i, reached, at),
                Start::Through(t, k) => {
                    let from: OnSheet = (a, self.sheets[t as usize][k]);
                    let reached = self.force(t, k, (b, moved(from.1, sheet)))?;
                    let (t, i, _) = self
                        .side_from(from, reached)
                        .expect("the side exists after forcing it in");
                    (t, i, reached.0, against(reached.1, from.1))
                }
            };
            let added = self.constraints[t as usize][i].with(constraint);
            self.constrain(t, i, added);
            a = reached;
            sheet = against(sheet, at);
        }
        Ok(())
    }

    /// Around vertex a: the side to b (on the sheet `sheet` against a) if it exists, the side to a vertex on the way
    /// from a to b, or the triangle whose opposite side the segment crosses first.
    fn find_start(&self, a: u32, b: u32, sheet: Sheet) -> Result<Start, TriangulationError> {
        for (t, k) in self.fan(a) {
            let (c, s, f) = (self.corners[t as usize], self.sheets[t as usize], self.frame(t));
            let pa = f[k];
            let pb = self.at(b, moved(s[k], sheet));
            for step in 1..3 {
                let w = (k + step) % 3;
                let pw = f[w];
                let reaches = c[w] == b
                    && equal_exact(
                        &pw,
                        &pb,
                        "points on the grid of the periods: a vertex on its sheet, or another point",
                    );
                // w lies on the segment from a to b, short of b. The points are exactly collinear, so the two products
                // of the dot product of their differences have one sign, which rounding keeps; and the squared
                // lengths of differences from a along one ray are rounded monotonically, so their order is never
                // reversed (a tie, w within a rounding of b, is not short of it).
                let on_the_way = orient(pa, pb, pw) == Ordering::Equal
                    && compare_exact(
                        (pw - pa).dot(pb - pa),
                        0.0,
                        "the dot product of differences of exactly collinear points, whose sign rounding keeps",
                    ) == Ordering::Greater
                    && compare_exact(
                        (pw - pa).dot(pw - pa),
                        (pb - pa).dot(pb - pa),
                        "squared lengths of differences of collinear points from one start along one ray, whose \
                         order rounding keeps",
                    ) == Ordering::Less;
                if !(reaches || on_the_way) {
                    continue;
                }
                // The side from a to the corner after it lies opposite the corner before a; the side from the corner
                // before a ends at a, and the side across it begins there.
                let (side_t, side_i) = if step == 1 {
                    (t, (k + 2) % 3)
                } else {
                    placed_at(self.links[t as usize][(k + 1) % 3])
                };
                return Ok(Start::Along(side_t, side_i, c[w], against(s[w], s[k])));
            }
            let (q, r) = (f[(k + 1) % 3], f[(k + 2) % 3]);
            if orient(pa, pb, q) == Ordering::Less && orient(pa, pb, r) == Ordering::Greater {
                return Ok(Start::Through(t, k));
            }
        }
        Err(TriangulationError::Crossing)
    }

    /// Makes the segment from corner `k` of triangle `t` towards the vertex `b` (on its sheet among the corners of
    /// `t`) a side, up to `b` or the first vertex on the segment, which it returns on its sheet among the corners of
    /// `t`: every side the segment crosses is flipped out of its way, one whose two triangles are no convex
    /// quadrilateral after the others, and the sides this makes are flipped back to the Delaunay criterion.
    ///
    /// # Errors
    /// [`TriangulationError::Crossing`] if the segment crosses a side of a polygon.
    ///
    /// # Cost
    /// O(k²) flips for k sides crossed, usually none or a few; two lists of that length.
    fn force(&mut self, t: u32, k: usize, b: OnSheet) -> Result<OnSheet, TriangulationError> {
        let a: OnSheet = (self.corners[t as usize][k], self.sheets[t as usize][k]);
        let (pa, pb) = (self.at(a.0, a.1), self.at(b.0, b.1));
        // The sides crossed, from a on, each as its ends on their sheets among the corners of t.
        let mut crossed: VecDeque<(OnSheet, OnSheet)> = VecDeque::new();
        let (mut current, mut side) = (t, k);
        let mut shift: Sheet = [0, 0];
        let end = loop {
            if self.constraints[current as usize][side].count > 0 {
                return Err(TriangulationError::Crossing);
            }
            let (c, s) = (self.corners[current as usize], self.sheets[current as usize]);
            let (q, r) = ((side + 1) % 3, (side + 2) % 3);
            crossed.push_back(((c[q], against(s[q], shift)), (c[r], against(s[r], shift))));
            let (u, j, step) = self.across_side(current, side);
            shift = moved(shift, step);
            let apex: OnSheet = (self.corners[u as usize][j], against(self.sheets[u as usize][j], shift));
            if apex == b {
                break b;
            }
            match orient(pa, pb, self.at(apex.0, apex.1)) {
                // The far corner lies left: the segment leaves between it and the right end of the side, opposite the
                // left end, which is the corner after the far one. Right: opposite the right end.
                Ordering::Greater => side = (j + 1) % 3,
                Ordering::Less => side = (j + 2) % 3,
                Ordering::Equal => break apex,
            }
            current = u;
        };
        let pe = self.at(end.0, end.1);
        // True if the side between two vertices on their sheets crosses the segment from a to its end: each of the two
        // has the ends of the other strictly on either side.
        let crosses = |this: &Triangulation, x: OnSheet, y: OnSheet| {
            let (px, py) = (this.at(x.0, x.1), this.at(y.0, y.1));
            let apart =
                |one: Ordering, other: Ordering| one != Ordering::Equal && other != Ordering::Equal && one != other;
            apart(orient(pa, pe, px), orient(pa, pe, py)) && apart(orient(px, py, pa), orient(px, py, pe))
        };
        // The sheets a side may be moved by in search of where it crosses the segment: none in a plane, two either
        // way along an axis that closes, as far as a side between two triangles the segment crosses can lie from it.
        let reach = |d: usize| -> std::ops::RangeInclusive<i8> {
            let closes = compare_exact(
                self.periods[d],
                0.0,
                "a period as stored, exactly 0 where the axis does not close",
            ) != Ordering::Equal;
            if closes { -FORCED_SHEETS..=FORCED_SHEETS } else { 0..=0 }
        };
        let (reach_x, reach_y) = (reach(0), reach(1));
        let in_reach = |sheet: Sheet| sheet.iter().all(|k| (-EXACT_SHEETS..EXACT_SHEETS).contains(k));
        let mut made: Vec<(OnSheet, OnSheet)> = Vec::new();
        let mut waiting = 0;
        while let Some((x, y)) = crossed.pop_front() {
            let Some((u, i, by)) = self.side_from(x, y) else {
                continue;
            };
            let (n, j, step) = self.across_side(u, i);
            let p: OnSheet = (self.corners[u as usize][i], moved(self.sheets[u as usize][i], by));
            let d: OnSheet = (
                self.corners[n as usize][j],
                moved(against(self.sheets[n as usize][j], step), by),
            );
            let (pp, px, py, pd) = (
                self.at(p.0, p.1),
                self.at(x.0, x.1),
                self.at(y.0, y.1),
                self.at(d.0, d.1),
            );
            let convex = orient(pp, px, pd) == Ordering::Greater && orient(pd, py, pp) == Ordering::Greater;
            if !convex {
                crossed.push_back((x, y));
                waiting += 1;
                assert!(
                    waiting <= crossed.len(),
                    "one of the sides a segment crosses lies in a convex quadrilateral"
                );
                continue;
            }
            waiting = 0;
            self.flip(u, i);
            // The side is gone on every sheet, also where the segment crossed it a second time; the side in its place
            // crosses the segment on whichever sheets it does, which need not be those of the side before.
            let between = against(y.1, x.1);
            crossed.retain(|&(other, end)| {
                let same = other.0 == x.0 && end.0 == y.0 && against(end.1, other.1) == between;
                let turned = other.0 == y.0 && end.0 == x.0 && against(other.1, end.1) == between;
                !(same || turned)
            });
            for lift_x in reach_x.clone() {
                for lift_y in reach_y.clone() {
                    let lift = [lift_x, lift_y];
                    let moved_side: (OnSheet, OnSheet) = ((p.0, moved(p.1, lift)), (d.0, moved(d.1, lift)));
                    if in_reach(moved_side.0.1)
                        && in_reach(moved_side.1.1)
                        && crosses(self, moved_side.0, moved_side.1)
                        && !crossed.contains(&moved_side)
                    {
                        crossed.push_back(moved_side);
                    }
                }
            }
            made.push((p, d));
        }
        // The sides made, but for the segment itself, back to the Delaunay criterion.
        loop {
            let mut flipped = false;
            for side in &mut made {
                let (x, y) = *side;
                if (x == a && y == end) || (x == end && y == a) {
                    continue;
                }
                let Some((u, i, by)) = self.side_from(x, y) else {
                    continue;
                };
                if self.constraints[u as usize][i].count > 0 || !self.far_corner_in_circle(u, i) {
                    continue;
                }
                let (n, j, step) = self.across_side(u, i);
                let p: OnSheet = (self.corners[u as usize][i], moved(self.sheets[u as usize][i], by));
                let d: OnSheet = (
                    self.corners[n as usize][j],
                    moved(against(self.sheets[n as usize][j], step), by),
                );
                self.flip(u, i);
                *side = (p, d);
                flipped = true;
            }
            if !flipped {
                break;
            }
        }
        Ok(end)
    }

    /// Where the straight way from a corner of triangle `triangle` to `point` (among its corners as placed) leads: to
    /// the triangle that holds the point, inside or on its rim, or to the first side it may not cross: the rim of
    /// the triangulation, and what `stops` names.
    ///
    /// The way starts at the corner opposite the side of the triangle the point lies beyond, or, where it lies
    /// beyond two, at the corner they share. It turns about that corner to the triangle whose corner there holds the
    /// direction to the point ([`Triangulation::turned_about`]) and crosses side after side from there; where it
    /// passes through a vertex it starts anew at that vertex. A corner is a point of its triangle in the numbers of
    /// the machine, which no point inside a triangle a few roundings high need be: so every decision is one of the
    /// exact predicates on points as they are, and the triangle the way ends in holds the point.
    ///
    /// # Cost
    /// O(triangles crossed and triangles at the vertices the way starts at), no allocation.
    fn travel(&self, triangle: u32, point: Vec2, stops: Stops) -> Travel {
        let mut point = self.on_grid(point);
        let mut t = triangle;
        let mut shift: Sheet = [0, 0];
        let beyond =
            |f: [Vec2; 3], point: Vec2, i: usize| orient(f[(i + 1) % 3], f[(i + 2) % 3], point) == Ordering::Less;
        let f = self.frame(t);
        let sides = [0, 1, 2].map(|i| beyond(f, point, i));
        let mut anchor = match sides {
            [false, false, false] => return Travel::Reached(t, point, shift),
            // Beyond one side: the way from the corner opposite it leaves the triangle by that side. Beyond two:
            // the corner they share lies opposite the third.
            [true, false, false] | [false, true, true] => 0,
            [false, true, false] | [true, false, true] => 1,
            [false, false, true] | [true, true, false] => 2,
            [true, true, true] => unreachable!("a point lies beyond two sides of a triangle at most"),
        };
        loop {
            let Some((holding, at, step)) = self.turned_about(t, anchor, point, stops) else {
                return Travel::Blocked;
            };
            (t, anchor) = (holding, at);
            shift = moved(shift, step);
            point = self.at_sheet(point, step);
            let f = self.frame(t);
            if (0..3).all(|i| !beyond(f, point, i)) {
                return Travel::Reached(t, point, shift);
            }
            let mut start = f[anchor];
            // The point lies beyond the side opposite the anchor. Along one of the two sides at the anchor the way
            // passes through the corner at its end; otherwise it leaves by the side opposite the anchor.
            if orient(start, f[(anchor + 1) % 3], point) == Ordering::Equal {
                anchor = (anchor + 1) % 3;
                continue;
            }
            if orient(start, f[(anchor + 2) % 3], point) == Ordering::Equal {
                anchor = (anchor + 2) % 3;
                continue;
            }
            let mut side = anchor;
            // Across side after side: the way enters a triangle by a side whose first end there lies left of it
            // and whose second end right, and leaves it between the corner across and the end on the other side
            // of the way; through that corner, it starts anew there.
            anchor = loop {
                let Some((n, j, step)) = self.cross(t, side, stops) else {
                    return Travel::Blocked;
                };
                shift = moved(shift, step);
                point = self.at_sheet(point, step);
                start = self.at_sheet(start, step);
                t = n;
                let f = self.frame(t);
                if (0..3).all(|i| !beyond(f, point, i)) {
                    return Travel::Reached(t, point, shift);
                }
                match orient(start, point, f[j]) {
                    Ordering::Greater => side = (j + 1) % 3,
                    Ordering::Less => side = (j + 2) % 3,
                    Ordering::Equal => break j,
                }
            };
        }
    }

    /// The triangle at the vertex at corner `anchor` of triangle `t` whose corner there holds the direction to
    /// `point` (among the corners of `t` as placed), with the index of the vertex among its corners and the move of
    /// the sheets into it: reached by turning about the vertex, triangle by triangle, the short way round, and the
    /// other way where a side that `stops` holds back lies in the short way. A way through a vertex stays on one
    /// side of the polygons there if either way round does. None where both ways round end at a side the way may
    /// not cross.
    ///
    /// # Cost
    /// O(triangles at the vertex).
    fn turned_about(&self, t: u32, anchor: usize, point: Vec2, stops: Stops) -> Option<(u32, usize, Sheet)> {
        // Clockwise the turn crosses the side from the vertex to the next corner, which lies opposite the last
        // corner and ends at the vertex in the triangle across; counterclockwise the side from the last corner to
        // the vertex, which lies opposite the next corner and begins at the vertex across.
        let turn = |clockwise: bool| -> Option<(u32, usize, Sheet)> {
            let (mut t, mut anchor, mut point) = (t, anchor, point);
            let mut total: Sheet = [0, 0];
            loop {
                let f = self.frame(t);
                let (s, q, r) = (f[anchor], f[(anchor + 1) % 3], f[(anchor + 2) % 3]);
                if orient(s, q, point) != Ordering::Less && orient(s, r, point) != Ordering::Greater {
                    return Some((t, anchor, total));
                }
                let (side, at_vertex) = if clockwise {
                    ((anchor + 2) % 3, 2)
                } else {
                    ((anchor + 1) % 3, 1)
                };
                let (n, j, step) = self.cross(t, side, stops)?;
                total = moved(total, step);
                point = self.at_sheet(point, step);
                t = n;
                anchor = (j + at_vertex) % 3;
            }
        };
        // The short way round: clockwise where the point lies right of the side from the vertex to the next corner.
        let f = self.frame(t);
        let clockwise = orient(f[anchor], f[(anchor + 1) % 3], point) == Ordering::Less;
        turn(clockwise).or_else(|| turn(!clockwise))
    }

    /// The triangle across side `i` of triangle `t` on a way that `stops` holds back, with the index of the side
    /// there and the move of the sheets into it; none where the way may not cross: at the rim of the triangulation,
    /// and at a side of a polygon where `stops` says so.
    fn cross(&self, t: u32, i: usize, stops: Stops) -> Option<(u32, usize, Sheet)> {
        let polygon = self.constraints[t as usize][i].count > 0;
        if self.links[t as usize][i] == NONE || (polygon && stops == Stops::Polygons) {
            return None;
        }
        Some(self.across_side(t, i))
    }

    /// Sets `inside` of every triangle: outside at the points beyond the input, and from there across every side that
    /// the polygons contain an odd number of times changed. Where there is no point beyond the input (a plane that
    /// closes along both axes), inside left of the first of `sides` (each from a vertex to a vertex on a sheet against
    /// it, in the direction of its polygon) that the polygons contain an odd number of times, and inside everywhere
    /// without one.
    ///
    /// # Errors
    /// [`TriangulationError::Open`] if two ways to a triangle disagree.
    fn classify(&mut self, sides: &[(u32, u32, Sheet)]) -> Result<(), TriangulationError> {
        let n = self.corners.len();
        let mut seen = vec![false; n];
        let mut queue = VecDeque::new();
        for (t, reached) in seen.iter_mut().enumerate() {
            if self.alive[t] && self.corners[t].iter().any(|&v| v < self.beyond) {
                self.inside[t] = false;
                *reached = true;
                queue.push_back(t as u32);
            }
        }
        if queue.is_empty() {
            let odd = sides
                .iter()
                .find_map(|&(a, b, sheet)| match self.find_start(a, b, sheet) {
                    Ok(Start::Along(t, i, _, _)) if self.constraints[t as usize][i].count % 2 == 1 => Some(t),
                    _ => None,
                });
            let Some(left) = odd else {
                for t in 0..n {
                    self.inside[t] = self.alive[t];
                }
                return Ok(());
            };
            self.inside[left as usize] = true;
            seen[left as usize] = true;
            queue.push_back(left);
        }
        while let Some(t) = queue.pop_front() {
            for i in 0..3 {
                let link = self.links[t as usize][i];
                if link == NONE {
                    continue;
                }
                let (u, _) = placed_at(link);
                let odd = self.constraints[t as usize][i].count % 2 == 1;
                let inside = self.inside[t as usize] != odd;
                if seen[u as usize] {
                    if self.inside[u as usize] != inside {
                        return Err(TriangulationError::Open);
                    }
                    continue;
                }
                self.inside[u as usize] = inside;
                seen[u as usize] = true;
                queue.push_back(u);
            }
        }
        Ok(())
    }

    /// Sets on which side of the region the triangles lie whose side an operation on a side of a polygon changed:
    /// triangle `seed` lies inside if `inside`, and from it across every side the next triangle lies on the same side
    /// where the polygons contain the side an even number of times, on the other where an odd number. A triangle the
    /// operation made ([`Triangulation::changed`]) takes its side so. A triangle it left alone takes it only where
    /// its own does not fit, and passes it on: such a triangle lies between the side of the polygon as it was and as
    /// it is, with a vertex there; it counts as changed from then on.
    ///
    /// # Preconditions
    /// The side of `seed` is known. The triangles the operation made are joined to it by sides.
    ///
    /// # Cost
    /// O((made + moved) · log made); a list of each.
    fn classify_from(&mut self, seed: u32, inside: bool) {
        let mut open: Vec<u32> = self
            .changed
            .iter()
            .copied()
            .filter(|&t| self.alive[t as usize])
            .collect();
        open.sort_unstable();
        open.dedup();
        let mut settled = vec![false; open.len()];
        // The triangles the operation left alone that take another side, as they are found.
        let mut moved: Vec<u32> = Vec::new();
        let mut queue = VecDeque::new();
        self.inside[seed as usize] = inside;
        match open.binary_search(&seed) {
            Ok(k) => settled[k] = true,
            Err(_) => moved.push(seed),
        }
        queue.push_back(seed);
        while let Some(t) = queue.pop_front() {
            for i in 0..3 {
                let link = self.links[t as usize][i];
                if link == NONE {
                    continue;
                }
                let (u, _) = placed_at(link);
                let odd = self.constraints[t as usize][i].count % 2 == 1;
                let side = self.inside[t as usize] != odd;
                match open.binary_search(&u) {
                    Ok(k) if settled[k] => continue,
                    Ok(k) => settled[k] = true,
                    Err(_) if self.inside[u as usize] == side || moved.contains(&u) => continue,
                    Err(_) => moved.push(u),
                }
                self.inside[u as usize] = side;
                queue.push_back(u);
            }
        }
        assert!(
            settled.iter().all(|&done| done),
            "an operation on a side leaves the triangles it made joined to that side"
        );
        self.changed.extend(moved);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_winding_of_a_polygon_counts_its_turns_around_a_point() {
        let square = |points: [(f64, f64); 4]| polygon(&points, false);
        let ccw = square([(0.0, 0.0), (2.0, 0.0), (2.0, 2.0), (0.0, 2.0)]);
        let cw = square([(0.0, 0.0), (0.0, 2.0), (2.0, 2.0), (2.0, 0.0)]);
        assert_eq!(ccw.winding(Vec2::new(1.0, 1.0)), 1);
        assert_eq!(cw.winding(Vec2::new(1.0, 1.0)), -1);
        assert_eq!(ccw.winding(Vec2::new(3.0, 1.0)), 0);
        assert_eq!(ccw.winding(Vec2::new(-1.0, 1.0)), 0);
        // The ray from inside a diamond passes its right corner once, from outside its left and right corner never.
        let diamond = square([(0.0, -1.0), (1.0, 0.0), (0.0, 1.0), (-1.0, 0.0)]);
        assert_eq!(diamond.winding(Vec2::new(-0.5, 0.0)), 1);
        assert_eq!(diamond.winding(Vec2::new(-2.0, 0.0)), 0);
    }

    #[test]
    fn side_i_lies_opposite_corner_i() {
        let c = [7, 8, 9];
        assert_eq!(Triangulation::side_ends(c, 0), (8, 9));
        assert_eq!(Triangulation::side_ends(c, 1), (9, 7));
        assert_eq!(Triangulation::side_ends(c, 2), (7, 8));
    }

    /// The points of a rim or of a row of points, in their order.
    type Row = Vec<(f64, f64)>;

    fn polygon(points: &[(f64, f64)], splittable: bool) -> Polygon {
        Polygon::closed(points.iter().map(|&(x, y)| Vec2::new(x, y)).collect(), splittable)
    }

    /// A polygon that closes `turns` periods along x beyond its first point.
    fn winding(points: &[(f64, f64)], turns: i32) -> Polygon {
        Polygon {
            turns: [turns, 0],
            ..polygon(points, false)
        }
    }

    fn area(t: &Triangulation) -> f64 {
        t.triangles()
            .map(|k| {
                let [a, b, c] = t.placed(k);
                Vec2::double_area(a, b, c) / 2.0
            })
            .sum()
    }

    /// The invariants of the bookkeeping: every alive triangle runs counterclockwise as placed; the side across a
    /// side names it back, runs between the same two points the other way and carries the same constraint and the
    /// same number; every vertex is kept at a side that begins at it; every inner side meets the Delaunay criterion.
    fn check(t: &Triangulation) {
        for k in 0..t.corners.len() as u32 {
            if !t.alive[k as usize] {
                continue;
            }
            let f = t.frame(k);
            assert_eq!(
                orient(f[0], f[1], f[2]),
                Ordering::Greater,
                "triangle {k} runs clockwise"
            );
            for i in 0..3 {
                let link = t.links[k as usize][i];
                if link == NONE {
                    continue;
                }
                let (n, j, shift) = t.across_side(k, i);
                assert_eq!(t.links[n as usize][j], place(k, i), "side {i} of {k} is not named back");
                assert_eq!(t.constraints[n as usize][j], t.constraints[k as usize][i]);
                assert_eq!(
                    t.numbers[n as usize][j].to_bits(),
                    t.numbers[k as usize][i].to_bits(),
                    "side {i} of {k} keeps another number across"
                );
                let g = t.frame_from(n, shift);
                assert_eq!(g[(j + 1) % 3], f[(i + 2) % 3], "side {i} of {k} ends elsewhere across");
                assert_eq!(
                    g[(j + 2) % 3],
                    f[(i + 1) % 3],
                    "side {i} of {k} begins elsewhere across"
                );
                if t.constraints[k as usize][i].count == 0 {
                    assert!(
                        !t.far_corner_in_circle(k, i),
                        "triangle {k} is not Delaunay across side {i}"
                    );
                    assert_eq!(
                        t.inside[k as usize], t.inside[n as usize],
                        "an inner side bounds the region"
                    );
                }
            }
        }
        for v in 0..t.points.len() as u32 {
            let (k, i) = placed_at(t.at_vertex[v as usize]);
            assert!(t.alive[k as usize], "vertex {v} is kept at a triangle that is gone");
            assert_eq!(
                t.corners[k as usize][(i + 1) % 3],
                v,
                "vertex {v} is kept at a side that begins elsewhere"
            );
        }
    }

    /// The triangles of the region as their corners placed, each begun at its smallest corner and moved by `by`, in
    /// order: what two triangulations of the same points have in common whatever their numbers.
    fn placed_triangles(t: &Triangulation, by: Vec2) -> Vec<[(f64, f64); 3]> {
        let mut all: Vec<[(f64, f64); 3]> = t
            .triangles()
            .map(|k| {
                let f = t.placed(k).map(|p| (p.x + by.x, p.y + by.y));
                let first = (0..3)
                    .min_by(|&a, &b| f[a].partial_cmp(&f[b]).expect("finite"))
                    .expect("three corners");
                [f[first], f[(first + 1) % 3], f[(first + 2) % 3]]
            })
            .collect();
        all.sort_by(|a, b| a.partial_cmp(b).expect("finite"));
        all
    }

    /// Numbers between 0 and 1 without a pattern, the same on every run.
    fn scattered(count: usize) -> Vec<f64> {
        let mut state: u64 = 0x2545_F491_4F6C_DD1D;
        (0..count)
            .map(|_| {
                state ^= state << 13;
                state ^= state >> 7;
                state ^= state << 17;
                (state >> 11) as f64 / (1u64 << 53) as f64
            })
            .collect()
    }

    /// The triangle and the index of its side from the point `a` to the point `b`, if the triangulation has one.
    fn side_between(t: &Triangulation, a: (f64, f64), b: (f64, f64)) -> Option<(u32, usize)> {
        let (a, b) = (Vec2::new(a.0, a.1), Vec2::new(b.0, b.1));
        t.triangles().find_map(|k| {
            let f = t.placed(k);
            (0..3)
                .find(|&i| f[(i + 1) % 3] == a && f[(i + 2) % 3] == b)
                .map(|i| (k, i))
        })
    }

    #[test]
    fn a_number_kept_for_a_side_stays_with_the_side_and_goes_with_it() {
        // Two squares side by side; the side between them from (4, 0) to (4, 4) is a side inside.
        let corners = [(0.0, 0.0), (4.0, 0.0), (8.0, 0.0), (8.0, 4.0), (4.0, 4.0), (0.0, 4.0)];
        let mut t = Triangulation::new(&[polygon(&corners, true)]).expect("a rectangle");
        let (up, down) = (((4.0, 0.0), (4.0, 4.0)), ((4.0, 4.0), (4.0, 0.0)));
        let (k, i) = side_between(&t, up.0, up.1).expect("the side between the squares");
        assert_eq!(
            t.kept_for_side(k, i),
            None,
            "nothing is kept for a side until its owner does"
        );
        t.keep_for_side(k, i, 0.25);
        let (n, j) = side_between(&t, down.0, down.1).expect("the same side from the other square");
        assert_eq!(t.kept_for_side(n, j), Some(0.25), "from the triangle across");
        // A side of the rim keeps a number too, from its one triangle.
        let (r, s) = side_between(&t, (0.0, 0.0), (4.0, 0.0)).expect("a side of the rim");
        t.keep_for_side(r, s, 2.0);
        // A point far from the side between the squares, in the left one: whatever the insertion splits and flips
        // there, that side and the side of the rim stay, in the triangles that take them over.
        let from = t.triangles().next().expect("a triangle");
        let (holding, at) = t.find(from, Vec2::new(0.5, 2.0)).expect("inside the rectangle");
        let v = t.insert_in(holding, at).expect("inside a triangle");
        check(&t);
        let (k, i) = side_between(&t, up.0, up.1).expect("the side stays");
        let (n, j) = side_between(&t, down.0, down.1).expect("from both squares");
        assert_eq!(t.kept_for_side(k, i), Some(0.25));
        assert_eq!(t.kept_for_side(n, j), Some(0.25));
        let (r, s) = side_between(&t, (0.0, 0.0), (4.0, 0.0)).expect("the side of the rim stays");
        assert_eq!(t.kept_for_side(r, s), Some(2.0));
        // The sides the insertion made have none.
        for made in t.triangles().collect::<Vec<_>>() {
            for side in 0..3 {
                let ends = Triangulation::side_ends(t.corners(made), side);
                if ends.0 == v || ends.1 == v {
                    assert_eq!(t.kept_for_side(made, side), None, "a side at the new point");
                }
            }
        }
        // A point next to the side between the squares takes the side away by a flip, and its number with it: no
        // side keeps 0.25 any more.
        let (holding, at) = t.find(k, Vec2::new(3.5, 2.0)).expect("inside the rectangle");
        t.insert_in(holding, at).expect("inside a triangle");
        check(&t);
        assert!(side_between(&t, up.0, up.1).is_none(), "the side is flipped away");
        let kept: Vec<f64> = t
            .triangles()
            .flat_map(|k| (0..3).map(move |i| (k, i)))
            .filter_map(|(k, i)| t.kept_for_side(k, i))
            .collect();
        assert_eq!(kept, [2.0], "only the side of the rim keeps its number");
        // The halves of a side that is split are new sides.
        let (r, s) = side_between(&t, (0.0, 0.0), (4.0, 0.0)).expect("the side of the rim");
        t.split_side(r, s).expect("a side of the mesh is split");
        check(&t);
        assert!(
            t.triangles().all(|k| (0..3).all(|i| t.kept_for_side(k, i).is_none())),
            "the halves keep nothing"
        );
    }

    #[test]
    fn the_curve_passes_every_cell_once_and_from_each_to_a_cell_beside_it() {
        let order = 3;
        let side = 1u32 << order;
        let mut cells = vec![None; (side * side) as usize];
        for x in 0..side {
            for y in 0..side {
                let place = place_along_curve(order, x, y) as usize;
                assert!(cells[place].is_none(), "two cells at the place {place}");
                cells[place] = Some((x, y));
            }
        }
        let cells: Vec<(u32, u32)> = cells.into_iter().map(|c| c.expect("every place has a cell")).collect();
        assert_eq!(cells[0], (0, 0));
        assert_eq!(cells[cells.len() - 1], (side - 1, 0));
        for pair in cells.windows(2) {
            let ((ax, ay), (bx, by)) = (pair[0], pair[1]);
            assert_eq!(ax.abs_diff(bx) + ay.abs_diff(by), 1, "{pair:?} lie beside each other");
        }
    }

    #[test]
    fn the_insertions_come_in_rounds_that_double_each_along_the_curve() {
        let n = 1000;
        let at = scattered(2 * n);
        let points: Vec<Vec2> = (0..n).map(|k| Vec2::new(at[2 * k], at[2 * k + 1])).collect();
        let order = insertion_order(&points);
        let mut seen = order.clone();
        seen.sort_unstable();
        assert_eq!(seen, (0..n as u32).collect::<Vec<_>>(), "every point once");
        // The round of a point as the order takes it; the rounds follow each other, and each holds about twice as
        // many points as the one before.
        let rounds = usize::BITS - n.leading_zeros();
        let round = |k: u32| (rounds - 1).saturating_sub(u64::from(k).wrapping_mul(ROUND_SPREAD).leading_zeros());
        assert!(order.windows(2).all(|w| round(w[0]) <= round(w[1])), "round by round");
        let last = order.iter().filter(|&&k| round(k) == rounds - 1).count();
        let before = order.iter().filter(|&&k| round(k) == rounds - 2).count();
        assert!(
            (450..550).contains(&last) && (200..300).contains(&before),
            "{last} and {before}"
        );
        // Within the last round the way from a point to the next is short: far below that of the input, whose
        // points lie anywhere.
        let way = |indices: &[u32]| -> f64 {
            indices
                .windows(2)
                .map(|w| (points[w[1] as usize] - points[w[0] as usize]).length())
                .sum()
        };
        let in_round: Vec<u32> = order.iter().copied().filter(|&k| round(k) == rounds - 1).collect();
        let mut as_given = in_round.clone();
        as_given.sort_unstable();
        assert!(
            way(&in_round) < way(&as_given) / 5.0,
            "{} against {}",
            way(&in_round),
            way(&as_given)
        );
        // Points without an extent have an order too.
        assert_eq!(insertion_order(&[Vec2::new(1.0, 2.0); 3]).len(), 3);
        assert!(insertion_order(&[]).is_empty());
    }

    #[test]
    fn two_long_rows_opposite_each_other_take_a_few_flips_per_point() {
        // A long rectangle with many points on its two long sides: inserted as they come, the first side is complete
        // before the second has a point, and every point of the second takes over the fan of the one before it.
        let n = 400;
        let width = 0.5;
        let mut points: Vec<(f64, f64)> = (0..=n).map(|k| (f64::from(k), 0.0)).collect();
        points.extend((0..=n).rev().map(|k| (f64::from(k), width)));
        let t = Triangulation::new(&[polygon(&points, false)]).expect("a rectangle");
        check(&t);
        assert_eq!(t.triangles().count(), 2 * n as usize);
        assert_eq!(t.input_vertices(), &[(0..2 * (n + 1)).collect::<Vec<u32>>()]);
        // Every slot counts how often it was written and freed: the work of the construction.
        let written: u32 = t.versions.iter().sum();
        let most = 40 * 2 * (n + 1);
        assert!(written < most, "{written} writes for {} points", 2 * (n + 1));
    }

    #[test]
    fn a_degenerate_grid_with_a_hole_and_many_insertions_stays_consistent() {
        // Ten points on every side of a square (collinear) and a hole of 32 points on a circle (cocircular).
        let mut outer = Vec::new();
        for i in 0..10 {
            outer.push((i as f64, 0.0));
        }
        for i in 0..10 {
            outer.push((10.0, i as f64));
        }
        for i in 0..10 {
            outer.push((10.0 - i as f64, 10.0));
        }
        for i in 0..10 {
            outer.push((0.0, 10.0 - i as f64));
        }
        let hole: Vec<(f64, f64)> = (0..32)
            .map(|i| {
                let a = std::f64::consts::TAU * i as f64 / 32.0;
                (5.0 + 2.0 * pm_numerics::cos(a), 5.0 + 2.0 * pm_numerics::sin(a))
            })
            .collect();
        let mut t = Triangulation::new(&[polygon(&outer, false), polygon(&hole, true)]).expect("a square with a hole");
        let expected = area(&t);
        check(&t);
        for round in 0..200 {
            let k = t.triangles().nth(round % 7).expect("triangles");
            let [a, b, c] = t.placed(k);
            if round % 3 == 0 {
                let side = (0..3).find(|&i| t.side(k, i) != Side::Fixed);
                if let Some(i) = side {
                    t.split_side(k, i);
                }
            } else {
                t.insert_in(k, (a + b + c) * (1.0 / 3.0));
            }
        }
        check(&t);
        assert!((area(&t) - expected).abs() < 1e-9);
    }

    #[test]
    fn a_square_gives_two_counterclockwise_triangles() {
        let t =
            Triangulation::new(&[polygon(&[(0.0, 0.0), (1.0, 0.0), (1.0, 1.0), (0.0, 1.0)], false)]).expect("a square");
        assert_eq!(t.triangles().count(), 2);
        assert!((area(&t) - 1.0).abs() < 1e-15);
        for k in t.triangles() {
            let [a, b, c] = t.corners(k).map(|v| t.point(v));
            assert!(orient(a, b, c) == Ordering::Greater);
            assert_eq!(t.sheets(k), [[0, 0]; 3], "a plane has one sheet");
        }
        assert_eq!(t.points().len(), 4);
        assert_eq!(t.periods(), [None, None]);
    }

    #[test]
    fn across_a_side_lies_the_triangle_with_it_except_on_the_rim() {
        let outer = polygon(&[(0.0, 0.0), (4.0, 0.0), (4.0, 4.0), (0.0, 4.0)], false);
        let hole = polygon(&[(1.0, 1.0), (3.0, 1.0), (3.0, 3.0), (1.0, 3.0)], false);
        let t = Triangulation::new(&[outer, hole]).expect("a ring");
        let (mut inner, mut rim) = (0, 0);
        for k in t.triangles() {
            for i in 0..3 {
                let (x, y) = Triangulation::side_ends(t.corners(k), i);
                match t.across(k, i) {
                    Some((n, j)) => {
                        assert_eq!(Triangulation::side_ends(t.corners(n), j), (y, x));
                        assert_eq!(t.across(n, j), Some((k, i)));
                        inner += 1;
                    }
                    None => {
                        assert_ne!(
                            t.side(k, i),
                            Side::Interior,
                            "only a side of a polygon bounds the region"
                        );
                        rim += 1;
                    }
                }
            }
        }
        assert_eq!(rim, 8, "the four sides of the square and of the hole");
        assert_eq!(inner % 2, 0, "every inner side seen from both triangles");
    }

    #[test]
    fn a_hole_is_left_out_whatever_the_orientation() {
        let outer = polygon(&[(0.0, 0.0), (4.0, 0.0), (4.0, 4.0), (0.0, 4.0)], false);
        let hole = polygon(&[(1.0, 1.0), (3.0, 1.0), (3.0, 3.0), (1.0, 3.0)], false);
        let t = Triangulation::new(&[outer.clone(), hole]).expect("a ring");
        assert!((area(&t) - 12.0).abs() < 1e-12);
        let reversed = polygon(&[(1.0, 1.0), (1.0, 3.0), (3.0, 3.0), (3.0, 1.0)], false);
        let t = Triangulation::new(&[outer, reversed]).expect("a ring");
        assert!((area(&t) - 12.0).abs() < 1e-12);
        check(&t);
    }

    #[test]
    fn a_sampled_circle_with_cocircular_points_terminates_and_is_delaunay() {
        let n = 64;
        let points: Vec<(f64, f64)> = (0..n)
            .map(|i| {
                let a = std::f64::consts::TAU * i as f64 / n as f64;
                (pm_numerics::cos(a), pm_numerics::sin(a))
            })
            .collect();
        let t = Triangulation::new(&[polygon(&points, false)]).expect("a disc");
        assert_eq!(t.triangles().count(), n - 2);
        check(&t);
    }

    #[test]
    fn long_constraints_through_many_triangles_and_collinear_vertices() {
        // A thin comb: the long sides cross many triangles of the points between them, and the middle corner lies
        // on the line of the bottom side.
        let mut pts = vec![(0.0, 0.0), (5.0, 0.0), (10.0, 0.0), (10.0, 1.0)];
        for i in (1..10).rev() {
            pts.push((i as f64, if i % 2 == 0 { 0.2 } else { 1.0 }));
        }
        pts.push((0.0, 1.0));
        let p = polygon(&pts, false);
        let t = Triangulation::new(std::slice::from_ref(&p)).expect("a comb");
        let expected: f64 = {
            let mut s = 0.0;
            for i in 0..pts.len() {
                let (a, b) = (pts[i], pts[(i + 1) % pts.len()]);
                s += a.0 * b.1 - b.0 * a.1;
            }
            s / 2.0
        };
        assert!((area(&t) - expected).abs() < 1e-12);
        check(&t);
    }

    #[test]
    fn a_side_forced_through_scattered_points_leaves_the_constrained_delaunay_triangulation() {
        // Points without a pattern in a square, and a zigzag through them whose sides cross many of the sides the
        // points alone would have: after each is forced in, every side that is no side of a polygon meets the Delaunay
        // criterion again, and the zigzag is there.
        let numbers = scattered(160);
        let square = polygon(&[(0.0, 0.0), (10.0, 0.0), (10.0, 10.0), (0.0, 10.0)], false);
        let mut polygons = vec![square];
        for pair in numbers.chunks(2).take(60) {
            // A point as a polygon of one corner: a vertex without a side.
            polygons.push(polygon(&[(0.5 + 9.0 * pair[0], 0.5 + 9.0 * pair[1])], false));
        }
        let zigzag = [(1.0, 1.0), (9.0, 2.0), (1.0, 3.5), (9.0, 5.0), (1.0, 6.5), (9.0, 9.0)];
        let mut there_and_back: Vec<(f64, f64)> = zigzag.to_vec();
        there_and_back.extend(zigzag.iter().rev().skip(1).take(zigzag.len() - 2));
        polygons.push(polygon(&there_and_back, false));
        let t = Triangulation::new(&polygons).expect("a slit crosses nothing");
        check(&t);
        assert!((area(&t) - 100.0).abs() < 1e-9, "a slit bounds nothing");
        let fixed = t
            .triangles()
            .flat_map(|k| (0..3).map(move |i| (k, i)))
            .filter(|&(k, i)| t.side(k, i) == Side::Fixed && t.across(k, i).is_some())
            .count();
        assert!(
            fixed >= 2 * (zigzag.len() - 1),
            "every side of the zigzag from both of its triangles"
        );
    }

    #[test]
    fn crossing_polygons_fail() {
        let a = polygon(&[(0.0, 0.0), (2.0, 0.0), (2.0, 2.0), (0.0, 2.0)], false);
        let b = polygon(&[(1.0, 1.0), (3.0, 1.0), (3.0, 3.0), (1.0, 3.0)], false);
        assert_eq!(Triangulation::new(&[a, b]).err(), Some(TriangulationError::Crossing));
    }

    #[test]
    fn refinement_inserts_points_and_splits_sides() {
        let mut p = polygon(&[(0.0, 0.0), (4.0, 0.0), (4.0, 1.0), (0.0, 1.0)], false);
        p.splittable[1] = true;
        let mut t = Triangulation::new(&[p]).expect("a strip");
        let k = t.triangles().next().expect("a triangle");
        let [a, b, c] = t.corners(k).map(|v| t.point(v));
        let center = (a + b + c) * (1.0 / 3.0);
        let before = t.version(k);
        let v = t.insert_in(k, center).expect("strictly inside");
        assert_eq!(t.point(v), center);
        let current: Vec<u32> = t.changed().iter().copied().filter(|&c| t.contains(c)).collect();
        assert!(current.len() >= 3 && current.iter().all(|&c| t.corners(c).contains(&v) || t.version(c) > 0));
        assert!(!t.contains(k) || t.version(k) != before);
        let first = t.triangles().next().expect("a triangle");
        assert_eq!(t.insert_in(first, Vec2::new(9.0, 9.0)), None);
        let (k, i) = t
            .triangles()
            .flat_map(|k| (0..3).map(move |i| (k, i)))
            .find(|&(k, i)| t.side(k, i) == Side::Splittable)
            .expect("the splittable side");
        let m = t.split_side(k, i).expect("a side with a middle");
        assert_eq!(t.point(m), Vec2::new(4.0, 0.5));
        let splittable = t
            .triangles()
            .flat_map(|k| (0..3).map(move |i| (k, i)))
            .filter(|&(k, i)| t.side(k, i) == Side::Splittable)
            .count();
        assert_eq!(splittable, 2, "the halves stay splittable");
        let interior = t
            .triangles()
            .flat_map(|k| (0..3).map(move |i| (k, i)))
            .find(|&(k, i)| t.side(k, i) == Side::Interior)
            .expect("an inner side");
        t.split_side(interior.0, interior.1).expect("a side with a middle");
        assert!((area(&t) - 4.0).abs() < 1e-12);
        check(&t);
    }

    #[test]
    fn a_point_is_put_on_a_side_at_any_place_but_not_where_a_triangle_would_turn_over() {
        let mut p = polygon(&[(0.0, 0.0), (8.0, 0.0), (8.0, 2.0), (0.0, 2.0)], false);
        p.splittable[0] = true;
        let mut t = Triangulation::new(&[p]).expect("a strip");
        let side = |t: &Triangulation| {
            t.triangles()
                .flat_map(|k| (0..3).map(move |i| (k, i)))
                .find(|&(k, i)| t.side(k, i) == Side::Splittable)
                .expect("the splittable side")
        };
        // At a quarter of the bottom side, not its middle.
        let (k, i) = side(&t);
        let v = t.put_on_side(k, i, Vec2::new(2.0, 0.0)).expect("a point of the side");
        assert_eq!(t.point(v), Vec2::new(2.0, 0.0));
        check(&t);
        assert!((area(&t) - 16.0).abs() < 1e-12);
        // At an end of a side, and far beside it, no triangle is left to stand: nothing happens.
        let (k, i) = side(&t);
        let [a, b] = [(i + 1) % 3, (i + 2) % 3].map(|c| t.placed(k)[c]);
        let before = placed_triangles(&t, Vec2::ZERO);
        assert_eq!(t.put_on_side(k, i, a), None);
        assert_eq!(t.put_on_side(k, i, (a + b) * 0.5 + Vec2::new(0.0, 5.0)), None);
        assert_eq!(placed_triangles(&t, Vec2::ZERO), before);
    }

    #[test]
    fn the_cavity_of_a_point_is_every_triangle_it_can_reach_whose_circle_holds_it() {
        // A floor with a point above its middle, so that the triangle on the middle piece has its right angle at
        // (1, 1) and the circle over the piece as its own.
        let floor = polygon(
            &[(-3.0, 0.0), (0.0, 0.0), (2.0, 0.0), (5.0, 0.0), (5.0, 7.0), (-3.0, 7.0)],
            false,
        );
        let mut t = Triangulation::new(&[floor]).expect("a floor");
        let first = t.triangles().next().expect("a triangle");
        let (k, at) = t
            .find(first, Vec2::new(1.0, 1.0))
            .expect("the point lies in the region");
        t.insert_in(k, at).expect("strictly inside");
        let first = t.triangles().next().expect("a triangle");
        let mut cavity = Vec::new();
        for p in [
            Vec2::new(1.1, 0.97),
            Vec2::new(1.0, 1.5),
            Vec2::new(1.0, 0.5),
            Vec2::new(-2.0, 6.0),
        ] {
            let (holding, at) = t.find(first, p).expect("the point lies in the region");
            t.cavity(holding, at, &mut cavity);
            let mut found: Vec<u32> = cavity.iter().map(|&(k, _)| k).collect();
            found.sort_unstable();
            // The general case: a convex region without a hole, where every triangle whose circle holds the point
            // is reached, so the cavity is all of them.
            let mut expected: Vec<u32> = t
                .triangles()
                .filter(|&k| {
                    let [a, b, c] = t.placed(k);
                    k == holding || in_circle(a, b, c, p) == Ordering::Greater
                })
                .collect();
            expected.sort_unstable();
            assert_eq!(found, expected, "{p:?}");
            assert!(
                cavity.iter().all(|&(_, shift)| shift == [0, 0]),
                "a plane has one sheet"
            );
        }
    }

    #[test]
    fn a_way_reaches_the_triangle_of_a_point_or_stops_at_the_side_of_a_polygon() {
        // An L of two squares, notched above (1, 1).
        let l = polygon(
            &[(0.0, 0.0), (2.0, 0.0), (2.0, 1.0), (1.0, 1.0), (1.0, 2.0), (0.0, 2.0)],
            false,
        );
        let mut t = Triangulation::new(&[l]).expect("an L");
        // A grid of points inside, so that the ways cross several triangles.
        for k in 1..8 {
            for j in 1..8 {
                let p = Vec2::new(f64::from(k) * 0.25 - 0.01, f64::from(j) * 0.25 - 0.02);
                let at = t.triangles().find(|&x| {
                    let [a, b, c] = t.corners(x).map(|v| t.point(v));
                    [(a, b), (b, c), (c, a)]
                        .iter()
                        .all(|&(x, y)| orient(x, y, p) == Ordering::Greater)
                });
                if let Some(at) = at {
                    t.insert_in(at, p);
                }
            }
        }
        let holds = |k: u32, p: Vec2| {
            let [a, b, c] = t.corners(k).map(|v| t.point(v));
            [(a, b), (b, c), (c, a)]
                .iter()
                .all(|&(x, y)| orient(x, y, p) != Ordering::Less)
        };
        let from = |p: Vec2| {
            t.triangles()
                .find(|&k| holds(k, p))
                .expect("a triangle holds the point")
        };
        let start = from(Vec2::new(0.3, 0.2));
        for target in [
            Vec2::new(1.8, 0.2),
            Vec2::new(0.9, 0.9),
            Vec2::new(0.2, 1.8),
            Vec2::new(1.0, 0.5),
        ] {
            match t.travel(start, target, Stops::Polygons) {
                Travel::Reached(k, at, shift) => {
                    assert!(holds(k, target), "{target:?}");
                    assert_eq!((at, shift), (target, [0, 0]), "a plane has one sheet");
                }
                Travel::Blocked => panic!("the way to {target:?} stays inside"),
            }
        }
        // Beyond the region, and across the notch of the L (the way to (1.8, 1.8) passes y = 1 at x = 1.05): stopped
        // at a side of the polygon it would cross.
        for target in [Vec2::new(3.0, 0.5), Vec2::new(1.8, 1.8)] {
            assert!(
                matches!(t.travel(start, target, Stops::Polygons), Travel::Blocked),
                "the way to {target:?} leaves the region"
            );
        }
    }

    #[test]
    fn a_way_out_of_a_triangle_a_few_roundings_high_ends_in_the_triangle_that_holds_the_point() {
        // Three points of a rim that lie on one line but for one rounding: the triangle between them holds no point
        // of the machine besides its corners, and its centre as computed lies beside it.
        let (a, b, c) = (
            (17.275_097_619_516_682, 4.097_094_493_248_724),
            (21.708_719_232_952_014, 4.097_094_493_248_724),
            (20.392_483_795_002_864, 4.097_094_493_248_723),
        );
        let outer = polygon(&[(0.0, 0.0), (40.0, 0.0), (40.0, 9.0), (0.0, 9.0)], false);
        let sliver = polygon(&[a, b, c], false);
        let t = Triangulation::new(&[outer, sliver]).expect("a plate with a sliver");
        check(&t);
        let corners = [a, b, c].map(|(x, y)| Vec2::new(x, y));
        let needle = (0..t.corners.len() as u32)
            .find(|&k| t.alive[k as usize] && t.frame(k).iter().all(|corner| corners.contains(corner)))
            .expect("the sliver is a triangle");
        let holds = |k: u32, p: Vec2| {
            let [a, b, c] = t.frame(k);
            [(a, b), (b, c), (c, a)]
                .iter()
                .all(|&(x, y)| orient(x, y, p) != Ordering::Less)
        };
        // Points beside the sliver, a rounding below it, far above it, and beyond its ends.
        for target in [
            Vec2::new(19.487_783_871_446_634, 4.097_094_493_248_723),
            Vec2::new(18.0, 4.097_094_493_248_722),
            Vec2::new(20.0, 7.0),
            Vec2::new(30.0, 4.097_094_493_248_724),
            Vec2::new(3.0, 1.0),
        ] {
            assert!(!holds(needle, target), "{target:?} lies beside the sliver");
            let Travel::Reached(k, at, shift) = t.travel(needle, target, Stops::Nothing) else {
                panic!("the way to {target:?} stays between the points beyond the input");
            };
            assert!(holds(k, target), "the triangle reached holds {target:?}");
            assert_eq!((at, shift), (target, [0, 0]));
        }
    }

    #[test]
    fn a_way_through_vertices_starts_anew_at_each() {
        // A square with a grid of points inside: the way along its diagonal passes through every point on it.
        let square = polygon(&[(0.0, 0.0), (4.0, 0.0), (4.0, 4.0), (0.0, 4.0)], false);
        let mut t = Triangulation::new(&[square]).expect("a square");
        for x in 1..4 {
            for y in 1..4 {
                let p = Vec2::new(f64::from(x), f64::from(y));
                let from = t.triangles().next().expect("a triangle");
                let (k, at) = t.find(from, p).expect("inside the square");
                if t.insert_in(k, at).is_none() {
                    let f = t.placed(k);
                    let side = (0..3)
                        .find(|&j| orient(f[(j + 1) % 3], f[(j + 2) % 3], at) == Ordering::Equal)
                        .expect("a point that is not inside lies on a side");
                    t.put_on_side(k, side, at).expect("on a side inside");
                }
            }
        }
        check(&t);
        let holds = |t: &Triangulation, k: u32, p: Vec2| {
            let [a, b, c] = t.placed(k);
            [(a, b), (b, c), (c, a)]
                .iter()
                .all(|&(x, y)| orient(x, y, p) != Ordering::Less)
        };
        // From the triangle at the corner (0, 0) to a point on the diagonal near the opposite corner, and to points
        // on lines of the grid: through vertices and along sides.
        let start = t
            .triangles()
            .find(|&k| t.placed(k).contains(&Vec2::new(0.0, 0.0)))
            .expect("a triangle at the corner");
        for target in [
            Vec2::new(3.5, 3.5),
            Vec2::new(4.0, 4.0),
            Vec2::new(0.0, 3.5),
            Vec2::new(3.5, 0.0),
            Vec2::new(2.0, 3.0),
            Vec2::new(3.0, 1.5),
        ] {
            let (k, at) = t.find(start, target).expect("inside the square");
            assert!(holds(&t, k, target), "{target:?}");
            assert_eq!(at, target);
        }
    }

    #[test]
    fn a_way_about_a_vertex_is_held_back_only_where_neither_way_round_is_free() {
        // A square with its centre: four triangles about the centre. From the one at the bottom to a point in the
        // one at the top the way starts at the centre, which the two sides the point lies beyond share, and turns
        // about it.
        let square = polygon(&[(0.0, 0.0), (4.0, 0.0), (4.0, 4.0), (0.0, 4.0)], false);
        let mut t = Triangulation::new(&[square]).expect("a square");
        let first = t.triangles().next().expect("a triangle");
        let (k, at) = t.find(first, Vec2::new(2.0, 2.0)).expect("inside the square");
        match t.insert_in(k, at) {
            Some(_) => {}
            None => {
                let f = t.placed(k);
                let side = (0..3)
                    .find(|&j| orient(f[(j + 1) % 3], f[(j + 2) % 3], at) == Ordering::Equal)
                    .expect("the centre lies on the diagonal");
                t.put_on_side(k, side, at).expect("on the diagonal");
            }
        }
        check(&t);
        assert_eq!(t.triangles().count(), 4);
        let holds = |t: &Triangulation, k: u32, p: Vec2| {
            let [a, b, c] = t.placed(k);
            [(a, b), (b, c), (c, a)]
                .iter()
                .all(|&(x, y)| orient(x, y, p) != Ordering::Less)
        };
        let bottom = t
            .triangles()
            .find(|&k| holds(&t, k, Vec2::new(2.0, 0.5)))
            .expect("the triangle at the bottom");
        let target = Vec2::new(2.5, 3.5);
        let reached = |t: &Triangulation| match t.travel(bottom, target, Stops::Polygons) {
            Travel::Reached(k, _, _) => {
                assert!(holds(t, k, target));
                true
            }
            Travel::Blocked => false,
        };
        assert!(reached(&t));
        // A wall from the centre to one corner at the top: the way round the other side is free.
        let wall = Constraint {
            count: 2,
            splittable: false,
        };
        let spoke = |t: &Triangulation, to: (f64, f64)| {
            side_between(t, (2.0, 2.0), to)
                .or_else(|| side_between(t, to, (2.0, 2.0)))
                .expect("a side from the centre to a corner")
        };
        let (k, i) = spoke(&t, (4.0, 4.0));
        t.constrain(k, i, wall);
        assert!(reached(&t), "round the other side");
        // Walls to both corners at the top: no way round is free; without regard to the polygons the way goes on.
        let (k, i) = spoke(&t, (0.0, 4.0));
        t.constrain(k, i, wall);
        assert!(!reached(&t));
        assert!(matches!(t.travel(bottom, target, Stops::Nothing), Travel::Reached(..)));
    }

    #[test]
    fn a_point_is_found_across_a_hole_and_not_in_it() {
        let outer = polygon(&[(0.0, 0.0), (9.0, 0.0), (9.0, 3.0), (0.0, 3.0)], false);
        let hole = polygon(&[(4.0, 1.0), (5.0, 1.0), (5.0, 2.0), (4.0, 2.0)], false);
        let t = Triangulation::new(&[outer, hole]).expect("a plate with a hole");
        let holds = |k: u32, p: Vec2| {
            let [a, b, c] = t.placed(k);
            [(a, b), (b, c), (c, a)]
                .iter()
                .all(|&(x, y)| orient(x, y, p) != Ordering::Less)
        };
        let start = t
            .triangles()
            .find(|&k| holds(k, Vec2::new(0.5, 1.4)))
            .expect("a triangle holds the point");
        // Behind the hole: the walk within the region stops at the hole, the search goes on across it.
        let behind = Vec2::new(8.0, 1.5);
        assert!(matches!(t.travel(start, behind, Stops::Polygons), Travel::Blocked));
        let (k, at) = t.find(start, behind).expect("the point lies in the region");
        assert!(holds(k, behind));
        assert_eq!(at, behind);
        // In the hole and beyond the plate there is nothing to find.
        assert_eq!(t.find(start, Vec2::new(4.5, 1.5)), None);
        assert_eq!(t.find(start, Vec2::new(4.5, 5.0)), None);
    }

    #[test]
    fn the_side_of_a_polygon_between_two_vertices_is_found_in_the_direction_of_its_triangle() {
        let t =
            Triangulation::new(&[polygon(&[(0.0, 0.0), (2.0, 0.0), (2.0, 2.0), (0.0, 2.0)], false)]).expect("a square");
        let (k, i) = t.rim_side_between(0, 1, [0, 0]).expect("the bottom side");
        assert_eq!(Triangulation::side_ends(t.corners(k), i), (0, 1));
        assert_eq!(t.rim_sides_from(0).collect::<Vec<_>>(), vec![(1, [0, 0])]);
        // Its other direction lies outside the region, and a diagonal is no side of a polygon.
        assert_eq!(t.rim_side_between(1, 0, [0, 0]), None);
        assert_eq!(t.rim_side_between(0, 2, [0, 0]), None);
        assert_eq!(t.rim_side_between(1, 3, [0, 0]), None);
    }

    #[test]
    fn a_slit_bounds_nothing_and_shared_points_are_one_vertex() {
        let square = polygon(&[(0.0, 0.0), (2.0, 0.0), (2.0, 2.0), (0.0, 2.0)], false);
        let slit = polygon(&[(1.0, 1.0), (1.5, 1.0)], false);
        let t = Triangulation::new(&[square, slit]).expect("a square with a slit");
        assert!((area(&t) - 4.0).abs() < 1e-12);
        assert_eq!(t.points().len(), 6);
        let touching = polygon(&[(0.0, 0.0), (1.0, 0.0), (0.0, 1.0)], false);
        let other = polygon(&[(0.0, 0.0), (0.0, -1.0), (1.0, -1.0)], false);
        let t = Triangulation::new(&[touching, other]).expect("two triangles at a corner");
        assert_eq!(t.points().len(), 5);
        assert_eq!(t.input_vertices(), &[vec![0, 1, 2], vec![0, 3, 4]]);
        assert!(t.changed().is_empty());
        assert!((area(&t) - 1.0).abs() < 1e-12);
    }

    #[test]
    fn a_side_led_through_a_point_gives_the_triangulation_of_the_polygon_with_that_corner() {
        // A square with points inside. Its bottom side is led through a point below it (the region grows by the
        // sliver) and its top side through a point below it as well (the region loses the sliver): the general case
        // is the triangulation of the polygon that has the point as a corner from the start.
        let numbers = scattered(40);
        let inner: Vec<(f64, f64)> = numbers
            .chunks(2)
            .map(|pair| (1.0 + 6.0 * pair[0], 1.0 + 6.0 * pair[1]))
            .collect();
        let build = |corners: &[(f64, f64)]| {
            let mut polygons = vec![polygon(corners, false)];
            polygons.extend(inner.iter().map(|&p| polygon(&[p], false)));
            Triangulation::new(&polygons).expect("a square with points")
        };
        let square = [(0.0, 0.0), (8.0, 0.0), (8.0, 8.0), (0.0, 8.0)];
        for (side, point) in [(0, (3.5, -0.4)), (2, (4.5, 7.6))] {
            let mut bent = build(&square);
            let (from, to) = (side as u32, (side as u32 + 1) % 4);
            let (k, i) = bent.rim_side_between(from, to, [0, 0]).expect("a side of the square");
            let (v, sheet) = bent
                .bend_side(k, i, Vec2::new(point.0, point.1))
                .expect("nothing lies between the side and the point");
            assert_eq!(sheet, [0, 0], "a plane has one sheet");
            assert_eq!(bent.point(v), Vec2::new(point.0, point.1));
            check(&bent);
            let mut corners = square.to_vec();
            corners.insert(side + 1, point);
            let general = build(&corners);
            assert_eq!(
                placed_triangles(&bent, Vec2::ZERO),
                placed_triangles(&general, Vec2::ZERO),
                "side {side}"
            );
            assert!(bent.rim_side_between(from, v, [0, 0]).is_some() && bent.rim_side_between(v, to, [0, 0]).is_some());
        }
        // A point on the side itself splits it in place.
        let mut split = build(&square);
        let (k, i) = split.rim_side_between(0, 1, [0, 0]).expect("the bottom side");
        split.bend_side(k, i, Vec2::new(3.0, 0.0)).expect("a point of the side");
        check(&split);
        let mut corners = square.to_vec();
        corners.insert(1, (3.0, 0.0));
        assert_eq!(
            placed_triangles(&split, Vec2::ZERO),
            placed_triangles(&build(&corners), Vec2::ZERO)
        );
        // A point beyond another side of the polygon cannot be reached.
        let mut blocked = build(&square);
        let (k, i) = blocked.rim_side_between(0, 1, [0, 0]).expect("the bottom side");
        assert_eq!(
            blocked.bend_side(k, i, Vec2::new(4.0, 9.0)),
            Err(TriangulationError::Crossing)
        );
    }

    #[test]
    fn a_side_led_into_the_region_past_vertices_leaves_them_beyond_the_polygon() {
        // A square with points inside, whose top side is led through a point far below it: the points between the
        // side as it was and the two new sides lie beyond the polygon from then on. The general case is the
        // triangulation of the polygon with that corner and the points left inside it.
        let numbers = scattered(80);
        let inner: Vec<(f64, f64)> = numbers
            .chunks(2)
            .map(|pair| (0.5 + 7.0 * pair[0], 0.5 + 7.0 * pair[1]))
            .collect();
        let build = |corners: &[(f64, f64)], points: &[(f64, f64)]| {
            let mut polygons = vec![polygon(corners, false)];
            polygons.extend(points.iter().map(|&p| polygon(&[p], false)));
            Triangulation::new(&polygons).expect("a polygon with points")
        };
        let square = [(0.0, 0.0), (8.0, 0.0), (8.0, 8.0), (0.0, 8.0)];
        let corner = (4.5, 3.0);
        let mut bent = build(&square, &inner);
        let (k, i) = bent.rim_side_between(2, 3, [0, 0]).expect("the top side");
        let (v, _) = bent
            .bend_side(k, i, Vec2::new(corner.0, corner.1))
            .expect("no side of the polygon lies between");
        check(&bent);
        // What stays inside lies left of the way from (8, 8) to the corner or left of the way on to (0, 8): the
        // polygon turns right at the corner.
        let stays = |p: &(f64, f64)| {
            let left = |a: (f64, f64), b: (f64, f64)| (b.0 - a.0) * (p.1 - a.1) - (b.1 - a.1) * (p.0 - a.0) > 0.0;
            left((8.0, 8.0), corner) || left(corner, (0.0, 8.0))
        };
        let inside: Vec<(f64, f64)> = inner.iter().copied().filter(stays).collect();
        assert!(inside.len() < inner.len() && inside.len() > 10, "points on both sides");
        let mut corners = square.to_vec();
        corners.insert(3, corner);
        assert_eq!(
            placed_triangles(&bent, Vec2::ZERO),
            placed_triangles(&build(&corners, &inside), Vec2::ZERO)
        );
        assert!((area(&bent) - (64.0 - 0.5 * 8.0 * 5.0)).abs() < 1e-12);
        assert!(bent.rim_side_between(2, v, [0, 0]).is_some() && bent.rim_side_between(v, 3, [0, 0]).is_some());
        // The triangulation goes on from there: a point put into the region, a side of it split.
        let first = bent.triangles().next().expect("a triangle");
        let [a, b, c] = bent.placed(first);
        assert!(bent.insert_in(first, (a + b + c) * (1.0 / 3.0)).is_some());
        check(&bent);
        // A vertex on one of the new sides would be a point of the polygon its owner does not know.
        let on_the_way = [(6.0, 5.0)];
        let mut blocked = build(&square, &on_the_way);
        let (k, i) = blocked.rim_side_between(2, 3, [0, 0]).expect("the top side");
        assert_eq!(
            blocked.bend_side(k, i, Vec2::new(4.0, 2.0)),
            Err(TriangulationError::Crossing)
        );
    }

    #[test]
    fn the_period_of_a_plane_that_closes_is_a_whole_number_of_steps_and_moves_points_exactly() {
        for length in [1.0, std::f64::consts::TAU, 0.3, 1234.5678, 7.0e-3] {
            let period = Triangulation::rounded_period(length);
            let step = Triangulation::step_of(length);
            assert!((period - length).abs() <= step, "{length}");
            assert_eq!((period / step).fract(), 0.0, "{length}");
            let t = Triangulation::closing(
                [Some(length), None],
                &[
                    winding(&[(0.0, 0.0), (0.3 * length, 0.0), (0.7 * length, 0.1)], 1),
                    winding(&[(0.9 * length, 1.0), (0.6 * length, 1.1), (0.2 * length, 1.0)], -1),
                ],
                None,
            )
            .expect("a strip");
            assert_eq!(t.periods(), [Some(period), None]);
            // A point of the grid moved by periods there and back is the same number.
            for &p in t.points() {
                for k in [-3.0, -1.0, 1.0, 2.0, 3.0] {
                    assert_eq!((p.x + k * period) - k * period, p.x, "{length}");
                }
                assert!(p.x >= 0.0 && p.x < period);
            }
        }
    }

    /// The rims of a strip of the period 12 along x between y about 0 and y about 5, with holes and points in it, all
    /// without a pattern: the lower rim, which closes one period on, the upper one, which runs back, and the rest.
    fn strip_input() -> (Row, Row, Vec<Row>) {
        let numbers = scattered(200);
        let lower: Vec<(f64, f64)> = (0..9)
            .map(|k| (12.0 * (k as f64 + 0.8 * numbers[k]) / 9.0, 0.6 * numbers[20 + k]))
            .collect();
        let upper: Vec<(f64, f64)> = (0..7)
            .rev()
            .map(|k| {
                (
                    12.0 * (k as f64 + 0.8 * numbers[40 + k]) / 7.0,
                    5.0 + 0.6 * numbers[60 + k],
                )
            })
            .collect();
        let mut rest: Vec<Vec<(f64, f64)>> = numbers[80..160]
            .chunks(2)
            .map(|pair| vec![(12.0 * pair[0], 1.0 + 3.5 * pair[1])])
            .collect();
        // A hole across the place where the period begins, given beyond it.
        rest.push(vec![(11.2, 2.0), (12.9, 2.1), (12.5, 3.2), (11.4, 3.0)]);
        (lower, upper, rest)
    }

    #[test]
    fn a_strip_around_a_period_has_the_triangles_of_three_of_its_sheets_side_by_side_in_a_plane() {
        let (lower, upper, rest) = strip_input();
        let hole = rest.last().expect("the hole").clone();
        let free_points = &rest[..rest.len() - 1];
        // Points in the hole are not of the region: leave out those the hole holds, on any sheet.
        let hole_polygon = polygon(&hole, false);
        let outside_hole = |p: (f64, f64)| {
            [-12.0, 0.0, 12.0]
                .iter()
                .all(|by| hole_polygon.winding(Vec2::new(p.0 + by, p.1)) == 0)
        };
        let free: Vec<(f64, f64)> = free_points.iter().map(|p| p[0]).filter(|&p| outside_hole(p)).collect();
        let mut polygons = vec![winding(&lower, 1), winding(&upper, -1), polygon(&hole, false)];
        polygons.extend(free.iter().map(|&p| polygon(&[p], false)));
        let strip = Triangulation::closing([Some(12.0), None], &polygons, None).expect("a strip");
        check(&strip);
        // The general case: sheets side by side in a plane, the rims joined into one closed polygon: the lower rim of
        // each sheet from left to right and its first point once more a period on, then the upper rim of each sheet
        // from right to left and its first point once more a period back.
        let moved =
            |points: &[(f64, f64)], by: f64| -> Vec<(f64, f64)> { points.iter().map(|p| (p.0 + by, p.1)).collect() };
        // The rims run a sheet further on either side, so that the holes and points of the three sheets lie well
        // inside; what a triangle of the strip is compared with lies a sheet away from where the points end.
        let mut outline: Vec<(f64, f64)> = Vec::new();
        for sheet in [-2.0, -1.0, 0.0, 1.0, 2.0] {
            outline.extend(moved(&lower, 12.0 * sheet));
        }
        outline.push((lower[0].0 + 36.0, lower[0].1));
        for sheet in [2.0, 1.0, 0.0, -1.0, -2.0] {
            outline.extend(moved(&upper, 12.0 * sheet));
        }
        outline.push((upper[0].0 - 36.0, upper[0].1));
        let mut plane = vec![polygon(&outline, false)];
        for sheet in [-1.0, 0.0, 1.0] {
            plane.push(polygon(&moved(&hole, 12.0 * sheet), false));
            plane.extend(free.iter().map(|&p| polygon(&[(p.0 + 12.0 * sheet, p.1)], false)));
        }
        let plane = Triangulation::new(&plane).expect("three sheets");
        // The points of the strip lie on the grid of its period, those of the plane as given: compared in whole
        // multiples of 10⁻⁹, far above the step of the grid and far below the distances of the points.
        let rounded =
            |triangle: [(f64, f64); 3], by: f64| triangle.map(|(x, y)| (((x + by) * 1e9).round(), (y * 1e9).round()));
        let mut in_plane: Vec<[(f64, f64); 3]> = placed_triangles(&plane, Vec2::ZERO)
            .into_iter()
            .map(|triangle| rounded(triangle, 0.0))
            .collect();
        in_plane.sort_by(|a, b| a.partial_cmp(b).expect("finite"));
        // Every triangle of the strip, on one of the three sheets, is a triangle of the plane.
        let missing = placed_triangles(&strip, Vec2::ZERO)
            .into_iter()
            .filter(|&triangle| {
                ![-12.0, 0.0, 12.0].iter().any(|&by| {
                    let there = rounded(triangle, by);
                    in_plane
                        .binary_search_by(|t| t.partial_cmp(&there).expect("finite"))
                        .is_ok()
                })
            })
            .count();
        assert_eq!(
            missing, 0,
            "triangles of the strip that three sheets in a plane do not have"
        );
        // And it covers the strip once: the area between its rims over one period, less the hole.
        let below = |rim: &[(f64, f64)], turn: f64| -> f64 {
            // The area under a rim over one period: the trapezoids under its sides, the last to its first point a
            // period on.
            (0..rim.len())
                .map(|k| {
                    let (a, b) = (rim[k], rim.get(k + 1).map_or((rim[0].0 + turn, rim[0].1), |&next| next));
                    (b.0 - a.0) * (a.1 + b.1) / 2.0
                })
                .sum()
        };
        let hole_area = {
            let mut twice = 0.0;
            for k in 0..hole.len() {
                let (a, b) = (hole[k], hole[(k + 1) % hole.len()]);
                twice += a.0 * b.1 - b.0 * a.1;
            }
            twice / 2.0
        };
        // The upper rim runs from right to left: the area under it comes out negative.
        let expected = -below(&upper, -12.0) - below(&lower, 12.0) - hole_area;
        assert!(
            (area(&strip) - expected).abs() < 1e-9,
            "{} instead of {expected}",
            area(&strip)
        );
    }

    #[test]
    fn a_strip_with_few_points_around_its_period_stays_consistent_through_insertions() {
        // Four points on each rim, the lower one a deep notch: beyond it a triangle reaches around the whole period
        // and has one vertex at two corners.
        let lower = [(0.0, 0.0), (1.0, 3.0), (2.0, 3.2), (3.0, 3.0)];
        let upper = [(3.5, 6.0), (2.5, 6.1), (1.5, 6.0), (0.5, 6.2)];
        let mut t = Triangulation::closing([Some(4.0), None], &[winding(&lower, 1), winding(&upper, -1)], None)
            .expect("a strip");
        check(&t);
        let wrapped = (0..t.corners.len()).any(|k| {
            let c = t.corners[k];
            t.alive[k] && (c[0] == c[1] || c[1] == c[2] || c[2] == c[0])
        });
        assert!(
            wrapped,
            "a triangle beyond the notch has the lowest point at two corners"
        );
        let expected = area(&t);
        for round in 0..60 {
            let k = t.triangles().nth(round % 5).expect("triangles");
            let [a, b, c] = t.placed(k);
            if round % 4 == 0 {
                if let Some(i) = (0..3).find(|&i| t.side(k, i) == Side::Interior) {
                    t.split_side(k, i);
                }
            } else {
                t.insert_in(k, (a + b + c) * (1.0 / 3.0));
            }
        }
        check(&t);
        assert!((area(&t) - expected).abs() < 1e-9);
        // Every side of the rims is found between its vertices, on the sheet it leads to.
        let n = lower.len() as u32;
        for k in 0..n {
            let sheet = if k + 1 == n { [1, 0] } else { [0, 0] };
            assert!(
                t.rim_side_between(k, (k + 1) % n, sheet).is_some(),
                "side {k} of the lower rim"
            );
        }
    }

    #[test]
    fn a_way_and_a_cavity_around_a_period_place_the_point_among_the_corners_they_reach() {
        let (lower, upper, _) = strip_input();
        let mut t = Triangulation::closing([Some(12.0), None], &[winding(&lower, 1), winding(&upper, -1)], None)
            .expect("a strip");
        // A row of points around the period, each found from the triangle of the one before, the way leading on
        // across the place where the period begins.
        let mut from = t.triangles().next().expect("a triangle");
        let mut cavity = Vec::new();
        for k in 0..40 {
            // The target among the corners of `from`: the next point of the row, on the sheet nearest to them.
            let [a, _, _] = t.placed(from);
            let x = 0.6 * k as f64 + 0.3;
            let nearest = x + 12.0 * ((a.x - x) / 12.0).round();
            let (holding, at) = t
                .find(from, Vec2::new(nearest, 2.5))
                .expect("the row lies in the strip");
            let [p, q, r] = t.placed(holding);
            assert!(
                [(p, q), (q, r), (r, p)]
                    .iter()
                    .all(|&(x, y)| orient(x, y, at) != Ordering::Less),
                "the point lies among the corners of the triangle reached"
            );
            t.cavity(holding, at, &mut cavity);
            for &(k, shift) in &cavity {
                let [a, b, c] = t.placed_from(k, shift);
                assert!(
                    k == holding || in_circle(a, b, c, at) == Ordering::Greater,
                    "a triangle of the cavity holds the point in its circle as the point sees it"
                );
            }
            if let Some(v) = t.insert_in(holding, at) {
                let p = t.point(v);
                assert!(p.x >= 0.0 && p.x < 12.0, "a vertex lies in the first period");
            }
            from = t.triangles().next().expect("a triangle");
        }
        check(&t);
    }

    #[test]
    fn a_side_of_a_strip_is_led_through_a_point_across_the_place_where_the_period_begins() {
        // The side of the lower rim that closes the period, from x = 9 to x = 12 (the first point a period on), led
        // through a point at x = 11.
        let lower = [(0.5, 0.0), (3.0, 0.2), (6.0, 0.0), (9.0, 0.3)];
        let upper = [(10.0, 4.0), (7.0, 4.1), (4.0, 4.0), (1.0, 4.2)];
        let mut bent = Triangulation::closing([Some(12.0), None], &[winding(&lower, 1), winding(&upper, -1)], None)
            .expect("a strip");
        let (k, i) = bent
            .rim_side_between(3, 0, [1, 0])
            .expect("the side that closes the period");
        let [a, b] = [(i + 1) % 3, (i + 2) % 3].map(|c| bent.placed(k)[c]);
        let point = a + (b - a) * 0.6 + Vec2::new(0.0, 0.25);
        let (v, sheet) = bent.bend_side(k, i, point).expect("nothing lies between");
        check(&bent);
        assert!(
            bent.rim_side_between(3, v, sheet).is_some(),
            "from the start of the side to the point"
        );
        let rest = [1 - sheet[0], -sheet[1]];
        assert!(
            bent.rim_side_between(v, 0, rest).is_some(),
            "from the point to the end of the side"
        );
        // The general case: the rim with the point as a corner from the start.
        let mut corners = lower.to_vec();
        let on_rim = bent.point(v);
        corners.push((
            on_rim.x + 12.0 * f64::from(sheet[0]) - 12.0 * ((a.x / 12.0).floor()),
            on_rim.y,
        ));
        let general = Triangulation::closing([Some(12.0), None], &[winding(&corners, 1), winding(&upper, -1)], None)
            .expect("a strip");
        let moved_into_period = |t: &Triangulation| {
            let mut all: Vec<[(f64, f64); 3]> = placed_triangles(t, Vec2::ZERO)
                .into_iter()
                .map(|triangle| {
                    let by = 12.0 * (triangle[0].0 / 12.0).floor();
                    triangle.map(|(x, y)| (x - by, y))
                })
                .collect();
            all.sort_by(|a, b| a.partial_cmp(b).expect("finite"));
            all
        };
        assert_eq!(moved_into_period(&bent), moved_into_period(&general));
    }

    #[test]
    fn a_rim_that_runs_back_over_itself_around_the_period_does_not_stop_the_triangulation() {
        // The upper rim goes right, back left, and then left along one line by more than a whole period: its last
        // side lies on the side before it, through two of its own points.
        let lower = winding(&[(0.0, 0.0), (1.2, 0.0), (2.8, 0.1)], 1);
        let upper = winding(&[(0.0, 1.0), (2.4, 1.1), (0.8, 1.0)], -1);
        let outcome = Triangulation::closing([Some(4.0), None], &[lower, upper], None);
        if let Ok(t) = &outcome {
            check(t);
        }
    }

    /// Rows of a strip of the period 12 along x between y = 0 and y = 6: the lower rim, the upper rim (from right to
    /// left) and four rows between them, with points at distances without a pattern.
    fn rows_input() -> (Row, Row, Vec<Row>) {
        let numbers = scattered(400);
        let mut used = 0;
        let mut row = |y: f64, count: usize, from: f64| -> Vec<(f64, f64)> {
            let points = (0..count)
                .map(|k| (from + 12.0 * (k as f64 + 0.6 * numbers[used + k]) / count as f64, y))
                .collect();
            used += count;
            points
        };
        let lower = row(0.0, 11, 0.0);
        let mut upper = row(6.0, 9, 0.0);
        upper.reverse();
        // The rows begin anywhere, also beyond the first period.
        let between = vec![
            row(1.1, 13, 3.0),
            row(2.4, 8, 7.5),
            row(3.5, 10, 0.2),
            row(4.9, 12, 11.0),
        ];
        (lower, upper, between)
    }

    #[test]
    fn a_strip_built_row_by_row_is_the_one_found_by_search() {
        let (lower, upper, between) = rows_input();
        let as_points = |row: &[(f64, f64)]| -> Vec<Vec2> { row.iter().map(|&(x, y)| Vec2::new(x, y)).collect() };
        let rows: Vec<Vec<Vec2>> = between.iter().map(|row| as_points(row)).collect();
        let same = |by_rows: &Triangulation, by_search: &Triangulation| {
            check(by_rows);
            assert_eq!(placed_in_period(by_rows), placed_in_period(by_search));
            assert_eq!(by_rows.points(), by_search.points(), "the vertices in the same order");
            // The search has the points of the rows as polygons of one point each, after the two rims.
            assert_eq!(by_rows.input_vertices(), &by_search.input_vertices()[..2]);
            assert_eq!(by_rows.input_sheets(), &by_search.input_sheets()[..2]);
        };
        // The general case: the rims as polygons and every point of a row as a further point.
        let search = |rims: [&Polygon; 2], rows: &[Vec<(f64, f64)>]| {
            let mut polygons = vec![rims[0].clone(), rims[1].clone()];
            polygons.extend(rows.iter().flatten().map(|&p| polygon(&[p], false)));
            Triangulation::closing([Some(12.0), None], &polygons, None).expect("a strip")
        };
        let (forwards, backwards) = (winding(&lower, 1), winding(&upper, -1));
        same(
            &Triangulation::between_rows(12.0, 0, [&forwards, &backwards], &rows),
            &search([&forwards, &backwards], &between),
        );
        // The rims in the other order, and without rows between them.
        same(
            &Triangulation::between_rows(12.0, 0, [&backwards, &forwards], &rows),
            &search([&backwards, &forwards], &between),
        );
        same(
            &Triangulation::between_rows(12.0, 0, [&forwards, &backwards], &[]),
            &search([&forwards, &backwards], &[]),
        );
        // A rim that may be split stays so, and both rims are found between their vertices.
        let mut splittable = backwards.clone();
        splittable.splittable = vec![true; splittable.points.len()];
        let t = Triangulation::between_rows(12.0, 0, [&forwards, &splittable], &rows);
        let n = lower.len() as u32;
        let m = upper.len() as u32;
        for k in 0..n {
            let sheet = if k + 1 == n { [1, 0] } else { [0, 0] };
            let (triangle, side) = t
                .rim_side_between(k, (k + 1) % n, sheet)
                .expect("a side of the lower rim");
            assert_eq!(t.side(triangle, side), Side::Fixed);
        }
        for k in 0..m {
            let sheet = if k + 1 == m { [-1, 0] } else { [0, 0] };
            let (triangle, side) = t
                .rim_side_between(n + k, n + (k + 1) % m, sheet)
                .expect("a side of the upper rim");
            assert_eq!(t.side(triangle, side), Side::Splittable);
        }
        // Around y the same strip turned by a quarter: (x, y) to (−y, x).
        let turned = |points: &[(f64, f64)]| -> Vec<(f64, f64)> { points.iter().map(|&(x, y)| (-y, x)).collect() };
        let around = |points: &[(f64, f64)], turns: i32| Polygon {
            turns: [0, turns],
            ..polygon(&turned(points), false)
        };
        let turned_rows: Vec<Vec<Vec2>> = between.iter().map(|row| as_points(&turned(row))).collect();
        let by_rows = Triangulation::between_rows(12.0, 1, [&around(&lower, 1), &around(&upper, -1)], &turned_rows);
        check(&by_rows);
        let mut polygons = vec![around(&lower, 1), around(&upper, -1)];
        polygons.extend(between.iter().flatten().map(|&(x, y)| polygon(&[(-y, x)], false)));
        let by_search = Triangulation::closing([None, Some(12.0)], &polygons, None).expect("a strip");
        assert_eq!(by_rows.triangles().count(), by_search.triangles().count());
        assert!((area(&by_rows) - area(&by_search)).abs() < 1e-9);
    }

    /// The triangles of the region of a strip around x with the period 12, each moved by whole periods so that its
    /// first corner lies in the first period, in order.
    fn placed_in_period(t: &Triangulation) -> Vec<[(f64, f64); 3]> {
        let mut all: Vec<[(f64, f64); 3]> = placed_triangles(t, Vec2::ZERO)
            .into_iter()
            .map(|triangle| {
                let by = 12.0 * (triangle[0].0 / 12.0).floor();
                triangle.map(|(x, y)| (x - by, y))
            })
            .collect();
        all.sort_by(|a, b| a.partial_cmp(b).expect("finite"));
        all
    }

    #[test]
    fn a_strip_with_a_rim_on_one_side_only_bounds_no_region() {
        let lower = [(0.0, 0.0), (1.0, 0.1), (2.0, 0.0), (3.0, 0.2)];
        assert_eq!(
            Triangulation::closing([Some(4.0), None], &[winding(&lower, 1)], None).err(),
            Some(TriangulationError::Open)
        );
    }

    #[test]
    fn a_strip_around_y_runs_as_one_around_x_turned() {
        // The strip of the test above turned by a quarter: (x, y) to (−y, x), which keeps the orientation.
        let (lower, upper, _) = strip_input();
        let turned = |points: &[(f64, f64)], turns: i32| Polygon {
            turns: [0, turns],
            ..polygon(&points.iter().map(|&(x, y)| (-y, x)).collect::<Vec<_>>(), false)
        };
        let around_x = Triangulation::closing([Some(12.0), None], &[winding(&lower, 1), winding(&upper, -1)], None)
            .expect("a strip");
        let around_y = Triangulation::closing([None, Some(12.0)], &[turned(&lower, 1), turned(&upper, -1)], None)
            .expect("a strip");
        check(&around_y);
        assert_eq!(around_x.triangles().count(), around_y.triangles().count());
        assert!((area(&around_x) - area(&around_y)).abs() < 1e-9);
    }

    #[test]
    fn a_plane_that_closes_both_ways_is_covered_once_from_its_first_point_on() {
        // One point: two triangles, each with it at all three corners.
        let one = Triangulation::closing([Some(6.0), Some(4.0)], &[], Some(Vec2::new(1.0, 1.0))).expect("a torus");
        check(&one);
        assert_eq!(one.triangles().count(), 2);
        assert!((area(&one) - 24.0).abs() < 1e-12);
        // Points without a pattern: twice as many triangles as points, as on every torus, covering it once.
        let numbers = scattered(120);
        let points: Vec<Polygon> = numbers
            .chunks(2)
            .map(|pair| polygon(&[(6.0 * pair[0], 4.0 * pair[1])], false))
            .collect();
        let mut torus = Triangulation::closing([Some(6.0), Some(4.0)], &points, None).expect("a torus");
        check(&torus);
        assert_eq!(torus.triangles().count(), 2 * torus.points().len());
        assert!((area(&torus) - 24.0).abs() < 1e-9);
        // The general case: three by three sheets in a plane. Every triangle of the torus is one of the plane.
        let mut sheets = Vec::new();
        for i in [-1.0, 0.0, 1.0] {
            for j in [-1.0, 0.0, 1.0] {
                sheets.extend(
                    numbers
                        .chunks(2)
                        .map(|pair| polygon(&[(6.0 * pair[0] + 6.0 * i, 4.0 * pair[1] + 4.0 * j)], false)),
                );
            }
        }
        sheets.insert(
            0,
            polygon(&[(-7.0, -5.0), (13.0, -5.0), (13.0, 9.0), (-7.0, 9.0)], false),
        );
        let plane = Triangulation::new(&sheets).expect("nine sheets");
        let on_grid = |t: &Triangulation| -> Vec<[(f64, f64); 3]> {
            // The points of the torus lie on the grids of its periods; those of the plane as given. Compared after
            // rounding both to the same grid, far above the step and far below the distances of the points.
            let round = |x: f64| (x * 1e9).round() / 1e9;
            let mut all: Vec<[(f64, f64); 3]> = placed_triangles(t, Vec2::ZERO)
                .into_iter()
                .map(|triangle| triangle.map(|(x, y)| (round(x), round(y))))
                .collect();
            all.sort_by(|a, b| a.partial_cmp(b).expect("finite"));
            all
        };
        let in_plane = on_grid(&plane);
        let round = |x: f64| (x * 1e9).round() / 1e9;
        for triangle in on_grid(&torus) {
            let found = [-6.0, 0.0, 6.0].iter().any(|bx| {
                [-4.0, 0.0, 4.0].iter().any(|by| {
                    let there = triangle.map(|(x, y)| (round(x + bx), round(y + by)));
                    in_plane
                        .binary_search_by(|t| t.partial_cmp(&there).expect("finite"))
                        .is_ok()
                })
            });
            assert!(found, "{triangle:?} is no triangle of nine sheets in a plane");
        }
        // Insertions keep it a triangulation of the whole torus.
        for round in 0..80 {
            let k = torus.triangles().nth(round % 9).expect("triangles");
            let [a, b, c] = torus.placed(k);
            if round % 3 == 0 {
                torus.split_side(k, round % 3);
            } else {
                torus.insert_in(k, (a + b + c) * (1.0 / 3.0));
            }
        }
        check(&torus);
        assert!((area(&torus) - 24.0).abs() < 1e-9);
    }

    #[test]
    fn a_region_of_a_plane_that_closes_both_ways_lies_left_of_its_polygons() {
        // A hole run clockwise (the region left of it, around it), and a band between two polygons around x.
        let hole = polygon(&[(1.0, 1.0), (1.0, 2.0), (2.0, 2.0), (2.0, 1.0)], false);
        let around = Triangulation::closing([Some(6.0), Some(4.0)], std::slice::from_ref(&hole), None)
            .expect("a torus with a hole");
        check(&around);
        assert!((area(&around) - 23.0).abs() < 1e-9);
        let lower = winding(&[(0.0, 1.0), (2.0, 1.2), (4.0, 1.0)], 1);
        let upper = winding(&[(5.0, 3.0), (3.0, 3.1), (1.0, 3.0)], -1);
        let band = Triangulation::closing([Some(6.0), Some(4.0)], &[lower, upper], None).expect("a band");
        check(&band);
        let between = area(&band);
        assert!(
            between > 10.0 && between < 14.0,
            "the band between the polygons, not around them: {between}"
        );
        // One rim alone bounds nothing.
        let single = winding(&[(0.0, 1.0), (2.0, 1.2), (4.0, 1.0)], 1);
        assert_eq!(
            Triangulation::closing([Some(6.0), Some(4.0)], &[single], None).err(),
            Some(TriangulationError::Open)
        );
    }
}
