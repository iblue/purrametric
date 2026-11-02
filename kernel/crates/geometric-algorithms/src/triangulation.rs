//! The constrained Delaunay triangulation of a region in the plane bounded by closed polygons (outer boundaries and
//! holes), with the insertion of further points for refinement.
//!
//! Built incrementally: a triangle around all points, then every point inserted with flips to the Delaunay
//! triangulation, then every side of the polygons forced into it by removing the triangles it crosses and
//! triangulating the two polygons on its sides anew (each again Delaunay), then the triangles classified by the parity
//! of the polygon sides crossed from the outside. A region is what lies inside an odd number of polygons, so the
//! orientation of the polygons does not matter and a side that occurs twice (a slit) bounds nothing.
//!
//! All decisions are made by the exact predicates, so the result is a function of the input on every platform. The
//! triangulation lies in a plane without units; whoever calls it (e.g. a tessellation in the parameter plane of a
//! surface) decides what is fine enough.

use std::cmp::Ordering;

use pm_numerics::{Box2, Vec2, compare_exact, equal_exact, in_circle, larger_exact, orient};

/// No triangle: across a side of the enclosing triangle.
const NONE: u32 = u32::MAX;

/// The vertices of the enclosing triangle, which come before the points of the input: a triangle has three.
const ENCLOSING: u32 = 3;

/// How far the enclosing triangle reaches beyond the points, in multiples of the larger side of their box. Every
/// factor above 2 encloses the box; 16 keeps the triangles at its corners far from the points. Exact predicates make a
/// larger factor cost no accuracy; it only has to be finite.
const ENCLOSING_FACTOR: f64 = 16.0;

/// What a side of a triangle is.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum Side {
    /// An inner side, free to flip.
    Interior,
    /// A side of a polygon that refinement must not split, e.g. a boundary shared with a neighbour.
    Fixed,
    /// A side of a polygon that refinement may split at its midpoint, e.g. a seam inside a surface.
    Splittable,
}

/// A closed polygon of the input: `points[i]` to `points[i + 1]`, the last back to the first.
///
/// Invariant: `splittable` has one entry per side, `splittable[i]` for the side from `points[i]`. Established by the
/// caller.
#[derive(Clone, Debug, PartialEq, Default)]
pub struct Polygon {
    /// The corners in order.
    pub points: Vec<Vec2>,
    /// Per side, whether refinement may split it.
    pub splittable: Vec<bool>,
}

impl Polygon {
    /// The winding number of the polygon around `p`: how often it turns counterclockwise around the point, negative
    /// for clockwise turns, 0 outside. Counted by the crossings of the sides with the ray from `p` towards +x, a side
    /// that starts on the ray's height counting as above it, so that a corner on the ray counts once. A point on a
    /// side gets the count of one of its two neighbourhoods.
    ///
    /// The heights are coordinates of the input, compared exactly by the half-open rule of the ray; the side of the
    /// point against a side of the polygon is the exact orientation ([`orient`]), like every decision of the
    /// triangulation, which has no tolerance.
    ///
    /// # Cost
    /// O(corners), no allocation.
    pub fn winding(&self, p: Vec2) -> i32 {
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

/// Where [`Triangulation::walk`] ends.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Walk {
    /// The triangle that holds the point, inside or on its rim.
    Reached(u32),
    /// The triangle and the index of its side of a polygon that the way would cross.
    Blocked(u32, usize),
}

/// Why a region cannot be triangulated. A failure of the input, not a bug.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum TriangulationError {
    /// Two sides of the polygons cross, or a corner lies inside another side.
    Crossing,
}

/// A side of a polygon in the triangulation: how often the polygons contain it, and whether refinement may split it.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Default)]
struct Constraint {
    count: u8,
    splittable: bool,
}

/// The triangulation.
///
/// Invariants: the alive triangles tile the enclosing triangle, each counterclockwise; `neighbours[t][i]` is the
/// triangle across side i (the side opposite corner i), which lists `t` across the same side; a side of a polygon
/// carries the same constraint in both triangles; every alive triangle is constrained Delaunay (no corner of a
/// neighbour across an inner side lies inside its circle); `inside` is the parity of the polygon sides between the
/// triangle and the outside. Established by [`Triangulation::new`] and kept by the insertions.
///
/// # Cost
/// Per point about 3 triangles of 61 bytes plus the point; construction O(n^1.5) for the walks of n points and O(k)
/// per side of a polygon for the k triangles it crosses.
#[derive(Clone, Debug)]
pub struct Triangulation {
    points: Vec<Vec2>,
    corners: Vec<[u32; 3]>,
    neighbours: Vec<[u32; 3]>,
    constraints: Vec<[Constraint; 3]>,
    inside: Vec<bool>,
    alive: Vec<bool>,
    versions: Vec<u32>,
    free: Vec<u32>,
    at_vertex: Vec<u32>,
    last: u32,
    boundary: Vec<(u32, u32, u32, Constraint)>,
    created: Vec<u32>,
    changed: Vec<u32>,
    stack: Vec<u32>,
    input: Vec<Vec<u32>>,
}

impl Triangulation {
    /// The constrained Delaunay triangulation of the region inside an odd number of `polygons`. Points that are equal
    /// bit for bit are one vertex; the vertices are numbered in the order of their first occurrence.
    ///
    /// # Preconditions
    /// Every point is finite; every polygon has as many `splittable` entries as points.
    ///
    /// # Errors
    /// [`TriangulationError::Crossing`] if two sides cross or a corner lies inside a side.
    ///
    /// # Cost
    /// O(n^1.5) for n points; a few allocations, none per point.
    pub fn new(polygons: &[Polygon]) -> Result<Triangulation, TriangulationError> {
        for p in polygons.iter().flat_map(|p| &p.points) {
            assert!(p.is_finite(), "a point to triangulate is finite, got {p:?}");
        }
        let bounds = Box2::from_points(polygons.iter().flat_map(|p| p.points.iter().copied()));
        let (lo, hi) = if bounds.is_empty() {
            (Vec2::ZERO, Vec2::ZERO)
        } else {
            (bounds.min, bounds.max)
        };
        let extent = larger_exact(
            hi.x - lo.x,
            hi.y - lo.y,
            "extents of the box of the input, of which the larger sizes the enclosing triangle; a tie changes nothing",
        );
        let size = larger_exact(
            extent,
            1.0,
            "an extent of the input against the unit, the floor of the size of the enclosing triangle; a tie changes \
             nothing",
        ) * ENCLOSING_FACTOR;
        let c = (lo + hi) * 0.5;
        let mut t = Triangulation {
            points: vec![
                Vec2::new(c.x - size, c.y - size),
                Vec2::new(c.x + size, c.y - size),
                Vec2::new(c.x, c.y + size),
            ],
            corners: vec![[0, 1, 2]],
            neighbours: vec![[NONE; 3]],
            constraints: vec![[Constraint::default(); 3]],
            inside: vec![false],
            alive: vec![true],
            versions: vec![0],
            free: Vec::new(),
            at_vertex: vec![0, 0, 0],
            last: 0,
            boundary: Vec::new(),
            created: Vec::new(),
            changed: Vec::new(),
            stack: Vec::new(),
            input: Vec::new(),
        };
        let mut rings: Vec<Vec<(u32, bool)>> = Vec::with_capacity(polygons.len());
        for polygon in polygons {
            assert_eq!(
                polygon.points.len(),
                polygon.splittable.len(),
                "a polygon has one entry of splittable per side"
            );
            let ring = polygon
                .points
                .iter()
                .zip(&polygon.splittable)
                .map(|(&p, &s)| (t.insert_point(p), s))
                .collect();
            rings.push(ring);
        }
        for ring in &rings {
            for (i, &(a, splittable)) in ring.iter().enumerate() {
                let b = ring[(i + 1) % ring.len()].0;
                if a != b {
                    t.insert_segment(a, b, splittable)?;
                }
            }
        }
        t.input = rings
            .iter()
            .map(|ring| ring.iter().map(|&(v, _)| v - ENCLOSING).collect())
            .collect();
        t.classify();
        t.changed.clear();
        Ok(t)
    }

    /// The vertex of every point of the input: `input_vertices()[i][j]` for `polygons[i].points[j]`. Points equal bit
    /// for bit share a vertex.
    pub fn input_vertices(&self) -> &[Vec<u32>] {
        &self.input
    }

    /// The triangles written by the last insertion ([`Triangulation::insert_in`] or [`Triangulation::split_side`]),
    /// including some that a later flip of the same insertion replaced again; [`Triangulation::contains`] and
    /// [`Triangulation::version`] tell which are current. For refinement, which has to look at them anew.
    pub fn changed(&self) -> &[u32] {
        &self.changed
    }

    /// The points, in the order of their vertex numbers (the input first, then the inserted ones).
    pub fn points(&self) -> &[Vec2] {
        &self.points[ENCLOSING as usize..]
    }

    /// The point of a vertex.
    ///
    /// # Preconditions
    /// `vertex` < the number of points.
    pub fn point(&self, vertex: u32) -> Vec2 {
        self.points[(vertex + ENCLOSING) as usize]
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
        self.corners[triangle as usize].map(|v| v - ENCLOSING)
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
        let n = self.neighbours[triangle as usize][i];
        if n == NONE || !self.inside[n as usize] {
            return None;
        }
        let (x, y) = Triangulation::side_ends(self.corners[triangle as usize], i);
        let j = self
            .side_index(n, y, x)
            .expect("the triangle across a side has it, the other way round");
        Some((n, j))
    }

    /// Inserts `point` into `triangle` and restores the Delaunay property by flips; returns its vertex. Empty if the
    /// point does not lie strictly inside the triangle (on a side or outside), which leaves the triangulation
    /// unchanged.
    ///
    /// # Preconditions
    /// The triangle lies in the region; the point is finite.
    ///
    /// # Cost
    /// O(flips), on average a few; no allocation once the buffers have grown.
    pub fn insert_in(&mut self, triangle: u32, point: Vec2) -> Option<u32> {
        assert!(self.contains(triangle), "triangle {triangle} lies in the region");
        let [a, b, c] = self.corners[triangle as usize];
        let strictly = [(a, b), (b, c), (c, a)]
            .iter()
            .all(|&(x, y)| orient(self.pt(x), self.pt(y), point) == Ordering::Greater);
        if !strictly {
            return None;
        }
        self.changed.clear();
        let v = self.push_point(point);
        self.split_triangle(triangle, v);
        self.legalize(v);
        Some(v - ENCLOSING)
    }

    /// Splits side `i` of the triangle at its midpoint, together with the triangle across it, and restores the
    /// Delaunay property by flips; a splittable polygon side becomes two splittable sides. Returns the new vertex.
    ///
    /// # Preconditions
    /// The triangle lies in the region; the side is not [`Side::Fixed`].
    ///
    /// # Cost
    /// O(flips).
    pub fn split_side(&mut self, triangle: u32, i: usize) -> u32 {
        assert!(self.side(triangle, i) != Side::Fixed, "a fixed side is not split");
        let c = self.corners[triangle as usize];
        let (q, r) = Triangulation::side_ends(c, i);
        let mid = (self.pt(q) + self.pt(r)) * 0.5;
        self.changed.clear();
        let v = self.push_point(mid);
        self.split_side_at(triangle, i, v);
        self.legalize(v);
        v - ENCLOSING
    }

    /// Where the straight way from the centre of `triangle` to `point` leads inside the region: to the triangle that
    /// holds the point (inside or on its rim), or to the first side of a polygon it would cross. For refinement, whose
    /// new point must not lie beyond a side of the region or across one.
    ///
    /// # Preconditions
    /// The triangle lies in the region; the point is finite.
    ///
    /// # Cost
    /// O(triangles crossed), no allocation.
    pub fn walk(&self, triangle: u32, point: Vec2) -> Walk {
        assert!(self.contains(triangle), "triangle {triangle} lies in the region");
        let [a, b, c] = self.corners[triangle as usize].map(|v| self.pt(v));
        let start = (a + b + c) * (1.0 / 3.0);
        let mut t = triangle;
        loop {
            let c = self.corners[t as usize];
            // The side the way leaves t by: the point lies beyond it, and its ends lie on either side of the way, the
            // first end left of it or on it, so that a way through a corner leaves by one side only.
            let exit = (0..3).find(|&i| {
                let (x, y) = Triangulation::side_ends(c, i);
                orient(self.pt(x), self.pt(y), point) == Ordering::Less
                    && orient(start, point, self.pt(x)) != Ordering::Greater
                    && orient(start, point, self.pt(y)) == Ordering::Greater
            });
            let Some(i) = exit else {
                return Walk::Reached(t);
            };
            let n = self.neighbours[t as usize][i];
            if self.constraints[t as usize][i].count > 0 || n == NONE || !self.inside[n as usize] {
                return Walk::Blocked(t, i);
            }
            t = n;
        }
    }

    /// The first side of a polygon that `point` encroaches upon among those it would see once inserted, as a triangle
    /// and the index of its side: a side on the rim of the cavity of the point (the triangles of the region whose
    /// circle holds it, reached from `triangle` across inner sides, which its insertion replaces by triangles at the
    /// point), whose circle with the side as its diameter holds the point (it sees the side at a right angle or more).
    /// Empty if there is none. The sides are taken in the order of a search from `triangle`, so the answer is a
    /// function of the triangulation and the point.
    ///
    /// Decision: the whole cavity, not only the sides of `triangle`. A point inserted beside a side of a polygon that
    /// is not a side of the triangle holding it (the centre of the circle of a right triangle at a seam, on its
    /// hypotenuse, which lies in the triangle across the hypotenuse) still becomes a corner of a triangle on that
    /// side, a sliver, whose own centre lies on its hypotenuse again: a refinement that tested only the triangle
    /// holding the point graded towards the side without end. Rejected: every side of every polygon, which costs
    /// O(sides) per point and finds sides the point cannot see.
    ///
    /// # Preconditions
    /// The triangle lies in the region and holds the point (inside or on its rim); the point is finite.
    ///
    /// # Cost
    /// O(triangles of the cavity · their number) with `cavity` as the buffer of the search, on average a few; no
    /// allocation once the buffer has grown.
    pub fn encroached(&self, triangle: u32, point: Vec2, cavity: &mut Vec<u32>) -> Option<(u32, usize)> {
        assert!(self.contains(triangle), "triangle {triangle} lies in the region");
        cavity.clear();
        cavity.push(triangle);
        let mut next = 0;
        while let Some(&t) = cavity.get(next) {
            next += 1;
            let c = self.corners[t as usize];
            for i in 0..3 {
                if self.constraints[t as usize][i].count > 0 {
                    let (x, y) = Triangulation::side_ends(c, i);
                    // The point sees the side at a right angle or more: the dot product of the ways to its ends is not
                    // positive. The rule of refinement, without a tolerance in a plane without units: on the circle the
                    // side counts as encroached upon, and a rounding to either side leaves a valid refinement (the
                    // side split, or the point inserted beside it).
                    let encroaching = compare_exact(
                        (self.pt(x) - point).dot(self.pt(y) - point),
                        0.0,
                        "the rule of encroachment, which counts a point on the circle of the side; either answer at \
                         the circle refines validly",
                    ) != Ordering::Greater;
                    if encroaching {
                        return Some((t, i));
                    }
                    continue;
                }
                let n = self.neighbours[t as usize][i];
                if n == NONE || !self.inside[n as usize] || cavity.contains(&n) {
                    continue;
                }
                let [a, b, d] = self.corners[n as usize].map(|v| self.pt(v));
                if in_circle(a, b, d, point) == Ordering::Greater {
                    cavity.push(n);
                }
            }
        }
        None
    }

    /// The triangle of the region with the side from the vertex `from` to the vertex `to` (counterclockwise in it),
    /// and the index of that side; empty if there is no such side in the region.
    ///
    /// # Preconditions
    /// Both vertices exist.
    ///
    /// # Cost
    /// O(triangles around `from`).
    pub fn side_between(&self, from: u32, to: u32) -> Option<(u32, usize)> {
        self.find_side(from + ENCLOSING, to + ENCLOSING)
            .filter(|&(t, _)| self.inside[t as usize])
    }

    /// The point of an internal vertex.
    fn pt(&self, v: u32) -> Vec2 {
        self.points[v as usize]
    }

    /// Appends a point and returns its internal vertex.
    fn push_point(&mut self, p: Vec2) -> u32 {
        self.points.push(p);
        self.at_vertex.push(NONE);
        (self.points.len() - 1) as u32
    }

    /// Inserts a point of the input: an existing vertex if equal bit for bit, otherwise a new one inside a triangle
    /// or on a side, followed by the flips.
    fn insert_point(&mut self, p: Vec2) -> u32 {
        let (t, location) = self.locate(p);
        match location {
            Location::Corner(v) => v,
            Location::Inside => {
                let v = self.push_point(p);
                self.split_triangle(t, v);
                self.legalize(v);
                v
            }
            Location::OnSide(i) => {
                let v = self.push_point(p);
                self.split_side_at(t, i, v);
                self.legalize(v);
                v
            }
        }
    }

    /// The triangle containing `p` by a walk from the last triangle towards the point: across every side of which
    /// `p` lies on the outer side. Terminates on a Delaunay triangulation, which this is while points are inserted
    /// (before any polygon side is forced in).
    fn locate(&mut self, p: Vec2) -> (u32, Location) {
        let mut t = self.last;
        'walk: loop {
            let c = self.corners[t as usize];
            for i in 0..3 {
                let (x, y) = Triangulation::side_ends(c, i);
                if orient(self.pt(x), self.pt(y), p) == Ordering::Less {
                    t = self.neighbours[t as usize][i];
                    assert_ne!(t, NONE, "every point lies inside the enclosing triangle");
                    continue 'walk;
                }
            }
            self.last = t;
            for (k, &v) in c.iter().enumerate() {
                if equal_exact(
                    &self.pt(v),
                    &p,
                    "a point of the input against the vertices made of it: copies, or another point",
                ) {
                    return (t, Location::Corner(c[k]));
                }
            }
            for i in 0..3 {
                let (x, y) = Triangulation::side_ends(c, i);
                if orient(self.pt(x), self.pt(y), p) == Ordering::Equal {
                    return (t, Location::OnSide(i));
                }
            }
            return (t, Location::Inside);
        }
    }

    /// Replaces triangle t by three around the vertex v inside it.
    fn split_triangle(&mut self, t: u32, v: u32) {
        let [a, b, c] = self.corners[t as usize];
        let inside = self.inside[t as usize];
        self.replace(&[t], &[([a, b, v], inside), ([b, c, v], inside), ([c, a, v], inside)]);
    }

    /// Replaces triangle t and the triangle across its side i by four around the vertex v on that side; the halves
    /// of a constrained side keep its constraint.
    fn split_side_at(&mut self, t: u32, i: usize, v: u32) {
        let c = self.corners[t as usize];
        let (p, (q, r)) = (c[i], Triangulation::side_ends(c, i));
        let u = self.neighbours[t as usize][i];
        assert_ne!(
            u, NONE,
            "a side inside the enclosing triangle has a triangle on both sides"
        );
        let s = self.apex(u, q, r);
        let constraint = self.constraints[t as usize][i];
        let (ti, ui) = (self.inside[t as usize], self.inside[u as usize]);
        self.replace(
            &[t, u],
            &[([p, q, v], ti), ([p, v, r], ti), ([s, r, v], ui), ([s, v, q], ui)],
        );
        self.constrain(q, v, constraint);
        self.constrain(v, r, constraint);
    }

    /// The corner of triangle u that is not on the side from x to y.
    fn apex(&self, u: u32, x: u32, y: u32) -> u32 {
        *self.corners[u as usize]
            .iter()
            .find(|&&w| w != x && w != y)
            .expect("a triangle has a corner off each of its sides")
    }

    /// Restores the Delaunay property around the new vertex v: every side opposite v whose neighbour has a corner
    /// inside the circle of the triangle is flipped, and the two new sides opposite v are checked in turn. Sides of
    /// polygons are never flipped.
    fn legalize(&mut self, v: u32) {
        self.stack.clear();
        self.stack.extend_from_slice(&self.created);
        while let Some(t) = self.stack.pop() {
            if !self.alive[t as usize] {
                continue;
            }
            let Some(i) = self.corner_index(t, v) else {
                continue;
            };
            let c = self.corners[t as usize];
            if self.constraints[t as usize][i].count > 0 {
                continue;
            }
            let n = self.neighbours[t as usize][i];
            if n == NONE {
                continue;
            }
            let (q, r) = Triangulation::side_ends(c, i);
            let d = self.apex(n, q, r);
            if in_circle(self.pt(c[0]), self.pt(c[1]), self.pt(c[2]), self.pt(d)) == Ordering::Greater {
                let inside = self.inside[t as usize];
                self.replace(&[t, n], &[([v, q, d], inside), ([v, d, r], inside)]);
                let created = [self.created[0], self.created[1]];
                self.stack.extend_from_slice(&created);
            }
        }
    }

    /// Marks the side between the vertices x and y in both of its triangles with `constraint`.
    fn constrain(&mut self, x: u32, y: u32, constraint: Constraint) {
        for t in [self.find_side(x, y), self.find_side(y, x)] {
            let (t, i) = t.expect("the side exists in both directions");
            self.constraints[t as usize][i] = constraint;
        }
    }

    /// The triangle with the directed side from x to y, and the index of that side.
    fn find_side(&self, x: u32, y: u32) -> Option<(u32, usize)> {
        self.fan(x).find_map(|(t, k)| {
            (Triangulation::side_ends(self.corners[t as usize], k).0 == y).then_some((t, (k + 2) % 3))
        })
    }

    /// The triangles around vertex `x`, counterclockwise from the one it was last placed in, each with the index of `x`
    /// among its corners; up to the enclosing triangle if `x` lies on its rim.
    fn fan(&self, x: u32) -> impl Iterator<Item = (u32, usize)> + '_ {
        let start = self.at_vertex[x as usize];
        let mut next = Some(start);
        std::iter::from_fn(move || {
            let t = next?;
            let k = self
                .corner_index(t, x)
                .expect("the triangle at a vertex has it as a corner");
            // The next triangle counterclockwise around x lies across the side from x to the corner after the
            // next, the side opposite the next corner.
            let n = self.neighbours[t as usize][(k + 1) % 3];
            next = (n != NONE && n != start).then_some(n);
            Some((t, k))
        })
    }

    /// The index of `v` among the corners of triangle `t`; empty if it is none of them.
    fn corner_index(&self, t: u32, v: u32) -> Option<usize> {
        self.corners[t as usize].iter().position(|&w| w == v)
    }

    /// The index of the directed side from x to y in triangle `t`; empty if `t` has no such side.
    fn side_index(&self, t: u32, x: u32, y: u32) -> Option<usize> {
        Triangulation::side_of(self.corners[t as usize], x, y)
    }

    /// The index of the directed side from x to y in a triangle with the corners `c`; empty if it has no such side.
    fn side_of(c: [u32; 3], x: u32, y: u32) -> Option<usize> {
        (0..3).find(|&i| Triangulation::side_ends(c, i) == (x, y))
    }

    /// Replaces the triangles `old` by `new` (corners and whether inside), which must tile the same region; the
    /// neighbours of the new triangles are found by their sides, among each other and on the boundary of the region.
    /// The new triangles are left in `created`, in the order of `new`.
    ///
    /// # Cost
    /// O(k²) for k = `old.len()` + `new.len()`, usually 2 + 2 or 2 + 4: a side of a new triangle is sought only among
    /// the later ones, because an earlier one has paired it already. No allocation beyond the lists it keeps.
    fn replace(&mut self, old: &[u32], new: &[([u32; 3], bool)]) {
        self.boundary.clear();
        for &t in old {
            let c = self.corners[t as usize];
            for i in 0..3 {
                let n = self.neighbours[t as usize][i];
                if !old.contains(&n) {
                    let constraint = self.constraints[t as usize][i];
                    let (x, y) = Triangulation::side_ends(c, i);
                    self.boundary.push((x, y, n, constraint));
                }
            }
        }
        for &t in old {
            self.alive[t as usize] = false;
            self.versions[t as usize] += 1;
            self.free.push(t);
        }
        self.created.clear();
        for &(corners, inside) in new {
            let t = match self.free.pop() {
                Some(t) => {
                    let i = t as usize;
                    self.corners[i] = corners;
                    self.neighbours[i] = [NONE; 3];
                    self.constraints[i] = [Constraint::default(); 3];
                    self.inside[i] = inside;
                    self.alive[i] = true;
                    self.versions[i] += 1;
                    t
                }
                None => {
                    self.corners.push(corners);
                    self.neighbours.push([NONE; 3]);
                    self.constraints.push([Constraint::default(); 3]);
                    self.inside.push(inside);
                    self.alive.push(true);
                    self.versions.push(0);
                    (self.corners.len() - 1) as u32
                }
            };
            for v in corners {
                self.at_vertex[v as usize] = t;
            }
            self.created.push(t);
            self.changed.push(t);
        }
        for (k, &(c, _)) in new.iter().enumerate() {
            let t = self.created[k];
            for i in 0..3 {
                if self.neighbours[t as usize][i] != NONE {
                    continue;
                }
                let (x, y) = Triangulation::side_ends(c, i);
                let twin = new
                    .iter()
                    .enumerate()
                    .skip(k + 1)
                    .find_map(|(m, &(other, _))| Some((m, Triangulation::side_of(other, y, x)?)));
                if let Some((m, j)) = twin {
                    let u = self.created[m];
                    self.neighbours[t as usize][i] = u;
                    self.neighbours[u as usize][j] = t;
                    continue;
                }
                let &(_, _, n, constraint) = self
                    .boundary
                    .iter()
                    .find(|&&(bx, by, _, _)| bx == x && by == y)
                    .expect("the new triangles tile the region of the old ones");
                self.neighbours[t as usize][i] = n;
                self.constraints[t as usize][i] = constraint;
                if n != NONE {
                    let j = self
                        .side_index(n, y, x)
                        .expect("a neighbour has the side in the other direction");
                    self.neighbours[n as usize][j] = t;
                }
            }
        }
        if let Some(&t) = self.created.first() {
            self.last = t;
        }
    }

    /// Forces the side from a to b into the triangulation, through collinear vertices piece by piece.
    fn insert_segment(&mut self, mut a: u32, b: u32, splittable: bool) -> Result<(), TriangulationError> {
        while a != b {
            let (start, end) = self.find_start(a, b)?;
            let reached = match start {
                Start::Side(t) => self.cut(a, b, t)?,
                Start::Vertex => end,
            };
            self.add_constraint(a, reached, splittable);
            a = reached;
        }
        Ok(())
    }

    /// Adds one occurrence of the polygon side between a and b; a side that is fixed for one polygon stays fixed.
    fn add_constraint(&mut self, a: u32, b: u32, splittable: bool) {
        let (t, i) = self.find_side(a, b).expect("the side exists after forcing it in");
        let old = self.constraints[t as usize][i];
        let constraint = Constraint {
            count: old.count.saturating_add(1),
            splittable: if old.count == 0 {
                splittable
            } else {
                old.splittable && splittable
            },
        };
        self.constrain(a, b, constraint);
    }

    /// Around vertex a: the side to b if it exists, a vertex on the way from a to b, or the triangle whose opposite
    /// side the segment crosses first.
    fn find_start(&self, a: u32, b: u32) -> Result<(Start, u32), TriangulationError> {
        let (pa, pb) = (self.pt(a), self.pt(b));
        for (t, k) in self.fan(a) {
            let (q, r) = Triangulation::side_ends(self.corners[t as usize], k);
            for w in [q, r] {
                if w == b {
                    return Ok((Start::Vertex, b));
                }
                let pw = self.pt(w);
                // w lies on the segment from a to b, short of b. The points are exactly collinear, so the two products
                // of the dot product of their differences have one sign, which rounding keeps; and the squared
                // lengths of differences from a along one ray are rounded monotonically, so their order is never
                // reversed (a tie, w within a rounding of b, is not short of it).
                if orient(pa, pb, pw) == Ordering::Equal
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
                    ) == Ordering::Less
                {
                    return Ok((Start::Vertex, w));
                }
            }
            if orient(pa, pb, self.pt(q)) == Ordering::Less && orient(pa, pb, self.pt(r)) == Ordering::Greater {
                return Ok((Start::Side(t), b));
            }
        }
        Err(TriangulationError::Crossing)
    }

    /// Removes the triangles the segment from a towards b crosses, beginning with t, up to b or a vertex on the
    /// segment, and triangulates the polygons on both sides; returns the vertex reached.
    fn cut(&mut self, a: u32, b: u32, t: u32) -> Result<u32, TriangulationError> {
        let (pa, pb) = (self.pt(a), self.pt(b));
        let k = self.corner_index(t, a).expect("the start has a as a corner");
        let (mut q, mut r) = Triangulation::side_ends(self.corners[t as usize], k);
        let mut cavity = vec![t];
        let (mut left, mut right) = (vec![r], vec![q]);
        let mut current = t;
        let end = loop {
            let side = self
                .side_index(current, q, r)
                .expect("the crossed side is a side of the current triangle");
            if self.constraints[current as usize][side].count > 0 {
                return Err(TriangulationError::Crossing);
            }
            let u = self.neighbours[current as usize][side];
            assert_ne!(u, NONE, "a segment between points stays inside the enclosing triangle");
            let s = self.apex(u, q, r);
            cavity.push(u);
            if s == b {
                break b;
            }
            match orient(pa, pb, self.pt(s)) {
                Ordering::Greater => {
                    left.push(s);
                    r = s;
                }
                Ordering::Less => {
                    right.push(s);
                    q = s;
                }
                Ordering::Equal => break s,
            }
            current = u;
        };
        let mut new = Vec::new();
        self.fill(a, end, &left, &mut new);
        right.reverse();
        self.fill(end, a, &right, &mut new);
        let new: Vec<([u32; 3], bool)> = new.into_iter().map(|c| (c, false)).collect();
        self.replace(&cavity, &new);
        Ok(end)
    }

    /// Triangulates the polygon from a to b and back along `chain` (all left of a → b, ordered from the side of a to
    /// that of b) such that every triangle is Delaunay within it: the corner whose circle with a and b contains no
    /// other corner of the chain, then both parts on its sides.
    fn fill(&self, a: u32, b: u32, chain: &[u32], out: &mut Vec<[u32; 3]>) {
        if chain.is_empty() {
            return;
        }
        let (pa, pb) = (self.pt(a), self.pt(b));
        let mut best = 0;
        for k in 1..chain.len() {
            if in_circle(pa, pb, self.pt(chain[best]), self.pt(chain[k])) == Ordering::Greater {
                best = k;
            }
        }
        let c = chain[best];
        out.push([a, b, c]);
        self.fill(a, c, &chain[..best], out);
        self.fill(c, b, &chain[best + 1..], out);
    }

    /// Sets `inside` by a walk from the triangles at the enclosing triangle: crossing a side that the polygons contain
    /// an odd number of times changes it.
    fn classify(&mut self) {
        let n = self.corners.len();
        let mut seen = vec![false; n];
        let mut queue = std::collections::VecDeque::new();
        let start = self.at_vertex[0];
        self.inside[start as usize] = false;
        seen[start as usize] = true;
        queue.push_back(start);
        while let Some(t) = queue.pop_front() {
            for i in 0..3 {
                let u = self.neighbours[t as usize][i];
                if u == NONE || seen[u as usize] {
                    continue;
                }
                let odd = self.constraints[t as usize][i].count % 2 == 1;
                self.inside[u as usize] = self.inside[t as usize] != odd;
                seen[u as usize] = true;
                queue.push_back(u);
            }
        }
    }
}

/// Where a point lies relative to a triangle that contains it.
enum Location {
    /// At this corner.
    Corner(u32),
    /// On the side with this index.
    OnSide(usize),
    /// Strictly inside.
    Inside,
}

/// Where the insertion of a segment begins.
enum Start {
    /// The segment leaves vertex a through the triangle and crosses its side opposite a.
    Side(u32),
    /// The segment runs along a side of the triangulation up to a vertex.
    Vertex,
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_winding_of_a_polygon_counts_its_turns_around_a_point() {
        let square = |points: [(f64, f64); 4]| Polygon {
            points: points.iter().map(|&(x, y)| Vec2::new(x, y)).collect(),
            splittable: vec![false; 4],
        };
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

    fn polygon(points: &[(f64, f64)], splittable: bool) -> Polygon {
        Polygon {
            points: points.iter().map(|&(x, y)| Vec2::new(x, y)).collect(),
            splittable: vec![splittable; points.len()],
        }
    }

    fn area(t: &Triangulation) -> f64 {
        t.triangles()
            .map(|k| {
                let [a, b, c] = t.corners(k).map(|v| t.point(v));
                Vec2::double_area(a, b, c) / 2.0
            })
            .sum()
    }

    fn check_delaunay(t: &Triangulation) {
        for k in t.triangles() {
            let [a, b, c] = t.corners(k);
            for i in 0..3 {
                if t.side(k, i) != Side::Interior {
                    continue;
                }
                let n = t.neighbours[k as usize][i];
                let (x, y) = Triangulation::side_ends(t.corners[k as usize], i);
                let d = t.apex(n, x, y);
                let inside = in_circle(t.point(a), t.point(b), t.point(c), t.pt(d));
                assert!(inside != Ordering::Greater, "triangle {k} is not Delaunay");
            }
        }
    }

    /// Every neighbour lists the triangle back across the same side, with the same constraint.
    fn check_neighbours(t: &Triangulation) {
        for k in 0..t.corners.len() {
            if !t.alive[k] {
                continue;
            }
            let c = t.corners[k];
            for i in 0..3 {
                let n = t.neighbours[k][i];
                if n == NONE {
                    continue;
                }
                let (x, y) = Triangulation::side_ends(c, i);
                let j = t.side_index(n, y, x).expect("the neighbour has the side reversed");
                assert_eq!(t.neighbours[n as usize][j], k as u32);
                assert_eq!(t.constraints[n as usize][j], t.constraints[k][i]);
            }
        }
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
        check_neighbours(&t);
        check_delaunay(&t);
        for round in 0..200 {
            let k = t.triangles().nth(round % 7).expect("triangles");
            let [a, b, c] = t.corners(k).map(|v| t.point(v));
            if round % 3 == 0 {
                let side = (0..3).find(|&i| t.side(k, i) != Side::Fixed);
                if let Some(i) = side {
                    t.split_side(k, i);
                }
            } else {
                t.insert_in(k, (a + b + c) * (1.0 / 3.0));
            }
        }
        check_neighbours(&t);
        check_delaunay(&t);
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
        }
        assert_eq!(t.points().len(), 4);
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
        check_delaunay(&t);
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
        check_delaunay(&t);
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
        check_delaunay(&t);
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
        let m = t.split_side(k, i);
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
        t.split_side(interior.0, interior.1);
        assert!((area(&t) - 4.0).abs() < 1e-12);
        check_delaunay(&t);
    }

    #[test]
    fn a_point_encroaches_on_a_side_of_its_cavity_that_the_triangle_holding_it_does_not_have() {
        // A floor with a splittable piece from (0, 0) to (2, 0) and a point above its middle, so that the triangle on
        // the piece has its right angle at (1, 1) and the circle over the piece as its own.
        let mut floor = polygon(
            &[(-3.0, 0.0), (0.0, 0.0), (2.0, 0.0), (5.0, 0.0), (5.0, 7.0), (-3.0, 7.0)],
            false,
        );
        floor.splittable[1] = true;
        let mut t = Triangulation::new(&[floor]).expect("a floor");
        let first = t.triangles().next().expect("a triangle");
        let Walk::Reached(k) = t.walk(first, Vec2::new(1.0, 1.0)) else {
            panic!("the point lies in the region");
        };
        t.insert_in(k, Vec2::new(1.0, 1.0)).expect("strictly inside");
        let mut cavity = Vec::new();
        let ends = |t: &Triangulation, (k, i): (u32, usize)| {
            let (x, y) = Triangulation::side_ends(t.corners(k), i);
            [t.point(x), t.point(y)]
        };
        let first = t.triangles().next().expect("a triangle");
        // Beyond the hypotenuse from (1, 1) to (2, 0), inside the circle over the piece.
        let p = Vec2::new(1.1, 0.97);
        let Walk::Reached(holding) = t.walk(first, p) else {
            panic!("the point lies in the region");
        };
        let own = (0..3).find(|&i| {
            t.side(holding, i) != Side::Interior && {
                let [a, b] = ends(&t, (holding, i));
                (a - p).dot(b - p) <= 0.0
            }
        });
        assert_eq!(own, None, "the triangle holding the point has no side it encroaches on");
        let side = t.encroached(holding, p, &mut cavity).expect("the piece of the floor");
        let mut found = ends(&t, side);
        found.sort_by(|a, b| a.x.total_cmp(&b.x));
        assert_eq!(found, [Vec2::new(0.0, 0.0), Vec2::new(2.0, 0.0)]);
        // Above the circle over the piece no side is encroached on.
        let q = Vec2::new(1.0, 1.5);
        let Walk::Reached(holding) = t.walk(first, q) else {
            panic!("the point lies in the region");
        };
        assert_eq!(t.encroached(holding, q, &mut cavity), None);
        // A point in the triangle on the piece finds it there, as the special case of a cavity of one triangle.
        let r = Vec2::new(1.0, 0.5);
        let Walk::Reached(holding) = t.walk(first, r) else {
            panic!("the point lies in the region");
        };
        let side = t.encroached(holding, r, &mut cavity).expect("the piece of the floor");
        assert_eq!(side.0, holding);
    }

    #[test]
    fn a_walk_reaches_the_triangle_of_a_point_or_stops_at_the_side_of_a_polygon() {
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
            match t.walk(start, target) {
                Walk::Reached(k) => assert!(holds(k, target), "{target:?}"),
                Walk::Blocked(..) => panic!("the way to {target:?} stays inside"),
            }
        }
        // Beyond the region, and across the notch of the L (the way to (1.8, 1.8) passes y = 1 at x = 1.05): stopped
        // at a side of the polygon it would cross.
        for target in [Vec2::new(3.0, 0.5), Vec2::new(1.8, 1.8)] {
            let Walk::Blocked(k, i) = t.walk(start, target) else {
                panic!("the way to {target:?} leaves the region");
            };
            assert_eq!(t.side(k, i), Side::Fixed);
            let (x, y) = Triangulation::side_ends(t.corners(k), i);
            assert!(
                orient(t.point(x), t.point(y), target) == Ordering::Less,
                "the point lies beyond the side"
            );
        }
    }

    #[test]
    fn the_side_between_two_vertices_is_found_in_the_direction_of_its_triangle() {
        let t =
            Triangulation::new(&[polygon(&[(0.0, 0.0), (2.0, 0.0), (2.0, 2.0), (0.0, 2.0)], false)]).expect("a square");
        let (k, i) = t.side_between(0, 1).expect("the bottom side");
        assert_eq!(Triangulation::side_ends(t.corners(k), i), (0, 1));
        // Its other direction lies outside the region.
        assert_eq!(t.side_between(1, 0), None);
        let diagonal = [(0, 2), (1, 3)]
            .iter()
            .filter(|&&(a, b)| t.side_between(a, b).is_some() && t.side_between(b, a).is_some())
            .count();
        assert_eq!(diagonal, 1, "one diagonal splits the square, in both directions");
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
}
