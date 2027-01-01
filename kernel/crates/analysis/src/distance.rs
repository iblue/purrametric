//! The minimum distance between two elements of the topology (a face, an edge or a vertex, in any pairing) with its
//! two feet, certified by branch and bound.
//!
//! Each element is split into cells whose nearest points can be found by one rule each: a vertex is a point; an edge
//! is the open range of its curve and the points at its ends; a face is the interior of its surface over its range in
//! the parameter plane, trimmed by its loops, and the cells of its edges. The nearest points of two elements are those
//! of the nearest pair of cells, and within a pair of open cells they are a stationary point of the squared distance:
//! where the segment between them is normal to a surface and to a curve.
//!
//! The search keeps pairs of pieces of cells (a parameter interval of a curve, a rectangle of the parameter plane of a
//! surface) in a queue by a lower bound of their distance, smallest first, and an upper bound from points it has
//! evaluated, the best pair found. Per pair taken from the queue:
//!
//! 1. A piece of a face that lies wholly inside or outside it (its enclosure does not reach the boundary) is
//!    classified once; one outside is dropped.
//! 2. A pair whose cones of normals or tangents leave no direction for the segment of a stationary point is dropped:
//!    its nearest points lie on the boundary of its cells, which other cells hold.
//! 3. Newton on the squared distance from the middles of both pieces, over the ranges of both cells, gives a local
//!    minimum whose points are an upper bound if they lie in both elements; so do the middles themselves.
//! 4. The larger piece is halved, and each half goes into the queue if its lower bound comes below the best minus
//!    the target.
//!
//! The search ends when the smallest lower bound in the queue reaches the best minus the target, the accuracy of a
//! measurement relative to the size of both elements ([`MEASURE_ACCURACY`]): no pair of points is closer than that.
//! Asked only whether the elements come within a distance (two solids touch where their faces do,
//! [`crate::AnalysisWorld::bodies_touch`]), it ends sooner: at the first pair of points within it, or when the smallest
//! lower bound lies beyond it.
//! The lower bound of a pair of pieces comes from an enclosure of each: a ball about the image of its middle, flattened
//! to a slab about the axis of the normal cone of a piece of a surface and to a tube about the axis of the tangent cone
//! of a piece of a curve. Their thickness is the sine of the opening of the cone times the radius: of the second order
//! in the size of a piece, and exactly 0 on a plane and a line, so that parallel planes and skew lines are decided at
//! once and an isolated minimum after a few halvings. A piece of a surface has its oriented box besides, which holds it
//! more closely where it is long or bent one way only. The surface keeps the enclosures of its pieces, which come up in
//! one pair per piece near them on the other element.
//!
//! Known limit: where the nearest points form a curve or an area (a cylinder parallel to a plane, two coaxial
//! cylinders), every piece along it stays near the best, and the halvings reach the target only in pieces whose
//! enclosures have shrunk below it. The search then ends at [`DISTANCE_MAX_PAIRS`] pairs, with the distance of its
//! feet still that of a local minimum to the rounding of Newton, and reports the lower bound it has proven
//! ([`Distance::lower`]) instead of claiming the target.

use std::cmp::{Ordering, Reverse};
use std::collections::BinaryHeap;

use pm_face_algorithms::prelude::*;
use pm_face_algorithms::{Containment, Containment3};
use pm_geometry::{CurveEval, FirstOrderEnclosures, NormalCone, SurfaceEval};
use pm_numerics::{
    Box2, Box3, BoxTree, Comparison, MEASURE_ACCURACY, Newton, OrientedBox, Range, Vec2, Vec3, asin, compare_exact,
    compare_with_tolerance, equal_exact, larger_exact, largest_exact, same_parameter, sin, smaller_exact,
    total_order_key,
};
use pm_oriented_geometry::prelude::*;
use pm_topology::{BodyId, BodyKind, BodyRef, EdgeId, EdgeRef, FaceId, FaceRef, VertexId, World};

use crate::inquiry::tolerance;

/// How many pairs of pieces the search takes from its queue at most. Enough for an isolated minimum, which needs a
/// few pairs per halving of the pieces down to the target and some hundreds in all; a set of nearest points along a
/// curve takes about as many pairs per halving as pieces fit along it, and this many bound such a search at a few
/// hundred milliseconds with a proven lower bound within a fraction of a micrometre on parts of common size.
pub const DISTANCE_MAX_PAIRS: usize = 1 << 14;

/// An element of the topology whose distance is measured.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum Element {
    /// A face, trimmed by its loops.
    Face(FaceId),
    /// An edge over its range.
    Edge(EdgeId),
    /// A vertex.
    Vertex(VertexId),
}

/// The minimum distance between two elements ([`crate::AnalysisWorld::distance`]).
///
/// Invariant: `distance` = |`feet[1]` − `feet[0]`|, `feet[0]` lies on the first element and `feet[1]` on the second;
/// 0 ≤ `lower` ≤ `distance`, and no point of the first element lies nearer than `lower` to one of the second.
/// Established by [`crate::AnalysisWorld::distance`].
///
/// # Cost
/// 72 bytes, `Copy`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Distance {
    /// The distance between the feet, the smallest the search found.
    pub distance: f64,
    /// The nearest points: on the first element, on the second.
    pub feet: [Vec3; 2],
    /// A distance no two points of the elements come closer than: at least `distance` − `target` when the search
    /// reached its target ([`Distance::is_certified`]).
    pub lower: f64,
    /// The accuracy the search aimed at, in mm: [`MEASURE_ACCURACY`] times the diagonal of the box of both elements.
    pub target: f64,
}

impl Distance {
    /// True if the search proved that no two points lie closer than `distance` − `target`; false where it ended at
    /// [`DISTANCE_MAX_PAIRS`] (see the module), and `lower` is what it proved.
    pub fn is_certified(&self) -> bool {
        compare_exact(
            self.lower,
            self.distance - self.target,
            "a proven bound against the target it was searched to, as computed by the same subtraction",
        ) != Ordering::Less
    }
}

/// A cell of an element: one rule finds the nearest points within it.
#[derive(Clone, Copy)]
enum Cell<'w> {
    /// A point: a vertex, or the end of an edge without one.
    Point(Vec3),
    /// The open range of the curve of an edge; its ends are cells of their own unless the edge is a ring.
    Curve(EdgeRef<'w>),
    /// The interior of a face over its range in the parameter plane.
    Surface(FaceRef<'w>),
}

impl Cell<'_> {
    /// The number of parameters of the cell.
    fn dimension(self) -> usize {
        match self {
            Cell::Point(_) => 0,
            Cell::Curve(_) => 1,
            Cell::Surface(_) => 2,
        }
    }

    /// The piece of the whole cell.
    fn whole(self) -> Piece {
        match self {
            Cell::Point(_) => Piece::Point,
            Cell::Curve(edge) => Piece::Interval(edge.t0(), edge.t1()),
            Cell::Surface(face) => Piece::Region(face.uv_box()),
        }
    }

    /// The point at the parameters `x` (as many as [`Cell::dimension`]), its first derivatives and its second
    /// derivatives, those beyond the dimension zero.
    fn jet(self, x: &[f64]) -> (Vec3, [Vec3; 2], [[Vec3; 2]; 2]) {
        match self {
            Cell::Point(p) => (p, [Vec3::ZERO; 2], [[Vec3::ZERO; 2]; 2]),
            Cell::Curve(edge) => {
                let d = edge.curve().derivatives(x[0], 2);
                (d.at(0), [d.at(1), Vec3::ZERO], [[d.at(2), Vec3::ZERO], [Vec3::ZERO; 2]])
            }
            Cell::Surface(face) => {
                let d = face.surface().derivatives(x[0], x[1], 2);
                (
                    d.at(0, 0),
                    [d.at(1, 0), d.at(0, 1)],
                    [[d.at(2, 0), d.at(1, 1)], [d.at(1, 1), d.at(0, 2)]],
                )
            }
        }
    }

    /// The bounds of the parameters of the cell, the first `dimension` entries.
    fn bounds(self) -> ([f64; 2], [f64; 2]) {
        match self {
            Cell::Point(_) => ([0.0; 2], [0.0; 2]),
            Cell::Curve(edge) => ([edge.t0(), 0.0], [edge.t1(), 0.0]),
            Cell::Surface(face) => {
                let b = face.uv_box();
                ([b.min.x, b.min.y], [b.max.x, b.max.y])
            }
        }
    }

    /// Whether the point at the parameters `x` belongs to the element: always, except for a surface, where the point
    /// must lie in the face or on its boundary; undecided counts as not.
    fn holds(self, x: &[f64]) -> bool {
        match self {
            Cell::Point(_) | Cell::Curve(_) => true,
            Cell::Surface(face) => matches!(
                face.try_classify(Vec2::new(x[0], x[1])),
                Some(Containment::Inside | Containment::Boundary(..))
            ),
        }
    }
}

/// A piece of a cell.
#[derive(Clone, Copy, Debug)]
enum Piece {
    /// The whole point.
    Point,
    /// A parameter interval of a curve.
    Interval(f64, f64),
    /// A rectangle of the parameter plane of a surface.
    Region(Box2),
}

impl Piece {
    /// The middle of the piece, as parameters.
    fn middle(self) -> [f64; 2] {
        match self {
            Piece::Point => [0.0; 2],
            Piece::Interval(a, b) => [(a + b) / 2.0, 0.0],
            Piece::Region(r) => [r.center().x, r.center().y],
        }
    }
}

/// Where a piece of a face lies relative to the face. Pieces of edges and points are always inside.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Status {
    /// Wholly in the element.
    Inside,
    /// Not known: the piece may reach across the boundary of its face.
    Unknown,
}

/// The shape that flattens the ball of an enclosure.
#[derive(Clone, Copy, Debug)]
enum Flat {
    /// No flattening: the ball, or the point of radius 0.
    Ball,
    /// The points within `thickness` of the plane through the centre with the unit normal `normal`.
    Slab { normal: Vec3, thickness: f64 },
    /// The points within `thickness` of the line through the centre along the unit direction `axis`.
    Tube { axis: Vec3, thickness: f64 },
}

/// A set that holds the image of a piece: the points within `radius` of `centre` (and within `flat`), within `aabb`
/// and, of a piece of a surface, within `oriented`. Every bound is computed in floating point and holds to the rounding
/// of its terms, a few units in the last place of the coordinates, far below every target.
#[derive(Clone, Copy, Debug)]
struct Enclosure {
    centre: Vec3,
    radius: f64,
    flat: Flat,
    aabb: Box3,
    /// The box along the piece of a surface: where the piece is long, narrow or bent one way, far tighter than the ball
    /// and its flattening. None for a point and a curve.
    oriented: Option<OrientedBox>,
    /// The cone of the normals (a surface) or the tangents (a curve) of the piece; none for a point.
    cone: Option<NormalCone>,
}

impl Enclosure {
    /// A bound of the largest |d · (p − centre)| over the points p of the set, for the unit vector `d`.
    fn width(&self, d: Vec3) -> f64 {
        let along = |axis: Vec3, thickness: f64, across_is_thin: bool| {
            let part = d.dot(axis).abs();
            let rest = (d - axis * d.dot(axis)).length();
            if across_is_thin {
                part * self.radius + rest * thickness
            } else {
                part * thickness + rest * self.radius
            }
        };
        let flattened = match self.flat {
            Flat::Ball => self.radius,
            Flat::Slab { normal, thickness } => along(normal, thickness, false),
            Flat::Tube { axis, thickness } => along(axis, thickness, true),
        };
        smaller_exact(
            flattened,
            self.radius,
            "two bounds of the same width; a tie changes nothing",
        )
    }

    /// A range that holds d · (p − `origin`) for every point p of the set and the unit vector `d`.
    fn reach(&self, d: Vec3, origin: Vec3) -> Range {
        let (middle, width) = (d.dot(self.centre - origin), self.width(d));
        let ball = Range::new(middle - width, middle + width);
        let Some(oriented) = &self.oriented else {
            return ball;
        };
        let extent = oriented.extent_along(d).minus(Range::point(d.dot(origin)));
        // Both hold the set: only rounding parts them, and then either serves.
        ball.meet_exact(extent).unwrap_or(ball)
    }

    /// The axis whose direction the separation of two enclosures is tried along, besides the line of their centres:
    /// the normal of a slab, the axis of a tube.
    fn axis(&self) -> Option<Vec3> {
        match self.flat {
            Flat::Ball => None,
            Flat::Slab { normal, .. } => Some(normal),
            Flat::Tube { axis, .. } => Some(axis),
        }
    }
}

/// The most directions along which two enclosures are tried apart ([`lower_bound`]): the line of the centres, two per
/// flattening (its axis and the perpendicular to it) or one per flattening and the common normal of two tubes, and
/// three axes per oriented box.
const LOWER_BOUND_DIRECTIONS: usize = 1 + 2 * 2 + 1 + 2 * 3;

/// A lower bound of the distance between any point of `a` and any point of `b`: the largest separation along the line
/// of their centres, the axes of their flattenings and of their oriented boxes, the common normal of two tubes and the
/// perpendicular from the centre of one to the axis of a tube, and the distance of their boxes; at least 0.
fn lower_bound(a: &Enclosure, b: &Enclosure) -> f64 {
    let gap = b.centre - a.centre;
    let mut directions: Vec<Vec3> = Vec::with_capacity(LOWER_BOUND_DIRECTIONS);
    directions.extend(gap.normalized());
    for axis in [a.axis(), b.axis()].into_iter().flatten() {
        directions.push(axis);
        directions.extend((gap - axis * gap.dot(axis)).normalized());
    }
    if let (Flat::Tube { axis: ta, .. }, Flat::Tube { axis: tb, .. }) = (a.flat, b.flat) {
        directions.extend(ta.cross(tb).normalized());
    }
    directions.extend([a.oriented, b.oriented].iter().flatten().flat_map(OrientedBox::axes));
    let separations = directions.into_iter().map(|d| {
        let (ra, rb) = (a.reach(d, a.centre), b.reach(d, a.centre));
        larger_exact(
            rb.lo() - ra.hi(),
            ra.lo() - rb.hi(),
            "the gaps between two ranges either way, of which at most one is a gap; a tie changes nothing",
        )
    });
    let boxes = a.aabb.distance_to_box(&b.aabb);
    larger_exact(
        boxes,
        largest_exact(separations, 0.0, "lower bounds of one distance; a tie changes nothing"),
        "lower bounds of one distance; a tie changes nothing",
    )
}

/// The enclosure of `piece` of `cell`.
fn enclosure(cell: Cell<'_>, piece: Piece) -> Enclosure {
    match (cell, piece) {
        (Cell::Point(p), _) => Enclosure {
            centre: p,
            radius: 0.0,
            flat: Flat::Ball,
            aabb: Box3::from_point(p),
            oriented: None,
            cone: None,
        },
        (Cell::Curve(edge), Piece::Interval(a, b)) => {
            let curve = edge.curve();
            let centre = curve.eval((a + b) / 2.0);
            let aabb = curve.bounding_box(a, b);
            let path = curve
                .derivative_bound(a, b)
                .map_or(f64::INFINITY, |l| l * (b - a) / 2.0);
            let cone = curve.tangent_cone(a, b);
            enclosed(centre, aabb, None, path, cone, |axis, thickness| Flat::Tube {
                axis,
                thickness,
            })
        }
        (Cell::Surface(face), Piece::Region(r)) => {
            let surface = face.surface();
            let middle = r.center();
            let centre = surface.eval(middle.x, middle.y);
            let half = (r.max - r.min) * 0.5;
            let FirstOrderEnclosures {
                space,
                oriented,
                cone,
                derivatives,
            } = surface.first_order_enclosures(r);
            let path = derivatives.map_or(f64::INFINITY, |l| l.x * half.x + l.y * half.y);
            enclosed(centre, space, Some(oriented), path, cone, |normal, thickness| {
                Flat::Slab { normal, thickness }
            })
        }
        (cell, piece) => panic!("a piece of a cell of dimension {} is not {piece:?}", cell.dimension()),
    }
}

/// The enclosure about `centre` within `aabb` and `oriented`, whose points are reached from the centre along paths no
/// longer than `path` (∞ where no bound of the derivatives is known) with every direction of the path in `cone` (the
/// tangents of a curve) or perpendicular to a direction of it (the normals of a surface); `flat` makes the flattening
/// from the axis of the cone and the thickness.
fn enclosed(
    centre: Vec3,
    aabb: Box3,
    oriented: Option<OrientedBox>,
    path: f64,
    cone: NormalCone,
    flat: impl Fn(Vec3, f64) -> Flat,
) -> Enclosure {
    let corner = largest_exact(
        aabb.corners().into_iter().map(|c| c.dist(centre)),
        0.0,
        "distances to the corners of a box, the farthest of which bounds every point in it; a tie changes nothing",
    );
    let radius = smaller_exact(path, corner, "two bounds of one radius; a tie changes nothing");
    // A path of length s whose directions lie within γ of the axis (or of its plane) moves at most s · sin γ across
    // the axis (or along the normal); beyond a quarter turn the cone bounds nothing.
    let quarter = compare_exact(
        cone.half_angle(),
        std::f64::consts::FRAC_PI_2,
        "a stored half angle against the quarter turn beyond which a sine no longer grows with it",
    );
    let flat = match quarter {
        Ordering::Less if path.is_finite() => flat(cone.axis(), sin(cone.half_angle()) * path),
        _ => Flat::Ball,
    };
    Enclosure {
        centre,
        radius,
        flat,
        aabb,
        oriented,
        cone: Some(cone),
    }
}

/// Whether a pair of pieces may hold a stationary point of the squared distance of its cells inside them: the segment
/// from a point of `a` to one of `b` must lie along a normal of each piece of a surface and across a tangent of each
/// piece of a curve. Its directions lie in a cone about the line of the centres, whose half angle follows from the
/// radii; where the centres are closer than the sum of the radii (the pieces may meet), every direction is possible.
fn may_be_stationary(a: &Enclosure, b: &Enclosure, cells: [Cell<'_>; 2]) -> bool {
    let gap = b.centre - a.centre;
    let reach = a.radius + b.radius;
    let length = gap.length();
    if compare_exact(
        length,
        reach,
        "a distance of centres against the sum of radii that bound it from below; a tie may meet",
    ) != Ordering::Greater
    {
        return true;
    }
    let Some(axis) = gap.normalized() else {
        return true;
    };
    let segment = NormalCone::rounded(axis, asin(reach / length));
    [(a, cells[0]), (b, cells[1])]
        .into_iter()
        .all(|(e, cell)| match (cell, e.cone) {
            (Cell::Point(_), _) | (_, None) => true,
            (Cell::Surface(_), Some(normals)) => !segment.is_separated(&normals),
            (Cell::Curve(_), Some(tangents)) => {
                // A direction of the segment across a tangent: an angle of a quarter turn between the cones.
                let spread = segment.half_angle() + tangents.half_angle();
                let angle = segment.axis().angle(tangents.axis());
                let off = (angle - std::f64::consts::FRAC_PI_2).abs();
                compare_exact(
                    off,
                    spread,
                    "an angle against cones grown by the angular resolution: the growth is the tolerance, a tie may be \
                 stationary",
                ) != Ordering::Greater
            }
        })
}

/// A pair of pieces in the queue.
#[derive(Clone, Copy, Debug)]
struct Pair {
    cells: [usize; 2],
    pieces: [Piece; 2],
    status: [Status; 2],
    enclosures: [Enclosure; 2],
    lower: f64,
}

/// The best pair of points found.
#[derive(Clone, Copy, Debug)]
struct Best {
    distance: f64,
    feet: [Vec3; 2],
}

impl Best {
    /// Takes the points `a` and `b` if they are closer than the best.
    fn offer(&mut self, a: Vec3, b: Vec3) {
        let distance = a.dist(b);
        if compare_exact(
            distance,
            self.distance,
            "distances of evaluated points, the smaller of which is the better bound; a tie keeps the first",
        ) == Ordering::Less
        {
            *self = Best { distance, feet: [a, b] };
        }
    }
}

/// The cells of an element: see the module.
fn cells(world: &World, element: Element) -> Vec<Cell<'_>> {
    let mut out = Vec::new();
    match element {
        Element::Vertex(v) => out.push(Cell::Point(world.vertex(v).point())),
        Element::Edge(e) => edge_cells(&mut out, world.edge(e)),
        Element::Face(f) => {
            let face = world.face(f);
            out.push(Cell::Surface(face));
            let mut edges: Vec<EdgeId> = face.edges().map(|e| e.id()).collect();
            edges.sort_unstable();
            edges.dedup();
            for e in edges {
                edge_cells(&mut out, world.edge(e));
            }
        }
    }
    // The points shared by edges once.
    let mut points: Vec<Vec3> = Vec::new();
    out.retain(|cell| match cell {
        Cell::Point(p) => {
            let seen = points
                .iter()
                .any(|q| equal_exact(q, p, "the point of a vertex as stored, the same for every edge at it"));
            points.push(*p);
            !seen
        }
        _ => true,
    });
    out
}

/// Appends the cells of `edge`: its open range and, unless it is a ring, the points at its ends.
fn edge_cells<'w>(out: &mut Vec<Cell<'w>>, edge: EdgeRef<'w>) {
    out.push(Cell::Curve(edge));
    if edge.is_ring() {
        return;
    }
    for (vertex, t) in [(edge.start(), edge.t0()), (edge.end(), edge.t1())] {
        out.push(Cell::Point(vertex.map_or_else(|| edge.curve().eval(t), |v| v.point())));
    }
}

/// A point of the element, as the first upper bound: a vertex, the middle of an edge, a point inside a face.
fn some_point(world: &World, element: Element) -> Vec3 {
    match element {
        Element::Vertex(v) => world.vertex(v).point(),
        Element::Edge(e) => world.edge(e).middle(),
        Element::Face(f) => {
            let face = world.face(f);
            face.point(face.inner_point())
        }
    }
}

/// The box of an element in space: of its vertex, of its curve over its range, of its face.
pub(crate) fn element_box(world: &World, element: Element) -> Box3 {
    match element {
        Element::Vertex(v) => Box3::from_point(world.vertex(v).point()),
        Element::Edge(e) => world.edge(e).space_box(),
        Element::Face(f) => world.face(f).space_box(),
    }
}

/// When the search of [`search`] ends, besides reaching its target.
#[derive(Clone, Copy, Debug)]
enum Goal {
    /// The minimum distance, to the target.
    Minimum,
    /// Whether the elements come within this distance: the search also ends as soon as it has found two points
    /// within it, or proven that no two points come within it.
    Within(f64),
}

/// The minimum distance between `a` and `b` in `world`: see [`crate::AnalysisWorld::distance`].
pub(crate) fn distance(world: &World, a: Element, b: Element) -> Distance {
    search(world, a, b, Goal::Minimum)
}

/// Distance between picked elements. The union of the trimmed chart domains is the
/// whole Face, so the minimum of the certified lower bounds bounds the union.
/// The spatial index excludes chart pairs whose boxes are farther apart than
/// an already attained upper bound.
pub(crate) fn model_distance(world: &World, a: Element, b: Element) -> Distance {
    let domains = |element| match element {
        Element::Face(f) => world
            .face(f)
            .model_face()
            .charts()
            .map(|c| Element::Face(c.id()))
            .collect(),
        _ => vec![element],
    };
    let (left, right) = (domains(a), domains(b));
    let mut best = distance(world, left[0], right[0]);
    if left.len() == 1 && right.len() == 1 {
        return best;
    }
    let tree = BoxTree::new(right.iter().map(|&e| element_box(world, e)).collect());
    let mut candidates = Vec::new();
    let mut lower = best.lower;
    let mut bounds = element_box(world, right[0]);
    for i in 1..right.len() {
        bounds = bounds.union(tree.bounds_of(i));
    }
    for &x in &left {
        let region = element_box(world, x);
        bounds = bounds.union(&region);
        tree.query_into(&region.expanded(best.distance), &mut candidates);
        for &i in &candidates {
            if x == left[0] && i == 0 {
                continue;
            }
            if compare_exact(
                region.distance_to_box(tree.bounds_of(i)),
                best.distance,
                "a lower bound beyond an attained distance cannot improve the minimum",
            ) == Ordering::Greater
            {
                continue;
            }
            let candidate = distance(world, x, right[i]);
            lower = smaller_exact(lower, candidate.lower, "the minimum lower bound covers all chart pairs");
            if compare_exact(
                candidate.distance,
                best.distance,
                "the least attained distance is an upper bound for the union",
            ) == Ordering::Less
            {
                best = candidate;
            }
        }
    }
    Distance {
        lower,
        target: MEASURE_ACCURACY * bounds.diagonal(),
        ..best
    }
}

/// Whether `a` and `b` come within `tol` of each other: see [`crate::AnalysisWorld::come_within`].
pub(crate) fn come_within(world: &World, a: Element, b: Element, tol: f64) -> bool {
    assert!(
        compare_exact(tol, 0.0, "a distance asked for against zero: its sign is given") != Ordering::Less,
        "a distance to come within is not negative, got {tol}"
    );
    let found = search(world, a, b, Goal::Within(tol));
    // The distance found is that of two points of the elements, at most `target` above the minimum where the search
    // did not end at a pair within `tol` or beyond it.
    match compare_with_tolerance(found.distance, 0.0, tol) {
        Comparison::Less | Comparison::Within => true,
        Comparison::Greater => false,
    }
}

/// Whether the solids `a` and `b` touch: see [`crate::AnalysisWorld::bodies_touch`].
pub(crate) fn bodies_touch(world: &World, a: BodyId, b: BodyId) -> bool {
    let (body_a, body_b) = (world.body(a), world.body(b));
    assert!(
        body_a.kind() == BodyKind::Solid && body_b.kind() == BodyKind::Solid,
        "only solids touch by sharing volume, got {:?} and {:?}",
        body_a.kind(),
        body_b.kind()
    );
    let faces_b: Vec<(FaceId, f64)> = body_b
        .faces()
        .map(|f| (f.id(), tolerance(world, Element::Face(f.id()))))
        .collect();
    let largest_b = faces_b.iter().fold(0.0, |l, &(_, t)| {
        larger_exact(l, t, "tolerances of faces, the largest of which bounds them")
    });
    let tree = BoxTree::new(faces_b.iter().map(|&(f, _)| world.face(f).space_box()).collect());
    for fa in body_a.faces() {
        let tol_a = tolerance(world, Element::Face(fa.id()));
        let reach = fa.space_box();
        for k in tree.query(&reach.expanded(tol_a + largest_b)) {
            let (fb, tol_b) = faces_b[k];
            if come_within(world, Element::Face(fa.id()), Element::Face(fb), tol_a + tol_b) {
                return true;
            }
        }
    }
    // The boundaries lie apart: the solids share volume only if one lies in the other, and then every point of its
    // boundary does.
    let within = |outer: BodyRef<'_>, inner: BodyRef<'_>| {
        inner.faces().next().is_some_and(|f| {
            let p = some_point(world, Element::Face(f.id()));
            matches!(outer.classify(p, None), Containment3::Inside)
        })
    };
    within(body_a, body_b) || within(body_b, body_a)
}

/// The search of [`distance`] and [`come_within`]: branch and bound until the target or the goal is reached (see the
/// module).
fn search(world: &World, a: Element, b: Element, goal: Goal) -> Distance {
    let size = element_box(world, a).union(&element_box(world, b)).diagonal();
    let target = MEASURE_ACCURACY * size;
    let cells = [cells(world, a), cells(world, b)];
    let mut best = Best {
        distance: f64::INFINITY,
        feet: [Vec3::ZERO; 2],
    };
    best.offer(some_point(world, a), some_point(world, b));
    let mut queue: BinaryHeap<Reverse<(i64, usize)>> = BinaryHeap::new();
    let mut pairs: Vec<Pair> = Vec::new();
    // The smallest lower bound of the pairs left behind: dropped because it reached the best minus the target, or too
    // small to halve.
    let mut proven = f64::INFINITY;
    let push = |pair: Pair, pairs: &mut Vec<Pair>, queue: &mut BinaryHeap<Reverse<(i64, usize)>>| {
        queue.push(Reverse((total_order_key(pair.lower), pairs.len())));
        pairs.push(pair);
    };
    for (i, &ca) in cells[0].iter().enumerate() {
        for (j, &cb) in cells[1].iter().enumerate() {
            let pieces = [ca.whole(), cb.whole()];
            let enclosures = [enclosure(ca, pieces[0]), enclosure(cb, pieces[1])];
            let status = [initial_status(ca), initial_status(cb)];
            let lower = lower_bound(&enclosures[0], &enclosures[1]);
            push(
                Pair {
                    cells: [i, j],
                    pieces,
                    status,
                    enclosures,
                    lower,
                },
                &mut pairs,
                &mut queue,
            );
        }
    }
    let mut taken = 0;
    while let Some(Reverse((_, index))) = queue.pop() {
        let pair = pairs[index];
        if reaches(pair.lower, best.distance, target) || beyond(goal, pair.lower) {
            proven = smaller_exact(proven, pair.lower, "lower bounds, the smallest of which holds for all");
            break;
        }
        if taken == DISTANCE_MAX_PAIRS {
            proven = smaller_exact(proven, pair.lower, "lower bounds, the smallest of which holds for all");
            break;
        }
        taken += 1;
        let pair_cells = [cells[0][pair.cells[0]], cells[1][pair.cells[1]]];
        let Some(status) = settle(&pair, pair_cells) else {
            continue;
        };
        let [ea, eb] = pair.enclosures;
        if !may_be_stationary(&ea, &eb, pair_cells) {
            continue;
        }
        refine(&pair, pair_cells, status, target, &mut best);
        if found(goal, best.distance) {
            // The pairs left in the queue may hold nearer points; the smallest of their lower bounds, and that of
            // this pair, hold for them.
            proven = queue.iter().fold(
                smaller_exact(proven, pair.lower, "lower bounds, the smallest of which holds for all"),
                |p, Reverse((_, k))| {
                    smaller_exact(p, pairs[*k].lower, "lower bounds, the smallest of which holds for all")
                },
            );
            break;
        }
        match halves(&pair, pair_cells, target) {
            None => proven = smaller_exact(proven, pair.lower, "lower bounds, the smallest of which holds for all"),
            Some((side, halves)) => {
                for half in halves {
                    let mut child = pair;
                    child.pieces[side] = half;
                    child.status = status;
                    child.enclosures[side] = enclosure(pair_cells[side], half);
                    child.lower = lower_bound(&child.enclosures[0], &child.enclosures[1]);
                    if reaches(child.lower, best.distance, target) {
                        proven =
                            smaller_exact(proven, child.lower, "lower bounds, the smallest of which holds for all");
                    } else {
                        push(child, &mut pairs, &mut queue);
                    }
                }
            }
        }
    }
    Distance {
        distance: best.distance,
        feet: best.feet,
        lower: smaller_exact(proven, best.distance, "a proven bound never above the distance found"),
        target,
    }
}

/// True if `goal` asks whether the elements come within a distance, and the lower bound `lower`, the smallest left,
/// lies beyond it: no two points come within it.
fn beyond(goal: Goal, lower: f64) -> bool {
    match goal {
        Goal::Minimum => false,
        Goal::Within(tol) => {
            compare_exact(
                lower,
                tol,
                "a proven lower bound against the distance asked for: only a bound beyond it decides",
            ) == Ordering::Greater
        }
    }
}

/// True if `goal` asks whether the elements come within a distance, and the best distance found, that of two points
/// of the elements, lies within it.
fn found(goal: Goal, best: f64) -> bool {
    match goal {
        Goal::Minimum => false,
        Goal::Within(tol) => {
            compare_exact(
                best,
                tol,
                "the distance of two points of the elements against the distance asked for: a tie lies within",
            ) != Ordering::Greater
        }
    }
}

/// True if the lower bound `lower` reaches the best distance `best` minus `target`: no pair with it can improve the
/// best by more than the target.
fn reaches(lower: f64, best: f64, target: f64) -> bool {
    compare_exact(
        lower,
        best - target,
        "a lower bound against the best minus the target: the target is the tolerance, and a tie reaches it",
    ) != Ordering::Less
}

/// The status of the whole of a cell: a face may have points outside it in its range, unless it has no loops.
fn initial_status(cell: Cell<'_>) -> Status {
    match cell {
        Cell::Surface(face) if face.loops().next().is_some() => Status::Unknown,
        _ => Status::Inside,
    }
}

/// The statuses of the pieces of `pair`, settled where a piece of a face does not reach the boundary of the face (no
/// edge of it lies within the radius of its enclosure) by the classification of its middle; none if a piece lies
/// outside its face.
fn settle(pair: &Pair, cells: [Cell<'_>; 2]) -> Option<[Status; 2]> {
    let mut status = pair.status;
    for side in 0..2 {
        let (Status::Unknown, Cell::Surface(face)) = (status[side], cells[side]) else {
            continue;
        };
        let e = &pair.enclosures[side];
        let reaches_boundary = face.edges().any(|edge| {
            let near = |d: f64| {
                compare_exact(
                    d,
                    e.radius,
                    "a distance against the radius of an enclosure that bounds it: a tie may touch",
                ) != Ordering::Greater
            };
            near(edge.space_box().distance_to(e.centre)) && near(edge.project(e.centre).1)
        });
        if reaches_boundary {
            continue;
        }
        let middle = pair.pieces[side].middle();
        match face.try_classify(Vec2::new(middle[0], middle[1])) {
            Some(Containment::Inside) => status[side] = Status::Inside,
            Some(Containment::Outside) => return None,
            Some(Containment::Boundary(..)) | None => {}
        }
    }
    Some(status)
}

/// Offers the middles of the pieces of `pair` and the local minimum Newton finds from them to `best`, each where it
/// lies in both elements.
fn refine(pair: &Pair, cells: [Cell<'_>; 2], status: [Status; 2], target: f64, best: &mut Best) {
    let middles = [pair.pieces[0].middle(), pair.pieces[1].middle()];
    let [ea, eb] = pair.enclosures;
    if compare_exact(
        ea.centre.dist(eb.centre),
        best.distance,
        "a distance of evaluated points against the best one; a tie changes nothing",
    ) == Ordering::Less
    {
        let inside = |side: usize| status[side] == Status::Inside || cells[side].holds(&middles[side]);
        if inside(0) && inside(1) {
            best.offer(ea.centre, eb.centre);
        }
    }
    let found = match cells[0].dimension() + cells[1].dimension() {
        0 => None,
        1 => local::<1>(cells, middles, target),
        2 => local::<2>(cells, middles, target),
        3 => local::<3>(cells, middles, target),
        4 => local::<4>(cells, middles, target),
        n => panic!("two cells have at most four parameters, got {n}"),
    };
    if let Some((x, y)) = found
        && cells[0].holds(&x)
        && cells[1].holds(&y)
    {
        best.offer(cells[0].jet(&x).0, cells[1].jet(&y).0);
    }
}

/// The local minimum of ½ |A(x) − B(y)|² by Newton from the middles, over the ranges of both cells; the parameters
/// of each, or none where Newton does not converge or ends on a bound of the ranges.
///
/// The gradient of the first is (A − B) · A_i, of the second −(A − B) · B_j; the Hessian has A_i · A_k + (A − B) · A_ik,
/// −A_i · B_j and B_j · B_l − (A − B) · B_jl. Newton stops where every component of the gradient lies below the target
/// times the length of the largest first derivative at the start, which moves the points by about the target.
fn local<const N: usize>(cells: [Cell<'_>; 2], middles: [[f64; 2]; 2], target: f64) -> Option<([f64; 2], [f64; 2])> {
    let da = cells[0].dimension();
    let split = |x: &[f64; N]| {
        let mut a = [0.0; 2];
        let mut b = [0.0; 2];
        a[..da].copy_from_slice(&x[..da]);
        b[..N - da].copy_from_slice(&x[da..]);
        (a, b)
    };
    let mut start = [0.0; N];
    let mut lower = [0.0; N];
    let mut upper = [0.0; N];
    let (la, ua) = cells[0].bounds();
    let (lb, ub) = cells[1].bounds();
    start[..da].copy_from_slice(&middles[0][..da]);
    start[da..].copy_from_slice(&middles[1][..N - da]);
    lower[..da].copy_from_slice(&la[..da]);
    lower[da..].copy_from_slice(&lb[..N - da]);
    upper[..da].copy_from_slice(&ua[..da]);
    upper[da..].copy_from_slice(&ub[..N - da]);
    let (a, b) = split(&start);
    let (_, fa, _) = cells[0].jet(&a);
    let (_, fb, _) = cells[1].jet(&b);
    let scale = largest_exact(
        fa.iter().chain(&fb).map(|d| d.length()),
        0.0,
        "lengths of derivatives, the largest of which scales the gradient; a tie changes nothing",
    );
    if compare_exact(scale, 0.0, "a length, zero only where both cells stand still") == Ordering::Equal {
        return None;
    }
    let gradient = |x: &[f64; N]| {
        let (a, b) = split(x);
        let (pa, fa, sa) = cells[0].jet(&a);
        let (pb, fb, sb) = cells[1].jet(&b);
        let r = pa - pb;
        let mut g = [0.0; N];
        let mut h = [[0.0; N]; N];
        let first = |k: usize| if k < da { fa[k] } else { -fb[k - da] };
        for i in 0..N {
            g[i] = r.dot(first(i));
            for k in 0..N {
                let second = match (i < da, k < da) {
                    (true, true) => r.dot(sa[i][k]),
                    (false, false) => -r.dot(sb[i - da][k - da]),
                    _ => 0.0,
                };
                h[i][k] = first(i).dot(first(k)) + second;
            }
        }
        (g, h)
    };
    let x = Newton::minimize(gradient, start, lower, upper, target * scale).ok()?;
    Some(split(&x))
}

/// The halves of the larger piece of `pair` (by the radius of its enclosure) and which side it is on; none where
/// neither piece can be halved: a point, or a piece whose enclosure lies within half the target or whose parameters
/// lie within their resolution.
fn halves(pair: &Pair, cells: [Cell<'_>; 2], target: f64) -> Option<(usize, [Piece; 2])> {
    let split = |side: usize| -> Option<[Piece; 2]> {
        let small = compare_exact(
            pair.enclosures[side].radius,
            target / 2.0,
            "a radius against half the target, below which halving cannot gain the target",
        ) != Ordering::Greater;
        if small {
            return None;
        }
        match pair.pieces[side] {
            Piece::Point => None,
            Piece::Interval(a, b) => {
                let m = (a + b) / 2.0;
                (!same_parameter(a, b)).then_some([Piece::Interval(a, m), Piece::Interval(m, b)])
            }
            Piece::Region(r) => {
                let Cell::Surface(face) = cells[side] else {
                    panic!("a region is a piece of a surface");
                };
                let middle = r.center();
                let d = face.surface().derivatives(middle.x, middle.y, 1);
                let width = r.max - r.min;
                let along_u = compare_exact(
                    d.at(1, 0).length() * width.x,
                    d.at(0, 1).length() * width.y,
                    "the lengths of the sides of a piece, the longer of which is halved; a tie halves along u",
                ) != Ordering::Less;
                let (lo, hi) = (r.min, r.max);
                if along_u && !same_parameter(lo.x, hi.x) {
                    let m = middle.x;
                    Some([
                        Piece::Region(Box2::new(lo, Vec2::new(m, hi.y))),
                        Piece::Region(Box2::new(Vec2::new(m, lo.y), hi)),
                    ])
                } else if !same_parameter(lo.y, hi.y) {
                    let m = middle.y;
                    Some([
                        Piece::Region(Box2::new(lo, Vec2::new(hi.x, m))),
                        Piece::Region(Box2::new(Vec2::new(lo.x, m), hi)),
                    ])
                } else {
                    None
                }
            }
        }
    };
    let larger = match compare_exact(
        pair.enclosures[0].radius,
        pair.enclosures[1].radius,
        "the radii of two enclosures, the larger of which is halved first; a tie halves the first",
    ) {
        Ordering::Less => 1,
        Ordering::Equal | Ordering::Greater => 0,
    };
    split(larger)
        .map(|h| (larger, h))
        .or_else(|| split(1 - larger).map(|h| (1 - larger, h)))
}

#[cfg(test)]
mod tests {
    use pm_geometry::{Frame, Surface, Torus};
    use pm_naming::{Name, Token};
    use pm_numerics::SplitMix64;
    use pm_topology::Facing;

    use super::*;

    /// A whole torus about the axis z of `frame`, a sheet of its own.
    fn torus(world: &mut World, frame: Frame, radii: [f64; 2], n: u32) -> FaceId {
        let name = |n: u32| Name::numbered(None, Token::Extrude, n);
        let body = world.add_body(BodyKind::Sheet, name(n));
        let shell = world.add_shell(body);
        let surface = Surface::Torus(Torus::new(frame, radii[0], radii[1]));
        world.add_face(shell, surface, Facing::Outward, name(n + 1), None, Vec::new())
    }

    /// The lower bound of two pieces against the distances of points of both, and against the bound the balls and
    /// their flattenings give alone, the special case of an enclosure without an oriented box.
    #[test]
    fn a_lower_bound_holds_for_the_points_of_both_pieces_and_gains_by_the_oriented_boxes() {
        let mut world = World::new();
        let tilted = Frame::new(Vec3::new(3.0, 1.0, 9.0), Vec3::new(0.1, 0.2, 1.0), Vec3::X).expect("not parallel");
        let faces = [
            torus(&mut world, Frame::WORLD, [20.0, 2.0], 1),
            torus(&mut world, tilted, [18.0, 3.0], 3),
        ];
        let mut random = SplitMix64::new(7);
        let mut gained = 0;
        let pieces = 400;
        for _ in 0..pieces {
            let regions = [0; 2].map(|_| {
                let turn = std::f64::consts::TAU;
                let low = Vec2::new(random.between(0.0, turn), random.between(0.0, turn));
                Box2::new(low, low + Vec2::new(random.between(0.0, 0.6), random.between(0.0, 0.6)))
            });
            let of = |side: usize| enclosure(Cell::Surface(world.face(faces[side])), Piece::Region(regions[side]));
            let (a, b) = (of(0), of(1));
            let lower = lower_bound(&a, &b);
            let points = |side: usize| {
                let (surface, region) = (world.face(faces[side]).surface(), regions[side]);
                let steps = 6;
                (0..=steps * steps + 2 * steps).map(move |k| {
                    let part =
                        Vec2::new(f64::from(k / (steps + 1)), f64::from(k % (steps + 1))) * (1.0 / f64::from(steps));
                    let size = region.max - region.min;
                    surface.eval(region.min.x + part.x * size.x, region.min.y + part.y * size.y)
                })
            };
            let least = points(0)
                .flat_map(|p| points(1).map(move |q| p.dist(q)))
                .fold(f64::INFINITY, f64::min);
            assert!(lower <= least + 1e-9, "{lower} above {least} over {regions:?}");
            let bare = |e: Enclosure| Enclosure { oriented: None, ..e };
            let alone = lower_bound(&bare(a), &bare(b));
            assert!(lower >= alone - 1e-9, "{lower} below {alone} over {regions:?}");
            gained += usize::from(least - lower < 0.5 * (least - alone));
        }
        assert!(
            gained > pieces / 2,
            "only {gained} of {pieces} bounds at least twice as close"
        );
    }
}
