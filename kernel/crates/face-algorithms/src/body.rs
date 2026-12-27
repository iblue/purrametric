//! Whether a point lies in the material of a solid, and where a line crosses its boundary. The nearest hit decides, not
//! the parity: a segment from the point to a point surely inside a face meets the boundary of the body first at a
//! place h; there it comes from inside if it runs along the normal of the face (out of the material). Only one hit
//! counts, so a failure or a degeneracy farther along the segment changes nothing. Open-source kernels classify
//! the same way.
//!
//! Both questions take their hits from one source ([`hits_along`]); what they decide from them differs: the point in
//! body only the nearest hit, the crossings of a line every hit on its own, each entering, leaving or undecided.

use pm_errors::{Bug, BugKind};
use pm_geometric_algorithms::prelude::*;
use pm_geometric_algorithms::{Hints, PreparedSurface};
use pm_geometry::{Curve, CurveEval, Line, SurfaceEval};
use pm_naming::Name;
use std::cell::OnceCell;
use std::cmp::Ordering;
use std::collections::BTreeSet;

use pm_numerics::{
    ANGULAR_RESOLUTION, Box3, BoxTree, Comparison, LINEAR_RESOLUTION, MAX_LOCAL_TOL, Range, Vec2, Vec3,
    classify as classify_value, compare_exact, compare_with_tolerance, smallest_exact,
};
use pm_oriented_geometry::prelude::*;
use pm_topology::{BodyKind, BodyRef, EdgeId, FaceId, FaceRef, LanePos, ShellId, ShellRef, VertexId, World};
use pm_trace::{Counter, Module, Trace};

use crate::classify::{attempt_in, classify as classify_in_face, inner_points};
use crate::enclosed_face::EnclosedFace;
use crate::{
    Containment, Containment3, FaceAlgorithmsEdgeRef, FaceAlgorithmsFaceRef, FacePlace, LaneIndex, LineCrossing,
    LineCrossingError, NearestPlace, Passage,
};

/// A spatial index over the faces of a body: for many points against the same body, built once.
///
/// Invariant: `faces` ascend by ID; the boxes of `tree` are those of the faces, with the same index; `hull` is their
/// union. Established by [`FaceIndex::new`].
///
/// # Cost
/// An ID per face, plus the tree with a box of 48 bytes per face.
#[derive(Clone, Debug)]
pub struct FaceIndex {
    faces: Vec<FaceId>,
    tree: BoxTree,
    hull: Box3,
}

impl FaceIndex {
    /// The index over the faces of `body`: the box of every face in space ([`OrientedFaceRef::space_box`]) and the
    /// tree of the numerics over them.
    ///
    /// # Cost
    /// O(faces of the world) to find the faces, a box per face, O(n log n) for the tree.
    pub fn new(body: BodyRef<'_>) -> FaceIndex {
        FaceIndex::of_faces(body.world(), body.faces().map(|f| f.id()).collect())
    }

    /// The index over the faces of `shell`, as [`FaceIndex::new`] over those of a body. The orientation of
    /// a single shell is decided against its faces alone ([`crate::FaceAlgorithmsShellRef::points_outward`]).
    ///
    /// # Cost
    /// As [`FaceIndex::new`].
    pub fn of_shell(shell: ShellRef<'_>) -> FaceIndex {
        FaceIndex::of_faces(shell.world(), shell.faces().map(|f| f.id()).collect())
    }

    /// The index over `faces`, e.g. those of a body from [`World::faces_of_bodies`], which finds the faces of many
    /// bodies in one pass; sorted by ID first.
    ///
    /// # Cost
    /// A box per face, O(n log n) for the tree.
    pub fn of_faces(world: &World, mut faces: Vec<FaceId>) -> FaceIndex {
        faces.sort_unstable();
        let boxes: Vec<Box3> = faces.iter().map(|&f| world.face(f).space_box()).collect();
        let hull = boxes.iter().fold(Box3::empty(), |h, b| h.union(b));
        FaceIndex {
            tree: BoxTree::new(boxes),
            faces,
            hull,
        }
    }

    /// The faces, ascending by ID.
    pub(crate) fn faces(&self) -> &[FaceId] {
        &self.faces
    }

    /// The places in [`FaceIndex::faces`] of the faces whose boxes meet `region`, ascending.
    ///
    /// # Cost
    /// A query of the tree ([`BoxTree::query`]).
    pub(crate) fn near(&self, region: &Box3) -> Vec<usize> {
        self.tree.query(region)
    }

    /// The distance from `p` to the nearest of the faces, and the face: [`FaceIndex::nearest`] without the place on it.
    ///
    /// # Preconditions
    /// As [`FaceIndex::nearest`].
    ///
    /// # Errors
    /// None.
    ///
    /// # Cost
    /// As [`FaceIndex::nearest`].
    pub fn distance(&self, world: &World, p: Vec3, enough: f64) -> (f64, FaceId) {
        let (place, face) = self.nearest(world, p, enough);
        (place.distance, face)
    }

    /// The place of the faces nearest to `p`, and its face. Faces are taken nearest box first; the search ends at the
    /// first box farther than the best distance so far, or as soon as a distance is at most `enough`: for many points
    /// of which most lie on a face, whose neighbours need no asking. So with `enough` = 0 the least distance, on equal
    /// distances of the nearest box; otherwise a distance within `enough` is any one of them. Each place as
    /// [`crate::FaceAlgorithmsFaceRef::nearest_below`], so its distance is an upper bound at worst.
    ///
    /// # Preconditions
    /// `world` holds the faces of the index, and the index has faces; `enough` ≥ 0.
    ///
    /// # Errors
    /// None.
    ///
    /// # Cost
    /// O(log faces) per face taken from the tree, per face a projection onto its surface, and a classification of the
    /// foot only for a face whose surface comes nearer than the best distance so far: usually one or a few per point.
    ///
    /// # Examples
    /// ```
    /// use pm_face_algorithms::{FaceIndex, FacePlace};
    /// use pm_geometry::{Frame, Sphere, Surface, SurfaceEval};
    /// use pm_naming::{Name, Token};
    /// use pm_numerics::Vec3;
    /// use pm_topology::{BodyKind, Facing, World};
    ///
    /// # let name = |n: u32| Name::numbered(None, Token::Face, n);
    /// # let mut world = World::new();
    /// # let body = world.add_body(BodyKind::Solid, name(1));
    /// // Two spheres of radius 1 about points of the x axis, and a point between them that is nearer to the first.
    /// let [first, second] = [(0.0, 2), (10.0, 3)].map(|(x, n)| {
    ///     let shell = world.add_shell(body);
    ///     let ball = Sphere::new(Frame::new(Vec3::X * x, Vec3::Z, Vec3::X).expect("not parallel"), 1.0);
    ///     world.add_face(shell, Surface::Sphere(ball), Facing::Outward, name(n), None, vec![])
    /// });
    /// let index = FaceIndex::of_faces(&world, vec![first, second]);
    /// let (place, face) = index.nearest(&world, Vec3::X * 4.0, 0.0);
    /// assert_eq!((place.distance, face), (3.0, first));
    /// let FacePlace::Inside(uv) = place.at else { panic!("a sphere without edges has no boundary") };
    /// assert!(world.face(face).surface().eval(uv.x, uv.y).dist(Vec3::X) < 1e-12);
    /// ```
    pub fn nearest(&self, world: &World, p: Vec3, enough: f64) -> (NearestPlace, FaceId) {
        self.nearest_by(p, enough, |i, bound| world.face(self.faces[i]).nearest_below(p, bound))
    }

    /// [`FaceIndex::nearest`], where `nearest_below` gives the place of the face at a place of the index nearest to `p`
    /// and nearer than a bound.
    fn nearest_by(
        &self,
        p: Vec3,
        enough: f64,
        nearest_below: impl Fn(usize, f64) -> Option<NearestPlace>,
    ) -> (NearestPlace, FaceId) {
        assert!(!self.faces.is_empty(), "a distance needs a face to measure to");
        self.below(p, f64::INFINITY, enough, nearest_below)
            .expect("every face has a place nearest to a point: its distance to the first one is finite")
    }

    /// The place of the faces nearest to `p` among those nearer than `most`, and its face; the first one found within
    /// `enough`. `nearest_below` as in [`FaceIndex::nearest_by`].
    fn below(
        &self,
        p: Vec3,
        most: f64,
        enough: f64,
        nearest_below: impl Fn(usize, f64) -> Option<NearestPlace>,
    ) -> Option<(NearestPlace, FaceId)> {
        let mut best: Option<(NearestPlace, FaceId)> = None;
        for i in self.tree.nearest_first(p) {
            let bound = best.map_or(most, |(place, _)| place.distance);
            match compare_exact(
                self.tree.bounds_of(i).distance_to(p),
                bound,
                "a lower bound against the best distance so far: a box exactly as far cannot improve on it",
            ) {
                Ordering::Less => {}
                Ordering::Equal | Ordering::Greater => break,
            }
            if let Some(place) = nearest_below(i, bound) {
                best = Some((place, self.faces[i]));
                if compare_exact(
                    place.distance,
                    enough,
                    "a measured distance against what the caller asks: at it, it is enough",
                ) != Ordering::Greater
                {
                    break;
                }
            }
        }
        best
    }
}

/// The faces of an index for many questions for the place nearest to a point: the surface of each and its lanes are
/// prepared for them ([`PreparedSurface`], [`LaneIndex`]) and share what they have in common. Every answer is that of
/// the index and of the face themselves, to the bit.
///
/// Invariant: `prepared` holds every face, in the order of the index. Established by [`NearestFaces::new`].
///
/// # Cost
/// The index, and per face what [`PreparedSurface`] and [`LaneIndex`] keep once a point came near it.
///
/// # Examples
/// ```
/// use pm_face_algorithms::{FaceIndex, NearestFaces};
/// use pm_geometry::{Frame, Sphere, Surface};
/// # use pm_naming::{Name, Token};
/// use pm_numerics::Vec3;
/// use pm_topology::{BodyKind, Facing, World};
///
/// // Two spheres of radius 1 about points of the x axis 10 apart.
/// # let name = |n: u32| Name::numbered(None, Token::Face, n);
/// # let mut world = World::new();
/// # let body = world.add_body(BodyKind::Solid, name(1));
/// # let shell = world.add_shell(body);
/// let [near, far] = [(0.0, 2), (10.0, 3)].map(|(x, n)| {
///     let ball = Sphere::new(Frame::new(Vec3::X * x, Vec3::Z, Vec3::X).expect("not parallel"), 1.0);
///     world.add_face(shell, Surface::Sphere(ball), Facing::Outward, name(n), None, vec![])
/// });
/// let faces = NearestFaces::new(&world, FaceIndex::of_faces(&world, vec![near, far]));
/// for (x, face, distance) in [(3.0, near, 2.0), (6.0, far, 3.0)] {
///     let (place, of) = faces.nearest(Vec3::X * x, 0.0);
///     assert_eq!(of, face);
///     assert!((place.distance - distance).abs() < 1e-12);
/// }
/// ```
pub struct NearestFaces<'w> {
    index: FaceIndex,
    prepared: Vec<PreparedFace<'w>>,
}

/// A face of [`NearestFaces`] with what the questions for its place nearest to a point share.
struct PreparedFace<'w> {
    face: FaceRef<'w>,
    surface: PreparedSurface<'w>,
    /// Its lanes with their curves prepared, from the first point on whose foot on the surface lies near enough.
    lanes: OnceCell<LaneIndex>,
}

impl<'w> PreparedFace<'w> {
    /// `face` with nothing computed yet but its parameter box.
    fn new(face: FaceRef<'w>) -> PreparedFace<'w> {
        PreparedFace {
            face,
            surface: PreparedSurface::new(face.surface(), face.uv_box()),
            lanes: OnceCell::new(),
        }
    }

    /// [`nearest_below`] of the face.
    fn nearest_below(&self, p: Vec3, bound: f64) -> Option<NearestPlace> {
        nearest_from_foot(self.face, p, bound, self.surface.project_within(p, bound), || {
            Some(self.lanes.get_or_init(|| LaneIndex::new(self.face)))
        })
    }
}

impl<'w> NearestFaces<'w> {
    /// The faces of `index`, which `world` holds, for many questions for the place nearest to a point.
    ///
    /// # Parameters
    /// - `world`: the world of the faces.
    /// - `index`: the index over them.
    ///
    /// # Returns
    /// The faces with nothing of their surfaces and lanes computed yet.
    ///
    /// # Preconditions
    /// `world` holds the faces of the index as they were when it was built.
    ///
    /// # Cost
    /// The parameter box of every face.
    ///
    /// # Examples
    /// ```
    /// use pm_face_algorithms::{FaceIndex, NearestFaces};
    /// use pm_geometry::{Frame, Sphere, Surface};
    /// # use pm_naming::{Name, Token};
    /// use pm_numerics::Vec3;
    /// use pm_topology::{BodyKind, Facing, World};
    ///
    /// // Two spheres of radius 1 about points of the x axis 10 apart.
    /// # let name = |n: u32| Name::numbered(None, Token::Face, n);
    /// # let mut world = World::new();
    /// # let body = world.add_body(BodyKind::Solid, name(1));
    /// # let shell = world.add_shell(body);
    /// let [near, far] = [(0.0, 2), (10.0, 3)].map(|(x, n)| {
    ///     let ball = Sphere::new(Frame::new(Vec3::X * x, Vec3::Z, Vec3::X).expect("not parallel"), 1.0);
    ///     world.add_face(shell, Surface::Sphere(ball), Facing::Outward, name(n), None, vec![])
    /// });
    /// let index = FaceIndex::of_faces(&world, vec![near]);
    /// // The other sphere is no face of the index.
    /// assert_eq!(NearestFaces::new(&world, index).nearest(Vec3::X * 9.0, 0.0).1, near);
    /// # assert_ne!(near, far);
    /// ```
    pub fn new(world: &'w World, index: FaceIndex) -> NearestFaces<'w> {
        let prepared = |&face: &FaceId| PreparedFace::new(world.face(face));
        NearestFaces {
            prepared: index.faces.iter().map(prepared).collect(),
            index,
        }
    }

    /// The index over the faces, for the questions that go by it alone ([`FaceIndex`]).
    ///
    /// # Cost
    /// O(1).
    pub fn index(&self) -> &FaceIndex {
        &self.index
    }

    /// The place of the faces nearest to `p`, and its face, as [`FaceIndex::nearest`] gives it.
    ///
    /// # Parameters
    /// - `p`: the point, in the coordinates of the world.
    /// - `enough`: the distance from which on a place is near enough: of two that lie within it the first one found
    ///   counts. 0 for the nearest one.
    ///
    /// # Returns
    /// The place on its face, with its distance, and the face.
    ///
    /// # Preconditions
    /// The index has faces; `enough` ≥ 0.
    ///
    /// # Cost
    /// That of [`FaceIndex::nearest`], less what the projections onto a surface and its edges share.
    ///
    /// # Examples
    /// ```
    /// use pm_face_algorithms::{FaceIndex, NearestFaces};
    /// use pm_geometry::{Frame, Sphere, Surface};
    /// # use pm_naming::{Name, Token};
    /// use pm_numerics::Vec3;
    /// use pm_topology::{BodyKind, Facing, World};
    ///
    /// // Two spheres of radius 1 about points of the x axis 10 apart.
    /// # let name = |n: u32| Name::numbered(None, Token::Face, n);
    /// # let mut world = World::new();
    /// # let body = world.add_body(BodyKind::Solid, name(1));
    /// # let shell = world.add_shell(body);
    /// let [near, far] = [(0.0, 2), (10.0, 3)].map(|(x, n)| {
    ///     let ball = Sphere::new(Frame::new(Vec3::X * x, Vec3::Z, Vec3::X).expect("not parallel"), 1.0);
    ///     world.add_face(shell, Surface::Sphere(ball), Facing::Outward, name(n), None, vec![])
    /// });
    /// let faces = NearestFaces::new(&world, FaceIndex::of_faces(&world, vec![near, far]));
    /// let (place, face) = faces.nearest(Vec3::X * 6.0, 0.0);
    /// assert_eq!(face, far);
    /// assert!((place.distance - 3.0).abs() < 1e-12);
    /// ```
    pub fn nearest(&self, p: Vec3, enough: f64) -> (NearestPlace, FaceId) {
        self.index
            .nearest_by(p, enough, |i, bound| self.prepared[i].nearest_below(p, bound))
    }

    /// Whether a place of the faces lies nearer to `p` than `reach`: for many points of which most lie far from every
    /// face, against the distance itself ([`NearestFaces::nearest`]).
    ///
    /// # Parameters
    /// - `p`: the point, in the coordinates of the world.
    /// - `reach`: the distance from the point; a place exactly that far off does not count.
    ///
    /// # Returns
    /// True if a face comes nearer; false for an index without faces.
    ///
    /// # Cost
    /// That of [`NearestFaces::nearest`] over the faces whose box comes nearer than `reach`, up to the first that does.
    ///
    /// # Examples
    /// ```
    /// use pm_face_algorithms::{FaceIndex, NearestFaces};
    /// use pm_geometry::{Frame, Sphere, Surface};
    /// # use pm_naming::{Name, Token};
    /// use pm_numerics::Vec3;
    /// use pm_topology::{BodyKind, Facing, World};
    ///
    /// // A sphere of radius 1 about the origin.
    /// # let name = |n: u32| Name::numbered(None, Token::Face, n);
    /// # let mut world = World::new();
    /// # let body = world.add_body(BodyKind::Solid, name(1));
    /// # let shell = world.add_shell(body);
    /// let ball = Sphere::new(Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel"), 1.0);
    /// let ball = world.add_face(shell, Surface::Sphere(ball), Facing::Outward, name(2), None, vec![]);
    /// let faces = NearestFaces::new(&world, FaceIndex::of_faces(&world, vec![ball]));
    /// assert!(faces.come_near(Vec3::X * 1.5, 0.6));
    /// assert!(!faces.come_near(Vec3::X * 1.5, 0.4));
    /// ```
    pub fn come_near(&self, p: Vec3, reach: f64) -> bool {
        self.index
            .below(p, reach, reach, |i, bound| self.prepared[i].nearest_below(p, bound))
            .is_some()
    }

    /// The place of `face` nearest to `p`, where it lies nearer than `bound`, as
    /// [`crate::FaceAlgorithmsFaceRef::nearest_below`] gives it.
    ///
    /// # Parameters
    /// - `face`: the face.
    /// - `p`: the point, in the coordinates of the world.
    /// - `bound`: the distance below which a place counts; infinite for every place.
    ///
    /// # Returns
    /// The place on the face with its distance, none where it lies no nearer than `bound`.
    ///
    /// # Preconditions
    /// `face` is one of the index.
    ///
    /// # Cost
    /// O(log faces) to find the face, and that of [`crate::FaceAlgorithmsFaceRef::nearest_below`], less what the
    /// projections onto its surface and its edges share.
    ///
    /// # Examples
    /// ```
    /// use pm_face_algorithms::{FaceIndex, NearestFaces};
    /// use pm_geometry::{Frame, Sphere, Surface};
    /// # use pm_naming::{Name, Token};
    /// use pm_numerics::Vec3;
    /// use pm_topology::{BodyKind, Facing, World};
    ///
    /// // Two spheres of radius 1 about points of the x axis 10 apart.
    /// # let name = |n: u32| Name::numbered(None, Token::Face, n);
    /// # let mut world = World::new();
    /// # let body = world.add_body(BodyKind::Solid, name(1));
    /// # let shell = world.add_shell(body);
    /// let [near, far] = [(0.0, 2), (10.0, 3)].map(|(x, n)| {
    ///     let ball = Sphere::new(Frame::new(Vec3::X * x, Vec3::Z, Vec3::X).expect("not parallel"), 1.0);
    ///     world.add_face(shell, Surface::Sphere(ball), Facing::Outward, name(n), None, vec![])
    /// });
    /// let faces = NearestFaces::new(&world, FaceIndex::of_faces(&world, vec![near, far]));
    /// let place = faces.nearest_on(far, Vec3::X * 3.0, f64::INFINITY).expect("a place at any distance");
    /// assert!((place.distance - 6.0).abs() < 1e-12);
    /// assert!(faces.nearest_on(far, Vec3::X * 3.0, 5.0).is_none());
    /// ```
    pub fn nearest_on(&self, face: FaceId, p: Vec3, bound: f64) -> Option<NearestPlace> {
        let i = self.index.faces.binary_search(&face);
        self.prepared[i.expect("a face of the index is asked")].nearest_below(p, bound)
    }
}

/// See [`crate::FaceAlgorithmsFaceRef::nearest_below`].
pub(crate) fn nearest_below(face: FaceRef<'_>, p: Vec3, bound: f64) -> Option<NearestPlace> {
    let foot = face.surface().project_within(p, face.uv_box(), bound);
    nearest_from_foot(face, p, bound, foot, || None)
}

/// [`nearest_below`] from the `foot` of `p` on the surface of `face` over its parameter box with its distance, none
/// where that is larger than `bound`; by the lanes of the face that `index` gives, where it does, prepared for many
/// points. It is asked only where the foot counts.
fn nearest_from_foot<'a>(
    face: FaceRef<'_>,
    p: Vec3,
    bound: f64,
    foot: Option<(Vec2, f64)>,
    index: impl FnOnce() -> Option<&'a LaneIndex>,
) -> Option<NearestPlace> {
    let is_below = |d: f64, best: f64| {
        compare_exact(
            d,
            best,
            "a measured distance against the best so far: equal ones change nothing, so a tie keeps that one",
        ) == Ordering::Less
    };
    let (uv, on_surface) = foot.filter(|&(_, distance)| is_below(distance, bound))?;
    let lanes = index();
    let at = match attempt_in(face, uv, lanes) {
        Some(Containment::Inside) => Some(FacePlace::Inside(uv)),
        Some(Containment::Boundary(lane, t)) => Some(FacePlace::Boundary(lane, t)),
        Some(Containment::Outside) | None => None,
    };
    if let Some(at) = at {
        return Some(NearestPlace {
            distance: on_surface,
            at,
        });
    }
    let mut nearest = None;
    let mut best = bound;
    for (r#loop, rim) in face.loops().enumerate() {
        for (index, lane) in rim.lanes().enumerate() {
            let at = LanePos { r#loop, index };
            let (t, distance) = match lanes {
                // No place of an edge lies nearer than its box.
                Some(lanes) if !is_below(lanes.edge_box(at).distance_to(p), best) => continue,
                Some(lanes) => lanes.edge_curve(at).project(p),
                None => lane.edge().project(p),
            };
            if is_below(distance, best) {
                best = distance;
                nearest = Some(NearestPlace {
                    distance,
                    at: FacePlace::Boundary(at, t),
                });
            }
        }
    }
    nearest
}

/// See [`crate::FaceAlgorithmsFaceRef::depth_of_foot`].
pub(crate) fn depth_of_foot(face: FaceRef<'_>, p: Vec3) -> f64 {
    let (uv, _) = face.surface().project(p, face.uv_box());
    match face.try_classify(uv) {
        Some(Containment::Inside) => {}
        Some(Containment::Outside | Containment::Boundary(..)) | None => return 0.0,
    }
    let foot = face.surface().eval(uv.x, uv.y);
    smallest_exact(
        face.edges().map(|edge| edge.project(foot).1),
        f64::INFINITY,
        "distances to the edges of a face, the smallest of which is the answer; a tie changes nothing",
    )
}

/// A hit of a line on the boundary of the body.
#[derive(Clone, Copy, Debug)]
struct Hit {
    /// The parameter along the line; with a unit direction, the distance from its origin.
    t: f64,
    face: FaceId,
    uv: Vec2,
    /// The tolerance of the place: of the edge on a boundary, otherwise the linear resolution.
    tol: f64,
    /// On the boundary of its face.
    boundary: bool,
    /// The line only touches the surface there.
    grazing: bool,
}

/// A hit of a line that the caller of [`hits_along`] knows without the intersection: the point `position` at the
/// parameters `uv` of `face`, inside it, at the parameter `t` of the line.
#[derive(Clone, Copy, Debug)]
struct KnownHit {
    face: FaceId,
    uv: Vec2,
    t: f64,
    position: Vec3,
}

/// The hits of `line` over `range` with the faces of `index`, each classified in its face (inside or on its boundary,
/// with the tolerance of the place; points outside the face dropped) and as grazing or not, sorted by the parameter
/// and then by face. The one source of the hits of a line for the point in body and for [`line_crossings`]: what each
/// decides from them is its own. A hit grazes where the intersection reports its contact as tangential (two
/// crossings of the surface nearer each other than it tells apart are one touch), or where the line runs within the
/// angular resolution of the tangent plane (the angle itself, not its product with a length: the dot product of the
/// unit direction and the unit normal is the sine of the angle between them).
///
/// `known` (the point in body its target) is a hit whose place in its face is known: it is among the hits, inside
/// its face with the linear resolution as its tolerance, and grazes by the same rule as every other hit; a point the
/// intersection reports on its face within the linear resolution of it is that hit, and only its contact is read.
///
/// # Preconditions
/// The direction of `line` is a unit vector, so that differences of parameters are lengths.
///
/// # Errors
/// [`LineCrossingError::InSurface`] for a face in whose surface the line runs over a stretch;
/// [`LineCrossingError::IntersectionFailed`] for a face whose surface the line cannot be intersected with.
///
/// # Cost
/// The faces whose boxes the segment meets, from the tree; per face a curve-surface intersection and the
/// classification of its points in the face; O(k log k) to sort k hits.
fn hits_along(
    world: &World,
    index: &FaceIndex,
    line: &Line,
    range: Range,
    known: Option<KnownHit>,
) -> Result<Vec<Hit>, LineCrossingError> {
    let curve = Curve::Line(*line);
    let direction = line.direction();
    let grazes =
        |face: FaceRef<'_>, uv: Vec2| direction.is_perpendicular_within(face.normal(uv), 1.0, ANGULAR_RESOLUTION);
    let mut hits: Vec<Hit> = Vec::new();
    // Whether the intersection reports the known hit as a touch.
    let mut known_touches = false;
    for i in index.tree.query_segment(line.eval(range.lo()), line.eval(range.hi())) {
        let face = world.face(index.faces[i]);
        let x = curve
            .intersect_surface(face.surface(), range.lo(), range.hi(), face.uv_box(), LINEAR_RESOLUTION)
            .map_err(|why| LineCrossingError::IntersectionFailed(face.id(), why))?;
        if !x.sections.is_empty() {
            return Err(LineCrossingError::InSurface(face.id()));
        }
        for point in &x.points {
            let touches = point.contact == pm_geometric_algorithms::Contact::Tangential;
            if known.is_some_and(|k| k.face == face.id() && point.position.coincides(k.position, LINEAR_RESOLUTION)) {
                known_touches |= touches;
                continue;
            }
            let (boundary, tol) = match classify_in_face(face, point.uv) {
                Containment::Inside => (false, LINEAR_RESOLUTION),
                Containment::Boundary(lane, _) => (true, face.lane_at(lane).edge().tolerance()),
                Containment::Outside => continue,
            };
            hits.push(Hit {
                t: point.t,
                face: face.id(),
                uv: point.uv,
                tol,
                boundary,
                grazing: touches || grazes(face, point.uv),
            });
        }
    }
    if let Some(known) = known {
        hits.push(Hit {
            t: known.t,
            face: known.face,
            uv: known.uv,
            tol: LINEAR_RESOLUTION,
            boundary: false,
            grazing: known_touches || grazes(world.face(known.face), known.uv),
        });
    }
    sort_hits(&mut hits);
    Ok(hits)
}

/// Sorts hits along one line by their parameter, then by face.
fn sort_hits(hits: &mut [Hit]) {
    hits.sort_by(|a, b| {
        compare_exact(
            a.t,
            b.t,
            "parameters of hits along one line, sorted exactly: a tolerance would not be transitive",
        )
        .then(a.face.cmp(&b.face))
    });
}

/// True if another of the sorted `hits` lies as near along the line as hit `i`, within the sum of their tolerances:
/// two faces met at one place, which tells neither of them.
fn has_twin(hits: &[Hit], i: usize) -> bool {
    let near = |h: &Hit| match compare_with_tolerance(h.t, hits[i].t, hits[i].tol + h.tol) {
        Comparison::Within => true,
        Comparison::Less | Comparison::Greater => false,
    };
    hits.iter().enumerate().any(|(j, h)| j != i && near(h))
}

/// See [`crate::FaceAlgorithmsBodyRef::line_crossings`].
pub(crate) fn line_crossings(
    body: BodyRef<'_>,
    line: &Line,
    range: Range,
    index: &FaceIndex,
) -> Result<Vec<LineCrossing>, LineCrossingError> {
    assert!(body.kind() == BodyKind::Solid, "only a solid has an inside to enter");
    let world = body.world();
    let hits = hits_along(world, index, line, range, None)?;
    Ok(hits
        .iter()
        .enumerate()
        .map(|(i, h)| {
            let passage = if h.boundary || h.grazing || has_twin(&hits, i) {
                Passage::Undecided
            } else {
                // Not grazing: the dot product of the direction and the normal exceeds the angular resolution in
                // magnitude, so its sign is decided.
                match compare_exact(
                    line.direction().dot(world.face(h.face).normal(h.uv)),
                    0.0,
                    "the dot product of a line and the normal of a face it does not graze, which is not zero",
                ) {
                    Ordering::Greater => Passage::Leave,
                    Ordering::Less | Ordering::Equal => Passage::Enter,
                }
            };
            LineCrossing {
                t: h.t,
                face: h.face,
                uv: h.uv,
                passage,
            }
        })
        .collect())
}

/// See [`crate::FaceAlgorithmsBodyRef::classify`].
pub(crate) fn classify(body: BodyRef<'_>, p: Vec3, index: &FaceIndex) -> Containment3 {
    assert!(body.kind() == BodyKind::Solid, "only a solid has an inside");
    classify_faces(body.world(), p, index, body.name())
}

/// See [`crate::FaceAlgorithmsBodyRef::side`].
pub(crate) fn side(body: BodyRef<'_>, p: Vec3, index: &FaceIndex) -> Option<Containment3> {
    assert!(
        body.kind() == BodyKind::Sheet,
        "only a sheet has sides instead of an inside"
    );
    nearest_decision(body.world(), p, index)
}

/// Whether `p` lies in the region the faces of `index` enclose, the normals pointing out of it: outside the hull of
/// their boxes grown by `MAX_LOCAL_TOL` it is outside; otherwise the decision of the first face that is not
/// degenerate. `owner` names the body in a bug.
pub(crate) fn classify_faces(world: &World, p: Vec3, index: &FaceIndex, owner: &Name) -> Containment3 {
    if index.faces.is_empty() || !index.hull.expanded(MAX_LOCAL_TOL).contains(p) {
        return Containment3::Outside;
    }
    nearest_decision(world, p, index).unwrap_or_else(|| {
        Bug::raise(
            BugKind::Inconsistent,
            Module::FaceAlgorithms,
            vec![owner.clone()],
            format!("every segment from {p:?} to a face of the body is degenerate"),
        )
    })
}

/// See [`crate::FaceAlgorithmsShellRef::try_points_outward`]: a point outside the box of the shell lies outside the
/// region it encloses, so the first hit of a segment from there enters the region; the shell points outwards if the
/// normal there points against the segment, which the decision of the point in body reports as `Outside`.
pub(crate) fn try_points_outward(shell: ShellRef<'_>, index: &FaceIndex) -> Option<bool> {
    assert!(!index.faces.is_empty(), "a shell has faces");
    let reach = index.hull.diagonal() + MAX_LOCAL_TOL;
    let outside = index.hull.max + Vec3::new(reach, reach, reach);
    match nearest_decision(shell.world(), outside, index) {
        Some(Containment3::Outside) => Some(true),
        Some(Containment3::Inside) => Some(false),
        Some(Containment3::OnFace(..)) | None => None,
    }
}

/// See [`crate::FaceAlgorithmsShellRef::points_outward`].
pub(crate) fn points_outward(shell: ShellRef<'_>, index: &FaceIndex) -> bool {
    try_points_outward(shell, index).unwrap_or_else(|| {
        Bug::raise(
            BugKind::Inconsistent,
            Module::FaceAlgorithms,
            vec![shell.body().name().clone()],
            "no segment from outside the box of a shell decides its orientation".to_string(),
        )
    })
}

/// See [`crate::FaceAlgorithmsBodyRef::shells_by_solid`].
pub(crate) fn shells_by_solid(body: BodyRef<'_>) -> Result<Vec<(ShellId, Vec<ShellId>)>, FaceId> {
    let world = body.world();
    let mut solids: Vec<(ShellId, FaceIndex, Vec<ShellId>)> = Vec::new();
    let mut cavities = Vec::new();
    for shell in body.shells() {
        let index = FaceIndex::of_shell(shell);
        match try_points_outward(shell, &index) {
            Some(true) => solids.push((shell.id(), index, Vec::new())),
            Some(false) => cavities.push((shell, index.faces[0])),
            None => return Err(index.faces[0]),
        }
    }
    for (cavity, first) in cavities {
        // A point of the cavity on an outer shell decides nothing, since the cavity may only touch that shell there (a
        // ball in a cylinder of its diameter, along its equator): the next inner point of its faces is asked.
        let around = cavity
            .faces()
            .flat_map(|face| inner_points(face).map(move |uv| face.point(uv)))
            .find_map(|p| {
                let mut around = Vec::new();
                for (k, (_, index, _)) in solids.iter().enumerate() {
                    match classify_faces(world, p, index, body.name()) {
                        Containment3::Inside => around.push(k),
                        Containment3::Outside => {}
                        Containment3::OnFace(..) => return None,
                    }
                }
                Some(around)
            });
        let size = |k: usize| solids[k].1.hull.diagonal();
        let nearest = around.into_iter().flatten().min_by(|&i, &j| {
            compare_exact(
                size(i),
                size(j),
                "sizes of the shells around a cavity, the smallest of which holds it; a tie keeps the first",
            )
            .then(i.cmp(&j))
        });
        match nearest {
            Some(k) => solids[k].2.push(cavity.id()),
            None => return Err(first),
        }
    }
    Ok(solids
        .into_iter()
        .map(|(outer, _, cavities)| (outer, cavities))
        .collect())
}

/// The decision by the first face, in the order of the distance of its box from `p` and then of the IDs, whose
/// segment from `p` to its inner point is not degenerate; empty if every one is. A face without an inner point, no
/// wider than the tolerance, decides nothing. The faces come from the tree nearest
/// first ([`BoxTree::nearest_first`]), so a decision by the nearest face opens only the nodes on the way to it.
///
/// # Cost
/// Per face tried an inner point and the intersections of the segment; O(log faces) per face taken from the tree.
fn nearest_decision(world: &World, p: Vec3, index: &FaceIndex) -> Option<Containment3> {
    Trace::count(Counter::Classifications, 1);
    index.tree.nearest_first(p).find_map(|i| {
        let target = world.face(index.faces[i]);
        let inner = inner_points(target).next()?;
        decide(world, p, target, inner, index)
    })
}

/// The decision by the segment from `p` to the inner point `uv` of `target`; empty if it is degenerate: its nearest
/// hit lies on the boundary of a face, grazes a surface, or another hit lies as near within the sum of the tolerances.
///
/// The hit at q itself is known ([`KnownHit`]): q lies inside `target` by construction, and whether the segment
/// grazes there is decided as for every hit ([`hits_along`]).
fn decide(world: &World, p: Vec3, target: FaceRef<'_>, uv: Vec2, index: &FaceIndex) -> Option<Containment3> {
    let q = target.point(uv);
    let length = p.dist(q);
    // The distance of two points within the linear resolution: the same point, as `Vec3::coincides` decides.
    if classify_value(length, LINEAR_RESOLUTION) == Comparison::Within {
        return Some(Containment3::OnFace(target.id(), uv));
    }
    let direction = (q - p) * (1.0 / length);
    let line = Line::new(p, direction);
    let known = KnownHit {
        face: target.id(),
        uv,
        t: length,
        position: q,
    };
    let hits = hits_along(world, index, &line, Range::new(0.0, length), Some(known)).ok()?;
    let nearest = hits[0];
    match classify_value(nearest.t, nearest.tol) {
        // The nearest hit lies within its tolerance of p: p lies on that face. The intersection reports hits on the
        // segment [0, length], so none lies before p by more than the tolerance; were one there, it would lie at p
        // as well.
        Comparison::Less | Comparison::Within => return Some(Containment3::OnFace(nearest.face, nearest.uv)),
        Comparison::Greater => {}
    }
    // The hits are sorted, so none lies before the nearest.
    let twin = has_twin(&hits, 0);
    if nearest.boundary || nearest.grazing || twin {
        return None;
    }
    let outward = direction.dot(world.face(nearest.face).normal(nearest.uv));
    // The nearest hit does not graze (tested before): the dot product of the segment and the normal exceeds the
    // angular resolution in magnitude, so its sign is decided.
    Some(
        match compare_exact(
            outward,
            0.0,
            "the dot product of a segment and the normal of a face it does not graze, which is not zero",
        ) {
            Ordering::Greater => Containment3::Inside,
            Ordering::Less | Ordering::Equal => Containment3::Outside,
        },
    )
}
/// See [`crate::FaceAlgorithmsBodyRef::crossing_faces`] and [`crate::FaceAlgorithmsBodyRef::crossing_faces_of`]: the
/// pairs of which `asked` holds at least one face.
pub(crate) fn crossing_faces(body: BodyRef<'_>, asked: impl Fn(FaceId) -> bool) -> Option<(FaceId, FaceId)> {
    let mut faces: Vec<_> = body
        .faces()
        .map(|f| {
            let edges: BTreeSet<EdgeId> = f.lanes().map(|l| l.edge().id()).collect();
            let vertices: BTreeSet<VertexId> = f.lanes().flat_map(|l| l.edge().vertices()).map(|v| v.id()).collect();
            (EnclosedFace::new(f), edges, vertices)
        })
        .collect();
    let mut rest = faces.as_mut_slice();
    while let Some(((a, edges_a, vertices_a), later)) = rest.split_first_mut() {
        let a_asked = asked(a.face().id());
        for (b, edges_b, vertices_b) in later.iter_mut() {
            let crosses = (a_asked || asked(b.face().id()))
                && edges_a.is_disjoint(edges_b)
                && vertices_a.is_disjoint(vertices_b)
                && !a.is_apart_from(b)
                && a.face()
                    .intersect(b.face(), &Hints::default())
                    .is_ok_and(|x| !x.pieces.is_empty());
            if crosses {
                return Some((a.face().id(), b.face().id()));
            }
        }
        rest = later;
    }
    None
}
