//! What the round primitives share: a blueprint of nominal limit points, faces and tags that is placed so that the
//! surface passes through the nominal points, and the pieces the shapes are made of (a ring of vertices, a tube of rows
//! of rings, a disc of quads around a grid).
//!
//! **The nominal sizes hold for the surface.** The vertices of a primitive are first given the places the surface is to
//! pass through, the nominal places: on the circle, the sphere, the torus. The positions of the cage are then solved
//! ([`Layout::solve_limit_points`](crate::Layout::solve_limit_points)) so that the limit point of every vertex lies at
//! its nominal place. For a ring of m vertices that is on its own the cage radius is R · 6 / (4 + 2 cos(2π / m)) for the
//! radius R of the circle through the limit points: the weights of a vertex on a crease or boundary are (1, 4, 1) / 6.
//! The rule is the same wherever a vertex lies: the corner vertex of a cone is its own limit point, so its position is
//! its nominal place; the rim vertices between a tube and a cap lie on a crease, so their limit points move along
//! the rim only, and the rest of the cage adapts to them.
//!
//! **A disc places its cage first.** The nominal places of the vertices inside a disc without a hole are the limit points
//! of its cage, and the cage is the barycentric embedding of its net with its outer ring on the circle of the cage radius
//! ([`add_disc`]), so that every face of such a cage faces the same way, for every count of faces around and every
//! number of rings.
//!
//! **The faces keep their sides.** Where the solve would turn a face of the cage over (the places of a round end whose
//! tube has bands much longer than the arcs of its rings), the limit points are those nearest to their nominal places among
//! the cages whose faces keep their sides ([`Layout::solve_limit_points_facing`](crate::Layout)); everywhere else the
//! solve is the plain one.
//!
//! **What holds exactly and what approximately.** Exactly, to within the linear resolution of the solve, except at a face
//! that the previous paragraph names: the limit point of every vertex lies on the nominal shape, a corner at its place, a
//! ring on its circle. Approximately: between the limit
//! points the surface is what the rules of the surface make of the cage. A boundary or crease curve through the limit
//! points of a ring of m vertices is a cubic spline, which lies inside the circle at the middle of a span by
//! R (1 − (cos(3α/2) + 23 cos(α/2)) · 6 / (24 (4 + 2 cos α))) for α = 2π / m; the inside of a sphere, a torus, a cone tip
//! deviates by amounts that grow with the size of a face against the curvature, and the tests measure them for the counts
//! they use.

use std::collections::BTreeMap;
use std::f64::consts::TAU;

use pm_errors::{Bug, BugKind};
use pm_geometry::Frame;
use pm_numerics::{Box3, Comparison, LINEAR_RESOLUTION, Vec2, Vec3, classify, cos, sin};
use pm_trace::Module;

use crate::builder::CageBuilder;
use crate::cage::{Cage, Elements};
use crate::error::{CageError, Parameter};
use crate::ids::{CageVertexId, VertexIndex};
use crate::limit_solve_facing::FacingFace;
use crate::ops::centre::Centre;
use crate::ops::disc_net::DiscNet;
use crate::ops::embed::barycentric;
use crate::ops::limit::layout_of;
use crate::ops::{FACES_PER_DIRECTION_MAX, Outcome};
use crate::sharpness::{Sharpness, VALENCE_MAX};

/// Six times the volume of a tetrahedron is the triple product of its edges from one corner: the divisor that turns the
/// sum of triple products into a volume.
const SIX: f64 = 6.0;

/// The fewest faces around an axis: a ring of two faces would have two edges between the same two vertices.
pub const FACES_AROUND_MIN: u32 = 3;

/// The most faces around a pole of a sphere: the faces of the pole are the faces around a smooth vertex, at most
/// [`VALENCE_MAX`].
pub const POLE_FACES_MAX: u32 = VALENCE_MAX as u32;

/// The most faces around the tip of a cone: the tip is a corner, whose single sector has at most one face fewer than the
/// valence limit ([`VALENCE_MAX`]) of a vertex.
pub const TIP_FACES_MAX: u32 = VALENCE_MAX as u32 - 1;

/// Which ends of a cylinder or a cone are closed by a disc of quads.
///
/// The disc is joined to the tube along a rim whose edges are creases, so the surface has a sharp edge there.
///
/// # Examples
/// ```
/// use pm_subd::Caps;
///
/// // No end is capped by default; a cylinder with one cap on its base is closed by one disc.
/// assert_eq!(Caps::default(), Caps { bottom: false, top: false });
/// let base_only = Caps { bottom: true, ..Caps::default() };
/// assert!(base_only.bottom && !base_only.top);
/// ```
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Hash)]
pub struct Caps {
    /// The end at the base of the shape, where the height is 0; its disc faces against the axis.
    pub bottom: bool,
    /// The end at the height of the shape; its disc faces along the axis.
    pub top: bool,
}

/// A round primitive before it is placed: the vertices with the places the surface is to pass through, the faces, and
/// the tags. The faces face outward in the frame of the shape.
///
/// Invariants: `faces` hold indices of `nominal`, at least 3 and each once; `creases` name two vertices that share a
/// face side; `corners` name vertices. Kept by the methods that add to it; the cage that is built from it is checked
/// by [`Blueprint::place`].
///
/// # Cost
/// 24 bytes per vertex and a list of corners per face.
#[derive(Clone, Debug, Default)]
pub(crate) struct Blueprint {
    nominal: Vec<Vec3>,
    start: Vec<Vec3>,
    faces: Vec<Vec<usize>>,
    creases: Vec<[usize; 2]>,
    corners: Vec<usize>,
}

impl Blueprint {
    /// A blueprint without elements.
    pub(crate) fn new() -> Blueprint {
        Blueprint::default()
    }

    /// Adds a vertex whose limit point is to lie at `nominal`, and returns its index. The solve of its position starts
    /// at the nominal place.
    pub(crate) fn vertex(&mut self, nominal: Vec3) -> usize {
        self.vertex_from(nominal, nominal)
    }

    /// Adds a vertex whose limit point is to lie at `nominal`, with the solve of its position starting at `start`, and
    /// returns its index. Where the cage points that put the limit points at the nominal places are known in part (the
    /// tensor products of fitted chains), they are the start, and the solve changes only what is not known.
    pub(crate) fn vertex_from(&mut self, nominal: Vec3, start: Vec3) -> usize {
        self.nominal.push(nominal);
        self.start.push(start);
        self.nominal.len() - 1
    }

    /// Adds a face over the vertices, in the order around it that faces outward.
    pub(crate) fn face(&mut self, corners: &[usize]) {
        self.faces.push(corners.to_vec());
    }

    /// Makes the edge between two vertices a crease.
    pub(crate) fn crease(&mut self, a: usize, b: usize) {
        self.creases.push([a, b]);
    }

    /// Makes a vertex a corner.
    pub(crate) fn corner(&mut self, vertex: usize) {
        self.corners.push(vertex);
    }

    /// Makes every closed component face outward: a component whose faces enclose a negative volume is turned inside
    /// out.
    ///
    /// A component is the faces that share vertices; it is closed if every edge of its faces has two faces. Its volume is
    /// that of the polyhedron of its nominal places, the sum of the signed tetrahedra of its faces fanned from their first
    /// vertex against the origin ([`Cage::signed_volume`] does the same for a cage). An open component keeps its
    /// orientation, which is the tool's to decide.
    ///
    /// # Errors
    /// [`CageError::ZeroVolume`] for a closed component whose volume is no more than the linear resolution times its
    /// area: a shell that thin has no outside.
    pub(crate) fn face_outward(&mut self) -> Result<(), CageError> {
        let mut parent: Vec<usize> = (0..self.nominal.len()).collect();
        fn root(parent: &mut [usize], mut v: usize) -> usize {
            while parent[v] != v {
                parent[v] = parent[parent[v]];
                v = parent[v];
            }
            v
        }
        for face in &self.faces {
            let first = root(&mut parent, face[0]);
            for &v in &face[1..] {
                let other = root(&mut parent, v);
                parent[other] = first;
            }
        }
        let mut groups: BTreeMap<usize, Vec<usize>> = BTreeMap::new();
        for (f, face) in self.faces.iter().enumerate() {
            groups.entry(root(&mut parent, face[0])).or_default().push(f);
        }
        for faces in groups.values() {
            let mut sides: BTreeMap<[usize; 2], usize> = BTreeMap::new();
            for &f in faces {
                let corners = &self.faces[f];
                for (k, &a) in corners.iter().enumerate() {
                    let b = corners[(k + 1) % corners.len()];
                    *sides.entry([a.min(b), a.max(b)]).or_default() += 1;
                }
            }
            if sides.values().any(|&n| n != 2) {
                continue;
            }
            let (mut six_volume, mut area) = (0.0, 0.0);
            for &f in faces {
                let at: Vec<Vec3> = self.faces[f].iter().map(|&v| self.nominal[v]).collect();
                for pair in at[1..].windows(2) {
                    six_volume += at[0].dot(pair[0].cross(pair[1]));
                }
                area += Vec3::area_vector(at).length();
            }
            match classify(six_volume / SIX, LINEAR_RESOLUTION * area) {
                Comparison::Within => return Err(CageError::ZeroVolume),
                Comparison::Greater => {}
                Comparison::Less => {
                    for &f in faces {
                        self.faces[f].reverse();
                    }
                }
            }
        }
        Ok(())
    }

    /// The cage of the blueprint at the start positions, with the ids of its vertices in the order of the blueprint.
    fn scratch(&self) -> (Cage, Vec<CageVertexId>) {
        let mut builder = CageBuilder::new(&Cage::new());
        let ids: Vec<_> = self.start.iter().map(|&p| builder.add_vertex(p)).collect();
        for face in &self.faces {
            let corners: Vec<_> = face.iter().map(|&v| ids[v]).collect();
            builder.add_face(&corners);
        }
        for &[a, b] in &self.creases {
            let edge = builder
                .edge_between(ids[a], ids[b])
                .expect("the vertices of a crease of a blueprint share a face side");
            builder.set_sharpness(edge, Sharpness::Crease);
        }
        for &vertex in &self.corners {
            builder.set_corner(ids[vertex], true);
        }
        (builder.finish().cage, ids)
    }

    /// Where the limit points of the vertices lie when the cage has the start positions: the surface of the cage is not
    /// built, so a cage that folds has its limit points like any other.
    ///
    /// # Preconditions
    /// The faces of the blueprint make a manifold, and the start positions are finite.
    ///
    /// # Cost
    /// The layout of the shape and the stencil of every vertex applied once.
    pub(crate) fn limit_points_at_start(&self) -> Vec<Vec3> {
        let (scratch, ids) = self.scratch();
        if let Err(error) = scratch.try_topology() {
            raise_unreadable("the faces make no manifold", &error);
        }
        let layout = layout_of(&scratch).unwrap_or_else(|error| raise_unreadable("the layout", &error));
        let topology = scratch.topology();
        let positions = scratch.positions();
        ids.iter()
            .map(|&id| {
                let vertex = topology.vertex_index(id).expect("the scratch cage holds the vertex");
                layout.limit_position(vertex, &positions)
            })
            .collect()
    }

    /// The faces of the blueprint whose sides the cage keeps: each with its corners and their nominal places.
    ///
    /// # Parameters
    /// - `unknowns`: the dense index of every vertex of the blueprint, in the order of the blueprint.
    fn facing_faces(&self, unknowns: &[VertexIndex]) -> Vec<FacingFace> {
        self.faces
            .iter()
            .map(|face| FacingFace {
                corners: face.iter().map(|&v| unknowns[v]).collect(),
                nominal: face.iter().map(|&v| self.nominal[v]).collect(),
            })
            .collect()
    }

    /// The positions of the vertices for which their limit points lie at their nominal places.
    ///
    /// The shapes are made so that the cage of a blueprint has a surface and that every nominal place can be reached at
    /// every count the tools accept (the tests run it at the largest of them); a blueprint for which it does not is a bug
    /// of the shape, not an error of the user, and is raised as one, unless a nominal place lies outside the model space
    /// or is not finite, where the solve cannot bring the limit points to the places within the linear resolution: that is
    /// the error of the user it stands for.
    ///
    /// # Errors
    /// [`CageError::ShapeOutsideModel`] if the solve fails and a nominal place is not finite or lies outside the model
    /// space.
    ///
    /// # Cost
    /// The layout of the shape and one least-squares solve over its vertices.
    fn solved(&self) -> Result<Vec<Vec3>, CageError> {
        let (scratch, ids) = self.scratch();
        // What the user can cause by the shapes he gives (Faces that make no manifold) is his error, not a bug.
        scratch.try_topology().map_err(CageError::into_failure)?;
        let space = Box3::model_space();
        let failed = |error: CageError| -> CageError {
            if self.nominal.iter().any(|&p| !p.is_finite() || !space.contains(p)) {
                return CageError::ShapeOutsideModel;
            }
            Bug::raise(
                BugKind::Check,
                Module::Subd,
                Vec::new(),
                format!("the places of the vertices of a round primitive cannot be solved: {error:?}"),
            )
        };
        let layout = layout_of(&scratch).map_err(failed)?;
        let topology = scratch.topology();
        let unknowns: Vec<VertexIndex> = ids
            .iter()
            .map(|&id| topology.vertex_index(id).expect("the scratch cage holds the vertex"))
            .collect();
        let solution = layout
            .solve_limit_points_facing(
                &scratch.positions(),
                &unknowns,
                &self.nominal,
                &self.facing_faces(&unknowns),
            )
            .map_err(failed)?;
        Ok(unknowns.iter().map(|vertex| solution.positions[vertex.at()]).collect())
    }

    /// Adds the shape to a cage as a component of its own, placed in a frame, with its limit points at the nominal places
    /// where no face of that cage turns over, and otherwise the nearest to them in least squares under the linear
    /// constraints that keep every face facing along its nominal side.
    ///
    /// # Parameters
    /// - `cage`: the cage the shape is added to.
    /// - `frame`: where the shape stands: its nominal places are in the frame, and a frame that mirrors turns the faces
    ///   round so that they still face outward.
    ///
    /// # Errors
    /// The failure a violated invariant of the topology of the shape stands for ([`CageError::into_failure`]: the faces
    /// do not make a manifold or run against each other); [`CageError::ShapeOutsideModel`] if the places cannot be solved and a nominal place is not finite or lies outside
    /// the model space; the violations of [`Cage::check`] the positions can cause: [`CageError::PositionOutsideModel`] for
    /// a vertex outside the model space.
    pub(crate) fn place(&self, cage: &Cage, frame: &Frame) -> Result<Outcome, CageError> {
        let positions = self.solved()?;
        let mut builder = CageBuilder::new(cage);
        let ids: Vec<_> = positions.iter().map(|&p| builder.add_vertex(frame.global(p))).collect();
        let mut selection = Elements::default();
        for face in &self.faces {
            let mut corners: Vec<_> = face.iter().map(|&v| ids[v]).collect();
            if frame.is_mirrored() {
                corners.reverse();
            }
            selection.faces.push(builder.add_face(&corners));
        }
        for &[a, b] in &self.creases {
            let edge = builder
                .edge_between(ids[a], ids[b])
                .expect("the vertices of a crease of a blueprint share a face side");
            builder.set_sharpness(edge, Sharpness::Crease);
        }
        for &vertex in &self.corners {
            builder.set_corner(ids[vertex], true);
        }
        Outcome::checked(builder.finish(), selection)
    }
}

/// Raises the bug that the start positions of a blueprint have no readable limit points.
fn raise_unreadable(what: &str, error: &dyn std::fmt::Debug) -> ! {
    Bug::raise(
        BugKind::Check,
        Module::Subd,
        Vec::new(),
        format!("the limit points of the start positions of a round primitive cannot be read: {what}: {error:?}"),
    )
}

/// The point of the circle of radius `radius` at the height `z` of the vertex `k` of a ring of `around` vertices: the
/// vertices are at equal angles, the vertex 0 at the angle `phase` steps from the x axis.
///
/// # Parameters
/// - `radius`: the radius of the circle, in millimetres.
/// - `z`: the height of the plane of the circle.
/// - `k`: the place of the vertex in the ring, from 0 to `around` − 1, counter-clockwise seen from +z.
/// - `around`: the number of vertices of the ring.
/// - `phase`: the angle of the vertex 0 from the x axis, in steps of the ring (2π / `around` each).
pub(crate) fn ring_point(radius: f64, z: f64, k: usize, around: usize, phase: f64) -> Vec3 {
    let angle = TAU * (k as f64 + phase) / around as f64;
    Vec3::new(radius * cos(angle), radius * sin(angle), z)
}

/// The vertices of a ring at the height `z`, each given the nominal place [`ring_point`] has.
///
/// # Parameters
/// - `blueprint`: where the vertices go.
/// - `radius`: the radius of the circle, in millimetres.
/// - `z`: the height of the plane of the circle.
/// - `around`: the number of vertices.
/// - `phase`: the angle of the first vertex, in steps of the ring.
///
/// # Returns
/// The indices of the vertices, in the order of the ring.
pub(crate) fn add_ring(blueprint: &mut Blueprint, radius: f64, z: f64, around: usize, phase: f64) -> Vec<usize> {
    (0..around)
        .map(|k| blueprint.vertex(ring_point(radius, z, k, around, phase)))
        .collect()
}

/// A number of faces along a direction, checked against its own limits.
///
/// # Parameters
/// - `value`: the number.
/// - `which`: the parameter, for the error.
/// - `least`: the fewest faces.
/// - `most`: the most faces.
///
/// # Errors
/// [`CageError::CountOutOfRange`] with `which` if the number lies outside `least` … `most`.
pub(crate) fn count_between(value: u32, which: Parameter, least: u32, most: u32) -> Result<usize, CageError> {
    if (least..=most).contains(&value) {
        Ok(value as usize)
    } else {
        Err(CageError::CountOutOfRange(which))
    }
}

/// The number of faces around an axis, checked: [`FACES_AROUND_MIN`] to [`FACES_PER_DIRECTION_MAX`].
///
/// # Errors
/// [`CageError::CountOutOfRange`] with [`Parameter::FacesAround`].
pub(crate) fn faces_around(value: u32) -> Result<usize, CageError> {
    count_between(value, Parameter::FacesAround, FACES_AROUND_MIN, FACES_PER_DIRECTION_MAX)
}

/// The number of rings of a disc, checked: 1 to [`FACES_PER_DIRECTION_MAX`].
///
/// # Errors
/// [`CageError::CountOutOfRange`] with [`Parameter::Rings`].
pub(crate) fn rings(value: u32) -> Result<usize, CageError> {
    count_between(value, Parameter::Rings, 1, FACES_PER_DIRECTION_MAX)
}

/// How a disc faces.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Facing {
    /// Along the z axis of the frame.
    Up,
    /// Against it.
    Down,
}

/// What a disc is made of.
#[derive(Clone, Copy, Debug)]
pub(crate) struct DiscShape {
    /// The radius of the outer circle.
    pub(crate) radius: f64,
    /// The radius of the hole, or nothing for a grid of quads in the middle.
    pub(crate) hole: Option<f64>,
    /// The number of rings of quads, from the grid or the hole out to the circle.
    pub(crate) rings: usize,
    /// The height of the plane of the disc.
    pub(crate) z: f64,
    /// Which way it faces.
    pub(crate) facing: Facing,
    /// The number of faces around.
    pub(crate) around: usize,
    /// The phase of its rings, in steps of the ring ([`ring_point`]).
    pub(crate) phase: f64,
}

/// The phase of the ring of a disc without a hole: the one at which the disc is mirror-symmetric about the x axis
/// ([`Centre::phase`]).
///
/// # Parameters
/// - `around`: the number of faces around the disc, at least [`FACES_AROUND_MIN`].
pub(crate) fn centre_phase(around: usize) -> f64 {
    Centre::of(around).phase()
}

/// The sum of the weights (1, 4, 1) of the limit point of a vertex on a boundary or crease: the divisor that makes them
/// weights.
const RING_WEIGHTS_SUM: f64 = 6.0;

/// The weight of the vertex itself in the limit point of a vertex on a boundary or crease, against 1 for each of its two
/// neighbours along it.
const RING_WEIGHT_SELF: f64 = 4.0;

/// The radius of the cage points of a ring of `around` vertices at equal angles whose limit points lie on the circle of
/// radius `radius`.
///
/// The limit point of a vertex on a boundary or a crease is (1, 4, 1) / 6 of itself and its two neighbours along the ring,
/// so the limit points of a ring of cage points at equal angles are the ring scaled by (4 + 2 cos(2π / `around`)) / 6.
///
/// # Parameters
/// - `radius`: the radius of the circle the limit points lie on.
/// - `around`: the number of vertices of the ring, at least 3.
pub(crate) fn ring_cage_radius(radius: f64, around: usize) -> f64 {
    radius * RING_WEIGHTS_SUM / (RING_WEIGHT_SELF + 2.0 * cos(TAU / around as f64))
}

/// The places of the vertices of a disc: where the surface is to pass through them (the nominal places) and where the
/// solve of the cage starts.
///
/// Invariant: both have an entry per vertex of the net they were made for.
struct Places {
    nominal: Vec<Vec3>,
    start: Vec<Vec3>,
}

impl Places {
    /// The places of the vertices of a disc without a hole: the cage is the barycentric embedding of the net with the
    /// outer ring on the circle of the cage radius ([`barycentric`]), and the nominal places are the limit points of that
    /// cage, except for the outer ring, whose nominal places lie on the circle of the radius of the disc.
    ///
    /// The limit points are those of the disc on its own. A disc joined to a tube along a crease has the same limit points,
    /// since no stencil of a vertex reaches across a crease; a disc whose rim is not a crease (the round end of a pipe) has
    /// different ones, and the solve of the shape moves its cage from this start.
    ///
    /// # Parameters
    /// - `net`: the net of the disc, made for `shape.around` and `shape.rings` with a middle.
    /// - `shape`: the radius, the height, the faces around and the phase.
    fn of_centre(net: &DiscNet, shape: &DiscShape) -> Places {
        let DiscShape {
            radius,
            z,
            around,
            phase,
            ..
        } = *shape;
        let outer = net.outer();
        let cage_radius = ring_cage_radius(radius, around);
        let fixed: Vec<(usize, Vec2)> = outer
            .iter()
            .enumerate()
            .map(|(k, &vertex)| {
                let place = ring_point(cage_radius, z, k, around, phase);
                (vertex, Vec2::new(place.x, place.y))
            })
            .collect();
        let cage: Vec<Vec3> = barycentric(net.vertices, &net.faces, &fixed)
            .iter()
            .map(|place| Vec3::new(place.x, place.y, z))
            .collect();
        let mut on_its_own = Blueprint::new();
        for &place in &cage {
            on_its_own.vertex(place);
        }
        for face in &net.faces {
            on_its_own.face(face);
        }
        let mut nominal = on_its_own.limit_points_at_start();
        for (k, &vertex) in outer.iter().enumerate() {
            nominal[vertex] = ring_point(radius, z, k, around, phase);
        }
        Places { nominal, start: cage }
    }

    /// The places of the vertices of a disc with a hole: the rings lie on circles in equal steps of the radius from the
    /// hole to the outer circle, and the solve starts at the nominal places.
    ///
    /// # Parameters
    /// - `net`: the net of the disc, made for `shape.around` and `shape.rings` without a middle.
    /// - `shape`: the radius, the rings, the height, the faces around and the phase.
    /// - `hole`: the radius of the hole.
    fn of_hole(net: &DiscNet, shape: &DiscShape, hole: f64) -> Places {
        let DiscShape {
            radius,
            rings,
            z,
            around,
            phase,
            ..
        } = *shape;
        let mut nominal = vec![Vec3::ZERO; net.vertices];
        for (ring, vertices) in net.rings.iter().enumerate() {
            let t = ring as f64 / rings as f64;
            for (k, &vertex) in vertices.iter().enumerate() {
                nominal[vertex] = ring_point(hole + (radius - hole) * t, z, k, around, phase);
            }
        }
        Places {
            start: nominal.clone(),
            nominal,
        }
    }
}

/// Adds the vertices and faces of a disc in a plane: rings of quads around a middle of quads, or around a hole, the outer
/// ring being a ring that is given or made.
///
/// ```text
///   o-----o-----o       Disc of 8 faces around, one ring: a grid of 2 × 2 faces (+) in the middle, the circle (o) drawn as
///   |\    |    /|       a square. Every vertex of the outline of the grid is joined to the vertex of the circle that
///   | +---+---+ |       has its place in the ring; the four corners of the grid have valence 3 (two sides of the grid and
///   o-+---+---+-o       one edge to the circle), every other vertex inside the disc valence 4. A disc of 6 faces around
///   | +---+---+ |       has a grid of 1 × 2 faces, one of 12 faces around a grid of 3 × 3.
///   |/    |    \|
///   o-----o-----o
/// ```
///
/// The middle is that of [`Centre::of`]: a grid of p × q faces with p + q = ⌊around / 2⌋, so that its outline has the
/// vertices of the circle, or one fewer for odd `around`, where the first ring has a triangle on the one edge of the
/// circle left over, with a vertex of the outline as its apex (valence 5, or 4 at a corner of a square grid); a ring of 3
/// faces has a triangle for its middle. Without a hole the vertices have the places of the barycentric embedding of the
/// net with the outer ring on the circle ([`Places::of_centre`]); with a hole the rings run between the circle of the hole
/// and the outer circle in equal steps of the radius.
///
/// # Parameters
/// - `blueprint`: where the vertices and faces go.
/// - `shape`: the radius, the hole, the rings, the height, the facing, the faces around and the phase.
/// - `rim`: the vertices of the outer ring if they exist (the rim of a tube), in the order of the ring; the disc then
///   makes no vertices for its outer ring but uses these.
/// - `lift`: where each nominal place of a new vertex goes from the plane of the disc: the identity for a flat disc, a
///   rigid motion for a disc at the end of a pipe, the map onto a hemisphere for a round cap.
///
/// # Returns
/// The vertices of the outer ring, in the order of the ring.
///
/// # Preconditions
/// `shape.around` is at least [`FACES_AROUND_MIN`], and without a hole `shape.phase` is [`centre_phase`]; a hole is
/// smaller than the radius; a rim has `shape.around` vertices at the nominal places of the outer ring.
///
/// # Cost
/// The embedding of the net (a system with a row per vertex, solved by the method of conjugate gradients) and the layout
/// of the net on its own, for the limit points of the cage.
pub(crate) fn add_disc(
    blueprint: &mut Blueprint,
    shape: &DiscShape,
    rim: Option<&[usize]>,
    lift: &dyn Fn(Vec3) -> Vec3,
) -> Vec<usize> {
    let DiscShape {
        hole,
        rings,
        facing,
        around,
        ..
    } = *shape;
    let (net, places) = match hole {
        Some(hole) => {
            let net = DiscNet::new(around, rings, None);
            let places = Places::of_hole(&net, shape, hole);
            (net, places)
        }
        None => {
            let net = DiscNet::new(around, rings, Some(Centre::of(around)));
            let places = Places::of_centre(&net, shape);
            (net, places)
        }
    };
    // The vertices go into the blueprint in the order of the numbers of the net, those of a given rim left out.
    let rim_from = net.vertices - around;
    let ids: Vec<usize> = (0..net.vertices)
        .map(|vertex| match rim {
            Some(rim) if vertex >= rim_from => rim[vertex - rim_from],
            _ => blueprint.vertex_from(lift(places.nominal[vertex]), lift(places.start[vertex])),
        })
        .collect();
    for face in &net.faces {
        let mut corners: Vec<usize> = face.iter().map(|&vertex| ids[vertex]).collect();
        if facing == Facing::Down {
            corners.reverse();
        }
        blueprint.face(&corners);
    }
    ids[rim_from..].to_vec()
}

/// What a row of a tube is: its radius and its height.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct Row {
    /// The radius of the circle of the row; 0 for a tip.
    pub(crate) radius: f64,
    /// The height of its plane.
    pub(crate) z: f64,
}

/// Adds a tube of quads through rows of rings, or of one vertex where a row has the radius 0: the rows are joined by
/// quads, and by triangles to a tip, which is made a corner. The faces face outward.
///
/// # Parameters
/// - `blueprint`: where the vertices and faces go.
/// - `rows`: the rows from the first to the last; at least two, and not both of the ends of a row of radius 0.
/// - `around`: the number of vertices of a ring.
/// - `phase`: the phase of the rings ([`ring_point`]).
///
/// # Returns
/// The vertices of every row, in the order of its ring; a tip is a row of one vertex.
pub(crate) fn add_tube(blueprint: &mut Blueprint, rows: &[Row], around: usize, phase: f64) -> Vec<Vec<usize>> {
    let made: Vec<Vec<usize>> = rows
        .iter()
        .map(|row| {
            if classify(row.radius, LINEAR_RESOLUTION) == Comparison::Within {
                let tip = blueprint.vertex(Vec3::new(0.0, 0.0, row.z));
                blueprint.corner(tip);
                vec![tip]
            } else {
                add_ring(blueprint, row.radius, row.z, around, phase)
            }
        })
        .collect();
    for pair in made.windows(2) {
        let (low, high) = (&pair[0], &pair[1]);
        for k in 0..around {
            let next = (k + 1) % around;
            match (low.len(), high.len()) {
                (1, _) => blueprint.face(&[low[0], high[next], high[k]]),
                (_, 1) => blueprint.face(&[low[k], low[next], high[0]]),
                _ => blueprint.face(&[low[k], low[next], high[next], high[k]]),
            }
        }
    }
    made
}

/// The caps of a tube that exist: a cap on an end whose row is a tip is left out, since the tip closes that end.
///
/// # Parameters
/// - `rows`: the rows of the tube, from the base up; at least two.
/// - `caps`: the ends that are asked to be closed.
pub(crate) fn effective_caps(rows: &[Row], caps: Caps) -> Caps {
    let open = |row: &Row| classify(row.radius, LINEAR_RESOLUTION) != Comparison::Within;
    Caps {
        bottom: caps.bottom && open(&rows[0]),
        top: caps.top && open(&rows[rows.len() - 1]),
    }
}

/// Adds a tube through rows with a disc of quads on the ends that are capped, joined to the tube along a rim of
/// creases.
///
/// # Parameters
/// - `blueprint`: where the vertices and faces go.
/// - `rows`: the rows of the tube, from the base up ([`add_tube`]).
/// - `around`: the number of faces around.
/// - `caps`: the ends to close; a cap on a tip is left out.
/// - `cap_rings`: the number of rings of quads of a cap.
///
/// # Preconditions
/// `around` is at least [`FACES_AROUND_MIN`]; `cap_rings` is at least 1 and the tube has a row of nonzero radius.
pub(crate) fn add_capped_tube(blueprint: &mut Blueprint, rows: &[Row], around: usize, caps: Caps, cap_rings: usize) {
    let caps = effective_caps(rows, caps);
    let phase = if caps.bottom || caps.top {
        centre_phase(around)
    } else {
        0.0
    };
    let made = add_tube(blueprint, rows, around, phase);
    let ends = [(caps.bottom, 0, Facing::Down), (caps.top, rows.len() - 1, Facing::Up)];
    for (capped, at, facing) in ends {
        if !capped {
            continue;
        }
        let rim = &made[at];
        let shape = DiscShape {
            radius: rows[at].radius,
            hole: None,
            rings: cap_rings,
            z: rows[at].z,
            facing,
            around,
            phase,
        };
        add_disc(blueprint, &shape, Some(rim), &|p| p);
        for k in 0..around {
            blueprint.crease(rim[k], rim[(k + 1) % around]);
        }
    }
}
