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
//! **What holds exactly and what approximately.** Exactly, to within the linear resolution of the solve: the limit point of
//! every vertex lies on the nominal shape, a corner at its place, a ring on its circle. Approximately: between the limit
//! points the surface is what the rules of the surface make of the cage. A boundary or crease curve through the limit
//! points of a ring of m vertices is a cubic spline, which lies inside the circle at the middle of a span by
//! R (1 − (cos(3α/2) + 23 cos(α/2)) · 6 / (24 (4 + 2 cos α))) for α = 2π / m; the inside of a sphere, a torus, a cone tip
//! deviates by amounts that grow with the size of a face against the curvature, and the tests measure them for the counts
//! they use.

use std::collections::BTreeMap;
use std::f64::consts::TAU;

use pm_errors::{Bug, BugKind};
use pm_geometry::Frame;
use pm_numerics::{Box3, Comparison, LINEAR_RESOLUTION, Vec3, classify, cos, sin, sqrt};
use pm_trace::Module;

use crate::builder::CageBuilder;
use crate::cage::{Cage, Elements};
use crate::error::{CageError, Parameter};
use crate::ids::VertexIndex;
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

/// How far the corners of the centre grid of a disc lie from its centre, as a fraction of the radius of the disc: the
/// grid of quads in the middle then spans about a third of the diameter along its sides and the rings of quads between
/// it and the circle keep a width of the same order as the grid cells. A shape parameter of the layout, not a tolerance.
const CENTRE_GRID_REACH: f64 = 0.5;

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
        let scratch = builder.finish().cage;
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
            .solve_limit_points(&scratch.positions(), &unknowns, &self.nominal)
            .map_err(failed)?;
        Ok(unknowns.iter().map(|vertex| solution.positions[vertex.at()]).collect())
    }

    /// Adds the shape to a cage as a component of its own, placed in a frame, with its limit points at the nominal places.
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

/// The number of faces around an axis, checked: [`FACES_AROUND_MIN`] to [`FACES_PER_DIRECTION_MAX`], and even where a
/// disc of quads with a grid in the middle is made.
///
/// # Errors
/// [`CageError::CountOutOfRange`] with [`Parameter::FacesAround`].
pub(crate) fn faces_around(value: u32, grid_in_the_middle: bool) -> Result<usize, CageError> {
    let around = count_between(value, Parameter::FacesAround, FACES_AROUND_MIN, FACES_PER_DIRECTION_MAX)?;
    if grid_in_the_middle && !around.is_multiple_of(2) {
        return Err(CageError::CountOutOfRange(Parameter::FacesAround));
    }
    Ok(around)
}

/// The number of rings of a disc, checked: 1 to [`FACES_PER_DIRECTION_MAX`].
///
/// # Errors
/// [`CageError::CountOutOfRange`] with [`Parameter::Rings`].
pub(crate) fn rings(value: u32) -> Result<usize, CageError> {
    count_between(value, Parameter::Rings, 1, FACES_PER_DIRECTION_MAX)
}

/// The sides of the grid in the middle of a disc of `around` faces around: a grid of p × q faces has 2 (p + q) vertices
/// on its outline, one for each face around, and the sides differ by at most one, so p = ⌊around / 4⌋ and q the rest.
///
/// # Preconditions
/// `around` is even and at least 4.
pub(crate) fn grid_sides(around: usize) -> [usize; 2] {
    assert!(
        around >= 4 && around.is_multiple_of(2),
        "a grid in the middle has a rectangle of faces"
    );
    let p = around / 4;
    [p, around / 2 - p]
}

/// The phase of the ring of a disc with a grid in the middle: its vertex 0 lies half the faces of the short side of the
/// grid before the x axis, so that the disc is symmetric about the x axis.
///
/// # Parameters
/// - `around`: the number of faces around the disc, even and at least 4.
pub(crate) fn grid_phase(around: usize) -> f64 {
    let [_, q] = grid_sides(around);
    -(q as f64) / 2.0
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

/// What the rings of a disc start from: the places of the outline of the grid in the middle, or the radius of the hole.
enum Middle {
    Grid(Vec<Vec3>),
    Hole(f64),
}

/// Adds the vertices and faces of a disc in a plane: rings of quads around a grid of quads in the middle, or around a hole,
/// the outer ring being a ring that is given or made.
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
/// The grid has p × q faces with p + q = around / 2, so that its outline has `around` vertices, and the sides differ by at
/// most one (p = ⌊around / 4⌋). The vertices of the rings lie in equal steps between the outline of the grid (the vertices
/// in equal steps along a rectangle whose corners are [`CENTRE_GRID_REACH`] of the radius from the centre) and the circle
/// (equal angles), a vertex of the outline being paired with the vertex of the circle of the same place in the ring.
/// With a hole the rings run between the circle of the hole and the outer circle in equal steps of the radius.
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
/// Without a hole `shape.around` is even and at least 4 and `shape.phase` is [`grid_phase`]; a hole is smaller than the
/// radius; a rim has `shape.around` vertices at the nominal places of the outer ring.
pub(crate) fn add_disc(
    blueprint: &mut Blueprint,
    shape: &DiscShape,
    rim: Option<&[usize]>,
    lift: &dyn Fn(Vec3) -> Vec3,
) -> Vec<usize> {
    let DiscShape {
        radius,
        hole,
        rings,
        z,
        facing,
        around,
        phase,
    } = *shape;
    let circle = |k: usize, r: f64| ring_point(r, z, k, around, phase);
    let mut quads: Vec<[usize; 4]> = Vec::new();
    // The innermost ring: the outline of the grid with the places it has in the plane, or the circle of the hole.
    let (mut previous, middle): (Vec<usize>, Middle) = match hole {
        Some(hole) => (
            (0..around).map(|k| blueprint.vertex(lift(circle(k, hole)))).collect(),
            Middle::Hole(hole),
        ),
        None => {
            let [p, q] = grid_sides(around);
            let step = 2.0 * CENTRE_GRID_REACH * radius / sqrt((p * p + q * q) as f64);
            let place = |a: usize, b: usize| {
                Vec3::new(
                    (a as f64 - p as f64 / 2.0) * step,
                    (b as f64 - q as f64 / 2.0) * step,
                    z,
                )
            };
            // The outline counter-clockwise from the lower right corner, so that its vertices are in the order of the
            // circle; then the vertices inside.
            let mut order: Vec<(usize, usize)> = Vec::with_capacity(around);
            order.extend((0..=q).map(|b| (p, b)));
            order.extend((0..p).rev().map(|a| (a, q)));
            order.extend((0..q).rev().map(|b| (0, b)));
            order.extend((1..p).map(|a| (a, 0)));
            let mut lattice = vec![usize::MAX; (p + 1) * (q + 1)];
            for &(a, b) in &order {
                lattice[a * (q + 1) + b] = blueprint.vertex(lift(place(a, b)));
            }
            for a in 1..p {
                for b in 1..q {
                    lattice[a * (q + 1) + b] = blueprint.vertex(lift(place(a, b)));
                }
            }
            for a in 0..p {
                for b in 0..q {
                    quads.push([(a, b), (a + 1, b), (a + 1, b + 1), (a, b + 1)].map(|(i, j)| lattice[i * (q + 1) + j]));
                }
            }
            let ring = order.iter().map(|&(a, b)| lattice[a * (q + 1) + b]).collect();
            (ring, Middle::Grid(order.iter().map(|&(a, b)| place(a, b)).collect()))
        }
    };
    let mut outer = previous.clone();
    for ring in 1..=rings {
        let t = ring as f64 / rings as f64;
        outer = match (ring == rings, rim) {
            (true, Some(rim)) => rim.to_vec(),
            _ => (0..around)
                .map(|k| {
                    let at = match &middle {
                        Middle::Grid(points) => points[k] + (circle(k, radius) - points[k]) * t,
                        Middle::Hole(hole) => circle(k, hole + (radius - hole) * t),
                    };
                    blueprint.vertex(lift(at))
                })
                .collect(),
        };
        for k in 0..around {
            let next = (k + 1) % around;
            quads.push([previous[k], outer[k], outer[next], previous[next]]);
        }
        previous = outer.clone();
    }
    for mut quad in quads {
        if facing == Facing::Down {
            quad.reverse();
        }
        blueprint.face(&quad);
    }
    outer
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
/// `around` is even if an end is capped; `cap_rings` is at least 1 and the tube has a row of nonzero radius.
pub(crate) fn add_capped_tube(blueprint: &mut Blueprint, rows: &[Row], around: usize, caps: Caps, cap_rings: usize) {
    let caps = effective_caps(rows, caps);
    let phase = if caps.bottom || caps.top {
        grid_phase(around)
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
