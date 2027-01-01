//! Handles: world and ID together for the duration of an expression, so that not every function takes world and ID
//! separately. Only IDs are stored, never handles.
//!
//! A reading handle stores no data of its object and looks it up at every access. A writing handle is exclusive:
//! while it lives there is no other handle on the world, which the borrow checker enforces, so no handle outlives a
//! change of the world. The handles of the topology answer combinatorial questions (following references, reading
//! `direction`); what evaluates geometry in the orientation of a lane or a face are extensions of the same handles in
//! the layers above.
//!
//! There is a writing handle for every kind of object that has a setter. Shells and loops have none (they change only
//! through the methods of the world), so they have no writing handle.

use std::collections::{BTreeMap, BTreeSet};

use pm_geometry::{Curve, CurveEval, PCurve, PCurveEval, Surface, SurfaceEval};
use pm_naming::Name;
use pm_numerics::{
    Box2, Box3, Comparison, DisjointSets, LINEAR_RESOLUTION, MIN_FEATURE_FACTOR, Vec2, Vec3, compare_with_tolerance,
    larger_tolerance, largest_tolerance, same_parameter,
};

use crate::check::euler_terms;
use crate::ids::{BodyId, EdgeId, FaceId, LaneId, LoopId, ShellId, VertexId};
use crate::objects::{
    BlendKind, BlendSide, Body, BodyKind, Closedness, Direction, Edge, Face, Facing, Lane, Loop, Shell, Vertex,
};
use crate::spec::{LanePos, LaneSpec, LoopSpec};
use crate::world::{World, local_invariant, local_tol, raises};

/// Why a shell has no genus ([`ShellRef::genus_by`]).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum GenusError {
    /// The Euler–Poincaré formula yields no genus G ≥ 0: its left side V − E + Σ_f (2 − L_f − 2 g_f).
    Characteristic(i64),
    /// The decision whether this loop of winding (0, 0) bounds its face from outside was left open.
    UndecidedLoop(LoopId),
}

/// How much of the patch of its NURBS surface, the rectangle of the knots, a face covers ([`FaceRef::patch_cover`]).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum PatchCover {
    /// The whole patch: the boundary of the face is that of the patch.
    Whole,
    /// A part of the patch, trimmed by its loops.
    Trimmed,
    /// The face reaches beyond the patch, onto the extension of the surface.
    Beyond,
}

/// Reading handle of a body.
#[derive(Clone, Copy, Debug)]
pub struct BodyRef<'w> {
    world: &'w World,
    id: BodyId,
}

impl<'w> BodyRef<'w> {
    pub(crate) fn new(world: &'w World, id: BodyId) -> BodyRef<'w> {
        BodyRef { world, id }
    }

    /// The world.
    pub fn world(self) -> &'w World {
        self.world
    }

    /// The ID.
    pub fn id(self) -> BodyId {
        self.id
    }

    /// The object.
    pub fn data(self) -> &'w Body {
        self.world.bodies.get(self.id)
    }

    /// Solid or sheet.
    pub fn kind(self) -> BodyKind {
        self.data().kind
    }

    /// The name.
    pub fn name(self) -> &'w Name {
        &self.data().name
    }

    /// The shells, the outer first.
    pub fn shells(self) -> impl Iterator<Item = ShellRef<'w>> + 'w {
        let world = self.world;
        self.data().shells.iter().map(move |s| ShellRef::new(world, s))
    }

    /// The outer shell, empty for a body without shells (an intermediate state of an operation).
    pub fn outer_shell(self) -> Option<ShellRef<'w>> {
        self.shells().next()
    }

    /// Trimmed parameter domains of the Shells, one per local chart. For connected model Faces
    /// see [`BodyRef::model_faces`]. The domains are in the order of their IDs: one pass over all faces of the world, because
    /// a shell stores no list of its faces. For many bodies at once [`World::faces_of_bodies`].
    ///
    /// # Cost
    /// O(faces of the world · shells of the body).
    pub fn faces(self) -> impl Iterator<Item = FaceRef<'w>> + 'w {
        let world = self.world;
        let shells = &self.data().shells;
        world
            .faces
            .iter()
            .filter(move |(_, f)| shells.contains(f.shell))
            .map(move |(id, _)| FaceRef::new(world, id))
    }

    /// The edges of the faces of the body, each once, in the order of their IDs.
    ///
    /// # Cost
    /// As [`BodyRef::faces`], plus O(lanes · log edges) and a set of the edges.
    pub fn edges(self) -> impl Iterator<Item = EdgeRef<'w>> + 'w {
        let world = self.world;
        let ids: BTreeSet<EdgeId> = self.faces().flat_map(|f| f.edges().map(|e| e.id())).collect();
        ids.into_iter().map(move |e| world.edge(e))
    }

    /// The faces of the body by their names ([`FacesByName`]): e.g. the faces the record of a blend names as the faces
    /// of its edge ([`crate::BlendEdge`]).
    ///
    /// # Cost
    /// As [`BodyRef::faces`], plus O(faces · log faces) name comparisons to sort them.
    ///
    /// # Examples
    /// ```
    /// use pm_naming::{Name, Token};
    /// use pm_topology::{BodyKind, World};
    ///
    /// let mut world = World::new();
    /// let body = world.add_body(BodyKind::Solid, Name::numbered(None, Token::Body, 1));
    /// let named = world.body(body).faces_by_name();
    /// assert_eq!(named.named(&Name::numbered(None, Token::Side, 1)), &[]);
    /// ```
    pub fn faces_by_name(self) -> FacesByName<'w> {
        let mut faces: Vec<(&'w Name, FaceId)> = self.faces().map(|f| (f.name(), f.id())).collect();
        faces.sort_unstable();
        FacesByName {
            names: faces.iter().map(|&(name, _)| name).collect(),
            faces: faces.into_iter().map(|(_, face)| face).collect(),
        }
    }

    /// The vertices of the edges of the body, each once, in the order of their IDs.
    ///
    /// # Cost
    /// As [`BodyRef::edges`], plus a set of the vertices.
    pub fn vertices(self) -> impl Iterator<Item = VertexRef<'w>> + 'w {
        let world = self.world;
        let ids: BTreeSet<VertexId> = self.edges().flat_map(|e| e.vertices().map(|v| v.id())).collect();
        ids.into_iter().map(move |v| world.vertex(v))
    }

    /// The largest tolerance of an edge or a vertex of the body, at least the linear resolution: how far a point of
    /// its edges and vertices may lie from its exact place, e.g. what a file of the body states as its uncertainty or
    /// adds to the deviation of a mesh of it. [`EdgeRef::largest_tolerance`] over its edges, which holds their vertices.
    ///
    /// # Cost
    /// As [`BodyRef::edges`].
    pub fn largest_tolerance(self) -> f64 {
        largest_tolerance(self.edges().map(|e| e.largest_tolerance()))
    }
}

/// The faces of a body by their names, to find the faces of a name ([`BodyRef::faces_by_name`]). A name may stand for
/// several faces (the pieces of a face that an operation split).
///
/// Invariant: `names` and `faces` have one entry per face of the body, the face and its name at the same place, in the
/// order of the names and of the IDs under one name. Established by [`BodyRef::faces_by_name`].
///
/// # Cost
/// A reference and an ID per face.
#[derive(Clone, Debug)]
pub struct FacesByName<'w> {
    names: Vec<&'w Name>,
    faces: Vec<FaceId>,
}

impl FacesByName<'_> {
    /// The faces of the name `name`, in the order of their IDs; empty where no face has it.
    ///
    /// # Cost
    /// O(log faces) name comparisons.
    pub fn named(&self, name: &Name) -> &[FaceId] {
        let start = self.names.partition_point(|&n| n < name);
        let end = self.names.partition_point(|&n| n <= name);
        &self.faces[start..end]
    }
}

/// Reading handle of a shell.
#[derive(Clone, Copy, Debug)]
pub struct ShellRef<'w> {
    world: &'w World,
    id: ShellId,
}

impl Closedness {
    /// `Closed` if every edge of `faces` has exactly two lanes, otherwise `Open`: the closedness of a shell from its
    /// faces, or of all shells of a body together (closed exactly if each of them is) from the faces of the body.
    ///
    /// # Cost
    /// O(lanes of `faces`).
    pub fn of_faces<'w>(faces: impl IntoIterator<Item = FaceRef<'w>>) -> Closedness {
        let open = faces
            .into_iter()
            .flat_map(|f| f.lanes())
            .any(|l| l.edge().data().lane_count() != 2);
        if open { Closedness::Open } else { Closedness::Closed }
    }
}

impl<'w> ShellRef<'w> {
    pub(crate) fn new(world: &'w World, id: ShellId) -> ShellRef<'w> {
        ShellRef { world, id }
    }

    /// The world.
    pub fn world(self) -> &'w World {
        self.world
    }

    /// The ID.
    pub fn id(self) -> ShellId {
        self.id
    }

    /// The object.
    pub fn data(self) -> &'w Shell {
        self.world.shells.get(self.id)
    }

    /// The body.
    pub fn body(self) -> BodyRef<'w> {
        BodyRef::new(self.world, self.data().body)
    }

    /// All faces with `face.shell` = this shell, in the order of their IDs: a pass over all faces of the world.
    ///
    /// # Cost
    /// O(faces of the world), about 147 µs at 20,000 faces.
    pub fn faces(self) -> impl Iterator<Item = FaceRef<'w>> + 'w {
        let (world, id) = (self.world, self.id);
        world
            .faces
            .iter()
            .filter(move |(_, f)| f.shell == id)
            .map(move |(face, _)| FaceRef::new(world, face))
    }

    /// Closed if every edge of the faces of the shell has exactly two lanes, otherwise open. Computed, not stored.
    ///
    /// # Cost
    /// O(faces of the world + lanes of the shell).
    pub fn closedness(self) -> Closedness {
        Closedness::of_faces(self.faces())
    }

    /// The genus G of the shell from the Euler–Poincaré formula V − E + Σ_f (2 − L_f − 2 g_f) = 2 − 2 G − B, with the
    /// genus g_f of every face from the windings of its loops: 1 on a surface periodic in both directions whose loops
    /// all have winding (0, 0) and are all holes, otherwise 0. A loop of winding (0, 0) that is no hole bounds the
    /// face from outside: the face is the disc inside it (e.g. a piece of a torus between four edges), not the torus
    /// around it. E counts edges with vertices only (ring edges contribute nothing), B the boundaries (closed chains
    /// of edges with one lane). Not stored, like `closedness`.
    ///
    /// Whether a loop of winding (0, 0) bounds its face from outside is a question of the geometry of its curves in
    /// the parameter plane, which the topology does not decide (it decides nothing with a tolerance): it asks
    /// `bounds_from_outside`, the decision of the layer that evaluates the curves, for each such loop of a face on a
    /// surface periodic in both directions, and for no other loop. An empty answer, where that layer cannot decide,
    /// becomes [`GenusError::UndecidedLoop`].
    ///
    /// # Errors
    /// [`GenusError::UndecidedLoop`] for the first loop `bounds_from_outside` leaves undecided;
    /// [`GenusError::Characteristic`] with the left side of the formula if it yields no G ≥ 0.
    ///
    /// # Cost
    /// O(faces of the world + lanes of the shell); reads the ends of the curves in the parameter plane, and calls
    /// `bounds_from_outside` once per loop of winding (0, 0) on a surface periodic in both directions, until the first
    /// that bounds its face from outside.
    pub fn genus_by(self, bounds_from_outside: impl FnMut(LoopRef<'w>) -> Option<bool>) -> Result<usize, GenusError> {
        let terms = euler_terms(self);
        let left = terms.vertices - terms.edges + terms.face_term - 2 * handles_of(self.faces(), bounds_from_outside)?;
        genus_from(left, terms.boundaries)
    }
}

/// The number of faces among `faces` whose genus is 1: on a surface periodic in both directions, with every loop of
/// winding (0, 0) and a hole, as `bounds_from_outside` decides it for each such loop ([`ShellRef::genus_by`]).
///
/// # Errors
/// [`GenusError::UndecidedLoop`] for the first loop `bounds_from_outside` leaves undecided.
fn handles_of<'w>(
    faces: impl Iterator<Item = FaceRef<'w>>,
    mut bounds_from_outside: impl FnMut(LoopRef<'w>) -> Option<bool>,
) -> Result<i64, GenusError> {
    let mut handles = 0;
    for face in faces {
        if !face.surface().is_doubly_periodic() || face.loops().any(|l| l.winding() != (0, 0)) {
            continue;
        }
        let mut all_holes = true;
        for l in face.loops() {
            match bounds_from_outside(l) {
                Some(true) => {
                    all_holes = false;
                    break;
                }
                Some(false) => {}
                None => return Err(GenusError::UndecidedLoop(l.id())),
            }
        }
        if all_holes {
            handles += 1;
        }
    }
    Ok(handles)
}

/// The genus G from the left side of the Euler–Poincaré formula V − E + Σ_f (2 − L_f − 2 g_f) = 2 − 2 G − B and the
/// boundaries B.
///
/// # Errors
/// [`GenusError::Characteristic`] with the left side if it yields no G ≥ 0.
fn genus_from(left: i64, boundaries: i64) -> Result<usize, GenusError> {
    let twice = 2 - boundaries - left;
    if twice < 0 || twice % 2 != 0 {
        return Err(GenusError::Characteristic(left));
    }
    Ok((twice / 2) as usize)
}

impl World {
    /// The genus G and the number of boundaries B of the surface that the faces `faces` form glued along the edges
    /// for which `joined` holds and both lanes of which lie on faces of the set: every other edge of the faces is a
    /// boundary, on each side of it where both its lanes lie on faces of the set, and a vertex is as many points of
    /// that surface as the corners of the faces at it fall into when only the glued edges connect them. By the
    /// Euler–Poincaré formula, as [`ShellRef::genus_by`] counts it for a shell, with the genus of each face from its
    /// loops (`bounds_from_outside`). E.g. the Faces of a sketch joined only along their smooth Edges: a sharp Edge
    /// between two of them cuts the surface there.
    ///
    /// # Preconditions
    /// `faces` are distinct faces of the world, connected through the glued edges: the formula holds for one surface.
    ///
    /// # Errors
    /// As [`ShellRef::genus_by`].
    ///
    /// # Cost
    /// O(lanes of the faces · log), with ordered maps; `bounds_from_outside` as for [`ShellRef::genus_by`].
    pub fn genus_of_faces<'w>(
        &'w self,
        faces: &[FaceId],
        joined: impl Fn(EdgeId) -> bool,
        bounds_from_outside: impl FnMut(LoopRef<'w>) -> Option<bool>,
    ) -> Result<(usize, usize), GenusError> {
        let in_set: BTreeSet<FaceId> = faces.iter().copied().collect();
        let lanes: Vec<LaneRef<'w>> = faces.iter().flat_map(|&f| self.face(f).lanes()).collect();
        // The corners: a lane of a face that ends at a vertex stands for the corner between it and the next lane.
        let corner_of: BTreeMap<LaneId, usize> = lanes
            .iter()
            .filter(|l| l.end_vertex().is_some())
            .enumerate()
            .map(|(k, l)| (l.id(), k))
            .collect();
        let corner_at = |lane: LaneRef<'w>, v: VertexId| -> usize {
            let at_end = lane.end_vertex().map(|e| e.id()) == Some(v);
            let id = if at_end { lane.id() } else { lane.previous().id() };
            *corner_of
                .get(&id)
                .expect("a lane of an edge with vertices has corners at both of its ends")
        };
        let mut corners = DisjointSets::new(corner_of.len());
        let mut edges = 0;
        let mut rings = 0;
        let mut boundary: Vec<LaneRef<'w>> = Vec::new();
        let mut glued_seen: BTreeSet<EdgeId> = BTreeSet::new();
        for &lane in &lanes {
            let edge = lane.edge();
            let vertices: Vec<VertexId> = edge.data().vertices().collect();
            let glued =
                joined(edge.id()) && edge.lanes().count() == 2 && edge.lanes().all(|l| in_set.contains(&l.face().id()));
            if glued {
                if glued_seen.insert(edge.id()) && !vertices.is_empty() {
                    edges += 1;
                    let partner = lane.partner().expect("an edge with two lanes");
                    for &v in &vertices {
                        corners.union(corner_at(lane, v), corner_at(partner, v));
                    }
                }
            } else if vertices.is_empty() {
                rings += 1;
            } else {
                edges += 1;
                boundary.push(lane);
            }
        }
        let vertices = (0..corner_of.len()).filter(|&k| corners.find(k) == k).count() as i64;
        // The boundaries: the chains of boundary lanes joined where they meet at one point of the surface, and every
        // ring that is a boundary.
        let mut chains = DisjointSets::new(boundary.len());
        let mut at_point: BTreeMap<usize, usize> = BTreeMap::new();
        for (k, &lane) in boundary.iter().enumerate() {
            for v in lane.edge().data().vertices() {
                match at_point.entry(corners.find(corner_at(lane, v))) {
                    std::collections::btree_map::Entry::Occupied(at) => chains.union(k, *at.get()),
                    std::collections::btree_map::Entry::Vacant(at) => {
                        at.insert(k);
                    }
                }
            }
        }
        let boundaries = (0..boundary.len()).filter(|&k| chains.find(k) == k).count() as i64 + rings;
        let face_term: i64 = faces.iter().map(|&f| 2 - self.face(f).loops().count() as i64).sum();
        let handles = handles_of(faces.iter().map(|&f| self.face(f)), bounds_from_outside)?;
        let left = vertices - edges + face_term - 2 * handles;
        Ok((genus_from(left, boundaries)?, boundaries as usize))
    }
}

/// Reading handle of a face.
#[derive(Clone, Copy, Debug)]
pub struct FaceRef<'w> {
    world: &'w World,
    id: FaceId,
}

impl<'w> FaceRef<'w> {
    pub(crate) fn new(world: &'w World, id: FaceId) -> FaceRef<'w> {
        FaceRef { world, id }
    }

    /// The world.
    pub fn world(self) -> &'w World {
        self.world
    }

    /// The ID.
    pub fn id(self) -> FaceId {
        self.id
    }

    /// The object.
    pub fn data(self) -> &'w Face {
        self.world.faces.get(self.id)
    }

    /// The shell.
    pub fn shell(self) -> ShellRef<'w> {
        ShellRef::new(self.world, self.data().shell)
    }

    /// The body of the shell.
    pub fn body(self) -> BodyRef<'w> {
        self.shell().body()
    }

    /// The loops, without order.
    pub fn loops(self) -> impl Iterator<Item = LoopRef<'w>> + 'w {
        let world = self.world;
        self.data().loops.iter().map(move |l| LoopRef::new(world, l))
    }

    /// The lanes of all loops, loop by loop in the direction of travel.
    pub fn lanes(self) -> impl Iterator<Item = LaneRef<'w>> + 'w {
        self.loops().flat_map(LoopRef::lanes)
    }

    /// The edges of the lanes, lane by lane: one per lane, so a seam comes twice (unlike [`BodyRef::edges`], which
    /// names every edge once).
    ///
    /// # Cost
    /// O(lanes), no allocation.
    pub fn edges(self) -> impl Iterator<Item = EdgeRef<'w>> + 'w {
        self.lanes().map(LaneRef::edge)
    }

    /// The surface.
    pub fn surface(self) -> &'w Surface {
        &self.data().surface
    }

    /// Whether the normal of the surface points out of the material.
    pub fn facing(self) -> Facing {
        self.data().facing
    }

    /// The name.
    pub fn name(self) -> &'w Name {
        &self.data().name
    }

    /// The kind of blend, empty if the face is no blend.
    pub fn blend(self) -> Option<&'w BlendKind> {
        self.data().blend.as_ref()
    }

    /// The loop at `index` in the order of the stored loops, the one [`LanePos::loop`] counts in; [`FaceRef::loops`]
    /// gives them without that order. The order holds as long as the face is not changed.
    ///
    /// # Preconditions
    /// The face has a loop at `index`.
    ///
    /// # Cost
    /// O(1).
    pub fn loop_at(self, index: usize) -> LoopRef<'w> {
        LoopRef::new(self.world, self.data().loops()[index])
    }

    /// The lane at the place `lane`: `loops[lane.loop].lanes[lane.index]` in the order of the stored loops.
    ///
    /// # Preconditions
    /// The place lies in the face (the loop and the index exist).
    ///
    /// # Cost
    /// O(1).
    pub fn lane_at(self, lane: LanePos) -> LaneRef<'w> {
        LaneRef::new(self.world, self.loop_at(lane.r#loop).data().lanes()[lane.index])
    }

    /// Whether the boundary consists of topologically disjoint simple Loops. Each Edge occurs at most
    /// once and each Vertex starts at most one Lane. Ring Edges have no Vertices.
    ///
    /// # Cost
    /// O(n log n) time and O(n) space for n Lanes.
    pub fn has_simple_boundary(self) -> bool {
        let mut starts = BTreeSet::new();
        self.lanes().all(|lane| {
            lane.partner().is_none_or(|other| other.face().id() != self.id())
                && lane.start_vertex().is_none_or(|v| starts.insert(v.id()))
        })
    }

    /// How much of the patch of its NURBS surface the face covers. It is the whole patch where every lane runs along a
    /// side of the rectangle of the knots, within the change of the parameters that covers the tolerance of its edge at
    /// its ends ([`Surface::parameter_reach`]); a periodic direction has no sides, so that the whole patch has a ring
    /// at each end of the other, and a side that is a pole has no lane. Empty for every other surface, which has no
    /// patch.
    ///
    /// # Cost
    /// O(lanes): per lane its box in the parameter plane and two evaluations of the first derivatives.
    pub fn patch_cover(self) -> Option<PatchCover> {
        let net = self.surface().spline_net()?;
        let patch = net.knot_range();
        let (period_u, period_v) = net.periods();
        let mut cover = PatchCover::Whole;
        for lane in self.lanes() {
            let covered = lane.uv_box();
            let reach = self
                .surface()
                .parameter_reach([lane.start_uv(), lane.end_uv()], lane.edge().tolerance());
            let mut on_side = false;
            for (periodic, lo, hi, first, last, reach) in [
                (
                    period_u.is_some(),
                    patch.min.x,
                    patch.max.x,
                    covered.min.x,
                    covered.max.x,
                    reach.x,
                ),
                (
                    period_v.is_some(),
                    patch.min.y,
                    patch.max.y,
                    covered.min.y,
                    covered.max.y,
                    reach.y,
                ),
            ] {
                if periodic {
                    continue;
                }
                let starts = compare_with_tolerance(first, lo, reach);
                let ends = compare_with_tolerance(last, hi, reach);
                if starts == Comparison::Less || ends == Comparison::Greater {
                    return Some(PatchCover::Beyond);
                }
                let along_start =
                    starts == Comparison::Within && compare_with_tolerance(last, lo, reach) == Comparison::Within;
                let along_end =
                    ends == Comparison::Within && compare_with_tolerance(first, hi, reach) == Comparison::Within;
                on_side |= along_start || along_end;
            }
            if !on_side {
                cover = PatchCover::Trimmed;
            }
        }
        Some(cover)
    }

    /// The largest tolerance of the edges of the face, at least the linear resolution: how far the boundary of the
    /// face may lie from its exact place, e.g. the tolerance of a question about the whole face.
    ///
    /// # Cost
    /// O(lanes of the face).
    pub fn largest_edge_tolerance(self) -> f64 {
        largest_tolerance(self.lanes().map(|l| l.edge().tolerance()))
    }
}

/// Reading handle of a loop.
#[derive(Clone, Copy, Debug)]
pub struct LoopRef<'w> {
    world: &'w World,
    id: LoopId,
}

impl<'w> LoopRef<'w> {
    pub(crate) fn new(world: &'w World, id: LoopId) -> LoopRef<'w> {
        LoopRef { world, id }
    }

    /// The world.
    pub fn world(self) -> &'w World {
        self.world
    }

    /// The ID.
    pub fn id(self) -> LoopId {
        self.id
    }

    /// The object.
    pub fn data(self) -> &'w Loop {
        self.world.loops.get(self.id)
    }

    /// The face.
    pub fn face(self) -> FaceRef<'w> {
        FaceRef::new(self.world, self.data().face)
    }

    /// The lanes in the direction of travel.
    pub fn lanes(self) -> impl Iterator<Item = LaneRef<'w>> + 'w {
        let world = self.world;
        self.data().lanes.iter().map(move |l| LaneRef::new(world, l))
    }

    /// The winding number per periodic direction of the surface: the moves of the chain of the curves in the
    /// parameter plane with its moves along the poles it runs through ([`chain_winding`]), divided by the period,
    /// rounded to an integer. 0 for a loop closed in (u, v), ±1 for the circles of a cylinder mantle, 0 in directions
    /// that are not periodic, so (0, 0) on a surface without a period at once; not stored.
    ///
    /// # Preconditions
    /// The loop is aligned ([`LoopRef::is_aligned`]); otherwise the answer is off by the periods between its lanes.
    ///
    /// # Cost
    /// O(1) on a surface without a period; otherwise two evaluations of curves in the parameter plane per lane, and at
    /// a junction whose lanes lie apart by other than whole periods the test for a pole and the derivatives of the
    /// surface at the middle of the lane before.
    pub fn winding(self) -> (i32, i32) {
        let face = self.face();
        let surface = face.surface();
        if !surface.is_periodic() {
            return (0, 0);
        }
        let lanes = self.lanes().map(|lane| ChainLane {
            pcurve: lane.pcurve(),
            range: lane.range(),
            end_tol: lane.end_vertex().map_or(LINEAR_RESOLUTION, |v| v.tolerance()),
        });
        chain_winding(surface, face.facing(), lanes)
    }

    /// True if the curves of the lanes in the parameter plane form a chain: every lane begins where the one before it
    /// ends, not whole periods away from it. On a surface without periods every loop is aligned. Every created loop
    /// is, established by whoever creates or changes it (with `align_loop` of the geometric algorithms), and
    /// [`LoopRef::winding`] reads its answer from that: from a loop whose lanes lie periods apart it reads those
    /// periods as turns. Nearest whole periods, because a lane may begin up to the tolerance of its vertex away from
    /// where the one before ends, far less than half a period.
    ///
    /// A lane that begins at a pole of the surface (within the tolerance of its vertex) may begin anywhere along the
    /// coordinate that contracts there, every value of it being the same point, e.g. the two sides of a triangle on a
    /// cone that meet at its apex, half a turn apart; but where it begins says which way the loop runs along the
    /// pole. The chain runs there the way that keeps the face on its side, by less than a period
    /// ([`Surface::pole_move`]), so that with its moves along the poles it is the boundary of the face in the
    /// parameter plane.
    ///
    /// The last lane is not compared with the first: a loop around the surface closes there by its winding, a whole
    /// period, and a loop that closes at a pole by its move along it.
    ///
    /// # Cost
    /// O(1) on a surface without periods, else two evaluations of curves in the parameter plane per lane, and at a
    /// junction whose ends lie apart by other than whole periods the test for a pole.
    pub fn is_aligned(self) -> bool {
        let face = self.face();
        let surface = face.surface();
        if !surface.is_periodic() {
            return true;
        }
        let left = face.facing() == Facing::Outward;
        let mut lanes = self.lanes();
        let Some(first) = lanes.next() else {
            return true;
        };
        let mut before = first;
        for lane in lanes {
            let (end, start) = (before.end_uv(), lane.start_uv());
            let tol = before.end_vertex().map_or(LINEAR_RESOLUTION, |v| v.tolerance());
            let (t0, t1) = before.range();
            let middle = before.pcurve().eval((t0 + t1) / 2.0);
            let chained = match surface.pole_move(end, start, middle, tol, left) {
                Some((k, step)) => same_parameter(start.component(k) - end.component(k), step),
                None => surface.turns_between(end, start) == (0, 0),
            };
            if !chained {
                return false;
            }
            before = lane;
        }
        true
    }
}

impl LaneSpec {
    /// The parameters at the start and the end of the planned lane in its direction of travel, as [`LaneRef::range`]
    /// gives them for a created one.
    ///
    /// # Preconditions
    /// The edge exists in `world`.
    pub fn range(&self, world: &World) -> (f64, f64) {
        let e = world.edge(self.edge).data();
        self.direction.ordered(e.t0, e.t1)
    }

    /// The box in the parameter plane that the planned lane covers: its curve over the range of the edge.
    ///
    /// # Preconditions
    /// The edge exists in `world`.
    pub fn uv_box(&self, world: &World) -> Box2 {
        let e = world.edge(self.edge);
        self.pcurve.bounding_box(e.t0(), e.t1())
    }

    /// The planned lane run the other way: the same edge and curve in the parameter plane, the direction switched.
    pub fn reversed(&self) -> LaneSpec {
        LaneSpec {
            edge: self.edge,
            direction: self.direction.reversed(),
            pcurve: self.pcurve.clone(),
        }
    }

    /// The lanes of a path of planned lanes run backwards: in reverse order, each reversed, the other side of the
    /// same chain.
    ///
    /// # Cost
    /// A clone of the curve of every lane.
    pub fn backwards(path: &[LaneSpec]) -> impl Iterator<Item = LaneSpec> + '_ {
        path.iter().rev().map(LaneSpec::reversed)
    }

    /// The vertex at the start of the planned lane in its direction of travel, as [`LaneRef::start_vertex`] gives it
    /// for a created one; empty on a ring edge.
    ///
    /// # Preconditions
    /// The edge exists in `world`.
    pub fn start_vertex(&self, world: &World) -> Option<VertexId> {
        world.edges.get(self.edge).vertices_along(self.direction).0
    }

    /// The vertex at the end of the planned lane in its direction of travel; empty on a ring edge.
    ///
    /// # Preconditions
    /// The edge exists in `world`.
    pub fn end_vertex(&self, world: &World) -> Option<VertexId> {
        world.edges.get(self.edge).vertices_along(self.direction).1
    }
}

impl LoopSpec {
    /// The winding number per periodic direction of `surface` of the planned loop on a face facing `facing`, as
    /// [`LoopRef::winding`] gives it for a created one ([`chain_winding`]): the sum of the moves of its lanes in the
    /// parameter plane, from the start to the end of each in the direction of travel, and of the moves along the
    /// poles it runs through. A sum of moves, because the curves of planned lanes are not yet shifted to form a chain
    /// (each may lie whole periods off), which a created loop guarantees.
    ///
    /// # Preconditions
    /// The loop has a lane; its edges and vertices exist in `world`.
    ///
    /// # Cost
    /// Two evaluations of curves in the parameter plane per lane; on a surface that can have poles, at a junction
    /// whose lanes lie apart by other than whole periods, the test for a pole and the derivatives of the surface at
    /// the middle of the lane before.
    pub fn winding(&self, world: &World, surface: &Surface, facing: Facing) -> (i32, i32) {
        assert!(!self.lanes.is_empty(), "a planned loop has a lane");
        let lanes = self.lanes.iter().map(|lane| ChainLane {
            pcurve: &lane.pcurve,
            range: lane.range(world),
            end_tol: lane
                .end_vertex(world)
                .map_or(LINEAR_RESOLUTION, |v| world.vertex(v).tolerance()),
        });
        chain_winding(surface, facing, lanes)
    }

    /// The planned loop run the other way ([`LaneSpec::backwards`]), as reversing a shell reverses its loops.
    pub fn reversed(&self) -> LoopSpec {
        LoopSpec {
            lanes: LaneSpec::backwards(&self.lanes).collect(),
        }
    }
}

/// A lane of a closed chain as [`chain_winding`] reads it.
struct ChainLane<'a> {
    /// The curve in the parameter plane.
    pcurve: &'a PCurve,
    /// Its parameters at the start and the end in the direction of travel.
    range: (f64, f64),
    /// The tolerance of the vertex at the end, within which the end lies on a pole: the linear resolution for a ring
    /// edge.
    end_tol: f64,
}

impl ChainLane<'_> {
    /// The point of the curve at the parameter `t`.
    fn at(&self, t: f64) -> Vec2 {
        self.pcurve.eval(t)
    }
}

/// The winding number per periodic direction of `surface` of the closed chain of `lanes`, the loop of a face facing
/// `facing`: the moves of the lanes in the parameter plane, from the start to the end of each in the direction of
/// travel, and at every junction (the last lane with the first too) the move along the pole it lies on with the face
/// on its side ([`Surface::pole_move`]), divided by the period and rounded; 0 in a direction that is not periodic.
/// A junction off a pole moves nothing: its lanes meet up to whole periods. Shared by created and planned loops.
///
/// # Parameters
/// - `surface`: the surface of the face, which gives the periods and the poles.
/// - `facing`: the facing of the face, which says on which side of its lanes it lies in the parameter plane.
/// - `lanes`: the lanes in the direction of travel; the last joins the first.
///
/// # Returns
/// The turns of the loop in u and in v.
///
/// # Preconditions
/// At least one lane.
///
/// # Cost
/// Two evaluations of curves in the parameter plane per lane; at a junction whose lanes lie apart by other than whole
/// periods, the test for a pole and the derivatives of the surface at the middle of the lane before.
fn chain_winding<'a>(surface: &Surface, facing: Facing, mut lanes: impl Iterator<Item = ChainLane<'a>>) -> (i32, i32) {
    let left = facing == Facing::Outward;
    let first = lanes.next().expect("a loop has a lane, kept by every method");
    let start = first.at(first.range.0);
    let mut moved = Vec2::ZERO;
    let mut before = first;
    let mut next = lanes.next();
    loop {
        let (a, b) = before.range;
        let end = before.at(b);
        moved = moved + (end - before.at(a));
        let following = next.as_ref().map_or(start, |lane| lane.at(lane.range.0));
        if let Some((k, step)) = surface.pole_move(end, following, before.at((a + b) / 2.0), before.end_tol, left) {
            moved = moved + Vec2::ZERO.with_component(k, step);
        }
        match next {
            Some(lane) => {
                before = lane;
                next = lanes.next();
            }
            None => break,
        }
    }
    surface.turns_between(Vec2::ZERO, moved)
}

/// Reading handle of a lane.
#[derive(Clone, Copy, Debug)]
pub struct LaneRef<'w> {
    world: &'w World,
    id: LaneId,
}

impl<'w> LaneRef<'w> {
    pub(crate) fn new(world: &'w World, id: LaneId) -> LaneRef<'w> {
        LaneRef { world, id }
    }

    /// The world.
    pub fn world(self) -> &'w World {
        self.world
    }

    /// The ID.
    pub fn id(self) -> LaneId {
        self.id
    }

    /// The object.
    pub fn data(self) -> &'w Lane {
        self.world.lanes.get(self.id)
    }

    /// The edge.
    pub fn edge(self) -> EdgeRef<'w> {
        EdgeRef::new(self.world, self.data().edge)
    }

    /// The loop.
    pub fn r#loop(self) -> LoopRef<'w> {
        LoopRef::new(self.world, self.data().r#loop)
    }

    /// The face of the loop.
    pub fn face(self) -> FaceRef<'w> {
        self.r#loop().face()
    }

    /// Whether the lane runs along its edge or against it.
    pub fn direction(self) -> Direction {
        self.data().direction
    }

    /// Where the lane is one of a blend face along a contact curve: the side of the blend on which the support across
    /// it lies ([`BlendSide`]); empty for every other lane.
    pub fn blend_side(self) -> Option<BlendSide> {
        self.data().blend_side
    }

    /// The edge in the parameter plane of the surface of the face.
    pub fn pcurve(self) -> &'w PCurve {
        &self.data().pcurve
    }

    /// The box in the parameter plane that the lane covers: its curve over the range of the edge. The same as
    /// [`LaneSpec::uv_box`] of the lane as a planned one.
    pub fn uv_box(self) -> Box2 {
        self.pcurve().bounding_box(self.edge().t0(), self.edge().t1())
    }

    /// The lane as a planned one: its edge, direction and curve in the parameter plane, e.g. for a region of planned
    /// loops that takes over loops of the face.
    ///
    /// # Cost
    /// One clone of the curve in the parameter plane.
    pub fn spec(self) -> LaneSpec {
        LaneSpec {
            edge: self.edge().id(),
            direction: self.direction(),
            pcurve: self.pcurve().clone(),
        }
    }

    /// The parameters of the curve at the start and the end in the direction of travel: (t0, t1) along the edge,
    /// (t1, t0) against it.
    pub fn range(self) -> (f64, f64) {
        let e = self.edge().data();
        self.direction().ordered(e.t0, e.t1)
    }

    /// The start in the parameter plane, in the direction of travel: the curve of the lane at its first parameter.
    pub fn start_uv(self) -> Vec2 {
        self.pcurve().eval(self.range().0)
    }

    /// The end in the parameter plane, in the direction of travel.
    pub fn end_uv(self) -> Vec2 {
        self.pcurve().eval(self.range().1)
    }

    /// The vertex at the start in the direction of travel: the start of the edge along it, the end against it. Empty
    /// for a ring edge.
    pub fn start_vertex(self) -> Option<VertexRef<'w>> {
        let (start, _) = self.edge().data().vertices_along(self.direction());
        start.map(|v| VertexRef::new(self.world, v))
    }

    /// The vertex at the end in the direction of travel. Empty for a ring edge.
    pub fn end_vertex(self) -> Option<VertexRef<'w>> {
        let (_, end) = self.edge().data().vertices_along(self.direction());
        end.map(|v| VertexRef::new(self.world, v))
    }

    /// The other lane of the same edge, empty at the boundary of a sheet.
    pub fn partner(self) -> Option<LaneRef<'w>> {
        let id = self.id;
        self.edge()
            .data()
            .lanes()
            .find(|&l| l != id)
            .map(|l| LaneRef::new(self.world, l))
    }

    /// The position of the lane in its loop, searched.
    ///
    /// # Cost
    /// O(length of the loop).
    pub fn position(self) -> usize {
        self.r#loop()
            .data()
            .lanes
            .position(self.id)
            .expect("a lane is listed in its loop, kept by every method")
    }

    /// The next lane in the loop; after the last the first.
    ///
    /// # Cost
    /// O(length of the loop).
    pub fn next(self) -> LaneRef<'w> {
        let lanes = &self.r#loop().data().lanes;
        let i = self.position();
        LaneRef::new(self.world, lanes.get((i + 1) % lanes.len()))
    }

    /// The previous lane in the loop; before the first the last.
    ///
    /// # Cost
    /// O(length of the loop).
    pub fn previous(self) -> LaneRef<'w> {
        let lanes = &self.r#loop().data().lanes;
        let i = self.position();
        LaneRef::new(self.world, lanes.get((i + lanes.len() - 1) % lanes.len()))
    }
}

/// Reading handle of an edge.
#[derive(Clone, Copy, Debug)]
pub struct EdgeRef<'w> {
    world: &'w World,
    id: EdgeId,
}

impl<'w> EdgeRef<'w> {
    pub(crate) fn new(world: &'w World, id: EdgeId) -> EdgeRef<'w> {
        EdgeRef { world, id }
    }

    /// The world.
    pub fn world(self) -> &'w World {
        self.world
    }

    /// The ID.
    pub fn id(self) -> EdgeId {
        self.id
    }

    /// The object.
    pub fn data(self) -> &'w Edge {
        self.world.edges.get(self.id)
    }

    /// The lanes, zero to two.
    pub fn lanes(self) -> impl Iterator<Item = LaneRef<'w>> + 'w {
        let world = self.world;
        self.data().lanes().map(move |l| LaneRef::new(world, l))
    }

    /// The faces of the lanes, lane by lane: zero to two, in the order of [`EdgeRef::lanes`]. A seam or a slit lies
    /// twice in one face and names it twice, so the faces of two edges compare as lists, not as sets.
    ///
    /// # Cost
    /// O(1), no allocation.
    pub fn faces(self) -> impl Iterator<Item = FaceRef<'w>> + 'w {
        self.lanes().map(LaneRef::face)
    }

    /// The lane of the edge in the loops of `face`, the first of the two of a seam; none if the edge does not bound
    /// the face.
    pub fn lane_in(self, face: FaceId) -> Option<LaneRef<'w>> {
        self.lanes().find(|l| l.face().id() == face)
    }

    /// The vertex at t0, empty for a ring edge.
    pub fn start(self) -> Option<VertexRef<'w>> {
        self.data().start.map(|v| VertexRef::new(self.world, v))
    }

    /// The vertex at t1, empty for a ring edge.
    pub fn end(self) -> Option<VertexRef<'w>> {
        self.data().end.map(|v| VertexRef::new(self.world, v))
    }

    /// The vertex at t0 and the one at t1, by their places: the same vertex twice for a closed curve between them, none
    /// at either for a ring.
    ///
    /// # Cost
    /// O(1).
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{Curve, Line};
    /// use pm_numerics::Vec3;
    /// use pm_topology::World;
    ///
    /// let mut world = World::new();
    /// let [from, to] = [0.0, 2.0].map(|x| world.add_vertex(Vec3::X * x, None, None));
    /// let line = Curve::Line(Line::new(Vec3::ZERO, Vec3::X));
    /// let edge = world.add_edge(line, 0.0, 2.0, Some(from), Some(to), None, None);
    /// assert_eq!(world.edge(edge).ends(), [Some(from), Some(to)]);
    /// ```
    pub fn ends(self) -> [Option<VertexId>; 2] {
        [self.data().start, self.data().end]
    }

    /// The vertices at the start and the end (see [`Edge::vertices`]): the same vertex twice for a closed curve
    /// between them, none for a ring.
    pub fn vertices(self) -> impl Iterator<Item = VertexRef<'w>> + 'w {
        let world = self.world;
        self.data().vertices().map(move |v| VertexRef::new(world, v))
    }

    /// The curve.
    pub fn curve(self) -> &'w Curve {
        &self.data().curve
    }

    /// The box in space that the edge covers: its curve over its range, without the tolerance.
    pub fn space_box(self) -> Box3 {
        self.curve().bounding_box(self.t0(), self.t1())
    }

    /// The parameter at the start.
    pub fn t0(self) -> f64 {
        self.data().t0
    }

    /// The parameter at the end.
    pub fn t1(self) -> f64 {
        self.data().t1
    }

    /// The parameter of the edge at its vertex `v` and the tangent of its curve there pointing away from the vertex
    /// along the edge (the derivative, not normalized; reversed at the end).
    ///
    /// # Preconditions
    /// `v` is a vertex of the edge; for an edge whose both ends lie at `v` the start counts.
    ///
    /// # Cost
    /// One derivative of the curve.
    pub fn leaving(self, v: VertexId) -> (f64, Vec3) {
        let at_start = self.data().start == Some(v);
        assert!(
            at_start || self.data().end == Some(v),
            "{v:?} is a vertex of the edge {:?}",
            self.id
        );
        self.leaving_end(!at_start)
    }

    /// The parameter of the edge at its end (t1) if `at_end`, at its start (t0) otherwise, and the tangent of its curve
    /// there pointing away from that end along the edge (the derivative, not normalized; reversed at the end): what
    /// [`EdgeRef::leaving`] gives at the vertex there, also for the end of an edge whose both ends lie at one vertex,
    /// and for a ring.
    ///
    /// # Cost
    /// One derivative of the curve.
    pub fn leaving_end(self, at_end: bool) -> (f64, Vec3) {
        let t = if at_end { self.t1() } else { self.t0() };
        let d = self.curve().derivative(t);
        (t, if at_end { -d } else { d })
    }

    /// The point of the curve in the middle of the range of the edge, by parameter: a point that lies on the edge
    /// away from its ends.
    ///
    /// # Cost
    /// One evaluation of the curve.
    pub fn middle(self) -> Vec3 {
        self.curve().eval((self.t0() + self.t1()) / 2.0)
    }

    /// The vertex at the end of the edge where the place `t` of its curve lies, empty for a place inside the edge or
    /// an edge without vertices. A place lies at an end if `t` is that end within the parameter resolution, or if the
    /// point of the curve at `t` coincides with the vertex there within the tolerances of the edge and the vertex
    /// together: a point of the edge against the ball of the vertex, two objects and the sum of their tolerances. A
    /// vertex at such a place would lie in the ball of the end, and a split there would leave a piece no longer than
    /// the tolerances, no edge of its own. For places that a projection, a crossing or an intersection measured.
    ///
    /// Of two ends that both hold the place, the start: a ring whose ends are one vertex, or an edge no longer than
    /// its tolerances, which a valid world does not have (its edges are at least [`MIN_FEATURE_FACTOR`] times their
    /// largest tolerance long).
    ///
    /// # Preconditions
    /// `t` is finite.
    ///
    /// # Cost
    /// One evaluation of the curve.
    pub fn vertex_at(self, t: f64) -> Option<VertexId> {
        let point = self.curve().eval(t);
        let holds = |vertex: Option<VertexRef<'w>>, end: f64| {
            vertex.filter(|v| same_parameter(t, end) || point.coincides(v.point(), self.tolerance() + v.tolerance()))
        };
        holds(self.start(), self.t0())
            .or_else(|| holds(self.end(), self.t1()))
            .map(|v| v.id())
    }

    /// The stored local tolerance; empty means the linear resolution.
    pub fn tol(self) -> Option<f64> {
        self.data().tol
    }

    /// The tolerance that applies: the local one, otherwise the linear resolution.
    pub fn tolerance(self) -> f64 {
        self.tol().unwrap_or(LINEAR_RESOLUTION)
    }

    /// The largest tolerance of the edge and its vertices, at least the linear resolution: how far the edge may lie from
    /// its exact place, ends included, e.g. the tolerance of the minimum size of the edge.
    ///
    /// # Cost
    /// O(1).
    pub fn largest_tolerance(self) -> f64 {
        larger_tolerance(self.tolerance(), self.largest_vertex_tolerance())
    }

    /// The largest tolerance of the vertices of the edge, at least the linear resolution, which a ring without vertices
    /// answers with: the tolerance with which places on the edge count as one at a vertex.
    ///
    /// # Cost
    /// O(1).
    pub fn largest_vertex_tolerance(self) -> f64 {
        largest_tolerance(self.vertices().map(|v| v.tolerance()))
    }

    /// True if the faces join tangentially along the edge.
    pub fn is_smooth(self) -> bool {
        self.data().smooth
    }

    /// True for an edge without vertices.
    pub fn is_ring(self) -> bool {
        self.data().is_ring()
    }

    /// True for a closed edge: it starts and ends at one vertex. A ring edge, which has no vertex, is not closed.
    pub fn is_closed(self) -> bool {
        let e = self.data();
        e.start.is_some() && e.start == e.end
    }

    /// True if `other` is the same edge as this one, as a copy of it is: the same curve over the same range (within the
    /// resolution of the parameter), the curves equal by value or, for NURBS curves, as maps within the sum of the
    /// tolerances of the two edges ([`Curve::equals_within`]), and both ring edges or both with ends that coincide
    /// within the sum of their tolerances, start with start. Such edges lie on each other over their whole ranges,
    /// running the same way, and nothing needs to be intersected to know it.
    ///
    /// # Cost
    /// A comparison of the curves (O(poles) for a NURBS), O(1) besides.
    pub fn is_same_edge_as(self, other: EdgeRef<'_>) -> bool {
        let ends_meet = match (self.start(), self.end(), other.start(), other.end()) {
            (None, None, None, None) => true,
            (Some(a0), Some(a1), Some(b0), Some(b1)) => [(a0, b0), (a1, b1)]
                .iter()
                .all(|(a, b)| a.point().coincides(b.point(), a.tolerance() + b.tolerance())),
            _ => false,
        };
        ends_meet
            && same_parameter(self.t0(), other.t0())
            && same_parameter(self.t1(), other.t1())
            && self
                .curve()
                .equals_within(other.curve(), self.tolerance() + other.tolerance())
    }

    /// True if the curve and the curve of every lane in the parameter plane repeat after the length of the range,
    /// t1 − t0 ([`Curve::repeats_over`], [`PCurve::repeats_over`]): then they run on beyond either end without a seam,
    /// as a ring edge must, so that it can be cut at any parameter and closed over [t, t + (t1 − t0)]
    /// ([`World::split_edge`]). False for a curve that is closed only over its range, e.g. a curve on a surface whose
    /// curve in the parameter plane is a clamped NURBS, which beyond its range runs on along the tangent of its end:
    /// its ring has a seam at t0.
    ///
    /// # Cost
    /// O(lanes): a property of the stored curves, no evaluation.
    pub fn repeats_over_range(self) -> bool {
        let length = self.t1() - self.t0();
        self.curve().repeats_over(length) && self.lanes().all(|l| l.pcurve().repeats_over(length))
    }

    /// True if the curve and the curve of every lane in the parameter plane are analytic ([`Curve::is_analytic`],
    /// [`PCurve::is_analytic`]): closed forms that go on beyond the ends of the edge as the same curves, e.g. a line
    /// with lines in the parameter planes of two planes, or a circle with lines in those of a torus and a cylinder.
    /// False where one of them is a NURBS, the data of an intersection or a fit, which beyond its knots goes on only as
    /// its extension or not at all, or a curve on a surface: what such an edge is beyond its ends is not stored with
    /// it.
    ///
    /// # Returns
    /// Whether every stored curve of the edge is analytic; for an edge without lanes, whether its curve is.
    ///
    /// # Cost
    /// O(lanes): the kinds of the stored curves, no evaluation.
    ///
    /// # Examples
    /// ```
    /// use std::sync::Arc;
    ///
    /// use pm_geometry::{Curve, Line, NurbsCurve};
    /// use pm_numerics::Vec3;
    /// use pm_topology::World;
    ///
    /// // The same segment of the x axis as a line and as data of a NURBS.
    /// let mut world = World::new();
    /// let line = world.add_edge(Curve::Line(Line::new(Vec3::ZERO, Vec3::X)), 0.0, 1.0, None, None, None, None);
    /// let data = NurbsCurve::bezier(vec![Vec3::ZERO, Vec3::X]).expect("a segment");
    /// let spline = world.add_edge(Curve::Nurbs(Arc::new(data)), 0.0, 1.0, None, None, None, None);
    /// assert!(world.edge(line).is_analytic());
    /// assert!(!world.edge(spline).is_analytic());
    /// ```
    pub fn is_analytic(self) -> bool {
        self.curve().is_analytic() && self.lanes().all(|lane| lane.pcurve().is_analytic())
    }

    /// True for a slit: an edge whose two lanes lie in the same loop at the same place of the face, which runs along
    /// one side of the edge and back along the other, as imprinting leaves a chain that ends inside a face
    /// ([`World::insert_slit`]) or that joins two loops ([`World::join_loops`]). The face lies on both sides, so the
    /// edge bounds nothing; an operation removes it with [`World::remove_slit`] before it returns.
    ///
    /// Not a slit is an edge whose two lanes lie in two different loops of the same face: a winding ring that does not
    /// separate a face on a surface periodic in both directions ([`World::cut_ring`]), e.g. a meridian of a torus. Its
    /// face meets it from two different copies of the parameter plane, and it bounds two boundaries of the face, like
    /// the seam that kernels with seam edges keep. Nor is an edge whose two lanes lie in one loop at two places
    /// ([`EdgeRef::lies_at_two_places`]): a cut that takes a corner out of a ring whose side face has both rims on one
    /// side edge joins the two loops of that face into one that runs along a piece of the edge on both rims. The face
    /// lies on one side of it at each place, and it bounds the face twice. Decided combinatorially first, by the loops
    /// of the lanes, then by their places.
    ///
    /// # Cost
    /// O(1); where both lanes lie in one loop, those of [`EdgeRef::lies_at_two_places`].
    pub fn is_slit(self) -> bool {
        let mut lanes = self.lanes();
        let (Some(a), Some(b)) = (lanes.next(), lanes.next()) else {
            return false;
        };
        a.r#loop().id() == b.r#loop().id() && !self.lies_at_two_places()
    }

    /// True if the two lanes lie in faces on the same surface at two places of it: the surface meets itself along the
    /// edge, as the side of a profile that the twist of a closed path turns onto the side of its neighbour does, whose
    /// face has both rims on one side edge. Its faces do not continue each other across the edge, they meet at the
    /// angle of the profile. Decided by the places of the lanes in the middle of the edge, within the minimum size of
    /// its tolerance ([`SurfaceEval::is_same_place`]), as the intersection tells places apart. False for an edge with
    /// one lane and for faces on different surfaces, whose parameter planes are not one.
    ///
    /// # Cost
    /// For two faces a comparison of their surfaces; on one surface four evaluations of the curves and the surface.
    pub fn lies_at_two_places(self) -> bool {
        let mut lanes = self.lanes();
        let (Some(a), Some(b)) = (lanes.next(), lanes.next()) else {
            return false;
        };
        let surface = a.face().surface();
        if a.face().id() != b.face().id() && surface != b.face().surface() {
            return false;
        }
        let t = (self.t0() + self.t1()) / 2.0;
        let reach = MIN_FEATURE_FACTOR * self.tolerance();
        !surface.is_same_place(a.pcurve().eval(t), b.pcurve().eval(t), reach)
    }

    /// The name; empty only inside the feature that creates the edge.
    pub fn name(self) -> Option<&'w Name> {
        self.data().name.as_ref()
    }
}

/// Reading handle of a vertex.
#[derive(Clone, Copy, Debug)]
pub struct VertexRef<'w> {
    world: &'w World,
    id: VertexId,
}

impl<'w> VertexRef<'w> {
    pub(crate) fn new(world: &'w World, id: VertexId) -> VertexRef<'w> {
        VertexRef { world, id }
    }

    /// The world.
    pub fn world(self) -> &'w World {
        self.world
    }

    /// The ID.
    pub fn id(self) -> VertexId {
        self.id
    }

    /// The object.
    pub fn data(self) -> &'w Vertex {
        self.world.vertices.get(self.id)
    }

    /// The edges that begin or end here.
    pub fn edges(self) -> impl Iterator<Item = EdgeRef<'w>> + 'w {
        let world = self.world;
        self.data().edges.iter().map(move |e| EdgeRef::new(world, e))
    }

    /// The faces that border an edge of the vertex, each once, in the order of their IDs.
    ///
    /// # Cost
    /// O(edges · log faces) and a set of the faces.
    pub fn faces(self) -> impl Iterator<Item = FaceRef<'w>> + 'w {
        let world = self.world;
        let ids: BTreeSet<FaceId> = self.edges().flat_map(|e| e.faces().map(|f| f.id())).collect();
        ids.into_iter().map(move |f| world.face(f))
    }

    /// The point.
    pub fn point(self) -> Vec3 {
        self.data().point
    }

    /// The stored local tolerance; empty means the linear resolution.
    pub fn tol(self) -> Option<f64> {
        self.data().tol
    }

    /// The tolerance that applies: the local one, otherwise the linear resolution.
    pub fn tolerance(self) -> f64 {
        self.tol().unwrap_or(LINEAR_RESOLUTION)
    }

    /// The name; empty only inside the feature that creates the vertex.
    pub fn name(self) -> Option<&'w Name> {
        self.data().name.as_ref()
    }

    /// True if the vertex is no corner of any face: exactly two edges meet here, each with one end here, and both
    /// bound the same two faces, one on each side. Only those two faces meet at the point, which is a point of the one
    /// curve along which they meet; the vertex splits that run of edges into two pieces without changing any face, e.g.
    /// where a circle runs through a pole of a sphere, which no curve in the parameter plane of the sphere passes.
    ///
    /// # Cost
    /// O(lanes of the two edges); no allocation.
    pub fn carries_no_shape(self) -> bool {
        let mut edges = self.edges();
        let (Some(a), Some(b), None) = (edges.next(), edges.next(), edges.next()) else {
            return false;
        };
        // The two faces of an edge between two faces, the lower ID first.
        let faces = |edge: EdgeRef<'w>| {
            let mut lanes = edge.lanes();
            match (lanes.next(), lanes.next(), lanes.next()) {
                (Some(x), Some(y), None) if x.face().id() != y.face().id() => {
                    let (x, y) = (x.face().id(), y.face().id());
                    Some((x.min(y), x.max(y)))
                }
                _ => None,
            }
        };
        a.id() != b.id() && !a.is_closed() && !b.is_closed() && faces(a).is_some() && faces(a) == faces(b)
    }

    /// True if the vertex lies on a pole of the surface of a face at it: a lane of its edges that ends here has its
    /// end in the parameter plane on a pole of the surface of its face within the tolerance of the vertex
    /// ([`Surface::is_pole`]), e.g. the pole of a sphere where the circle in which a plane through it cuts the
    /// sphere is split, since no curve in the parameter plane of the sphere passes the pole.
    ///
    /// # Cost
    /// Per lane that ends here an evaluation of its curve in the parameter plane and the test for a pole.
    pub fn lies_on_a_pole(self) -> bool {
        let tol = self.tolerance();
        self.edges().flat_map(|edge| edge.lanes()).any(|lane| {
            lane.end_vertex().is_some_and(|v| v.id == self.id) && lane.face().surface().is_pole(lane.end_uv(), tol)
        })
    }

    /// The number of fans of faces around the vertex: its corners (a lane that ends here and the next lane of its
    /// loop, which begins here) linked across the edges (from the lane that leaves a corner to its partner, which ends
    /// here in the next corner). At a vertex where the boundary of a solid is a manifold the corners form one cycle;
    /// two or more, e.g. where two cones of faces touch at their tips, make the vertex non-manifold. At the boundary of
    /// a sheet a fan ends without closing.
    ///
    /// # Cost
    /// O(lanes at the vertex · their loops) for the positions in the loops; one allocation per list.
    pub fn fans(self) -> usize {
        let mut incoming: Vec<LaneRef<'w>> = Vec::new();
        for edge in self.edges() {
            for lane in edge.lanes() {
                if lane.end_vertex().is_some_and(|v| v.id == self.id) && incoming.iter().all(|l| l.id() != lane.id()) {
                    incoming.push(lane);
                }
            }
        }
        let mut sets = DisjointSets::new(incoming.len());
        for (i, lane) in incoming.iter().enumerate() {
            if let Some(partner) = lane.next().partner()
                && let Some(j) = incoming.iter().position(|l| l.id() == partner.id())
            {
                sets.union(i, j);
            }
        }
        (0..incoming.len()).filter(|&i| sets.find(i) == i).count()
    }

    /// The edges at the vertex grouped by the fans of faces around it ([`VertexRef::fans`]), as far as edges can be:
    /// at every corner the edges of both lanes belong to one group. A closed edge reaches the vertex at both of its
    /// ends and so joins the fans at both into one group, e.g. a loop of a figure eight whose two ends lie in two
    /// cones that touch at their tips: its two ends are one vertex, and the faces of both fans hang together through
    /// it. So there are as many groups as fans, or fewer where closed edges join fans. Edges without lanes belong to
    /// no group. Each group lists its edges ascending, and the groups come in the order of their smallest edge.
    ///
    /// An edge is what moves when a fan gets a vertex of its own ([`World::separate_fans`]).
    ///
    /// # Cost
    /// O(lanes at the vertex · their loops) for the positions in the loops; one allocation per list.
    pub fn fan_edges(self) -> Vec<Vec<EdgeId>> {
        let edges: Vec<EdgeId> = self
            .edges()
            .filter(|e| e.data().lane_count() > 0)
            .map(|e| e.id())
            .collect();
        let mut sets = DisjointSets::new(edges.len());
        for (i, &edge) in edges.iter().enumerate() {
            for lane in EdgeRef::new(self.world, edge).lanes() {
                if !lane.end_vertex().is_some_and(|v| v.id == self.id) {
                    continue;
                }
                let next = lane.next().edge().id();
                let j = edges
                    .iter()
                    .position(|&e| e == next)
                    .expect("the next lane of a loop begins where the lane ends, kept by every method");
                sets.union(i, j);
            }
        }
        let mut fans: Vec<Vec<EdgeId>> = Vec::new();
        let mut roots: Vec<usize> = Vec::new();
        for (i, &edge) in edges.iter().enumerate() {
            let root = sets.find(i);
            match roots.iter().position(|&r| r == root) {
                Some(k) => fans[k].push(edge),
                None => {
                    roots.push(root);
                    fans.push(vec![edge]);
                }
            }
        }
        for fan in &mut fans {
            fan.sort_unstable();
        }
        fans.sort_unstable_by_key(|fan| fan[0]);
        fans
    }
}

/// Writing handle of a body.
#[derive(Debug)]
pub struct BodyMut<'w> {
    world: &'w mut World,
    id: BodyId,
}

impl<'w> BodyMut<'w> {
    pub(crate) fn new(world: &'w mut World, id: BodyId) -> BodyMut<'w> {
        world.bodies.get(id);
        BodyMut { world, id }
    }

    /// A reading handle for the duration of the borrow.
    pub fn read(&self) -> BodyRef<'_> {
        BodyRef::new(self.world, self.id)
    }

    /// Replaces the name. The topology never derives names from the surroundings; the feature layer sets them.
    pub fn set_name(&mut self, name: Name) {
        self.world.bodies.get_mut(self.id).name = name;
    }

    /// Replaces the kind: a solid that lost a face bounds no material and is a sheet from then on, a closed sheet that
    /// is to bound material a solid. What the kind asks of the shells (one shell for a sheet, closed shells for a
    /// solid, see [`BodyKind`]) is the caller's to establish before the world is checked, e.g. by regrouping the
    /// shells and moving every further one into a body of its own.
    ///
    /// # Examples
    /// ```
    /// use pm_naming::{Name, Token};
    /// use pm_topology::{BodyKind, World};
    ///
    /// let mut world = World::new();
    /// let body = world.add_body(BodyKind::Solid, Name::numbered(None, Token::Body, 1));
    /// world.body_mut(body).set_kind(BodyKind::Sheet);
    /// assert_eq!(world.body(body).kind(), BodyKind::Sheet);
    /// ```
    pub fn set_kind(&mut self, kind: BodyKind) {
        self.world.bodies.get_mut(self.id).kind = kind;
    }
}

/// Writing handle of a face.
#[derive(Debug)]
pub struct FaceMut<'w> {
    world: &'w mut World,
    id: FaceId,
}

impl<'w> FaceMut<'w> {
    pub(crate) fn new(world: &'w mut World, id: FaceId) -> FaceMut<'w> {
        world.faces.get(id);
        FaceMut { world, id }
    }

    /// A reading handle for the duration of the borrow.
    pub fn read(&self) -> FaceRef<'_> {
        FaceRef::new(self.world, self.id)
    }

    /// Replaces the surface, e.g. by its offset. A face that grows does not need this: it gets a larger piece of the
    /// same surface. The curves of the lanes stay; that they hold on the new surface is the caller's responsibility,
    /// the geometric check verifies it.
    pub fn set_surface(&mut self, surface: Surface) {
        self.world.faces.get_mut(self.id).surface = surface;
    }

    /// Sets which way the face faces against the normal of its surface, with a new surface whose normal points the
    /// other way than that of the old one ([`FaceMut::set_surface`]): the face's own normal, and with it the sense of its
    /// loops, stays where it was.
    ///
    /// # Preconditions
    /// The normal of the surface with `facing` points to the side the face pointed to before; the caller replaces the
    /// surface in the same change. That it does is the caller's geometric decision, which the geometric check verifies.
    pub fn set_facing(&mut self, facing: Facing) {
        self.world.faces.get_mut(self.id).facing = facing;
    }

    /// Sets or clears the kind of blend.
    pub fn set_blend(&mut self, blend: Option<BlendKind>) {
        self.world.faces.get_mut(self.id).blend = blend;
    }

    /// Records on every lane of the face, in the order of its loops and their lanes (that of the specification it was
    /// added with), the side of a blend in `sides` ([`LaneMut::set_blend_side`]): for an operation that makes the face
    /// anew from one that recorded them.
    ///
    /// # Preconditions
    /// `sides` has one entry per lane of the face; those of [`LaneMut::set_blend_side`] for each side given.
    /// Otherwise [`pm_errors::BugKind::LocalInvariant`].
    ///
    /// # Cost
    /// O(lanes of the face).
    pub fn set_blend_sides(&mut self, sides: &[Option<BlendSide>]) {
        let face = self.world.faces.get(self.id);
        let lanes: Vec<LaneId> = face
            .loops
            .iter()
            .flat_map(|l| self.world.loops.get(l).lanes.iter())
            .collect();
        if lanes.len() != sides.len() {
            local_invariant(
                [&face.name],
                "the sides of a blend recorded on a face are one per lane".to_string(),
            );
        }
        for (lane, &side) in lanes.into_iter().zip(sides) {
            self.world.lanes.get_mut(lane).blend_side = side;
        }
    }

    /// Replaces the name.
    pub fn set_name(&mut self, name: Name) {
        self.world.faces.get_mut(self.id).name = name;
    }
}

/// Writing handle of a lane.
#[derive(Debug)]
pub struct LaneMut<'w> {
    world: &'w mut World,
    id: LaneId,
}

impl<'w> LaneMut<'w> {
    pub(crate) fn new(world: &'w mut World, id: LaneId) -> LaneMut<'w> {
        world.lanes.get(id);
        LaneMut { world, id }
    }

    /// A reading handle for the duration of the borrow.
    pub fn read(&self) -> LaneRef<'_> {
        LaneRef::new(self.world, self.id)
    }

    /// Replaces the curve in the parameter plane.
    pub fn set_pcurve(&mut self, pcurve: PCurve) {
        self.world.lanes.get_mut(self.id).pcurve = pcurve;
    }

    /// Records that the lane is one of a blend face along a contact curve, with the side of the blend on which the
    /// support across it lies ([`BlendSide`]); none records that it is not.
    ///
    /// # Preconditions
    /// With a side, the face of the lane is a blend of a cross section ([`crate::BlendKind::Section`]) and the face
    /// across the lane is its support on that side: what the blend that sews the face knows.
    pub fn set_blend_side(&mut self, side: Option<BlendSide>) {
        self.world.lanes.get_mut(self.id).blend_side = side;
    }
}

/// Writing handle of an edge.
#[derive(Debug)]
pub struct EdgeMut<'w> {
    world: &'w mut World,
    id: EdgeId,
}

impl<'w> EdgeMut<'w> {
    pub(crate) fn new(world: &'w mut World, id: EdgeId) -> EdgeMut<'w> {
        world.edges.get(id);
        EdgeMut { world, id }
    }

    /// A reading handle for the duration of the borrow.
    pub fn read(&self) -> EdgeRef<'_> {
        EdgeRef::new(self.world, self.id)
    }

    /// Sets the local tolerance; at or below the linear resolution it is stored empty.
    ///
    /// # Preconditions
    /// `tol` is at most the bound of the world ([`World::tolerance_bound`]); operations check beforehand against the
    /// largest local tolerance and fail. Otherwise [`pm_errors::BugKind::LocalInvariant`].
    pub fn set_tol(&mut self, tol: f64) {
        let bound = self.world.tolerance_bound();
        let e = self.world.edges.get_mut(self.id);
        e.tol = local_tol(Some(tol), e.name.as_ref(), bound);
    }

    /// Raises the local tolerance to `tol` if that is coarser than the tolerance that applies; otherwise nothing is
    /// written (a write copies the leaf of the arena).
    ///
    /// # Preconditions
    /// As [`EdgeMut::set_tol`].
    ///
    /// # Cost
    /// O(1); a leaf of the arena where the tolerance is raised.
    pub fn raise_tol(&mut self, tol: f64) {
        if raises(tol, self.world.edges.get(self.id).tol) {
            self.set_tol(tol);
        }
    }

    /// Replaces the curve by `curve`, defined over the range of the edge at the same parameter: the same curve with more
    /// of it (the geometry of an edge that grows across an end of its data), or another curve between the points of
    /// its vertices (an edge that follows a face whose surface was replaced). The range and the vertices stay as they
    /// are; whoever replaces the curve gives the lanes their curves on it ([`LaneMut::set_pcurve`]) and the vertices
    /// the tolerances that cover the new ends.
    ///
    /// # Preconditions
    /// `curve` is defined over the range of the edge, and its ends lie within the tolerances of the vertices of the
    /// edge, with every lane of the edge on it within the tolerance of the edge once the caller has set them. That it
    /// does, is the caller's geometric decision, which the geometric check verifies.
    pub fn set_curve(&mut self, curve: Curve) {
        self.world.edges.get_mut(self.id).curve = curve;
    }

    /// Records that the two faces join tangentially along the edge.
    pub fn set_smooth(&mut self, smooth: bool) {
        self.world.edges.get_mut(self.id).smooth = smooth;
    }

    /// Sets the name.
    pub fn set_name(&mut self, name: Name) {
        self.world.edges.get_mut(self.id).name = Some(name);
    }

    /// Clears the name, for an edge the feature layer names again at the end of the feature from the names of its
    /// faces: the edge of a copy ([`World::copy_body`]) whose faces got names of their own, where the name taken
    /// over with the copy would be that of the edge between the original faces.
    pub fn clear_name(&mut self) {
        self.world.edges.get_mut(self.id).name = None;
    }
}

/// Writing handle of a vertex.
#[derive(Debug)]
pub struct VertexMut<'w> {
    world: &'w mut World,
    id: VertexId,
}

impl<'w> VertexMut<'w> {
    pub(crate) fn new(world: &'w mut World, id: VertexId) -> VertexMut<'w> {
        world.vertices.get(id);
        VertexMut { world, id }
    }

    /// A reading handle for the duration of the borrow.
    pub fn read(&self) -> VertexRef<'_> {
        VertexRef::new(self.world, self.id)
    }

    /// Sets the local tolerance; at or below the linear resolution it is stored empty.
    ///
    /// # Preconditions
    /// `tol` is at most the bound of the world ([`World::tolerance_bound`]); operations check beforehand against the
    /// largest local tolerance and fail. Otherwise [`pm_errors::BugKind::LocalInvariant`].
    pub fn set_tol(&mut self, tol: f64) {
        let bound = self.world.tolerance_bound();
        let v = self.world.vertices.get_mut(self.id);
        v.tol = local_tol(Some(tol), v.name.as_ref(), bound);
    }

    /// Moves the vertex to `point`, where the edges that end at it end once the caller has given them their curves
    /// ([`EdgeMut::set_curve`]): a vertex of the boundary of a sheet whose face got another surface.
    ///
    /// # Preconditions
    /// Every edge and lane at the vertex ends within the tolerance of the vertex of `point` once the change is done.
    /// That it does is the caller's geometric decision, which the geometric check verifies.
    pub fn set_point(&mut self, point: Vec3) {
        self.world.vertices.get_mut(self.id).point = point;
    }

    /// Raises the local tolerance to `tol` if that is coarser than the tolerance that applies; otherwise nothing is
    /// written (a write copies the leaf of the arena).
    ///
    /// # Preconditions
    /// As [`VertexMut::set_tol`].
    pub fn raise_tol(&mut self, tol: f64) {
        if raises(tol, self.world.vertices.get(self.id).tol) {
            self.set_tol(tol);
        }
    }

    /// Sets the name.
    pub fn set_name(&mut self, name: Name) {
        self.world.vertices.get_mut(self.id).name = Some(name);
    }

    /// Clears the name, for a vertex the feature layer names again at the end of the feature from the names around
    /// it, as [`EdgeMut::clear_name`] does for an edge.
    pub fn clear_name(&mut self) {
        self.world.vertices.get_mut(self.id).name = None;
    }
}
