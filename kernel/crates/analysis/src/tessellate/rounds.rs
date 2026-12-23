//! The rounds in which the faces of a body are tessellated together, the groups of faces that depend on each other,
//! and the update of a tessellation by groups.
//!
//! An edge is sampled once for all faces at it, so that their meshes meet at it point by point: by its curve, and by
//! the halvings its faces ask for. A halving adds the sample at the middle of the parameters of two neighbouring
//! samples. The faces are refined in rounds:
//!
//! 1. Every Face asks for the halvings that make each side on a Lane meet the mesh quality and follow the Lane
//!    in the chart used for triangulation. It checks both halves in the same step. The Edges take the samples.
//! 2. Every face is triangulated with its lattice and refined as far as it can be without a new sample. It names
//!    every side on a lane that the refinement asks to halve, and goes on with its other triangles.
//! 3. Every edge takes the halvings asked for it, by whichever of its faces. Every face at an edge that changed takes
//!    the new samples into its triangulation and goes on refining from where it stood.
//! 4. Steps 2 and 3 repeat until no edge gets a sample.
//!
//! A round is a function of the state before it: the faces of a round work side by side on separate threads, each on
//! its own triangulation, and the halvings of an edge are a set that does not depend on who asked first. So the
//! result is a function of the faces.
//!
//! Where the polygons of two loops of a face cross because the loops lie closer than the chord, the face samples its
//! edges at half the chord, and so on down to [`FINEST_BOUNDARY_CHORD`](super::FINEST_BOUNDARY_CHORD). An edge is sampled at the finest chord its
//! faces ask for.
//!
//! **Groups.** An edge carries a request if its samples are not those of its curve at the chord of the quality: a
//! face asked for a halving of it, or for a finer chord. A request joins the faces at its edge; faces that no chain of
//! edges with requests joins never influence each other. A group is a set of faces joined so, and the tessellation of
//! a group is a function of its faces alone.
//!
//! **An update.** Every group with a face that changed is tessellated anew, from the samples of the curves. A group
//! that comes to ask for a request on an edge it shares with a face outside takes in the group of that face and starts
//! over. Every other face keeps its mesh. The result is the tessellation from scratch, in every bit.

use std::cmp::Ordering;
use std::collections::{BTreeMap, BTreeSet};
use std::sync::{Arc, Mutex, PoisonError};

use pm_arena::PersistentMap;
use pm_geometric_algorithms::TriangulationError;
use pm_geometry::{PCurve, PCurveEval, SurfaceEval, periods_between};
use pm_numerics::{Vec2, compare_exact, equal_exact, same_parameter, smallest_exact};
use pm_oriented_geometry::OrientedLaneRef;
use pm_topology::{EdgeId, EdgeRef, FaceId, FaceRef, LaneRef, World};
use pm_trace::{Module, map_slots};

use super::edges::{SpanSamples, edge_samples};
use super::handler::{self, Handler, WithHandler, side_error};
use super::lay::Lay;
use super::refine::Mesher;
use super::rim::Outline;
use super::unroll::{LaneOnMesh, face_mesh};
use super::{Corner, finer_boundary_chord, invalid_face, misses_quality};
use crate::mesh::{FaceMesh, MeshQuality};

/// The samples of edges: per edge its parameters, ascending from t0 to t1.
type Samples = BTreeMap<EdgeId, Arc<[f64]>>;

/// A halving asked for: the edge and the parameter of the new sample.
type Halving = (EdgeId, f64);

/// The tessellation of faces with what an update needs of it: the meshes, the samples of every edge of these faces,
/// and per face the group it was tessellated in.
///
/// Invariant: every face with a mesh has a group, which holds it, its faces ascending; the faces of a group all name
/// that group; an edge between faces of two groups has the samples of its curve at the chord of the quality.
/// Established by [`tessellate`], [`tessellate_some`] and [`update`].
///
/// # Cost
/// The meshes, per edge its samples and per group a list of its faces; an update shares what did not change.
#[derive(Clone, Debug, Default)]
pub(crate) struct Groups {
    pub(crate) meshes: PersistentMap<FaceId, Arc<FaceMesh>>,
    pub(crate) samples: PersistentMap<EdgeId, Arc<[f64]>>,
    of: PersistentMap<FaceId, Arc<[FaceId]>>,
}

impl Groups {
    /// The faces of the group of `face`, ascending; none for a face without a mesh.
    pub(crate) fn group_of(&self, face: FaceId) -> Option<&[FaceId]> {
        self.of.get(&face).map(|group| &group[..])
    }
}

/// A face at work in the rounds, whatever the type of its surface.
trait FaceTask: Send {
    /// The halvings by which every side on a lane of the face meets its quality, with `base`, the samples of its
    /// edges by their curves.
    fn lane_halvings(&self, base: &Samples) -> Vec<Halving>;

    /// Triangulates the rim of the face with the samples `samples` of its edges, with its lattice.
    ///
    /// # Errors
    /// As [`Mesher::new`].
    fn begin(&mut self, samples: &Samples) -> Result<(), TriangulationError>;

    /// Takes the samples of `samples` that its lanes do not have yet into the triangulation, refines as far as it can
    /// without a new sample, and returns the halvings it asks for. Where a sample falls on a side at which the face has
    /// no triangle, because it is narrower than the chord there, the face is triangulated anew with all samples.
    ///
    /// # Preconditions
    /// The face has begun; `samples` holds the samples its lanes have, and more.
    ///
    /// # Errors
    /// [`TriangulationError::Crossing`] if a new sample lies beyond another side of the rim.
    fn advance(&mut self, samples: &Samples) -> Result<Vec<Halving>, TriangulationError>;

    /// The mesh of the face as far as it is refined.
    ///
    /// # Preconditions
    /// The face has begun.
    fn mesh(&self) -> FaceMesh;
}

/// The refinement of a face with its lanes on it.
struct Meshing<'w, H: Handler> {
    mesher: Mesher<FaceRef<'w>, H>,
    lanes: Vec<LaneOnMesh<'w>>,
    /// The lane of every side of the rim on a lane, by the vertices it leads from and to.
    sides: BTreeMap<(u32, u32), usize>,
}

/// A face at work, with the handler of its surface.
struct FaceWork<'w, H: Handler> {
    outline: Outline<'w>,
    handler: H,
    lay: Lay,
    quality: MeshQuality,
    meshing: Option<Meshing<'w, H>>,
}

/// The samples of `edge` among `samples`.
fn samples_of<'a>(samples: &'a Samples, edge: EdgeRef<'_>) -> &'a [f64] {
    samples
        .get(&edge.id())
        .expect("every edge of a face at work has samples")
}

/// The samples `shared` of the edge of `lane` in the order in which its face lies left of it.
fn in_order_of(lane: LaneRef<'_>, shared: &[f64]) -> Vec<f64> {
    let (s, t) = OrientedLaneRef::uv_range(lane);
    if super::is_descending(s, t) {
        shared.iter().rev().copied().collect()
    } else {
        shared.to_vec()
    }
}

/// Whether two parameters of one edge are the same sample of it.
fn is_same_sample(a: &f64, b: &f64) -> bool {
    equal_exact(a, b, "samples of one edge, copied from one list and not computed again")
}

impl<H: Handler> FaceWork<'_, H> {
    /// `uv` moved by whole periods of the surface next to `near`.
    fn next_to(&self, uv: Vec2, near: Vec2) -> Vec2 {
        let (pu, pv) = self.outline.face().surface().periods();
        let by = |from: f64, to: f64, period: Option<f64>| period.map_or(0.0, |p| periods_between(from, to, p) * p);
        Vec2::new(uv.x + by(uv.x, near.x, pu), uv.y + by(uv.y, near.y, pv))
    }

    /// The halvings of the Lane between `from` and `to` (each a parameter and its corner on the Face). Each
    /// piece must meet the mesh quality and follow the Lane in the chart ([`Handler::chord_follows_lane`]).
    /// A piece that misses either takes a sample at the middle of its parameters. Both halves are checked
    /// until they meet the quality or their parameters can no longer be split.
    fn halve_piece(
        &self,
        pcurve: &PCurve,
        edge: EdgeId,
        from: (f64, Corner),
        to: (f64, Corner),
        asked: &mut Vec<Halving>,
    ) {
        let face = self.outline.face();
        let mut pieces = vec![(from, to)];
        while let Some(((ta, a), (tb, b))) = pieces.pop() {
            if !misses_quality(side_error(&self.handler, &face, self.quality, &a, &b))
                && self.handler.chord_follows_lane(&face, &self.lay, self.quality, &a, &b)
            {
                continue;
            }
            let tm = (ta + tb) * 0.5;
            if same_parameter(tm, ta) || same_parameter(tm, tb) {
                continue;
            }
            let middle = Corner::at(&face, self.next_to(pcurve.eval(tm), (a.uv + b.uv) * 0.5));
            asked.push((edge, tm));
            pieces.push(((tm, middle), (tb, b)));
            pieces.push(((ta, a), (tm, middle)));
        }
    }
}

impl<H: Handler> FaceTask for FaceWork<'_, H> {
    fn lane_halvings(&self, base: &Samples) -> Vec<Halving> {
        let face = self.outline.face();
        let rim = self.outline.rim(|lane| samples_of(base, lane.edge()).to_vec());
        let mut asked = Vec::new();
        for (l, lane) in rim.lanes.iter().enumerate() {
            let corner = |j: usize| {
                let (uv, sheet) = rim.sample_point(l, j);
                Corner::at(&face, self.lay.on_sheet(uv, sheet))
            };
            let edge = lane.lane.edge().id();
            let mut from = corner(0);
            for j in 0..lane.ts.len() - 1 {
                let to = corner(j + 1);
                self.halve_piece(
                    lane.lane.pcurve(),
                    edge,
                    (lane.ts[j], from),
                    (lane.ts[j + 1], to),
                    &mut asked,
                );
                from = to;
            }
        }
        asked
    }

    fn begin(&mut self, samples: &Samples) -> Result<(), TriangulationError> {
        let face = self.outline.face();
        let rim = self.outline.rim(|lane| samples_of(samples, lane.edge()).to_vec());
        let mesher = Mesher::new(face, self.handler.clone(), self.quality, self.lay.clone(), &rim.chains)?;
        let tri = mesher.triangulation();
        let mut lanes = Vec::with_capacity(rim.lanes.len());
        let mut sides = BTreeMap::new();
        for (l, lane) in rim.lanes.iter().enumerate() {
            let n = lane.ts.len();
            let mut vertices = Vec::with_capacity(n);
            let mut sheets = Vec::with_capacity(n);
            for j in 0..n {
                let (chain, at, closed) = rim.place_of(l, j);
                let turns = if closed { rim.chains[chain].turns } else { [0, 0] };
                let on = tri.input_sheets()[chain][at];
                vertices.push(tri.input_vertices()[chain][at]);
                sheets.push([on[0] + turns[0], on[1] + turns[1]]);
            }
            for j in 0..n - 1 {
                // Two samples at one point on one sheet are no side.
                if vertices[j] != vertices[j + 1] || sheets[j] != sheets[j + 1] {
                    sides.insert((vertices[j], vertices[j + 1]), l);
                }
            }
            lanes.push(LaneOnMesh {
                lane: lane.lane,
                ts: lane.ts.clone(),
                vertices,
                sheets,
            });
        }
        self.meshing = Some(Meshing { mesher, lanes, sides });
        Ok(())
    }

    fn advance(&mut self, samples: &Samples) -> Result<Vec<Halving>, TriangulationError> {
        let begun = self.meshing.as_ref().expect("a face that advances has begun");
        if !begun.can_bend(samples) {
            self.begin(samples)?;
        }
        let meshing = self.meshing.as_mut().expect("a face that advances has begun");
        for l in 0..meshing.lanes.len() {
            meshing.take_samples(l, samples)?;
        }
        let asked = meshing.mesher.refine();
        Ok(asked
            .into_iter()
            .filter_map(|(from, to, _)| meshing.halving_of(from, to))
            .collect())
    }

    fn mesh(&self) -> FaceMesh {
        let meshing = self.meshing.as_ref().expect("a face that is meshed has begun");
        face_mesh(self.outline.face(), &meshing.mesher, &meshing.lanes)
    }
}

impl<H: Handler> Meshing<'_, H> {
    /// Whether every side that a new sample of `samples` falls on has a triangle of the face, from which the side can
    /// be led through the sample ([`Mesher::bend`]). A side has none where the face is narrower than the chord, so
    /// that the side and the one opposite it are one line.
    ///
    /// # Cost
    /// O(samples of the lanes that get new ones), and per side with a new sample the triangles around its start.
    fn can_bend(&self, samples: &Samples) -> bool {
        let tri = self.mesher.triangulation();
        self.lanes.iter().all(|on_mesh| {
            let shared = samples_of(samples, on_mesh.lane.edge());
            if shared.len() == on_mesh.ts.len() {
                return true;
            }
            let in_order = in_order_of(on_mesh.lane, shared);
            // The next sample the lane has; a sample before it that the lane does not have falls on the side to it.
            let mut next = 0;
            in_order.iter().all(|t| {
                let has = on_mesh.ts.get(next).is_some_and(|had| is_same_sample(t, had));
                if has {
                    next += 1;
                    return true;
                }
                let (from, to) = (on_mesh.vertices[next - 1], on_mesh.vertices[next]);
                tri.rim_side_between(from, to, on_mesh.sheet_between(next - 1))
                    .is_some()
            })
        })
    }

    /// Takes the samples of the edge of lane `l` that the lane does not have yet into the triangulation: each leads
    /// the side between its neighbours through its point, in the order of the lane.
    fn take_samples(&mut self, l: usize, samples: &Samples) -> Result<(), TriangulationError> {
        let lane = self.lanes[l].lane;
        let shared = samples_of(samples, lane.edge());
        if shared.len() == self.lanes[l].ts.len() {
            return Ok(());
        }
        let in_order = in_order_of(lane, shared);
        let old = std::mem::replace(
            &mut self.lanes[l],
            LaneOnMesh {
                lane,
                ts: Vec::with_capacity(in_order.len()),
                vertices: Vec::with_capacity(in_order.len()),
                sheets: Vec::with_capacity(in_order.len()),
            },
        );
        // The next sample the lane had before.
        let mut next = 0;
        for &t in &in_order {
            let had = old.ts.get(next).is_some_and(|had| is_same_sample(&t, had));
            if had {
                let now = &mut self.lanes[l];
                now.ts.push(t);
                now.vertices.push(old.vertices[next]);
                now.sheets.push(old.sheets[next]);
                next += 1;
                continue;
            }
            // A new sample between the last one taken and the next one the lane had.
            let now = &self.lanes[l];
            let (from, from_sheet) = (
                *now.vertices.last().expect("a lane begins with a sample it had"),
                *now.sheets.last().expect("a lane begins with a sample it had"),
            );
            let (to, to_sheet) = (old.vertices[next], old.sheets[next]);
            let across = |d: usize| {
                i8::try_from(to_sheet[d] - from_sheet[d]).expect("two neighbouring samples lie a period apart at most")
            };
            let (v, on) = self
                .mesher
                .bend(from, to, [across(0), across(1)], lane.pcurve().eval(t))?;
            self.sides.remove(&(from, to));
            self.sides.insert((from, v), l);
            self.sides.insert((v, to), l);
            let now = &mut self.lanes[l];
            now.ts.push(t);
            now.vertices.push(v);
            now.sheets
                .push([from_sheet[0] + i32::from(on[0]), from_sheet[1] + i32::from(on[1])]);
        }
        Ok(())
    }

    /// The halving of the side of the rim from the vertex `from` to the vertex `to`: the edge of its lane and the
    /// middle of the parameters of its ends; none where that middle is no other parameter than an end.
    fn halving_of(&self, from: u32, to: u32) -> Option<Halving> {
        let &l = self
            .sides
            .get(&(from, to))
            .expect("a side the refinement asks to halve lies on a lane");
        let lane = &self.lanes[l];
        let j = (0..lane.vertices.len() - 1)
            .find(|&j| lane.vertices[j] == from && lane.vertices[j + 1] == to)
            .expect("a side on a lane joins two of its neighbouring samples");
        let (ta, tb) = (lane.ts[j], lane.ts[j + 1]);
        let tm = (ta + tb) * 0.5;
        (!(same_parameter(tm, ta) || same_parameter(tm, tb))).then_some((lane.lane.edge().id(), tm))
    }
}

/// Makes the task of a face from its outline, with the handler of its surface.
struct MakeTask<'w> {
    outline: Outline<'w>,
    quality: MeshQuality,
}

impl<'w> WithHandler for MakeTask<'w> {
    type Output = Box<dyn FaceTask + 'w>;

    fn with<H: Handler + 'static>(self, handler: H) -> Box<dyn FaceTask + 'w> {
        let face = self.outline.face();
        let lay = Lay::new(
            face.surface(),
            self.outline.region(),
            self.quality,
            self.outline.closes(),
        );
        Box::new(FaceWork {
            outline: self.outline,
            handler,
            lay,
            quality: self.quality,
            meshing: None,
        })
    }
}

/// What one run of the rounds over a set of faces comes to.
struct Outcome {
    /// The meshes of the faces whose loops did not cross, in the order of the faces.
    meshes: Vec<(FaceId, FaceMesh)>,
    /// The samples of every edge of the faces of the set.
    samples: Samples,
    /// The edges that carry a request.
    requested: BTreeSet<EdgeId>,
    /// The chords of the faces that sample their edges finer than the quality.
    chords: BTreeMap<FaceId, f64>,
    /// The faces whose loops crossed when a halving was taken: they ask for half their chord.
    crossed: Vec<FaceId>,
    /// The faces beyond the set at an edge that carries a request.
    outside: BTreeSet<FaceId>,
}

/// The chord at which `face` samples its edges: the one of `chords`, or that of the quality.
fn chord_of(chords: &BTreeMap<FaceId, f64>, face: FaceId, quality: MeshQuality) -> f64 {
    chords.get(&face).copied().unwrap_or(quality.chord())
}

/// Half the chord of `face`, for a face whose loops cross at it; a face whose loops cross at the finest chord bounds
/// no region.
fn half_chord(world: &World, chords: &mut BTreeMap<FaceId, f64>, face: FaceId, quality: MeshQuality) {
    let chord = chord_of(chords, face, quality);
    let finer = finer_boundary_chord(chord)
        .unwrap_or_else(|| invalid_face(world.face(face), format!("its loops cross at a chord of {chord}")));
    chords.insert(face, finer);
}

/// The samples of an edge with the halvings `halvings` put among them; the same list if it has them all. A halving
/// within the parameter resolution of a sample is that sample.
fn with_halvings(samples: &Arc<[f64]>, halvings: &[f64]) -> Arc<[f64]> {
    let mut more: Vec<f64> = halvings.to_vec();
    more.sort_by(|a, b| compare_exact(*a, *b, "parameters of one edge, put in order"));
    more.dedup_by(|a, b| same_parameter(*a, *b));
    let mut merged: Vec<f64> = Vec::with_capacity(samples.len() + more.len());
    let mut added = false;
    let mut next = more.iter().copied().peekable();
    for &t in samples.iter() {
        while let Some(&h) = next.peek() {
            let before = compare_exact(h, t, "parameters of one edge, put in order") == Ordering::Less;
            if !before {
                break;
            }
            next.next();
            if !merged.last().is_some_and(|&last| same_parameter(last, h)) && !same_parameter(h, t) {
                merged.push(h);
                added = true;
            }
        }
        merged.push(t);
    }
    if added { merged.into() } else { Arc::clone(samples) }
}

/// One run of the rounds over the faces `set` of `world` (ascending), in which the faces of `chords` begin at the
/// chord given there. The edges at the rim of the set, which a face beyond it shares, are taken to have the samples of
/// their curves at the chord of the quality: where the set asks for another, the run ends early and names the faces
/// beyond. With `alone` the faces beyond the set are left out of account: the set decides the samples of its edges by
/// itself.
///
/// # Cost
/// The tessellation of every face of the set, spread over the threads.
fn run(world: &World, set: &[FaceId], chords: &BTreeMap<FaceId, f64>, quality: MeshQuality, alone: bool) -> Outcome {
    let within: BTreeSet<FaceId> = set.iter().copied().collect();
    let mut chords = chords.clone();
    let tasks: Vec<Mutex<Box<dyn FaceTask + '_>>> = map_slots(Module::Analysis, set, |&f| {
        let face = world.face(f);
        handler::of(
            face.surface(),
            MakeTask {
                outline: Outline::new(face),
                quality,
            },
        )
    })
    .into_iter()
    .map(Mutex::new)
    .collect();
    let slot_of = |f: FaceId| set.binary_search(&f).expect("a face of the set");
    let with_task = |f: FaceId| tasks[slot_of(f)].lock().unwrap_or_else(PoisonError::into_inner);
    let edges_of = |f: FaceId| world.face(f).lanes().map(|lane| lane.edge().id());
    let faces_at = |e: EdgeId| world.edge(e).faces().map(|f| f.id());
    let mut outside: BTreeSet<FaceId> = BTreeSet::new();
    let mut requested: BTreeSet<EdgeId> = BTreeSet::new();
    let mut base: Samples = BTreeMap::new();
    let mut lane_halvings: BTreeMap<FaceId, Vec<Halving>> = BTreeMap::new();
    let mut samples: Samples = BTreeMap::new();
    // The rims: every edge sampled by its curve at the finest chord its faces ask for, every face asked for the
    // halvings of its lanes, and every face triangulated; a face whose loops cross asks for half its chord, and what
    // that changes is done again.
    let mut resample: BTreeSet<EdgeId> = set.iter().flat_map(|&f| edges_of(f)).collect();
    let mut ask: BTreeSet<FaceId> = within.clone();
    loop {
        let to_sample: Vec<EdgeId> = resample.iter().copied().collect();
        let sampled = map_slots(Module::Analysis, &to_sample, |&e| {
            let chord = smallest_exact(
                faces_at(e).map(|f| chord_of(&chords, f, quality)),
                quality.chord(),
                "chords asked for by the faces, the finest of which serves all; a tie changes nothing",
            );
            let finer = compare_exact(
                chord,
                quality.chord(),
                "a chord halved from that of the quality, or that one itself",
            ) == Ordering::Less;
            let ts: Arc<[f64]> = edge_samples(world.edge(e), chord, quality.angle(), SpanSamples::Every).into();
            (ts, finer)
        });
        for (&e, (ts, finer)) in to_sample.iter().zip(sampled) {
            base.insert(e, ts);
            if finer {
                requested.insert(e);
            } else {
                requested.remove(&e);
            }
        }
        let asking: Vec<FaceId> = ask.iter().copied().collect();
        let asked = map_slots(Module::Analysis, &asking, |&f| with_task(f).lane_halvings(&base));
        for (&f, halvings) in asking.iter().zip(asked) {
            lane_halvings.insert(f, halvings);
        }
        // The samples of every edge of a face that asked: those of its curve and the halvings of all its faces.
        let touched: BTreeSet<EdgeId> = asking.iter().flat_map(|&f| edges_of(f)).collect();
        let mut begin: BTreeSet<FaceId> = BTreeSet::new();
        for &e in &touched {
            let halvings: Vec<f64> = faces_at(e)
                .filter_map(|f| lane_halvings.get(&f))
                .flatten()
                .filter(|&&(edge, _)| edge == e)
                .map(|&(_, t)| t)
                .collect();
            let merged = with_halvings(&base[&e], &halvings);
            if !Arc::ptr_eq(&merged, &base[&e]) {
                requested.insert(e);
            }
            let unchanged = samples.get(&e).is_some_and(|old| {
                equal_exact(
                    &old[..],
                    &merged[..],
                    "samples of one edge, copied from one list and not computed again",
                )
            });
            if !unchanged {
                samples.insert(e, merged);
                begin.extend(faces_at(e).filter(|f| within.contains(f)));
            }
        }
        begin.extend(asking.iter().copied());
        if !alone {
            outside.extend(
                requested
                    .iter()
                    .flat_map(|&e| faces_at(e))
                    .filter(|f| !within.contains(f)),
            );
        }
        if !outside.is_empty() {
            return Outcome {
                meshes: Vec::new(),
                samples,
                requested,
                chords,
                crossed: Vec::new(),
                outside,
            };
        }
        let beginning: Vec<FaceId> = begin.into_iter().collect();
        let begun = map_slots(Module::Analysis, &beginning, |&f| with_task(f).begin(&samples));
        let mut crossed = Vec::new();
        for (&f, result) in beginning.iter().zip(begun) {
            match result {
                Ok(()) => {}
                Err(TriangulationError::Crossing) => crossed.push(f),
                Err(TriangulationError::Open) => invalid_face(world.face(f), "its loops bound no region".to_string()),
            }
        }
        if crossed.is_empty() {
            break;
        }
        for &f in &crossed {
            half_chord(world, &mut chords, f, quality);
        }
        resample = crossed.iter().flat_map(|&f| edges_of(f)).collect();
        ask = resample
            .iter()
            .flat_map(|&e| faces_at(e))
            .filter(|f| within.contains(f))
            .collect();
    }
    // The rounds: every face refines as far as it can and asks for halvings; the edges take them, and the faces at
    // them go on.
    let mut active: Vec<FaceId> = set.to_vec();
    let mut crossed: BTreeSet<FaceId> = BTreeSet::new();
    while !active.is_empty() {
        let advanced = map_slots(Module::Analysis, &active, |&f| with_task(f).advance(&samples));
        let mut halvings: BTreeMap<EdgeId, Vec<f64>> = BTreeMap::new();
        for (&f, result) in active.iter().zip(advanced) {
            match result {
                Ok(asked) => {
                    for (e, t) in asked {
                        halvings.entry(e).or_default().push(t);
                    }
                }
                Err(_) => {
                    crossed.insert(f);
                }
            }
        }
        let mut next: BTreeSet<FaceId> = BTreeSet::new();
        for (e, asked) in halvings {
            let merged = with_halvings(&samples[&e], &asked);
            if Arc::ptr_eq(&merged, &samples[&e]) {
                continue;
            }
            samples.insert(e, merged);
            requested.insert(e);
            for f in faces_at(e) {
                if within.contains(&f) {
                    next.insert(f);
                } else if !alone {
                    outside.insert(f);
                }
            }
        }
        if !outside.is_empty() {
            return Outcome {
                meshes: Vec::new(),
                samples,
                requested,
                chords,
                crossed: Vec::new(),
                outside,
            };
        }
        active = next.into_iter().filter(|f| !crossed.contains(f)).collect();
    }
    let whole: Vec<FaceId> = set.iter().copied().filter(|f| !crossed.contains(f)).collect();
    let meshes = map_slots(Module::Analysis, &whole, |&f| with_task(f).mesh());
    Outcome {
        meshes: whole.into_iter().zip(meshes).collect(),
        samples,
        requested,
        chords,
        crossed: crossed.into_iter().collect(),
        outside,
    }
}

/// The groups among the faces `set` that the edges `requested` join: the classes of faces joined by a chain of such
/// edges, each ascending, in the order of their first faces.
fn groups_among(world: &World, set: &[FaceId], requested: &BTreeSet<EdgeId>) -> Vec<Arc<[FaceId]>> {
    let slot = |f: FaceId| set.binary_search(&f).ok();
    let mut first: Vec<usize> = (0..set.len()).collect();
    fn root(first: &mut [usize], mut k: usize) -> usize {
        while first[k] != k {
            first[k] = first[first[k]];
            k = first[k];
        }
        k
    }
    for &e in requested {
        let mut joined: Option<usize> = None;
        for f in world.edge(e).faces() {
            let Some(k) = slot(f.id()) else {
                continue;
            };
            if let Some(other) = joined {
                let (x, y) = (root(&mut first, k), root(&mut first, other));
                first[x.max(y)] = x.min(y);
            }
            joined = Some(k);
        }
    }
    let mut members: BTreeMap<usize, Vec<FaceId>> = BTreeMap::new();
    for (k, &face) in set.iter().enumerate() {
        members.entry(root(&mut first, k)).or_default().push(face);
    }
    members.into_values().map(Arc::from).collect()
}

/// Enters what a run over `set` came to into `groups`: the meshes, the samples of the edges and the groups of the
/// faces `kept`, the faces of the set to keep (all of them, or those of the groups in which no face crossed).
fn enter(world: &World, groups: &mut Groups, set: &[FaceId], outcome: Outcome, keep: impl Fn(&[FaceId]) -> bool) {
    let found = groups_among(world, set, &outcome.requested);
    let mut kept: BTreeSet<FaceId> = BTreeSet::new();
    for group in found {
        if !keep(&group) {
            continue;
        }
        for &f in group.iter() {
            groups.of.set(f, Arc::clone(&group));
            kept.insert(f);
        }
    }
    for (f, mesh) in outcome.meshes {
        if kept.contains(&f) {
            groups.meshes.set(f, Arc::new(mesh));
        }
    }
    for (e, ts) in outcome.samples {
        // The samples of an edge belong to its faces, which lie in one group where it carries a request; an edge
        // between two groups has the same samples from either.
        if world.edge(e).faces().any(|f| kept.contains(&f.id())) {
            groups.samples.set(e, ts);
        }
    }
}

/// Tessellates the groups of the faces `seeds` into `groups`, which holds a tessellation of every face beyond them
/// that has one: the rounds over the seeds and the groups they belong to in `groups`, begun at the chords `chords`;
/// where they come to ask for a request on an edge shared with a face beyond, the group of that face is taken in and
/// the rounds start over, at the chord of the quality; where the loops of a face cross as a halving is taken, the face
/// asks for half its chord and the rounds start over.
///
/// # Cost
/// The rounds over the faces settled, once per start.
fn settle(
    world: &World,
    quality: MeshQuality,
    groups: &mut Groups,
    seeds: impl IntoIterator<Item = FaceId>,
    mut chords: BTreeMap<FaceId, f64>,
) {
    let with_group = |groups: &Groups, set: &mut BTreeSet<FaceId>, f: FaceId| {
        match groups.group_of(f) {
            // A group of the tessellation before may name faces that are gone.
            Some(group) => set.extend(group.iter().copied().filter(|&g| world.faces().try_get(g).is_some())),
            None => {
                set.insert(f);
            }
        }
    };
    let mut set: BTreeSet<FaceId> = BTreeSet::new();
    for f in seeds {
        set.insert(f);
        with_group(groups, &mut set, f);
    }
    if set.is_empty() {
        return;
    }
    loop {
        let faces: Vec<FaceId> = set.iter().copied().collect();
        let mut outcome = run(world, &faces, &chords, quality, false);
        if !outcome.outside.is_empty() {
            for &f in &outcome.outside {
                with_group(groups, &mut set, f);
            }
            chords.clear();
            continue;
        }
        if !outcome.crossed.is_empty() {
            chords = std::mem::take(&mut outcome.chords);
            for &f in &outcome.crossed {
                half_chord(world, &mut chords, f, quality);
            }
            continue;
        }
        enter(world, groups, &faces, outcome, |_| true);
        return;
    }
}

/// The tessellation of all faces of `world` at `quality`.
///
/// # Preconditions
/// Every face is bounded and its loops bound a region; otherwise [`pm_errors::BugKind::Inconsistent`] is raised with
/// the face.
///
/// # Cost
/// The tessellation of every face, spread over the threads; a group in which the loops of a face cross as a halving
/// is taken is tessellated again.
pub(crate) fn tessellate(world: &World, quality: MeshQuality) -> Groups {
    let faces: Vec<FaceId> = world.faces().iter().map(|(f, _)| f).collect();
    tessellate_closed(world, faces, quality)
}

/// The tessellation of the faces of the bodies of `faces` at `quality`: of every face that shares an edge, by however
/// many faces between, with one of them, and of no other. Their meshes are those the tessellation of all faces gives.
/// A face alone does not tell what the faces beside it ask of the edges they share, so the faces of a body are
/// tessellated together.
///
/// # Preconditions
/// As for [`tessellate`], for the faces of these bodies.
///
/// # Cost
/// As [`tessellate`], for the faces of these bodies.
pub(crate) fn tessellate_some(world: &World, faces: &[FaceId], quality: MeshQuality) -> Groups {
    let bodies: BTreeSet<pm_topology::BodyId> = faces.iter().map(|&f| world.face(f).body().id()).collect();
    let around: Vec<FaceId> = bodies
        .iter()
        .flat_map(|&body| world.body(body).faces().map(|f| f.id()))
        .collect();
    tessellate_closed(world, around, quality)
}

/// The tessellation of the faces `faces` of `world` at `quality`, a set that holds every face at an edge of one of
/// its faces: the rounds over all of them; the groups in which the loops of a face crossed as a halving was taken are
/// then settled anew, from half the chord of that face, while the others stand.
fn tessellate_closed(world: &World, mut faces: Vec<FaceId>, quality: MeshQuality) -> Groups {
    faces.sort_unstable();
    faces.dedup();
    let mut groups = Groups::default();
    if faces.is_empty() {
        return groups;
    }
    let mut outcome = run(world, &faces, &BTreeMap::new(), quality, true);
    let crossed: BTreeSet<FaceId> = outcome.crossed.iter().copied().collect();
    if crossed.is_empty() {
        enter(world, &mut groups, &faces, outcome, |_| true);
        return groups;
    }
    let mut chords = std::mem::take(&mut outcome.chords);
    for &f in &crossed {
        half_chord(world, &mut chords, f, quality);
    }
    let again: BTreeSet<FaceId> = groups_among(world, &faces, &outcome.requested)
        .iter()
        .filter(|group| group.iter().any(|f| crossed.contains(f)))
        .flat_map(|group| group.iter().copied())
        .collect();
    chords.retain(|f, _| again.contains(f));
    enter(world, &mut groups, &faces, outcome, |group| {
        !group.iter().any(|f| crossed.contains(f))
    });
    settle(world, quality, &mut groups, again, chords);
    groups
}

/// The tessellation of the faces `faces` of `world` at `quality` among themselves: the samples of their edges are
/// decided by these faces alone, whatever other faces lie at them. For faces drawn in the middle of an operation,
/// when the faces beside them need not bound a region.
///
/// # Preconditions
/// As for [`tessellate`], for the faces given.
///
/// # Cost
/// The tessellation of the faces; once more for every time the loops of a face cross as a halving is taken.
pub(crate) fn tessellate_among(world: &World, faces: &[FaceId], quality: MeshQuality) -> Groups {
    let mut set: Vec<FaceId> = faces.to_vec();
    set.sort_unstable();
    set.dedup();
    let mut groups = Groups::default();
    if set.is_empty() {
        return groups;
    }
    let mut chords = BTreeMap::new();
    loop {
        let mut outcome = run(world, &set, &chords, quality, true);
        if outcome.crossed.is_empty() {
            enter(world, &mut groups, &set, outcome, |_| true);
            return groups;
        }
        chords = std::mem::take(&mut outcome.chords);
        for &f in &outcome.crossed {
            half_chord(world, &mut chords, f, quality);
        }
    }
}

/// The tessellation of `new` from `groups`, the tessellation of an older world of the same family at `quality`: the
/// groups of the faces `touched` (every face whose loops, lanes, edges or vertices can have changed) and of the
/// faces `removed_faces` are tessellated anew, `removed_edges` drop out, and every other face keeps its mesh. The
/// result is what [`tessellate`] gives for `new`.
///
/// # Preconditions
/// `groups` holds every face of the older world; every face of `new` that is not in `touched` has the same loops,
/// lanes, edges and vertices there; as for [`tessellate`].
///
/// # Cost
/// As [`tessellate`], for the groups tessellated only.
pub(crate) fn update(
    groups: &Groups,
    new: &World,
    quality: MeshQuality,
    touched: &BTreeSet<FaceId>,
    removed_faces: &[FaceId],
    removed_edges: &[EdgeId],
) -> Groups {
    let mut updated = groups.clone();
    // The faces that stay of the groups of the faces that are gone are tessellated anew with the faces touched.
    let mut seeds: BTreeSet<FaceId> = touched
        .iter()
        .copied()
        .filter(|&f| new.faces().try_get(f).is_some())
        .collect();
    for &f in removed_faces {
        if let Some(group) = groups.group_of(f) {
            seeds.extend(group.iter().copied().filter(|&g| new.faces().try_get(g).is_some()));
        }
        updated.meshes.remove(&f);
        updated.of.remove(&f);
    }
    for e in removed_edges {
        updated.samples.remove(e);
    }
    settle(new, quality, &mut updated, seeds, BTreeMap::new());
    updated
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::tests::crescent_prism;

    #[test]
    fn a_face_without_a_triangle_takes_samples_as_a_face_that_begins_with_them() {
        // The cap between two arcs, both sampled at their ends alone: no triangle has a side to lead through a new
        // sample. With the middles of both arcs the face is the one triangulated with them from the start, the
        // general case; with that of the nearer arc alone its loop turns over.
        let mut world = World::new();
        let (_, cap) = crescent_prism(&mut world, false);
        let face = world.face(cap);
        let quality = MeshQuality::new(0.05, 0.2);
        let task = || {
            let outline = Outline::new(face);
            handler::of(face.surface(), MakeTask { outline, quality })
        };
        let arcs: Vec<EdgeRef<'_>> = face.lanes().map(|lane| lane.edge()).collect();
        let sampled = |middles: [bool; 2]| -> Samples {
            let of = |(edge, middle): (&EdgeRef<'_>, bool)| {
                let (t0, t1) = (edge.t0(), edge.t1());
                let ts = if middle {
                    vec![t0, (t0 + t1) * 0.5, t1]
                } else {
                    vec![t0, t1]
                };
                (edge.id(), ts.into())
            };
            arcs.iter().zip(middles).map(of).collect()
        };
        let mut late = task();
        late.begin(&sampled([false, false])).expect("two sides on one line");
        assert_eq!(late.advance(&sampled([false, false])), Ok(Vec::new()));
        assert!(late.mesh().triangles.is_empty());
        let both = sampled([true, true]);
        late.advance(&both).expect("the arcs lie apart");
        let mut general = task();
        general.begin(&both).expect("the arcs lie apart");
        general.advance(&both).expect("no new sample");
        assert_eq!(late.mesh(), general.mesh());
        assert_eq!(late.mesh().triangles.len(), 2 * 3);
        // The nearer arc is the first lane of the cap.
        let mut turned = task();
        turned.begin(&sampled([false, false])).expect("two sides on one line");
        assert_eq!(
            turned.advance(&sampled([true, false])),
            Err(TriangulationError::Crossing)
        );
        assert_eq!(task().begin(&sampled([true, false])), Err(TriangulationError::Crossing));
        assert_eq!(task().begin(&sampled([false, true])), Ok(()));
    }
}
