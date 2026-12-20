//! The samples of the edges that the meshes of a set of faces share, so that the meshes meet at every edge.
//!
//! Every face first decides from its own boundary what it asks of its edges ([`BoundaryRequest`]): the chord at
//! which the polygons of its loops do not cross, and on a strip a sample of every winding loop on its seam. Every
//! edge is then sampled with the finest chord the faces of the set at it ask for, with the samples on the seams of
//! all of them added, and every face of the set is built from these shared samples ([`PlaneRegion::shared`]).
//!
//! A finer polyline brought in by a neighbour can cross another loop of a face where two of its loops lie closer
//! than the chord. Such a face asks again from half its chord, the edges of the faces that asked are sampled anew,
//! and the faces at every edge whose samples changed are built again, round after round, until no face crosses.
//! Every round halves the chord of a face that crossed ([`finer_boundary_chord`]), and at
//! [`FINEST_BOUNDARY_CHORD`](crate::FINEST_BOUNDARY_CHORD) the loops of a valid face cannot cross, so the rounds end.
//!
//! The result is a function of the faces of the set: every round treats all faces that crossed in it together, in
//! the order of their IDs, and the faces of a round are built in parallel slots joined in that order. An update
//! ([`Boundaries::updated`]) lets every face whose chord was lowered ask anew from its own chord, so that it arrives
//! where a decision from scratch would.

use std::cmp::Ordering;
use std::collections::{BTreeMap, BTreeSet};
use std::sync::Arc;

use pm_arena::PersistentMap;
use pm_errors::{Bug, BugKind};
use pm_geometric_algorithms::TriangulationError;
use pm_numerics::{compare_exact, equal_exact, same_parameter, smallest_exact};
use pm_topology::{EdgeId, EdgeRef, FaceId, World};
use pm_trace::Module;

use crate::mesh::MeshQuality;
use crate::tessellate::{BoundaryRequest, EdgeSamples, PlaneRegion, finer_boundary_chord};
use pm_trace::map_slots;

/// The shared samples of the edges of a set of faces.
///
/// Invariants: `requests` holds every face of the set, each as the face asks alone from the chord of the quality,
/// or from a lower one for a face in `lowered`; `samples` holds every edge of these faces, ascending from t0 to t1,
/// sampled at the finest chord the faces of the set at it ask for, with all their samples on seams; with these
/// samples the polygons of no face of the set cross. Established by [`Boundaries::new`] and [`Boundaries::updated`].
///
/// # Cost
/// A request per face (a few words, plus a lane and a parameter per winding loop) and the samples of every edge;
/// an update shares what did not change with the previous version.
#[derive(Clone, Debug, Default)]
pub(crate) struct Boundaries {
    requests: PersistentMap<FaceId, Arc<BoundaryRequest>>,
    samples: PersistentMap<EdgeId, Arc<[f64]>>,
    lowered: BTreeSet<FaceId>,
}

impl Boundaries {
    /// Decides the boundaries of the set `faces` of `world` at `quality` and returns them with the region of every
    /// face of the set, in the order of the IDs.
    ///
    /// # Preconditions
    /// Every face of the set satisfies the preconditions of [`PlaneRegion::new`].
    ///
    /// # Cost
    /// Per face a triangulation of its boundary sampled alone (repeated for every halving of its chord), per edge
    /// its samples once per chord asked for ([`EdgeSamples`]), and per face whose shared samples differ from its own a
    /// second triangulation; the faces and the edges in parallel.
    pub(crate) fn new<'w>(
        world: &'w World,
        faces: &[FaceId],
        quality: MeshQuality,
    ) -> (Boundaries, Vec<(FaceId, PlaneRegion<'w>)>) {
        let asked: Vec<(FaceId, f64)> = faces.iter().map(|&f| (f, quality.chord())).collect();
        Boundaries::asked(world, &asked, quality)
    }

    /// The boundaries as [`Boundaries::new`] decides them, every face of `asked` asking from its chord there instead
    /// of the chord of the quality: a face whose boundary crossed where it was used asks a finer one.
    ///
    /// # Preconditions
    /// As for [`Boundaries::new`]; every chord is positive and at most the chord of `quality`.
    ///
    /// # Cost
    /// As for [`Boundaries::new`].
    pub(crate) fn asked<'w>(
        world: &'w World,
        asked: &[(FaceId, f64)],
        quality: MeshQuality,
    ) -> (Boundaries, Vec<(FaceId, PlaneRegion<'w>)>) {
        let lowered = asked
            .iter()
            .filter(|&&(_, chord)| {
                compare_exact(
                    chord,
                    quality.chord(),
                    "a chord asked for against that of the quality, from which it is halved",
                ) == Ordering::Less
            })
            .map(|&(f, _)| f)
            .collect();
        let mut boundaries = Boundaries {
            lowered,
            ..Boundaries::default()
        };
        let (own, build) = boundaries.ask(world, quality, asked);
        let regions = boundaries.settle(world, quality, own, build);
        (boundaries, regions)
    }

    /// The boundaries of the faces of `new` from these, which belong to all faces of an older version of the same
    /// family: the faces in `touched` (every face whose loops, lanes, edges or vertices can have changed) and every
    /// face whose chord was lowered ask anew, `removed_faces` and `removed_edges` drop out, and the faces whose
    /// shared samples change are built again. Returns the new boundaries and the regions of the faces built, in the
    /// order of their IDs; every other face keeps the region it had. The result is what [`Boundaries::new`] decides
    /// for all faces of `new`.
    ///
    /// # Preconditions
    /// These boundaries hold every face of the older version; every face of `new` that is not in `touched` has the
    /// same loops, lanes, edges and vertices there; as for [`Boundaries::new`].
    ///
    /// # Cost
    /// As for [`Boundaries::new`], for the faces asked and the faces built only.
    pub(crate) fn updated<'w>(
        &self,
        new: &'w World,
        quality: MeshQuality,
        touched: &BTreeSet<FaceId>,
        removed_faces: &[FaceId],
        removed_edges: &[EdgeId],
    ) -> (Boundaries, Vec<(FaceId, PlaneRegion<'w>)>) {
        let mut boundaries = self.clone();
        for f in removed_faces {
            boundaries.requests.remove(f);
            boundaries.lowered.remove(f);
        }
        for e in removed_edges {
            boundaries.samples.remove(e);
        }
        let mut asking = touched.clone();
        asking.append(&mut boundaries.lowered);
        let asked: Vec<(FaceId, f64)> = asking.into_iter().map(|f| (f, quality.chord())).collect();
        let (own, build) = boundaries.ask(new, quality, &asked);
        let regions = boundaries.settle(new, quality, own, build);
        (boundaries, regions)
    }

    /// The shared samples of `edge`, ascending from t0 to t1; none if no face of the set lies at the edge.
    pub(crate) fn samples(&self, edge: EdgeId) -> Option<&[f64]> {
        self.samples.get(&edge).map(|s| &s[..])
    }

    /// Every face of `asked` asks anew from its chord, as a region of the face alone, and the edges of these faces
    /// are sampled anew. Returns the regions of the faces alone, to reuse where the shared samples are their own,
    /// and the faces to build: those that asked and those at an edge whose samples changed.
    fn ask<'w>(
        &mut self,
        world: &'w World,
        quality: MeshQuality,
        asked: &[(FaceId, f64)],
    ) -> (BTreeMap<FaceId, PlaneRegion<'w>>, BTreeSet<FaceId>) {
        // Every edge of a face that asks, at the chord it asks for: once for the regions of the faces alone and the
        // shared samples below, which ask for the same chord unless a neighbour asked for a finer one.
        let wanted: Vec<(EdgeId, f64)> = asked
            .iter()
            .flat_map(|&(f, chord)| world.face(f).lanes().map(move |lane| (lane.edge().id(), chord)))
            .collect();
        let sampled = EdgeSamples::new(world, &wanted, quality.angle());
        let alone = map_slots(Module::Analysis, asked, |&(f, chord)| {
            PlaneRegion::own(world.face(f), quality, chord, &sampled)
        });
        let mut own = BTreeMap::new();
        for (&(f, _), region) in asked.iter().zip(alone) {
            self.requests.set(f, Arc::new(region.request().clone()));
            own.insert(f, region);
        }
        let faces: Vec<FaceId> = asked.iter().map(|&(f, _)| f).collect();
        let (edges, _) = world.edges_and_vertices(&faces);
        let this = &*self;
        let shared = map_slots(Module::Analysis, &edges, |&e| {
            this.shared_samples(world.edge(e), quality, &sampled)
        });
        let mut build: BTreeSet<FaceId> = asked.iter().map(|&(f, _)| f).collect();
        for (&e, samples) in edges.iter().zip(shared) {
            let unchanged = |old: &Arc<[f64]>| {
                equal_exact(
                    &old[..],
                    &samples[..],
                    "samples of one edge, copied from one list and not computed again",
                )
            };
            if self.samples.get(&e).is_some_and(unchanged) {
                continue;
            }
            self.samples.set(e, samples);
            build.extend(self.faces_at(world.edge(e)));
        }
        (own, build)
    }

    /// Builds the faces of `build` from the shared samples, reusing a region of `own` where its samples are the
    /// shared ones; every face that crosses asks again from half its chord, and the faces that changes concern are
    /// built in the next round, until no face crosses. Returns the region of every face built, in the order of the
    /// IDs.
    fn settle<'w>(
        &mut self,
        world: &'w World,
        quality: MeshQuality,
        mut own: BTreeMap<FaceId, PlaneRegion<'w>>,
        mut build: BTreeSet<FaceId>,
    ) -> Vec<(FaceId, PlaneRegion<'w>)> {
        let mut regions = BTreeMap::new();
        loop {
            let mut fresh = Vec::new();
            for f in build {
                regions.remove(&f);
                match own.remove(&f) {
                    Some(region) if region.uses(&self.samples) => {
                        regions.insert(f, region);
                    }
                    _ => fresh.push(f),
                }
            }
            let this = &*self;
            let built = map_slots(Module::Analysis, &fresh, |&f| {
                let request = this.requests.get(&f).expect("every face of the set has a request");
                PlaneRegion::shared(world.face(f), quality, &this.samples, request)
            });
            let mut asked = Vec::new();
            for (f, region) in fresh.into_iter().zip(built) {
                match region {
                    Ok(region) => {
                        regions.insert(f, region);
                    }
                    Err(TriangulationError::Crossing) => {
                        let chord = self
                            .requests
                            .get(&f)
                            .expect("every face of the set has a request")
                            .chord();
                        let finer = finer_boundary_chord(chord).unwrap_or_else(|| {
                            Bug::raise(
                                BugKind::Inconsistent,
                                Module::Analysis,
                                vec![world.face(f).name().clone()],
                                format!("the loops of {f:?} cross with the samples shared with its neighbours"),
                            )
                        });
                        asked.push((f, finer));
                    }
                }
            }
            if asked.is_empty() {
                return regions.into_iter().collect();
            }
            self.lowered.extend(asked.iter().map(|&(f, _)| f));
            (own, build) = self.ask(world, quality, &asked);
        }
    }

    /// The samples of `edge` that its faces in the set share: at the finest chord they ask for (the chord of the
    /// quality without one), with the samples of their seams on it. An inner sample within the parameter resolution
    /// of a sample on a seam gives way to it, so that no two samples lie closer than the resolution; the samples on
    /// the seams themselves stay as their faces asked for them (a face finds its sample on the seam by its value). The
    /// samples at the chord come from `sampled` where it holds the edge at that chord.
    fn shared_samples(&self, edge: EdgeRef<'_>, quality: MeshQuality, sampled: &EdgeSamples) -> Arc<[f64]> {
        let world = edge.world();
        let requests: Vec<&BoundaryRequest> = edge
            .lanes()
            .filter_map(|l| self.requests.get(&l.face().id()))
            .map(|r| &**r)
            .collect();
        let chord = smallest_exact(
            requests.iter().map(|r| r.chord()),
            quality.chord(),
            "chords asked for by the faces, the finest of which serves all; a tie changes nothing",
        );
        let mut ts = sampled.of(edge, chord);
        let mut seams: Vec<f64> = requests.iter().flat_map(|r| r.seam_samples(world, edge.id())).collect();
        // The samples on the seams are found by their values (a face finds its own by its value), so they compare
        // exactly: equal values are the same sample.
        seams.sort_by(|a, b| {
            compare_exact(
                *a,
                *b,
                "samples of one edge, found again by their values: equal values are the same sample",
            )
        });
        seams.dedup();
        for &t in &seams {
            // Within [t0, t1], the samples begin with t0 and end with t1.
            let i = ts.partition_point(|&s| {
                compare_exact(
                    s,
                    t,
                    "samples of one edge, found again by their values: equal values are the same sample",
                ) == Ordering::Less
            });
            if compare_exact(
                ts[i],
                t,
                "samples of one edge, found again by their values: equal values are the same sample",
            ) == Ordering::Equal
            {
                continue;
            }
            let last = ts.len() - 1;
            // A neighbour of t within the resolution that is no sample on a seam; the ends are vertices and stay.
            let near = [i, i - 1]
                .into_iter()
                .find(|&k| k > 0 && k < last && same_parameter(ts[k], t) && !seams.contains(&ts[k]));
            match near {
                Some(k) => ts[k] = t,
                None => ts.insert(i, t),
            }
        }
        ts.into()
    }

    /// The faces of the set at `edge`.
    fn faces_at<'a>(&'a self, edge: EdgeRef<'a>) -> impl Iterator<Item = FaceId> + 'a {
        edge.faces().map(|f| f.id()).filter(|f| self.requests.contains_key(f))
    }
}
