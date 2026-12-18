//! Trace wall cuts on the original Faces before imprinting any of their Loops. At a joint of
//! two pieces the two incidences of the section identify a single station of the wall walk.

use std::collections::{BTreeMap, BTreeSet};

use pm_face_algorithms::Containment;
use pm_face_algorithms::prelude::*;
use pm_geometric_algorithms::GeometricAlgorithmsCurve;
use pm_geometry::{CurveEval, PCurveEval};
use pm_numerics::{DisjointSets, floored_tolerance, same_parameter};
use pm_topology::{Direction, EdgeId, FaceId, LaneId, VertexId, World};

use super::{
    BlendError, FreeNet, ImprintEdge, Link, PiecePlace, PieceRim, SewCut, SewOther, SewPoint, Traced, try_imprint_face,
};

/// An interval inside the wall, with the stations of both ends. The index of the interval
/// in the table of cuts gives its geometry on both the wall and the band.
struct Visit {
    face: FaceId,
    ends: [VertexId; 2],
    rim: Option<LaneId>,
}

impl Visit {
    /// The occupied side of a cut in the old wall. On a coincident boundary
    /// only the old Lane with the retained direction can supply that side.
    fn on_wall(world: &World, traced: &Traced, cut: &SewCut, face: FaceId, ends: [VertexId; 2]) -> Option<Self> {
        let uv = cut.on_other.eval((cut.t0 + cut.t1) / 2.0);
        let f = world.face(face);
        let rim = match f.try_classify(uv)? {
            Containment::Inside => None,
            Containment::Outside => return None,
            Containment::Boundary(pos, _) => {
                let lane = f.lane_at(pos);
                let mut retained = ends;
                if !cut.keeps_left(world, traced, face)? {
                    retained.reverse();
                }
                if retained != [lane.start_vertex()?.id(), lane.end_vertex()?.id()] {
                    return None;
                }
                Some(lane.id())
            }
        };
        Some(Self { face, ends, rim })
    }
}

impl SewCut {
    /// Use the parameter and PCurve of an existing Edge throughout the
    /// coincident interval. Both Curves must cover the whole Edge and the
    /// Edge must also lie on the band within its own tolerance.
    fn follow_rim(&mut self, world: &World, traced: &Traced, id: LaneId) -> Result<(), BlendError> {
        let lane = world.lane(id);
        let f = lane.face().id();
        let edge = lane.edge();
        let tol = floored_tolerance(edge.tolerance());
        let overlap = self
            .curve
            .intersect_curve(
                edge.curve(),
                self.t0,
                self.t1,
                edge.t0(),
                edge.t1(),
                tol + floored_tolerance(self.deviation),
            )
            .map_err(|why| super::failed(traced.pieces[self.piece].edge, super::SewPartner::Edge(edge.id()), why))?;
        let [common] = overlap.overlaps.as_slice() else {
            return Err(self.unclosed(f, 0));
        };
        let (s0, s1) = common.second_range(edge.curve().period());
        if !same_parameter(common.t0, self.t0)
            || !same_parameter(common.t1, self.t1)
            || !same_parameter(s0, edge.t0())
            || !same_parameter(s1, edge.t1())
        {
            return Err(self.unclosed(f, 0));
        }
        let piece = &traced.pieces[self.piece];
        let on_piece = crate::merge::section(edge, (edge.t0(), edge.t1()), &self.surfaces[0], piece.band(), tol)
            .ok_or_else(|| self.unclosed(f, 0))?;
        if !common.same_direction {
            self.ends
                .as_mut()
                .expect("a coincident interval has stations")
                .reverse();
        }
        self.t0 = edge.t0();
        self.t1 = edge.t1();
        self.curve = edge.curve().clone();
        self.on_piece = on_piece;
        self.on_other = lane.pcurve().clone();
        self.deviation = tol;
        self.edge = Some(edge.id());
        Ok(())
    }
}

/// Cuts grouped by the original Face. The direction is that of the Lane bounding the
/// retained material. All imprints on the same Face take effect together.
#[derive(Default)]
pub(super) struct WallTrims {
    uses: BTreeMap<FaceId, BTreeMap<usize, Direction>>,
    existing: BTreeSet<usize>,
}

impl WallTrims {
    /// Follows the cut from contact to contact, with one interval entering and one leaving
    /// each turn. A change of partner on the band or wall joins the participating
    /// Faces, whether the anchors belong to one Loop or several.
    ///
    /// # Preconditions
    /// The cuts are split at the grouped events. No Loop of a wall has been rerouted yet.
    ///
    /// # Errors
    /// An unresolved side, missing partner or ambiguous continuation is an unclosed wall.
    /// A cut into a limit of the fitted band reports that limit.
    ///
    /// # Cost
    /// O(K log K) for K intervals and rim events, plus classification and indexing the wall Lanes.
    pub(super) fn trace(
        world: &World,
        traced: &Traced,
        cuts: &mut [SewCut],
        points: &[SewPoint],
        curves: &[EdgeId],
        links: &[Link],
    ) -> Result<Self, BlendError> {
        let wall = |cut: &SewCut| match cut.other {
            SewOther::Face(f) if traced.sheet.supports.binary_search(&f).is_err() => Some(f),
            _ => None,
        };
        let mut walls = cuts.iter().filter_map(|cut| Some((wall(cut)?, cut.piece)));
        let Some(first) = walls.next() else {
            return Ok(Self::default());
        };
        if walls.all(|f| f == first) {
            return Ok(Self::default());
        }
        let vertex = |i: usize| points[i].vertex.expect("the stations have been grouped");

        let mut visits = BTreeMap::new();
        let mut stations = BTreeMap::new();
        for (k, cut) in cuts.iter().enumerate() {
            let (Some(face), Some(ends)) = (wall(cut), cut.ends) else {
                continue;
            };
            // Between consecutive trim events the open interval has constant containment.
            let ends = ends.map(vertex);
            let Some(visit) = Visit::on_wall(world, traced, cut, face, ends) else {
                continue;
            };
            for v in ends {
                let next = stations.len();
                stations.entry((cut.piece, v)).or_insert(next);
            }
            visits.insert(k, visit);
        }
        // A Vertex can belong to unrelated pieces. Only the two uses of a shared section
        // identify stations. The equivalence also holds through several joints at one Vertex.
        let mut shared = DisjointSets::new(stations.len());
        let join = |shared: &mut DisjointSets, i: usize, v: VertexId| {
            let mut here = traced.rims[i].pieces().filter_map(|p| stations.get(&(p, v)).copied());
            if let (Some(a), Some(b)) = (here.next(), here.next()) {
                shared.union(a, b);
            }
        };
        let mut sections = BTreeMap::new();
        for (i, curve) in traced.sheet.curves.iter().enumerate() {
            if traced.rims[i].uses[1].is_some() {
                for j in [curve.start, curve.end].into_iter().flatten() {
                    join(&mut shared, i, vertex(j));
                }
                sections.entry(curves[i]).or_insert_with(Vec::new).push(i);
            }
        }
        for (j, point) in points.iter().enumerate() {
            if let Some((e, _)) = point.on_edge
                && let Some(here) = sections.get(&e)
            {
                for &i in here {
                    join(&mut shared, i, vertex(j));
                }
            }
        }
        let labels = shared.labels();
        // Only a missing Lane on the band calls for a turn. Consecutive contact pieces
        // cancel at their common station. The wall Lane opposes the band Lane on the cut,
        // so it must start where the contact starts or end where the contact ends.
        let mut contacts = vec![0_isize; stations.len()];
        for (i, curve) in traced.sheet.curves.iter().enumerate() {
            if curve.kind.on_support() {
                for &(piece, direction) in traced.rims[i].uses.iter().flatten() {
                    let (start, end) = direction.ordered(curve.start, curve.end);
                    for (at, sign) in [(start, 1), (end, -1)] {
                        if let Some(j) = at
                            && let Some(&station) = stations.get(&(piece, vertex(j)))
                        {
                            contacts[labels[station]] += sign;
                        }
                    }
                }
            }
        }
        let place = |k: usize, v| labels[stations[&(cuts[k].piece, v)]];
        let mut incident: BTreeMap<_, Vec<usize>> = BTreeMap::new();
        let mut paths = DisjointSets::new(cuts.len());

        for (&k, visit) in &visits {
            for v in visit.ends {
                let hits = incident.entry(place(k, v)).or_default();
                if let Some(&other) = hits.first() {
                    paths.union(k, other);
                }
                hits.push(k);
            }
        }
        // The wall alone determines a walk only if every interior station
        // has exactly one continuation. Index all stations where the rest
        // of the sheet can supply a partner, on either side of each cut.
        let mut transfers = BTreeSet::new();
        let mut continued = BTreeSet::new();
        for link in links {
            if let Some(edge) = world.edges().try_get(link.edge) {
                continued.extend(edge.vertices().map(|v| (link.face, v)));
            }
        }
        for (&k, visit) in &visits {
            for v in visit.ends {
                if continued.contains(&(visit.face, v)) {
                    transfers.insert(place(k, v));
                }
            }
        }
        for cut in cuts.iter() {
            if let (SewOther::Piece(other), Some(ends)) = (cut.other, cut.ends) {
                for piece in [cut.piece, other] {
                    for v in ends.map(vertex) {
                        if let Some(&station) = stations.get(&(piece, v)) {
                            transfers.insert(labels[station]);
                        }
                    }
                }
            }
        }

        let mut active = Vec::new();
        let mut linked = BTreeMap::new();
        let mut components = DisjointSets::new(cuts.len());
        let mut through = Vec::new();
        let mut open = Vec::new();
        for group in paths.groups() {
            let root = group[0];
            if !visits.contains_key(&root) {
                continue;
            }

            let mut attached = 0;
            let mut turns = false;
            let mut terminal = None;
            let mut determined = true;
            for &k in &group {
                let ends = visits[&k].ends;
                for (j, v) in ends.into_iter().enumerate() {
                    let station = place(k, v);

                    determined &= !transfers.contains(&station);
                    match incident[&station].as_slice() {
                        [a, b] => turns |= (visits[a].face, cuts[*a].piece) != (visits[b].face, cuts[*b].piece),
                        [_] if contacts[station] != 0
                            && cuts[k].incidence(world, traced, visits[&k].face, j) == Some(contacts[station]) =>
                        {
                            attached += 1
                        }
                        [_] => determined &= terminal.replace((k, j)).is_none(),
                        _ => determined = false,
                    }
                }
            }
            // An isolated intersection on the back of a wall has no
            // transverse incidence requiring a partner on this band.
            if attached == 0 {
                continue;
            }

            // An imprint partitions a complete Face. Every walk touching
            // that Face must be resolved together, including those on a
            // different Loop. A partial set of imprints would consume the
            // remaining anchors before the continued sections reach them.
            for &k in &group {
                if let Some(other) = linked.insert(visits[&k].face, root) {
                    components.union(root, other);
                }
            }
            if determined && attached == 2 {
                if turns {
                    through.push(root);
                }
                active.push(group);
            } else {
                open.push(root);
                // Only a forced walk with one contact and one unpaired
                // terminal needs the fit at that terminal. A path through
                // an unresolved station may end at another band before it.
                if determined && let Some((k, j)) = terminal {
                    let cut = &cuts[k];
                    let t = [cut.t0, cut.t1][j];
                    let piece = &traced.pieces[cut.piece];
                    let place = piece.locate(cut.on_piece.eval(t), cut.curve.eval(t), cut.deviation);
                    if let PiecePlace::OnRim(PieceRim::End(end)) = place
                        && let Some(failure) = traced.limit(piece.edge, end)
                    {
                        return Err(failure);
                    }
                }
            }
        }
        let mut affected: BTreeSet<_> = through.into_iter().map(|root| components.find(root)).collect();
        for root in open {
            affected.remove(&components.find(root));
        }
        let mut trims = Self::default();
        for group in active {
            if affected.contains(&components.find(group[0])) {
                for k in group {
                    let face = visits[&k].face;
                    let direction = if let Some(id) = visits[&k].rim {
                        cuts[k].follow_rim(world, traced, id)?;
                        trims.existing.insert(k);
                        let lane = world.lane(id);
                        if let Some(other) = lane.partner() {
                            trims
                                .uses
                                .entry(other.face().id())
                                .or_default()
                                .insert(k, lane.direction());
                        }
                        lane.direction()
                    } else {
                        let left = cuts[k]
                            .keeps_left(world, traced, face)
                            .ok_or_else(|| cuts[k].unclosed(face, 0))?;
                        if left { Direction::Along } else { Direction::Against }
                    };
                    trims.uses.entry(face).or_default().insert(k, direction);
                }
            }
        }
        Ok(trims)
    }

    /// On a fully traced wall only the intervals with an opposite use split the band.
    /// Keep every geometric intersection available for the independent material check.
    ///
    /// # Cost
    /// One lookup by Face and one by cut on a traced wall.
    pub(super) fn partitions(&self, k: usize, face: FaceId) -> Option<bool> {
        self.uses.get(&face).map(|uses| uses.contains_key(&k))
    }

    /// Imprints the paired intervals on every affected Face. All cut Lanes of a region must agree
    /// on whether the region stays. Preserve the source of each piece for naming and later rounds.
    ///
    /// # Errors
    /// A cut without a partner on the band or without two distinct sides is an unclosed wall.
    ///
    /// # Cost
    /// One imprint per Face and one pass over its resulting Lanes.
    pub(super) fn imprint(
        self,
        world: &mut World,
        cuts: &[SewCut],
        (imprinted, origin): (&mut BTreeMap<FaceId, Vec<FaceId>>, &mut BTreeMap<FaceId, FaceId>),
        on_paths: &mut BTreeSet<EdgeId>,
        lost: &mut BTreeSet<FaceId>,
        rerouted: &mut BTreeSet<FaceId>,
    ) -> Result<(), BlendError> {
        for (f, intervals) in self.uses {
            let mut directions = BTreeMap::new();
            let mut imprints = Vec::with_capacity(intervals.len());
            for (k, direction) in intervals {
                let cut = &cuts[k];
                let edge = cut.edge.expect("a cut on a wall is an Edge");
                if cut.own.is_none() {
                    return Err(BlendError::Unclosed(f, None));
                }
                directions.insert(edge, direction);
                if self.existing.contains(&k) {
                    continue;
                }
                imprints.push(ImprintEdge {
                    edge,
                    pcurve: cut.on_other.clone(),
                });
            }
            let pieces =
                try_imprint_face(world, f, &imprints, FreeNet::Refused).map_err(|_| BlendError::Unclosed(f, None))?;
            for &g in &pieces {
                origin.insert(g, f);
                let mut sides = world
                    .face(g)
                    .lanes()
                    .filter_map(|l| directions.get(&l.edge().id()).map(|&d| d == l.direction()));
                let keep = sides.next().ok_or(BlendError::Unclosed(f, None))?;
                if sides.any(|other| other != keep) {
                    return Err(BlendError::Unclosed(f, None));
                }
                if keep {
                    rerouted.insert(g);
                } else {
                    lost.insert(g);
                }
            }
            imprinted.insert(f, pieces);
            on_paths.extend(directions.into_keys());
        }
        Ok(())
    }
}
