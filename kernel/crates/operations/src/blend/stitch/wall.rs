//! Directed sections of an original wall. The two sides of each section are its old
//! rim and the oriented uses incident on the band. Each new use has one opposite Lane.

use std::collections::{BTreeMap, BTreeSet};

use pm_face_algorithms::Containment;
use pm_face_algorithms::prelude::*;
use pm_geometry::PCurveEval;
use pm_numerics::{DisjointSets, SimplePaths, directed_paths, simple_rings};
use pm_topology::{Direction, EdgeId, FaceId, LaneId, VertexId, World};

use super::{Link, RerouteTables, SewCut, SewOther, SewPoint};

/// Mark the sector in which a rim Edge can expose a continued wall to a band of the size `size`.
pub(super) fn add_sector(grows: &mut [bool; 2], edge: pm_topology::EdgeRef<'_>, size: f64) {
    if let Some(convex) = super::growing_band(edge, size) {
        grows[usize::from(convex)] = true;
    }
}

/// Which wedges can expose material along the removed rim to a band of the size `size`. The entry for a convex
/// band is set by a concave rim and conversely. A smooth joint exposes no sector.
pub(super) fn growth(world: &World, from: LaneId, to: LaneId, strips: &BTreeSet<EdgeId>, size: f64) -> [bool; 2] {
    let mut grows = [false; 2];
    let mut lane = world.lane(from);
    loop {
        let edge = lane.edge();
        if strips.contains(&edge.id()) {
            add_sector(&mut grows, edge, size);
        }
        if lane.id() == to {
            return grows;
        }
        lane = lane.next();
    }
}

/// One potential wall Lane with its incident stations in traversal order.
struct Use {
    interval: usize,
    along: bool,
    ends: [usize; 2],
}

/// The wall section before the Loop is changed. Each station represents a shared Vertex.
/// The connected stretches of a continued Surface need a bounding part of the old rim
/// or a continuation supplied by the trace.
#[derive(Default)]
pub(super) struct WallSection {
    grows: [bool; 2],
    nodes: BTreeMap<VertexId, usize>,
    uses: Vec<Use>,
    outside: Vec<Use>,
    anchors: Vec<usize>,
}

impl WallSection {
    /// Start a section with the exposed sides of its original strip.
    pub(super) fn new(grows: [bool; 2]) -> Self {
        Self {
            grows,
            ..Self::default()
        }
    }

    fn station(&mut self, vertex: VertexId) -> usize {
        let next = self.nodes.len();
        *self.nodes.entry(vertex).or_insert(next)
    }

    /// Adds an oriented interval of the traced rim, or a link joining two walls.
    pub(super) fn link(&mut self, interval: usize, vertices: [VertexId; 2], direction: Option<Direction>) {
        let [a, b] = vertices.map(|v| self.station(v));
        self.anchors.extend([a, b]);
        for (dir, ends) in [(Direction::Along, [a, b]), (Direction::Against, [b, a])] {
            if direction.is_none_or(|d| d == dir) {
                self.uses.push(Use {
                    interval,
                    along: dir == Direction::Along,
                    ends,
                });
            }
        }
    }

    /// A cut in a Face bounds the part away from the wedge. On the continuation of
    /// that Face the section of the wedge itself is exposed. An interval at a rim
    /// can participate on either side consistent with the incident section.
    pub(super) fn cut(
        &mut self,
        world: &World,
        tables: &RerouteTables<'_>,
        face: FaceId,
        interval: usize,
        cut: &SewCut,
        vertices: [VertexId; 2],
    ) {
        let traced = tables.traced;
        let Some(other) = cut.own else { return };
        let Some(location) = world
            .face(face)
            .try_classify(cut.on_other.eval((cut.t0 + cut.t1) / 2.0))
        else {
            return;
        };
        let Some(left) = cut.keeps_left(world, traced, face) else {
            return;
        };
        let [a, b] = vertices.map(|v| self.station(v));
        for (dir, ends) in [(Direction::Along, [a, b]), (Direction::Against, [b, a])] {
            if !world
                .edge(other)
                .lanes()
                .any(|lane| lane.direction() != dir && !tables.excluded.contains(&lane.face().id()))
            {
                continue;
            }
            let along = dir == Direction::Along;
            let candidate = Use { interval, along, ends };
            if left == along {
                if location != Containment::Outside {
                    self.uses.push(candidate);
                }
            } else if location != Containment::Inside {
                if self.grows[usize::from(traced.pieces[cut.piece].convex)] {
                    self.anchors.extend(ends);
                }
                self.outside.push(candidate);
            }
        }
    }

    /// Join the intervals of a continued section to the attachments that bound it.
    fn attach(&mut self) {
        let n = self.nodes.len();
        let mut sets = DisjointSets::new(n + 1);
        for at in self.anchors.drain(..) {
            sets.union(at, n);
        }
        for u in &self.outside {
            sets.union(u.ends[0], u.ends[1]);
        }
        let bound = sets.find(n);
        self.uses
            .extend(self.outside.drain(..).filter(|u| sets.find(u.ends[0]) == bound));
    }

    /// The arc from one anchor to the other, or none if the side and partner
    /// observations do not determine a unique sequence of intervals.
    ///
    /// # Cost
    /// Linear in the indexed intervals, including detours. A closed section
    /// indexes its distinct intervals and stations in O(K log K) time for K uses.
    pub(super) fn between(mut self, start: VertexId, end: VertexId) -> Option<Vec<(usize, bool)>> {
        let first = self.station(start);
        let last = self.station(end);
        self.attach();
        if first == last {
            return self.circuit(&BTreeSet::from([first]), &BTreeSet::new(), Some(first));
        }
        let arcs: Vec<_> = self.uses.iter().map(|u| (u.ends[0], u.ends[1])).collect();
        let SimplePaths::Unique(path) = directed_paths(self.nodes.len(), &arcs, first, last) else {
            return None;
        };
        Some(
            path.into_iter()
                .map(|i| (self.uses[i].interval, self.uses[i].along))
                .collect(),
        )
    }

    /// The closed section replacing a whole Loop. Require every orientation of the
    /// circuit to agree with the band and all surviving stations on the old rim to
    /// identify this same Loop. Neither the first cut nor the first station owns it.
    pub(super) fn closed(mut self, world: &World, from: LaneId) -> Option<Vec<(usize, bool)>> {
        self.attach();
        let lane = world.lane(from);
        let mut here = BTreeSet::new();
        let mut elsewhere = BTreeSet::new();
        for l in lane.face().lanes() {
            if let Some(i) = l.start_vertex().and_then(|v| self.nodes.get(&v.id())) {
                if l.r#loop().id() == lane.r#loop().id() {
                    here.insert(*i);
                } else {
                    elsewhere.insert(*i);
                }
            }
        }
        self.circuit(&here, &elsewhere, None)
    }

    /// The one directed circuit on these stations. An attachment at a specified
    /// station fixes the start of the traversal, even if a different interval
    /// comes first in the table. The two orientations of a link are one Edge.
    fn circuit(
        self,
        here: &BTreeSet<usize>,
        elsewhere: &BTreeSet<usize>,
        start: Option<usize>,
    ) -> Option<Vec<(usize, bool)>> {
        struct Span {
            interval: usize,
            ends: (usize, usize),
            allowed: [bool; 2],
        }
        let mut spans = BTreeMap::new();
        for u in self.uses {
            let [a, b] = u.ends;
            let span = spans.entry(u.interval).or_insert_with(|| Span {
                interval: u.interval,
                ends: if u.along { (a, b) } else { (b, a) },
                allowed: [false; 2],
            });
            span.allowed[usize::from(u.along)] = true;
        }
        let spans: Vec<_> = spans.into_values().collect();
        let edges: Vec<_> = spans.iter().map(|s| Some(s.ends)).collect();
        let mut unique = None;
        for ring in simple_rings(self.nodes.len(), &edges) {
            let mut stations = BTreeSet::new();
            for &(i, _) in &ring {
                let (a, b) = spans[i].ends;
                stations.extend([a, b]);
            }
            if !stations.is_disjoint(elsewhere) || !here.is_subset(&stations) {
                continue;
            }
            for flip in [false, true] {
                if !ring.iter().all(|&(i, d)| spans[i].allowed[usize::from(d != flip)]) {
                    continue;
                }
                if unique.is_some() {
                    return None;
                }
                let mut path = ring.clone();
                if flip {
                    path.reverse();
                }
                if let Some(first) = start {
                    let offset = path.iter().position(|&(i, d)| {
                        let (a, b) = spans[i].ends;
                        (if d != flip { a } else { b }) == first
                    })?;
                    path.rotate_left(offset);
                }
                unique = Some(path.into_iter().map(|(i, d)| (spans[i].interval, d != flip)).collect());
            }
        }
        unique
    }
}

/// Intervals of one wall, indexed both by the source Face and by connected
/// component. A cut has its original index. A link follows the cuts.
#[derive(Default)]
pub(super) struct Intervals {
    all: Vec<usize>,
    ends: BTreeMap<usize, [VertexId; 2]>,
    groups: Vec<Vec<usize>>,
    at: BTreeMap<VertexId, usize>,
}

impl Intervals {
    /// Collect all crossings and continuations at the stations fixed by tracing.
    ///
    /// # Preconditions
    /// Open cuts have a grouped Vertex at each end. All splits are complete.
    ///
    /// # Cost
    /// O(K log K) time and O(K) storage for K intervals. Each component stores
    /// only indices into the common tables of cuts and links.
    pub(super) fn index(world: &World, cuts: &[SewCut], links: &[Link], points: &[SewPoint]) -> BTreeMap<FaceId, Self> {
        let mut walls = BTreeMap::<FaceId, Self>::new();
        for (k, c) in cuts.iter().enumerate() {
            if let SewOther::Face(f) = c.other {
                let wall = walls.entry(f).or_default();
                wall.all.push(k);
                if let Some(ends) = c.ends {
                    wall.ends.insert(
                        k,
                        ends.map(|i| points[i].vertex.expect("the stations have been grouped")),
                    );
                }
            }
        }
        for (j, link) in links.iter().enumerate() {
            let Some(edge) = world.edges().try_get(link.edge) else {
                continue;
            };
            let k = cuts.len() + j;
            let wall = walls.entry(link.face).or_default();
            wall.all.push(k);
            if let (Some(a), Some(b)) = (edge.start(), edge.end()) {
                wall.ends.insert(k, [a, b]);
            }
        }
        for wall in walls.values_mut() {
            let mut sets = DisjointSets::new(wall.all.len());
            for (i, k) in wall.all.iter().enumerate() {
                if let Some(vertices) = wall.ends.get(k) {
                    for &v in vertices {
                        if let Some(j) = wall.at.insert(v, i) {
                            sets.union(i, j);
                        }
                    }
                }
            }
            wall.groups = sets.groups();
            let mut labels = vec![0; wall.all.len()];
            for (j, group) in wall.groups.iter_mut().enumerate() {
                for i in group {
                    labels[*i] = j;
                    *i = wall.all[*i];
                }
            }
            for i in wall.at.values_mut() {
                *i = labels[*i];
            }
        }
        walls
    }

    /// Intervals reachable from a given anchor, or all intervals for a whole Loop.
    pub(super) fn incident(&self, anchor: Option<VertexId>) -> &[usize] {
        match anchor {
            None => &self.all,
            Some(v) => self.at.get(&v).map_or(&[], |&i| self.groups[i].as_slice()),
        }
    }

    /// The two stations in native parameter order. A ring has no stations.
    pub(super) fn ends(&self, k: usize) -> Option<[VertexId; 2]> {
        self.ends.get(&k).copied()
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use pm_numerics::Vec3;

    #[test]
    fn only_a_second_oriented_continuation_can_make_a_section_ambiguous() {
        let mut world = World::new();
        let [a, b, c, dead] = [Vec3::ZERO, Vec3::X, Vec3::Y, Vec3::Z].map(|p| world.add_vertex(p, None, None));
        for reverse in [false, true] {
            let path = |direct: Direction, end| {
                let mut section = WallSection::default();
                let mut intervals = [
                    (0, [b, a], Some(direct)),
                    (1, [a, c], Some(Direction::Along)),
                    (2, [b, c], None),
                ];
                if reverse {
                    intervals.reverse();
                }
                for (i, pair, direction) in intervals {
                    section.link(i, pair, direction);
                }
                section.between(a, end)
            };
            assert_eq!(path(Direction::Along, b), Some(vec![(1, true), (2, false)]));
            assert_eq!(path(Direction::Against, b), None);
            assert_eq!(path(Direction::Against, dead), None);
        }
    }

    #[test]
    fn a_section_has_no_route_into_an_isolated_component_even_with_many_parallel_cuts() {
        let mut world = World::new();
        let [a, b, dead] = [Vec3::ZERO, Vec3::X, Vec3::Y].map(|p| world.add_vertex(p, None, None));
        let mut section = WallSection::default();
        for k in 0..40 {
            section.link(k, [a, b], None);
        }
        assert_eq!(section.between(a, dead), None);
    }

    #[test]
    fn a_continued_wall_must_have_a_bounding_section_through_every_split() {
        let mut world = World::new();
        let [a, b, c, d] = [Vec3::ZERO, Vec3::X, Vec3::Y, Vec3::Z].map(|p| world.add_vertex(p, None, None));
        for anchored in [false, true] {
            let mut section = WallSection::default();
            let [u, v, w] = [a, b, c].map(|p| section.station(p));
            section.outside.push(Use {
                interval: 0,
                ends: [u, v],
                along: true,
            });
            section.outside.push(Use {
                interval: 1,
                ends: [v, w],
                along: true,
            });
            if anchored {
                section.link(2, [c, d], Some(Direction::Along));
            }
            assert_eq!(section.between(a, c), anchored.then_some(vec![(0, true), (1, true)]));
        }
    }

    #[test]
    fn the_incident_intervals_of_two_returns_do_not_share_their_endpoints() {
        let mut world = World::new();
        let [a, b, c, d, e] =
            [Vec3::ZERO, Vec3::X, Vec3::Y, Vec3::Z, Vec3::X + Vec3::Y].map(|p| world.add_vertex(p, None, None));
        let mut section = WallSection::default();
        for (i, pair) in [[a, b], [d, e], [c, a], [b, c]].into_iter().enumerate() {
            section.link(i, pair, Some(Direction::Along));
        }
        section.link(4, [b, d], None);
        assert_eq!(section.between(b, b), Some(vec![(3, true), (2, true), (0, true)]));
        let mut spur = WallSection::default();
        spur.link(4, [b, d], None);
        assert!(spur.between(b, b).is_none());
    }
}
