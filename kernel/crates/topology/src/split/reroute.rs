//! Simultaneous changes to Loops. Each oriented use of an Edge belongs
//! to at most one surviving or replacement Lane.

use std::collections::{BTreeMap, BTreeSet};

use crate::world::local_invariant;
use crate::{Direction, EdgeId, FaceId, LaneId, LaneSpec, LoopId, World};
use pm_arena::SmallList;

/// One replacement on an existing Loop. The caller supplies the old interval
/// in Lane order and a continuous chain with the same ends or a whole new Loop.
#[derive(Clone, Debug)]
pub struct LoopReroute {
    /// Face carrying both the old and new Lanes.
    pub face: FaceId,
    /// First Lane to remove.
    pub from: LaneId,
    /// Last Lane to remove, inclusive, possibly before `from` in storage.
    pub to: LaneId,
    /// Oriented replacement on the Surface of the Face.
    pub path: Vec<LaneSpec>,
}

/// A replacement would use an occupied direction. The topology check names
/// the requesting Face and the Edge with conflicting uses before any edits.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct OccupiedLane {
    /// Face requesting the Lane.
    pub face: FaceId,
    /// Edge which would have two Lanes in the same direction.
    pub edge: EdgeId,
}

/// A position of the old list supplies either a kept Lane or the start of
/// a replacement. The other positions of a removed interval supply nothing.
enum Entry {
    Keep(LaneId),
    Start(usize),
}

/// A Loop in its original storage order. Established by marking disjoint runs
/// before the old Lanes are removed.
struct Layout {
    id: LoopId,
    entries: Vec<Option<Entry>>,
}

impl World {
    /// Replaces several disjoint runs of Lanes in one edit, removing the Faces
    /// in `remove` with their Lanes. The new paths can use Edges of those Faces
    /// and Edges released by other runs. Edges losing their last use and their
    /// isolated Vertices are removed after the replacements. The other Lanes
    /// keep their IDs. A path spanning the end of its Loop follows the kept Lanes.
    ///
    /// # Parameters
    /// - `runs` specifies each old Lane interval and its replacement path.
    /// - `remove` names the Faces whose Lanes may be reused by the replacements.
    ///
    /// # Returns
    /// Success after installing every path and retiring all unused topology of the removed runs.
    ///
    /// # Preconditions
    /// All IDs belong to this World. Each run lies on one Loop of its indicated
    /// Face, which stays. The runs are disjoint. Each path is nonempty and
    /// chained. It either joins the ends of its run or replaces a whole Loop
    /// by a closed chain or one ring Edge. The caller supplies the PCurves on
    /// the appropriate Surface.
    ///
    /// # Errors
    /// [`OccupiedLane`] without changing the World if two new Lanes or a
    /// surviving and a new Lane would run the same way on one Edge.
    ///
    /// # Cost
    /// O((L + K) log(K + F + 2)) time and O(L + K) extra space for L old
    /// Lanes in affected Loops and removed Faces, K new Lanes and F Faces
    /// removed. Each Loop is scanned once to locate all run ends.
    ///
    /// # Examples
    /// ```
    /// # use pm_geometry::{Circle, Curve, Cylinder, Frame, Line2, PCurve, Surface};
    /// # use pm_naming::{Name, Token};
    /// # use pm_numerics::{Vec2, Vec3};
    /// # use pm_topology::{BodyKind, Direction, Facing, LaneSpec, LoopSpec, World};
    /// use pm_topology::LoopReroute;
    /// # let name = |n| Name::numbered(None, Token::Extrude, n);
    /// # let frame = |z| Frame::new(Vec3::Z * z, Vec3::Z, Vec3::X).expect("perpendicular axes");
    /// # let mut world = World::new();
    /// # let body = world.add_body(BodyKind::Sheet, name(1));
    /// # let shell = world.add_shell(body);
    /// # let ring = |w: &mut World, z: f64, direction| {
    /// #     let circle = Curve::Circle(Circle::new(frame(z), 1.0));
    /// #     let edge = w.add_edge(circle, 0.0, std::f64::consts::TAU, None, None, None, None);
    /// #     let pcurve = PCurve::Line2(Line2::new(Vec2::new(0.0, z), Vec2::X));
    /// #     LaneSpec { edge, direction, pcurve }
    /// # };
    /// # let lower = ring(&mut world, 0.0, Direction::Along);
    /// # let upper = ring(&mut world, 2.0, Direction::Against);
    /// # let loops = vec![LoopSpec { lanes: vec![lower] }, LoopSpec { lanes: vec![upper] }];
    /// # let mantle = Surface::Cylinder(Cylinder::new(frame(0.0), 1.0));
    /// # let face = world.add_face(shell, mantle, Facing::Outward, name(2), None, loops);
    /// // Shorten the cylinder by moving both single-Lane rims inward.
    /// let paths = [ring(&mut world, 0.5, Direction::Along), ring(&mut world, 1.5, Direction::Against)];
    /// let old: Vec<_> = world.face(face).lanes().map(|lane| lane.id()).collect();
    /// let runs = old.into_iter().zip(paths.clone()).map(|(lane, path)| LoopReroute {
    ///     face, from: lane, to: lane, path: vec![path],
    /// }).collect();
    /// world.try_reroute_loops(runs, &Default::default()).expect("two free rings");
    /// assert_eq!(world.face(face).lanes().map(|lane| lane.spec()).collect::<Vec<_>>(), paths);
    /// ```
    pub fn try_reroute_loops(
        &mut self,
        mut runs: Vec<LoopReroute>,
        remove: &BTreeSet<FaceId>,
    ) -> Result<(), OccupiedLane> {
        let mut changes = BTreeMap::<LoopId, Vec<usize>>::new();
        for (i, run) in runs.iter().enumerate() {
            let id = self.lanes.get(run.from).r#loop;
            if self.loops.get(id).face != run.face || self.lanes.get(run.to).r#loop != id || remove.contains(&run.face)
            {
                local_invariant(
                    [&self.faces.get(run.face).name],
                    "a run belongs to one Loop of a retained Face".to_string(),
                );
            }
            changes.entry(id).or_default().push(i);
        }
        let mut retired = Vec::new();
        let mut layouts = Vec::with_capacity(changes.len());
        for (id, indices) in changes {
            layouts.push(self.layout(id, &runs, &indices, &mut retired));
        }
        self.check_reroute_uses(&runs, remove, &retired)?;

        let mut bare = Vec::new();
        for &face in remove {
            self.retire_face(face, &mut bare);
        }
        for lane in retired {
            self.retire_lane(lane, &mut bare);
        }
        for Layout { id, entries } in layouts {
            let mut list = Vec::new();
            for entry in entries.into_iter().flatten() {
                match entry {
                    Entry::Keep(lane) => list.push(lane),
                    Entry::Start(i) => list.extend(runs[i].path.drain(..).map(|spec| self.create_lane(id, spec))),
                }
            }
            self.loops.get_mut(id).lanes = SmallList::from_slice(&list);
        }
        for edge in bare {
            if self.edges.get(edge).lane_count() == 0 {
                self.remove_edge(edge);
            }
        }
        Ok(())
    }

    /// Mark each Lane once. A wrapping interval keeps its insertion point
    /// at the old first Lane of the run.
    fn layout(&self, id: LoopId, runs: &[LoopReroute], indices: &[usize], retired: &mut Vec<LaneId>) -> Layout {
        let lp = self.loops.get(id);
        let fail = |detail: &str| -> ! { local_invariant([&self.faces.get(lp.face).name], detail.to_string()) };
        let mut ends: BTreeMap<_, _> = indices
            .iter()
            .flat_map(|&i| [(runs[i].from, None), (runs[i].to, None)])
            .collect();
        let mut entries: Vec<_> = lp
            .lanes
            .iter()
            .enumerate()
            .map(|(i, lane)| {
                if let Some(position) = ends.get_mut(&lane) {
                    *position = Some(i);
                }
                Some(Entry::Keep(lane))
            })
            .collect();
        let n = entries.len();
        for &i in indices {
            let run = &runs[i];
            let [from, to] = [run.from, run.to].map(|l| ends[&l].expect("each Lane occurs in its Loop"));
            let count = (to + n - from) % n + 1;
            let (first, last) = self.chain_ends(lp.face, &run.path);
            let ring = run.path.len() == 1 && self.edges.get(first.edge).is_ring();
            let closed = ring || last.end_vertex(self) == first.start_vertex(self);
            let attached =
                self.lane_start(run.from) == first.start_vertex(self) && self.lane_end(run.to) == last.end_vertex(self);
            if (count == n && !closed) || (count != n && (!attached || ring)) {
                fail("a path joins the ends of its run or replaces a whole Loop closed");
            }
            for j in 0..count {
                let Some(Entry::Keep(lane)) = entries[(from + j) % n].take() else {
                    fail("runs in a Loop are disjoint");
                };
                retired.push(lane);
            }
            entries[from] = Some(Entry::Start(i));
        }
        Layout { id, entries }
    }

    /// Record replacements and any old use of each requested direction.
    /// Cancel exactly the old uses in the removal.
    fn check_reroute_uses(
        &self,
        runs: &[LoopReroute],
        remove: &BTreeSet<FaceId>,
        retired: &[LaneId],
    ) -> Result<(), OccupiedLane> {
        let mut claims = BTreeMap::new();
        for run in runs {
            for lane in &run.path {
                let key = (lane.edge, lane.direction == Direction::Along);
                let old = self
                    .edge(lane.edge)
                    .lanes()
                    .find(|l| l.direction() == lane.direction && !remove.contains(&l.face().id()))
                    .map(|l| l.id());
                if claims.insert(key, (run.face, old)).is_some() {
                    return Err(OccupiedLane {
                        face: run.face,
                        edge: lane.edge,
                    });
                }
            }
        }
        for &id in retired {
            let l = self.lanes.get(id);
            if let Some((_, old)) = claims.get_mut(&(l.edge, l.direction == Direction::Along))
                && *old == Some(id)
            {
                *old = None;
            }
        }
        for ((edge, _), (face, old)) in claims {
            if old.is_some() {
                return Err(OccupiedLane { edge, face });
            }
        }
        Ok(())
    }
}
