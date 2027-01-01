//! Rearranging shells and faces: moving them between bodies and shells, regrouping the shells of a body from the
//! connectivity of its faces, choosing the outer shell, and reversing a shell or an edge.

use pm_numerics::DisjointSets;

use crate::ids::{BodyId, EdgeId, FaceId, ShellId};
use crate::objects::{BlendKind, BlendSide};
use crate::world::{World, local_invariant};

impl World {
    /// Moves the shell into another body, appended to its shells; the outer shell of a new body is therefore moved
    /// first. A body left without shells stays; the caller removes it with `remove_body`.
    ///
    /// # Preconditions
    /// A sheet gets no second shell ([`pm_errors::BugKind::LocalInvariant`]).
    ///
    /// # Cost
    /// O(shells of both bodies).
    pub fn move_shell(&mut self, shell: ShellId, to: BodyId) {
        self.check_room_for_shell(to);
        let from = self.shells.get(shell).body;
        self.unlist_shell(from, shell);
        self.bodies.get_mut(to).shells.push(shell);
        self.shells.get_mut(shell).body = to;
    }

    /// Makes `shell` the first shell of its body, the outer one; the others keep their order.
    ///
    /// # Cost
    /// O(shells of the body).
    pub fn set_outer_shell(&mut self, shell: ShellId) {
        let body = self.shells.get(shell).body;
        self.unlist_shell(body, shell);
        self.bodies.get_mut(body).shells.insert(0, shell);
    }

    /// Moves the face into another shell. That edges then connect two shells is an allowed intermediate state that
    /// `regroup_shells` resolves.
    ///
    /// # Cost
    /// O(1).
    pub fn move_face(&mut self, face: FaceId, to: ShellId) {
        self.shells.get(to);
        // Written only where it changes: a write copies the leaf of the arena.
        if self.faces.get(face).shell != to {
            self.faces.get_mut(face).shell = to;
        }
    }

    /// Regroups the shells of the body from the connectivity of its faces: faces connected over edges form a shell.
    /// Which of them is the outer one and which are cavities the caller decides geometrically and arranges with
    /// `move_shell` and `set_outer_shell`.
    ///
    /// 1. The faces of all shells of the body, in the order of their IDs.
    /// 2. Connected components over edges: every face is united with the face of the partner lane of each of its
    ///    lanes (union-find over the positions in that list).
    /// 3. The components ordered by their smallest face ID.
    /// 4. Shells are reused: for every former shell in the order of the body, the component holding its smallest face
    ///    gets it if it has none yet. Components without a shell get a new one; former shells without a component are
    ///    removed.
    /// 5. Every face gets the shell of its component.
    ///
    /// Reusing keeps the ID of a shell that only lost or gained faces, so comparing versions reports it as changed
    /// instead of removed and new. Returns the shells in the order of the components.
    ///
    /// # Cost
    /// O(faces of the world) for the pass, O(lanes of the body · α) for union-find; one allocation for the list of
    /// faces and one for union-find.
    pub fn regroup_shells(&mut self, body: BodyId) -> Vec<ShellId> {
        let faces: Vec<FaceId> = self.body(body).faces().map(|f| f.id()).collect();
        let mut sets = DisjointSets::new(faces.len());
        for (i, &face) in faces.iter().enumerate() {
            for lane in self.face(face).lanes() {
                let Some(partner) = lane.partner() else {
                    continue;
                };
                let other = partner.r#loop().face().id();
                let j = faces.binary_search(&other).unwrap_or_else(|_| {
                    let names = [&self.faces.get(face).name, &self.faces.get(other).name];
                    local_invariant(names, "an edge connects two bodies".to_string())
                });
                // The smaller position becomes the representative, the smallest face of the component.
                sets.union(i, j);
            }
        }
        // Components in the order of their smallest face.
        let component_of = sets.labels();
        let components = component_of.iter().max().map_or(0, |&last| last + 1);
        let mut assigned: Vec<Option<ShellId>> = vec![None; components];
        let former = self.bodies.get(body).shells.clone();
        let mut unused = Vec::new();
        for shell in former.iter() {
            let smallest = faces.iter().position(|&f| self.faces.get(f).shell == shell);
            match smallest.map(|i| component_of[i]) {
                Some(c) if assigned[c].is_none() => assigned[c] = Some(shell),
                _ => unused.push(shell),
            }
        }
        for slot in &mut assigned {
            if slot.is_none() {
                *slot = Some(self.add_shell_unchecked(body));
            }
        }
        let shells: Vec<ShellId> = assigned
            .into_iter()
            .map(|s| s.expect("every component has a shell"))
            .collect();
        for (i, &face) in faces.iter().enumerate() {
            let c = component_of[i];
            // Written only where it changes: a write copies the leaf of the arena, and most faces keep their shell.
            if self.faces.get(face).shell != shells[c] {
                self.faces.get_mut(face).shell = shells[c];
            }
        }
        for shell in unused {
            self.unlist_shell(body, shell);
            self.shells.remove(shell);
        }
        shells
    }

    /// Moves everything of `bodies` into the first of them and regroups its shells as [`World::regroup_shells`] does, for
    /// an operation that joined faces of several bodies. The other bodies stay, without shells. The first body may be a
    /// sheet with several shells then, until the caller gives every piece a body.
    ///
    /// Returns the shells in the order of their smallest face; the first former shell keeps its component, the others
    /// are removed.
    ///
    /// # Preconditions
    /// `bodies` names at least one body, each once; no edge connects a face of them with one of another body.
    ///
    /// # Cost
    /// That of [`World::regroup_shells`] once, and O(shells of the bodies).
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{Circle, Circle2, Curve, Frame, Frame2, PCurve, Plane, Surface};
    /// use pm_naming::{Name, Token};
    /// use pm_numerics::{Vec2, Vec3};
    /// use pm_topology::{BodyKind, Direction, Facing, LaneSpec, LoopSpec, World};
    ///
    /// let mut world = World::new();
    /// let name = Name::numbered(None, Token::Body, 1);
    /// // Two discs above each other, each a sheet.
    /// let discs = [0.0, 5.0].map(|height| {
    ///     let frame = Frame::new(Vec3::new(0.0, 0.0, height), Vec3::Z, Vec3::X).expect("not parallel");
    ///     let plane = Plane::new(frame);
    ///     let body = world.add_body(BodyKind::Sheet, name.clone());
    ///     let shell = world.add_shell(body);
    ///     let circle = Curve::Circle(Circle::new(frame, 2.0));
    ///     let rim = world.add_edge(circle, 0.0, std::f64::consts::TAU, None, None, None, None);
    ///     let pcurve = PCurve::Circle2(Circle2::new(Frame2::new(Vec2::ZERO, Vec2::X, Vec2::Y), 2.0));
    ///     let lanes = vec![LaneSpec { edge: rim, direction: Direction::Along, pcurve }];
    ///     let surface = Surface::Plane(plane);
    ///     world.add_face(shell, surface, Facing::Outward, name.clone(), None, vec![LoopSpec { lanes }]);
    ///     body
    /// });
    /// let shells = world.gather_shells(&discs);
    /// assert_eq!(shells.len(), 2);
    /// assert_eq!(world.body(discs[0]).faces().count(), 2);
    /// assert_eq!(world.body(discs[1]).shells().count(), 0);
    /// ```
    pub fn gather_shells(&mut self, bodies: &[BodyId]) -> Vec<ShellId> {
        let home = bodies[0];
        for &body in &bodies[1..] {
            for shell in self.bodies.get(body).shells.clone().iter() {
                self.unlist_shell(body, shell);
                self.bodies.get_mut(home).shells.push(shell);
                self.shells.get_mut(shell).body = home;
            }
        }
        // All faces in one shell: which of the former ones a component would reuse does not depend on the bodies then.
        let first = self.bodies.get(home).shells.iter().next();
        if let Some(first) = first {
            let faces: Vec<FaceId> = self.body(home).faces().map(|face| face.id()).collect();
            for face in faces {
                self.move_face(face, first);
            }
        }
        self.regroup_shells(home)
    }

    /// Removes `shell` from the list of `body`, without touching the shell itself: the first half of moving it or of
    /// removing it.
    fn unlist_shell(&mut self, body: BodyId, shell: ShellId) {
        let shells = &mut self.bodies.get_mut(body).shells;
        let i = shells
            .position(shell)
            .expect("a shell is listed at its body, kept by every method");
        shells.remove(i);
    }

    /// A new shell for `body`, without the check that a sheet has only one: regrouping may split a sheet before the
    /// caller arranges the pieces into bodies.
    fn add_shell_unchecked(&mut self, body: BodyId) -> ShellId {
        let shell = self.shells.insert(crate::objects::Shell { body });
        self.bodies.get_mut(body).shells.push(shell);
        shell
    }

    /// Reverses every face of the shell without changing its region: switches `facing`, reverses every loop and
    /// switches the direction of every lane. Afterwards every face covers the same part of its surface (loop and side
    /// of view are both reversed), every edge still has one lane `Along` and one `Against`, and every normal points
    /// the other way. Surfaces, curves and parameters stay. `facing` is never changed for a single face, because
    /// the lanes of a single reversed face would run in the same direction as those of its neighbours.
    ///
    /// The sides of a blend are those seen from outside the material, which the reversal turns round: the offsets of a
    /// chamfer and the faces of its edge change places ([`BlendKind::swapped`]), and every lane along a contact curve
    /// records the other side ([`BlendSide::other`]). So each support keeps its offset, and a course keeps the direction
    /// it reads in.
    ///
    /// # Cost
    /// O(faces of the world) to find the faces, O(lanes of the shell) to reverse them.
    pub fn reverse_shell(&mut self, shell: ShellId) {
        let faces: Vec<FaceId> = self.shell(shell).faces().map(|f| f.id()).collect();
        self.reverse_faces(&faces);
    }

    /// Runs the edge the other way: reverses its curve and the curves of its lanes in the parameter planes
    /// ([`pm_geometry::Curve::reversed`], [`pm_geometry::PCurve::reversed`]), exchanges its ends and switches the
    /// direction of each of its lanes. Afterwards every lane runs through the same points in the same direction of
    /// travel, so loops, faces and normals stay as they are, and the sides of a blend too, which are read along the
    /// lanes.
    ///
    /// # Cost
    /// That of the reversed curves: O(1) for analytic ones, a copy of any other.
    pub fn reverse_edge(&mut self, edge: EdgeId) {
        let e = self.edges.get_mut(edge);
        e.curve = e.curve.reversed();
        (e.t0, e.t1) = (-e.t1, -e.t0);
        std::mem::swap(&mut e.start, &mut e.end);
        for lane in e.lanes.into_iter().flatten() {
            let lane = self.lanes.get_mut(lane);
            lane.pcurve = lane.pcurve.reversed();
            lane.direction = lane.direction.reversed();
        }
    }

    /// Reverses the faces `faces` as [`World::reverse_shell`] does those of a shell.
    ///
    /// # Preconditions
    /// `faces` are all faces of one or more shells: a single reversed face would run its lanes in the same direction
    /// as those of its neighbours.
    ///
    /// # Cost
    /// O(lanes of the faces).
    pub(crate) fn reverse_faces(&mut self, faces: &[FaceId]) {
        for &face in faces {
            let f = self.faces.get_mut(face);
            f.facing = f.facing.reversed();
            f.blend = f.blend.as_ref().map(BlendKind::swapped);
            let loops = f.loops.clone();
            for r#loop in loops.iter() {
                let l = self.loops.get_mut(r#loop);
                l.lanes.reverse();
                let lanes = l.lanes.clone();
                for lane in lanes.iter() {
                    let lane = self.lanes.get_mut(lane);
                    lane.direction = lane.direction.reversed();
                    lane.blend_side = lane.blend_side.map(BlendSide::other);
                }
            }
        }
    }
}
