//! Rearranging shells and faces: moving them between bodies and shells, regrouping the shells of a body from the
//! connectivity of its faces, choosing the outer shell, and reversing a shell.

use crate::ids::{BodyId, FaceId, ShellId};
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
        let target = self.bodies.get(to);
        if target.kind == crate::BodyKind::Sheet && !target.shells.is_empty() {
            local_invariant(vec![target.name.clone()], "a sheet has exactly one shell".to_string());
        }
        let from = self.shells.get(shell).body;
        let old = self.bodies.get_mut(from);
        let i = old
            .shells
            .position(shell)
            .expect("a shell is listed at its body, kept by every method");
        old.shells.remove(i);
        self.bodies.get_mut(to).shells.push(shell);
        self.shells.get_mut(shell).body = to;
    }

    /// Makes `shell` the first shell of its body, the outer one; the others keep their order.
    ///
    /// # Cost
    /// O(shells of the body).
    pub fn set_outer_shell(&mut self, shell: ShellId) {
        let body = self.shells.get(shell).body;
        let b = self.bodies.get_mut(body);
        let i = b
            .shells
            .position(shell)
            .expect("a shell is listed at its body, kept by every method");
        b.shells.remove(i);
        b.shells.insert(0, shell);
    }

    /// Moves the face into another shell. That edges then connect two shells is an allowed intermediate state that
    /// `regroup_shells` resolves.
    ///
    /// # Cost
    /// O(1).
    pub fn move_face(&mut self, face: FaceId, to: ShellId) {
        self.shells.get(to);
        self.faces.get_mut(face).shell = to;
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
        let mut parent: Vec<usize> = (0..faces.len()).collect();
        fn root(parent: &mut [usize], mut i: usize) -> usize {
            while parent[i] != i {
                parent[i] = parent[parent[i]];
                i = parent[i];
            }
            i
        }
        for (i, &face) in faces.iter().enumerate() {
            for lane in self.face(face).lanes() {
                let Some(partner) = lane.partner() else {
                    continue;
                };
                let other = partner.r#loop().face().id();
                let j = faces
                    .binary_search(&other)
                    .unwrap_or_else(|_| local_invariant(vec![], "an edge connects two bodies".to_string()));
                let (a, b) = (root(&mut parent, i), root(&mut parent, j));
                if a != b {
                    // The smaller position becomes the root, so the root is the smallest face of the component.
                    parent[a.max(b)] = a.min(b);
                }
            }
        }
        // Components in the order of their smallest face: roots in ascending order of position.
        let roots: Vec<usize> = (0..faces.len()).map(|i| root(&mut parent, i)).collect();
        let mut components: Vec<usize> = roots.clone();
        components.sort_unstable();
        components.dedup();
        let mut assigned: Vec<Option<ShellId>> = vec![None; components.len()];
        let former = self.bodies.get(body).shells.clone();
        let mut unused = Vec::new();
        for shell in former.iter() {
            let smallest = faces.iter().position(|&f| self.faces.get(f).shell == shell);
            let slot = smallest.map(|i| components.binary_search(&roots[i]).expect("every root is a component"));
            match slot {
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
            let c = components.binary_search(&roots[i]).expect("every root is a component");
            self.faces.get_mut(face).shell = shells[c];
        }
        for shell in unused {
            let b = self.bodies.get_mut(body);
            let i = b
                .shells
                .position(shell)
                .expect("a shell is listed at its body, kept by every method");
            b.shells.remove(i);
            self.shells.remove(shell);
        }
        shells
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
    /// # Cost
    /// O(faces of the world) to find the faces, O(lanes of the shell) to reverse them.
    pub fn reverse_shell(&mut self, shell: ShellId) {
        let faces: Vec<FaceId> = self.shell(shell).faces().map(|f| f.id()).collect();
        for face in faces {
            let f = self.faces.get_mut(face);
            f.facing = f.facing.reversed();
            let loops = f.loops.clone();
            for r#loop in loops.iter() {
                let l = self.loops.get_mut(r#loop);
                l.lanes.reverse();
                let lanes = l.lanes.clone();
                for lane in lanes.iter() {
                    let lane = self.lanes.get_mut(lane);
                    lane.direction = lane.direction.reversed();
                }
            }
        }
    }
}
