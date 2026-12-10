//! The first-order motion of the members of the root under the unknowns of a solve of mates: how a free component's
//! pose follows its six unknowns, how a derived pose (a pattern instance, a mirrored component) follows the poses it
//! derives from, and how a gradient by the motion of a member becomes a gradient by the unknowns (the chain rule).
//!
//! Motions are written as spatial twists ξ = (v, ω) in the coordinates of the root: a point p of a moving member
//! moves by dp = v + ω × p, a direction d by dd = ω × d. A gradient of a function by a twist is a covector (gv, gω),
//! df = gv · v + gω · ω.

use pm_numerics::{Mat3, Transform, Vec3};

use crate::pose::Pose;

/// A covector of a twist: the gradient of a scalar by the motion of a member, df = `v` · v + `w` · ω.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub(crate) struct Covector {
    /// The gradient by the translation part.
    pub v: Vec3,
    /// The gradient by the rotation part.
    pub w: Vec3,
}

impl Covector {
    /// Adds the gradient `g` by a point `p` of the member: df = g · dp, dp = v + ω × p.
    pub fn add_point(&mut self, p: Vec3, g: Vec3) {
        self.v = self.v + g;
        self.w = self.w + p.cross(g);
    }

    /// Adds the gradient `h` by a direction `d` of the member: df = h · dd, dd = ω × d.
    pub fn add_direction(&mut self, d: Vec3, h: Vec3) {
        self.w = self.w + d.cross(h);
    }

    /// Adds the gradient `h` by the rotation of the member directly: df = h · ω.
    pub fn add_turn(&mut self, h: Vec3) {
        self.w = self.w + h;
    }

    /// The covector times `factor`.
    pub fn scaled(self, factor: f64) -> Covector {
        Covector {
            v: self.v * factor,
            w: self.w * factor,
        }
    }

    /// The negated covector.
    pub fn negated(self) -> Covector {
        self.scaled(-1.0)
    }
}

/// A linear map of twists that leaves the rotation part independent of the translation part: v' = a·v + b·ω,
/// ω' = c·ω. The adjoint of a rigid motion and every sum and product of adjoints have this form.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct TwistMap {
    a: Mat3,
    b: Mat3,
    c: Mat3,
}

impl TwistMap {
    /// The identity.
    pub const IDENTITY: TwistMap = TwistMap {
        a: Mat3::IDENTITY,
        b: Mat3 { values: [0.0; 9] },
        c: Mat3::IDENTITY,
    };

    /// The adjoint of the rigid motion g(x) = R·x + p, proper or a reflection: the twist of g ∘ exp(ξ) ∘ g⁻¹. With
    /// σ = det R: ω' = σ·R·ω, v' = R·v + p × ω'.
    pub fn adjoint(motion: &Transform) -> TwistMap {
        let r = motion.linear();
        let sigma = if motion.is_mirror() { -1.0 } else { 1.0 };
        let c = r * sigma;
        TwistMap {
            a: r,
            b: Mat3::cross_product(motion.translation()) * c,
            c,
        }
    }

    /// The map of the twist of a carrier to the twist of a motion conjugated by it: for F = D ∘ F₀ ∘ D⁻¹ with D the
    /// change of the carrier, δF·F⁻¹ = ξ − Ad(F)·ξ at F.
    pub fn conjugation(motion: &Transform) -> TwistMap {
        let adjoint = TwistMap::adjoint(motion);
        TwistMap {
            a: Mat3::IDENTITY - adjoint.a,
            b: adjoint.b * -1.0,
            c: Mat3::IDENTITY - adjoint.c,
        }
    }

    /// The map `self` after `first`: twists mapped by `first`, then by `self`.
    pub fn after(&self, first: &TwistMap) -> TwistMap {
        TwistMap {
            a: self.a * first.a,
            b: self.a * first.b + self.b * first.c,
            c: self.c * first.c,
        }
    }

    /// The twist (v, ω) mapped.
    #[cfg(test)]
    pub fn apply(&self, v: Vec3, w: Vec3) -> (Vec3, Vec3) {
        (self.a * v + self.b * w, self.c * w)
    }

    /// The sum of two maps: the twist mapped by each, added.
    pub fn plus(&self, other: &TwistMap) -> TwistMap {
        TwistMap {
            a: self.a + other.a,
            b: self.b + other.b,
            c: self.c + other.c,
        }
    }

    /// The covector of the mapped twist pulled back: g ∘ map, the transpose applied.
    pub fn pull_back(&self, g: Covector) -> Covector {
        Covector {
            v: self.a.transposed() * g.v,
            w: self.b.transposed() * g.v + self.c.transposed() * g.w,
        }
    }
}

/// The stored data of a free component as a solve moves it: the unknowns x = (t, ℓ·ω) ∈ ℝ⁶ give the pose
/// P(x) = translate(c + t) ∘ rotate(exp(ω)) ∘ translate(−c) ∘ P⁰.
///
/// Invariant: `lever` > 0. Established by the solve that collects the component.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Unknown {
    /// The stored pose P⁰.
    pub stored: Pose,
    /// The centre c of the component's box at the stored pose.
    pub centre: Vec3,
    /// The lever ℓ: half the diagonal of the box of its definition.
    pub lever: f64,
}

/// A free component at a value of its six unknowns: its change from the stored pose, and what turns a covector by
/// its twist into the gradient by its unknowns.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Moved {
    /// The change D = translate(c + t) ∘ rotate(exp(ω)) ∘ translate(−c): P(x) = D ∘ P⁰.
    pub change: Transform,
    /// The centre at x, c + t: the point about which ω turns.
    centre: Vec3,
    /// J(ω)ᵀ / ℓ: the rotation part of the twist is J(ω)·du / ℓ.
    turn: Mat3,
}

impl Unknown {
    /// The component at the unknowns `x` (t then ℓ·ω).
    ///
    /// # Preconditions
    /// |ω| < 2π, where the exponential chart is regular.
    pub fn at(&self, x: &[f64]) -> Moved {
        let t = Vec3::new(x[0], x[1], x[2]);
        let omega = Vec3::new(x[3], x[4], x[5]) * (1.0 / self.lever);
        let centre = self.centre + t;
        // R·(p − c) + c + t as R·p + (c + t − R·c): at x = 0 exactly the identity, so the stored pose stays bit for bit.
        let rotation = Mat3::rotation(omega);
        Moved {
            change: Transform::new(rotation, centre - rotation * self.centre),
            centre,
            turn: Mat3::rotation_jacobian(omega).transposed() * (1.0 / self.lever),
        }
    }

    /// The pose at the unknowns `x`.
    ///
    /// # Preconditions
    /// As for [`Unknown::at`].
    pub fn pose_at(&self, x: &[f64]) -> Pose {
        Pose::new(self.stored.motion().then(&self.at(x).change))
    }

    /// The unknowns of the pose `pose`: the inverse of [`Unknown::pose_at`], with |ω| ≤ π.
    pub fn unknowns_of(&self, pose: &Pose) -> [f64; RIGID] {
        let change = self.stored.inverse().motion().then(pose.motion());
        let omega = change.linear().rotation_vector();
        let t = change.apply_point(self.centre) - self.centre;
        let u = omega * self.lever;
        [t.x, t.y, t.z, u.x, u.y, u.z]
    }
}

impl Moved {
    /// The gradient by the six unknowns of a covector by the component's twist, added to `out` (t then ℓ·ω). The
    /// twist of the unknowns is v = dt + (c + t) × w, ω = w with w = J(ω)·du / ℓ.
    pub fn add_gradient(&self, g: Covector, out: &mut [f64]) {
        let by_turn = self.turn * (g.w + g.v.cross(self.centre));
        for k in 0..3 {
            out[k] += g.v[k];
            out[3 + k] += by_turn[k];
        }
    }
}

/// How a member of the root follows the free components: its pose Q = F₁ ∘ … ∘ Fₖ ∘ D_s ∘ P_s ∘ C, each factor
/// Fᵢ = Dᵢ ∘ Fᵢ⁰ ∘ Dᵢ⁻¹ conjugated by the change Dᵢ of its carrier (none for a fixed carrier), D_s the change of
/// the seed (none for a fixed seed), P_s its stored pose and C a constant. A stored component is its own seed without
/// factors; a pattern instance has a factor per direction of its layout, a mirrored component the reflection.
///
/// Invariant: `seed` and the carriers index the unknowns of the solve. Established by the solve that collects it.
#[derive(Clone, Debug)]
pub(crate) struct Derivation {
    /// The free component the member follows rigidly, none if its seed is known.
    pub seed: Option<usize>,
    /// The stored pose of the seed.
    pub seed_pose: Pose,
    /// The factors at the stored poses, outermost first, each with its free carrier.
    pub factors: Vec<(Option<usize>, Transform)>,
    /// The constant C.
    pub constant: Transform,
}

/// The unknowns of a free component, the dimension of the rigid motions: three of its shift, three of its turn.
pub(crate) const RIGID: usize = 6;

/// The number of components a member's motion can depend on: the seed and the carriers of the two directions of a
/// linear pattern.
pub(crate) const DEPENDENCES: usize = 3;

/// The number of components the motion of an operand of a mate can depend on: those of the member it lies in and those
/// of the member of the plane it is mirrored in.
pub(crate) const OPERAND_DEPENDENCES: usize = 2 * DEPENDENCES;

/// The free components a moving thing depends on, at most `N`, each with the map of its twist into the thing's twist.
///
/// Invariant: the first `count` entries are set, each for another component. Established by [`Dependences::add`].
#[derive(Clone, Copy, Debug)]
pub(crate) struct Dependences<const N: usize> {
    entries: [(usize, TwistMap); N],
    count: usize,
}

impl<const N: usize> Dependences<N> {
    /// No dependence: a thing that does not move.
    pub fn none() -> Dependences<N> {
        Dependences {
            entries: [(0, TwistMap::IDENTITY); N],
            count: 0,
        }
    }

    /// The components with the maps of their twists.
    pub fn entries(&self) -> &[(usize, TwistMap)] {
        &self.entries[..self.count]
    }

    /// Adds `map` for the component `k`, to an entry of `k` if there is one.
    ///
    /// # Preconditions
    /// Fewer than `N` other components are held.
    pub fn add(&mut self, k: usize, map: TwistMap) {
        match self.entries[..self.count].iter_mut().find(|(c, _)| *c == k) {
            Some((_, m)) => *m = m.plus(&map),
            None => {
                assert!(self.count < N, "a thing depends on at most {N} components");
                self.entries[self.count] = (k, map);
                self.count += 1;
            }
        }
    }

    /// The dependences of `self`, each map after `map`: of a thing that moves as `map` makes the twist of this one.
    pub fn mapped<const M: usize>(&self, map: &TwistMap, into: &mut Dependences<M>) {
        for &(k, m) in self.entries() {
            into.add(k, map.after(&m));
        }
    }
}

/// A member at the unknowns: its pose, and per free component it depends on the map of that component's twist to
/// the member's.
///
/// Invariant: `dependences` hold each free component the member follows once. Established by [`Derivation::at`].
#[derive(Clone, Copy, Debug)]
pub(crate) struct Placed {
    /// The pose Q.
    pub motion: Transform,
    /// The components the member's twist depends on, with the maps of their twists into it.
    pub dependences: Dependences<DEPENDENCES>,
}

impl Placed {
    /// A member that does not move: the pose `motion`, no dependence.
    pub fn known(motion: Transform) -> Placed {
        Placed {
            motion,
            dependences: Dependences::none(),
        }
    }
}

impl Derivation {
    /// The member at the moved components `moved` (by the index of the unknowns).
    ///
    /// ξ_Q = Σᵢ Ad(F₁ ⋯ Fᵢ₋₁)·(I − Ad(Fᵢ))·ξ(carrier i) + Ad(F₁ ⋯ Fₖ)·ξ(seed).
    ///
    /// # Cost
    /// O(factors), no allocation.
    pub fn at(&self, moved: &[Moved]) -> Placed {
        let change = |k: Option<usize>| k.map_or(Transform::IDENTITY, |k| moved[k].change);
        let mut placed = Placed::known(Transform::IDENTITY);
        // The product F₁ ⋯ Fᵢ so far, and its adjoint.
        let mut product = Transform::IDENTITY;
        let mut outer = TwistMap::IDENTITY;
        for &(carrier, stored) in &self.factors {
            let d = change(carrier);
            let factor = d.inverse().then(&stored).then(&d);
            if let Some(k) = carrier {
                placed.dependences.add(k, outer.after(&TwistMap::conjugation(&factor)));
            }
            product = factor.then(&product);
            outer = TwistMap::adjoint(&product);
        }
        if let Some(k) = self.seed {
            placed.dependences.add(k, outer);
        }
        placed.motion = self
            .constant
            .then(self.seed_pose.motion())
            .then(&change(self.seed))
            .then(&product);
        placed
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The spatial twist that takes `before` to `after` over the step `h`: of after ∘ before⁻¹.
    fn twist_between(before: &Transform, after: &Transform, h: f64) -> (Vec3, Vec3) {
        let delta = before.inverse().then(after);
        let w = delta.linear().rotation_vector() * (1.0 / h);
        let v = delta.translation() * (1.0 / h);
        (v, w)
    }

    fn component(centre: Vec3, lever: f64, stored: Transform) -> Unknown {
        Unknown {
            stored: Pose::new(stored),
            centre,
            lever,
        }
    }

    #[test]
    fn the_adjoint_maps_the_twist_of_a_conjugated_motion() {
        // g ∘ exp(ξ) ∘ g⁻¹ for a small ξ moves a point as the twist Ad(g)·ξ does, for a proper motion and a mirror.
        let xi = (Vec3::new(0.2, -0.1, 0.3), Vec3::new(0.05, 0.1, -0.2));
        let h = 1e-6;
        let small = Transform::new(Mat3::rotation(xi.1 * h), xi.0 * h);
        for g in [
            Transform::from_rotation_about(Vec3::new(1.0, 2.0, 0.5), Vec3::new(0.0, 0.6, 0.8), 0.9),
            Transform::from_reflection(Vec3::new(3.0, -1.0, 2.0), Vec3::new(0.6, 0.0, 0.8)),
        ] {
            let conjugated = g.inverse().then(&small).then(&g);
            let (v, w) = TwistMap::adjoint(&g).apply(xi.0, xi.1);
            for p in [Vec3::ZERO, Vec3::new(4.0, -2.0, 1.0)] {
                let moved = (conjugated.apply_point(p) - p) * (1.0 / h);
                assert!(
                    moved.dist(v + w.cross(p)) < 1e-5,
                    "{moved:?} against {:?}",
                    v + w.cross(p)
                );
            }
        }
    }

    #[test]
    fn the_twist_of_a_component_follows_its_unknowns() {
        let u = component(
            Vec3::new(5.0, 1.0, -2.0),
            12.0,
            Transform::from_rotation(Vec3::new(0.0, 0.0, 1.0), 0.4),
        );
        let x = [1.0, -2.0, 0.5, 3.0, 4.0, -6.0];
        let p = Vec3::new(2.0, 7.0, 1.0);
        let moved = u.at(&x);
        // A scalar f = g · P(x)(p) for a fixed g, by each unknown, against central differences.
        let g = Vec3::new(0.3, -0.8, 0.5);
        let at = |x: &[f64]| g.dot(u.pose_at(x).apply_point(p));
        let point = u.pose_at(&x).apply_point(p);
        let mut covector = Covector::default();
        covector.add_point(point, g);
        let mut gradient = [0.0; 6];
        moved.add_gradient(covector, &mut gradient);
        let h = 1e-6;
        for k in 0..6 {
            let (mut up, mut down) = (x, x);
            up[k] += h;
            down[k] -= h;
            let difference = (at(&up) - at(&down)) / (2.0 * h);
            assert!(
                (gradient[k] - difference).abs() < 1e-7,
                "unknown {k}: {} against {difference}",
                gradient[k]
            );
        }
        let back = u.unknowns_of(&u.pose_at(&x));
        for k in 0..6 {
            assert!((back[k] - x[k]).abs() < 1e-12, "{back:?}");
        }
    }

    #[test]
    fn a_derived_member_moves_with_its_seed_and_its_carriers() {
        // A member Q = F₁ ∘ F₂ ∘ D_s ∘ P_s ∘ C with both factors on free carriers and a free seed: the twist of Q by
        // the twists of the three components matches the motion of its points under a small change of each.
        let units = [
            component(Vec3::new(1.0, 0.0, 0.0), 5.0, Transform::IDENTITY),
            component(Vec3::new(0.0, 3.0, 1.0), 8.0, Transform::from_rotation(Vec3::X, 0.3)),
            component(
                Vec3::new(-2.0, 1.0, 4.0),
                3.0,
                Transform::from_translation(Vec3::new(0.0, 1.0, 0.0)),
            ),
        ];
        let derivation = Derivation {
            seed: Some(0),
            seed_pose: units[0].stored,
            factors: vec![
                (
                    Some(1),
                    Transform::from_rotation_about(Vec3::new(0.0, 2.0, 0.0), Vec3::Z, 0.7),
                ),
                (Some(2), Transform::from_translation(Vec3::new(4.0, 0.0, 1.0))),
            ],
            constant: Transform::from_reflection(Vec3::ZERO, Vec3::X),
        };
        let x = [
            0.1, 0.2, -0.3, 0.4, -0.2, 0.1, 0.0, 0.3, 0.2, -0.5, 0.6, 0.2, 0.5, -0.1, 0.2, 0.3, 0.1, -0.4,
        ];
        let moved_at = |x: &[f64]| -> Vec<Moved> { (0..3).map(|k| units[k].at(&x[6 * k..6 * k + 6])).collect() };
        let placed = derivation.at(&moved_at(&x));
        let h = 1e-6;
        for k in 0..3 {
            let (_, map) = *placed
                .dependences
                .entries()
                .iter()
                .find(|(c, _)| *c == k)
                .expect("depends on each component");
            for j in 0..6 {
                let mut up = x;
                up[6 * k + j] += h;
                let after = derivation.at(&moved_at(&up)).motion;
                let (v, w) = twist_between(&placed.motion, &after, h);
                // The member's twist from the component's, which a step of one unknown makes.
                let before = moved_at(&x)[k].change;
                let stepped = moved_at(&up)[k].change;
                let (cv, cw) = twist_between(&before, &stepped, h);
                let (mv, mw) = map.apply(cv, cw);
                assert!(mw.dist(w) < 1e-4 && mv.dist(v) < 1e-4, "component {k}, unknown {j}");
            }
        }
    }
}
