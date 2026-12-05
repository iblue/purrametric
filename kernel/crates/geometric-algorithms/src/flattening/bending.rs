//! The patches of a flattening bent part of the way from their surfaces into the flat, through shapes that keep every
//! length: what is shown between the Faces and the flat when a sketch on them is unwrapped or wrapped.
//!
//! **Families.** A patch bends within the family of its surface, pinned at a point p and the ruling through it (the line
//! of the surface along which its tangent plane is constant), at the stage s from 0 to 1:
//! - a plane does not bend;
//! - a cylinder of radius r becomes the cylinder of radius r / (1 − s) tangent to it along the ruling through p: the
//!   angle about its axis is (1 − s) times that about the cylinder's, the length along the axis is kept;
//! - a cone of half angle α becomes the cone with the same apex tangent to it along the ruling through p, of the half
//!   angle α_s with cot α_s = (1 − s) · cot α: the distance from the apex is kept, and so is the angle in the
//!   development, the angle about the axis times sin α_s.
//!
//! Each shape keeps every length of the patch; s = 0 is the surface, s = 1 its development in the tangent plane along
//! the ruling through p. A patch whose development is computed has no such family in closed form, and the flattening
//! then has no bending.
//!
//! **Placement.** The patch of the origin is pinned at the origin and stays: at s = 1 it lies in the tangent plane
//! there, where the flat lies laid into the plane of a sketch. Every other patch is reached through the joins on the
//! main turn, breadth first from the origin, pinned at the middle of the join it is reached through, and moved rigidly
//! so that there its point and the images of the directions of the flat are those of the patch it is reached from. The
//! two stay joined along the join at every stage: joins of patches with developments in closed form run along a ruling
//! of both, or between two patches of one surface, which bend alike.
//!
//! **Turns.** Where the flat goes around, the motion R_s carries the bent main turn onto the bent next turn, as R
//! carries the main turn onto the next in the flat: R_0 is the identity, R_1 is R in the tangent plane at the origin.
//! It carries the bent frame (the point and the images of the directions of the flat) at one side of where the main
//! turn ends onto the bent frame at the other side: at a join across turns, or at the window of a patch that winds.
//!
//! **Cost.** Building it walks the joins once; each stage places every patch with two evaluations of its bent map, and
//! a point then costs one evaluation of the family (a sine and a cosine) and a rigid motion.

use std::cmp::Ordering;
use std::collections::VecDeque;

use pm_geometry::{Development, PCurveEval, Surface, SurfaceEval};
use pm_numerics::{Mat3, Transform, Vec2, Vec3, compare_exact, sin_cos, sinc, sqrt};

use super::Flattening;

/// The family a patch bends in (module doc), with the quantities of its development that its shapes need.
#[derive(Clone, Copy, Debug, PartialEq)]
enum Family {
    /// A plane: it does not bend.
    Plane,
    /// A cylinder of the radius r.
    Cylinder { radius: f64 },
    /// A cone with the radius r at v = 0 and the half angle α, by sin α.
    Cone { radius: f64, sin_half_angle: f64 },
}

/// The ruling a patch is pinned at: the parameters of the point p and the frame of the surface there.
///
/// Invariant: `along_u`, `ruling` and `inward` are orthonormal; `along_u` and `ruling` are the directions of S_u and S_v
/// at p, `inward` the normal of the tangent plane towards the side the surface curves to (for a plane either side).
/// Established by [`Bending::pin`].
#[derive(Clone, Copy, Debug, PartialEq)]
struct Pin {
    uv: Vec2,
    point: Vec3,
    along_u: Vec3,
    ruling: Vec3,
    inward: Vec3,
    /// +1 or −1 up to rounding: the normal out of the patch is `outward` times the direction of S_u × S_v.
    outward: f64,
}

/// How a patch is held: the patch it is held to, and the parameters of the point of their join on each.
#[derive(Clone, Copy, Debug, PartialEq)]
struct Link {
    parent: usize,
    on_parent: Vec2,
    on_self: Vec2,
}

/// Where the main turn ends: a point of one patch, and where the same point of the surfaces lies on the turn `turn`
/// (±1), as a point of the same or another patch.
#[derive(Clone, Copy, Debug, PartialEq)]
struct TurnLink {
    from: (usize, Vec2),
    to: (usize, Vec2),
    turn: i32,
}

/// The patches of a flattening bending into the flat (module doc).
///
/// Invariant: one family, one pin and one link per patch, the link none exactly for the patch of the origin; `order`
/// lists every patch once, each after the patch it is held to. Established by [`Flattening::bending`].
#[derive(Clone, Debug, PartialEq)]
pub struct Bending<'a> {
    flattening: &'a Flattening,
    families: Vec<Family>,
    pins: Vec<Pin>,
    links: Vec<Option<Link>>,
    order: Vec<usize>,
    turn: Option<TurnLink>,
}

/// The patches at one stage of their bending (module doc).
///
/// Invariant: one rigid motion per patch. Established by [`Bending::at`].
#[derive(Clone, Debug, PartialEq)]
pub struct BentFlat<'b, 'a> {
    bending: &'b Bending<'a>,
    stage: f64,
    moves: Vec<Transform>,
    next_turn: Option<Transform>,
}

impl Flattening {
    /// The bending of the patches from their surfaces into the flat (module doc); none if a patch is not developed in
    /// closed form: one with a computed development or a map of least strain, and one on a torus, whose map changes
    /// lengths, has no family of shapes that keeps them.
    ///
    /// # Cost
    /// O(patches + joins), one evaluation of the surface per patch.
    pub fn bending(&self) -> Option<Bending<'_>> {
        let families = (0..self.patches.len())
            .map(|f| match (&self.maps[f].development, &self.patches[f].surface) {
                (Development::Plane, _) => Some(Family::Plane),
                (Development::Strip { .. }, Surface::Cylinder(cylinder)) => Some(Family::Cylinder {
                    radius: cylinder.radius(),
                }),
                (Development::Sector { .. }, Surface::Cone(cone)) => Some(Family::Cone {
                    radius: cone.radius(),
                    sin_half_angle: sin_cos(cone.half_angle()).0,
                }),
                (
                    Development::Strip { .. }
                    | Development::Sector { .. }
                    | Development::Computed(_)
                    | Development::Strained(_),
                    _,
                ) => None,
            })
            .collect::<Option<Vec<Family>>>()?;
        let origin = self.origin;
        let mut links: Vec<Option<Link>> = vec![None; self.patches.len()];
        let mut reached = vec![false; self.patches.len()];
        reached[origin.patch] = true;
        let mut order = vec![origin.patch];
        let mut queue = VecDeque::from([origin.patch]);
        while let Some(f) = queue.pop_front() {
            for (j, join) in self.joins.iter().enumerate() {
                if self.join_turns[j] != 0 {
                    continue;
                }
                for (near, far) in [(0, 1), (1, 0)] {
                    let (g, h) = (join.sides[near].0, join.sides[far].0);
                    if g == f && !reached[h] {
                        reached[h] = true;
                        links[h] = Some(Link {
                            parent: f,
                            on_parent: self.join_point(j, near),
                            on_self: self.join_point(j, far),
                        });
                        order.push(h);
                        queue.push_back(h);
                    }
                }
            }
        }
        assert!(
            reached.iter().all(|&r| r),
            "the joins on the main turn connect every patch of a flattening to the origin's"
        );
        let pins = (0..self.patches.len())
            .map(|f| {
                let uv = links[f].map_or(origin.uv, |link| link.on_self);
                Bending::pin(self, f, families[f], uv)
            })
            .collect();
        Some(Bending {
            flattening: self,
            families,
            pins,
            links,
            order,
            turn: self.turn_link(),
        })
    }

    /// The parameters of the middle of side `k` of join `j`, on its patch.
    fn join_point(&self, j: usize, k: usize) -> Vec2 {
        let (p, l, i) = self.joins[j].sides[k];
        let lane = &self.patches[p].loops[l][i];
        lane.pcurve.eval((lane.range.0 + lane.range.1) * 0.5)
    }

    /// Where the main turn ends (module doc): at a join across turns, whose second side moved by R^k lies on its first;
    /// otherwise at the window of a patch that winds, whose point one period on lies on the turn of the window. None
    /// where the flat does not go around.
    fn turn_link(&self) -> Option<TurnLink> {
        self.turns.motion()?;
        let across = (0..self.joins.len())
            .find(|&j| self.join_turns[j] != 0)
            .map(|j| TurnLink {
                from: (self.joins[j].sides[1].0, self.join_point(j, 1)),
                to: (self.joins[j].sides[0].0, self.join_point(j, 0)),
                turn: self.join_turns[j],
            });
        across.or_else(|| {
            self.maps.iter().enumerate().find_map(|(f, map)| {
                let window = map.window?;
                let at = self.origin_or_inside(f);
                let on = at.with_component(window.axis, at.component(window.axis) + window.period);
                Some(TurnLink {
                    from: (f, at),
                    to: (f, on),
                    turn: window.turn,
                })
            })
        })
    }

    /// A point of patch `f` to start from: the origin on its patch, the middle of the start of the window on another.
    fn origin_or_inside(&self, f: usize) -> Vec2 {
        if f == self.origin.patch {
            return self.origin.uv;
        }
        let window = self.maps[f].window.expect("a patch that winds has a window");
        self.regions[f].middle().with_component(window.axis, window.start)
    }
}

impl<'a> Bending<'a> {
    /// The pin of patch `f` of the family `family` at `uv` (see [`Pin`]).
    fn pin(flattening: &Flattening, f: usize, family: Family, uv: Vec2) -> Pin {
        let surface = &flattening.patches[f].surface;
        let d = surface.derivatives(uv.x, uv.y, 2);
        let along_u = d
            .at(1, 0)
            .normalized()
            .expect("a surface with a development is regular");
        let ruling = d
            .at(0, 1)
            .normalized()
            .expect("a surface with a development is regular");
        let normal = along_u.cross(ruling);
        // Across the ruling the surface curves to the side of its second derivative along u, less the parts of it
        // along the tangent plane; a plane does not bend, and either side serves.
        let inward = match family {
            Family::Plane => normal,
            Family::Cylinder { .. } | Family::Cone { .. } => {
                let second = d.at(2, 0);
                (second - along_u * second.dot(along_u) - ruling * second.dot(ruling))
                    .normalized()
                    .expect("a cylinder and a cone curve across their rulings")
            }
        };
        let out = surface.normal(uv.x, uv.y);
        let out = if flattening.patches[f].against { -out } else { out };
        Pin {
            uv,
            point: d.at(0, 0),
            along_u,
            ruling,
            inward,
            outward: normal.dot(out),
        }
    }

    /// The flattening it bends.
    pub fn flattening(&self) -> &'a Flattening {
        self.flattening
    }

    /// The patches at the stage `stage` (module doc): 0 where they lie on their surfaces, 1 in the tangent plane at the
    /// origin as the flat lies there.
    ///
    /// # Preconditions
    /// 0 ≤ `stage` ≤ 1.
    ///
    /// # Cost
    /// O(patches): two evaluations of the bent map of each patch and of the frames where the main turn ends.
    pub fn at(&self, stage: f64) -> BentFlat<'_, 'a> {
        assert!(
            compare_exact(stage, 0.0, "a stage as given") != Ordering::Less
                && compare_exact(stage, 1.0, "a stage as given") != Ordering::Greater,
            "a stage of the bending lies in [0, 1], not {stage}"
        );
        let mut moves = vec![Transform::IDENTITY; self.pins.len()];
        for &f in &self.order {
            if let Some(link) = self.links[f] {
                let held_to = self.frame(stage, &moves, link.parent, link.on_parent, [Vec2::X, Vec2::Y]);
                let own = self.frame(stage, &moves, f, link.on_self, [Vec2::X, Vec2::Y]);
                moves[f] = held_to.then_after(&own);
            }
        }
        let next_turn = self.turn.map(|link| {
            let r = self.flattening.turns.power(link.turn);
            let from = self.frame(stage, &moves, link.from.0, link.from.1, [Vec2::X, Vec2::Y]);
            let to = self.frame(
                stage,
                &moves,
                link.to.0,
                link.to.1,
                [Vec2::X, Vec2::Y].map(|e| r.apply_vector(e)),
            );
            let across = to.then_after(&from);
            if link.turn > 0 { across } else { across.inverse() }
        });
        BentFlat {
            bending: self,
            stage,
            moves,
            next_turn,
        }
    }

    /// The bent frame of patch `f` at `uv` at the stage `stage`, the patch moved by `moves[f]`: a rigid motion that
    /// takes the origin and the axes of the world to the point and to the images of the directions `directions` of the
    /// flat there and their cross product, made orthonormal.
    fn frame(&self, stage: f64, moves: &[Transform], f: usize, uv: Vec2, directions: [Vec2; 2]) -> Frame3 {
        let (point, du, dv) = self.pinned(f, stage, uv);
        let [a, b] = self.flattening.maps[f].jacobian(uv);
        let det = a.cross(b);
        let image = |e: Vec2| {
            let w = Vec2::new(e.cross(b), a.cross(e)) * (1.0 / det);
            moves[f].apply_vector(du * w.x + dv * w.y)
        };
        Frame3::orthonormal(moves[f].apply_point(point), image(directions[0]), image(directions[1]))
    }

    /// The point of patch `f` at `uv` at the stage `stage`, in its family pinned at its pin and not yet moved, with
    /// its derivatives by u and by v.
    fn pinned(&self, f: usize, stage: f64, uv: Vec2) -> (Vec3, Vec3, Vec3) {
        let pin = &self.pins[f];
        let (du, dv) = (uv.x - pin.uv.x, uv.y - pin.uv.y);
        let kept = 1.0 - stage;
        match self.families[f] {
            Family::Plane => {
                let d = self.flattening.patches[f].surface.derivatives(uv.x, uv.y, 1);
                (d.at(0, 0), d.at(1, 0), d.at(0, 1))
            }
            Family::Cylinder { radius } => {
                // The arc of radius r / (1 − s) through the angle θ = (1 − s)·Δu, written with sinc so that it stays
                // finite as the radius grows without bound: ρ·sin θ = r·Δu·sinc θ and ρ·(1 − cos θ) =
                // r·(1 − s)·Δu²·sinc²(θ/2)/2.
                let angle = kept * du;
                let (sine, cosine) = sin_cos(angle);
                let half = sinc(angle * 0.5);
                let point = pin.point
                    + pin.along_u * (radius * du * sinc(angle))
                    + pin.inward * (radius * kept * du * du * half * half * 0.5)
                    + pin.ruling * dv;
                let d_u = (pin.along_u * cosine + pin.inward * sine) * radius;
                (point, d_u, pin.ruling)
            }
            Family::Cone { radius, sin_half_angle } => {
                let cos_half_angle = sqrt(1.0 - sin_half_angle * sin_half_angle);
                let cot = kept * cos_half_angle / sin_half_angle;
                let sin_s = 1.0 / sqrt(1.0 + cot * cot);
                let cos_s = cot * sin_s;
                let distance = |v: f64| radius / sin_half_angle + v;
                let apex = pin.point - pin.ruling * distance(pin.uv.y);
                let axis = pin.ruling * cos_s + pin.inward * sin_s;
                let away = pin.ruling * sin_s - pin.inward * cos_s;
                // The angle in the development, kept, is the angle about the axis times sin α_s.
                let (sine, cosine) = sin_cos(du * sin_half_angle / sin_s);
                let direction = axis * cos_s + (away * cosine + pin.along_u * sine) * sin_s;
                let d = distance(uv.y);
                let d_u = (pin.along_u * cosine - away * sine) * (d * sin_half_angle);
                (apex + direction * d, d_u, direction)
            }
        }
    }
}

impl BentFlat<'_, '_> {
    /// The stage.
    pub fn stage(&self) -> f64 {
        self.stage
    }

    /// The point of patch `f` at `uv` at this stage.
    ///
    /// # Preconditions
    /// `f` names a patch; `uv` lies where its family is defined (any parameters of a plane or a cylinder; a cone off
    /// its apex).
    pub fn point(&self, f: usize, uv: Vec2) -> Vec3 {
        let (point, _, _) = self.bending.pinned(f, self.stage, uv);
        self.moves[f].apply_point(point)
    }

    /// The unit normal out of patch `f` at `uv` at this stage.
    ///
    /// # Preconditions
    /// As for [`BentFlat::point`].
    pub fn normal(&self, f: usize, uv: Vec2) -> Vec3 {
        let (_, du, dv) = self.bending.pinned(f, self.stage, uv);
        let normal = du
            .cross(dv)
            .normalized()
            .expect("a bent patch is regular where its surface is");
        self.moves[f].apply_vector(normal * self.bending.pins[f].outward)
    }

    /// R_s (module doc): the rigid motion that carries the bent main turn onto the bent next turn; none where the flat
    /// does not go around.
    pub fn next_turn(&self) -> Option<Transform> {
        self.next_turn
    }
}

/// An orthonormal frame of space as a rigid motion: it takes the origin of the world to `point` and its axes to the
/// three directions.
#[derive(Clone, Copy, Debug, PartialEq)]
struct Frame3(Transform);

impl Frame3 {
    /// The frame at `point` with its first axis along `x`, its second in the plane of `x` and `y` towards `y`, and its
    /// third their cross product.
    ///
    /// # Preconditions
    /// `x` and `y` are not parallel: the images of two directions of the flat under a map that keeps lengths.
    fn orthonormal(point: Vec3, x: Vec3, y: Vec3) -> Frame3 {
        let x = x
            .normalized()
            .expect("the image of a direction of the flat has a length");
        let y = (y - x * y.dot(x))
            .normalized()
            .expect("the images of two directions of the flat are not parallel");
        Frame3(Transform::new(Mat3::from_columns(x, y, x.cross(y)), point))
    }

    /// The rigid motion that takes `other` onto this frame: this frame after the inverse of `other`.
    fn then_after(&self, other: &Frame3) -> Transform {
        other.0.inverse().then(&self.0)
    }
}
