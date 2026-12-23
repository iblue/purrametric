//! A solid enclosed for the question whether it lies apart from others ([`EnclosedBody`]): the faces in pieces of
//! their parameter planes, each with an oriented box, kept in the coordinates of the solid from one other solid to the
//! next, however each of them lies.
//!
//! **Principle.** Two solids whose boundaries come nowhere near each other share volume only where a whole shell of
//! one lies in the other, which one point per shell decides. That the boundaries lie apart is proven by boxes: every
//! pair of pieces of the two boundaries parts along a separating axis. The proof is one-sided: solids that meet or
//! nearly do are not proven apart, and neither are solids whose gap is so small against their size that the proof
//! would take more pairs than the question is worth. It is made face by face, so where two solids do come near each
//! other it tells which of their faces do ([`EnclosedBody::near_faces`]): nothing else of them needs to be asked.

use std::cmp::Ordering;
use std::sync::OnceLock;

use pm_geometry::{Surface, SurfaceEval};
use pm_numerics::{Box2, MIN_FEATURE_FACTOR, OrientedBox, Transform, Vec2, Vec3, compare_exact};
use pm_oriented_geometry::prelude::*;
use pm_topology::{BodyRef, FaceId, FaceRef};

use crate::{Containment3, FaceAlgorithmsBodyRef, FaceAlgorithmsFaceRef, FaceIndex, LaneIndex, classify};

/// The most pairs of pieces the proof that two faces lie apart tests before it leaves them to the boolean: 1,024. The
/// pairs a proof needs grow with the length along which the two faces run beside each other, measured in gaps between
/// them. The bound limits what is spent on faces that do meet, which no number of pairs proves apart: at some hundred
/// nanoseconds a test, a tenth of a millisecond, below what the boolean spends on two curved faces. It changes the
/// cost of a check, never its answer.
const FACES_MAX_PAIRS: usize = 1024;

/// The most pairs of pieces tested for two solids altogether: 16,384, sixteen times [`FACES_MAX_PAIRS`], so that a
/// handful of faces that meet do not use up what the others need. Beyond it every further pair of faces is left to the
/// boolean.
const APART_MAX_PAIRS: usize = 16 * FACES_MAX_PAIRS;

/// How far apart two boundaries are proven, in sums of the tolerances of both solids: twice the sum. An edge or a vertex
/// of a solid lies within the tolerance of the solid of the surfaces the pieces enclose, and two objects meet within
/// the sum of their tolerances; so between surfaces farther apart than twice the sum nothing of the two solids meets.
const GAP_IN_TOLERANCES: f64 = 2.0;

/// The ratio of the lengths of the sides of a piece beyond which it is halved across its longer side only instead of
/// quartered: two. The quarters of a piece whose sides are within twice of each other are so again, and halving a longer
/// one brings it towards that range.
const SPLIT_ASPECT: f64 = 2.0;

/// A solid with what the question whether it lies apart from others asks of it again and again: the index over its
/// faces, the pieces of the faces with their boxes, laid out as far as a proof went so far, and a point on every shell.
///
/// Invariant: everything is that of the solid in its own coordinates; the solid does not change while this is used.
/// `faces` are in the order of the index. Established by [`EnclosedBody::new`]. What is laid out on demand depends only
/// on the solid, so an answer does not depend on the questions before it or on the threads that ask.
///
/// # Cost
/// The index over the faces, and about 250 bytes per piece laid out.
#[derive(Debug)]
pub struct EnclosedBody<'w> {
    body: BodyRef<'w>,
    /// The largest tolerance of its edges and vertices ([`BodyRef::largest_tolerance`]).
    tolerance: f64,
    index: FaceIndex,
    faces: Vec<EnclosedPieces<'w>>,
    /// Per shell a point inside its first face.
    places: OnceLock<Vec<Vec3>>,
}

impl<'w> EnclosedBody<'w> {
    /// `body`, enclosed as far as the boxes of its faces.
    ///
    /// # Parameters
    /// - `body`: the solid.
    ///
    /// # Returns
    /// The solid, to be asked about others.
    ///
    /// # Preconditions
    /// The body is a solid whose shells are closed.
    ///
    /// # Cost
    /// The index over the faces ([`FaceIndex::new`]), and per face the box of its loops and one oriented box.
    pub fn new(body: BodyRef<'w>) -> EnclosedBody<'w> {
        let index = FaceIndex::new(body);
        let world = body.world();
        EnclosedBody {
            body,
            tolerance: body.largest_tolerance(),
            faces: index
                .faces()
                .iter()
                .map(|&f| EnclosedPieces::new(world.face(f)))
                .collect(),
            index,
            places: OnceLock::new(),
        }
    }

    /// Whether this solid and `other`, moved by `motion`, are proven to lie apart: no point of one within the
    /// tolerances of the other, and none in its material.
    ///
    /// # Parameters
    /// - `other`: the other solid, in coordinates of its own.
    /// - `motion`: the rigid motion from the coordinates of `other` into those of this solid.
    ///
    /// # Returns
    /// True where they lie apart: they share no volume and touch nowhere. False where that is not proven, and the
    /// boolean's classification of the two tells how they meet.
    ///
    /// # Preconditions
    /// `motion` is rigid.
    ///
    /// # Cost
    /// A query of the index per face of `other`, at most [`APART_MAX_PAIRS`] tests of two oriented boxes, and the boxes
    /// of the pieces not laid out before: per piece four evaluations of its surface and its extents along three
    /// directions, and the question whether it lies beside its face before it is split. Where the boundaries lie apart
    /// a point in body per shell of either.
    ///
    /// # Examples
    /// ```
    /// use pm_face_algorithms::EnclosedBody;
    /// use pm_geometry::{Frame, Sphere, Surface};
    /// use pm_naming::{Name, Token};
    /// use pm_numerics::{Transform, Vec3};
    /// use pm_topology::{BodyKind, Facing, World};
    ///
    /// // Two balls about the origin, of the radii 1 and 3.
    /// let name = |n: u32| Name::numbered(None, Token::Face, n);
    /// let mut world = World::new();
    /// let [small, large] = [(1.0, 1), (3.0, 3)].map(|(radius, n)| {
    ///     let body = world.add_body(BodyKind::Solid, name(n));
    ///     let shell = world.add_shell(body);
    ///     let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
    ///     let sphere = Surface::Sphere(Sphere::new(frame, radius));
    ///     world.add_face(shell, sphere, Facing::Outward, name(n + 1), None, vec![]);
    ///     body
    /// });
    /// let (small, large) = (EnclosedBody::new(world.body(small)), EnclosedBody::new(world.body(large)));
    /// // Five along x their surfaces are 1 apart; at the origin the small ball lies in the large one.
    /// assert!(large.is_apart_from(&small, &Transform::from_translation(Vec3::X * 5.0)));
    /// assert!(!large.is_apart_from(&small, &Transform::IDENTITY));
    /// ```
    pub fn is_apart_from(&self, other: &EnclosedBody<'_>, motion: &Transform) -> bool {
        self.near_faces(other, motion).is_empty() && self.shares_no_material_with(other, motion)
    }

    /// Whether this solid and `other`, moved by `motion`, share no material, where their boundaries lie apart: a shell,
    /// which is connected, then lies wholly in the other solid or outside it, and a point on each decides.
    ///
    /// # Parameters
    /// - `other`, `motion`: as for [`EnclosedBody::is_apart_from`].
    ///
    /// # Returns
    /// True where no shell of either lies in the material of the other.
    ///
    /// # Preconditions
    /// `motion` is rigid, and the boundaries are proven to lie apart: [`EnclosedBody::near_faces`] gives none.
    ///
    /// # Cost
    /// A point in body per shell of either ([`FaceAlgorithmsBodyRef::classify`]).
    ///
    /// # Examples
    /// ```
    /// use pm_face_algorithms::EnclosedBody;
    /// use pm_geometry::{Frame, Sphere, Surface};
    /// use pm_naming::{Name, Token};
    /// use pm_numerics::{Transform, Vec3};
    /// use pm_topology::{BodyKind, Facing, World};
    ///
    /// // Two balls about the origin, of the radii 1 and 3: the boundaries lie apart, and the small one in the large one.
    /// let name = |n: u32| Name::numbered(None, Token::Face, n);
    /// let mut world = World::new();
    /// let [small, large] = [(1.0, 1), (3.0, 3)].map(|(radius, n)| {
    ///     let body = world.add_body(BodyKind::Solid, name(n));
    ///     let shell = world.add_shell(body);
    ///     let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
    ///     let sphere = Surface::Sphere(Sphere::new(frame, radius));
    ///     world.add_face(shell, sphere, Facing::Outward, name(n + 1), None, vec![]);
    ///     body
    /// });
    /// let (small, large) = (EnclosedBody::new(world.body(small)), EnclosedBody::new(world.body(large)));
    /// assert!(large.near_faces(&small, &Transform::IDENTITY).is_empty());
    /// assert!(!large.shares_no_material_with(&small, &Transform::IDENTITY));
    /// assert!(large.shares_no_material_with(&small, &Transform::from_translation(Vec3::X * 5.0)));
    /// ```
    pub fn shares_no_material_with(&self, other: &EnclosedBody<'_>, motion: &Transform) -> bool {
        self.holds_no_shell_of(other, motion) && other.holds_no_shell_of(self, &motion.inverse())
    }

    /// The pairs of a face of this solid and a face of `other`, moved by `motion`, that may meet: of every other pair it
    /// is proven that the faces lie apart, so far that nothing of them, their edges and vertices included, comes within
    /// the tolerances of the other. A boolean of the two solids needs to ask only these pairs.
    ///
    /// Per pair of faces whose boxes meet, pairs of pieces from the two whole faces, the last laid out first. A pair
    /// whose boxes part by more than [`GAP_IN_TOLERANCES`] times the sum of the tolerances is done; of any other the
    /// larger piece is split, or left out where it lies beside its face, e.g. in a hole of it. Two faces are not proven
    /// apart where the pieces come down to the size at which the gap would tell nothing more, or after
    /// [`FACES_MAX_PAIRS`] pairs of pieces; and none after [`APART_MAX_PAIRS`] in all.
    ///
    /// # Parameters
    /// - `other`, `motion`: as for [`EnclosedBody::is_apart_from`].
    ///
    /// # Returns
    /// The pairs, (a face of this solid, a face of `other`), by the face of `other` in the order of the index over its
    /// faces, then that of this one. Empty where the boundaries are proven to lie apart.
    ///
    /// # Preconditions
    /// `motion` is rigid.
    ///
    /// # Cost
    /// That of [`EnclosedBody::is_apart_from`] without the points.
    ///
    /// # Examples
    /// ```
    /// use pm_face_algorithms::EnclosedBody;
    /// use pm_geometry::{Frame, Sphere, Surface};
    /// use pm_naming::{Name, Token};
    /// use pm_numerics::{Transform, Vec3};
    /// use pm_topology::{BodyKind, Facing, World};
    ///
    /// // A ball of radius 1 with the one face `face`, against itself.
    /// let name = |n: u32| Name::numbered(None, Token::Face, n);
    /// let mut world = World::new();
    /// let body = world.add_body(BodyKind::Solid, name(1));
    /// let shell = world.add_shell(body);
    /// let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
    /// let sphere = Surface::Sphere(Sphere::new(frame, 1.0));
    /// let face = world.add_face(shell, sphere, Facing::Outward, name(2), None, vec![]);
    /// let ball = EnclosedBody::new(world.body(body));
    /// assert_eq!(ball.near_faces(&ball, &Transform::from_translation(Vec3::X * 2.5)), vec![]);
    /// assert_eq!(ball.near_faces(&ball, &Transform::from_translation(Vec3::X * 1.5)), vec![(face, face)]);
    /// ```
    pub fn near_faces(&self, other: &EnclosedBody<'_>, motion: &Transform) -> Vec<(FaceId, FaceId)> {
        let gap = GAP_IN_TOLERANCES * (self.tolerance + other.tolerance);
        let mut near = Vec::new();
        let mut left = APART_MAX_PAIRS;
        for on_other in &other.faces {
            let moved = on_other.root.bounds.moved(motion);
            for i in self.index.near(&moved.bounding_box().expanded(gap)) {
                let on = &self.faces[i];
                if !self.faces_are_apart((on, on_other), other.tolerance, motion, gap, &mut left) {
                    near.push((on.face.id(), on_other.face.id()));
                }
            }
        }
        near
    }

    /// Whether the faces `on` of this solid and `on_other` of another of the tolerance `other_tolerance`, moved by
    /// `motion`, are proven to lie apart by more than `gap` ([`EnclosedBody::near_faces`]), with at most `left` pairs of
    /// pieces, from which those tested are taken.
    fn faces_are_apart(
        &self,
        (on, on_other): (&EnclosedPieces<'_>, &EnclosedPieces<'_>),
        other_tolerance: f64,
        motion: &Transform,
        gap: f64,
        left: &mut usize,
    ) -> bool {
        let min_size = MIN_FEATURE_FACTOR * gap;
        // Per pair the box of the piece of the other solid where it lies.
        let mut pairs: Vec<(&Piece, &Piece, OrientedBox)> =
            vec![(&on.root, &on_other.root, on_other.root.bounds.moved(motion))];
        let mut tested = 0;
        while let Some((piece, other_piece, moved)) = pairs.pop() {
            if tested == FACES_MAX_PAIRS || *left == 0 {
                return false;
            }
            tested += 1;
            *left -= 1;
            if piece.bounds.parts_from(&moved, gap) {
                continue;
            }
            let splits_other = compare_exact(
                piece.size,
                other_piece.size,
                "the sizes of two pieces, the larger of which is split; on a tie that of the first solid",
            ) == Ordering::Less;
            let (face, larger, tolerance) = if splits_other {
                (on_other, other_piece, other_tolerance)
            } else {
                (on, piece, self.tolerance)
            };
            if compare_exact(
                larger.size,
                min_size,
                "the size of a piece against the bound at which the proof is given up, a bound of the search",
            ) == Ordering::Less
            {
                return false;
            }
            if face.lies_beside(larger, tolerance) {
                continue;
            }
            pairs.extend(face.children(larger).iter().map(|child| {
                if splits_other {
                    (piece, child, child.bounds.moved(motion))
                } else {
                    (child, other_piece, moved)
                }
            }));
        }
        true
    }

    /// Whether no shell of `other`, moved by `motion`, lies in the material of this solid, by a point on each: for
    /// boundaries that lie apart, where a shell, which is connected, lies wholly on one side.
    fn holds_no_shell_of(&self, other: &EnclosedBody<'_>, motion: &Transform) -> bool {
        other.places().iter().all(
            |&p| match self.body.classify(motion.apply_point(p), Some(&self.index)) {
                Containment3::Outside => true,
                Containment3::Inside | Containment3::OnFace(..) => false,
            },
        )
    }

    /// Per shell a point inside its first face.
    fn places(&self) -> &[Vec3] {
        self.places.get_or_init(|| {
            self.body
                .shells()
                .filter_map(|shell| shell.faces().next())
                .map(|face| face.point(face.inner_point()))
                .collect()
        })
    }
}

/// A face in pieces of its parameter plane.
#[derive(Debug)]
struct EnclosedPieces<'w> {
    face: FaceRef<'w>,
    /// The index over its lanes, for the pieces that lie beside it.
    lanes: OnceLock<LaneIndex>,
    /// The piece over the range of the face.
    root: Piece,
}

/// A piece of a surface over a rectangle of its parameter plane.
///
/// Invariant: `bounds` holds the image of `uv`; `size` is the diagonal of `bounds`; the `children`, once laid out, cover
/// `uv` without overlap. Established by [`Piece::new`] and [`EnclosedPieces::children`].
#[derive(Debug)]
struct Piece {
    uv: Box2,
    bounds: OrientedBox,
    size: f64,
    /// Whether it lies beside its face.
    beside: OnceLock<bool>,
    children: OnceLock<Vec<Piece>>,
}

impl Piece {
    /// The piece of `surface` over `uv`.
    ///
    /// # Preconditions
    /// `uv` is finite, not empty and lies in the domain of the surface.
    fn new(surface: &Surface, uv: Box2) -> Piece {
        let bounds = surface.oriented_box(uv);
        Piece {
            uv,
            bounds,
            size: bounds.diagonal(),
            beside: OnceLock::new(),
            children: OnceLock::new(),
        }
    }
}

impl<'w> EnclosedPieces<'w> {
    /// `face` with the piece over the part of its range in the domain of its surface.
    fn new(face: FaceRef<'w>) -> EnclosedPieces<'w> {
        let surface = face.surface();
        EnclosedPieces {
            face,
            lanes: OnceLock::new(),
            root: Piece::new(surface, surface.domain(face.uv_box()).range),
        }
    }

    /// Whether `piece` lies wholly beside the face, by more than `tolerance`, the same at every call: nothing of the
    /// face lies on it ([`crate::FaceAlgorithmsFaceRef::lies_beside`]).
    fn lies_beside(&self, piece: &Piece, tolerance: f64) -> bool {
        *piece.beside.get_or_init(|| {
            let lanes = self.lanes.get_or_init(|| LaneIndex::new(self.face));
            classify::lies_beside(self.face, piece.uv, tolerance, Some(lanes))
        })
    }

    /// The quarters of `piece`, or its halves across its longer side where that is longer than [`SPLIT_ASPECT`] times
    /// the other by the speeds of the surface at its middle.
    fn children<'p>(&self, piece: &'p Piece) -> &'p [Piece] {
        piece.children.get_or_init(|| {
            let surface = self.face.surface();
            let Box2 { min, max } = piece.uv;
            let middle = piece.uv.center();
            let speeds = surface.derivatives(middle.x, middle.y, 1);
            let along_u = speeds.at(1, 0).length() * (max.x - min.x);
            let along_v = speeds.at(0, 1).length() * (max.y - min.y);
            let longer = |a: f64, b: f64| {
                compare_exact(
                    a,
                    SPLIT_ASPECT * b,
                    "the lengths of the sides of a piece against the ratio at which it is halved, a bound of its shape",
                ) == Ordering::Greater
            };
            let whole = |lo: f64, hi: f64| vec![(lo, hi)];
            let halved = |lo: f64, m: f64, hi: f64| vec![(lo, m), (m, hi)];
            let us = if longer(along_v, along_u) {
                whole(min.x, max.x)
            } else {
                halved(min.x, middle.x, max.x)
            };
            let vs = if longer(along_u, along_v) {
                whole(min.y, max.y)
            } else {
                halved(min.y, middle.y, max.y)
            };
            us.iter()
                .flat_map(|&(u0, u1)| vs.iter().map(move |&(v0, v1)| (Vec2::new(u0, v0), Vec2::new(u1, v1))))
                .map(|(lower, upper)| Piece::new(surface, Box2::new(lower, upper)))
                .collect()
        })
    }
}

#[cfg(test)]
mod tests {
    use pm_geometry::{Frame, Sphere, Torus};
    use pm_naming::{Name, Token};
    use pm_numerics::LINEAR_RESOLUTION;
    use pm_topology::{BodyId, BodyKind, Facing, ShellId, World};

    use super::*;

    fn frame() -> Frame {
        Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel")
    }

    /// A shell of `body` of one face without a boundary on `surface`.
    fn shell(world: &mut World, body: BodyId, surface: Surface, facing: Facing) -> ShellId {
        let shell = world.add_shell(body);
        let name = Name::numbered(None, Token::Face, 1);
        world.add_face(shell, surface, facing, name, None, vec![]);
        shell
    }

    fn sphere(radius: f64) -> Surface {
        Surface::Sphere(Sphere::new(frame(), radius))
    }

    /// A ball of radius 1, a ring of the radii 10 and 2 about z, and a ball of radius 8 with a cavity of radius 6.
    fn solids() -> (World, [BodyId; 3]) {
        let mut world = World::new();
        let bodies = [1, 2, 3].map(|n| world.add_body(BodyKind::Solid, Name::numbered(None, Token::Body, n)));
        shell(&mut world, bodies[0], sphere(1.0), Facing::Outward);
        let ring = Surface::Torus(Torus::new(frame(), 10.0, 2.0));
        shell(&mut world, bodies[1], ring, Facing::Outward);
        shell(&mut world, bodies[2], sphere(8.0), Facing::Outward);
        shell(&mut world, bodies[2], sphere(6.0), Facing::Inward);
        (world, bodies)
    }

    #[test]
    fn a_solid_is_apart_in_a_hollow_and_beside_and_not_in_the_material_or_on_the_boundary() {
        let (world, bodies) = solids();
        let [ball, ring, hollow] = bodies.map(|b| EnclosedBody::new(world.body(b)));
        let at = |x: f64, y: f64, z: f64| Transform::from_translation(Vec3::new(x, y, z));
        let cases = [
            // In the hole of the ring, where the box of the ring holds it, touching it from within, in it, above it.
            (&ring, at(0.0, 0.0, 0.0), true),
            (&ring, at(6.5, 0.0, 0.0), true),
            (&ring, at(7.0, 0.0, 0.0), false),
            (&ring, at(0.0, 10.0, 0.0), false),
            (&ring, at(0.0, 10.0, 3.1), true),
            // In the cavity, touching its wall, in the wall (its boundary meets no other), and outside.
            (&hollow, at(0.0, 0.0, 4.5), true),
            (&hollow, at(0.0, 0.0, 5.0), false),
            (&hollow, at(0.0, 0.0, 7.0), false),
            (&hollow, at(0.0, 0.0, 9.5), true),
        ];
        for (solid, motion, apart) in cases {
            assert_eq!(solid.is_apart_from(&ball, &motion), apart, "{motion:?}");
            assert_eq!(
                ball.is_apart_from(solid, &motion.inverse()),
                apart,
                "{motion:?}, asked of the ball"
            );
        }
        // The hollow ball encloses the ring's hole but not the ring.
        assert!(!hollow.is_apart_from(&ring, &Transform::IDENTITY));
        assert!(hollow.is_apart_from(&ring, &at(0.0, 0.0, 30.0)));
    }

    #[test]
    fn only_the_faces_that_come_near_each_other_are_named_and_no_material_is_shared_in_a_cavity() {
        let (world, bodies) = solids();
        let [ball, _, hollow] = bodies.map(|b| EnclosedBody::new(world.body(b)));
        let faces = |body: BodyId| world.body(body).faces().map(|f| f.id()).collect::<Vec<FaceId>>();
        let ([round], [outer, inner]) = (&faces(bodies[0])[..], &faces(bodies[2])[..]) else {
            panic!("a ball of one face and a hollow one of two");
        };
        let along = |z: f64| Transform::from_translation(Vec3::Z * z);
        // Per place of the ball: the faces of the hollow ball near it, and whether no material is shared where none is.
        let cases = [
            (0.0, vec![], Some(true)),
            (5.5, vec![(*inner, *round)], None),
            (7.0, vec![(*outer, *round), (*inner, *round)], None),
            (8.5, vec![(*outer, *round)], None),
            (12.0, vec![], Some(true)),
        ];
        for (z, expected, free) in cases {
            let mut near = hollow.near_faces(&ball, &along(z));
            near.sort_unstable();
            assert_eq!(near, expected, "at {z}");
            let mut asked_of_the_ball: Vec<_> = ball
                .near_faces(&hollow, &along(-z))
                .into_iter()
                .map(|(of_ball, of_hollow)| (of_hollow, of_ball))
                .collect();
            asked_of_the_ball.sort_unstable();
            assert_eq!(asked_of_the_ball, expected, "at {z}, asked of the ball");
            if let Some(free) = free {
                assert_eq!(hollow.shares_no_material_with(&ball, &along(z)), free, "at {z}");
            }
        }
    }

    #[test]
    fn a_solid_within_its_own_surface_is_not_apart_from_it() {
        // A ball wholly in the material of a larger one: no boundary meets, and it is not apart, whoever asks.
        let (mut world, _) = solids();
        let body = world.add_body(BodyKind::Solid, Name::numbered(None, Token::Body, 4));
        shell(&mut world, body, sphere(3.0), Facing::Outward);
        let ball = world.bodies().iter().next().expect("the ball").0;
        let (small, large) = (EnclosedBody::new(world.body(ball)), EnclosedBody::new(world.body(body)));
        assert!(!large.is_apart_from(&small, &Transform::IDENTITY));
        assert!(!small.is_apart_from(&large, &Transform::IDENTITY));
    }

    #[test]
    fn a_gap_within_the_tolerances_is_not_proven_and_the_order_of_the_questions_changes_no_answer() {
        let (world, bodies) = solids();
        let gaps = [LINEAR_RESOLUTION, 3.0 * LINEAR_RESOLUTION, 0.01, 0.1];
        let answers = |gaps: &[f64]| -> Vec<bool> {
            let [ball, ring, _] = bodies.map(|b| EnclosedBody::new(world.body(b)));
            gaps.iter()
                .map(|gap| ring.is_apart_from(&ball, &Transform::from_translation(Vec3::X * (13.0 + gap))))
                .collect()
        };
        let forward = answers(&gaps);
        assert_eq!(forward, [false, false, true, true]);
        let reversed: Vec<f64> = gaps.iter().rev().copied().collect();
        let mut backward = answers(&reversed);
        backward.reverse();
        assert_eq!(forward, backward);
    }
}
