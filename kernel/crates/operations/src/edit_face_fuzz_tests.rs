//! A fuzz of Edit Face ([`crate::OperationsWorld::move_faces`]) over solids built of pieces, as the reports of Edit
//! Face have them: blocks, columns, balls and rings of a torus, united, also with a face that several pieces have (the
//! bottom two rings stand on, the side of a block that the start of a column lies in). Each face of such a solid is
//! moved by the motions of Edit Face (a shift, a turn or a scaling about the middle of the face, an offset, two of them
//! in a row), with and without a round, each against the general case. The faces of one piece are also moved together,
//! as a boss or a slot is moved with Edit Face: shifted, and turned about an axis through its middle by up to half a
//! turn ([`piece_cases_of`]). A piece may also be cut out of the others ([`Piece::cut`]: a slot through a plate, a
//! pocket, a notch, a hole): its faces are those on its sides that face into it, and the solid is the others united
//! less the piece.
//!
//! A piece is the intersection of its sides ([`Side`]): a block of six planes, a column of a cylinder between two
//! planes, a ball, a ring of a torus between two planes through its axis on a bottom plane. A torus is not convex, and
//! a plane through its axis meets its tube twice; each of the two planes that end a ring ends it on its own half of
//! the tube only, as the face on it does ([`Piece::ends`]). A ring is a solid of the fuzz only where that gives the
//! solid the planes give as half-spaces ([`Piece::solids`]): beyond, what a plane that ends a tube bounds is not told
//! by the sides of the ring alone. The general case is the
//! solid built with the face already moved as the rule moves a surface taken as a set: every side the moved face lies
//! on (one side of one piece, or one of each piece that has the face) replaced by its image, each piece built anew as
//! the intersection of its sides, the pieces united, and the edges between the same faces rounded alike. A case passes
//! as in the sweep of the local operation ([`Outcome::passes`]).
//!
//! The general case is the result only where the solid determines its pieces: a piece is known by the sides the solid
//! shows of it, and of what the rest hides of a piece the solid knows only that it lies inside. A side is shown where a
//! face on it meets a face on another side of its piece along an edge of the piece ([`Model::shows`]); a column whose
//! start lies inside a block, or in the middle of a side of it without an edge, does not show its start. A case is one
//! only where the solid its last motion is applied to shows every side of every piece.
//!
//! [`explore`] draws layouts from a seed, runs their cases and prints one line per case, chosen by the environment;
//! the tests of this module run the layouts whose cases all pass.

use std::f64::consts::{PI, TAU};
use std::panic::{AssertUnwindSafe, catch_unwind};

use pm_analysis::prelude::*;
use pm_face_algorithms::prelude::*;
use pm_geometry::{Circle, Curve, Frame, Line, Plane, Surface};
use pm_naming::{Name, Token};
use pm_numerics::{Transform, Vec3, acos, cos, sin, sqrt};
use pm_oriented_geometry::prelude::*;
use pm_topology::{BodyId, BodyKind, Direction, FaceId, FaceRef, Facing, World};

use crate::boolean_tests::{ball_in, block, column_on, name_all};
use crate::face_motion_sweep_tests::{EndPlane, beyond, pivot_of};
use crate::local_sweep_tests::{
    Assembled, Built, Measure, Outcome, Solids, Stream, abort_text, general_of, judged, keep, measures, measures_to,
    rounded, run_all, shown_anew,
};
use crate::prelude::*;
use crate::{BoolOp, ProfileLoop, ProfileSegment, SweepCell, SweepEnd};

/// A side of a piece: a surface with the material of the piece on one side of it.
///
/// Invariant: `normal` and `axis` are unit vectors.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) enum Side {
    /// What lies behind the plane through `point` whose normal `normal` points out of the material.
    Plane { point: Vec3, normal: Vec3 },
    /// The inside of the cylinder of radius `radius` about the line through `origin` along `axis`.
    Cylinder { origin: Vec3, axis: Vec3, radius: f64 },
    /// The inside of the sphere of radius `radius` about `centre`.
    Sphere { centre: Vec3, radius: f64 },
    /// The inside of the tube of radius `minor` about the circle of radius `major` about `centre` across `axis`. `seam`
    /// is a unit vector across the axis: the direction from the centre in which the tube of a ring is built in two
    /// halves, the middle of its arc.
    Torus {
        centre: Vec3,
        axis: Vec3,
        seam: Vec3,
        major: f64,
        minor: f64,
    },
}

/// How far a point may lie outside a side and still count as within it, and how far a surface of a face may lie from
/// the surface of a side and still be it, in mm: far above the rounding of a built solid, far below every size of the
/// fuzz.
const ON: f64 = 1e-6;

/// How far two unit vectors may differ and still be one direction: as [`ON`], for a direction.
const ALONG: f64 = 1e-8;

impl Side {
    /// The side under `motion`, a similarity: the surface built from the images of its elements.
    fn moved(self, motion: &Transform) -> Side {
        let k = motion.length_factor();
        match self {
            Side::Plane { point, normal } => Side::Plane {
                point: motion.apply_point(point),
                normal: motion.apply_direction(normal),
            },
            Side::Cylinder { origin, axis, radius } => Side::Cylinder {
                origin: motion.apply_point(origin),
                axis: motion.apply_direction(axis),
                radius: radius * k,
            },
            Side::Sphere { centre, radius } => Side::Sphere {
                centre: motion.apply_point(centre),
                radius: radius * k,
            },
            Side::Torus {
                centre,
                axis,
                seam,
                major,
                minor,
            } => Side::Torus {
                centre: motion.apply_point(centre),
                axis: motion.apply_direction(axis),
                seam: motion.apply_direction(seam),
                major: major * k,
                minor: minor * k,
            },
        }
    }

    /// The side offset by `distance` out of the material.
    fn offset(self, distance: f64) -> Side {
        match self {
            Side::Plane { point, normal } => Side::Plane {
                point: point + normal * distance,
                normal,
            },
            Side::Cylinder { origin, axis, radius } => Side::Cylinder {
                origin,
                axis,
                radius: radius + distance,
            },
            Side::Sphere { centre, radius } => Side::Sphere {
                centre,
                radius: radius + distance,
            },
            Side::Torus {
                centre,
                axis,
                seam,
                major,
                minor,
            } => Side::Torus {
                centre,
                axis,
                seam,
                major,
                minor: minor + distance,
            },
        }
    }

    /// How far `p` lies outside the side: negative within the material.
    fn outside(self, p: Vec3) -> f64 {
        match self {
            Side::Plane { point, normal } => (p - point).dot(normal),
            Side::Cylinder { origin, axis, radius } => {
                let off = p - origin;
                (off - axis * off.dot(axis)).length() - radius
            }
            Side::Sphere { centre, radius } => (p - centre).length() - radius,
            Side::Torus {
                centre,
                axis,
                major,
                minor,
                ..
            } => {
                let off = p - centre;
                let up = off.dot(axis);
                let out = (off - axis * up).length() - major;
                sqrt(out * out + up * up) - minor
            }
        }
    }

    /// Whether the side bounds anything: a radius that is not positive leaves nothing of its piece.
    fn is_there(self) -> bool {
        match self {
            Side::Plane { .. } => true,
            Side::Cylinder { radius, .. } | Side::Sphere { radius, .. } => radius > 0.0,
            Side::Torus { major, minor, .. } => minor > 0.0 && major > minor,
        }
    }

    /// Whether `face` lies on the surface of the side, facing out of its material.
    fn lies_on(self, face: FaceRef<'_>) -> bool {
        self.lies_facing(face, true)
    }

    /// Whether `face` lies on the surface of the side, facing into its material: no face of a solid built of the piece
    /// does; a face that closed a piece of the solid while it was taken apart would.
    fn lies_against(self, face: FaceRef<'_>) -> bool {
        self.lies_facing(face, false)
    }

    /// Whether `face` lies on the surface of the side as a face of a solid built with the piece of the side does:
    /// facing out of the material of the piece, or into it where the piece is cut out of the solid (`cut`).
    fn bounds(self, face: FaceRef<'_>, cut: bool) -> bool {
        self.lies_facing(face, !cut)
    }

    /// Whether `face` lies on the surface of the side, facing out of its material (`out`) or into it.
    fn lies_facing(self, face: FaceRef<'_>, out: bool) -> bool {
        let same = |a: f64, b: f64| (a - b).abs() <= ON;
        let parallel = |a: Vec3, b: Vec3| a.cross(b).length() <= ALONG;
        let outward = (face.facing() == Facing::Outward) == out;
        match (self, face.surface()) {
            (Side::Plane { point, normal }, Surface::Plane(_)) => {
                let uv = face.inner_point();
                let facing = if out { normal } else { -normal };
                (face.normal(uv) - facing).length() <= ALONG && same((face.point(uv) - point).dot(normal), 0.0)
            }
            (Side::Cylinder { origin, axis, radius }, Surface::Cylinder(c)) => {
                let off = c.frame().origin() - origin;
                outward
                    && same(c.radius(), radius)
                    && parallel(c.frame().z(), axis)
                    && same((off - axis * off.dot(axis)).length(), 0.0)
            }
            (Side::Sphere { centre, radius }, Surface::Sphere(s)) => {
                outward && same(s.radius(), radius) && same((s.frame().origin() - centre).length(), 0.0)
            }
            (
                Side::Torus {
                    centre,
                    axis,
                    major,
                    minor,
                    ..
                },
                Surface::Torus(t),
            ) => {
                outward
                    && same(t.major(), major)
                    && same(t.minor(), minor)
                    && parallel(t.frame().z(), axis)
                    && same((t.frame().origin() - centre).length(), 0.0)
            }
            _ => false,
        }
    }
}

/// A piece of a solid: the intersection of its sides, united with the other pieces of the solid or cut out of them.
///
/// Invariant: at most one side is no plane; a piece without one is bounded by its planes (a block). `ends` are the
/// places of two planes of a piece on a torus: the planes that end its tube, the first on the half of the tube before
/// the seam of the torus (against the turn about its axis), the second on the half after it. `cut` tells a piece that
/// is cut out of the solid: the solid holds what the pieces united hold less the pieces cut out.
#[derive(Clone, Debug, PartialEq)]
pub(crate) struct Piece {
    pub sides: Vec<Side>,
    pub ends: Option<[usize; 2]>,
    pub cut: bool,
}

/// The half-size of the cube a block is cut from and the half-length of the column a cylinder is cut from, in mm:
/// beyond every solid of the fuzz.
const REACH: f64 = 300.0;

/// The size of the box that takes away what lies beyond a plane, in mm: more than twice the √3 · [`REACH`] within which
/// every point of the cube lies from its middle.
const BEYOND_SIZE: f64 = 1400.0;

/// How far a piece may reach from the middle of its solid and still be bounded, in mm: what reaches further holds a
/// face of the cube or an end of the long column, and is unbounded.
const BOUNDED: f64 = 0.9 * REACH;

impl Piece {
    /// A point about which the piece lies: the mean of a point of each of its sides.
    fn middle(&self) -> Vec3 {
        let sum = self.sides.iter().fold(Vec3::ZERO, |sum, side| {
            sum + match *side {
                Side::Plane { point, .. } => point,
                Side::Cylinder { origin, .. } => origin,
                Side::Sphere { centre, .. } | Side::Torus { centre, .. } => centre,
            }
        });
        sum * (1.0 / self.sides.len() as f64)
    }

    /// A block about `centre` with the half-sizes `half` along the axes `axes`.
    fn block(centre: Vec3, axes: [Vec3; 3], half: [f64; 3]) -> Piece {
        let sides = (0..3)
            .flat_map(|k| {
                [1.0, -1.0].map(|sign| Side::Plane {
                    point: centre + axes[k] * (sign * half[k]),
                    normal: axes[k] * sign,
                })
            })
            .collect();
        Piece {
            sides,
            ends: None,
            cut: false,
        }
    }

    /// A column of radius `radius` from `start` along `axis` over `length`.
    fn column(start: Vec3, axis: Vec3, radius: f64, length: f64) -> Piece {
        Piece {
            sides: vec![
                Side::Cylinder {
                    origin: start,
                    axis,
                    radius,
                },
                Side::Plane {
                    point: start,
                    normal: -axis,
                },
                Side::Plane {
                    point: start + axis * length,
                    normal: axis,
                },
            ],
            ends: None,
            cut: false,
        }
    }

    /// A ball of radius `radius` about `centre`.
    fn ball(centre: Vec3, radius: f64) -> Piece {
        Piece {
            sides: vec![Side::Sphere { centre, radius }],
            ends: None,
            cut: false,
        }
    }

    /// A ring standing on the plane through `foot` across `axis`: the tube of radius `minor` about the circle of radius
    /// `major` about the axis, its middle `lift` above the plane, over the angle `angle` about the direction `x`
    /// across the axis, between two planes through the axis; what lies above the plane.
    fn ring(foot: Vec3, axis: Vec3, x: Vec3, major: f64, minor: f64, lift: f64, angle: f64) -> Piece {
        let y = axis.cross(x);
        // The direction in which the angle grows at the angle `at`.
        let along = |at: f64| y * cos(at) - x * sin(at);
        Piece {
            sides: vec![
                Side::Torus {
                    centre: foot + axis * lift,
                    axis,
                    seam: x,
                    major,
                    minor,
                },
                Side::Plane {
                    point: foot,
                    normal: -axis,
                },
                Side::Plane {
                    point: foot,
                    normal: -along(-angle / 2.0),
                },
                Side::Plane {
                    point: foot,
                    normal: along(angle / 2.0),
                },
            ],
            ends: Some([2, 3]),
            cut: false,
        }
    }

    /// The piece cut out of its solid instead of united with it.
    fn cut_out(self) -> Piece {
        Piece { cut: true, ..self }
    }

    /// Whether `p` lies in the piece, within [`ON`] of each of its sides.
    fn holds(&self, p: Vec3) -> bool {
        self.sides.iter().all(|side| side.outside(p) <= ON)
    }

    /// Whether `face` bounds the piece somewhere: its inner point or the middle of one of its edges lies in the piece.
    /// A face that several pieces have holds a point of each: the bottom two rings stand on has an edge with each.
    fn is_bounded_by(&self, face: FaceRef<'_>) -> bool {
        self.holds(face.point(face.inner_point())) || face.lanes().any(|lane| self.holds(lane.edge().middle()))
    }

    /// The piece as solids, built directly: the solid of its curved side (the ball, the whole torus, a long column) or
    /// a cube, less a box beyond each of its planes ([`Piece::within_its_sides`]); a ring by its two halves
    /// ([`Piece::ring_solids`]). Named after `n`; the cube and the column lie about `about`. Nothing where a side
    /// leaves nothing ([`Side::is_there`]) or the planes leave nothing.
    ///
    /// A plane that ends a ring ends its own half of the tube, as the face on it does. Read as a half-space it cuts
    /// the other half as well wherever it reaches it: past half a turn from the other end, and where it has moved so
    /// far from the axis that it cuts the tube in one curve across both halves. The first is wrong for the
    /// half-space, the second for the halves. Where the two constructions give solids of different volume, the ring
    /// is not told by its sides, and it is no solid of the fuzz ([`AMBIGUOUS`]).
    ///
    /// # Errors
    /// The failure of the Boolean; a piece that is unbounded (it holds a face of the cube or an end of the column,
    /// [`UNBOUNDED`]); a ring its sides do not tell ([`AMBIGUOUS`]).
    fn solids(&self, world: &mut World, n: u32, about: Vec3) -> Result<Vec<BodyId>, String> {
        if !self.sides.iter().all(|side| side.is_there()) {
            return Ok(Vec::new());
        }
        let ring = self
            .ends
            .filter(|_| self.sides.iter().any(|side| matches!(side, Side::Torus { .. })));
        let Some(ends) = ring else {
            return self.within_its_sides(world, n, about);
        };
        let halves = self.ring_solids(world, n, about, ends)?;
        let volume_of = |world: &World, bodies: &[BodyId]| -> Result<f64, String> {
            bodies.iter().try_fold(0.0, |sum, &body| {
                let measured = world
                    .body(body)
                    .mass_properties(VOLUME_ACCURACY)
                    .map_err(|error| format!("the volume of a ring: {error:?}"))?;
                Ok(sum + measured.volume)
            })
        };
        let by_halves = volume_of(world, &halves)?;
        // The second construction is built in a world of its own: where it fails or aborts, the two are not known to
        // agree, and nothing of it is left behind.
        let by_spaces = catch_unwind(AssertUnwindSafe(|| {
            let mut apart = World::new();
            let spaces = self.within_its_sides(&mut apart, n, about)?;
            volume_of(&apart, &spaces)
        }));
        let agree = matches!(
            by_spaces,
            Ok(Ok(volume)) if (volume - by_halves).abs() <= SAME_VOLUME * by_halves.abs().max(1.0)
        );
        if !agree {
            for body in halves {
                world.remove_body(body);
            }
            return Err(AMBIGUOUS.into());
        }
        Ok(halves)
    }

    /// The piece as the intersection of its sides, each whole: the solid of its curved side (the ball, the whole torus,
    /// a long column) or a cube, less a box beyond each of its planes ([`Piece::solids`]).
    ///
    /// # Errors
    /// The failure of the Boolean; a piece united into its solid that is unbounded ([`UNBOUNDED`]).
    fn within_its_sides(&self, world: &mut World, n: u32, about: Vec3) -> Result<Vec<BodyId>, String> {
        let frame = |origin: Vec3, z: Vec3| {
            Frame::new(origin, z, z.any_perpendicular()).expect("a direction across a unit vector")
        };
        let curved: Vec<Side> = self
            .sides
            .iter()
            .copied()
            .filter(|side| !matches!(side, Side::Plane { .. }))
            .collect();
        let whole = match curved[..] {
            [] => {
                let reach = Vec3::new(REACH, REACH, REACH);
                block(world, n, about - reach, about + reach)
            }
            [Side::Sphere { centre, radius }] => ball_in(world, n, frame(centre, Vec3::Z), radius),
            [Side::Cylinder { origin, axis, radius }] => {
                let foot = origin + axis * (about - origin).dot(axis);
                column_on(world, n, frame(foot - axis * REACH, axis), radius, 2.0 * REACH)
            }
            [
                Side::Torus {
                    centre,
                    axis,
                    major,
                    minor,
                    ..
                },
            ] => {
                let body = world.add_body(BodyKind::Solid, Name::numbered(None, Token::Body, n));
                let shell = world.add_shell(body);
                let torus = Surface::Torus(pm_geometry::Torus::new(frame(centre, axis), major, minor));
                world.add_face(
                    shell,
                    torus,
                    Facing::Outward,
                    Name::numbered(None, Token::Side, n),
                    None,
                    vec![],
                );
                body
            }
            _ => return Err("a piece has one curved side at most".into()),
        };
        let boxes: Vec<BodyId> = self
            .sides
            .iter()
            .enumerate()
            .filter_map(|(k, side)| match *side {
                Side::Plane { point, normal } => {
                    let foot = about - normal * (about - point).dot(normal);
                    let plane = EndPlane { point: foot, normal };
                    Some(beyond(world, PIECE_NAMES * n + k as u32 + 1, plane, BEYOND_SIZE))
                }
                _ => None,
            })
            .collect();
        if boxes.is_empty() {
            return Ok(vec![whole]);
        }
        let cut = world
            .boolean(whole, &boxes, BoolOp::Subtract)
            .map_err(|error| format!("cut: {error:?}"))?
            .bodies;
        let unbounded = cut.iter().any(|&body| {
            world.body(body).faces().any(|face| {
                let bounds = face.space_box();
                (bounds.min - about).max_norm() > BOUNDED || (bounds.max - about).max_norm() > BOUNDED
            })
        });
        // What is cut out of a solid may reach as far as its sides let it: it takes away only what is there.
        if unbounded && !self.cut {
            return Err(UNBOUNDED.into());
        }
        Ok(cut)
    }
}

impl Piece {
    /// The solids of a ring ([`Piece::solids`]): its tube built in two halves from the seam of its torus, each over
    /// [`HALF_TUBE`], each less a box beyond the plane that ends it (`ends`) and beyond every other plane of the piece
    /// but the one that ends the other half; the halves united.
    ///
    /// # Errors
    /// The failure of the revolve or of a Boolean; a half that its plane does not end (unbounded).
    fn ring_solids(&self, world: &mut World, n: u32, about: Vec3, ends: [usize; 2]) -> Result<Vec<BodyId>, String> {
        let Some(&Side::Torus {
            centre,
            axis,
            seam,
            major,
            minor,
        }) = self.sides.iter().find(|side| matches!(side, Side::Torus { .. }))
        else {
            return Err("a ring has a torus".into());
        };
        let numbered = |token: Token| Name::numbered(None, token, n);
        let mut parts = Vec::new();
        for (half, forward) in [(0, false), (1, true)] {
            // The half is turned about `about`, from the seam towards `onward`.
            let (turn, onward) = if forward {
                (axis, axis.cross(seam))
            } else {
                (-axis, seam.cross(axis))
            };
            let in_plane = |origin: Vec3| Frame::new(origin, onward, seam).expect("the seam lies across the turn");
            let circle = ProfileLoop {
                segments: vec![ProfileSegment {
                    curve: Curve::Circle(Circle::new(in_plane(centre + seam * major), minor)),
                    t0: 0.0,
                    t1: TAU,
                    direction: Direction::Along,
                    name: numbered(Token::Circle),
                }],
                corners: vec![],
            };
            let sheet = world
                .planar_sheet(
                    Plane::new(in_plane(centre)),
                    &[circle],
                    numbered(Token::Region),
                    numbered(Token::Body),
                )
                .map_err(|error| format!("the section of a ring: {error:?}"))?;
            let tube = world.revolve(
                sheet,
                &Line::new(centre, turn),
                HALF_TUBE,
                numbered(Token::Body),
                |_, cell| {
                    Some(match cell {
                        SweepCell::Side(..) => numbered(Token::Side),
                        SweepCell::Cap(_, SweepEnd::Start) => numbered(Token::Start),
                        SweepCell::Cap(_, SweepEnd::End) => numbered(Token::End),
                        SweepCell::Rail(..) | SweepCell::EdgeCopy(..) | SweepCell::VertexCopy(..) => return None,
                    })
                },
            );
            world.remove_body(sheet);
            let tube = tube.map_err(|error| format!("the tube of a ring: {error:?}"))?;
            let boxes: Vec<BodyId> = self
                .sides
                .iter()
                .enumerate()
                .filter(|&(k, _)| k != ends[1 - half])
                .filter_map(|(k, side)| match *side {
                    Side::Plane { point, normal } => {
                        let foot = about - normal * (about - point).dot(normal);
                        let plane = EndPlane { point: foot, normal };
                        let name = PIECE_NAMES * (2 * n + half as u32) + k as u32 + 1;
                        Some(beyond(world, name, plane, BEYOND_SIZE))
                    }
                    _ => None,
                })
                .collect();
            let cut = world
                .boolean(tube, &boxes, BoolOp::Subtract)
                .map_err(|error| format!("cut: {error:?}"))?
                .bodies;
            let unended = cut.iter().any(|&body| {
                world
                    .body(body)
                    .faces()
                    .any(|face| *face.name() == numbered(Token::End))
            });
            if unended {
                return Err(UNBOUNDED.into());
            }
            parts.extend(cut);
        }
        match parts[..] {
            [] | [_] => Ok(parts),
            [first, ref rest @ ..] => {
                let done = world
                    .boolean(first, rest, BoolOp::Unite)
                    .map_err(|error| format!("the halves of a ring: {error:?}"))?;
                world.merge_faces_along(&done.edges);
                Ok(done.bodies)
            }
        }
    }
}

/// The angle over which each half of the tube of a ring is built from its seam, in rad: 175°, short of half a turn, so
/// that a plane through the axis meets a half once.
const HALF_TUBE: f64 = 175.0 * PI / 180.0;

/// How many names a piece takes for the boxes beyond its planes: more than a piece has sides.
const PIECE_NAMES: u32 = 10;

/// The failure of a piece that its sides do not bound ([`Piece::solids`]).
const UNBOUNDED: &str = "a piece is unbounded";

/// The failure of a model whose cut pieces are cut out of pieces that are not one solid.
const APART: &str = "a piece is cut out of pieces that lie apart";

/// The failure of a ring that its sides do not tell ([`Piece::solids`]).
const AMBIGUOUS: &str = "a ring is not told by its sides";

/// How exactly the volume of a ring is measured for the comparison of its two constructions, in mm³.
const VOLUME_ACCURACY: f64 = 1e-3;

/// How far the volumes of the two constructions of a ring may lie apart, as a part of the volume: above the accuracy of
/// the measure for every ring of the fuzz, below any part of a tube a plane can cut off.
const SAME_VOLUME: f64 = 1e-6;

/// A solid built of pieces: their union.
#[derive(Clone, Debug, PartialEq)]
pub(crate) struct Model {
    pub pieces: Vec<Piece>,
}

/// A face of a model: the side `.1` of its piece `.0`.
pub(crate) type Label = (usize, usize);

impl Model {
    /// A point about which the solid lies: the mean of the middles of its pieces.
    fn middle(&self) -> Vec3 {
        let sum = self.pieces.iter().fold(Vec3::ZERO, |sum, piece| sum + piece.middle());
        sum * (1.0 / self.pieces.len() as f64)
    }

    /// The faces `labels` and every other face of the model that lies on a face of `bodies` with one of them: the
    /// sides that a motion of those faces moves. A face that several pieces have is a side of each.
    fn moved_with(&self, world: &World, bodies: &[BodyId], labels: &[Label]) -> Vec<Label> {
        let of =
            |label: Label| -> Vec<FaceId> { bodies.iter().flat_map(|&body| self.faces(world, body, label)).collect() };
        let chosen: Vec<FaceId> = labels.iter().flat_map(|&label| of(label)).collect();
        self.parts()
            .into_iter()
            .filter(|other| labels.contains(other) || of(*other).iter().any(|face| chosen.contains(face)))
            .collect()
    }

    /// The faces of `body` on the sides `labels`, each once, in the order of the labels.
    fn faces_of(&self, world: &World, body: BodyId, labels: &[Label]) -> Vec<FaceId> {
        let mut faces: Vec<FaceId> = Vec::new();
        for &label in labels {
            for face in self.faces(world, body, label) {
                if !faces.contains(&face) {
                    faces.push(face);
                }
            }
        }
        faces
    }

    /// Whether `body` shows the side `label` of its piece: a face on it meets a face on another side of the piece
    /// along an edge of the piece (the middle of the edge lies in the piece), which tells the solid that the two are
    /// sides of one piece. A piece of one side (a ball) shows it wherever it has a face, and so does a piece that is
    /// cut out: its side bounds what is cut away wherever it has a face, and where it has none it lies outside the
    /// solid and bounds nothing. A sharp solid is asked: a round takes the edge between two sides away.
    fn shows(&self, world: &World, body: BodyId, (piece, side): Label) -> bool {
        let of = &self.pieces[piece];
        if of.cut || of.sides.len() == 1 {
            return !self.faces(world, body, (piece, side)).is_empty();
        }
        let another = |face: FaceRef<'_>| {
            of.sides
                .iter()
                .enumerate()
                .any(|(k, other)| k != side && other.lies_on(face))
        };
        world.body(body).faces().any(|face| {
            of.sides[side].lies_on(face)
                && face.lanes().any(|lane| {
                    of.holds(lane.edge().middle()) && lane.partner().is_some_and(|across| another(across.face()))
                })
        })
    }

    /// Whether `body` determines the pieces of the model: it shows every side of every piece united into it, and a
    /// side at least of every piece cut out of it ([`Model::shows`]). A side of a cut piece that the solid does not
    /// show lies outside it and bounds nothing.
    fn is_determined_by(&self, world: &World, body: BodyId) -> bool {
        self.pieces.iter().enumerate().all(|(i, piece)| {
            let mut sides = (0..piece.sides.len()).map(|j| (i, j));
            if piece.cut {
                sides.any(|label| self.shows(world, body, label))
            } else {
                sides.all(|label| self.shows(world, body, label))
            }
        })
    }

    /// The model without the sides of its cut pieces that its solid does not show: such a side lies outside the solid
    /// and bounds nothing of it, so the solid tells nothing of it, and what is cut out reaches as far as the sides the
    /// solid shows let it (a slot through a plate is its four walls, a pocket its walls and its floor). A cut piece
    /// the solid shows no side of is kept as it is. The model as it is where its solid is not one.
    ///
    /// # Errors
    /// The failure to build the solid.
    fn without_hidden_cuts(&self, solids: &Solids<Model>) -> Result<Model, String> {
        let Built { world, bodies, .. } = solids.united(self)?;
        let [body] = bodies[..] else {
            return Ok(self.clone());
        };
        let pieces = self
            .pieces
            .iter()
            .enumerate()
            .map(|(i, piece)| {
                let shown: Vec<Side> = (0..piece.sides.len())
                    .filter(|&j| !self.faces(&world, body, (i, j)).is_empty())
                    .map(|j| piece.sides[j])
                    .collect();
                if !piece.cut || shown.is_empty() {
                    return piece.clone();
                }
                Piece {
                    sides: shown,
                    ends: None,
                    cut: true,
                }
            })
            .collect();
        Ok(Model { pieces })
    }

    /// Whether the model united is one solid that determines its pieces ([`Model::is_determined_by`]): what a case of
    /// the fuzz needs of the solid its last motion is applied to.
    ///
    /// # Errors
    /// The failure to build the solid.
    fn shows_all(&self, solids: &Solids<Model>) -> Result<bool, String> {
        let Built { world, bodies, .. } = solids.united(self)?;
        let [body] = bodies[..] else {
            return Ok(false);
        };
        Ok(self.is_determined_by(&world, body))
    }

    /// The model with the sides `labels` moved by `motion` and then offset by `distance` out of the material of the
    /// solid: out of a piece united into it, into a piece cut out of it.
    fn with_moved(&self, labels: &[Label], motion: &Transform, distance: f64) -> Model {
        let pieces = self
            .pieces
            .iter()
            .enumerate()
            .map(|(i, piece)| {
                if !labels.iter().any(|&(of, _)| of == i) {
                    return piece.clone();
                }
                let sides = piece
                    .sides
                    .iter()
                    .enumerate()
                    .map(|(j, side)| match labels.contains(&(i, j)) {
                        true => side.moved(motion).offset(if piece.cut { -distance } else { distance }),
                        false => *side,
                    })
                    .collect();
                Piece {
                    sides,
                    ends: piece.ends,
                    cut: piece.cut,
                }
            })
            .collect();
        Model { pieces }
    }
}

impl Assembled for Model {
    type Face = Label;

    fn parts(&self) -> Vec<Label> {
        self.pieces
            .iter()
            .enumerate()
            .flat_map(|(i, piece)| (0..piece.sides.len()).map(move |j| (i, j)))
            .collect()
    }

    /// The pieces united, less the pieces that are cut out ([`Piece::cut`]); the faces the Booleans leave side by
    /// side on one surface merged, as the features of a part merge them.
    ///
    /// # Errors
    /// Those of the pieces and of the Booleans; [`APART`] where a piece is cut out of pieces that are not one solid.
    fn united(&self, world: &mut World) -> Result<Vec<BodyId>, String> {
        let about = self.middle();
        let (mut all, mut cuts) = (Vec::new(), Vec::new());
        for (n, piece) in self.pieces.iter().enumerate() {
            let solids = piece.solids(world, n as u32 + 1, about)?;
            if piece.cut {
                cuts.extend(solids);
            } else {
                all.extend(solids);
            }
        }
        let mut bodies = match all[..] {
            [] | [_] => all,
            [first, ref rest @ ..] => {
                let done = world
                    .boolean(first, rest, BoolOp::Unite)
                    .map_err(|error| format!("unite: {error:?}"))?;
                world.merge_faces_along(&done.edges);
                done.bodies
            }
        };
        if !cuts.is_empty() {
            let body = match bodies[..] {
                // Nothing is left to cut from: nothing is left.
                [] => {
                    for cut in cuts {
                        world.remove_body(cut);
                    }
                    return Ok(Vec::new());
                }
                [body] => body,
                _ => return Err(APART.into()),
            };
            let done = world
                .boolean(body, &cuts, BoolOp::Subtract)
                .map_err(|error| format!("cut: {error:?}"))?;
            world.merge_faces_along(&done.edges);
            bodies = done.bodies;
        }
        name_all(world);
        Ok(bodies)
    }

    /// The faces of `body` on the surface of the side that bound its piece somewhere ([`Side::bounds`]), no blends.
    fn faces(&self, world: &World, body: BodyId, (piece, side): Label) -> Vec<FaceId> {
        let of = &self.pieces[piece];
        world
            .body(body)
            .faces()
            .filter(|face| face.blend().is_none() && of.sides[side].bounds(*face, of.cut) && of.is_bounded_by(*face))
            .map(|face| face.id())
            .collect()
    }
}

/// One motion of Edit Face: the faces moved together (one face, or the faces of one piece), the similarity, and the
/// offset after it, out of the material.
#[derive(Clone, Debug)]
pub(crate) struct Edit {
    pub faces: Vec<Label>,
    pub motion: Transform,
    pub distance: f64,
}

/// A case of the fuzz.
#[derive(Clone, Debug)]
pub(crate) struct FuzzCase {
    /// The solid before the motions.
    pub model: Model,
    /// The pairs of faces whose edges are rounded; only with one motion.
    pub rounds: Vec<[Label; 2]>,
    /// The radius of the rounds.
    pub radius: f64,
    /// The motions, one after the other, each on the result of the one before.
    pub edits: Vec<Edit>,
}

/// The models of `case` after each of its motions, built in general: the last is the solid the general case builds,
/// the one before it the solid the last motion is applied to.
///
/// # Errors
/// The failure to build the solid a motion is applied to.
fn models_after(case: &FuzzCase, solids: &Solids<Model>) -> Result<Vec<Model>, String> {
    let mut models = vec![case.model.clone()];
    for edit in &case.edits {
        let model = models.last().expect("the model given");
        let before = solids.united(model)?;
        let labels = model.moved_with(&before.world, &before.bodies, &edit.faces);
        models.push(model.with_moved(&labels, &edit.motion, edit.distance));
    }
    Ok(models)
}

/// The operation of `case`, measured to `target`: the solid built, rounded, and its motions made one after the other.
/// The outer error is that of building the solid, of a motion before the last, or of a face that is not there: no case.
fn operated(case: &FuzzCase, kept: &Solids<Model>, target: f64) -> Result<Result<Vec<Measure>, String>, String> {
    if kept.united(&case.model)?.bodies.len() != 1 {
        return Err("the pieces are not one solid".into());
    }
    let Built {
        parts: mut model,
        mut world,
        bodies: mut solids,
    } = kept.before(&case.model, &case.rounds, case.radius)?;
    for (k, edit) in case.edits.iter().enumerate() {
        let with: Vec<(BodyId, Vec<FaceId>)> = solids
            .iter()
            .map(|&body| (body, model.faces_of(&world, body, &edit.faces)))
            .filter(|(_, faces)| !faces.is_empty())
            .collect();
        let [(body, chosen)] = &with[..] else {
            return Err(format!("motion {k}: the faces lie on {} solids", with.len()));
        };
        let labels = model.moved_with(&world, &solids, &edit.faces);
        let last = k + 1 == case.edits.len();
        match world.move_faces(*body, chosen, &edit.motion, edit.distance, keep) {
            Ok(Some(result)) => {
                solids.retain(|solid| solid != body);
                solids.extend(result);
            }
            Ok(None) => {}
            Err(error) if last => return Ok(Err(format!("{error:?}"))),
            Err(error) => return Err(format!("motion {k} fails: {error:?}")),
        }
        model = model.with_moved(&labels, &edit.motion, edit.distance);
    }
    // With `EFUZZ_DIAGNOSE` set, a face of the result that faces into its piece is told as such, to class the cases
    // that give another solid.
    if std::env::var("EFUZZ_DIAGNOSE").is_ok() {
        let against = solids
            .iter()
            .flat_map(|&solid| world.body(solid).faces())
            .filter(|face| face.blend().is_none())
            .filter(|&face| {
                model
                    .pieces
                    .iter()
                    .filter(|piece| !piece.cut)
                    .flat_map(|piece| piece.sides.iter())
                    .any(|side| side.lies_against(face))
            })
            .count();
        if against > 0 {
            return Ok(Err(format!("DIAGNOSED {against} faces face into their piece")));
        }
        // A face of a piece whose vertex lies outside every piece that has the face: the face has grown beyond the
        // sides of its piece. Asked of a sharp solid: beside a round the faces of a piece end at its contact curves.
        let beyond = solids
            .iter()
            .flat_map(|&solid| world.body(solid).faces())
            .filter(|face| face.blend().is_none() && case.rounds.is_empty())
            .filter(|&face| {
                let of: Vec<&Piece> = model
                    .pieces
                    .iter()
                    .filter(|piece| !piece.cut && piece.sides.iter().any(|side| side.lies_on(face)))
                    .collect();
                !of.is_empty()
                    && face.lanes().any(|lane| {
                        lane.start_vertex().is_some_and(|vertex| {
                            !of.iter().any(|piece| {
                                piece
                                    .sides
                                    .iter()
                                    .all(|side| side.outside(vertex.point()) <= DIAGNOSED_BEYOND)
                            })
                        })
                    })
            })
            .count();
        if beyond > 0 {
            return Ok(Err(format!("DIAGNOSED {beyond} faces reach beyond their piece")));
        }
    }
    Ok(measures_to(&mut world, &solids, target))
}

/// Runs `case` against its general case.
pub(crate) fn run(case: &FuzzCase) -> Outcome {
    run_among(case, &Solids::default())
}

/// [`run`] for one of several cases, which have the solids of `solids` in common.
fn run_among(case: &FuzzCase, solids: &Solids<Model>) -> Outcome {
    // The solid the last motion is applied to, and the solid after it.
    let (before, after) = match models_after(case, solids) {
        Ok(mut models) => {
            let after = models.pop().expect("the model given");
            (models.pop().unwrap_or_else(|| after.clone()), after)
        }
        Err(error) => return Outcome::NoCase(error),
    };
    // The solid the last motion is applied to determines its pieces only where it shows every side of them.
    match before.shows_all(solids) {
        Ok(true) => {}
        Ok(false) => return Outcome::NoCase("the solid before the last motion hides a side of a piece".into()),
        Err(error) => return Outcome::NoCase(error),
    }
    // A piece that its sides no longer bound after the motion (a plane that ends a ring turned off its tube) has no
    // solid built in general: no reference, no case.
    let unbounded = catch_unwind(AssertUnwindSafe(|| solids.united(&after).map(|_| ())));
    if let Ok(Err(error)) = unbounded
        && (error == UNBOUNDED || error == AMBIGUOUS)
    {
        return Outcome::NoCase(error);
    }
    judged(
        |target| operated(case, solids, target),
        || Ok(shown_anew(&solids.united(&before)?, &solids.united(&after)?)),
        |target| {
            general_of(
                &solids.united(&case.model)?,
                solids.united(&after)?,
                &case.rounds,
                case.radius,
                target,
            )
        },
        |_| None,
    )
}

/// How far a vertex of a face lies outside its piece before the diagnosis of [`operated`] tells it, in mm: above the
/// tolerance of any vertex of a round, below every size of the fuzz.
const DIAGNOSED_BEYOND: f64 = 1e-2;

/// One degree in radians.
const DEGREE: f64 = PI / 180.0;

/// The radius of the rounds of the fuzz, in mm.
const ROUND_RADIUS: f64 = 3.0;

/// The motions drawn per face of a layout.
const MOTIONS_PER_FACE: usize = 2;

/// The cases of two motions in a row drawn per layout.
const SEQUENCES_PER_LAYOUT: usize = 3;

impl Stream {
    /// The next whole number below `below`.
    fn index(&mut self, below: usize) -> usize {
        ((self.next() * below as f64) as usize).min(below - 1)
    }

    /// The next point with each coordinate within `reach` of 0.
    fn point(&mut self, reach: f64) -> Vec3 {
        Vec3::new(
            self.between(-reach, reach),
            self.between(-reach, reach),
            self.between(-reach, reach),
        )
    }

    /// The next frame of three perpendicular unit vectors: those of the world for one draw in two, any otherwise.
    fn axes(&mut self) -> [Vec3; 3] {
        if self.next() < 0.5 {
            return [Vec3::X, Vec3::Y, Vec3::Z];
        }
        let z = self.direction();
        let x = self.across(z);
        [x, z.cross(x), z]
    }

    /// The next block: half-sizes between 8 and 30, about a point within 15 of `near`.
    fn block(&mut self, near: Vec3) -> Piece {
        let half = [
            self.between(8.0, 30.0),
            self.between(8.0, 30.0),
            self.between(8.0, 30.0),
        ];
        let centre = near + self.point(15.0);
        Piece::block(centre, self.axes(), half)
    }

    /// The next column: a radius between 4 and 16 and a length between 30 and 80, its middle within 12 of `near`.
    fn column(&mut self, near: Vec3) -> Piece {
        let axis = self.axes()[2];
        let (radius, length) = (self.between(4.0, 16.0), self.between(30.0, 80.0));
        let middle = near + self.point(12.0);
        Piece::column(middle - axis * (length / 2.0), axis, radius, length)
    }

    /// The next ball: a radius between 8 and 26 about a point within 15 of `near`.
    fn ball(&mut self, near: Vec3) -> Piece {
        let radius = self.between(8.0, 26.0);
        Piece::ball(near + self.point(15.0), radius)
    }

    /// The next ring on the plane through `foot` across `axis`: a tube of a radius between 8 and 20 about a circle
    /// larger by 15 to 50, its middle between half its radius below and above the plane, over 60° to 170°, the middle
    /// of its arc at `through`.
    fn ring(&mut self, foot: Vec3, axis: Vec3, through: Vec3) -> Piece {
        let minor = self.between(8.0, 20.0);
        let major = minor + self.between(15.0, 50.0);
        let lift = minor * self.between(-0.5, 0.5);
        let angle = self.between(60.0, 170.0) * DEGREE;
        let x = self.across(axis);
        // The axis stands so that the middle of the arc, at `major` along `x`, lies at `through`.
        let on_plane = through - axis * (through - foot).dot(axis);
        Piece::ring(on_plane - x * major, axis, x, major, minor, lift, angle)
    }

    /// The next model with the name of its family: two or three pieces that reach into each other about the origin.
    fn model(&mut self) -> (&'static str, Model) {
        let origin = Vec3::ZERO;
        let (family, pieces) = match self.index(8) {
            0 => ("block-column", vec![self.block(origin), self.column(origin)]),
            1 => ("block-block", vec![self.block(origin), self.block(origin)]),
            2 => ("column-column", vec![self.column(origin), self.column(origin)]),
            3 => ("ball-block", vec![self.ball(origin), self.block(origin)]),
            4 => {
                // Two rings standing on one plane, the second crossing the first: the reports of two revolves.
                let axis = self.axes()[2];
                let first = self.ring(origin, axis, origin);
                let second = self.ring(origin, axis, origin);
                ("rings-on-a-plane", vec![first, second])
            }
            5 => {
                let axis = self.axes()[2];
                (
                    "ring-column",
                    vec![self.ring(origin, axis, origin), self.column(origin)],
                )
            }
            6 => {
                // A column whose start lies in a side of a block, one face with it: the reports of a column through
                // the bottom of a block.
                let axes = self.axes();
                let half = [
                    self.between(15.0, 30.0),
                    self.between(15.0, 30.0),
                    self.between(15.0, 30.0),
                ];
                let (radius, length) = (self.between(4.0, 12.0), self.between(40.0, 90.0));
                // The start straddles an edge of the side it lies in, so that the solid shows it: its middle within
                // half its radius of that edge.
                let off = axes[1] * (half[1] + radius * self.between(-0.5, 0.5))
                    + axes[2] * self.between(-0.5 * half[2], 0.5 * half[2]);
                let start = origin - axes[0] * half[0] + off;
                (
                    "block-flush-column",
                    vec![
                        Piece::block(origin, axes, half),
                        Piece::column(start, axes[0], radius, length),
                    ],
                )
            }
            _ => (
                "block-column-ball",
                vec![self.block(origin), self.column(origin), self.ball(origin)],
            ),
        };
        (family, Model { pieces })
    }

    /// The next model with a piece cut out of it, with the name of its family: a block about the origin and the block
    /// or column cut out of it, as the reports of a slot have it.
    ///
    /// | Family | The piece cut out |
    /// |---|---|
    /// | `plate-slot` | a block through a plate, turned in it by any angle |
    /// | `plate-column-slot` | the same, with a column united with the plate before the slot is cut |
    /// | `block-pocket` | a block that enters the top of a block and ends in it |
    /// | `block-notch` | the same over an edge of the top |
    /// | `block-hole` | a column along the height of a block, through it or ending in it |
    fn cut_model(&mut self) -> (&'static str, Model) {
        let origin = Vec3::ZERO;
        let axes = self.axes();
        let (family, pieces) = match self.index(6) {
            kind @ (0..=2) => {
                let half = [
                    self.between(30.0, 45.0),
                    self.between(30.0, 45.0),
                    self.between(4.0, 8.0),
                ];
                let angle = self.between(0.0, PI);
                let along = axes[0] * cos(angle) + axes[1] * sin(angle);
                let slot = [
                    self.between(8.0, 16.0),
                    self.between(3.0, 7.0),
                    half[2] + self.between(2.0, 6.0),
                ];
                let centre = origin + axes[0] * self.between(-6.0, 6.0) + axes[1] * self.between(-6.0, 6.0);
                let plate = Piece::block(origin, axes, half);
                let cut = Piece::block(centre, [along, axes[2].cross(along), axes[2]], slot).cut_out();
                if kind == 2 {
                    ("plate-column-slot", vec![plate, self.column(origin), cut])
                } else {
                    ("plate-slot", vec![plate, cut])
                }
            }
            kind @ (3 | 4) => {
                let half = [
                    self.between(15.0, 30.0),
                    self.between(15.0, 30.0),
                    self.between(15.0, 30.0),
                ];
                let pocket = [
                    self.between(5.0, 12.0),
                    self.between(5.0, 12.0),
                    self.between(4.0, 10.0),
                ];
                // How deep the pocket reaches below the top; the rest of it stands out of the block.
                let depth = self.between(2.0, 2.0 * pocket[2] - 1.0);
                let over_edge = kind == 4;
                let across = if over_edge {
                    half[0]
                } else {
                    (half[0] - pocket[0] - 2.0) * self.between(-1.0, 1.0)
                };
                let centre = origin
                    + axes[2] * (half[2] - depth + pocket[2])
                    + axes[0] * across
                    + axes[1] * ((half[1] - pocket[1] - 2.0) * self.between(-1.0, 1.0));
                let block = Piece::block(origin, axes, half);
                let cut = Piece::block(centre, axes, pocket).cut_out();
                (if over_edge { "block-notch" } else { "block-pocket" }, vec![block, cut])
            }
            _ => {
                let half = [
                    self.between(15.0, 30.0),
                    self.between(15.0, 30.0),
                    self.between(15.0, 30.0),
                ];
                let radius = self.between(3.0, 8.0);
                let at = origin
                    + axes[0] * ((half[0] - radius - 2.0) * self.between(-1.0, 1.0))
                    + axes[1] * ((half[1] - radius - 2.0) * self.between(-1.0, 1.0));
                // Through the block, or from within it out of its top.
                let (start, length) = if self.next() < 0.5 {
                    (at - axes[2] * (half[2] + 5.0), 2.0 * half[2] + 10.0)
                } else {
                    let depth = self.between(3.0, 2.0 * half[2] - 3.0);
                    (at + axes[2] * (half[2] - depth), depth + 5.0)
                };
                let block = Piece::block(origin, axes, half);
                (
                    "block-hole",
                    vec![block, Piece::column(start, axes[2], radius, length).cut_out()],
                )
            }
        };
        (family, Model { pieces })
    }

    /// The next model of the layout `index`: a union of pieces below [`CUT_LAYOUTS_FROM`] ([`Stream::model`]), a solid
    /// with a piece cut out of it from there on ([`Stream::cut_model`]), the cut piece by the sides the solid shows.
    fn model_of(&mut self, index: usize, solids: &Solids<Model>) -> (&'static str, Model) {
        if index < CUT_LAYOUTS_FROM {
            return self.model();
        }
        // What is cut out is bounded by the sides the solid shows of it ([`Model::without_hidden_cuts`]).
        let (family, model) = self.cut_model();
        let shown = model.without_hidden_cuts(solids).unwrap_or_else(|_| model.clone());
        (family, shown)
    }

    /// The next motion of a face whose middle is `pivot` and whose normal there is `z`, with its kind: a shift along
    /// the normal, a turn about an axis in the face, a scaling about the middle, a shift across the normal, an offset,
    /// or a shift with a turn.
    fn motion(&mut self, pivot: Vec3, z: Vec3) -> (&'static str, Transform, f64) {
        let x = z.any_perpendicular();
        let y = z.cross(x);
        let signed = |stream: &mut Stream, lo: f64, hi: f64| {
            let size = stream.between(lo, hi);
            if stream.next() < 0.5 { -size } else { size }
        };
        match self.index(10) {
            0..=2 => ("shift", Transform::from_translation(z * signed(self, 1.0, 40.0)), 0.0),
            3 | 4 => {
                let about = if self.next() < 0.5 { x } else { y };
                let angle = signed(self, 2.0, 50.0) * DEGREE;
                ("turn", Transform::from_rotation_about(pivot, about, angle), 0.0)
            }
            5 => ("scale", Transform::from_scale_about(pivot, self.between(0.6, 1.6)), 0.0),
            6 => ("across", Transform::from_translation(x * signed(self, 1.0, 25.0)), 0.0),
            7 | 8 => ("offset", Transform::IDENTITY, signed(self, 1.0, 20.0)),
            _ => {
                let shift = Transform::from_translation(z * signed(self, 1.0, 25.0));
                let angle = signed(self, 2.0, 30.0) * DEGREE;
                (
                    "combined",
                    shift.then(&Transform::from_rotation_about(pivot, x, angle)),
                    0.0,
                )
            }
        }
    }
}

impl Stream {
    /// The next motion of a piece whose middle is `middle`, with its kind: a shift by 1 to 40 along an axis, a turn
    /// about an axis through its middle by 5° up to half a turn, or by one, two or three quarter turns. The axis is one
    /// of the world for one draw in two, any otherwise ([`Stream::axes`]).
    fn piece_motion(&mut self, middle: Vec3) -> (&'static str, Transform) {
        let [axis, _, _] = self.axes();
        let sign = if self.next() < 0.5 { -1.0 } else { 1.0 };
        match self.index(4) {
            0 | 1 => (
                "shift",
                Transform::from_translation(axis * (sign * self.between(1.0, 40.0))),
            ),
            2 => {
                let angle = sign * self.between(5.0, 180.0) * DEGREE;
                ("turn", Transform::from_rotation_about(middle, axis, angle))
            }
            _ => {
                let quarters = 1 + self.index(3);
                (
                    "quarters",
                    Transform::from_rotation_about(middle, axis, quarters as f64 * PI / 2.0),
                )
            }
        }
    }
}

/// The stream of the layout `index` of the seed `seed`: every layout draws from its own, so that the cases of one do
/// not depend on how many numbers another drew.
fn stream_of(seed: u64, index: usize) -> Stream {
    let mut stream = Stream(seed.wrapping_mul(LAYOUT_STRIDE).wrapping_add(index as u64));
    // The first numbers of streams with near seeds lie near each other: a few are drawn and dropped.
    for _ in 0..SETTLE {
        stream.next();
    }
    stream
}

/// How far apart the seeds of the streams of two seeds of the fuzz lie: more than any number of layouts.
const LAYOUT_STRIDE: u64 = 1_000_003;

/// How many numbers a stream draws before its layout: enough for the bits of the seed to reach the upper bits.
const SETTLE: usize = 4;

/// The frame of a motion of the face `label` of `model` in `world`: the middle of its faces on `bodies` and the normal
/// of the first of them at its inner point. None where the solid has no such face.
fn handle(world: &World, model: &Model, bodies: &[BodyId], label: Label) -> Option<(Vec3, Vec3)> {
    let faces: Vec<FaceId> = bodies
        .iter()
        .flat_map(|&body| model.faces(world, body, label))
        .collect();
    let first = world.face(*faces.first()?);
    Some((pivot_of(world, &faces)?, first.normal(first.inner_point())))
}

/// The cases of the layout `index` of `seed` with the family of its model: per face the solid shows,
/// [`MOTIONS_PER_FACE`] motions, the first of them also with a round on one edge of the solid, and
/// [`SEQUENCES_PER_LAYOUT`] cases of two motions in a row. Each with a label; none where the pieces are not one solid.
fn cases_of(seed: u64, index: usize, solids: &Solids<Model>) -> (&'static str, Model, Vec<(String, FuzzCase)>) {
    let mut stream = stream_of(seed, index);
    let (family, model) = stream.model_of(index, solids);
    let mut cases = Vec::new();
    let Ok(Built { world, bodies, .. }) = solids.united(&model) else {
        return (family, model, cases);
    };
    let [body] = bodies[..] else {
        return (family, model, cases);
    };
    if !model.is_determined_by(&world, body) {
        return (family, model, cases);
    }
    // The faces the solid shows, a face that several pieces have once.
    let mut seen: Vec<FaceId> = Vec::new();
    let mut shown: Vec<Label> = Vec::new();
    for label in model.parts() {
        let faces = model.faces(&world, body, label);
        if !faces.is_empty() && !faces.iter().any(|face| seen.contains(face)) {
            seen.extend(faces);
            shown.push(label);
        }
    }
    // The pairs of faces with an edge between them, of which one is rounded.
    let pairs: Vec<[Label; 2]> = shown
        .iter()
        .enumerate()
        .flat_map(|(k, &a)| shown[k + 1..].iter().map(move |&b| [a, b]))
        .filter(|&pair| !model.edges_between(&world, body, pair).is_empty())
        .collect();
    let round = (!pairs.is_empty()).then(|| pairs[stream.index(pairs.len())]);
    for &label in &shown {
        let Some((pivot, normal)) = handle(&world, &model, &bodies, label) else {
            continue;
        };
        for k in 0..MOTIONS_PER_FACE {
            let (kind, motion, distance) = stream.motion(pivot, normal);
            let edit = Edit {
                faces: vec![label],
                motion,
                distance,
            };
            cases.push((
                format!("sharp {label:?} {kind}#{k}"),
                FuzzCase {
                    model: model.clone(),
                    rounds: Vec::new(),
                    radius: ROUND_RADIUS,
                    edits: vec![edit.clone()],
                },
            ));
            if let (0, Some(pair)) = (k, round) {
                cases.push((
                    format!("round{pair:?} {label:?} {kind}#{k}"),
                    FuzzCase {
                        model: model.clone(),
                        rounds: vec![pair],
                        radius: ROUND_RADIUS,
                        edits: vec![edit],
                    },
                ));
            }
        }
    }
    // Two motions in a row: the second is drawn in the frame its face has in the solid built with the first.
    for k in 0..SEQUENCES_PER_LAYOUT {
        if shown.is_empty() {
            break;
        }
        let first = shown[stream.index(shown.len())];
        let second = shown[stream.index(shown.len())];
        let Some((pivot, normal)) = handle(&world, &model, &bodies, first) else {
            continue;
        };
        let (kind, motion, distance) = stream.motion(pivot, normal);
        let one = FuzzCase {
            model: model.clone(),
            rounds: Vec::new(),
            radius: ROUND_RADIUS,
            edits: vec![Edit {
                faces: vec![first],
                motion,
                distance,
            }],
        };
        let Ok(models) = models_after(&one, solids) else {
            continue;
        };
        let between = models.last().expect("the model after the motion");
        let Ok(after) = solids.united(between) else {
            continue;
        };
        let Some((pivot, normal)) = handle(&after.world, between, &after.bodies, second) else {
            continue;
        };
        let (then, motion, distance) = stream.motion(pivot, normal);
        let mut two = one;
        two.edits.push(Edit {
            faces: vec![second],
            motion,
            distance,
        });
        cases.push((format!("sharp {first:?} {kind}, {second:?} {then}#{k}"), two));
    }
    (family, model, cases)
}

/// The motions drawn per piece of a layout ([`piece_cases_of`]).
const MOTIONS_PER_PIECE: usize = 2;

/// How far the seed of the stream of the motions of the pieces of a layout lies from the seed of the layout: the
/// motions of the pieces are drawn from a stream of their own, so that the cases of [`cases_of`] stay what they are.
const PIECE_SEEDS: u64 = 500_009;

/// The cases of the layout `index` of `seed` in which the faces of one piece are moved together, with the family of
/// its model, which is that of [`cases_of`]: per piece [`MOTIONS_PER_PIECE`] motions of all the faces the solid shows
/// of it ([`Stream::piece_motion`]), the first of them also with the round of [`cases_of`]'s kind on one edge of the
/// solid. The general case moves every side of the piece, and with it every side of another piece that lies on a
/// moved face ([`Model::moved_with`]). None where the pieces are not one solid that determines them
/// ([`Model::is_determined_by`]).
fn piece_cases_of(seed: u64, index: usize, solids: &Solids<Model>) -> (&'static str, Model, Vec<(String, FuzzCase)>) {
    let (family, model) = stream_of(seed, index).model_of(index, solids);
    let mut stream = stream_of(seed.wrapping_add(PIECE_SEEDS), index);
    let mut cases = Vec::new();
    let Ok(Built { world, bodies, .. }) = solids.united(&model) else {
        return (family, model, cases);
    };
    let [body] = bodies[..] else {
        return (family, model, cases);
    };
    if !model.is_determined_by(&world, body) {
        return (family, model, cases);
    }
    let shown: Vec<Label> = model
        .parts()
        .into_iter()
        .filter(|&label| !model.faces(&world, body, label).is_empty())
        .collect();
    let pairs: Vec<[Label; 2]> = shown
        .iter()
        .enumerate()
        .flat_map(|(k, &a)| shown[k + 1..].iter().map(move |&b| [a, b]))
        .filter(|&pair| !model.edges_between(&world, body, pair).is_empty())
        .collect();
    let round = (!pairs.is_empty()).then(|| pairs[stream.index(pairs.len())]);
    for (piece, of) in model.pieces.iter().enumerate() {
        let faces: Vec<Label> = shown.iter().copied().filter(|&(p, _)| p == piece).collect();
        if faces.is_empty() {
            continue;
        }
        for k in 0..MOTIONS_PER_PIECE {
            let (kind, motion) = stream.piece_motion(of.middle());
            let edit = Edit {
                faces: faces.clone(),
                motion,
                distance: 0.0,
            };
            cases.push((
                format!("sharp piece {piece} {kind}#{k}"),
                FuzzCase {
                    model: model.clone(),
                    rounds: Vec::new(),
                    radius: ROUND_RADIUS,
                    edits: vec![edit.clone()],
                },
            ));
            if let (0, Some(pair)) = (k, round) {
                cases.push((
                    format!("round{pair:?} piece {piece} {kind}#{k}"),
                    FuzzCase {
                        model: model.clone(),
                        rounds: vec![pair],
                        radius: ROUND_RADIUS,
                        edits: vec![edit],
                    },
                ));
            }
        }
    }
    (family, model, cases)
}

/// Every case of the layout `index` of `seed`, with the family of its model: those of [`cases_of`], then those of
/// [`piece_cases_of`].
fn every_case_of(seed: u64, index: usize, solids: &Solids<Model>) -> (&'static str, Model, Vec<(String, FuzzCase)>) {
    let (family, model, mut cases) = cases_of(seed, index, solids);
    cases.extend(piece_cases_of(seed, index, solids).2);
    (family, model, cases)
}

/// The layouts [`explore`] draws where the environment names no number.
const LAYOUTS: usize = 100;

/// The number of the first layout with a piece cut out: the layouts below it are unions of pieces, those from it on
/// a solid with a piece cut out of it ([`Stream::model_of`]). Above every number of a union that is drawn.
const CUT_LAYOUTS_FROM: usize = 1000;

/// The layouts with a piece cut out that [`explore`] draws where the environment names no number.
const CUT_LAYOUTS: usize = 60;

/// The threads [`explore`] runs on where the environment names none.
const THREADS: usize = 6;

/// The most characters of the detail of an outcome that [`explore`] prints.
const DETAIL_SHOWN: usize = 400;

/// Draws layouts from a seed and runs their cases ([`every_case_of`]), each against its general case, and prints one
/// line per case: not a test of its own. The environment chooses: `EFUZZ_SEED` the seed (1 where
/// unset), `EFUZZ_LAYOUTS` the number of layouts of unions, `EFUZZ_CUTS` that of the layouts with a piece cut out
/// (numbered from [`CUT_LAYOUTS_FROM`]), `EFUZZ_ONLY` the number of the one layout to run, `SWEEP_THREADS` the
/// threads. The models of
/// the layouts with a case that does not pass are printed at the end. A layout whose solid aborts while it is built in
/// general, before any case, is printed as such: the abort is one of the construction, not of Edit Face.
#[test]
#[ignore = "an exploration that prints, chosen by the environment"]
fn explore() {
    let number = |key: &str, default: usize| std::env::var(key).map_or(default, |v| v.parse().expect("a number"));
    let seed = number("EFUZZ_SEED", 1) as u64;
    let only: Option<usize> = std::env::var("EFUZZ_ONLY").ok().map(|v| v.parse().expect("a number"));
    let threads = number("SWEEP_THREADS", THREADS);
    let solids = Solids::default();
    let mut told: Vec<(usize, &str, String)> = Vec::new();
    let mut cases: Vec<FuzzCase> = Vec::new();
    let mut models: Vec<(usize, Model)> = Vec::new();
    std::panic::set_hook(Box::new(|_| {}));
    let unions = 0..number("EFUZZ_LAYOUTS", LAYOUTS);
    let cuts = CUT_LAYOUTS_FROM..CUT_LAYOUTS_FROM + number("EFUZZ_CUTS", CUT_LAYOUTS);
    for index in unions
        .chain(cuts)
        .filter(|index| only.is_none_or(|only| only == *index))
    {
        match catch_unwind(AssertUnwindSafe(|| every_case_of(seed, index, &solids))) {
            Ok((family, model, drawn)) => {
                models.push((index, model));
                for (label, case) in drawn {
                    told.push((index, family, label));
                    cases.push(case);
                }
            }
            Err(payload) => {
                let text: String = abort_text(payload).chars().take(DETAIL_SHOWN).collect();
                println!("EFUZZ SETUP-ABORTS {seed}/{index} | {text}");
            }
        }
    }
    let results = run_all(&cases, threads, |case| run_among(case, &solids));
    let mut failing: Vec<usize> = Vec::new();
    for ((index, family, label), (outcome, seconds)) in told.iter().zip(&results) {
        let detail: String = outcome.detail().chars().take(DETAIL_SHOWN).collect();
        println!(
            "EFUZZ {:<14} {seconds:>6.2}s {seed}/{index} {family} {label} | {detail}",
            outcome.kind()
        );
        if !outcome.passes() && !matches!(outcome, Outcome::NoCase(_)) && !failing.contains(index) {
            failing.push(*index);
        }
    }
    for (index, model) in models.iter().filter(|(index, _)| failing.contains(index)) {
        println!("EFUZZ layout {seed}/{index}: {model:?}");
    }
    let passed = results.iter().filter(|(outcome, _)| outcome.passes()).count();
    println!("EFUZZ passed {passed} of {}", results.len());
}

/// The seed of the layouts that run with every build ([`PASSING`]).
const GATE_SEED: u64 = 1;

/// The layouts of [`GATE_SEED`] among which [`PASSING`] lists those that run with every build.
const GATE_LAYOUTS: usize = 100;

/// The numbers of the layouts drawn from [`GATE_SEED`], among the first [`GATE_LAYOUTS`], whose every case passes or
/// is no case, and of which one at least is a case. A layout is added once all its cases pass.
const PASSING: [usize; 77] = [
    1, 2, 4, 5, 6, 7, 8, 9, 10, 12, 13, 14, 16, 17, 18, 19, 20, 21, 22, 23, 24, 25, 27, 28, 29, 30, 31, 32, 33, 34, 35,
    37, 38, 39, 41, 42, 43, 44, 47, 49, 50, 51, 53, 54, 55, 56, 57, 58, 59, 60, 61, 62, 63, 64, 66, 67, 68, 70, 71, 72,
    73, 75, 79, 81, 83, 85, 86, 87, 89, 90, 91, 92, 93, 95, 97, 98, 99,
];

/// The numbers of the layouts drawn from [`GATE_SEED`], among the first [`GATE_LAYOUTS`], whose every case of a piece
/// moved whole ([`piece_cases_of`]) passes or is no case, and of which one at least is a case. A layout is added once
/// all those cases pass.
const PASSING_WHOLE: [usize; 81] = [
    1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 12, 13, 14, 15, 16, 17, 18, 19, 20, 21, 22, 23, 27, 28, 29, 30, 31, 32, 33, 34, 35,
    36, 37, 38, 40, 41, 43, 44, 45, 46, 47, 49, 50, 51, 53, 54, 55, 56, 58, 59, 60, 61, 62, 63, 64, 66, 67, 68, 69, 70,
    71, 72, 73, 75, 76, 78, 79, 80, 81, 83, 85, 86, 89, 90, 91, 92, 93, 95, 97, 98, 99,
];

/// The numbers of the layouts with a piece cut out drawn from [`GATE_SEED`], among the first [`CUT_LAYOUTS`] of them,
/// whose every case ([`every_case_of`]) passes or is no case, and of which one at least is a case. A layout is added
/// once all its cases pass.
const PASSING_CUTS: [usize; 47] = [
    1000, 1001, 1002, 1003, 1006, 1007, 1008, 1009, 1010, 1011, 1012, 1013, 1014, 1016, 1017, 1019, 1020, 1023, 1024,
    1026, 1027, 1028, 1029, 1030, 1031, 1032, 1033, 1034, 1035, 1036, 1037, 1039, 1040, 1041, 1042, 1043, 1044, 1046,
    1047, 1049, 1050, 1051, 1052, 1054, 1056, 1057, 1058,
];

/// The cases of a layout of a seed, with the family of its model: [`cases_of`], [`piece_cases_of`] or both
/// ([`every_case_of`]).
type CasesOf = fn(u64, usize, &Solids<Model>) -> (&'static str, Model, Vec<(String, FuzzCase)>);

/// Asserts that every case of the layouts of [`PASSING`] with a number in `numbers` passes or is no case.
fn assert_layouts_pass(numbers: std::ops::Range<usize>) {
    assert_cases_pass(numbers, &PASSING, cases_of);
}

/// Asserts that every case of a piece moved whole of the layouts of [`PASSING_WHOLE`] with a number in `numbers`
/// passes or is no case.
fn assert_pieces_pass(numbers: std::ops::Range<usize>) {
    assert_cases_pass(numbers, &PASSING_WHOLE, piece_cases_of);
}

/// Asserts that every case of the layouts of [`PASSING_CUTS`] whose number among the layouts with a piece cut out
/// (from 0) lies in `numbers` passes or is no case.
fn assert_cuts_pass(numbers: std::ops::Range<usize>) {
    let numbers = CUT_LAYOUTS_FROM + numbers.start..CUT_LAYOUTS_FROM + numbers.end;
    assert_cases_pass(numbers, &PASSING_CUTS, every_case_of);
}

/// Asserts that every case `cases_of` draws for the layouts of `passing` with a number in `numbers` passes or is no
/// case.
fn assert_cases_pass(numbers: std::ops::Range<usize>, passing: &[usize], cases_of: CasesOf) {
    let mut failed = Vec::new();
    for index in numbers.filter(|index| passing.contains(index)) {
        let solids = Solids::default();
        let (family, _, cases) = cases_of(GATE_SEED, index, &solids);
        for (label, case) in cases {
            let outcome = run_among(&case, &solids);
            if !outcome.passes() && !matches!(outcome, Outcome::NoCase(_)) {
                let detail: String = outcome.detail().chars().take(DETAIL_SHOWN).collect();
                failed.push(format!(
                    "{GATE_SEED}/{index} {family} {label}: {} {detail}",
                    outcome.kind()
                ));
            }
        }
    }
    assert!(failed.is_empty(), "{}", failed.join("\n"));
}

#[test]
fn the_layouts_0_to_9_that_pass_stay_passing() {
    assert_layouts_pass(0..10);
}

#[test]
fn the_layouts_10_to_19_that_pass_stay_passing() {
    assert_layouts_pass(10..20);
}

#[test]
fn the_layouts_20_to_29_that_pass_stay_passing() {
    assert_layouts_pass(20..30);
}

#[test]
fn the_layouts_30_to_39_that_pass_stay_passing() {
    assert_layouts_pass(30..40);
}

#[test]
fn the_layouts_40_to_49_that_pass_stay_passing() {
    assert_layouts_pass(40..50);
}

#[test]
fn the_layouts_50_to_59_that_pass_stay_passing() {
    assert_layouts_pass(50..60);
}

#[test]
fn the_layouts_60_to_69_that_pass_stay_passing() {
    assert_layouts_pass(60..70);
}

#[test]
fn the_layouts_70_to_79_that_pass_stay_passing() {
    assert_layouts_pass(70..80);
}

#[test]
fn the_layouts_80_to_89_that_pass_stay_passing() {
    assert_layouts_pass(80..90);
}

#[test]
fn the_layouts_90_to_99_that_pass_stay_passing() {
    assert_layouts_pass(90..GATE_LAYOUTS);
}

#[test]
fn the_pieces_of_the_layouts_0_to_19_moved_whole_stay_passing() {
    assert_pieces_pass(0..20);
}

#[test]
fn the_pieces_of_the_layouts_20_to_39_moved_whole_stay_passing() {
    assert_pieces_pass(20..40);
}

#[test]
fn the_pieces_of_the_layouts_40_to_59_moved_whole_stay_passing() {
    assert_pieces_pass(40..60);
}

#[test]
fn the_pieces_of_the_layouts_60_to_79_moved_whole_stay_passing() {
    assert_pieces_pass(60..80);
}

#[test]
fn the_pieces_of_the_layouts_80_to_99_moved_whole_stay_passing() {
    assert_pieces_pass(80..GATE_LAYOUTS);
}

#[test]
fn the_layouts_with_a_piece_cut_out_0_to_14_that_pass_stay_passing() {
    assert_cuts_pass(0..15);
}

#[test]
fn the_layouts_with_a_piece_cut_out_15_to_29_that_pass_stay_passing() {
    assert_cuts_pass(15..30);
}

#[test]
fn the_layouts_with_a_piece_cut_out_30_to_44_that_pass_stay_passing() {
    assert_cuts_pass(30..45);
}

#[test]
fn the_layouts_with_a_piece_cut_out_45_to_59_that_pass_stay_passing() {
    assert_cuts_pass(45..CUT_LAYOUTS);
}

#[test]
fn a_column_lengthened_out_of_the_end_of_the_column_it_lies_along_shows_no_cap() {
    // A column of radius 12 along z from 0 to 60, and a column of radius 6 lying along its side, half in it, from
    // (10, 0, 10) over 40 along a direction that leans a little: both its ends are cut by the side of the thick one.
    // Its start moved out by 30 leaves the thick column through the end at z = 0. Read as a feature on the side of the
    // thick column it is closed by a cap on that cylinder, which would show below z = 0; the result has no such face
    // and is the two columns united, the thin one lengthened.
    let lean = Vec3::new(0.1, 0.05, 1.0);
    let axis = lean * (1.0 / lean.length());
    let model = Model {
        pieces: vec![
            Piece::column(Vec3::ZERO, Vec3::Z, 12.0, 60.0),
            Piece::column(Vec3::new(10.0, 0.0, 10.0), axis, 6.0, 40.0),
        ],
    };
    assert_eq!(model.shows_all(&Solids::default()), Ok(true));
    let case = FuzzCase {
        model: model.clone(),
        rounds: Vec::new(),
        radius: ROUND_RADIUS,
        edits: vec![Edit {
            faces: vec![(1, 1)],
            motion: Transform::IDENTITY,
            distance: 30.0,
        }],
    };
    let outcome = run(&case);
    assert!(matches!(outcome, Outcome::Same), "{outcome:?}");
    // No face of what the operation gives faces into its piece.
    let mut world = World::new();
    let bodies = model.united(&mut world).expect("the union");
    let start = model.faces(&world, bodies[0], (1, 1));
    let moved = world
        .move_faces(bodies[0], &start, &Transform::IDENTITY, 30.0, keep)
        .expect("the column lengthened")
        .expect("it moves");
    let after = model.with_moved(&[(1, 1)], &Transform::IDENTITY, 30.0);
    for face in moved.iter().flat_map(|&solid| world.body(solid).faces()) {
        let against = after
            .pieces
            .iter()
            .flat_map(|piece| piece.sides.iter())
            .any(|side| side.lies_against(face));
        assert!(!against, "{:?} faces into its piece", face.name());
    }
}

/// Runs the case `label` of the layout `index` drawn from [`GATE_SEED`], as [`explore`] prints it.
fn outcome_of(index: usize, label: &str) -> Outcome {
    let solids = Solids::default();
    let (_, _, cases) = every_case_of(GATE_SEED, index, &solids);
    let (_, case) = cases
        .into_iter()
        .find(|(of, _)| of == label)
        .expect("the layout has the case");
    run_among(&case, &solids)
}

#[test]
fn a_skin_with_a_gap_and_a_face_whose_loops_cross_fails_before_its_shells_are_asked_which_way_they_point() {
    // Layout 19: a ball that holds an edge of a block whole, and the far side of the block moved in until a face at
    // that edge keeps no region while, on an end of the block, the far edge crosses the arc of the ball. The skin has
    // a gap, so its shells are asked which way they point, by points in its faces; a face whose loops cross has no
    // inside, and the skin fails with that face first. Layout 24: the same with a round.
    for (index, label) in [
        (19, "sharp (1, 4) shift#1"),
        (24, "round[(0, 0), (1, 5)] (1, 1) combined#0"),
    ] {
        let outcome = outcome_of(index, label);
        assert!(matches!(outcome, Outcome::Same), "{index} {label}: {outcome:?}");
    }
}

#[test]
fn a_side_moved_past_a_column_across_an_edge_of_its_block_leaves_the_two_apart() {
    // Layout 28: a column that lies across an edge of a block, in a notch of the top and of a side that both run to
    // that edge, and another side of the block moved in past the column. The vertex of the three sides is drawn along
    // the edge past the vertex of the notch; the skin puts an edge between the two along the old edge, back over the
    // notch and over the edge before it. The loops of the top and of the side run twice over one line; asked, the skin
    // fails, and by its pieces the solid is the block and the column apart.
    let outcome = outcome_of(28, "sharp (0, 2) shift#1");
    assert!(matches!(outcome, Outcome::Same), "{outcome:?}");
}

#[test]
fn a_column_through_a_block_is_read_by_its_sides_after_its_side_was_turned() {
    // Layout 91: a column through a block, its side in two faces of one cylinder. The side is turned, and each face
    // takes its image for itself: one cylinder reached by two frames. Then an end of the column is moved in past the
    // block, where the skin fails; the solid is still the union of the block and the column by their sides, the two
    // faces of the side one side.
    let outcome = outcome_of(91, "sharp (1, 0) turn, (1, 2) offset#0");
    assert!(matches!(outcome, Outcome::Same), "{outcome:?}");
}

#[test]
fn a_slot_turned_until_its_walls_lie_the_other_way_round_is_cut_out_anew() {
    // Layout 1006: a slot through a plate, its four walls turned together by 153° about an axis that is not the
    // normal of the plate. The slot comes to lie through the plate the other way round: around the hole in the top its
    // walls follow each other in the opposite order, a solid the skin does not reach. The slot is a depression, the
    // space it takes away is read by its sides, and the plate less that space is the result.
    let outcome = outcome_of(1006, "sharp piece 1 turn#0");
    assert!(matches!(outcome, Outcome::Same), "{outcome:?}");
}

#[test]
fn a_block_turned_about_its_hole_is_cut_by_the_hole_as_far_as_its_side_reaches() {
    // Layout 1035: a hole in a block, and the six faces of the block turned together about its middle. The caps that
    // close the space of the hole go with the faces they lie on and no longer end it: what is taken away reaches as
    // far as its sides let it, and takes away what of the turned block lies in the cylinder.
    let outcome = outcome_of(1035, "sharp piece 0 turn#0");
    assert!(matches!(outcome, Outcome::Same), "{outcome:?}");
}

#[test]
fn a_slot_turned_into_the_plane_of_its_plate_is_a_channel_along_it() {
    // Layout 1009: the walls of a slot turned together by a quarter turn about an axis in the plate. Two of them come
    // to lie along the faces of the plate, and the space between the four ends nowhere along the plate: a channel as
    // long as the plate.
    let outcome = outcome_of(1009, "sharp piece 1 quarters#0");
    assert!(matches!(outcome, Outcome::Same), "{outcome:?}");
}

#[test]
fn a_notch_shifted_out_of_its_block_leaves_the_block_whole() {
    // Layout 1000: a notch over an edge of a block, its four faces shifted together along the edge of the block it
    // opens to until it lies outside the block. The notch stands on no loop of one face and is no feature; the solid
    // is read as what the sides of the block hold less what those of the notch hold, and the moved notch takes
    // nothing away: the block of six faces.
    let outcome = outcome_of(1000, "sharp piece 1 shift#0");
    assert!(matches!(outcome, Outcome::Same), "{outcome:?}");
}

#[test]
fn a_notch_turned_by_a_quarter_turn_opens_to_another_side_of_its_block() {
    // Layout 1031: the four faces of a notch turned together by a quarter turn about an axis along the block. Its
    // floor comes to stand as a wall and a wall to lie as its floor, and it opens to the block where its faces let
    // it: the skin loses the edge between two of them, the reading by the sides gives the block less the turned notch.
    let outcome = outcome_of(1031, "sharp piece 1 quarters#0");
    assert!(matches!(outcome, Outcome::Same), "{outcome:?}");
}

#[test]
fn a_face_of_a_block_turned_through_its_notch_is_cut_by_the_notch_where_it_passes() {
    // Layout 1048: the face of the block the notch is cut into, turned by about 50° about an axis in it. The turned
    // plane passes through the notch and cuts its walls anew; images of faces that were no neighbours cross, where the
    // skin stops.
    let outcome = outcome_of(1048, "sharp (0, 4) turn#1");
    assert!(matches!(outcome, Outcome::Same), "{outcome:?}");
}

#[test]
fn a_column_offset_inwards_by_more_than_its_radius_is_gone_from_its_block() {
    // Layout 40: a column through a block, its side offset inwards by more than its radius. The image of the side has
    // no surface, and the faces around it do not close the gap in the skin; read by its sides, the inside of nothing is
    // nothing, the column is gone, and the block is left.
    let outcome = outcome_of(40, "sharp (1, 0) offset#0");
    assert!(matches!(outcome, Outcome::Same), "{outcome:?}");
}

/// Prints the faces of `bodies`: per solid its counts and volume, per face its surface, a point of it and its area.
fn print_solids(world: &mut World, bodies: &[BodyId]) {
    name_all(world);
    for &body in bodies {
        let solid = world.body(body);
        // A solid that is no solid may abort its measure; its faces are printed all the same.
        let volume =
            catch_unwind(AssertUnwindSafe(|| solid.mass_properties(1e-3).map(|m| m.volume))).map_err(abort_text);
        println!(
            "  solid: {} faces, {} edges, {} vertices, volume {volume:?}, check {:?}",
            solid.faces().count(),
            solid.edges().count(),
            solid.vertices().count(),
            world.deep_check(Some(body))
        );
        for face in solid.faces() {
            let kind = match face.surface() {
                Surface::Plane(_) => "plane".to_string(),
                Surface::Cylinder(c) => format!("cylinder r={:.3}", c.radius()),
                Surface::Sphere(s) => format!("sphere r={:.3}", s.radius()),
                Surface::Torus(t) => format!("torus R={:.3} r={:.3}", t.major(), t.minor()),
                _ => "other".to_string(),
            };
            let at = face.point(face.inner_point());
            let n = face.normal(face.inner_point());
            println!(
                "    {kind:24} at ({:9.3},{:9.3},{:9.3}) n ({:6.3},{:6.3},{:6.3}) loops {} lanes {} area {:?}",
                at.x,
                at.y,
                at.z,
                n.x,
                n.y,
                n.z,
                face.loops().count(),
                face.lanes().count(),
                catch_unwind(AssertUnwindSafe(|| face.area().ok())).ok().flatten(),
            );
            // With `EFUZZ_LOOPS` set, the start of every lane and the face across it.
            if std::env::var("EFUZZ_LOOPS").is_ok() {
                for (k, lane) in face.lanes().enumerate() {
                    let start = lane.start_vertex().map(|vertex| vertex.point());
                    let across = lane.partner().map(|partner| {
                        let other = partner.face();
                        other.normal(other.inner_point())
                    });
                    println!("      lane {k}: from {start:.3?} across n {across:.3?}");
                }
            }
        }
    }
}

/// Prints one case in full: its model, what the operation gives and what the general case builds, each with its
/// faces. Not a test of its own; the environment chooses the case: `EFUZZ_SEED`, `EFUZZ_ONLY` the layout, `EFUZZ_CASE`
/// the label of the case as [`explore`] prints it.
#[test]
#[ignore = "an inspection that prints, chosen by the environment"]
fn inspect() {
    let number = |key: &str, default: usize| std::env::var(key).map_or(default, |v| v.parse().expect("a number"));
    let seed = number("EFUZZ_SEED", 1) as u64;
    let index = number("EFUZZ_ONLY", 0);
    let wanted = std::env::var("EFUZZ_CASE").expect("EFUZZ_CASE");
    let kept = Solids::default();
    let (family, model, cases) = every_case_of(seed, index, &kept);
    let (label, case) = cases
        .into_iter()
        .find(|(label, _)| *label == wanted)
        .expect("a case of that label");
    println!("{family} {label}");
    for (k, piece) in model.pieces.iter().enumerate() {
        println!("piece {k}: {:?}", piece.sides);
    }
    for edit in &case.edits {
        println!("edit {:?} by {:?} offset {}", edit.faces, edit.motion, edit.distance);
    }
    let mut world = World::new();
    let bodies = model.united(&mut world).expect("the union");
    if !case.rounds.is_empty() {
        let done = rounded(&mut world, &case.model, &bodies, &case.rounds, case.radius);
        println!("rounds {:?}: {done:?}", case.rounds);
    }
    println!("before:");
    print_solids(&mut world, &bodies);
    for label in model.parts() {
        let faces: Vec<FaceId> = bodies.iter().flat_map(|&b| model.faces(&world, b, label)).collect();
        println!(
            "  side {label:?}: faces {faces:?}, shown {}",
            model.shows(&world, bodies[0], label)
        );
    }
    let mut solids = bodies.clone();
    let mut current = model.clone();
    for edit in &case.edits {
        let with: Vec<(BodyId, Vec<FaceId>)> = solids
            .iter()
            .map(|&body| (body, current.faces_of(&world, body, &edit.faces)))
            .filter(|(_, faces)| !faces.is_empty())
            .collect();
        let (body, chosen) = with.first().expect("the face").clone();
        let labels = current.moved_with(&world, &solids, &edit.faces);
        println!("moving {chosen:?} of {body:?}, the sides {labels:?}");
        let result = world.move_faces(body, &chosen, &edit.motion, edit.distance, keep);
        println!("operation: {result:?}");
        if let Ok(Some(result)) = result {
            solids.retain(|solid| *solid != body);
            solids.extend(result);
        }
        current = current.with_moved(&labels, &edit.motion, edit.distance);
        print_solids(&mut world, &solids);
    }
    let after = models_after(&case, &kept).expect("the models").pop().expect("a model");
    for (k, piece) in after.pieces.iter().enumerate() {
        println!("piece {k} after: {:?}", piece.sides);
    }
    let mut general = World::new();
    let built = after.united(&mut general);
    println!("general: {built:?}");
    if let Ok(built) = built {
        if !case.rounds.is_empty() {
            let done = rounded(&mut general, &after, &built, &case.rounds, case.radius);
            println!("rounds of the general case: {done:?}");
        }
        print_solids(&mut general, &built);
    }
}

#[test]
fn a_side_under_a_motion_is_the_surface_through_the_images_of_its_points() {
    // Every point on a side lies on its image under a similarity, and a point inside stays inside: a shift with a
    // turn and a scaling, for each kind of side.
    let motion = Transform::from_translation(Vec3::new(3.0, -4.0, 5.0))
        .then(&Transform::from_rotation_about(
            Vec3::new(1.0, 2.0, 3.0),
            Vec3::new(2.0, 1.0, 2.0) * (1.0 / 3.0),
            40.0 * DEGREE,
        ))
        .then(&Transform::from_scale_about(Vec3::new(-2.0, 0.0, 1.0), 1.3));
    let axis = Vec3::new(1.0, 2.0, 2.0) * (1.0 / 3.0);
    let across = axis.any_perpendicular();
    let sides = [
        // Each with a point on it and a point in its material.
        (
            Side::Plane {
                point: Vec3::new(1.0, 1.0, 1.0),
                normal: axis,
            },
            Vec3::new(1.0, 1.0, 1.0) + across * 7.0,
            Vec3::new(1.0, 1.0, 1.0) - axis * 2.0,
        ),
        (
            Side::Cylinder {
                origin: Vec3::new(1.0, 1.0, 1.0),
                axis,
                radius: 5.0,
            },
            Vec3::new(1.0, 1.0, 1.0) + axis * 3.0 + across * 5.0,
            Vec3::new(1.0, 1.0, 1.0) + axis * 3.0 + across * 2.0,
        ),
        (
            Side::Sphere {
                centre: Vec3::new(1.0, 1.0, 1.0),
                radius: 5.0,
            },
            Vec3::new(1.0, 1.0, 1.0) + across * 5.0,
            Vec3::new(1.0, 1.0, 1.0) + across * 2.0,
        ),
        (
            Side::Torus {
                centre: Vec3::new(1.0, 1.0, 1.0),
                axis,
                seam: across,
                major: 20.0,
                minor: 5.0,
            },
            Vec3::new(1.0, 1.0, 1.0) + across * 20.0 + axis * 5.0,
            Vec3::new(1.0, 1.0, 1.0) + across * 21.0 + axis * 1.0,
        ),
    ];
    for (side, on, inside) in sides {
        assert!(side.outside(on).abs() < 1e-9, "{side:?}");
        assert!(side.outside(inside) < 0.0, "{side:?}");
        let image = side.moved(&motion);
        assert!(image.outside(motion.apply_point(on)).abs() < 1e-9, "{side:?}");
        assert!(image.outside(motion.apply_point(inside)) < 0.0, "{side:?}");
        // Offset by 2 out of the material, the point on the side lies 2 inside.
        assert!((side.offset(2.0).outside(on) + 2.0).abs() < 1e-9, "{side:?}");
    }
}

#[test]
fn a_model_shows_its_sides_as_the_faces_of_its_solid_and_a_shared_face_as_a_side_of_each_piece() {
    // A block of 40 × 40 × 20 about the origin with a column of radius 5 along x that starts in its side x = −20, ends
    // at x = 50 and pokes 2 out of the bottom z = −10: the start of the column lies in the side of the block, one face
    // with it, and that face meets the side of the column below the bottom.
    let model = flush_column(-7.0);
    let mut world = World::new();
    let bodies = model.united(&mut world).expect("the union");
    let [body] = bodies[..] else {
        panic!("one solid, got {bodies:?}");
    };
    let (side_at_x, start) = ((0, 1), (1, 1));
    assert_eq!(
        model.faces(&world, body, side_at_x),
        model.faces(&world, body, start),
        "one face is the side of the block and the start of the column"
    );
    assert_eq!(model.moved_with(&world, &bodies, &[start]), vec![side_at_x, start]);
    assert_eq!(
        model.moved_with(&world, &bodies, &[(1, 2)]),
        vec![(1, 2)],
        "the end moves alone"
    );
    // The faces of the column moved together move the side of the block its start lies in as well, and the faces on
    // them are each chosen once.
    let column = [(1, 0), (1, 1), (1, 2)];
    assert_eq!(
        model.moved_with(&world, &bodies, &column),
        vec![side_at_x, (1, 0), (1, 1), (1, 2)]
    );
    assert_eq!(model.faces_of(&world, body, &[side_at_x, start]).len(), 1);
    assert_eq!(model.faces_of(&world, body, &column).len(), 3);
    for label in model.parts() {
        assert!(model.shows(&world, body, label), "{label:?}");
    }
    assert_eq!(model.shows_all(&Solids::default()), Ok(true));
    // The same column along the middle of the block: its start lies in the side without an edge, and the solid does
    // not show it; the side of the block and every other side are shown.
    let hidden = flush_column(0.0);
    let mut world = World::new();
    let bodies = hidden.united(&mut world).expect("the union");
    let [body] = bodies[..] else {
        panic!("one solid, got {bodies:?}");
    };
    assert!(!hidden.shows(&world, body, start));
    assert!(hidden.shows(&world, body, side_at_x));
    assert_eq!(hidden.shows_all(&Solids::default()), Ok(false));
    // The shared face moved out by 5: the block and the column both reach to x = −25. The column of radius 5 about
    // the line 3 above the bottom lies outside the block in a segment of its circle of the height 2.
    let moved = model.with_moved(&[side_at_x, start], &Transform::IDENTITY, 5.0);
    let mut after = World::new();
    let solids = moved.united(&mut after).expect("the union");
    let volume = measures(&mut after, &solids).expect("a solid")[0].volume;
    let segment = 25.0 * acos(3.0 / 5.0) - 3.0 * 4.0;
    let expected = 45.0 * 40.0 * 20.0 + (PI * 25.0 - segment) * 30.0 + segment * 75.0;
    assert!(
        (volume - expected).abs() < 1e-6 * expected,
        "{volume} against {expected}"
    );
}

/// A block of 40 × 40 × 20 about the origin with a column of radius 5 along x from its side x = −20 to x = 50, the
/// axis of the column at the height `z`.
fn flush_column(z: f64) -> Model {
    Model {
        pieces: vec![
            Piece::block(Vec3::ZERO, [Vec3::X, Vec3::Y, Vec3::Z], [20.0, 20.0, 10.0]),
            Piece::column(Vec3::new(-20.0, 0.0, z), Vec3::X, 5.0, 70.0),
        ],
    }
}

#[test]
fn a_shared_face_moved_by_edit_face_moves_every_piece_that_has_it() {
    // The block with the column that pokes out of its bottom, the face that is the side of the block and the start of
    // the column moved out by 5 and in by 5: against the pieces built so and united.
    let model = flush_column(-7.0);
    for distance in [5.0, -5.0] {
        let case = FuzzCase {
            model: model.clone(),
            rounds: Vec::new(),
            radius: ROUND_RADIUS,
            edits: vec![Edit {
                faces: vec![(1, 1)],
                motion: Transform::IDENTITY,
                distance,
            }],
        };
        let outcome = run(&case);
        assert!(matches!(outcome, Outcome::Same), "by {distance}: {outcome:?}");
    }
}

#[test]
fn a_piece_of_a_ring_whose_cut_around_its_tube_is_not_found_fails_and_does_not_abort() {
    // Layout 80: three rings on a plane, an end of one of them turned. The skin does not hold, and by its pieces the
    // union keeps a piece of the torus that ends at one circle around the tube only and bounds nothing.
    let outcome = outcome_of(80, "sharp (0, 1) turn#0");
    assert!(matches!(outcome, Outcome::Fails(..)), "{outcome:?}");
}
