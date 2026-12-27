//! The general case of the flat corner: the solid between the mitres and the triangle, taken from the body or added to
//! it by a boolean.
//!
//! Where the band of the round that went first runs through to the third face, the triangle takes away the pyramid over
//! the end of that band, whose apex is the meeting point of the contact curves on that face, or fills it where the
//! solid and the room around it trade places. As long as nothing else of the body comes near the pyramid, the corner
//! is closed by rerouting the loops of its faces ([`super::Plan::build`]). Otherwise another face cuts the pyramid: its
//! apex lies beyond an edge of the third face, where the contact curves leave it before they meet, or a wall or a hole
//! stands in it. The body without the pyramid, or with it, says what remains there, whatever it is.

use std::collections::BTreeMap;

use pm_face_algorithms::prelude::*;
use pm_face_algorithms::{Convexity, FaceExtent};
use pm_geometric_algorithms::prelude::*;
use pm_geometry::{Curve, CurveEval, Line, Plane, Surface};
use pm_naming::Name;
use pm_numerics::{Box3, Comparison, classify, larger_tolerance};
use pm_topology::{BlendKind, BlendSide, BodyId, EdgeId, FaceId, FaceRef, World};

use crate::boolean::{BoolOp, boolean};
use crate::convex::{Convex, ConvexFace, Corner};
use crate::merge::merge_faces_along;

/// The corners of a [`Pyramid`]: its apex, then the ends of the contact curves of the bands on the third face, then the
/// other ends of the triangle on those bands, in the same order.
const APEX: usize = 0;
const ENDS: [usize; 2] = [1, 2];
const FAR: [usize; 2] = [3, 4];

/// The solid between the band that runs through to the third face at a corner, the bands beside it, that face and the
/// triangle.
///
/// Invariant: the five corners are those of a pyramid over the quadrilateral of the ends and the far corners.
/// Established by [`super::Plan::of`], which finds them on the faces it names.
#[derive(Clone, Debug)]
pub(super) struct Pyramid {
    /// The corners, by [`APEX`], [`ENDS`] and [`FAR`].
    pub corners: [Corner; 5],
    /// The third face, on which the apex and the ends lie.
    pub face: FaceId,
    /// The band of the round that went first, which the quadrilateral is a part of.
    pub through: FaceId,
    /// The bands beside it, in the order of the ends, each with the side of the third face on it.
    pub beside: [(FaceId, Option<BlendSide>); 2],
    /// The edges of the third face that end at the ends: the contact curves, and the end of the band between them.
    pub at_ends: Vec<EdgeId>,
}

/// What closing a corner made of the body.
#[derive(Clone, Debug, Default)]
pub(super) struct Closed {
    /// The new faces of the blend: the pieces of the triangle and further pieces of its bands.
    pub faces: Vec<FaceId>,
    /// The pieces that faces of the body were split into, as a round of the blend tells them.
    pub pieces: BTreeMap<FaceId, Vec<FaceId>>,
}

impl Pyramid {
    /// Whether nothing of `body` but the faces of the corner, `ring`, comes near the pyramid, so that rerouting the
    /// loops of those closes the corner. Every other face lies apart: its box does not reach the pyramid, or it is
    /// plane and the whole pyramid lies on one side of it.
    ///
    /// # Cost
    /// O(faces of the body), the box of each.
    pub fn stands_alone(&self, world: &World, body: BodyId, ring: &[FaceId]) -> bool {
        let reach = Box3::from_points(self.corners.iter().map(|c| c.point));
        world
            .body(body)
            .faces()
            .filter(|f| !ring.contains(&f.id()))
            .all(|face| {
                let tolerance = self.tolerance_against(face);
                if !FaceExtent::new(face).space().expanded(tolerance).intersects(&reach) {
                    return true;
                }
                let Surface::Plane(plane) = face.surface() else {
                    return false;
                };
                let side = |corner: &Corner| {
                    classify(
                        (corner.point - plane.frame().origin()).dot(plane.frame().z()),
                        tolerance,
                    )
                };
                let first = side(&self.corners[APEX]);
                first != Comparison::Within && self.corners.iter().all(|corner| side(corner) == first)
            })
    }

    /// The tolerance of a corner against `face`: the sum of the largest of both.
    fn tolerance_against(&self, face: FaceRef<'_>) -> f64 {
        let own = self.corners.iter().map(|c| c.tolerance);
        own.fold(0.0, larger_tolerance) + face.largest_edge_tolerance()
    }

    /// Closes the corner by the boolean of `body` with the pyramid: `triangle` is the plane of the triangle, its normal
    /// out of the material, and `name` its name. The faces the bands gain lie in their planes beside them and are
    /// merged into them; their edges on the third face are contact curves like those they continue.
    ///
    /// | An edge of the third face that a contact curve crosses before they meet | Material taken away | Material added |
    /// |---|---|---|
    /// | convex: the face ends there | the pyramid ends with the material | the pyramid is cut off at the face beyond |
    /// | concave: a wall stands there | the pyramid is cut off at the wall | the pyramid ends in the wall |
    ///
    /// # Returns
    /// None where a face of the corner is not plane, or a face the pyramid is cut off at; where such an edge is smooth
    /// and the material goes on beyond it on both sides; and where the boolean fails or leaves the body in pieces. The
    /// world is a working copy then, in no meaningful state.
    ///
    /// # Cost
    /// One boolean with a solid of five faces, and O(faces of the body) to find what it changed.
    pub fn close(&self, world: &mut World, body: BodyId, triangle: &Plane, name: &Name) -> Option<Closed> {
        let before = world.clone();
        // The triangle faces the pyramid where the pyramid is taken away.
        let apex = self.corners[APEX].point;
        let op = match classify(
            (self.corners[ENDS[0]].point - apex).dot(triangle.frame().z()),
            self.corners[ENDS[0]].tolerance,
        ) {
            Comparison::Greater => BoolOp::Subtract,
            Comparison::Less => BoolOp::Unite,
            Comparison::Within => return None,
        };
        let tool = self.solid(world, op, triangle, name)?;
        let tool = tool.build(world, before.body(body).name().clone())?;
        let result = boolean(world, body, &[tool], op).ok()?;
        if result.bodies != [body] {
            return None;
        }
        let of =
            |face: FaceRef<'_>, source: FaceRef<'_>| face.surface() == source.surface() && face.name() == source.name();
        let made: Vec<FaceId> = world
            .body(body)
            .faces()
            .map(|f| f.id())
            .filter(|&f| before.faces().try_get(f).is_none())
            .collect();
        let of_triangle =
            |world: &World, f: FaceId| matches!(world.face(f).surface(), Surface::Plane(plane) if plane == triangle);
        let mut joined: Vec<EdgeId> = Vec::new();
        for &f in &made {
            if of_triangle(world, f) {
                world.face_mut(f).set_blend(Some(BlendKind::Corner));
                continue;
            }
            joined.extend(world.face(f).edges().map(|e| e.id()));
            let beside = self.beside.iter();
            let Some(&(band, side)) = beside.clone().find(|(band, _)| of(world.face(f), before.face(*band))) else {
                continue;
            };
            world.face_mut(f).set_blend(before.face(band).blend().cloned());
            let on_third = world
                .face(f)
                .lanes()
                .filter(|l| l.partner().is_some_and(|p| of(p.face(), before.face(self.face))))
                .map(|l| l.id())
                .collect::<Vec<_>>();
            for lane in on_third {
                world.lane_mut(lane).set_blend_side(side);
            }
        }
        // The triangle stays a face of its own here, as where the loops are rerouted.
        joined.retain(|&e| world.edge(e).faces().all(|f| !of_triangle(world, f.id())));
        joined.sort_unstable();
        joined.dedup();
        merge_faces_along(world, &joined);
        let mut closed = Closed::default();
        for f in made {
            if world.faces().try_get(f).is_none() {
                continue;
            }
            if of_triangle(world, f) || world.face(f).blend().is_some() {
                closed.faces.push(f);
            }
            let source = before.body(body).faces().find(|&old| of(world.face(f), old));
            if let Some(source) = source.map(|s| s.id()) {
                let pieces = closed.pieces.entry(source).or_insert_with(|| {
                    let kept = world.faces().try_get(source).is_some();
                    if kept { vec![source] } else { Vec::new() }
                });
                pieces.push(f);
            }
        }
        Some(closed)
    }

    /// The pyramid as a solid, cut off at the faces beyond the edges of the third face where the table of
    /// [`Pyramid::close`] asks for it, each of its faces named after the face it lies in.
    ///
    /// # Cost
    /// Two intersections of a line with every edge of the third face whose box reaches them.
    fn solid(&self, world: &World, op: BoolOp, triangle: &Plane, name: &Name) -> Option<Convex> {
        let in_plane_of = |f: FaceId, corners: Vec<usize>| {
            let face = world.face(f);
            let Surface::Plane(plane) = face.surface() else {
                return None;
            };
            Some(ConvexFace {
                plane: *plane,
                name: face.name().clone(),
                corners,
            })
        };
        let [one, other] = [0, 1].map(|k| in_plane_of(self.beside[k].0, vec![APEX, ENDS[k], FAR[k]]));
        let faces = vec![
            in_plane_of(self.face, vec![APEX, ENDS[0], ENDS[1]])?,
            in_plane_of(self.through, vec![ENDS[0], ENDS[1], FAR[1], FAR[0]])?,
            one?,
            other?,
            ConvexFace {
                plane: *triangle,
                name: name.clone(),
                corners: vec![APEX, FAR[0], FAR[1]],
            },
        ];
        let mut solid = Convex::new(self.corners.to_vec(), faces)?;
        let size = Box3::from_points(self.corners.iter().map(|corner| corner.point)).diagonal();
        for (edge, t) in self.crossed(world)? {
            let edge = world.edge(edge);
            let ends_there = match edge.convexity(t, size) {
                Convexity::Convex(_) => op == BoolOp::Subtract,
                Convexity::Concave(_) => op == BoolOp::Unite,
                Convexity::Smooth => return None,
            };
            if ends_there {
                continue;
            }
            let beyond = edge.faces().find(|f| f.id() != self.face)?;
            let Surface::Plane(wall) = beyond.surface() else {
                return None;
            };
            solid = solid.cut(wall, self.corners[ENDS[0]].point, beyond.name().clone())?;
        }
        Some(solid)
    }

    /// The edges of the third face that the contact curves cross on their way to the apex, each once with the parameter
    /// of a crossing, ascending. None where an intersection fails.
    fn crossed(&self, world: &World) -> Option<BTreeMap<EdgeId, f64>> {
        let mut crossed = BTreeMap::new();
        let apex = &self.corners[APEX];
        for end in ENDS.map(|k| &self.corners[k]) {
            let line = Line::new(end.point, (apex.point - end.point).normalized()?);
            let length = apex.point.dist(end.point);
            let reach = Box3::from_points([end.point, apex.point]);
            for edge in world
                .face(self.face)
                .edges()
                .filter(|e| !self.at_ends.contains(&e.id()))
            {
                let tolerance = edge.tolerance() + larger_tolerance(apex.tolerance, end.tolerance);
                let reaches = edge.curve().bounding_box(edge.t0(), edge.t1()).expanded(tolerance);
                if !reaches.intersects(&reach) {
                    continue;
                }
                let found = edge
                    .curve()
                    .intersect_curve(&Curve::Line(line), edge.t0(), edge.t1(), 0.0, length, tolerance)
                    .ok()?;
                if let Some(point) = found.points.first() {
                    crossed.entry(edge.id()).or_insert(point.t);
                }
            }
        }
        Some(crossed)
    }
}
