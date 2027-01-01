//! The wall at an open end of a chain: Faces that border the strips of the chain there, beyond the Edges of each
//! support from the Vertex where the chain ends out to where its contact curve leaves it, and around that Vertex from
//! one support to the other. The wall ends the band of the blend (`super::cap`).
//!
//! The wall is a piece of the boundary of the Body. The solid behind it is what its Faces bound when each is continued
//! along its Surface: across a convex Edge of the Body between two of them the intersection of their material sides,
//! across a concave one their union. So the Faces joined by convex Edges form groups, and the solid is the union over
//! the groups of the intersection of the material sides within each. A Face that appears twice counts once.
//!
//! The cap of the band is a part of the boundary of that solid: it runs on the Surface of a Face of the wall where the
//! solid ends at that Surface ([`Wall::ends_at`]), and turns from one Surface to another where the solid has an edge
//! of both ([`Wall::turns_at`]).
//!
//! A Surface continued far beyond its Face says nothing there: a cylinder closes on itself, and its other side is no
//! side of the Face. So a wall is made of the Faces that meet where it is asked, the two Faces of a turn of the cap
//! with those between them, and asked at that turn; the sides against the two Faces of the turn come from the
//! directions of the cap edges there, the sides against those between from the place of the turn.

use pm_face_algorithms::Convexity;
use pm_face_algorithms::prelude::*;
use pm_geometric_algorithms::IntersectionError;
use pm_geometric_algorithms::prelude::*;
use pm_geometry::{Curve, CurveEval, DomainLimit, SurfaceEval};
use pm_numerics::{
    Box2, Comparison, DisjointSets, Range, Vec3, classify, floored_tolerance, same_parameter, total_order_key,
};
use pm_oriented_geometry::prelude::*;
use pm_topology::{EdgeId, FaceId, VertexId, World};

/// The wall at an open end of a chain (see the module).
///
/// Invariant: `faces` holds each Face once; `regions` holds one range per Face, the box of its parameters grown by the
/// reach the wall was made with; `groups` are the classes of the Faces under the joints that are convex or smooth
/// Edges of the Body, as indices into `faces`, each Face in exactly one. Established by [`Wall::new`].
#[derive(Clone, Debug)]
pub(super) struct Wall {
    /// The Faces, each once, in the order of the way.
    faces: Vec<FaceId>,
    /// Per Face the range of the parameters of its Surface in which its side is asked.
    regions: Vec<Box2>,
    /// The Faces joined by convex Edges of the Body.
    groups: Vec<Vec<usize>>,
}

impl Wall {
    /// The wall of the Faces `faces` with the joints `joints` between them, each an Edge of two of them with the
    /// Vertex where the way turns from one to the other; the sides of its Faces are asked as far as `reach` beyond
    /// them. A joint is convex where its Edge is a convex or a smooth Edge of the Body at that Vertex; a joint whose
    /// Edge has not exactly two lanes, in two Faces of the wall, joins nothing.
    ///
    /// # Preconditions
    /// `reach` is positive; every Vertex of a joint is a Vertex of its Edge.
    ///
    /// # Cost
    /// Per Face the range of its Surface, per joint the convexity of its Edge at one place.
    pub fn new(
        world: &World,
        faces: &[FaceId],
        joints: impl IntoIterator<Item = (EdgeId, VertexId)>,
        reach: f64,
    ) -> Wall {
        let mut distinct: Vec<FaceId> = Vec::with_capacity(faces.len());
        for &f in faces {
            if !distinct.contains(&f) {
                distinct.push(f);
            }
        }
        let regions = distinct
            .iter()
            .map(|&f| {
                let face = world.face(f);
                face.surface().grown_range(face.uv_box(), reach)
            })
            .collect();
        let mut sets = DisjointSets::new(distinct.len());
        for (edge, vertex) in joints {
            let e = world.edge(edge);
            let mut lanes = e.lanes();
            let (Some(a), Some(b), None) = (lanes.next(), lanes.next(), lanes.next()) else {
                continue;
            };
            let at = |f: FaceId| distinct.iter().position(|&g| g == f);
            let (Some(fa), Some(fb)) = (at(a.face().id()), at(b.face().id())) else {
                continue;
            };
            if fa == fb {
                continue;
            }
            match e.convexity(e.leaving(vertex).0, reach) {
                Convexity::Convex(_) | Convexity::Smooth => sets.union(fa, fb),
                Convexity::Concave(_) => {}
            }
        }
        Wall {
            faces: distinct,
            regions,
            groups: sets.groups(),
        }
    }

    /// The index of a visited Face in the material calculation. Every visit to it has this same index.
    ///
    /// # Parameters
    /// - `face` identifies the participating Face across all its visits.
    ///
    /// # Returns
    /// The zero-based index of its shared material record.
    ///
    /// # Preconditions
    /// `face` belongs to the wall.
    ///
    /// # Cost
    /// O(number of distinct Faces).
    pub fn index(&self, face: FaceId) -> usize {
        self.faces
            .iter()
            .position(|&f| f == face)
            .expect("a visit names a Face of the wall")
    }

    /// The Faces of the wall, each once.
    ///
    /// # Cost
    /// O(1).
    pub fn faces(&self) -> &[FaceId] {
        &self.faces
    }

    /// The range of the parameters of the Surface of the Face `f` (an index into the Faces) in which it is asked: that of
    /// the Face, grown by the reach of the wall as far as the Surface goes.
    ///
    /// # Preconditions
    /// `f` is an index into the Faces of the wall.
    ///
    /// # Cost
    /// O(1).
    pub fn region(&self, f: usize) -> Box2 {
        self.regions[f]
    }

    /// Whether the Surface of every Face goes on as far around it as the reach of the wall, or closes in a pole. Then no
    /// way within that reach leads from one side of the wall to the other around the end of a Surface.
    ///
    /// # Cost
    /// The domain of a Surface per Face.
    pub fn goes_on(&self, world: &World) -> bool {
        self.faces.iter().zip(&self.regions).all(|(&f, &region)| {
            let limits = world.face(f).surface().domain(region).limits;
            limits
                .iter()
                .all(|limit| matches!(limit, None | Some(DomainLimit::Pole)))
        })
    }

    /// On which side of the Surface of the Face `f` (an index into the Faces) the point `y` lies, within the tolerance
    /// `tol`: `Less` on its material side, `Greater` on the other, `Within` on the Surface. The Surface is continued
    /// beyond the Face: its nearest point within the range of the Face decides, with the normal of the Face there.
    /// `Within` also where the Surface has no normal there.
    ///
    /// # Preconditions
    /// `f` is an index into the Faces of the wall; `tol` is positive.
    ///
    /// # Cost
    /// A projection onto the Surface and its normal there.
    pub fn side(&self, world: &World, f: usize, y: Vec3, tol: f64) -> Comparison {
        let face = world.face(self.faces[f]);
        let (uv, _) = face.surface().project(y, self.regions[f]);
        let foot = face.surface().eval(uv.x, uv.y);
        let Some(normal) = face.normal(uv).normalized() else {
            return Comparison::Within;
        };
        classify((y - foot).dot(normal), floored_tolerance(tol))
    }

    /// The sides of `y` against the Surfaces of all Faces of the wall, within `tol` ([`Wall::side`]).
    ///
    /// # Cost
    /// One side per Face.
    pub fn sides(&self, world: &World, y: Vec3, tol: f64) -> Vec<Comparison> {
        (0..self.faces.len()).map(|f| self.side(world, f, y, tol)).collect()
    }

    /// Whether a point with the sides `sides` (one per Face, [`Wall::sides`]) lies in the solid behind the wall:
    /// `Less` in it, `Greater` before the wall, `Within` on the boundary of the solid or undecided. The union over the
    /// groups of the intersection of the material sides of their Faces, in three values: an intersection is left where
    /// one side is, held where all are; a union is held where one member is, left where all are.
    ///
    /// # Preconditions
    /// `sides` holds one side per Face of the wall.
    ///
    /// # Cost
    /// O(Faces).
    pub fn holds(&self, sides: &[Comparison]) -> Comparison {
        assert!(sides.len() == self.faces.len(), "one side per Face of the wall");
        let mut union = Comparison::Greater;
        for group in &self.groups {
            let mut meet = Comparison::Less;
            for &f in group {
                meet = match (meet, sides[f]) {
                    (Comparison::Greater, _) | (_, Comparison::Greater) => Comparison::Greater,
                    (Comparison::Within, _) | (_, Comparison::Within) => Comparison::Within,
                    (Comparison::Less, Comparison::Less) => Comparison::Less,
                };
            }
            union = match (union, meet) {
                (Comparison::Less, _) | (_, Comparison::Less) => Comparison::Less,
                (Comparison::Within, _) | (_, Comparison::Within) => Comparison::Within,
                (Comparison::Greater, Comparison::Greater) => Comparison::Greater,
            };
        }
        union
    }

    /// The sides of the wall on which `curve` lies over `range`, one after the other along its parameter and no two in a
    /// row the same, each as [`Wall::holds`] tells it within `tol`.
    ///
    /// Between two places at which it meets a Surface the curve keeps its side of every Face, so its side at one place
    /// between them holds for the whole part, and no part of the curve goes unseen. Where it runs along a Surface that
    /// matters there, the side is `Within`.
    ///
    /// # Preconditions
    /// The curve is defined over `range`; `tol` is positive.
    ///
    /// # Errors
    /// Those of the intersections of the curve with the Surfaces.
    ///
    /// # Cost
    /// Per Face the intersection of the curve with its Surface, and per part between two meetings one side per Face.
    pub fn sides_along(
        &self,
        world: &World,
        (curve, range): (&Curve, Range),
        tol: f64,
    ) -> Result<Vec<Comparison>, IntersectionError> {
        let mut meets = vec![range.lo(), range.hi()];
        for (&f, &region) in self.faces.iter().zip(&self.regions) {
            let surface = world.face(f).surface();
            let cut = curve.intersect_surface(surface, range.lo(), range.hi(), region, tol)?;
            meets.extend(cut.points.iter().map(|p| p.t));
            meets.extend(cut.sections.iter().flat_map(|s| [s.t0, s.t1]));
        }
        meets.sort_by_key(|&t| total_order_key(t));
        let parts = meets.windows(2).filter(|ends| !same_parameter(ends[0], ends[1]));
        let mut sides: Vec<Comparison> = parts
            .map(|ends| self.holds(&self.sides(world, curve.eval((ends[0] + ends[1]) / 2.0), tol)))
            .collect();
        sides.dedup();
        Ok(sides)
    }

    /// Whether the solid behind the wall ends at the Surface of the Face `f` at a point of that Surface with the sides
    /// `sides` against the other Faces: the solid holds the points beside it on the material side of that Surface and
    /// not those on the other. None where that is undecided: the point lies on the Surface of another Face that
    /// matters there as well.
    ///
    /// # Preconditions
    /// `sides` holds one side per Face of the wall; `f` is an index into them.
    ///
    /// # Cost
    /// O(Faces).
    pub fn ends_at(&self, sides: &[Comparison], f: usize) -> Option<bool> {
        let mut sides = sides.to_vec();
        sides[f] = Comparison::Less;
        let inside = self.holds(&sides);
        sides[f] = Comparison::Greater;
        let outside = self.holds(&sides);
        match (inside, outside) {
            (Comparison::Less, Comparison::Greater) => Some(true),
            (Comparison::Less, Comparison::Less) | (Comparison::Greater, Comparison::Greater) => Some(false),
            (Comparison::Within, _) | (_, Comparison::Within) | (Comparison::Greater, Comparison::Less) => None,
        }
    }

    /// Whether the solid behind the wall has an edge of the Surfaces of the Faces `f` and `g` at a point of both with
    /// the sides `sides` against the other Faces: whether a point beside it lies in the solid depends on its side of
    /// each of the two. None where that is undecided ([`Wall::ends_at`]).
    ///
    /// # Preconditions
    /// `sides` holds one side per Face of the wall; `f` and `g` are different indices into them.
    ///
    /// # Cost
    /// O(Faces).
    pub fn turns_at(&self, sides: &[Comparison], f: usize, g: usize) -> Option<bool> {
        assert!(f != g, "an edge of the solid lies on two Surfaces");
        let mut sides = sides.to_vec();
        // The solid ends at the Surface of f for one side of g, and at that of g for one side of f.
        let mut matters = [false, false];
        for (n, (a, b)) in [(f, g), (g, f)].into_iter().enumerate() {
            for side in [Comparison::Less, Comparison::Greater] {
                sides[b] = side;
                matters[n] |= self.ends_at(&sides, a)?;
            }
        }
        Some(matters[0] && matters[1])
    }
}

#[cfg(test)]
mod tests {
    use pm_geometric_algorithms::GeometricAlgorithmsSurface;
    use pm_geometry::{Circle, Curve, DomainLimit, Frame, Line};
    use pm_numerics::{Comparison, LINEAR_RESOLUTION, Range, Vec3};
    use pm_oriented_geometry::OrientedFaceRef;
    use pm_topology::{BodyId, EdgeId, FaceId, VertexId, World};

    use super::Wall;
    use crate::boolean_tests::{block, prism};
    use crate::prelude::*;
    use crate::tests::{faces_only, name};

    /// How close a point of a test lies to the one it names.
    const NEAR: f64 = 1e-9;

    /// How far beyond its Faces a wall of the tests is asked.
    const REACH: f64 = 5.0;

    /// The Face of `body` whose plane holds the three points.
    fn face_through(world: &World, body: BodyId, points: [Vec3; 3]) -> FaceId {
        world
            .body(body)
            .faces()
            .find(|f| {
                let region = f.surface().grown_range(f.uv_box(), REACH);
                points.iter().all(|&p| f.surface().project(p, region).1 < NEAR)
            })
            .map(|f| f.id())
            .expect("the body has the Face")
    }

    /// The Edge of `body` from `a` to `b`, either way, and its Vertex at `a`.
    fn edge_from(world: &World, body: BodyId, a: Vec3, b: Vec3) -> (EdgeId, VertexId) {
        let at = |v: Option<pm_topology::VertexRef<'_>>, p: Vec3| v.is_some_and(|v| v.point().dist(p) < NEAR);
        let edge = world
            .body(body)
            .edges()
            .find(|e| (at(e.start(), a) && at(e.end(), b)) || (at(e.start(), b) && at(e.end(), a)))
            .expect("the body has the Edge");
        let vertex = edge
            .vertices()
            .find(|v| v.point().dist(a) < NEAR)
            .expect("the Edge has the Vertex");
        (edge.id(), vertex.id())
    }

    /// A block from the origin to (10, 10, 10) with its Faces x = 10 and y = 10 and the Edge between them from
    /// (10, 10, 10) down.
    fn corner_of_a_block(world: &mut World) -> (FaceId, FaceId, (EdgeId, VertexId)) {
        let body = block(world, 1, Vec3::ZERO, Vec3::new(10.0, 10.0, 10.0));
        let x = face_through(
            world,
            body,
            [
                Vec3::new(10.0, 0.0, 0.0),
                Vec3::new(10.0, 10.0, 0.0),
                Vec3::new(10.0, 0.0, 10.0),
            ],
        );
        let y = face_through(
            world,
            body,
            [
                Vec3::new(0.0, 10.0, 0.0),
                Vec3::new(10.0, 10.0, 0.0),
                Vec3::new(0.0, 10.0, 10.0),
            ],
        );
        let joint = edge_from(world, body, Vec3::new(10.0, 10.0, 10.0), Vec3::new(10.0, 10.0, 0.0));
        (x, y, joint)
    }

    /// An L-shaped prism whose inner corner lies at (5, 5): its Faces x = 5 (for y from 5 to 10) and y = 5 (for x
    /// from 5 to 10), and the concave Edge between them from its upper end down.
    fn inner_corner_of_an_l(world: &mut World) -> (FaceId, FaceId, (EdgeId, VertexId)) {
        let outline = [
            (0.0, 0.0),
            (10.0, 0.0),
            (10.0, 5.0),
            (5.0, 5.0),
            (5.0, 10.0),
            (0.0, 10.0),
        ];
        let body = prism(world, 1, &outline);
        let heights = || world.body(body).vertices().map(|v| v.point().z);
        let (bottom, top) = (
            heights().fold(f64::INFINITY, f64::min),
            heights().fold(f64::NEG_INFINITY, f64::max),
        );
        let x = face_through(
            world,
            body,
            [
                Vec3::new(5.0, 5.0, bottom),
                Vec3::new(5.0, 10.0, bottom),
                Vec3::new(5.0, 5.0, top),
            ],
        );
        let y = face_through(
            world,
            body,
            [
                Vec3::new(5.0, 5.0, bottom),
                Vec3::new(10.0, 5.0, bottom),
                Vec3::new(5.0, 5.0, top),
            ],
        );
        let joint = edge_from(world, body, Vec3::new(5.0, 5.0, top), Vec3::new(5.0, 5.0, bottom));
        (x, y, joint)
    }

    #[test]
    fn behind_one_face_lies_what_lies_on_its_material_side() {
        let mut world = World::new();
        let (x, _, _) = corner_of_a_block(&mut world);
        let wall = Wall::new(&world, &[x], [], REACH);
        let at = |px: f64| wall.holds(&wall.sides(&world, Vec3::new(px, 5.0, 5.0), LINEAR_RESOLUTION));
        assert_eq!(at(9.0), Comparison::Less, "in the block");
        assert_eq!(at(11.0), Comparison::Greater, "before the Face");
        assert_eq!(at(10.0), Comparison::Within, "on the Face");
        // The Surface is continued beyond the Face.
        let beside = wall.holds(&wall.sides(&world, Vec3::new(9.0, 13.0, 5.0), LINEAR_RESOLUTION));
        assert_eq!(beside, Comparison::Less, "behind the plane beside the Face");
    }

    #[test]
    fn across_a_convex_edge_the_solid_behind_the_wall_is_the_intersection_of_the_material_sides() {
        let mut world = World::new();
        let (x, y, joint) = corner_of_a_block(&mut world);
        let wall = Wall::new(&world, &[x, y], [joint], REACH);
        let at = |px: f64, py: f64| wall.holds(&wall.sides(&world, Vec3::new(px, py, 5.0), LINEAR_RESOLUTION));
        assert_eq!(at(9.0, 9.0), Comparison::Less, "behind both");
        assert_eq!(at(11.0, 9.0), Comparison::Greater, "before the one");
        assert_eq!(at(9.0, 11.0), Comparison::Greater, "before the other");
        assert_eq!(at(11.0, 11.0), Comparison::Greater, "before both");
    }

    #[test]
    fn across_a_concave_edge_the_solid_behind_the_wall_is_the_union_of_the_material_sides() {
        let mut world = World::new();
        let (x, y, joint) = inner_corner_of_an_l(&mut world);
        let wall = Wall::new(&world, &[x, y], [joint], REACH);
        let z = world.edge(joint.0).middle().z;
        let at = |px: f64, py: f64| wall.holds(&wall.sides(&world, Vec3::new(px, py, z), LINEAR_RESOLUTION));
        assert_eq!(at(4.0, 4.0), Comparison::Less, "behind both");
        assert_eq!(at(6.0, 4.0), Comparison::Less, "behind the one");
        assert_eq!(at(4.0, 6.0), Comparison::Less, "behind the other");
        assert_eq!(at(6.0, 6.0), Comparison::Greater, "before both, in the corner");
    }

    /// The sides of `wall` on which the way from `a` to `b` lies.
    fn sides_from(world: &World, wall: &Wall, a: Vec3, b: Vec3) -> Vec<Comparison> {
        let (way, length) = Line::from_to(a, b).expect("two points apart");
        wall.sides_along(world, (&Curve::Line(way), Range::new(0.0, length)), LINEAR_RESOLUTION)
            .expect("a line meets a plane")
    }

    #[test]
    fn a_curve_has_one_side_between_two_places_at_which_it_meets_a_surface() {
        use Comparison::{Greater, Less, Within};
        let at = |x: f64, y: f64| Vec3::new(x, y, 5.0);
        let mut world = World::new();
        let (x, y, joint) = corner_of_a_block(&mut world);
        let convex = Wall::new(&world, &[x, y], [joint], REACH);
        assert_eq!(
            sides_from(&world, &convex, at(12.0, 9.0), at(8.0, 9.0)),
            [Greater, Less]
        );
        // Past the corner through both planes, and beside it through one after the other but not through the solid.
        assert_eq!(
            sides_from(&world, &convex, at(12.0, 6.0), at(6.0, 12.0)),
            [Greater, Less, Greater]
        );
        assert_eq!(sides_from(&world, &convex, at(14.0, 8.0), at(8.0, 14.0)), [Greater]);
        // In the plane of the one Face as far as the solid ends there, beyond it before the wall.
        assert_eq!(
            sides_from(&world, &convex, at(10.0, 5.0), at(10.0, 14.0)),
            [Within, Greater]
        );
        // A circle that comes 0.01 behind the Face over a sixteenth of a radian.
        let round = Frame::new(at(14.99, 5.0), Vec3::Z, Vec3::X).expect("not parallel");
        let round = Curve::Circle(Circle::new(round, 5.0));
        let turn = Range::new(0.0, std::f64::consts::TAU);
        let sides = convex.sides_along(&world, (&round, turn), LINEAR_RESOLUTION);
        assert_eq!(sides.expect("a circle meets a plane"), [Greater, Less, Greater]);

        let mut world = World::new();
        let (x, y, joint) = inner_corner_of_an_l(&mut world);
        let concave = Wall::new(&world, &[x, y], [joint], REACH);
        let z = world.edge(joint.0).middle().z;
        let at = |x: f64, y: f64| Vec3::new(x, y, z);
        assert_eq!(
            sides_from(&world, &concave, at(4.0, 7.0), at(7.0, 4.0)),
            [Less, Greater, Less]
        );
        assert_eq!(sides_from(&world, &concave, at(4.0, 5.5), at(5.5, 4.0)), [Less]);
    }

    #[test]
    fn a_wall_goes_on_where_every_surface_does_as_far_as_it_is_asked() {
        // The sides of a prism over a line and over a spline whose data end at the ends of the Face.
        let mut world = World::new();
        let sheet = crate::extend_tests::capped_sheet(&mut world, DomainLimit::EndOfData);
        let body = world
            .extrude(sheet, Vec3::Z * 10.0, name(pm_naming::Token::Body, 2), faces_only)
            .expect("a solid");
        let face_of = |x: f64, y: f64| {
            let mut faces = world.body(body).faces();
            let at = Vec3::new(x, y, 5.0);
            let holds = |f: &pm_topology::FaceRef<'_>| f.surface().project(at, f.uv_box()).1 < NEAR;
            faces.find(holds).expect("a side of the prism").id()
        };
        let (plane, spline) = (face_of(5.0, 10.0), face_of(0.0, 20.0));
        assert!(Wall::new(&world, &[plane], [], REACH).goes_on(&world));
        assert!(!Wall::new(&world, &[spline], [], REACH).goes_on(&world));
        assert!(!Wall::new(&world, &[plane, spline], [], REACH).goes_on(&world));
    }

    #[test]
    fn a_face_is_asked_as_far_around_it_as_the_reach_of_the_wall() {
        let mut world = World::new();
        let (x, y, joint) = corner_of_a_block(&mut world);
        let wall = Wall::new(&world, &[x, y], [joint], REACH);
        for (f, face) in [x, y].into_iter().enumerate() {
            let (own, region) = (world.face(face).uv_box(), wall.region(f));
            for grown in [own.min - region.min, region.max - own.max] {
                assert!(
                    (grown.x - REACH).abs() < NEAR && (grown.y - REACH).abs() < NEAR,
                    "{grown:?}"
                );
            }
        }
    }

    #[test]
    fn a_face_given_twice_counts_once() {
        let mut world = World::new();
        let (x, y, joint) = corner_of_a_block(&mut world);
        let wall = Wall::new(&world, &[x, y, x], [joint], REACH);
        assert_eq!(wall.faces(), &[x, y]);
        assert_eq!([wall.index(x), wall.index(y), wall.index(x)], [0, 1, 0]);
    }

    #[test]
    fn the_solid_has_an_edge_where_both_surfaces_end_it() {
        let mut world = World::new();
        let (x, y, joint) = corner_of_a_block(&mut world);
        let convex = Wall::new(&world, &[x, y], [joint], REACH);
        // On the Edge of the block both Faces end the solid; with the general case: a point beside it lies in the
        // solid exactly on the material side of both.
        let on_edge = convex.sides(&world, Vec3::new(10.0, 10.0, 5.0), LINEAR_RESOLUTION);
        assert_eq!(convex.turns_at(&on_edge, 0, 1), Some(true));
        assert_eq!(
            convex.ends_at(&on_edge, 0),
            None,
            "the other Surface runs through the point as well"
        );
        // Inside the Face x = 10 only that Face ends the solid.
        let on_face = convex.sides(&world, Vec3::new(10.0, 5.0, 5.0), LINEAR_RESOLUTION);
        assert_eq!(convex.ends_at(&on_face, 0), Some(true));
        // On the plane of that Face beyond the Edge, before the other Face, nothing ends there.
        let beyond = convex.sides(&world, Vec3::new(10.0, 12.0, 5.0), LINEAR_RESOLUTION);
        assert_eq!(convex.ends_at(&beyond, 0), Some(false));
    }

    #[test]
    fn across_a_concave_edge_a_surface_ends_the_solid_only_before_the_other() {
        let mut world = World::new();
        let (x, y, joint) = inner_corner_of_an_l(&mut world);
        let concave = Wall::new(&world, &[x, y], [joint], REACH);
        let z = world.edge(joint.0).middle().z;
        // The Face x = 5 itself, for y above 5: the solid ends there.
        let on_face = concave.sides(&world, Vec3::new(5.0, 7.0, z), LINEAR_RESOLUTION);
        assert_eq!(concave.ends_at(&on_face, 0), Some(true));
        // Its plane continued into the material, for y below 5, lies behind the other Face.
        let in_material = concave.sides(&world, Vec3::new(5.0, 3.0, z), LINEAR_RESOLUTION);
        assert_eq!(concave.ends_at(&in_material, 0), Some(false));
        let on_edge = concave.sides(&world, Vec3::new(5.0, 5.0, z), LINEAR_RESOLUTION);
        assert_eq!(concave.turns_at(&on_edge, 0, 1), Some(true));
    }
}
