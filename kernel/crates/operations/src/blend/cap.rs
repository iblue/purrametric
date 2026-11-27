//! The cap at an open end of a chain (B4): the face beyond both supports at the vertex where the chain ends closes the
//! wedge of the blend there. Per side the cap point is the first place along the edge of the support at that vertex,
//! from the vertex, at which the ball that touches the support there also touches the other support
//! ([`LiftedCurve::first_reaching`] on the edge lifted by the offset of its support); between the two points the cap
//! edge is the cut of the blend surface with that face, traced from one point to the other. The contact curves end
//! at the cap points, and the piece ends at the cap edge: it lies behind the face that caps it.
//!
//! The face shrinks to the cap where the blend is convex, and the cap runs inside it; it grows up to the cap where the
//! blend is concave, and the cap runs beside it on its surface.
//!
//! The cap is built where the edges of both supports at the vertex are sharp, one face lies beyond both of them, each
//! cap point lies inside its edge, and the cut runs from one point to the other on the side of the boundary of that
//! face the convexity gives ([`cap_points`], [`PieceCap::traced`]); elsewhere both say none, and the end is decided by
//! the extension of the sheet beyond it.

use pm_face_algorithms::Containment;
use pm_face_algorithms::prelude::*;
use pm_geometric_algorithms::prelude::*;
use pm_geometric_algorithms::{AtDistance, LiftedCurve, SearchRegion};
use pm_geometry::{BlendSection, Carrier, Curve, CurveEval, PCurve, PCurveEval, Surface, SurfaceEval};
use pm_numerics::{
    Box2, Box3, Comparison, Vec2, Vec3, classify, compare_exact, compare_with_tolerance, floored_tolerance,
    larger_exact, larger_tolerance, smaller_exact,
};
use pm_oriented_geometry::prelude::*;
use pm_topology::{EdgeId, FaceId, Facing, LaneRef, World};

use super::beyond_on_a_support;
use super::sheet::centre_side;
use super::trace::EdgeBlended;
use super::{BlendCell, BlendError, SewPartner};

/// At how many places, both ends included, the place along the edge of a cap edge is measured on its blend
/// ([`PieceCap::traced`]): 17, sixteen spans. The cap edge is a smooth cut of two surfaces across the band, whose
/// place along the edge varies by less than its chord; between two samples it reaches beyond the farther one by less
/// than the step between samples, which bounds the range of the piece behind the cap ([`PieceCap::reach`]).
const CAP_SAMPLES: usize = 17;

/// A cap point: where the contact curve of one side of a blend leaves its support over the edge of that support at the
/// vertex where the chain ends.
///
/// Invariant: `position` is the point of `edge` at `t`; the ball of the blend centred `beyond` past the vertex along
/// the chain touches the support of its side there and the other support. Established by [`cap_points`].
#[derive(Clone, Copy, Debug)]
pub(super) struct CapPoint {
    /// The point.
    pub position: Vec3,
    /// Its tolerance: that of the edge, at least the linear resolution.
    pub tol: f64,
    /// The edge of the support at the vertex it lies on.
    pub edge: EdgeId,
    /// Its parameter on that edge.
    pub t: f64,
    /// How far the centre of the ball there lies beyond the vertex along the chain, a length: negative before it.
    pub beyond: f64,
}

/// The cap of an open end of a chain before the piece is built: the face that caps it and the cap points of both
/// sides, left and right.
///
/// Invariant: `face` lies beyond the edge of each cap point, which is an edge of the support of its side at the vertex
/// where the chain ends.
/// Established by [`cap_points`].
#[derive(Clone, Copy, Debug)]
pub(super) struct CapEnd {
    /// The face beyond both supports at the vertex.
    pub face: FaceId,
    /// The blend is convex: it takes material, the face shrinks to the cap, and the cap edge runs inside it. Where it
    /// is concave it adds material, and the face grows up to the cap, which runs beside it on its surface.
    pub convex: bool,
    /// The cap points, left and right.
    pub points: [CapPoint; 2],
}

impl CapEnd {
    /// How far the sheet has to reach beyond the vertex along the chain for the cap: the farther of the centres of the
    /// balls at the two cap points, none before the vertex.
    ///
    /// # Cost
    /// O(1).
    pub fn need(&self) -> f64 {
        larger_exact(
            larger_exact(
                self.points[0].beyond,
                self.points[1].beyond,
                "lengths beyond the vertex, the larger of which the sheet needs; a tie changes nothing",
            ),
            0.0,
            "a length beyond the vertex, none before it; a tie changes nothing",
        )
    }
}

/// The cap points of the end `k` (0 at t0, 1 at t1) of the blended `edge` at its vertex, where its chain ends, with the
/// face that caps it ([`CapEnd`]); none where the cap is not built (see the module).
///
/// Per side the edge x of the support at the vertex that follows the blended edge in the loop of the support; the face
/// beyond x is the cap face, one for both sides, no support of the blend. On x lifted by the offset of the support of
/// its side (to the side of the centre of the ball), from the vertex to its far end, the first place at the offset of
/// the other support from it ([`LiftedCurve::first_reaching`]) is the centre of the ball there, and the point of x
/// the cap point. A place within the tolerances of a vertex of x is a cap point at that vertex, which this does not
/// build.
///
/// # Preconditions
/// The end of the edge is an open end of its chain at a vertex; `blend` is the blend of the edge with `section`, of
/// the convexity `convex`.
///
/// # Cost
/// Per side a walk along an edge ([`LiftedCurve::first_reaching`]).
pub(super) fn cap_points(
    world: &World,
    edge: EdgeId,
    k: usize,
    blend: &EdgeBlended,
    section: &BlendSection,
    convex: bool,
) -> Option<CapEnd> {
    let offsets = section.constant_offsets()?;
    let e = world.edge(edge);
    let v = if k == 0 { e.start() } else { e.end() }?.id();
    let (_, into) = e.leaving(v);
    let outwards = (-into).normalized()?;
    let origin = world.vertex(v).point();
    let next = |side: usize| -> Option<LaneRef<'_>> {
        let lane = world.lane(blend.lanes[side]);
        let x = if lane.end_vertex().is_some_and(|w| w.id() == v) {
            lane.next()
        } else {
            lane.previous()
        };
        (x.edge().id() != edge && !x.edge().is_smooth() && !beyond_on_a_support(world, &blend.faces, x)).then_some(x)
    };
    let (x0, x1) = (next(0)?, next(1)?);
    let face = x0.partner()?.face().id();
    if x1.partner()?.face().id() != face || blend.faces.contains(&face) {
        return None;
    }
    let point = |side: usize, x: LaneRef<'_>| -> Option<CapPoint> {
        let support = world.face(blend.faces[side]);
        let other = world.face(blend.faces[1 - side]);
        let lift = centre_side(support.facing(), convex).sign() * offsets[side];
        let distance = centre_side(other.facing(), convex).sign() * offsets[1 - side];
        let near = world.lane(blend.lanes[1 - side]).pcurve().eval(e.leaving(v).0);
        let x_edge = x.edge();
        let (from, _) = x_edge.leaving(v);
        let to = if same_end(from, x_edge.t0()) {
            x_edge.t1()
        } else {
            x_edge.t0()
        };
        let tol = floored_tolerance(x_edge.tolerance());
        let lifted = LiftedCurve {
            carrier: Carrier {
                surface: support.surface(),
                pcurve: x.pcurve().clone(),
            },
            lift,
        };
        let side_at = AtDistance {
            surface: other.surface(),
            distance,
            near,
        };
        let found = lifted.first_reaching(side_at, (from, to), tol).ok()??;
        let position = x_edge.curve().eval(found.t);
        // A cap point at a vertex of its edge: the way of the cap goes on around that vertex.
        let at_vertex = x_edge
            .vertices()
            .any(|w| compare_with_tolerance(position.dist(w.point()), w.tolerance(), tol) != Comparison::Greater);
        (!at_vertex).then_some(CapPoint {
            position,
            tol,
            edge: x_edge.id(),
            t: found.t,
            beyond: (found.position - origin).dot(outwards),
        })
    };
    Some(CapEnd {
        face,
        convex,
        points: [point(0, x0)?, point(1, x1)?],
    })
}

/// Whether `t` is the end `end` of the range of an edge: the parameter of the edge at a vertex, read from the edge.
fn same_end(t: f64, end: f64) -> bool {
    pm_numerics::equal_exact(&t, &end, "the parameter of an edge at its vertex, read from the edge")
}

/// The cap of an end of a piece: the cap edge from the cap point on the left to that on the right, on the blend and
/// on the face that caps it, with what [`super::trace::TracedPiece::locate`] asks of it.
///
/// Invariant: `curve` over [`t0`, `t1`] runs on the blend surface of its piece (`on_blend`) and on the surface of
/// `face` (`on_face`) within `tol`, from the cap point `points[0]` to `points[1]` where `forward`, the other way
/// otherwise, inside the face; `places` are the places along the edge on the blend of the two cap points, `reach` and
/// `inner` the farthest and the innermost place of the cap from the inside of the piece. Established by
/// [`PieceCap::traced`].
#[derive(Clone, Debug)]
pub(super) struct PieceCap {
    /// The face that caps the piece.
    pub face: FaceId,
    /// Its surface.
    pub surface: Surface,
    /// 1 where the normal of the surface points out of the face's material, −1 where it points in.
    pub outward: f64,
    /// The cap edge in space.
    pub curve: Curve,
    /// Start of its range.
    pub t0: f64,
    /// End of its range.
    pub t1: f64,
    /// It runs from the left cap point to the right one.
    pub forward: bool,
    /// The curve on the blend surface, in the parameter of `curve`.
    pub on_blend: PCurve,
    /// The curve on the surface of the face.
    pub on_face: PCurve,
    /// The largest deviation of the curve from both surfaces, at least the linear resolution.
    pub tol: f64,
    /// The cap points, left and right.
    pub points: [CapPoint; 2],
    /// The place along the edge on the blend of each cap point.
    pub places: [f64; 2],
    /// The farthest place along the edge the cap reaches on the blend, outwards from the piece.
    pub reach: f64,
    /// The innermost place along the edge the cap reaches on the blend: between it and `reach` the cap bounds the
    /// piece, nearer to the inside it does not.
    pub inner: f64,
}

impl PieceCap {
    /// The cap edge of `end` on the blend surface `surface` of a piece (whose place along the edge maps by `place`, a
    /// band `band` in its parameters, of the width `width`), traced from the left cap point to the right one: the
    /// branch of the blend surface and the surface of the cap face between both points
    /// ([`GeometricAlgorithmsSurface::intersect_through`]), with the place along the edge of both points and the
    /// farthest place of the cap outwards, the end `k` of the piece (0 at its start, 1 at its end). None where no
    /// branch runs between both points or the branch crosses the boundary of the cap face between them: the way of
    /// the cap goes on over another face there. None either where the branch lies on the wrong side of that boundary:
    /// inside the face for a concave blend, which lets the face grow up to the cap, beside it for a convex one, which
    /// lets it shrink.
    ///
    /// # Errors
    /// [`BlendError::IntersectionFailed`] where the intersection or the crossings with the boundary of the face fail.
    ///
    /// # Cost
    /// The tracing of one branch between two points, its crossings with the boundary of the face and
    /// [`CAP_SAMPLES`] places on the blend.
    pub fn traced(
        world: &World,
        (edge, surface, band, width): (EdgeId, &Surface, Box2, f64),
        place: impl Fn(Vec2) -> f64,
        end: &CapEnd,
        k: usize,
    ) -> Result<Option<PieceCap>, BlendError> {
        let face = world.face(end.face);
        let [left, right] = end.points;
        let tol = larger_tolerance(left.tol, right.tol);
        let failed = |why| BlendError::IntersectionFailed(BlendCell::Blend(edge), SewPartner::Face(end.face), why);
        // The cut bulges from its chord by less than the chord: neither surface is curved like the blend across it.
        let chord = left.position.dist(right.position);
        let around = |s: &Surface, region: Box2| {
            let [a, b] = [left.position, right.position].map(|p| s.project(p, region).0);
            s.grown_range(Box2::from_points([a, b]), chord)
        };
        let search = SearchRegion {
            uv_a: around(surface, band),
            uv_b: around(face.surface(), face.surface().grown_range(face.uv_box(), width)),
            space: Box3::from_points([left.position, right.position]).expanded(chord),
        };
        let hints = pm_geometric_algorithms::Hints {
            through: vec![left.position, right.position],
            ..pm_geometric_algorithms::Hints::default()
        };
        let x = surface
            .intersect_through(face.surface(), &search, &hints, tol)
            .map_err(failed)?;
        let Some((index, forward)) = super::trace::branch_between(&x) else {
            return Ok(None);
        };
        let branch = &x.branches[index];
        let crossings = face
            .crossings(
                &branch.curve,
                &branch.pcurve_b,
                branch.t0,
                branch.t1,
                branch.tolerance(),
            )
            .map_err(failed)?;
        // The cut meets the boundary of the face at the cap points, on their edges; anywhere else it leaves the face.
        let at_a_point = |t: f64| {
            let p = branch.curve.eval(t);
            end.points
                .iter()
                .any(|q| p.coincides(q.position, q.tol + branch.tolerance()))
        };
        let inner = crossings.iter().any(|c| !at_a_point(c.t0) || !at_a_point(c.t1));
        let middle = branch.pcurve_b.eval((branch.t0 + branch.t1) / 2.0);
        let expected = if end.convex {
            Containment::Inside
        } else {
            Containment::Outside
        };
        if inner || face.classify(middle) != expected {
            return Ok(None);
        }
        let ends = if forward {
            [branch.t0, branch.t1]
        } else {
            [branch.t1, branch.t0]
        };
        let places = ends.map(|t| place(branch.pcurve_a.eval(t)));
        // The farthest sample outwards, and one step between samples beyond it.
        let outwards = if k == 0 { -1.0 } else { 1.0 };
        let samples: Vec<f64> = pm_numerics::part_bounds(branch.t0, branch.t1, CAP_SAMPLES - 1)
            .map(|t| outwards * place(branch.pcurve_a.eval(t)))
            .collect();
        let far = samples.iter().copied().fold(f64::NEG_INFINITY, |a, b| {
            larger_exact(
                a,
                b,
                "places of samples, the farthest of which bounds the cap; a tie changes nothing",
            )
        });
        let near = samples.iter().copied().fold(f64::INFINITY, |a, b| {
            smaller_exact(
                a,
                b,
                "places of samples, the nearest of which bounds the cap; a tie changes nothing",
            )
        });
        let step = (far - near) / ((CAP_SAMPLES - 1) as f64);
        Ok(Some(PieceCap {
            face: end.face,
            surface: face.surface().clone(),
            outward: match face.facing() {
                Facing::Outward => 1.0,
                Facing::Inward => -1.0,
            },
            curve: branch.curve.clone(),
            t0: branch.t0,
            t1: branch.t1,
            forward,
            on_blend: branch.pcurve_a.clone(),
            on_face: branch.pcurve_b.clone(),
            tol: larger_tolerance(tol, branch.tolerance()),
            points: end.points,
            places,
            reach: outwards * (far + step),
            inner: outwards * (near - step),
        }))
    }

    /// Whether the point `x` of the blend at the place `u` along the edge lies behind the face that caps the piece, on
    /// the side of its material, by more than `tol` (`Less`), within it of its surface (`Within`), or in front of it
    /// (`Greater`): the signed distance of `x` from the surface of the face along its outward normal at the foot near
    /// the cap edge. A place nearer to the inside of the piece than the innermost place of the cap lies behind it,
    /// whatever the surface of the face does there.
    ///
    /// # Cost
    /// One projection onto the surface of the face, none inside the innermost place.
    pub fn side_of(&self, x: Vec3, u: f64, tol: f64) -> Comparison {
        let outwards = compare_exact(
            self.reach,
            self.inner,
            "the bounds of the zone of the cap, apart by its samples and a step of them",
        );
        let at = compare_exact(
            u,
            self.inner,
            "a place against the inner bound of the zone of the cap, a step of its samples inside the cap",
        );
        if at != outwards {
            return Comparison::Less;
        }
        let near = self.on_face.eval((self.t0 + self.t1) / 2.0);
        let region = self
            .surface
            .grown_range(Box2::new(near, near), x.dist(self.curve.eval(self.t0)));
        let (uv, _) = self.surface.project(x, region);
        let normal = self.surface.normal(uv.x, uv.y);
        classify(self.outward * (x - self.surface.eval(uv.x, uv.y)).dot(normal), tol)
    }

    /// The parameters of the cap edge at [`CAP_SAMPLES`] places over its range, both ends included.
    ///
    /// # Cost
    /// O(1) per place.
    pub fn samples(&self) -> impl Iterator<Item = f64> + '_ {
        pm_numerics::part_bounds(self.t0, self.t1, CAP_SAMPLES - 1)
    }

    /// The distance of `x` from the cap edge, less its tolerance.
    ///
    /// # Cost
    /// One projection onto the curve.
    pub fn distance(&self, x: Vec3) -> f64 {
        let (_, d) = self.curve.project(x, self.t0, self.t1);
        d - self.tol
    }
}

#[cfg(test)]
mod tests {
    use std::sync::Arc;

    use pm_geometry::{BlendSection, CurveEval, Law, PCurveEval, SurfaceEval};
    use pm_numerics::Vec3;
    use pm_topology::{BodyId, EdgeId, World};

    use super::super::trace::{
        Continuations, PieceEnd, PiecePlace, Traced, TracedPiece, Tracing, blend_of_edge, trace,
    };
    use super::cap_points;
    use crate::BlendChainSpec;
    use crate::blend::BlendOptions;
    use crate::blend::definition::chains_of_whole_edges as chains;
    use crate::boolean_tests::{block, prism};

    /// The radius of the rounds.
    const RADIUS: f64 = 2.0;
    /// How close the computed points come to those of the geometry.
    const NEAR: f64 = 1e-7;

    /// The edge of `body` from `a` to `b`, either way.
    fn edge_between(world: &World, body: BodyId, a: Vec3, b: Vec3) -> EdgeId {
        let at = |v: Option<pm_topology::VertexRef<'_>>, p: Vec3| v.is_some_and(|v| v.point().dist(p) < NEAR);
        world
            .body(body)
            .edges()
            .find(|e| (at(e.start(), a) && at(e.end(), b)) || (at(e.start(), b) && at(e.end(), a)))
            .map(|e| e.id())
            .expect("the body has the edge")
    }

    /// Phase B of the round of radius [`RADIUS`] of `edge` of `body`.
    fn traced(world: &World, body: BodyId, edge: EdgeId) -> Traced {
        let spec = BlendChainSpec {
            edges: vec![edge],
            section: Arc::new(BlendSection::Circular(Law::Constant(RADIUS))),
            skip_unblendable: false,
        };
        let options = BlendOptions::default();
        let found = chains(world, body, &[spec], |_| options.propagate).expect("the edge can be rounded");
        match trace(world, &found, &[], &options, &Continuations::new()).expect("phase B succeeds") {
            Tracing::Traced(traced) => *traced,
            Tracing::Overlap(..) => panic!("one round overlaps nothing"),
        }
    }

    /// A prism 60 high whose top edge along y = 0 from x = 0 to x = 20 ends at a side that slants back by half its
    /// height in y, (20, 0) to (15, 10).
    fn slanted(world: &mut World) -> (BodyId, EdgeId) {
        let body = prism(world, 1, &[(0.0, 0.0), (20.0, 0.0), (15.0, 10.0), (0.0, 10.0)]);
        let edge = edge_between(world, body, Vec3::new(0.0, 0.0, 30.0), Vec3::new(20.0, 0.0, 30.0));
        (body, edge)
    }

    fn holds(points: &[Vec3], p: Vec3) -> bool {
        points.iter().any(|q| q.dist(p) < NEAR)
    }

    #[test]
    fn the_cap_points_of_a_round_of_a_box_edge_lie_on_the_edges_of_its_supports_at_the_end_face() {
        let mut world = World::new();
        let body = block(&mut world, 1, Vec3::ZERO, Vec3::new(10.0, 10.0, 10.0));
        let edge = edge_between(&world, body, Vec3::new(0.0, 0.0, 10.0), Vec3::new(10.0, 0.0, 10.0));
        let found = chains(
            &world,
            body,
            &[BlendChainSpec {
                edges: vec![edge],
                section: Arc::new(BlendSection::Circular(Law::Constant(RADIUS))),
                skip_unblendable: false,
            }],
            |_| false,
        )
        .expect("the edge can be rounded");
        let blend = blend_of_edge(&world, edge, &found[0], &Continuations::new()).expect("a ball fits");
        let e = world.edge(edge);
        let k = usize::from(
            e.end()
                .is_some_and(|v| v.point().dist(Vec3::new(10.0, 0.0, 10.0)) < NEAR),
        );
        let cap = cap_points(&world, edge, k, &blend, &found[0].section_along(edge), found[0].convex)
            .expect("the end face caps the round");
        let points: Vec<Vec3> = cap.points.iter().map(|p| p.position).collect();
        assert!(holds(&points, Vec3::new(10.0, RADIUS, 10.0)), "on the top: {points:?}");
        assert!(
            holds(&points, Vec3::new(10.0, 0.0, 10.0 - RADIUS)),
            "on the front: {points:?}"
        );
        // The balls there stand at the end of the edge: the sheet needs no length beyond it.
        assert!(cap.need() < NEAR);
        assert!(!blend.faces.contains(&cap.face));
    }

    #[test]
    fn a_round_of_a_box_edge_ends_at_its_caps_where_the_end_faces_cut_it_in_its_cross_sections() {
        let mut world = World::new();
        let body = block(&mut world, 1, Vec3::ZERO, Vec3::new(10.0, 10.0, 10.0));
        let edge = edge_between(&world, body, Vec3::new(0.0, 0.0, 10.0), Vec3::new(10.0, 0.0, 10.0));
        let traced = traced(&world, body, edge);
        let piece = &traced.pieces[0];
        assert!(matches!(traced.ends[0], [PieceEnd::Cap, PieceEnd::Cap]));
        let e = world.edge(edge);
        for (k, end) in [(0, e.t0()), (1, e.t1())] {
            let cap = piece.caps[k].as_ref().expect("both ends are capped");
            // The end face is perpendicular to the edge: the cap is the cross section there, and the range ends there.
            assert!((piece.blended.place_of(cap.on_blend.eval(cap.t0), end).x - end).abs() < NEAR);
            assert!(((if k == 0 { piece.range.0 } else { piece.range.1 }) - end).abs() < NEAR);
            for t in cap.samples() {
                let x = cap.curve.eval(t);
                assert!(
                    (x.x - e.curve().eval(end).x).abs() < NEAR,
                    "the cap lies in the end face: {x:?}"
                );
            }
        }
    }

    #[test]
    fn a_concave_round_ends_at_caps_beside_its_end_faces_which_grow_up_to_them() {
        // An L prism, its inner edge along z at (5, 5) between the sides x = 5 and y = 5: the ball of radius r touches
        // them at (5 + r, 5) and (5, 5 + r) about the centre (5 + r, 5 + r), and the caps in the end faces z = ±30 run
        // through the notch, beside those faces.
        let mut world = World::new();
        let body = prism(
            &mut world,
            1,
            &[
                (0.0, 0.0),
                (20.0, 0.0),
                (20.0, 5.0),
                (5.0, 5.0),
                (5.0, 20.0),
                (0.0, 20.0),
            ],
        );
        let edge = edge_between(&world, body, Vec3::new(5.0, 5.0, -30.0), Vec3::new(5.0, 5.0, 30.0));
        let traced = traced(&world, body, edge);
        let piece = &traced.pieces[0];
        assert!(matches!(traced.ends[0], [PieceEnd::Cap, PieceEnd::Cap]));
        for cap in piece.caps.iter().map(|c| c.as_ref().expect("both ends are capped")) {
            let z = cap.points[0].position.z;
            let points: Vec<Vec3> = cap.points.iter().map(|p| p.position).collect();
            assert!(holds(&points, Vec3::new(5.0 + RADIUS, 5.0, z)), "{points:?}");
            assert!(holds(&points, Vec3::new(5.0, 5.0 + RADIUS, z)), "{points:?}");
            let centre = Vec3::new(5.0 + RADIUS, 5.0 + RADIUS, z);
            for t in cap.samples() {
                let x = cap.curve.eval(t);
                assert!(
                    (x.dist(centre) - RADIUS).abs() < NEAR,
                    "the cap is the cross section: {x:?}"
                );
                assert!(
                    x.x > 5.0 - NEAR && x.y > 5.0 - NEAR,
                    "the cap runs through the notch: {x:?}"
                );
            }
        }
    }

    /// The place (u, v) of the blend of a piece as a point with its parameters.
    fn point(piece: &TracedPiece, u: f64, v: f64) -> (pm_numerics::Vec2, Vec3) {
        let uv = piece.blended.on_surface(u, v);
        (uv, piece.blended.surface.eval(uv.x, uv.y))
    }

    #[test]
    fn a_round_ending_at_a_slanted_face_lies_behind_its_cap_and_its_band_beyond_the_cap_lies_outside() {
        let mut world = World::new();
        let (body, edge) = slanted(&mut world);
        let traced = traced(&world, body, edge);
        let piece = &traced.pieces[0];
        let e = world.edge(edge);
        let k = usize::from(
            e.end()
                .is_some_and(|v| v.point().dist(Vec3::new(20.0, 0.0, 30.0)) < NEAR),
        );
        let cap = piece.caps[k].as_ref().expect("the slanted side caps the round");
        assert!(matches!(traced.ends[0][k], PieceEnd::Cap));
        // The cap point on the top lies where the contact line y = r meets the slanted edge x = 20 − y / 2, the one on
        // the front on the vertical edge at x = 20.
        let points: Vec<Vec3> = cap.points.iter().map(|p| p.position).collect();
        assert!(
            holds(&points, Vec3::new(20.0 - RADIUS / 2.0, RADIUS, 30.0)),
            "{points:?}"
        );
        assert!(holds(&points, Vec3::new(20.0, 0.0, 30.0 - RADIUS)), "{points:?}");
        // Half way between the places of the two cap points along the edge, the band is beyond the slanted side near
        // the top and behind it near the front.
        let u = (cap.places[0] + cap.places[1]) / 2.0;
        let (v0, v1) = piece.blended.contact_places();
        let near = |w: f64| v0 + (v1 - v0) * w;
        let place_of = |w: f64| {
            let (uv, x) = point(piece, u, near(w));
            (piece.locate(uv, x, NEAR), x)
        };
        let (a, xa) = place_of(0.1);
        let (b, xb) = place_of(0.9);
        let beyond = |x: Vec3| x.x + x.y / 2.0 > 20.0;
        let (outside, inside) = if beyond(xa) { (a, b) } else { (b, a) };
        assert!(
            beyond(xa) != beyond(xb),
            "one point on each side of the slanted side: {xa:?} {xb:?}"
        );
        assert_eq!(outside, PiecePlace::Outside);
        assert_eq!(inside, PiecePlace::Inside);
        // Behind the innermost place of the cap the band lies behind it, whatever the plane of the side does there.
        let (uv, x) = point(piece, cap.inner - (cap.reach - cap.inner), near(0.5));
        assert_eq!(piece.locate(uv, x, NEAR), PiecePlace::Inside);
    }
}
