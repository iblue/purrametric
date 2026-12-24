//! The union of the turns of a thickened circular band. Each panel keeps the original four longitudinal
//! Surfaces. Cross sections close the panels in pairs until the union removes the internal caps.

use std::collections::{BTreeMap, BTreeSet};
use std::f64::consts::FRAC_PI_2;
use std::sync::Arc;

use pm_face_algorithms::FaceAlgorithmsBodyRef;
use pm_geometric_algorithms::prelude::*;
use pm_geometry::{
    BlendSurface, Curve, CurveEval, Line, Line2, PCurve, PCurveEval, Plane, Surface, SurfaceCurve, SurfaceEval,
};
use pm_numerics::{
    ANGULAR_RESOLUTION, Comparison, LINEAR_RESOLUTION, Vec2, classify, compare_parameters, compare_with_tolerance,
    is_sliver, parameter_resolution_at, part_bound,
};
use pm_oriented_geometry::prelude::*;
use pm_topology::{BodyId, BodyKind, CheckScope, EdgeId, FaceId, Facing, LaneSpec, LoopSpec, ShellId, VertexId, World};

use crate::imprint::{FreeNet, try_imprint_face};
use crate::{BoolOp, EdgeSplit, ImprintEdge, OperationsWorld};

/// A four-sided band has two skins and two longitudinal sides. A transverse ring has one cut per wall.
const RING: usize = 4;

/// Each panel turns through at most a quarter turn. Two neighbours then span at most a
/// half turn. The bound is on the rotation of the cross sections, including rotation about the spine.
const PANEL_TURN: f64 = FRAC_PI_2;

/// The section arc and its ends in the coordinates of the two longitudinal side Faces.
/// Established only on a four-sided band with a single interval at this station.
struct Station {
    arc: ImprintEdge,
    sides: [(FaceId, Vec2, VertexId); 2],
}

/// Splits of the same four longitudinal Edges at successive sections, with one closed transverse ring per
/// section. Built by adding one station at a time before any Edge is split.
#[derive(Default)]
struct Cuts {
    splits: Vec<EdgeSplit>,
    sections: BTreeMap<FaceId, Vec<ImprintEdge>>,
    rings: Vec<[EdgeId; RING]>,
}

impl Station {
    /// Intersect a cross section with the trim. Exclude a touch at a corner, an overlap with the rim and any
    /// section that needs more than one arc. The caller discards the partial construction on failure.
    fn at(world: &mut World, face: FaceId, u: f64, cuts: &mut Cuts) -> Option<Self> {
        let skin = world.face(face);
        let uv = skin.uv_box();
        let section = PCurve::Line2(Line2::new(Vec2::new(u, 0.0), Vec2::Y));
        let mut hits = Vec::new();
        for lane in skin.lanes() {
            let e = lane.edge();
            let x = section
                .intersect_pcurve(
                    lane.pcurve(),
                    uv.min.y,
                    uv.max.y,
                    e.t0(),
                    e.t1(),
                    parameter_resolution_at(u),
                )
                .ok()?;
            if !x.overlaps.is_empty() || x.points.len() > 1 {
                return None;
            }
            if let Some(point) = x.points.first() {
                let t = point.s;
                if !matches!(compare_parameters(t, e.t0()), Comparison::Greater)
                    || !matches!(compare_parameters(t, e.t1()), Comparison::Less)
                {
                    return None;
                }
                let other = lane.partner()?;
                let p = e.curve().eval(t);
                if !skin.surface().eval(u, point.t).coincides(p, e.tolerance()) {
                    return None;
                }
                hits.push((
                    point.t,
                    e.id(),
                    t,
                    p,
                    e.tolerance(),
                    other.face().id(),
                    other.pcurve().eval(t),
                ));
            }
        }
        let mut ends: [_; 2] = hits.try_into().ok()?;
        match compare_parameters(ends[0].0, ends[1].0) {
            Comparison::Greater => ends.swap(0, 1),
            Comparison::Less => {}
            Comparison::Within => return None,
        }
        let (lo, hi) = (ends[0].0, ends[1].0);
        let pc = PCurve::Line2(Line2::new(Vec2::new(u, lo), Vec2::Y));
        let curve = Curve::Surface(Arc::new(SurfaceCurve::new(skin.surface().clone(), pc.clone())));
        let sides = ends.map(|(_, edge, t, p, tol, side, at)| {
            let vertex = world.add_vertex(p, Some(tol), None);
            cuts.splits.push(EdgeSplit { edge, t, vertex });
            (side, at, vertex)
        });
        let edge = world.add_edge(curve, 0.0, hi - lo, Some(sides[0].2), Some(sides[1].2), None, None);
        Some(Self {
            arc: ImprintEdge { edge, pcurve: pc },
            sides,
        })
    }
}

impl Cuts {
    /// Close the two arcs by the rulings through their ends, verified on the existing side Surfaces.
    fn add(&mut self, world: &mut World, layers: [FaceId; 2], u: f64) -> Option<()> {
        let [a, b] = layers;
        let first = Station::at(world, a, u, self)?;
        let second = Station::at(world, b, u, self)?;
        let mut ring = vec![first.arc.edge, second.arc.edge];
        self.sections.entry(a).or_default().push(first.arc);
        self.sections.entry(b).or_default().push(second.arc);
        if first.sides[0].0 == first.sides[1].0 {
            return None;
        }
        for (face, p, low) in first.sides {
            let &(_, q, high) = second.sides.iter().find(|&&(f, _, _)| f == face)?;
            let (line, length) = Line::from_to(world.vertex(low).point(), world.vertex(high).point())?;
            let line = Curve::Line(line);
            if compare_parameters(p.x, q.x) != Comparison::Within || compare_parameters(p.y, q.y) == Comparison::Within
            {
                return None;
            }
            let pcurve = PCurve::Line2(Line2::new(p, (q - p) * length.recip()));
            let deviation = line.deviation_on_surface(world.face(face).surface(), &pcurve, 0.0, length);
            if classify(deviation, LINEAR_RESOLUTION) == Comparison::Greater {
                return None;
            }
            let edge = world.add_edge(line, 0.0, length, Some(low), Some(high), None, None);
            self.sections
                .entry(face)
                .or_default()
                .push(ImprintEdge { edge, pcurve });
            ring.push(edge);
        }
        self.rings.push(ring.try_into().ok()?);
        Some(())
    }

    /// Split the walls, give each side of a section its own Edges and Vertices and close both copies.
    /// The caller discards the World on failure.
    fn panels(self, world: &mut World, body: BodyId) -> Option<Vec<BodyId>> {
        let count = self.rings.len() + 1;
        if self.sections.len() != RING || self.sections.values().any(|edges| edges.len() + 1 != count) {
            return None;
        }
        let vertices: BTreeSet<_> = self.splits.iter().map(|s| s.vertex).collect();
        world.split_edges(&self.splits);
        for (face, edges) in self.sections {
            let pieces = try_imprint_face(world, face, &edges, FreeNet::Refused).ok()?;
            if pieces.len() != count {
                return None;
            }
        }
        let mut rims = Vec::new();
        for ring in self.rings {
            let mut rim = ring.to_vec();
            for edge in ring {
                let lane = world.edge(edge).lanes().next()?.id();
                rim.push(world.detach_lane(lane));
            }
            rims.push(rim);
        }
        for vertex in vertices {
            world.separate_fans(vertex);
        }
        let shells = world.regroup_shells(body);
        if shells.len() != count {
            return None;
        }
        let name = world.body(body).name().clone();
        let mut bodies = vec![body];
        for shell in shells.into_iter().skip(1) {
            let part = world.add_body(BodyKind::Solid, name.clone());
            world.move_shell(shell, part);
            bodies.push(part);
        }
        for rim in rims {
            let mut ends = BTreeMap::<_, Vec<_>>::new();
            for e in rim {
                let shell = world.edge(e).lanes().next()?.face().shell().id();
                ends.entry(shell).or_default().push(e);
            }
            if ends.len() != 2 {
                return None;
            }
            for (shell, edges) in ends {
                cap(world, shell, edges)?;
            }
        }
        Some(bodies)
    }
}

/// Close a transverse ring in the plane of its four corners. Traverse the Edges against the existing
/// Lanes. The convex polygon of the corners of an annular sector gives the facing of the cap.
fn cap(world: &mut World, shell: ShellId, mut edges: Vec<EdgeId>) -> Option<()> {
    if edges.len() != RING {
        return None;
    }
    let mut after = None;
    let mut corners = Vec::with_capacity(RING);
    let mut chain = Vec::with_capacity(RING);
    let mut start = None;
    while !edges.is_empty() {
        let k = edges.iter().position(|&e| {
            after.is_none()
                || world
                    .edge(e)
                    .lanes()
                    .next()
                    .and_then(|l| l.end_vertex())
                    .map(|v| v.id())
                    == after
        })?;
        let edge = world.edge(edges.remove(k));
        let lane = edge.lanes().next()?;
        let end = lane.end_vertex()?;
        start.get_or_insert(end.id());
        after = Some(lane.start_vertex()?.id());
        corners.push(end.point());
        chain.push((edge, lane.direction()));
    }
    if after != start {
        return None;
    }
    let surface = Surface::Plane(Plane::through_points(&corners, LINEAR_RESOLUTION)?);
    let normal = surface.normal(0.0, 0.0);
    let a = corners[1] - corners[0];
    let b = corners[2] - corners[1];
    let facing = match classify(a.cross(b).dot(normal), LINEAR_RESOLUTION * (a.length() + b.length())) {
        Comparison::Greater => Facing::Outward,
        Comparison::Less => Facing::Inward,
        Comparison::Within => return None,
    };
    let mut lanes = Vec::with_capacity(RING);
    for (edge, direction) in chain {
        let (pcurve, deviation) = edge.curve().pcurve_on(&surface, edge.t0(), edge.t1(), false).ok()?;
        if classify(deviation, edge.tolerance()) == Comparison::Greater {
            return None;
        }
        lanes.push(
            LaneSpec {
                edge: edge.id(),
                direction,
                pcurve,
            }
            .reversed(),
        );
    }
    let name = world.shell(shell).body().name().clone();
    world.add_face(shell, surface, facing, name, None, vec![LoopSpec { lanes }]);
    Some(())
}

/// Collect the separating stations in increasing order. For circular sections |S_v| = r, so the turn
/// of the unit tangent is bounded by the bound on |S_uv| divided by the placed radius and integrated in u.
/// Subdivide a borderline interval. Stop if a new station could not be separated at parameter resolution.
fn stations(bands: [(&BlendSurface, f64); 2], lo: f64, hi: f64, cuts: &mut Vec<f64>) -> Option<()> {
    let split = bands.iter().any(|&(band, radius)| {
        let turn = band.turn_rate_bound(lo, hi) * (hi - lo) / radius;
        match compare_with_tolerance(turn, PANEL_TURN, ANGULAR_RESOLUTION) {
            Comparison::Less => false,
            Comparison::Within | Comparison::Greater => true,
        }
    });
    if split {
        let middle = part_bound(lo, hi, 2, 1);
        if is_sliver(lo, middle) || is_sliver(middle, hi) {
            return None;
        }
        stations(bands, lo, middle, cuts)?;
        cuts.push(middle);
        stations(bands, middle, hi, cuts)?;
    }
    Some(())
}

/// Unite the overlapping turns of two circular skins of the same single open band. Only whole sections
/// through both skins with straight rulings on both sides can separate the panels. The caller restores the
/// World on failure.
///
/// # Cost
/// For n panels, O(n) cuts and temporary Faces, then one Boolean on n solids (O(n²) candidate pairs).
pub(super) fn unite(world: &mut World, body: BodyId) -> Option<BodyId> {
    let [first, second] = {
        let mut skins = world
            .body(body)
            .faces()
            .filter(|f| matches!(f.surface(), Surface::Blend(_)));
        let faces = [skins.next()?, skins.next()?];
        if skins.next().is_some() || faces.iter().any(|skin| skin.lanes().count() != RING) {
            return None;
        }
        faces
    };
    let layers = [first.id(), second.id()];
    let (Surface::Blend(a), Surface::Blend(b)) = (first.surface(), second.surface()) else {
        return None;
    };
    if a.is_closed() || b.is_closed() || first.facing() == second.facing() {
        return None;
    }
    let (lo, hi) = a.range();
    let (start, end) = b.range();
    if compare_parameters(lo, start) != Comparison::Within || compare_parameters(hi, end) != Comparison::Within {
        return None;
    }
    let radius = |band: &BlendSurface| {
        band.section()
            .constant_size()
            .map(|r| r * band.placement().length_factor())
    };
    let mut at = Vec::new();
    stations([(a, radius(a)?), (b, radius(b)?)], lo, hi, &mut at)?;
    if at.is_empty() {
        return None;
    }
    let walls: Vec<_> = world.body(body).faces().map(|face| face.surface().clone()).collect();
    let mut cuts = Cuts::default();
    for u in at {
        cuts.add(world, layers, u)?;
    }
    let pieces = cuts.panels(world, body)?;
    if pieces.iter().any(|&piece| world.body(piece).crossing_faces().is_some()) {
        return None;
    }
    let out = world.boolean(body, &pieces[1..], BoolOp::Unite).ok()?;
    let [solid] = out.bodies.as_slice() else { return None };
    // Only the original walls may survive the union. An exposed cap would introduce an artificial Face.
    if world.body(*solid).faces().any(|face| !walls.contains(face.surface())) {
        return None;
    }
    world.merge_faces_along(&out.edges);
    if !world.check_topology(CheckScope::Operation).is_empty() {
        return None;
    }
    world.body(*solid).crossing_faces().is_none().then_some(*solid)
}
