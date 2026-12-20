//! The limiting skin of a sheet of planes joined by circular rounds of a common radius.
//!
//! The offset by the radius toward the centres sends a spherical patch to its centre, a cylindrical band to
//! its axis and each planar wall to its parallel plane. The two contacts of a band give the same oriented
//! boundary there, traversed in opposite directions. A circular section on the rim has one image Point and
//! sweeps a sector. Beyond this limit the surviving sheet bounds the rest of the thickness.

use std::collections::BTreeMap;

use pm_face_algorithms::prelude::*;
use pm_geometric_algorithms::prelude::*;
use pm_geometry::{Curve, Frame, Plane, Surface};
use pm_naming::Name;
use pm_numerics::{
    Comparison, DisjointSets, LINEAR_RESOLUTION, Vec3, classify, compare_with_tolerance, floored_tolerance,
};
use pm_oriented_geometry::prelude::*;
use pm_topology::{
    BodyId, BodyKind, CheckScope, Direction, EdgeId, FaceId, Facing, LaneSpec, LoopSpec, VertexId, World,
};

use super::{ThickenCell, Thickened, between};
use crate::planar::PolygonEdges;
use crate::ruled::{line_between, on_side};

/// The sheet of the centres. Each Vertex of the original sheet maps to one Vertex, each straight boundary
/// Edge to one Edge in the same direction. Circular boundary Edges map to their centre and have no Edge.
/// Established by [`Centres::build`] from matching contacts.
struct Centres {
    body: BodyId,
    vertices: BTreeMap<VertexId, VertexId>,
    boundary: BTreeMap<EdgeId, EdgeId>,
}

impl Centres {
    /// Build the limiting sheet. Each original Vertex reaches the same Point along all its incident normals.
    /// Identify Vertices only along an Edge which becomes a Point, and identify the two contacts by their ends.
    /// Reject open contacts in the interior, non-circular sections and mixed radii.
    ///
    /// # Cost
    /// O(n log n) time and O(n) storage for n Lanes.
    fn build(world: &mut World, sheet: BodyId, radius: f64) -> Option<Centres> {
        let input = world.body(sheet);
        let mut walls = Vec::new();
        for face in input.faces() {
            match face.surface() {
                Surface::Plane(_) => walls.push(face.id()),
                Surface::Cylinder(_) | Surface::Sphere(_) => {
                    if face.facing() != Facing::Outward
                        || compare_with_tolerance(face.surface().tube_radius()?, radius, LINEAR_RESOLUTION)
                            != Comparison::Within
                    {
                        return None;
                    }
                }
                _ => return None,
            }
        }
        if walls.is_empty() {
            return None;
        }
        let points: Vec<_> = input.vertices().map(|v| v.id()).collect();
        let indices: BTreeMap<_, _> = points.iter().enumerate().map(|(i, &v)| (v, i)).collect();
        let mut groups = DisjointSets::new(points.len());
        let mut images = BTreeMap::new();
        let mut rim = Vec::new();
        for edge in input.edges() {
            let ends = [edge.start()?, edge.end()?];
            let tol = floored_tolerance(edge.largest_tolerance());
            let mut offsets = [Vec3::ZERO; 2];
            for lane in edge.lanes() {
                for (i, t) in [edge.t0(), edge.t1()].into_iter().enumerate() {
                    let v = ends[i];
                    let p = v.point() - lane.normal(t) * radius;
                    let known = images.entry(v.id()).or_insert(p);
                    if !p.coincides(*known, tol) {
                        return None;
                    }
                    offsets[i] = p;
                }
            }
            let point = offsets[0].coincides(offsets[1], tol);
            match edge.curve() {
                Curve::Circle(circle) if point && circle.frame().origin().coincides(offsets[0], tol) => {
                    groups.union(indices[&ends[0].id()], indices[&ends[1].id()]);
                }
                Curve::Line(_) if !point && edge.faces().any(|f| matches!(f.surface(), Surface::Plane(_))) => {}
                _ => return None,
            }
            if edge.lanes().count() == 1 && !point {
                rim.push(edge.id());
            }
        }
        let body = world.add_body(BodyKind::Sheet, input.name().clone());
        let shell = world.add_shell(body);
        let mut vertices = BTreeMap::new();
        let mut roots = BTreeMap::new();
        for (i, v) in points.into_iter().enumerate() {
            let point = images[&v];
            let tol = floored_tolerance(world.vertex(v).tolerance());
            let new = *roots
                .entry(groups.find(i))
                .or_insert_with(|| world.add_vertex(point, Some(tol), None));
            if !point.coincides(world.vertex(new).point(), tol) {
                return None;
            }
            vertices.insert(v, new);
        }
        let mut lines = PolygonEdges::default();
        let mut boundary = BTreeMap::new();
        for f in walls {
            let old = world.face(f);
            let surface = old
                .surface()
                .offset(-radius * old.facing().normal_sign(), old.uv_box())
                .ok()?
                .surface;
            let Surface::Plane(plane) = &surface else { return None };
            let loops: Vec<Vec<_>> = old.loops().map(|l| l.lanes().map(|lane| lane.id()).collect()).collect();
            let mut built = Vec::new();
            for run in loops {
                let mut lanes = Vec::new();
                for id in run {
                    let lane = world.lane(id);
                    let edge = lane.edge();
                    let a = vertices[&edge.start()?.id()];
                    let b = vertices[&edge.end()?.id()];
                    let given = edge.id();
                    let free = lane.partner().is_none();
                    let spec = lines.lane(world, plane, a, b, lane.direction())?;
                    if free {
                        if world.edge(spec.edge).lanes().next().is_some() {
                            return None;
                        }
                        boundary.insert(given, spec.edge);
                    }
                    lanes.push(spec);
                }
                built.push(LoopSpec { lanes });
            }
            let old = world.face(f);
            world.add_face(shell, surface, old.facing(), old.name().clone(), None, built);
        }
        if boundary.len() != rim.len()
            || world.body(body).edges().filter(|e| e.lanes().count() == 1).count() != rim.len()
            || !world.check_topology(CheckScope::Operation).is_empty()
        {
            return None;
        }
        Some(Centres {
            body,
            vertices,
            boundary,
        })
    }
}

/// A side from the rim to the centre sheet. The inner Edge is absent for a sector.
/// Directions follow the original sheet on the inside and oppose it on the outside.
struct Side {
    original: EdgeId,
    from: VertexId,
    to: VertexId,
    direction: Direction,
    plane: Surface,
}

impl Side {
    fn at(world: &World, edge: EdgeId) -> Option<Side> {
        let edge = world.edge(edge);
        let lane = edge.lanes().next()?;
        let t = (edge.t0() + edge.t1()) / 2.0;
        let normal = -lane.inward(t);
        let frame = Frame::new(edge.middle(), normal, lane.normal(t))?;
        Some(Side {
            original: edge.id(),
            from: lane.start_vertex()?.id(),
            to: lane.end_vertex()?.id(),
            direction: lane.direction(),
            plane: Surface::Plane(Plane::new(frame)),
        })
    }

    fn bounded(&self, world: &World, centres: &Centres, links: &BTreeMap<VertexId, EdgeId>) -> Option<LoopSpec> {
        let mut lanes = Vec::new();
        let mut add = |edge, direction| {
            let e = world.edge(edge);
            let (pcurve, off) = on_side(&self.plane, e.curve(), (e.t0(), e.t1()), false)?;
            if classify(off, floored_tolerance(e.tolerance())) == Comparison::Greater {
                return None;
            }
            lanes.push(LaneSpec {
                edge,
                direction,
                pcurve,
            });
            Some(())
        };
        add(self.original, self.direction.reversed())?;
        add(links[&self.from], Direction::Against)?;
        if let Some(&inner) = centres.boundary.get(&self.original) {
            add(inner, self.direction)?;
        }
        add(links[&self.to], Direction::Along)?;
        Some(LoopSpec { lanes })
    }
}

/// Keep the exposed boundary of the thickness on the other side of a sheet, including the Edges of its rim.
/// The sheet is internal to the combined wall. At zero distance the sheet itself is the exposed boundary.
fn exposed(
    world: &mut World,
    sheet: BodyId,
    distance: f64,
    outer: bool,
    name: &impl Fn(ThickenCell<'_>) -> Name,
    seams: &mut Vec<EdgeId>,
) -> Option<BodyId> {
    let source: Vec<_> = world.body(sheet).faces().map(|f| f.id()).collect();
    if classify(distance, LINEAR_RESOLUTION) == Comparison::Within {
        if !outer {
            for &id in &source {
                let new = name(ThickenCell::Behind(world.face(id).name()));
                world.face_mut(id).set_name(new);
            }
            let shells: Vec<_> = world.body(sheet).shells().map(|s| s.id()).collect();
            for shell in shells {
                world.reverse_shell(shell);
            }
        }
        return Some(sheet);
    }
    let (front, behind) = if outer { (distance, 0.0) } else { (0.0, distance) };
    let more = between(world, sheet, front, behind, name).ok()?;
    seams.extend(more.edges);
    for f in source {
        world.remove_face(f);
    }
    Some(more.body)
}

/// Continue a wall past a common radius. Nothing is published unless the two exposed skins and all sides
/// form a closed oriented solid. A failure leaves the input in place.
pub(super) fn through(
    world: &mut World,
    sheet: BodyId,
    front: f64,
    behind: f64,
    face: FaceId,
    name: &impl Fn(ThickenCell<'_>) -> Name,
) -> Option<Thickened> {
    let face = world.face(face);
    let radius = face.surface().tube_radius()?;
    let reverse = face.facing() == Facing::Inward;
    let (outside, inside) = if reverse { (behind, front) } else { (front, behind) };
    if compare_with_tolerance(inside, radius, LINEAR_RESOLUTION) == Comparison::Less {
        return None;
    }
    let mut work = world.clone();
    if reverse {
        let shells: Vec<_> = work.body(sheet).shells().map(|s| s.id()).collect();
        for shell in shells {
            work.reverse_shell(shell);
        }
    }
    let centres = Centres::build(&mut work, sheet, radius)?;
    // Both portions of the side stand on the original boundary Edge. The IDs of the limiting sheet
    // are internal to this construction and have no meaning to the caller.
    let sources: BTreeMap<_, _> = centres.boundary.iter().map(|(&from, &to)| (to, from)).collect();
    let named = |cell: ThickenCell<'_>| {
        name(match (reverse, cell) {
            (true, ThickenCell::Front(n)) => ThickenCell::Behind(n),
            (true, ThickenCell::Behind(n)) => ThickenCell::Front(n),
            (_, ThickenCell::Side { edge: Some(id), .. }) => {
                let source = sources.get(&id).copied().unwrap_or(id);
                ThickenCell::Side {
                    edge: Some(source),
                    name: world.edge(source).name(),
                }
            }
            (_, cell) => cell,
        })
    };
    let sides: Vec<_> = work
        .body(sheet)
        .edges()
        .filter(|e| e.lanes().count() == 1)
        .map(|e| Side::at(&work, e.id()))
        .collect::<Option<_>>()?;
    let mut seams = Vec::new();
    let outer = exposed(&mut work, sheet, outside, true, &named, &mut seams)?;
    let inner = exposed(&mut work, centres.body, inside - radius, false, &named, &mut seams)?;
    let body = work.add_body(BodyKind::Solid, work.body(outer).name().clone());
    let shell = work.add_shell(body);
    for layer in [outer, inner] {
        let faces: Vec<_> = work.body(layer).faces().map(|f| f.id()).collect();
        for f in faces {
            work.move_face(f, shell);
        }
        work.remove_body(layer);
    }
    let mut links = BTreeMap::new();
    for side in &sides {
        let v = side.from;
        let start = centres.vertices[&v];
        let (curve, length) = line_between(work.vertex(start).point(), work.vertex(v).point())?;
        let link = work.add_edge(curve, 0.0, length, Some(start), Some(v), None, None);
        links.insert(v, link);
    }
    for side in &sides {
        let boundary = side.bounded(&work, &centres, &links)?;
        let edge = work.edge(side.original);
        let side_name = named(ThickenCell::Side {
            edge: Some(edge.id()),
            name: edge.name(),
        });
        work.add_face(
            shell,
            side.plane.clone(),
            Facing::Outward,
            side_name,
            None,
            vec![boundary],
        );
    }
    seams.extend(links.into_values());
    seams.extend(centres.boundary.values().copied());
    seams.extend(sides.iter().map(|side| side.original));
    work.regroup_shells(body);
    if !work.check_topology(CheckScope::Operation).is_empty() || work.body(body).crossing_faces().is_some() {
        return None;
    }
    *world = work;
    Some(Thickened { body, edges: seams })
}
