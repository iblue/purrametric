//! The limiting skin of a sheet of walls joined by rounds of a common radius.
//!
//! The offset by the radius toward the centres sends a spherical patch to its centre, a cylindrical band to
//! its axis and each planar wall to its parallel plane. The two contacts of a band give the same oriented
//! boundary there, traversed in opposite directions. A circular section on the rim has one image Point and
//! sweeps a sector. On curved walls the offset contacts share part of a spine. A skew section of the
//! band sweeps a ruled side up to the uncovered portion. Beyond the common radius the surviving sheet
//! bounds the rest of the thickness.

use std::collections::{BTreeMap, BTreeSet};

use pm_face_algorithms::prelude::*;
use pm_geometric_algorithms::prelude::*;
use pm_geometry::{Curve, CurveEval, Frame, Line, Plane, Surface};
use pm_naming::Name;
use pm_numerics::{
    Box3, BoxTree, Comparison, DisjointSets, LINEAR_RESOLUTION, Vec3, classify, compare_with_tolerance,
    floored_tolerance, part_bounds,
};
use pm_oriented_geometry::prelude::*;
use pm_topology::{
    BodyId, BodyKind, CheckScope, Direction, EdgeId, FaceId, FaceRef, Facing, LaneRef, LaneSpec, LoopSpec, VertexId,
    World,
};

use super::{Link, ThickenCell, ThickenError, Thickened, between, pieces_of};
use crate::planar::PolygonEdges;
use crate::ruled::{ImagePlaces, Run, SideFace, SideImage, on_side};
use crate::{EdgePieces, OperationsWorld, SkinCell, SkinError};

/// The sheet of the centres. Each rim Vertex maps to one Vertex. Each noncollapsed rim Edge maps
/// to one Edge in the same boundary traversal. Collapsed circular sections have no image Edge.
/// Established by [`Centres::build`] or [`Centres::knitted`] from matching contacts.
struct Centres {
    body: BodyId,
    vertices: BTreeMap<VertexId, VertexId>,
    boundary: BTreeMap<EdgeId, EdgeId>,
}

/// Whether `face` is a rolling band whose offset by `radius` towards the centres shrinks to its spine: a round with a
/// ball of that radius, facing away from the centres.
///
/// # Cost
/// O(1).
fn vanishes(face: FaceRef<'_>, radius: f64) -> bool {
    matches!(face.surface(), Surface::Blend(_))
        && face.facing() == Facing::Outward
        && face
            .surface()
            .tube_radius()
            .is_some_and(|r| compare_with_tolerance(r, radius, LINEAR_RESOLUTION) == Comparison::Within)
}

/// Number of equal parts of a section of a band at whose bounds [`is_about`] asks for its centre. The section turns by
/// less than half a turn, over which the way of the centre along the spine, where it has one, bends once.
const SECTION_PARTS: usize = 4;

/// Whether every place of the edge of `lane` has its centre, by `radius` against the normal, in `centre` within the
/// tolerance of the edge: the edge is a section of a band square to its spine, and its image is that point. Between two
/// ends with one centre a skew section runs along the spine and back.
///
/// # Cost
/// [`SECTION_PARTS`] + 1 normals.
fn is_about(lane: LaneRef<'_>, centre: Vec3, radius: f64) -> bool {
    let edge = lane.edge();
    let tol = floored_tolerance(edge.largest_tolerance());
    part_bounds(edge.t0(), edge.t1(), SECTION_PARTS)
        .all(|t| (edge.curve().eval(t) - lane.normal(t) * radius).coincides(centre, tol))
}

impl Centres {
    /// At the ball radius the two contacts of a rolling band project to the
    /// same spine. Their ranges can be staggered. Knit the offset walls along
    /// the common range and match the exposed parts to the ends of the band.
    ///
    /// The caller discards the trial World on failure.
    ///
    /// # Cost
    /// One offset per wall group and a Knit of their rims. For n Edges,
    /// O(n log n) indexing and one Curve intersection per candidate pair.
    fn knitted(world: &mut World, sheet: BodyId, radius: f64) -> Option<Self> {
        let input = world.body(sheet);
        let mut walls = Vec::new();
        let mut pairs = Vec::new();
        for face in input.faces() {
            if !vanishes(face, radius) {
                walls.push(face.id());
                continue;
            }
            // The bands that go on from this one along the same spine are no walls beside it.
            let mut contacts = face
                .lanes()
                .filter_map(|lane| lane.partner().map(|partner| partner.face()))
                .filter(|&beside| !vanishes(beside, radius))
                .map(|beside| beside.id());
            let pair = [contacts.next()?, contacts.next()?];
            if contacts.next().is_some() || pair[0] == pair[1] {
                return None;
            }
            pairs.push(pair);
        }
        let name = input.name().clone();
        if pairs.is_empty() || walls.is_empty() {
            return None;
        }
        let skins = world
            .offset_faces(&walls, -radius, |cell| match cell {
                SkinCell::Face(_, name) => name.clone(),
                _ => name.clone(),
            })
            .ok()?;
        let ids: Vec<_> = skins.iter().map(|s| s.body).collect();
        if ids.len() < 2 {
            return None;
        }
        let images: BTreeMap<_, _> = skins.iter().flat_map(|s| s.faces.iter().copied()).collect();
        if images.len() != walls.len() {
            return None;
        }
        for pair in &mut pairs {
            for id in pair.iter_mut() {
                *id = *images.get(id)?;
            }
            pair.sort();
        }
        pairs.sort();
        let joined = crate::knit::assemble_rims(world, &ids).ok()?;
        let mut found = Vec::new();
        for &id in &joined.joined {
            let mut faces = world.edge(id).faces();
            let mut pair = [faces.next()?.id(), faces.next()?.id()];
            pair.sort();
            found.push(pair);
        }
        found.sort();
        if pairs != found {
            return None;
        }
        Self::matched(world, sheet, joined.body, radius)
    }

    /// Match each original rim Edge to a unique oriented Edge between
    /// the images of its Vertices, including the uncovered spine portions.
    fn matched(world: &World, sheet: BodyId, body: BodyId, radius: f64) -> Option<Self> {
        let candidates: Vec<_> = world.body(body).edges().filter(|e| e.lanes().count() == 1).collect();
        let points: Vec<_> = candidates
            .iter()
            .flat_map(|e| e.vertices().map(|v| v.id()))
            .collect::<BTreeSet<_>>()
            .into_iter()
            .map(|v| world.vertex(v))
            .collect();
        let index = BoxTree::new(
            points
                .iter()
                .map(|v| Box3::from_point(v.point()).expanded(floored_tolerance(v.tolerance())))
                .collect(),
        );
        let mut vertices = BTreeMap::new();
        let mut boundary = BTreeMap::new();
        let mut used = BTreeSet::new();
        for edge in world.body(sheet).edges().filter(|e| e.lanes().count() == 1) {
            let lane = edge.lanes().next()?;
            for (v, t) in [(edge.start()?, edge.t0()), (edge.end()?, edge.t1())] {
                let target = v.point() - lane.normal(t) * radius;
                let tol = floored_tolerance(edge.largest_tolerance());
                let mut close = index
                    .query(&Box3::from_point(target).expanded(tol))
                    .into_iter()
                    .map(|i| points[i])
                    .filter(|p| p.point().coincides(target, tol + p.tolerance()));
                let new = close.next()?.id();
                if close.next().is_some() || vertices.insert(v.id(), new).is_some_and(|old| old != new) {
                    return None;
                }
            }
            let start = vertices[&lane.start_vertex()?.id()];
            let end = vertices[&lane.end_vertex()?.id()];
            if start == end {
                // The section of a band that ends square to its spine: its side is a sector about the centre.
                if !vanishes(lane.face(), radius) || !is_about(lane, world.vertex(start).point(), radius) {
                    return None;
                }
                continue;
            }
            let mut matching = world
                .vertex(start)
                .edges()
                .filter(|e| e.lanes().count() == 1)
                .filter(|e| {
                    let l = e.lanes().next().expect("boundary lane");
                    l.start_vertex().is_some_and(|v| v.id() == start) && l.end_vertex().is_some_and(|v| v.id() == end)
                });
            let id = matching.next()?.id();
            if matching.next().is_some() || !used.insert(id) {
                return None;
            }
            boundary.insert(edge.id(), id);
        }
        (!boundary.is_empty() && boundary.len() == candidates.len()).then_some(Centres {
            body,
            vertices,
            boundary,
        })
    }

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

    /// The side over the section `edge` of a band about its centre `centre`: the sector in the plane through the centre
    /// and the two ends of the section, in which the lines that bound it lie. None if they are parallel.
    ///
    /// # Preconditions
    /// The section turns by less than half a turn, as that of a round between two walls does.
    ///
    /// # Cost
    /// O(1).
    fn sector(world: &World, edge: EdgeId, centre: VertexId) -> Option<Side> {
        let edge = world.edge(edge);
        let lane = edge.lanes().next()?;
        let [from, to] = [lane.start_vertex()?, lane.end_vertex()?];
        let centre = world.vertex(centre).point();
        let [first, last] = [from, to].map(|v| v.point() - centre);
        let frame = Frame::new(centre, last.cross(first).normalized()?, first)?;
        Some(Side {
            original: edge.id(),
            from: from.id(),
            to: to.id(),
            direction: lane.direction(),
            plane: Surface::Plane(Plane::new(frame)),
        })
    }

    /// The loop of the side between the original Edge and its image at the centres, with the lines `links` from the
    /// centres to the Vertices of the rim. Of the Edges in `divided` it runs over the pieces. None where one of them lies
    /// farther than its tolerance from the plane of the side.
    ///
    /// # Cost
    /// Per Edge its curve in the plane: a closed form, or a fit for a section of a band without one.
    fn bounded(
        &self,
        world: &World,
        centres: &Centres,
        links: &BTreeMap<VertexId, EdgeId>,
        divided: &[EdgePieces],
    ) -> Option<LoopSpec> {
        let mut lanes = Vec::new();
        let mut add = |edge, direction| {
            let mut pieces = pieces_of(divided, edge);
            if direction == Direction::Against {
                pieces.reverse();
            }
            for edge in pieces {
                let e = world.edge(edge);
                let (pcurve, off) = on_side(&self.plane, e.curve(), (e.t0(), e.t1()), false).or_else(|| {
                    // A section of a band has no closed form in the plane, or lies in it only within its tolerance.
                    let (feet, _) = e.curve().pcurve_on(&self.plane, e.t0(), e.t1(), false).ok()?;
                    let off = e.curve().deviation_on_surface(&self.plane, &feet, e.t0(), e.t1());
                    Some((feet, off))
                })?;
                if classify(off, floored_tolerance(e.tolerance())) == Comparison::Greater {
                    return None;
                }
                lanes.push(LaneSpec {
                    edge,
                    direction,
                    pcurve,
                });
            }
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
/// The sheet is internal to the combined wall. At zero distance the sheet itself is the exposed boundary. Adds the
/// new Edges of the wall to `seams` and the Edges of the sheet it divided to `divided`.
///
/// # Errors
/// Those of [`between`], in the IDs of the sheet given.
fn exposed(
    world: &mut World,
    sheet: BodyId,
    distance: f64,
    outer: bool,
    name: &impl Fn(ThickenCell<'_>) -> Name,
    seams: &mut Vec<EdgeId>,
    divided: &mut Vec<EdgePieces>,
) -> Result<BodyId, ThickenError> {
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
        return Ok(sheet);
    }
    let (front, behind) = if outer { (distance, 0.0) } else { (0.0, distance) };
    let more = between(world, sheet, front, behind, name)?;
    seams.extend(more.solid.edges);
    divided.extend(more.divided);
    for f in source {
        world.remove_face(f);
    }
    Ok(more.solid.body)
}

/// Continue a wall past a common radius. Nothing is published unless the two exposed skins and all sides
/// form a closed oriented solid. A failure leaves the input in place. None where the sheet has no such centres or the
/// solid does not close.
///
/// # Errors
/// [`SkinError::OverlapsAtRim`] of the wall on the other side of the sheet, and that of the wall beyond the centres, at
/// the Vertex of the boundary whose image at the centres it names.
pub(super) fn through(
    world: &mut World,
    sheet: BodyId,
    front: f64,
    behind: f64,
    face: FaceId,
    name: &impl Fn(ThickenCell<'_>) -> Name,
) -> Option<Result<Thickened, ThickenError>> {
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
    let curved = matches!(face.surface(), Surface::Blend(_));
    let centres = if curved {
        Centres::knitted(&mut work, sheet, radius)?
    } else {
        Centres::build(&mut work, sheet, radius)?
    };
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
    let mut ruled = Vec::new();
    let mut sides = Vec::new();
    if curved {
        for (&old, &new) in &centres.boundary {
            let (original, inner) = (work.edge(old), work.edge(new));
            let lane = original.lanes().next()?;
            // A portion of a spine has the parameter of the contact it comes from, and may run against the rim edge.
            let at_centre = |t: f64| original.curve().eval(t) - lane.normal(t) * radius;
            let images = [
                SideImage::keeping(original.curve(), (original.t0(), original.t1())),
                SideImage {
                    curve: inner.curve(),
                    range: (inner.t0(), inner.t1()),
                    places: ImagePlaces::Own {
                        reversed: centres.vertices[&original.start()?.id()] != inner.start()?.id(),
                        at: &at_centre,
                    },
                },
            ];
            let side = SideFace::plan(lane, images, |v, _| {
                let [low, high] = [centres.vertices[&v], v].map(|v| {
                    let vertex = work.vertex(v);
                    (vertex.point(), vertex.tolerance())
                });
                Some(vec![Run::straight(Link::Line(v, [0, 0]), low, high)?])
            })
            .ok()?;
            ruled.push((lane.start_vertex()?.id(), side));
        }
        for edge in work.body(sheet).edges().filter(|e| e.lanes().count() == 1) {
            if !centres.boundary.contains_key(&edge.id()) {
                sides.push(Side::sector(&work, edge.id(), centres.vertices[&edge.start()?.id()])?);
            }
        }
    } else {
        for edge in work.body(sheet).edges().filter(|e| e.lanes().count() == 1) {
            sides.push(Side::at(&work, edge.id())?);
        }
    }
    let (mut seams, mut divided) = (Vec::new(), Vec::new());
    let outer = match exposed(&mut work, sheet, outside, true, &named, &mut seams, &mut divided) {
        Ok(outer) => outer,
        Err(error @ ThickenError::Skin(SkinError::OverlapsAtRim(_))) => return Some(Err(error)),
        Err(_) => return None,
    };
    let beyond = inside - radius;
    let inner = match exposed(&mut work, centres.body, beyond, false, &named, &mut seams, &mut divided) {
        Ok(inner) => inner,
        Err(ThickenError::Skin(SkinError::OverlapsAtRim(at))) => {
            let (&vertex, _) = centres.vertices.iter().find(|&(_, &centre)| centre == at)?;
            return Some(Err(ThickenError::Skin(SkinError::OverlapsAtRim(vertex))));
        }
        Err(_) => return None,
    };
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
    for v in sides
        .iter()
        .map(|s| s.from)
        .chain(ruled.iter().map(|(start, _)| *start))
    {
        let start = centres.vertices[&v];
        let (line, length) = Line::from_to(work.vertex(start).point(), work.vertex(v).point())?;
        let link = work.add_edge(Curve::Line(line), 0.0, length, Some(start), Some(v), None, None);
        links.insert(v, link);
    }
    for side in &sides {
        let boundary = side.bounded(&work, &centres, &links, &divided)?;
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
    for (_, side) in ruled {
        let edges = [side.edge, centres.boundary[&side.edge]].map(|edge| pieces_of(&divided, edge));
        let name = named(ThickenCell::Side {
            edge: Some(side.edge),
            name: work.edge(side.edge).name(),
        });
        seams.extend(pieces_of(&divided, side.edge));
        side.build(
            &mut work,
            shell,
            name,
            edges.each_ref().map(Vec::as_slice),
            |_, link| match link {
                Link::Line(vertex, _) => links[&vertex],
                Link::Skin(..) | Link::Flap(..) => {
                    unreachable!("a side up to the centres is closed by a line at each vertex")
                }
            },
        );
    }
    seams.extend(links.into_values());
    let along_rim = centres
        .boundary
        .values()
        .copied()
        .chain(sides.iter().map(|side| side.original));
    seams.extend(along_rim.flat_map(|edge| pieces_of(&divided, edge)));
    work.regroup_shells(body);
    if !work.check_topology(CheckScope::Operation).is_empty() || work.body(body).crossing_faces().is_some() {
        return None;
    }
    *world = work;
    Some(Ok(Thickened { body, edges: seams }))
}
