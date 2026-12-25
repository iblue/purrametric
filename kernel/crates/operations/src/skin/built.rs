//! The body of a plan ([`built`]): its faces, edges and vertices on their new geometry, faces that are one made one,
//! and vertices that carry no shape gone.

use pm_analysis::prelude::*;
use pm_geometry::PCurve;
use pm_naming::Name;
use pm_numerics::{DisjointSets, compare_exact, floored_tolerance, larger_tolerance};
use pm_topology::{
    BlendEdge, BlendSide, BodyKind, Direction, EdgeId, FaceId, FaceRef, LaneId, LaneSpec, LoopId, LoopSpec, VertexId,
    VertexRef, World,
};
use pm_trace::{Module, Span, Trace};
use std::cmp::Ordering;
use std::collections::{BTreeMap, BTreeSet};

use super::edge::new_direction;
use super::kind::FACES_OF_A_JOIN;
use super::lanes::lane_end;
use super::plan::{EdgePlan, Hang, Image, Plan, VertexPlan};
use super::shells::changed_faces;
use super::step::StepEdge;
use super::{Skin, SkinCell};

/// Builds the body of `plan`, of the kind `kind`: a new body with the topology of the faces the plan was made for, on
/// its geometry. A face that vanishes in the plan ([`super::gap`]) has no image, nor have the edges of a disk; the
/// vertices it draws together have the points of their node, and the two edges of a face of two edges (a band, a lens)
/// are one edge, on which the lane of the face across the edge of the higher ID runs against that of the face across
/// the other; a vertex of a lens that carries no shape then goes ([`merged_at`]). A loop of a face all of whose lanes
/// lie on edges of a gap, the inner face of an annulus, is replaced by the new edges of its node that bound the face,
/// each running against its lane in the face across it. A blend keeps its record where the image carries its section
/// ([`FacePlan::blend`](super::plan::FacePlan::blend)), with the names of the images of the supports and the sides of
/// the contacts that remain.
///
/// # Preconditions
/// The world is the one the plan was made in, unchanged in those faces since; a solid is built of all faces of a
/// solid.
///
/// # Cost
/// O(objects of the faces).
pub(crate) fn built(world: &mut World, plan: &Plan, kind: BodyKind, name: impl Fn(SkinCell<'_>) -> Name) -> Skin {
    Trace::span(Span::SkinBuild, Module::Operations, || {
        let changed = changed_faces(world, plan);
        // Everything is known: the body is built.
        let body = world.add_body(kind, name(SkinCell::Body));
        let shell = world.add_shell(body);
        let mut vertices = Vec::with_capacity(plan.vertices.len());
        let mut vertex_of: BTreeMap<(VertexId, usize), VertexId> = BTreeMap::new();
        for (id, vertex) in &plan.vertices {
            for (k, &(point, tol)) in vertex.points.iter().enumerate() {
                let new = world.add_vertex(point, Some(floored_tolerance(tol)), None);
                vertex_of.insert((*id, k), new);
                vertices.push((*id, new));
            }
        }
        let vertex_plans: BTreeMap<VertexId, &VertexPlan> = plan.vertices.iter().map(|(id, v)| (*id, v)).collect();
        // The new vertex at which the end `end` of the image `image` lies, at the node of the old vertex `old`.
        let at = |old: Option<VertexRef<'_>>, image: Image, end: usize| {
            old.map(|v| {
                let node = plan.gaps.node_of(v.id());
                vertex_of[&(node, vertex_plans[&node].on[&(image, end)].0)]
            })
        };
        let mut edges = Vec::with_capacity(plan.edges.len());
        let mut edge_of: BTreeMap<Image, EdgeId> = BTreeMap::new();
        // The images of edges that join the images of their two faces, as the edges joined them.
        let mut joins: BTreeSet<Image> = BTreeSet::new();
        let mut lane_plans: BTreeMap<LaneId, (&PCurve, &EdgePlan, Image)> = BTreeMap::new();
        for ((image, edge), &(lo, hi)) in plan.edges.iter().zip(&plan.ranges) {
            let old = world.edge(image.edge());
            // The image of a smooth edge joins the offsets of its two faces as they joined. An image of a step
            // borders the step face across a sharp edge, and the image of an edge with one face in the skin joins
            // nothing yet. The edge a face of two edges draws them into joins two faces that were no neighbours, where
            // they cut each other: it is sharp, and no side of a blend across it holds.
            let band = plan.gaps.drawn_into(image.edge()).is_some();
            let joined = matches!(image, Image::Of(_)) && edge.lanes.len() == FACES_OF_A_JOIN && !band;
            if joined {
                joins.insert(*image);
            }
            let smooth = old.is_smooth() && joined;
            let [start, end] = plan.gaps.ends(old);
            let (start, end) = (at(start, *image, 0), at(end, *image, 1));
            let (start, end) = if edge.reversed { (end, start) } else { (start, end) };
            let new = world.add_edge(edge.curve.clone(), lo, hi, start, end, Some(edge.tol), None);
            world.edge_mut(new).set_smooth(smooth);
            for (lane, pcurve) in &edge.lanes {
                lane_plans.insert(*lane, (pcurve, edge, *image));
            }
            edge_of.insert(*image, new);
            edges.push((image.edge(), new));
        }
        // The edges between the points of a vertex, and per lane into a vertex those after it in its face, in the order
        // of the loop: the edge, its direction there and its curve on the offset of the face.
        let mut corner_of: BTreeMap<(VertexId, usize), EdgeId> = BTreeMap::new();
        let mut after: BTreeMap<LaneId, Vec<(EdgeId, Direction, &PCurve)>> = BTreeMap::new();
        // Per old loop all of whose lanes lie on edges of a gap, the new edges of the loop that replaces it, likewise.
        let mut around: BTreeMap<LoopId, Vec<(EdgeId, Direction, &PCurve)>> = BTreeMap::new();
        for (id, vertex) in &plan.vertices {
            for (k, corner) in vertex.corners.iter().enumerate() {
                let (from, to) = (vertex_of[&(*id, corner.ends[0])], vertex_of[&(*id, corner.ends[1])]);
                let new = world.add_edge(
                    corner.curve.clone(),
                    corner.range.0,
                    corner.range.1,
                    Some(from),
                    Some(to),
                    Some(corner.tol),
                    None,
                );
                corner_of.insert((*id, k), new);
            }
            // The new edges of the vertex hung at `hang`, each with its curve on the offset of the face.
            let hung_at = |hang: Hang| -> Vec<(usize, &PCurve)> {
                vertex
                    .corners
                    .iter()
                    .enumerate()
                    .flat_map(|(k, corner)| corner.faces.iter().map(move |face| (k, face)))
                    .filter(|(_, (_, at, _))| *at == hang)
                    .map(|(k, (_, _, pcurve))| (k, pcurve))
                    .collect()
            };
            let hangs: BTreeSet<Hang> = vertex
                .corners
                .iter()
                .flat_map(|corner| corner.faces.iter().map(|(_, hang, _)| *hang))
                .collect();
            // Per new edge its direction in the loop of a face it hangs in after a lane.
            let mut directions: BTreeMap<usize, Direction> = BTreeMap::new();
            for &hang in &hangs {
                let Hang::After(lane) = hang else { continue };
                // From the end of the lane, each edge from where the one before it ended.
                let (_, _, image) = lane_plans[&lane];
                // The end of the new edge of the lane where the lane ends: the image is that of the plan.
                let (_, end) = lane_end(world.lane(lane), true, &BTreeSet::new(), &plan.gaps);
                let path = after.entry(lane).or_default();
                for (k, direction, pcurve) in vertex.path(vertex.on[&(image, end)].0, hung_at(hang)) {
                    directions.insert(k, direction);
                    path.push((corner_of[&(*id, k)], direction, pcurve));
                }
            }
            // A loop of new edges only: each runs against its run in the loop of the face across it, which hangs it
            // after a lane, and the others follow it.
            for &hang in &hangs {
                let Hang::Around(old) = hang else { continue };
                let rest = hung_at(hang);
                let (first, _) = rest[0];
                let across = *directions
                    .get(&first)
                    .expect("a new edge of an inner loop has a face with a corner across it");
                let ends = vertex.corners[first].ends;
                let start = if across == Direction::Along { ends[1] } else { ends[0] };
                let path = around.entry(old).or_default();
                for (k, direction, pcurve) in vertex.path(start, rest) {
                    path.push((corner_of[&(*id, k)], direction, pcurve));
                }
            }
        }
        // Per face its loops on the image and the side of a blend on each of their lanes.
        let mut loops_of: BTreeMap<FaceId, (Vec<LoopSpec>, Vec<Option<BlendSide>>)> = BTreeMap::new();
        for (id, face) in &plan.faces {
            let old = world.face(*id);
            // Only a Lane that still joins the Face to its support can carry a side of the blend.
            let mut sides: Vec<Option<BlendSide>> = Vec::new();
            let loops: Vec<LoopSpec> = plan
                .gaps
                .loops_of(old)
                .into_iter()
                .map(|lane_loop| {
                    let mut lanes = Vec::new();
                    // A loop all of whose lanes lie on edges of a gap is replaced by the new edges of its node.
                    for &(corner, direction, pcurve) in around.get(&lane_loop[0].r#loop().id()).into_iter().flatten() {
                        lanes.push(LaneSpec {
                            edge: corner,
                            direction,
                            pcurve: pcurve.clone(),
                        });
                        sides.push(None);
                    }
                    // An edge of a gap is drawn together: the lane before it is followed by the one after it. A ring
                    // drawn into another lies on the new edge of that one. A loop between a met pair is a loop per
                    // ring.
                    for lane in lane_loop
                        .into_iter()
                        .filter(|lane| !plan.gaps.holds_edge(lane.edge().id()))
                    {
                        let (pcurve, edge, image) = lane_plans[&lane.id()];
                        lanes.push(LaneSpec {
                            edge: edge_of[&image],
                            direction: new_direction(lane, image, edge),
                            pcurve: pcurve.clone(),
                        });
                        sides.push(lane.blend_side().filter(|_| joins.contains(&image)));
                        for &(corner, direction, pcurve) in after.get(&lane.id()).into_iter().flatten() {
                            lanes.push(LaneSpec {
                                edge: corner,
                                direction,
                                pcurve: pcurve.clone(),
                            });
                            sides.push(None);
                        }
                    }
                    LoopSpec {
                        lanes: crate::align::chained(world, &face.surface, face.facing, lanes),
                    }
                })
                // A loop of a ring that closes on the face is gone: the face covers the side beyond it.
                .filter(|spec| !spec.lanes.is_empty())
                .collect();
            // Faces made one over the band their open rings bound together are the face of the lowest ID among them,
            // with all their loops.
            let entry = loops_of.entry(plan.gaps.merged_into(*id).unwrap_or(*id)).or_default();
            entry.0.extend(loops);
            entry.1.extend(sides);
        }
        let mut made = Vec::with_capacity(plan.faces.len());
        let mut new_of: BTreeMap<FaceId, FaceId> = BTreeMap::new();
        let mut renamed: Vec<(Name, Name)> = Vec::with_capacity(plan.faces.len());
        for (id, face) in &plan.faces {
            let Some((loops, sides)) = loops_of.remove(id) else {
                continue;
            };
            let old = world.face(*id);
            let (facing, source) = (face.facing, old.name().clone());
            let blend = face.blend(old, &plan.gaps, |lane| {
                lane_plans
                    .get(&lane.id())
                    .is_some_and(|(_, edge, image)| edge.span.is_none() && joins.contains(image))
            });
            let new_name = name(SkinCell::Face(*id, &source));
            renamed.push((source, new_name.clone()));
            let new = world.add_face(shell, face.surface.clone(), facing, new_name, blend, loops);
            if world.face(new).blend().is_some() {
                world.face_mut(new).set_blend_sides(&sides);
            }
            new_of.insert(*id, new);
        }
        // A blend kept records the faces of its edge by the names they had.
        let kept: Vec<FaceId> = new_of.values().copied().collect();
        world.rename_blend_edges(&kept, BlendEdge::renaming(&renamed));
        for (id, _) in &plan.faces {
            let new = new_of[&plan.gaps.merged_into(*id).unwrap_or(*id)];
            made.push((*id, new));
        }
        let mut steps = Vec::with_capacity(plan.steps.len());
        for step in &plan.steps {
            let source = world.edge(step.edge).name().cloned();
            let loops: Vec<LoopSpec> = step
                .loops
                .iter()
                .map(|lanes| {
                    let lanes = lanes
                        .iter()
                        .map(|(edge, direction, pcurve)| LaneSpec {
                            edge: match edge {
                                StepEdge::Image(image) => edge_of[image],
                                StepEdge::Corner(vertex, k) => corner_of[&(*vertex, *k)],
                            },
                            direction: *direction,
                            pcurve: pcurve.clone(),
                        })
                        .collect();
                    LoopSpec {
                        lanes: crate::align::chained(world, &step.surface, step.facing, lanes),
                    }
                })
                .collect();
            let new = world.add_face(
                shell,
                step.surface.clone(),
                step.facing,
                name(SkinCell::Step(step.edge, source.as_ref())),
                None,
                loops,
            );
            steps.push((step.edge, new));
        }
        // A new vertex covers the ends of the curves of its edges and of their curves on the faces. Each of those lies
        // within the tolerance of its edge of the curve, whose end lies within the planned tolerance of the point: the
        // vertex takes the largest distance measured, which is at most their sum where the plan closes.
        let mut apart = None;
        for &(old, new) in &vertices {
            let vertex = world.vertex(new);
            let deviation = vertex.deviation();
            let bound = vertex.tolerance()
                + vertex
                    .edges()
                    .fold(0.0, |most, edge| larger_tolerance(most, edge.tolerance()));
            let closes = compare_exact(
                deviation,
                bound,
                "a measured deviation against the bound the tolerances of its objects give, as the full check compares",
            ) != Ordering::Greater;
            if closes {
                world.vertex_mut(new).raise_tol(deviation);
            } else {
                apart = apart.or(Some(old));
            }
        }
        world.regroup_shells(body);
        let mut skin = Skin {
            body,
            faces: made,
            steps,
            edges,
            vertices,
            points: vertex_of.into_iter().collect(),
            corners: corner_of.into_iter().collect(),
            changed,
            apart,
        };
        // The vertices of a lens drawn together to one edge, and the images of the vertices that split a run at a pole
        // only for the parameter plane: their two edges are one wherever the curves of their lanes can run through
        // them now. A vertex the solid keeps split elsewhere (at a control place of the course of a round) stays.
        let lenses = plan
            .edges
            .iter()
            .filter(|(image, _)| plan.gaps.drawn_into(image.edge()).is_some())
            .flat_map(|(image, _)| {
                world
                    .edge(edge_of[image])
                    .vertices()
                    .map(|v| v.id())
                    .collect::<Vec<_>>()
            });
        let at_poles = skin
            .vertices
            .iter()
            .filter(|&&(old, _)| {
                let old = world.vertex(old);
                old.carries_no_shape() && old.lies_on_a_pole()
            })
            .map(|&(_, new)| new);
        // The point of a gap around which two faces alone lie splits the one edge between them.
        let of_gaps = skin
            .vertices
            .iter()
            .filter(|&&(old, _)| plan.gaps.node(world, old).is_drawn())
            .map(|&(_, new)| new);
        let shapeless: BTreeSet<VertexId> = lenses.chain(at_poles).chain(of_gaps).collect();
        merged_at(world, &mut skin, &shapeless);
        made_one(world, &mut skin);
        skin
    })
}

/// Merges the faces of the new body of `skin` across its new edges between two points of a vertex that run between two
/// faces on one surface facing one side: two faces that are one face of the image, joined by the split of a vertex
/// along a curve on their surface ([`super::split`]), are one face, and that edge goes with the edges it split where
/// they run on through its ends ([`crate::merge::merge_faces_along`]). One face that lay around a node twice, joined to
/// itself so, has that edge in one loop on both sides: a slit, which goes ([`World::remove_slit`]), and with it the two
/// points where they carry no shape then ([`merged_at`]). The maps of `skin` name the face and the edges that are left,
/// and lose the edges between the two and the vertices that are gone.
///
/// # Cost
/// Per new edge between points of a vertex its two faces; per merge that of [`crate::merge::merge_faces_along`], per
/// slit O(length of its loop).
fn made_one(world: &mut World, skin: &mut Skin) {
    let slits: Vec<EdgeId> = skin
        .corners
        .iter()
        .map(|&(_, edge)| edge)
        .filter(|&edge| world.edge(edge).is_slit())
        .collect();
    if !slits.is_empty() {
        let ends: BTreeSet<VertexId> = slits
            .iter()
            .flat_map(|&edge| world.edge(edge).vertices().map(|v| v.id()).collect::<Vec<_>>())
            .collect();
        for &edge in &slits {
            world.remove_slit(edge);
        }
        skin.corners.retain(|(_, edge)| !slits.contains(edge));
        merged_at(world, skin, &ends);
    }
    let joining: Vec<EdgeId> = skin
        .corners
        .iter()
        .map(|&(_, edge)| edge)
        .filter(|&edge| {
            let faces: Vec<FaceRef<'_>> = world.edge(edge).lanes().map(|lane| lane.face()).collect();
            matches!(faces[..], [a, b] if a.id() != b.id() && a.surface() == b.surface() && a.facing() == b.facing())
        })
        .collect();
    if joining.is_empty() {
        return;
    }
    // The faces across those edges, as they become one, and the edges at their ends, which may run on through them.
    let faces: Vec<FaceId> = skin.faces.iter().map(|&(_, new)| new).collect();
    let index: BTreeMap<FaceId, usize> = faces.iter().enumerate().map(|(k, &f)| (f, k)).collect();
    let mut sets = DisjointSets::new(faces.len());
    for &edge in &joining {
        let lanes: Vec<FaceId> = world.edge(edge).lanes().map(|lane| lane.face().id()).collect();
        if let (Some(&a), Some(&b)) = (index.get(&lanes[0]), index.get(&lanes[1])) {
            sets.union(a, b);
        }
    }
    let around: BTreeMap<VertexId, Vec<EdgeId>> = joining
        .iter()
        .flat_map(|&edge| world.edge(edge).vertices())
        .map(|v| {
            let others = v.edges().map(|e| e.id()).filter(|e| !joining.contains(e));
            (v.id(), others.collect())
        })
        .collect();
    crate::merge::merge_faces_along(world, &joining);
    let mut left: Vec<FaceId> = faces.clone();
    for group in sets.groups() {
        if let Some(&kept) = group
            .iter()
            .map(|&k| &faces[k])
            .find(|&&f| world.faces().try_get(f).is_some())
        {
            for k in group {
                left[k] = kept;
            }
        }
    }
    for (_, new) in &mut skin.faces {
        *new = left[index[new]];
    }
    skin.corners.retain(|(_, edge)| !joining.contains(edge));
    // The edges at a vertex that is gone ran on through it and are one; a run through several such vertices is one
    // edge.
    let runs: Vec<&Vec<EdgeId>> = around
        .iter()
        .filter(|(vertex, _)| world.vertices().try_get(**vertex).is_none())
        .map(|(_, edges)| edges)
        .collect();
    let merged: Vec<EdgeId> = runs
        .iter()
        .copied()
        .flatten()
        .copied()
        .collect::<BTreeSet<_>>()
        .into_iter()
        .collect();
    let place: BTreeMap<EdgeId, usize> = merged.iter().enumerate().map(|(k, &e)| (e, k)).collect();
    let mut sets = DisjointSets::new(merged.len());
    for run in runs {
        for edge in run.iter().skip(1) {
            sets.union(place[&run[0]], place[edge]);
        }
    }
    let mut left_of: BTreeMap<EdgeId, EdgeId> = BTreeMap::new();
    for group in sets.groups_of(&merged) {
        if let Some(&kept) = group.iter().find(|&&e| world.edges().try_get(e).is_some()) {
            left_of.extend(group.iter().map(|&e| (e, kept)));
        }
    }
    let edges = skin.edges.iter_mut().map(|(_, new)| new);
    for edge in edges.chain(skin.corners.iter_mut().map(|(_, new)| new)) {
        *edge = left_of.get(edge).copied().unwrap_or(*edge);
    }
    skin.vertices
        .retain(|&(_, new)| world.vertices().try_get(new).is_some());
    skin.points.retain(|&(_, new)| world.vertices().try_get(new).is_some());
}

/// Merges the two edges at each vertex of `vertices` of the new body of `skin` where the vertex carries no shape: it
/// has no other edge, and both run on one curve between the same two faces ([`crate::merge::merge_edges_at`]), and
/// the curves of the lanes of the edge they become lie in the domains of their surfaces (not where the run passes a
/// pole). The vertices of a lens drawn together to one edge ([`super::gap`]) are such where no other edge met them: the
/// new edge and the edge between the same two faces beyond the lens are one. So is the image of a vertex that split a
/// run at a pole where the run passes the pole no longer. The maps of `skin` name the edge that is left for both, and
/// lose the vertices that are gone.
///
/// # Cost
/// Per vertex that of the merge: closed forms and a projection, and the loops of the lanes of the edges.
pub(super) fn merged_at(world: &mut World, skin: &mut Skin, vertices: &BTreeSet<VertexId>) {
    for &vertex in vertices {
        if world.vertices().try_get(vertex).is_none() {
            continue;
        }
        let at: Vec<EdgeId> = world.vertex(vertex).edges().map(|e| e.id()).collect();
        crate::merge::merge_edges_at(world, vertex);
        let left = at.iter().copied().find(|&e| world.edges().try_get(e).is_some());
        for edge in skin
            .edges
            .iter_mut()
            .map(|(_, new)| new)
            .chain(skin.corners.iter_mut().map(|(_, new)| new))
        {
            if world.edges().try_get(*edge).is_none()
                && let Some(left) = left
            {
                *edge = left;
            }
        }
    }
    skin.vertices
        .retain(|&(_, new)| world.vertices().try_get(new).is_some());
    skin.points.retain(|&(_, new)| world.vertices().try_get(new).is_some());
}
