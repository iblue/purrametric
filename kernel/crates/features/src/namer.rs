//! Naming at the end of a feature: the feature layer puts the names in order, and with them the direction of the edges
//! that carry a name the input had. It handles only the objects the feature created, changed or removed, so its cost
//! does not depend on the size of the bodies.
//!
//! 1. **Changes:** the world is compared with the world of the input, arena by arena ([`Arena::diff`]), in
//!    O(changes), because unchanged subtrees of the arenas are shared and skipped.
//! 2. **Faces:** among the new and changed faces, the names more than one living face carries are distinguished.
//! 3. **Edges:** new edges without a name get [`Name::edge`] from the names of their faces after step 2; groups of
//!    same-named edges are distinguished.
//! 4. **Directions:** a new edge with the name of an edge of the input is that edge built anew, e.g. between faces that
//!    moved, and later features read which way it runs: the two widths of a chamfer lie on its left and on its right.
//!    So it keeps the face on its left, whatever direction the operation built its curve in: an edge that has that face
//!    on its right now is turned around ([`World::reverse_edge`]).
//! 5. **Vertices:** likewise with [`Name::vertex`] from the faces and, at the boundary of a sheet, the boundary edges
//!    after step 3.
//! 6. **Bodies:** every body carries its name from its creation; a body that arises from a body of the input keeps
//!    its name, pieces first carry the name of the whole. Groups are distinguished, and the order of the bodies is
//!    updated.
//! 7. **Index and uniqueness:** the index is updated for the changed objects, and the uniqueness of their names is
//!    checked. A duplicate name or an unnamed edge or vertex is a bug.
//!
//! The order is fixed so that distinguished faces enter the names of new edges, and those the names of vertices.
//! E.g. a torus groove splits the planar top of a part into an inner and an outer piece; the two circles in which it
//! meets them are named after different pieces.
//!
//! # Distinguishing same-named objects
//!
//! A group is all living objects of one kind with the same name `base`. Every member gets a link with the feature, a
//! key and a common split group. The link is `Piece` if the input had an object named `base` (the object was split;
//! every piece gets a link, also the one that kept the ID of the original, otherwise a reference to the undivided
//! original would silently hit one piece), otherwise `Twin`. If an object named `base` lives on unchanged and the
//! feature creates another of that name, the old one keeps its name, and only the new ones get `Twin` links, whose
//! keys are computed together with the old one so that they differ from it.
//!
//! The key arises in two stages: the **neighbourhood** (the names around every member as they are at the start of the
//! step, without what all members share, without ambiguous names, the smallest
//! [`pm_naming::NAME_AROUND_LIMIT`]), and where it does not tell members apart, the **location** (the rank by the
//! bounding box in the coordinate system of the location, lexicographically by min and max, numbers within the slack
//! of a box counting as the same place, see [`SplitGroup::ranked`]). For members that remain ambiguous on
//! different Bodies, the Faces of those Bodies can distinguish them. Members that still have no reliable
//! distinction cannot be referenced.
//!
//! A piece keeps its key as long as it borders the same objects, wherever it moves: the neighbourhood does not depend
//! on dimensions. The location is ranked by bounding boxes in space, where pieces on periodic surfaces and opposite
//! pieces stay apart.

use std::sync::Arc;

use pm_arena::{Arena, ArenaChange, Id};
use pm_errors::{Bug, BugKind};
use pm_naming::{Evidence, Link, LinkKind, Name, SplitGroup};
use pm_numerics::Box3;
use pm_topology::{BodyId, EdgeId, EdgeRef, FaceId, LaneRef, VertexId, World};
use pm_trace::{Module, Span, Trace};

use crate::index::{IndexChange, IndexEntry};
use crate::reference::Located;
use crate::regeneration::Regeneration;
use crate::state::State;

/// The changes of one arena between the input and the state.
struct Changes<I> {
    added: Vec<I>,
    changed: Vec<I>,
    removed: Vec<I>,
}

impl<I: Id + Ord> Changes<I> {
    fn of<T: PartialEq>(new: &Arena<I, T>, old: &Arena<I, T>) -> Changes<I> {
        let mut changes = Changes {
            added: Vec::new(),
            changed: Vec::new(),
            removed: Vec::new(),
        };
        for change in new.diff(old) {
            match change {
                ArenaChange::Added(id) => changes.added.push(id),
                ArenaChange::Changed(id) => changes.changed.push(id),
                ArenaChange::Removed(id) => changes.removed.push(id),
            }
        }
        changes
    }

    /// The added and changed objects, ascending by ID.
    fn touched(&self, locate: impl Fn(I) -> Located) -> Vec<Located> {
        let mut touched: Vec<Located> = self.added.iter().chain(&self.changed).map(|&i| locate(i)).collect();
        touched.sort();
        touched
    }
}

/// Naming at the end of a feature (see the module).
pub enum Namer {}

impl Namer {
    /// The steps of the module in their order.
    ///
    /// An edge or vertex without a name, or two objects with the same name, are bugs: [`BugKind::Unnamed`] and
    /// [`BugKind::DuplicateName`].
    ///
    /// # Cost
    /// O(changes · log), plus per group of same-named objects their neighbourhoods and boxes.
    pub fn finish(ctx: &mut Regeneration<'_>) {
        Trace::span(Span::Naming, Module::Features, || finish(ctx))
    }

    /// The reliable names present in some but not all neighbourhoods.
    ///
    /// # Preconditions
    /// Each neighbourhood is sorted and free of duplicates. The group has at least two members.
    fn evidence(around: &[Vec<Name>]) -> Vec<Evidence> {
        let common: Vec<Name> = around[0]
            .iter()
            .filter(|n| around[1..].iter().all(|a| a.binary_search(n).is_ok()))
            .cloned()
            .collect();
        around
            .iter()
            .map(|a| {
                Evidence::around(
                    a.iter()
                        .filter(|n| common.binary_search(n).is_err() && !n.is_ambiguous())
                        .cloned()
                        .collect(),
                )
            })
            .collect()
    }

    /// Resolve coincident members on different Bodies by their Bodies' other Faces. A Body's own
    /// name can depend on the names being assigned. Its current Face names are available together
    /// at the start of this step. Keep every key that already distinguished its member.
    ///
    /// # Cost
    /// O(m) for m members when all keys are reliable. Otherwise collect the Face neighbourhoods
    /// of the owning Bodies and rank the group once more.
    fn with_body_context(state: &State, members: &[Located], local: SplitGroup) -> SplitGroup {
        if local.keys().iter().all(|key| !key.ambiguous) {
            return local;
        }
        let world = state.world();
        let mut bodies = Vec::with_capacity(members.len());
        for &member in members {
            let face = match member {
                Located::Face(id) => Some(world.face(id)),
                Located::Edge(id) => world.edge(id).faces().next(),
                Located::Vertex(id) => world.vertex(id).faces().next(),
                _ => None,
            };
            let Some(face) = face else {
                return local;
            };
            bodies.push(face.body().id());
        }
        if bodies.iter().all(|b| *b == bodies[0]) {
            return local;
        }
        let around: Vec<_> = bodies
            .into_iter()
            .map(|b| Self::around_of(state, Located::Body(b)))
            .collect();
        let mut evidence = Self::evidence(&around);
        for (key, value) in local.keys().iter().zip(&mut evidence) {
            if !key.ambiguous {
                value.clone_from(&key.evidence);
            }
        }
        let candidate = SplitGroup::ranked(evidence, local.boxes().to_vec());
        let mut improved = false;
        for (before, after) in local.keys().iter().zip(candidate.keys()) {
            if !before.ambiguous && before != after {
                return local;
            }
            improved |= before.ambiguous && !after.ambiguous;
        }
        if improved { candidate } else { local }
    }

    /// Distinguishes a group of same-named objects and returns their new names, in the order of `members`.
    /// `kept[i]`: `members[i]` is an original that keeps its name (a newcomer beside an original); it enters the keys
    /// of the others but gets no link itself, its entry in the result is `base`. The links name the feature as its
    /// creator acts ([`crate::Creator::acting`]): in a copy of a seed feature, the copy.
    ///
    /// # Preconditions
    /// At least two members, all bodies, faces, edges or vertices of one kind living in the state of `ctx`, all named
    /// `base`; `kept` has the length of `members`.
    ///
    /// # Cost
    /// The neighbourhood and the box of every member, O(members²) comparisons of evidence.
    /// For an unresolved group across Bodies, an additional scan of the Faces of the World per
    /// member and O(members · F log F) time and O(members · F) space for up to F Faces per Body.
    pub fn distinguish(ctx: &Regeneration<'_>, base: &Name, members: &[Located], kept: &[bool]) -> Vec<Name> {
        assert!(members.len() >= 2, "a group has at least two members");
        assert_eq!(members.len(), kept.len(), "kept has one entry per member");
        let state = ctx.state();
        let around: Vec<Vec<Name>> = members.iter().map(|&m| Namer::around_of(state, m)).collect();
        let evidence = Self::evidence(&around);
        let frame = state.frame_of(base);
        let boxes: Vec<Box3> = members
            .iter()
            .map(|&m| state.box_of(m, &frame).expect("objects of the topology have a box"))
            .collect();
        let local = SplitGroup::ranked(evidence, boxes);
        let group = Arc::new(Self::with_body_context(state, members, local));
        let keys = group.keys().to_vec();
        let existed = ctx.input().locate(base).is_some_and(|l| l.kind() == members[0].kind());
        let kind = if !kept.iter().any(|&k| k) && existed {
            LinkKind::Piece
        } else {
            LinkKind::Twin
        };
        keys.into_iter()
            .zip(kept)
            .map(|(key, &kept)| {
                if kept {
                    base.clone()
                } else {
                    Name::linked(
                        base.clone(),
                        Link::new(kind, ctx.creator().acting(), key, Some(group.clone())),
                    )
                }
            })
            .collect()
    }

    /// The names around an object, sorted, without duplicates:
    ///
    /// | Kind | Around |
    /// |---|---|
    /// | face | the faces beyond its edges |
    /// | edge | the faces at its vertices, without its own faces; empty for a ring edge |
    /// | vertex | its edges |
    /// | body | its faces |
    ///
    /// # Preconditions
    /// `member` is a living body, face, edge or vertex of `state`; the edges of a vertex have names.
    ///
    /// # Cost
    /// O(lanes of the face), O(lanes at the vertices of the edge), O(edges of the vertex), or O(faces of the world)
    /// for a body.
    pub fn around_of(state: &State, member: Located) -> Vec<Name> {
        let world = state.world();
        let mut names: Vec<Name> = match member {
            Located::Face(f) => world
                .face(f)
                .lanes()
                .filter_map(|lane| lane.partner())
                .map(|p| p.face())
                .filter(|face| face.id() != f)
                .map(|face| face.name().clone())
                .collect(),
            Located::Edge(e) => {
                let edge = world.edge(e);
                let own: Vec<FaceId> = edge.faces().map(|f| f.id()).collect();
                let mut names = Vec::new();
                for vertex in edge.vertices() {
                    for other in vertex.edges() {
                        for lane in other.lanes() {
                            let face = lane.face();
                            if !own.contains(&face.id()) {
                                names.push(face.name().clone());
                            }
                        }
                    }
                }
                names
            }
            Located::Vertex(v) => world
                .vertex(v)
                .edges()
                .map(|e| e.name().expect("edges are named before vertices").clone())
                .collect(),
            Located::Body(b) => world.body(b).faces().map(|f| f.name().clone()).collect(),
            other => panic!("only bodies, faces, edges and vertices are distinguished, got {other:?}"),
        };
        names.sort();
        names.dedup();
        names
    }
}

/// The steps of the module.
fn finish(ctx: &mut Regeneration<'_>) {
    let (input, state) = (ctx.input().world(), ctx.state().world());
    let faces = Changes::of(state.faces(), input.faces());
    let edges = Changes::of(state.edges(), input.edges());
    let vertices = Changes::of(state.vertices(), input.vertices());
    let bodies = Changes::of(state.bodies(), input.bodies());

    let touched_faces = faces.touched(Located::Face);
    rename_groups(ctx, &touched_faces);

    for &e in &edges.added {
        let edge = ctx.state().world().edge(e);
        if edge.name().is_none() {
            let name = Name::edge(edge.lanes().map(|l| l.face().name().clone()).collect());
            ctx.state_mut().world_mut().edge_mut(e).set_name(name);
        }
    }
    let touched_edges = edges.touched(Located::Edge);
    check_named(ctx.state(), &touched_edges);
    rename_groups(ctx, &touched_edges);
    keep_directions(ctx, &edges.added);

    for &v in &vertices.added {
        let world = ctx.state().world();
        if world.vertex(v).name().is_none() {
            let name = vertex_name(world, v);
            ctx.state_mut().world_mut().vertex_mut(v).set_name(name);
        }
    }
    let touched_vertices = vertices.touched(Located::Vertex);
    check_named(ctx.state(), &touched_vertices);
    rename_groups(ctx, &touched_vertices);

    let touched_bodies = bodies.touched(Located::Body);
    let groups = body_groups(ctx);
    rename_groups(ctx, &touched_bodies);
    let order = groups
        .into_iter()
        .flat_map(|mut group| {
            group.sort_by(|&a, &b| {
                ctx.state()
                    .world()
                    .body(a)
                    .name()
                    .cmp(ctx.state().world().body(b).name())
            });
            group
        })
        .collect();
    ctx.state_mut().set_bodies(order);

    update_index(ctx, &faces, &edges, &vertices);
    for touched in [&touched_faces, &touched_edges, &touched_vertices] {
        check_unique_in_index(ctx.state(), touched);
    }
    check_unique_bodies(ctx.state(), &touched_bodies);
}

/// Turns around every edge of `added`, the edges the feature created, that is an edge of the input built anew and has
/// come to run the other way ([`runs_back`]).
///
/// # Cost
/// That of [`runs_back`] per edge, and of [`World::reverse_edge`] per edge turned around.
fn keep_directions(ctx: &mut Regeneration<'_>, added: &[EdgeId]) {
    let turned: Vec<EdgeId> = added
        .iter()
        .copied()
        .filter(|&e| runs_back(ctx.input(), ctx.state().world().edge(e)))
        .collect();
    for edge in turned {
        ctx.state_mut().world_mut().reverse_edge(edge);
    }
}

/// Whether `edge` has the name of an edge of `input` and runs the other way: the face that edge had on its left lies on
/// the right of `edge`, or the other way round. A lane has its face on the left, seen from outside, so the lanes of the
/// two edges in the face of one name tell it by their directions, wherever the face has moved. A face tells nothing
/// that lies on both sides of one of the two edges, nor one that was turned over where it lies, as the outside of a tool
/// becomes the wall of a pocket: it has exchanged the sides of all its edges.
///
/// # Preconditions
/// The edge has a name.
///
/// # Cost
/// One lookup in the index of `input`; for an edge found there up to four comparisons of the names of faces.
fn runs_back(input: &State, edge: EdgeRef<'_>) -> bool {
    let name = edge.name().expect("an edge is named before its direction is compared");
    let same_name = input
        .index()
        .offered(name)
        .into_iter()
        .find_map(|entry| match entry.located() {
            Located::Edge(e) => Some(input.world().edge(e)).filter(|before| before.name() == Some(name)),
            _ => None,
        });
    let Some(before) = same_name else {
        return false;
    };
    let was = lanes_beside_one_side(before);
    lanes_beside_one_side(edge)
        .iter()
        .find_map(|lane| {
            let face = lane.face();
            let old = was.iter().find(|old| old.face().name() == face.name())?;
            let turned_over = old.face().facing() != face.facing() && old.face().surface() == face.surface();
            (!turned_over).then(|| old.direction() != lane.direction())
        })
        .unwrap_or(false)
}

/// The lanes of `edge` in the faces that lie on one side of it alone: none where one face lies on both, as along a slit
/// or a meridian of a torus.
fn lanes_beside_one_side(edge: EdgeRef<'_>) -> Vec<LaneRef<'_>> {
    let lanes: Vec<LaneRef<'_>> = edge.lanes().collect();
    match lanes[..] {
        [a, b] if a.face().id() == b.face().id() => Vec::new(),
        _ => lanes,
    }
}

/// The name of a new vertex: the faces around it and the boundary edges (edges with one lane) at it.
fn vertex_name(world: &World, v: VertexId) -> Name {
    let mut around = Vec::new();
    for edge in world.vertex(v).edges() {
        around.extend(edge.lanes().map(|l| l.face().name().clone()));
        if edge.data().lane_count() == 1 {
            around.push(edge.name().expect("edges are named before vertices").clone());
        }
    }
    Name::vertex(around)
}

/// Raises [`BugKind::Unnamed`] for an edge or vertex among `touched` without a name.
fn check_named(state: &State, touched: &[Located]) {
    let world = state.world();
    for &t in touched {
        let (named, faces): (bool, Vec<Name>) = match t {
            Located::Edge(e) => {
                let edge = world.edge(e);
                (
                    edge.name().is_some(),
                    edge.lanes().map(|l| l.face().name().clone()).collect(),
                )
            }
            Located::Vertex(v) => {
                let vertex = world.vertex(v);
                let faces = vertex
                    .edges()
                    .flat_map(|e| e.lanes().map(|l| l.face().name().clone()).collect::<Vec<_>>())
                    .collect();
                (vertex.name().is_some(), faces)
            }
            _ => (true, Vec::new()),
        };
        if !named {
            Bug::raise(
                BugKind::Unnamed,
                Module::Features,
                faces,
                format!("{t:?} has no name at the end of the feature"),
            );
        }
    }
}

/// The current name of an object of the state, also for an edge or vertex during naming.
fn current_name(world: &World, object: Located) -> Option<Name> {
    match object {
        Located::Body(b) => Some(world.body(b).name().clone()),
        Located::Face(f) => Some(world.face(f).name().clone()),
        Located::Edge(e) => world.edge(e).name().cloned(),
        Located::Vertex(v) => world.vertex(v).name().cloned(),
        _ => None,
    }
}

/// True if the object still lives in the world.
fn alive(world: &World, object: Located) -> bool {
    match object {
        Located::Body(b) => world.bodies().try_get(b).is_some(),
        Located::Face(f) => world.faces().try_get(f).is_some(),
        Located::Edge(e) => world.edges().try_get(e).is_some(),
        Located::Vertex(v) => world.vertices().try_get(v).is_some(),
        _ => false,
    }
}

/// Distinguishes every group of same-named objects among `touched` (all of one kind, ascending), together with the
/// unchanged living objects of that name. All neighbourhoods are taken as they are at the start of the step: the new
/// names are computed for every group first and written afterwards. The context notes that there was a group
/// ([`Regeneration::note_told_apart`]).
fn rename_groups(ctx: &mut Regeneration<'_>, touched: &[Located]) {
    let Some(&first) = touched.first() else {
        return;
    };
    let kind = first.kind();
    let world = ctx.state().world();
    let mut named: Vec<(Name, Located)> = touched
        .iter()
        .map(|&t| {
            let name = current_name(world, t).expect("touched objects are named before they are distinguished");
            (name, t)
        })
        .collect();
    named.sort_by(|a, b| a.0.cmp(&b.0).then(a.1.cmp(&b.1)));
    let mut groups: Vec<(Name, Vec<Located>)> = Vec::new();
    for (name, t) in named {
        match groups.last_mut() {
            Some((last, members)) if *last == name => members.push(t),
            _ => groups.push((name, vec![t])),
        }
    }
    let mut renames: Vec<(Located, Name)> = Vec::new();
    for (base, mut members) in groups {
        let input = ctx.input();
        let unchanged: Vec<Located> = match first {
            Located::Body(_) => input.bodies().iter().map(|&b| Located::Body(b)).collect(),
            _ => input.index().candidates(&base, kind),
        }
        .into_iter()
        .filter(|&o| {
            touched.binary_search(&o).is_err()
                && alive(world, o)
                && current_name(input.world(), o) == Some(base.clone())
        })
        .collect();
        if members.len() + unchanged.len() < 2 {
            continue;
        }
        let mut kept = vec![false; members.len()];
        kept.extend(std::iter::repeat_n(true, unchanged.len()));
        members.extend(unchanged);
        let names = Namer::distinguish(ctx, &base, &members, &kept);
        renames.extend(
            members
                .into_iter()
                .zip(names)
                .zip(kept)
                .filter(|(_, k)| !k)
                .map(|(r, _)| r),
        );
    }
    if !renames.is_empty() {
        ctx.note_told_apart();
    }
    let world = ctx.state_mut().world_mut();
    for (object, name) in renames {
        match object {
            Located::Body(b) => world.body_mut(b).set_name(name),
            Located::Face(f) => world.face_mut(f).set_name(name),
            Located::Edge(e) => world.edge_mut(e).set_name(name),
            Located::Vertex(v) => world.vertex_mut(v).set_name(name),
            other => panic!("only objects of the topology are renamed, got {other:?}"),
        }
    }
}

/// The living bodies grouped for their order, before the bodies are distinguished: per body of the input (in its
/// order) the living bodies with its name (itself or its pieces), then the bodies with new names.
///
/// # Cost
/// O(bodies²) comparisons of names; a state has few bodies.
fn body_groups(ctx: &Regeneration<'_>) -> Vec<Vec<BodyId>> {
    let (input, world) = (ctx.input(), ctx.state().world());
    let mut living: Vec<BodyId> = world.bodies().iter().map(|(b, _)| b).collect();
    let mut groups = Vec::new();
    for &b in input.bodies() {
        let name = input.world().body(b).name();
        let (group, rest): (Vec<BodyId>, Vec<BodyId>) = living.into_iter().partition(|&l| world.body(l).name() == name);
        living = rest;
        if !group.is_empty() {
            groups.push(group);
        }
    }
    groups.push(living);
    groups
}

/// Updates the index for the faces, edges and vertices the feature created, changed or removed: a removed object
/// leaves under its old name, a new one enters under its name, a changed one moves if its name changed.
fn update_index(
    ctx: &mut Regeneration<'_>,
    faces: &Changes<FaceId>,
    edges: &Changes<EdgeId>,
    vertices: &Changes<VertexId>,
) {
    let added = located(&faces.added, &edges.added, &vertices.added);
    let changed = located(&faces.changed, &edges.changed, &vertices.changed);
    let removed = located(&faces.removed, &edges.removed, &vertices.removed);
    let named = |w: &World, o: Located| current_name(w, o).expect("every face, edge and vertex is named now");
    let (input, world) = (ctx.input().world(), ctx.state().world());
    let mut changes: Vec<IndexChange> = Vec::new();
    changes.extend(removed.into_iter().map(|o| IndexChange {
        entry: IndexEntry::of(o),
        before: Some(named(input, o)),
        after: None,
    }));
    changes.extend(added.into_iter().map(|o| IndexChange {
        entry: IndexEntry::of(o),
        before: None,
        after: Some(named(world, o)),
    }));
    for o in changed {
        let (old, new) = (named(input, o), named(world, o));
        if old != new {
            changes.push(IndexChange {
                entry: IndexEntry::of(o),
                before: Some(old),
                after: Some(new),
            });
        }
    }
    ctx.state_mut().index_mut().update(&changes);
}

/// Faces, edges and vertices as located objects, in this order.
fn located(faces: &[FaceId], edges: &[EdgeId], vertices: &[VertexId]) -> Vec<Located> {
    faces
        .iter()
        .map(|&f| Located::Face(f))
        .chain(edges.iter().map(|&e| Located::Edge(e)))
        .chain(vertices.iter().map(|&v| Located::Vertex(v)))
        .collect()
}

/// Raises [`BugKind::DuplicateName`] if another object of the index carries the name of one of `touched`.
fn check_unique_in_index(state: &State, touched: &[Located]) {
    for &t in touched {
        let name = state.name_of(t);
        let same = state
            .index()
            .offered(&name)
            .into_iter()
            .filter(|e| state.name_of(e.located()) == name)
            .count();
        if same > 1 {
            duplicate(name);
        }
    }
}

/// Raises [`BugKind::DuplicateName`] if another living body carries the name of one of `touched`.
fn check_unique_bodies(state: &State, touched: &[Located]) {
    for &t in touched {
        let name = state.name_of(t);
        if state
            .bodies()
            .iter()
            .filter(|&&b| *state.world().body(b).name() == name)
            .count()
            > 1
        {
            duplicate(name);
        }
    }
}

#[cold]
fn duplicate(name: Name) -> ! {
    let detail = format!("two objects of the state are named {}", name.to_text());
    Bug::raise(BugKind::DuplicateName, Module::Features, vec![name], detail)
}

#[cfg(test)]
mod tests {
    use std::collections::BTreeMap;

    use pm_face_algorithms::prelude::*;
    use pm_geometric_algorithms::prelude::*;
    use pm_geometry::{Curve, Line, Surface, SurfaceEval};
    use pm_naming::{FIRST_NUMBER, Token};
    use pm_numerics::Vec3;
    use pm_oriented_geometry::prelude::*;
    use pm_topology::{Direction, LaneSpec};

    use super::*;
    use crate::move_face_tests::{edit_faces, face_facing, move_faces, rounded_block};
    use crate::planar_tests::last;
    use crate::tests::block;
    use crate::tool_tests::reference;
    use crate::{
        BasePlane, Coordinate, DraftFeature, ExtendEnd, ExtendShape, ExtendSurfaceFeature, FaceMotion, Feature, Part,
        PlaneChoice, extend_tests,
    };

    /// Per edge of `state` by its name the face on its left, seen from outside; none where it has none there, as an edge
    /// of the rim of a sheet that has its face on the right.
    fn on_the_left(state: &State) -> BTreeMap<Name, Option<Name>> {
        let world = state.world();
        let left = |edge: EdgeRef<'_>| {
            let lane = edge.lanes().find(|lane| lane.direction() == Direction::Along)?;
            Some(lane.face().name().clone())
        };
        let edges = world.edges().iter().map(|(id, _)| world.edge(id));
        edges
            .map(|edge| (edge.name().expect("named").clone(), left(edge)))
            .collect()
    }

    /// Asserts that the edges of the last state of `part` with a name that `before` has are all new and have the face
    /// on their left that they had there; their number.
    fn assert_built_anew_with_the_face_on_the_left(before: &State, part: &Part) -> usize {
        let after = last(part);
        let (was, is) = (on_the_left(before), on_the_left(after));
        let kept: Vec<&Name> = is.keys().filter(|name| was.contains_key(name)).collect();
        for &name in &kept {
            assert_eq!(is[name], was[name], "the left of {}", name.to_text());
            let edges = [before, after].map(|state| state.locate(name));
            assert_ne!(edges[0], edges[1], "{} is built anew", name.to_text());
        }
        kept.len()
    }

    #[test]
    fn an_edge_built_anew_has_the_face_on_its_left_that_it_had() {
        // Every side of the block 20 × 10 × 5 in turn moved out and in, its top tilted about each of its axes, and its
        // four sides drafted: every edge between them is another curve then, cut where the faces lie now, and the
        // direction of a cut is that of its construction. The twelve edges keep their names.
        for side in [Vec3::X, -Vec3::X, Vec3::Y, -Vec3::Y, Vec3::Z, -Vec3::Z] {
            for (distance, flip) in [(2.0, false), (1.0, true)] {
                let mut part = block().part;
                let before = last(&part).clone();
                let face = face_facing(&before, 0, side);
                move_faces(&mut part, &[face], distance, flip).expect("the block moves its face");
                assert_eq!(assert_built_anew_with_the_face_on_the_left(&before, &part), 12);
            }
        }
        for axis in [Coordinate::X, Coordinate::Y] {
            let mut part = block().part;
            let before = last(&part).clone();
            let top = face_facing(&before, 0, Vec3::Z);
            let tilt = FaceMotion {
                axis,
                angle: 0.1,
                ..FaceMotion::NEUTRAL
            };
            edit_faces(&mut part, &[top], 0.0, tilt).expect("the top tilts");
            assert_eq!(assert_built_anew_with_the_face_on_the_left(&before, &part), 12);
        }
        let mut part = block().part;
        let before = last(&part).clone();
        let sides = [Vec3::X, -Vec3::X, Vec3::Y, -Vec3::Y];
        let sides = sides.map(|normal| reference(&part, &face_facing(&before, 0, normal)));
        let name = part.new_feature_name(Token::Draft);
        let top = PlaneChoice::Base(BasePlane::Top);
        let at = part.insert(Feature::Draft(DraftFeature::new(
            name,
            top,
            sides.to_vec(),
            0.1,
            false,
            false,
        )));
        part.regenerate(at).expect("the sides are drafted");
        assert_eq!(assert_built_anew_with_the_face_on_the_left(&before, &part), 12);
    }

    #[test]
    fn the_edges_of_a_round_built_again_have_the_faces_on_their_left_that_they_had() {
        // The block with one vertical edge rounded, a side beside the round moved: the round is taken out and built
        // again on the edge the moved side has with its neighbour. Three edges more than the block.
        let (mut part, _, _, side, _) = rounded_block();
        let before = last(&part).clone();
        move_faces(&mut part, &[side], 1.0, false).expect("the round follows");
        assert_eq!(assert_built_anew_with_the_face_on_the_left(&before, &part), 15);
    }

    #[test]
    fn an_extended_edge_has_the_face_on_the_side_it_had() {
        // The top of a wall 30 wide and 10 high moved by 5, and its foot: a rim has its one face on its left or on its
        // right.
        for z in [10.0, 0.0] {
            let mut part = extend_tests::sheet_over(&[(-15.0, 0.0), (15.0, 0.0)], 10.0);
            let before = last(&part).clone();
            let edges = extend_tests::edges_where(&before, |edge| extend_tests::at_height(edge, z));
            let edge = reference(&part, &edges[0]);
            let name = part.new_feature_name(Token::ExtendSurface);
            let feature =
                ExtendSurfaceFeature::new(name, vec![edge], ExtendShape::SameSurface, ExtendEnd::Distance(5.0));
            let at = part.insert(Feature::ExtendSurface(feature));
            part.regenerate(at).expect("the wall goes on");
            let (was, is) = (on_the_left(&before), on_the_left(last(&part)));
            assert_eq!(was, is, "the edge at the height {z}");
        }
    }

    #[test]
    fn a_face_turned_over_or_on_both_sides_of_an_edge_does_not_tell_its_direction() {
        // The block with a slit in its top, from a corner to a point inside.
        let mut before = last(&block().part).clone();
        let world = before.world_mut();
        let top = world
            .faces()
            .iter()
            .map(|(id, _)| id)
            .find(|&id| world.face(id).normal(world.face(id).inner_point()).z > 0.5)
            .expect("the top");
        let lane = world.face(top).lanes().next().expect("a lane");
        let (lane, corner) = (lane.id(), lane.start_vertex().expect("a corner"));
        let inner = world.face(top).inner_point();
        let (corner, from) = (corner.id(), corner.point());
        let to = world.face(top).surface().eval(inner.x, inner.y);
        let line = Curve::Line(Line::new(from, (to - from).normalized().expect("apart")));
        let Surface::Plane(plane) = world.face(top).surface() else {
            panic!("the top is flat");
        };
        let (pcurve, _) = line.on_plane(plane, 0.0, to.dist(from));
        let named = |n| Name::numbered(None, Token::Side, n);
        let inside = world.add_vertex(to, None, Some(named(FIRST_NUMBER)));
        let name = named(FIRST_NUMBER + 1);
        let slit = world.add_edge(
            line,
            0.0,
            to.dist(from),
            Some(corner),
            Some(inside),
            None,
            Some(name.clone()),
        );
        let path = LaneSpec {
            edge: slit,
            direction: Direction::Along,
            pcurve,
        };
        world.insert_slit(top, lane, vec![path]);
        before.index_mut().insert(&name, IndexEntry::of(Located::Edge(slit)));

        // Turned around, every edge but the slit tells it. Turned over, the solid still has the same edges.
        let edges: Vec<EdgeId> = before.world().edges().iter().map(|(id, _)| id).collect();
        for turned_over in [false, true] {
            for &edge in &edges {
                let mut after = before.clone();
                if turned_over {
                    let shell = after
                        .world()
                        .body(after.bodies()[0])
                        .outer_shell()
                        .expect("a shell")
                        .id();
                    after.world_mut().reverse_shell(shell);
                }
                assert!(!runs_back(&before, after.world().edge(edge)), "as it was");
                after.world_mut().reverse_edge(edge);
                let told = runs_back(&before, after.world().edge(edge));
                assert_eq!(
                    told,
                    !turned_over && edge != slit,
                    "{edge:?}, turned over: {turned_over}"
                );
            }
        }
    }
}
