//! Naming at the end of a feature: the feature layer puts the names in order. It handles only the objects the feature
//! created, changed or removed, so its cost does not depend on the size of the bodies.
//!
//! 1. **Changes:** the world is compared with the world of the input, arena by arena ([`Arena::diff`]), in
//!    O(changes), because unchanged subtrees of the arenas are shared and skipped.
//! 2. **Faces:** among the new and changed faces, the names more than one living face carries are distinguished.
//! 3. **Edges:** new edges without a name get [`Name::edge`] from the names of their faces after step 2; groups of
//!    same-named edges are distinguished.
//! 4. **Vertices:** likewise with [`Name::vertex`] from the faces and, at the boundary of a sheet, the boundary edges
//!    after step 3.
//! 5. **Bodies:** every body carries its name from its creation; a body that arises from a body of the input keeps
//!    its name, pieces first carry the name of the whole. Groups are distinguished, and the order of the bodies is
//!    updated.
//! 6. **Index and uniqueness:** the index is updated for the changed objects, and the uniqueness of their names is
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
//! bounding box in the coordinate system of the location, lexicographically by min and max, compared exactly). Members whose boxes agree within the linear
//! resolution are marked ambiguous: nothing tells them apart reliably, so references to them are not allowed.
//!
//! Why neighbourhood before location: it belongs to what the feature creates and does not depend on dimensions; a
//! piece keeps its key as long as it borders the same objects, wherever it moves. Why bounding boxes and not the
//! parameter space: there pieces on periodic surfaces and opposite pieces fall together.

use std::collections::BTreeSet;
use std::sync::Arc;

use pm_arena::{Arena, ArenaChange, Id};
use pm_errors::{Bug, BugKind};
use pm_naming::{Evidence, FIRST_NUMBER, Key, Link, LinkKind, NO_RANK, Name, SplitGroup};
use pm_numerics::{Box3, LINEAR_RESOLUTION};
use pm_topology::{BodyId, EdgeId, FaceId, VertexId, World};
use pm_trace::{Module, Span, Trace};

use crate::index::IndexEntry;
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
    /// The steps of the module in their order. Returns the living bodies the feature created or changed, ascending
    /// by ID, for the check of the result.
    ///
    /// An edge or vertex without a name, or two objects with the same name, are bugs: [`BugKind::Unnamed`] and
    /// [`BugKind::DuplicateName`].
    ///
    /// # Cost
    /// O(changes · log), plus per group of same-named objects their neighbourhoods and boxes.
    pub fn finish(ctx: &mut Regeneration<'_>) -> Vec<BodyId> {
        Trace::span(Span::Naming, Module::Features, || finish(ctx))
    }

    /// Distinguishes a group of same-named objects and returns their new names, in the order of `members`.
    /// `kept[i]`: `members[i]` is an original that keeps its name (a newcomer beside an original); it enters the keys
    /// of the others but gets no link itself, its entry in the result is `base`.
    ///
    /// # Preconditions
    /// At least two members, all bodies, faces, edges or vertices of one kind living in the state of `ctx`, all named
    /// `base`; `kept` has the length of `members`.
    ///
    /// # Cost
    /// The neighbourhood and the box of every member, O(members²) comparisons of evidence.
    pub fn distinguish(ctx: &Regeneration<'_>, base: &Name, members: &[Located], kept: &[bool]) -> Vec<Name> {
        assert!(members.len() >= 2, "a group has at least two members");
        assert_eq!(members.len(), kept.len(), "kept has one entry per member");
        let state = ctx.state();
        let around: Vec<Vec<Name>> = members.iter().map(|&m| Namer::around_of(state, m)).collect();
        let common: Vec<Name> = around[0]
            .iter()
            .filter(|n| around[1..].iter().all(|a| a.contains(n)))
            .cloned()
            .collect();
        let evidence: Vec<Evidence> = around
            .iter()
            .map(|a| {
                Evidence::around(
                    a.iter()
                        .filter(|n| !common.contains(n) && !n.is_ambiguous())
                        .cloned()
                        .collect(),
                )
            })
            .collect();
        let frame = state.frame_of(base);
        let boxes: Vec<Box3> = members
            .iter()
            .map(|&m| state.box_of(m, &frame).expect("objects of the topology have a box"))
            .collect();
        let keys: Vec<Key> = (0..members.len())
            .map(|i| {
                let mut same: Vec<usize> = (0..members.len()).filter(|&j| evidence[j] == evidence[i]).collect();
                if same.len() == 1 {
                    return Key {
                        evidence: evidence[i].clone(),
                        rank: NO_RANK,
                        ambiguous: false,
                    };
                }
                same.sort_by(|&a, &b| lexicographic(&boxes[a], &boxes[b]));
                let position = same.iter().position(|&j| j == i).expect("a member is in its own group");
                let rank = FIRST_NUMBER + u32::try_from(position).expect("a group has fewer than u32::MAX members");
                let ambiguous = same.iter().any(|&j| j != i && coincide(&boxes[i], &boxes[j]));
                Key {
                    evidence: evidence[i].clone(),
                    rank,
                    ambiguous,
                }
            })
            .collect();
        let group = Arc::new(SplitGroup {
            keys: keys.clone(),
            boxes,
        });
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
                        Link {
                            kind,
                            feature: ctx.feature().clone(),
                            key,
                            group: Some(group.clone()),
                        },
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
                let own: Vec<FaceId> = edge.lanes().map(|l| l.face().id()).collect();
                let mut names = Vec::new();
                for vertex in [edge.start(), edge.end()].into_iter().flatten() {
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

/// The lexicographic order of two boxes by (min.x, min.y, min.z, max.x, max.y, max.z), compared exactly.
fn lexicographic(a: &Box3, b: &Box3) -> std::cmp::Ordering {
    let key = |b: &Box3| [b.min.x, b.min.y, b.min.z, b.max.x, b.max.y, b.max.z];
    let (ka, kb) = (key(a), key(b));
    ka.iter()
        .zip(&kb)
        .map(|(x, y)| x.total_cmp(y))
        .find(|o| o.is_ne())
        .unwrap_or(std::cmp::Ordering::Equal)
}

/// True if all six numbers of the boxes agree within the linear resolution: geometrically the same box.
fn coincide(a: &Box3, b: &Box3) -> bool {
    let close = |x: f64, y: f64| (x - y).abs() <= LINEAR_RESOLUTION;
    close(a.min.x, b.min.x)
        && close(a.min.y, b.min.y)
        && close(a.min.z, b.min.z)
        && close(a.max.x, b.max.x)
        && close(a.max.y, b.max.y)
        && close(a.max.z, b.max.z)
}

/// The steps of the module.
fn finish(ctx: &mut Regeneration<'_>) -> Vec<BodyId> {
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

    let world = ctx.state().world();
    let mut changed: BTreeSet<BodyId> = BTreeSet::new();
    for &f in faces.added.iter().chain(&faces.changed) {
        changed.insert(world.face(f).body().id());
    }
    for &e in edges.added.iter().chain(&edges.changed) {
        changed.extend(world.edge(e).lanes().map(|l| l.face().body().id()));
    }
    changed.extend(bodies.added.iter().chain(&bodies.changed).copied());
    changed.into_iter().collect()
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
/// names are computed for every group first and written afterwards.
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
    let mut updates: Vec<(Option<Name>, Option<Name>, IndexEntry)> = Vec::new();
    updates.extend(
        removed
            .into_iter()
            .map(|o| (Some(named(input, o)), None, index_entry(o))),
    );
    updates.extend(added.into_iter().map(|o| (None, Some(named(world, o)), index_entry(o))));
    for o in changed {
        let (old, new) = (named(input, o), named(world, o));
        if old != new {
            updates.push((Some(old), Some(new), index_entry(o)));
        }
    }
    let index = ctx.state_mut().index_mut();
    for (old, new, entry) in updates {
        if let Some(old) = old {
            index.remove(&old, entry);
        }
        if let Some(new) = new {
            index.insert(&new, entry);
        }
    }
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

/// The entry of a face, edge or vertex in the index.
fn index_entry(object: Located) -> IndexEntry {
    match object {
        Located::Face(f) => IndexEntry::Face(f),
        Located::Edge(e) => IndexEntry::Edge(e),
        Located::Vertex(v) => IndexEntry::Vertex(v),
        other => panic!("only faces, edges and vertices are in the index, got {other:?}"),
    }
}

/// Raises [`BugKind::DuplicateName`] if another object of the index carries the name of one of `touched`.
fn check_unique_in_index(state: &State, touched: &[Located]) {
    for &t in touched {
        let name = state.name_of(t);
        let same = state
            .index()
            .under(&name.root())
            .iter()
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
