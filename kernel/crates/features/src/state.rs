//! The state after a feature: the world with all bodies, their order, the index of names, the solved sketches, the
//! construction planes, the construction points and the construction curves.

use std::sync::Arc;

use pm_analysis::prelude::*;
use pm_cache::Cache;
use pm_geometry::{Curve, CurveEval, Frame};
use pm_naming::{EntityKind, Locator, Name};
use pm_numerics::{Box3, Transform, Vec3, equal_exact};
use pm_sketch::{Region, Sketch, SketchEdit, SketchError, SketchObject, SketchPiece};
use pm_topology::{BodyId, World};

use crate::error::{FeatureError, FeatureWarning};
use crate::index::NameIndex;
use crate::reference::Located;
use crate::thread::ThreadEntry;

/// A curve in space with the range of its parameter that is meant, from its start to its end.
pub(crate) type RangedCurve = (Curve, f64, f64);

/// A solved sketch in a state, with its regions and the pieces of its curves.
///
/// Invariant: `sketch` is solved and its name is `name`; `regions` are the regions of `sketch`, sorted by name;
/// `pieces`, once formed, are the pieces of the curves of `sketch` ([`Sketch::pieces`]), which lie in its coordinates
/// and so stay with a sketch moved to another frame. Established by [`SketchEntry::new`]; whoever changes the geometry
/// of `sketch` makes a new entry.
///
/// # Cost
/// The sketch and its regions; the pieces are formed on first use ([`SketchEntry::pieces`]), so that a regeneration
/// that takes no piece does not pay for a second arrangement of the curves.
#[derive(Clone, Debug)]
pub struct SketchEntry {
    /// The name of the sketch feature, e.g. Sketch 1.
    pub name: Name,
    /// The solved sketch, in the frame the feature placed it in.
    pub sketch: Sketch,
    /// The regions with their names.
    pub regions: Vec<Region>,
    /// The pieces of the curves, by entity and along it, or why they cannot be formed; formed on first use.
    pieces: Cache<Result<Vec<SketchPiece>, SketchError>>,
}

impl SketchEntry {
    /// The entry of the solved sketch `sketch` of the sketch feature `name` with its regions; its pieces are formed
    /// on first use.
    ///
    /// # Preconditions
    /// `sketch` is solved; `regions` are its regions, sorted by name.
    ///
    /// # Cost
    /// O(1) besides the moves.
    pub fn new(name: Name, sketch: Sketch, regions: Vec<Region>) -> SketchEntry {
        SketchEntry {
            name,
            sketch,
            regions,
            pieces: Cache::new(),
        }
    }

    /// The pieces of the curves of the sketch ([`Sketch::pieces`]), by entity and along it.
    ///
    /// # Errors
    /// The error of [`Sketch::pieces`]: the arrangement of the curves with the point entities cannot be formed.
    ///
    /// # Cost
    /// On the first call that of [`Sketch::pieces`], afterwards one atomic load (and a clone of the error).
    pub fn pieces(&self) -> Result<&[SketchPiece], SketchError> {
        match self.pieces.get_or_build(|| self.sketch.pieces()) {
            Ok(pieces) => Ok(pieces),
            Err(error) => Err(error.clone()),
        }
    }

    /// The piece `index` of [`SketchEntry::pieces`].
    ///
    /// # Preconditions
    /// The pieces are formed and `index` is below their number: the index comes from this entry (a
    /// [`Located::SketchPiece`] of its state).
    fn piece(&self, index: u32) -> &SketchPiece {
        let pieces = self
            .pieces
            .get()
            .and_then(|p| p.as_ref().ok())
            .expect("a located piece comes from the pieces formed in its entry");
        &pieces[index as usize]
    }
}

/// A construction plane in a state: a plane of its own with a name, on which sketches lie and from which further
/// planes are offset like from a base plane or a planar face.
///
/// Invariant: `frame` is the frame of a sketch on the plane by the rule of [`crate::ChosenPlane::frame`], its z axis
/// the normal of the plane; `parallel_to_z` is the decision that rule took for it. Established by the plane feature.
///
/// # Cost
/// A name, a frame and a flag, about 100 bytes, shared by the states after the feature.
#[derive(Clone, Debug, PartialEq)]
pub struct PlaneEntry {
    /// The name of the plane feature, e.g. Plane 1.
    pub name: Name,
    /// The frame of the plane: z its normal, the origin the projection of the origin of the world onto it.
    pub frame: Frame,
    /// Whether the normal counts as parallel to Z, as decided when the plane was made from its source.
    ///
    /// A sketch on the plane with `flip` needs the decision again: on a tilted plane the x axis turns with the normal
    /// (Z × (−n)), on one parallel to Z it does not; the frame alone does not tell which rule gave its x axis, since on
    /// a plane parallel to Z and on a tilted one whose horizontal direction is X (a normal in the plane of Y and Z)
    /// both give X. Taking it over keeps a sketch on a plane at offset 0 exactly where the same sketch on the source
    /// lies, flipped or not.
    pub parallel_to_z: bool,
}

/// A construction point in a state: a point of its own with a name, through which construction planes pass as through
/// a vertex.
///
/// Invariant: `position` is finite. Established by the point feature.
///
/// # Cost
/// A name and a point, about 40 bytes, shared by the states after the feature.
#[derive(Clone, Debug, PartialEq)]
pub struct PointEntry {
    /// The name of the point feature, e.g. ConstructionPoint 1.
    pub name: Name,
    /// Where it lies in the world.
    pub position: Vec3,
}

/// A construction curve in a state: a curve of its own with a name (a helix), which a sweep, a sketch and a pierce
/// point take as they take an edge.
///
/// Invariant: `curve` is defined over [`t0`, `t1`], t0 < t1, both finite, and open there: its ends differ. Established
/// by the feature that makes it.
///
/// # Cost
/// A name, a shared curve and its range, about 60 bytes, shared by the states after the feature.
#[derive(Clone, Debug, PartialEq)]
pub struct CurveEntry {
    /// The name of the feature, e.g. Helix 1.
    pub name: Name,
    /// The curve in space.
    pub curve: Curve,
    /// The start of its range.
    pub t0: f64,
    /// The end of its range.
    pub t1: f64,
}

/// The state after a feature: all bodies in one world (one family of IDs), their order as the user sees it, the
/// index of the names, the sketches solved so far, the construction planes and points, the cosmetic threads and the
/// patterns and
/// mirrors whose copies take the looks of their originals.
///
/// A body is a body as the user sees it and always one connected piece. Bodies may touch and overlap; the invariants
/// of the topology hold within a body. Solids and sheets stand in the same list. Bodies that arise from a body take
/// its place in the list, among each other in the order of their names; never by geometry (e.g. the centre of mass),
/// which would swap the order as soon as a parameter changes.
///
/// Invariants: `bodies` holds every body of `world` exactly once; `index` holds exactly the faces, edges and vertices
/// of `world` under the roots of their names; no two faces, edges, vertices or bodies carry the same name; every
/// sketch name occurs once in `sketches`, every plane name once in `planes`, every point name once in `points`, every
/// curve name once in `curves`, every creator at most once in `threads` and every feature at most once in
/// `propagating`, each in the order of their features. Established by [`State::empty`] and by the naming at the end of
/// every feature.
///
/// # Cost
/// The world (seven arenas, clone O(1)), 4 bytes per body, the index (clone O(1)), a pointer per sketch, per plane, per
/// point and per curve, per thread and a name per propagating feature. Cloning is O(bodies + sketches + planes +
/// points + curves + threads) pointers and IDs.
#[derive(Clone, Debug)]
pub struct State {
    world: World,
    bodies: Vec<BodyId>,
    index: NameIndex,
    sketches: Vec<Arc<SketchEntry>>,
    planes: Vec<Arc<PlaneEntry>>,
    points: Vec<Arc<PointEntry>>,
    curves: Vec<Arc<CurveEntry>>,
    threads: Vec<Arc<ThreadEntry>>,
    /// The patterns and mirrors so far whose copies take the looks of their originals, in the order of the features.
    propagating: Vec<Name>,
    /// What the feature that made this state said about it; nothing of the features before it.
    warnings: Vec<FeatureWarning>,
}

impl State {
    /// The empty state before the first feature, on a new family of IDs. Fills a gap: a part needs the input of its
    /// first feature.
    pub fn empty() -> State {
        State {
            world: World::new(),
            bodies: Vec::new(),
            index: NameIndex::new(),
            sketches: Vec::new(),
            planes: Vec::new(),
            points: Vec::new(),
            curves: Vec::new(),
            threads: Vec::new(),
            propagating: Vec::new(),
            warnings: Vec::new(),
        }
    }

    /// What the feature that made this state said about it.
    pub fn warnings(&self) -> &[FeatureWarning] {
        &self.warnings
    }

    /// Starts the warnings of a feature, with this state as its input.
    pub(crate) fn clear_warnings(&mut self) {
        self.warnings.clear();
    }

    /// Adds a warning of the feature that makes this state.
    pub(crate) fn warn(&mut self, warning: FeatureWarning) {
        self.warnings.push(warning);
    }

    /// The world with all bodies.
    pub fn world(&self) -> &World {
        &self.world
    }

    /// The world, to write into while a feature regenerates.
    pub(crate) fn world_mut(&mut self) -> &mut World {
        &mut self.world
    }

    /// The bodies, in the order the user sees them.
    pub fn bodies(&self) -> &[BodyId] {
        &self.bodies
    }

    /// Replaces the order of the bodies, after naming.
    pub(crate) fn set_bodies(&mut self, bodies: Vec<BodyId>) {
        self.bodies = bodies;
    }

    /// The index of the names of faces, edges and vertices.
    pub fn index(&self) -> &NameIndex {
        &self.index
    }

    /// The index, to update after naming.
    pub(crate) fn index_mut(&mut self) -> &mut NameIndex {
        &mut self.index
    }

    /// The sketches solved so far, in the order of their features.
    pub fn sketches(&self) -> impl Iterator<Item = &SketchEntry> + '_ {
        self.sketches.iter().map(|s| &**s)
    }

    /// The solved sketch with this name, if there is one.
    ///
    /// # Cost
    /// O(sketches).
    pub fn sketch(&self, name: &Name) -> Option<&SketchEntry> {
        self.sketches.iter().find(|s| s.name == *name).map(|s| &**s)
    }

    /// The sketch with this index.
    ///
    /// # Preconditions
    /// The index is below the number of sketches.
    pub fn sketch_at(&self, index: u32) -> &SketchEntry {
        &self.sketches[index as usize]
    }

    /// Appends a solved sketch.
    ///
    /// # Preconditions
    /// No sketch of the state has its name.
    pub(crate) fn push_sketch(&mut self, entry: SketchEntry) {
        assert!(
            self.sketch(&entry.name).is_none(),
            "the sketch {} is solved once per state",
            entry.name.to_text()
        );
        self.sketches.push(Arc::new(entry));
    }

    /// Moves the sketch named `name` by `motion`, a rigid motion or a reflection: its frame becomes the image of its
    /// frame, made right-handed again after a reflection ([`Frame::right_handed`]: the axes in the plane are the images,
    /// the normal the opposite of the image of the normal). The geometry in the plane of the sketch stays as it is, so
    /// everything the sketch places in space moves with it. Used for the copy of a feature of a pattern or a mirror.
    ///
    /// # Preconditions
    /// The state has a sketch named `name`.
    ///
    /// # Cost
    /// O(sketches) to find it and a clone of the sketch.
    pub(crate) fn move_sketch(&mut self, name: &Name, motion: &Transform) {
        let entry = self
            .sketches
            .iter_mut()
            .find(|s| s.name == *name)
            .unwrap_or_else(|| panic!("the sketch {} to move is in the state", name.to_text()));
        let frame = entry.sketch.frame().transformed(motion).right_handed();
        let moved = SketchEntry {
            sketch: entry.sketch.with_frame(frame),
            ..(**entry).clone()
        };
        *entry = Arc::new(moved);
    }

    /// Solves the sketch named `name` again with `edits` (e.g. a dimension with another value, for an instance of a
    /// pattern that varies it): the geometry derived from the model stays as it was derived, the regions are formed
    /// again; the pieces of its curves are formed again on first use.
    ///
    /// # Preconditions
    /// The state has a sketch named `name`.
    ///
    /// # Errors
    /// The error of the solve or of the regions.
    ///
    /// # Cost
    /// A solve of the sketch and its regions.
    pub(crate) fn solve_sketch_with(&mut self, name: &Name, edits: &[SketchEdit]) -> Result<(), SketchError> {
        let entry = self
            .sketches
            .iter_mut()
            .find(|s| s.name == *name)
            .unwrap_or_else(|| panic!("the sketch {} to solve is in the state", name.to_text()));
        let (sketch, _) = entry.sketch.edit(edits)?;
        let regions = sketch.regions()?;
        *entry = Arc::new(SketchEntry::new(name.clone(), sketch, regions));
        Ok(())
    }

    /// Takes the sketches of `names` over from `other` as they are there, e.g. a sketch moved for a copy back to its
    /// place.
    ///
    /// # Preconditions
    /// Both states have a sketch of every name of `names`.
    ///
    /// # Cost
    /// O(sketches) per name.
    pub(crate) fn restore_sketches(&mut self, other: &State, names: &[Name]) {
        for name in names {
            let original = other
                .sketches
                .iter()
                .find(|s| s.name == *name)
                .unwrap_or_else(|| panic!("the sketch {} to restore is in the other state", name.to_text()));
            let entry = self
                .sketches
                .iter_mut()
                .find(|s| s.name == *name)
                .unwrap_or_else(|| panic!("the sketch {} to restore is in the state", name.to_text()));
            *entry = Arc::clone(original);
        }
    }

    /// Whether the copies of the pattern or mirror `feature` take the looks of their originals (Propagate visual
    /// properties).
    ///
    /// # Cost
    /// O(such features).
    pub fn propagates(&self, feature: &Name) -> bool {
        self.propagating.contains(feature)
    }

    /// Notes that the copies of the pattern or mirror `feature` take the looks of their originals.
    pub(crate) fn propagate(&mut self, feature: Name) {
        if !self.propagates(&feature) {
            self.propagating.push(feature);
        }
    }

    /// The number of cosmetic threads.
    pub(crate) fn thread_count(&self) -> usize {
        self.threads.len()
    }

    /// Moves the cosmetic threads of the holes on `bodies` with them, after the bodies were moved by `motion` (a rigid
    /// motion or a reflection) keeping their names ([`ThreadEntry::moved_with`]).
    ///
    /// # Cost
    /// Per thread that of [`ThreadEntry::moved_with`]; an entry whose placements move is replaced.
    pub(crate) fn move_threads(&mut self, bodies: &[BodyId], motion: &Transform) {
        let moved: Vec<Option<ThreadEntry>> = self
            .threads
            .iter()
            .map(|entry| entry.moved_with(self, bodies, motion))
            .collect();
        for (slot, entry) in self.threads.iter_mut().zip(moved) {
            if let Some(entry) = entry {
                *slot = Arc::new(entry);
            }
        }
    }

    /// Drops the cosmetic threads after the first `count`, e.g. those a copy of a hole left.
    pub(crate) fn truncate_threads(&mut self, count: usize) {
        self.threads.truncate(count);
    }

    /// Puts `warnings` before the warnings of this state: those its feature gave before a part of it regenerated in
    /// a context of its own.
    pub(crate) fn prepend_warnings(&mut self, warnings: &[FeatureWarning]) {
        self.warnings.splice(0..0, warnings.iter().cloned());
    }

    /// The construction planes so far, in the order of their features.
    pub fn planes(&self) -> impl Iterator<Item = &PlaneEntry> + '_ {
        self.planes.iter().map(|p| &**p)
    }

    /// The construction plane with this name, if there is one.
    ///
    /// # Cost
    /// O(planes).
    pub fn plane(&self, name: &Name) -> Option<&PlaneEntry> {
        self.planes.iter().find(|p| p.name == *name).map(|p| &**p)
    }

    /// The construction plane with this index.
    ///
    /// # Preconditions
    /// The index is below the number of planes.
    pub fn plane_at(&self, index: u32) -> &PlaneEntry {
        &self.planes[index as usize]
    }

    /// Appends a construction plane.
    ///
    /// # Preconditions
    /// No plane of the state has its name.
    pub(crate) fn push_plane(&mut self, entry: PlaneEntry) {
        assert!(
            self.plane(&entry.name).is_none(),
            "the plane {} is made once per state",
            entry.name.to_text()
        );
        self.planes.push(Arc::new(entry));
    }

    /// The construction points so far, in the order of their features.
    pub fn points(&self) -> impl Iterator<Item = &PointEntry> + '_ {
        self.points.iter().map(|p| &**p)
    }

    /// The construction point with this index.
    ///
    /// # Preconditions
    /// The index is below the number of points.
    pub fn point_at(&self, index: u32) -> &PointEntry {
        &self.points[index as usize]
    }

    /// Appends a construction point.
    ///
    /// # Preconditions
    /// No point of the state has its name.
    pub(crate) fn push_point(&mut self, entry: PointEntry) {
        assert!(
            self.points.iter().all(|p| p.name != entry.name),
            "the point {} is made once per state",
            entry.name.to_text()
        );
        self.points.push(Arc::new(entry));
    }

    /// The construction curves so far, in the order of their features.
    pub fn curves(&self) -> impl Iterator<Item = &CurveEntry> + '_ {
        self.curves.iter().map(|c| &**c)
    }

    /// The construction curve with this index.
    ///
    /// # Preconditions
    /// The index is below the number of curves.
    pub fn curve_at(&self, index: u32) -> &CurveEntry {
        &self.curves[index as usize]
    }

    /// Appends a construction curve.
    ///
    /// # Preconditions
    /// No curve of the state has its name.
    pub(crate) fn push_curve(&mut self, entry: CurveEntry) {
        assert!(
            self.curves.iter().all(|c| c.name != entry.name),
            "the curve {} is made once per state",
            entry.name.to_text()
        );
        self.curves.push(Arc::new(entry));
    }

    /// The cosmetic threads so far, in the order of the features that made them.
    pub fn threads(&self) -> impl Iterator<Item = &ThreadEntry> + '_ {
        self.threads.iter().map(|t| &**t)
    }

    /// Appends a cosmetic thread.
    ///
    /// # Preconditions
    /// No thread of the state has its creator: a feature makes at most one thread, and each copy of it one.
    pub(crate) fn push_thread(&mut self, entry: ThreadEntry) {
        assert!(
            self.threads.iter().all(|t| t.creator != entry.creator),
            "the feature {} makes one thread per state and copy",
            entry.creator.owner().to_text()
        );
        self.threads.push(Arc::new(entry));
    }

    /// Every object of the kind `kind` that shares a root with `name`: faces, edges and vertices through the index,
    /// bodies by walking the few bodies, sketches, planes, points and curves by walking them, entities, points,
    /// regions and pieces by walking the sketches whose names occur in `name`. Sorted by [`Located`], without
    /// duplicates. The candidates of a piece are the pieces and the entities that are their own only piece: those cut
    /// into pieces where they have cuts ([`Sketch::is_cut_into_pieces`]) that have none; a sketch whose pieces cannot
    /// be formed offers none of either ([`State::piece_failure`] tells why). The candidates of a piece of an edge are,
    /// per edge that shares a root with `name`, its pieces ([`State::edge_pieces`]), or the edge itself where no sketch
    /// cuts it, its own only piece.
    ///
    /// # Cost
    /// One lookup per root for faces, edges and vertices; O(bodies) for bodies; O(sketches) for sketches; O(planes)
    /// for planes; O(points) for points; O(curves) for curves; O(objects of the named sketches) for the objects of
    /// sketches; for pieces also the forming of the pieces of the named sketches on first use
    /// ([`SketchEntry::pieces`]); for pieces of edges the lookup of the edges and their pieces.
    pub fn candidates(&self, name: &Name, kind: EntityKind) -> Vec<Located> {
        let roots = name.roots();
        let shares = |other: &Name| other.roots().iter().any(|r| roots.contains(r));
        match kind {
            EntityKind::Face | EntityKind::Edge | EntityKind::Vertex => self.index.candidates(name, kind),
            EntityKind::EdgePiece => {
                let mut found = Vec::new();
                for edge in self.index.candidates(name, EntityKind::Edge) {
                    let Located::Edge(e) = edge else {
                        unreachable!("the index lists edges under the kind of an edge")
                    };
                    match self.edge_pieces(e).len() {
                        0 => found.push(edge),
                        n => found.extend((0..n).map(|p| Located::EdgePiece(e, sketch_index(p)))),
                    }
                }
                found.sort();
                found
            }
            EntityKind::Body => self
                .bodies
                .iter()
                .filter(|&&b| shares(self.world.body(b).name()))
                .map(|&b| Located::Body(b))
                .collect(),
            EntityKind::Sketch => (0..self.sketches.len())
                .filter(|&s| shares(&self.sketches[s].name))
                .map(|s| Located::Sketch(sketch_index(s)))
                .collect(),
            EntityKind::Plane => (0..self.planes.len())
                .filter(|&p| shares(&self.planes[p].name))
                .map(|p| Located::Plane(sketch_index(p)))
                .collect(),
            EntityKind::Point => (0..self.points.len())
                .filter(|&p| shares(&self.points[p].name))
                .map(|p| Located::Point(sketch_index(p)))
                .collect(),
            EntityKind::Curve => (0..self.curves.len())
                .filter(|&c| shares(&self.curves[c].name))
                .map(|c| Located::Curve(sketch_index(c)))
                .collect(),
            EntityKind::SketchEntity | EntityKind::SketchPoint | EntityKind::Region | EntityKind::SketchPiece => {
                let features = name.features();
                let mut found = Vec::new();
                for (s, entry) in self.sketches.iter().enumerate() {
                    if !features.contains(&entry.name) {
                        continue;
                    }
                    let s = sketch_index(s);
                    match kind {
                        EntityKind::Region => found.extend(
                            (0..entry.regions.len())
                                .filter(|&r| shares(&entry.regions[r].name))
                                .map(|r| Located::Region(s, sketch_index(r))),
                        ),
                        EntityKind::SketchPiece => {
                            let Ok(pieces) = entry.pieces() else {
                                continue;
                            };
                            found.extend(
                                (0..pieces.len())
                                    .filter(|&p| shares(&pieces[p].name))
                                    .map(|p| Located::SketchPiece(s, sketch_index(p))),
                            );
                            found.extend(
                                entry
                                    .sketch
                                    .entities()
                                    .filter(|&(e, entity)| {
                                        shares(&entity.name)
                                            && entry.sketch.is_cut_into_pieces(e)
                                            && !pieces.iter().any(|p| p.entity == e)
                                    })
                                    .map(|(e, _)| Located::SketchEntity(s, e)),
                            );
                        }
                        EntityKind::SketchPoint => found.extend(
                            entry
                                .sketch
                                .points()
                                .filter(|(_, p)| shares(&p.name))
                                .map(|(p, _)| Located::SketchPoint(s, p)),
                        ),
                        // The remaining kind of this arm.
                        _ => found.extend(
                            entry
                                .sketch
                                .entities()
                                .filter(|(_, e)| shares(&e.name))
                                .map(|(e, _)| Located::SketchEntity(s, e)),
                        ),
                    }
                }
                found
            }
        }
    }

    /// Why the pieces of a sketch whose name occurs in `name` cannot be formed, for the first such sketch in the order
    /// of the sketches; none if they can be formed in all of them. A reference to a piece of such a sketch finds no
    /// candidate; this is the cause a feature reports.
    ///
    /// # Cost
    /// O(sketches), and the forming of the pieces of the named sketches on first use.
    pub fn piece_failure(&self, name: &Name) -> Option<SketchError> {
        let features = name.features();
        self.sketches
            .iter()
            .filter(|entry| features.contains(&entry.name))
            .find_map(|entry| entry.pieces().err())
    }

    /// The name of the object.
    ///
    /// # Preconditions
    /// The object lives in this state, and an edge or vertex has its name (every finished state names all of them).
    pub fn name_of(&self, object: Located) -> Name {
        match object {
            Located::Body(b) => self.world.body(b).name().clone(),
            Located::Face(f) => self.world.face(f).name().clone(),
            Located::Edge(e) => self
                .world
                .edge(e)
                .name()
                .expect("every edge of a finished state has a name")
                .clone(),
            Located::Vertex(v) => self
                .world
                .vertex(v)
                .name()
                .expect("every vertex of a finished state has a name")
                .clone(),
            Located::Sketch(s) => self.sketch_at(s).name.clone(),
            Located::SketchEntity(s, e) => self.sketch_at(s).sketch.entity(e).name.clone(),
            Located::SketchPoint(s, p) => self.sketch_at(s).sketch.point(p).name.clone(),
            Located::Region(s, r) => self.sketch_at(s).regions[r as usize].name.clone(),
            Located::SketchPiece(s, p) => self.sketch_at(s).piece(p).name.clone(),
            Located::EdgePiece(e, p) => self.edge_piece(e, p).name,
            Located::Plane(p) => self.plane_at(p).name.clone(),
            Located::Point(p) => self.point_at(p).name.clone(),
            Located::Curve(c) => self.curve_at(c).name.clone(),
        }
    }

    /// The living object with exactly the name `name`, if there is one.
    ///
    /// # Cost
    /// One lookup in the index, else O(bodies), else O(planes + points + curves), else for a name of the form of a
    /// piece of an edge the pieces of its edge ([`State::edge_pieces`]), else O(sketches) plus a lookup in the named
    /// sketches; for a name of the form of a piece ([`SketchPiece::may_name`]) the forming of the pieces of the named
    /// sketches on first use and O(pieces).
    pub fn locate(&self, name: &Name) -> Option<Located> {
        let root = name.root();
        let in_index = self
            .index
            .under(&root)
            .iter()
            .map(|e| e.located())
            .find(|&l| self.name_of(l) == *name);
        if in_index.is_some() {
            return in_index;
        }
        if let Some(&b) = self.bodies.iter().find(|&&b| self.world.body(b).name() == name) {
            return Some(Located::Body(b));
        }
        if let Some(p) = self.planes.iter().position(|p| p.name == *name) {
            return Some(Located::Plane(sketch_index(p)));
        }
        if let Some(p) = self.points.iter().position(|p| p.name == *name) {
            return Some(Located::Point(sketch_index(p)));
        }
        if let Some(c) = self.curves.iter().position(|c| c.name == *name) {
            return Some(Located::Curve(sketch_index(c)));
        }
        // Before the sketches, whose pieces have names of the same form, so that a piece of an edge forms none of them.
        if let Some(piece) = self.locate_edge_piece(name) {
            return Some(piece);
        }
        let features = name.features();
        for (s, entry) in self.sketches.iter().enumerate() {
            let s = sketch_index(s);
            if entry.name == *name {
                return Some(Located::Sketch(s));
            }
            if !features.contains(&entry.name) {
                continue;
            }
            match entry.sketch.object(name) {
                Ok(SketchObject::Entity(e)) => return Some(Located::SketchEntity(s, e)),
                Ok(SketchObject::Point(p)) => return Some(Located::SketchPoint(s, p)),
                Ok(SketchObject::Constraint(_) | SketchObject::Derivation(_)) | Err(_) => {}
            }
            if let Some(r) = entry.regions.iter().position(|r| r.name == *name) {
                return Some(Located::Region(s, sketch_index(r)));
            }
            // Only a name of the form of a piece forms the pieces, so that looking for a lost region or entity does not.
            if SketchPiece::may_name(name, &entry.name)
                && let Ok(pieces) = entry.pieces()
                && let Some(p) = pieces.iter().position(|p| p.name == *name)
            {
                return Some(Located::SketchPiece(s, sketch_index(p)));
            }
        }
        None
    }

    /// The bounding box of the living object with exactly the name `name`, in the coordinate system of the location
    /// of `base` ([`State::frame_of`]). Empty if no object carries the name, for a sketch, which has no place of its
    /// own, and for a construction plane, which is unbounded. For matching (`box` in the pseudocode is a reserved word
    /// here).
    ///
    /// # Cost
    /// [`State::locate`] plus the box of the object.
    pub fn bounding_box(&self, name: &Name, base: &Name) -> Option<Box3> {
        let object = self.locate(name)?;
        self.box_of(object, &self.frame_of(base))
    }

    /// The box of an object in `frame` (a transform from the world into the coordinates of the box); empty for a
    /// sketch and for a construction plane: a plane is unbounded, and a box of the square the application draws would
    /// make matching depend on how large it is drawn. Regions and entities are carried from their sketch into the
    /// world first, a construction curve is carried into `frame`.
    ///
    /// # Cost
    /// A box per face for a body (plus O(faces of the world) to find them), O(lanes) for a face, O(1) for an edge or
    /// a vertex, a box per segment for a region, the box of the curve over its range for a construction curve and a
    /// piece, and for a piece of an edge also the pieces of its edge.
    pub(crate) fn box_of(&self, object: Located, frame: &Transform) -> Option<Box3> {
        match object {
            Located::Body(b) => Some(self.world.body(b).bounding_box(frame)),
            Located::Face(f) => Some(self.world.face(f).bounding_box(frame)),
            Located::Edge(e) => Some(self.world.edge(e).bounding_box(frame)),
            Located::Vertex(v) => Some(self.world.vertex(v).bounding_box(frame)),
            Located::Point(p) => Some(Box3::from_points([frame.apply_point(self.point_at(p).position)])),
            Located::Curve(c) => {
                let entry = self.curve_at(c);
                Some(entry.curve.transformed(frame).bounding_box(entry.t0, entry.t1))
            }
            Located::Sketch(_) | Located::Plane(_) => None,
            Located::SketchEntity(s, e) => {
                let entry = self.sketch_at(s);
                let into = entry.sketch.frame().to_world().then(frame);
                // The box of its curves: one, or the strokes of a text; of a point entity its point.
                match entry.sketch.entity_curves(e) {
                    Ok(curves) if !curves.is_empty() => Some(curves.iter().fold(Box3::empty(), |b, n| {
                        b.union(&n.curve.curve.transformed(&into).bounding_box(n.curve.t0, n.curve.t1))
                    })),
                    Ok(_) => {
                        let points = entry.sketch.entity(e).geometry.points();
                        let at = |p| into.apply_point(entry.sketch.point(p).position);
                        Some(Box3::from_points(points.into_iter().map(at)))
                    }
                    Err(_) => None,
                }
            }
            Located::SketchPoint(s, p) => {
                let entry = self.sketch_at(s);
                let into = entry.sketch.frame().to_world().then(frame);
                Some(Box3::from_points([into.apply_point(entry.sketch.point(p).position)]))
            }
            Located::Region(s, r) => {
                let entry = self.sketch_at(s);
                let into = entry.sketch.frame().to_world().then(frame);
                let outer = &entry.regions[r as usize].loops[0];
                Some(outer.segments.iter().fold(Box3::empty(), |b, segment| {
                    b.union(&segment.curve.transformed(&into).bounding_box(segment.t0, segment.t1))
                }))
            }
            Located::SketchPiece(s, p) => {
                let entry = self.sketch_at(s);
                let into = entry.sketch.frame().to_world().then(frame);
                let piece = entry.piece(p);
                Some(piece.curve.transformed(&into).bounding_box(piece.t0, piece.t1))
            }
            Located::EdgePiece(e, p) => {
                let piece = self.edge_piece(e, p);
                Some(
                    self.world
                        .edge(e)
                        .curve()
                        .transformed(frame)
                        .bounding_box(piece.t0, piece.t1),
                )
            }
        }
    }

    /// The point of a vertex, a point of a sketch or a construction point in space; none for another object.
    ///
    /// # Cost
    /// O(1).
    pub(crate) fn point_of(&self, object: Located) -> Option<Vec3> {
        match object {
            Located::Vertex(v) => Some(self.world.vertex(v).point()),
            Located::SketchPoint(s, p) => {
                let sketch = &self.sketch_at(s).sketch;
                Some(sketch.frame().to_world().apply_point(sketch.point(p).position))
            }
            Located::Point(p) => Some(self.point_at(p).position),
            _ => None,
        }
    }

    /// The curve of an edge, of a piece of one, of an entity of a sketch, of a piece of one or of a construction curve
    /// in space, with its range, from the start of a line of a sketch to its end (of a piece over its range, in the
    /// direction of its edge or entity); none for another object and for a point entity.
    ///
    /// # Errors
    /// [`FeatureError::Sketch`] if the entity gives no curve at its solved position.
    ///
    /// # Cost
    /// O(1), a clone of a shared curve; for a piece of an edge also the pieces of its edge.
    pub(crate) fn curve_of(&self, object: Located) -> Result<Option<RangedCurve>, FeatureError> {
        match object {
            Located::SketchEntity(s, e) => {
                let sketch = &self.sketch_at(s).sketch;
                let curve = sketch.entity_curve(e).map_err(FeatureError::Sketch)?;
                Ok(curve.map(|c| (c.curve.transformed(&sketch.frame().to_world()), c.t0, c.t1)))
            }
            Located::SketchPiece(s, p) => {
                let entry = self.sketch_at(s);
                let piece = entry.piece(p);
                let curve = piece.curve.transformed(&entry.sketch.frame().to_world());
                Ok(Some((curve, piece.t0, piece.t1)))
            }
            Located::Edge(e) => {
                let edge = self.world.edge(e);
                Ok(Some((edge.curve().clone(), edge.t0(), edge.t1())))
            }
            Located::EdgePiece(e, p) => {
                let piece = self.edge_piece(e, p);
                Ok(Some((self.world.edge(e).curve().clone(), piece.t0, piece.t1)))
            }
            Located::Curve(c) => {
                let entry = self.curve_at(c);
                Ok(Some((entry.curve.clone(), entry.t0, entry.t1)))
            }
            _ => Ok(None),
        }
    }

    /// The coordinate system of the location of objects whose name derives from `base`: the frame of the sketch with
    /// the smallest name among those occurring in `base`, as a transform from the world into its coordinates. The
    /// identity if no sketch occurs (e.g. imported faces) or the sketch is not in this state.
    ///
    /// If the user turns the plane of a sketch or reverses its normal, the group turns with it, and left and right do
    /// not swap. The smallest name is stable: which sketches occur in a name does not change when pieces get new
    /// links.
    ///
    /// # Cost
    /// O(nodes of the name) plus O(sketches).
    pub fn frame_of(&self, base: &Name) -> Transform {
        base.smallest_sketch()
            .and_then(|s| self.sketch(&s))
            .map_or(Transform::IDENTITY, |entry| entry.sketch.frame().to_world().inverse())
    }

    /// True if all objects have the same geometry: the same surface (faces), curve (edges) or point (vertices), the
    /// same shared object or equal analytic data. Purely combinatorial, without tolerance. Objects of other
    /// kinds, or of mixed kinds, have the same geometry only if they are one object.
    ///
    /// # Cost
    /// One comparison of geometry per object.
    pub fn same_geometry(&self, objects: &[Located]) -> bool {
        let Some((&first, rest)) = objects.split_first() else {
            return true;
        };
        rest.iter().all(|&o| match (first, o) {
            (Located::Face(a), Located::Face(b)) => self.world.face(a).surface() == self.world.face(b).surface(),
            (Located::Edge(a), Located::Edge(b)) => self.world.edge(a).curve() == self.world.edge(b).curve(),
            (Located::Vertex(a), Located::Vertex(b)) => equal_exact(
                &self.world.vertex(a).point(),
                &self.world.vertex(b).point(),
                "the points of two vertices as the same geometry, the identity of a definition as for surfaces",
            ),
            (a, b) => a == b,
        })
    }
}

impl Locator for State {
    fn bounding_box(&self, name: &Name, base: &Name) -> Option<Box3> {
        State::bounding_box(self, name, base)
    }
}

/// An index into the sketches, the planes, the points, or the regions or pieces of a sketch as `u32`; a state has far
/// fewer.
pub(crate) fn sketch_index(i: usize) -> u32 {
    u32::try_from(i)
        .expect("a state has fewer than u32::MAX sketches, planes and points, and a sketch fewer regions and pieces")
}
