//! Pieces of the curves of a sketch in a state: the pieces into which the sketch cuts its own curves
//! ([`crate::SketchEntry::pieces`]), cut further at what lies on them outside the sketch, so that a boundary drawn over
//! several sketches can take a curve between two places where curves of other sketches or Bodies meet it.
//!
//! **Rule.** A curve that its sketch cuts into pieces ([`pm_sketch::Sketch::is_cut_into_pieces`]: no construction
//! geometry, no text) is cut ([`CutCurve`]), after its own sketch has cut it, at
//!
//! 1. every point another sketch puts on it ([`pm_sketch::Sketch::points_on_sources`]: a point yielded from the curve
//!    alone, as where it pierces the plane of that sketch, or held on a curve converted from it),
//! 2. every end of a curve of another sketch that is no construction geometry and no text,
//! 3. every Vertex of a Body,
//!
//! where these lie on the curve in space within the sum of the tolerances, the linear resolution for a curve and a
//! point of a solved sketch.
//!
//! | On the curve, outside its sketch | Cuts |
//! |---|---|
//! | one of the three above, on it in space | the curve, there |
//! | one of the three above, off it in space, e.g. on its projection | nothing |
//! | any other point of another sketch, e.g. a centre or a point entity | nothing |
//! | a curve of another sketch that crosses it without ending on it | nothing |
//! | anything where the curve ends or is cut already | nothing more |
//! | anything on a curve of a Surface Sketch, which lies on Faces and not in a frame | nothing |
//!
//! **Names.** Those of [`crate::cutting`]: behind the link of its own sketch a link `Piece` in every other feature that
//! cuts the curve, in the order of the features. A curve that nothing outside its sketch cuts has the pieces and the
//! names the sketch gives it.
//!
//! **Cost.** The pieces of a sketch in a state are formed when they are first asked for, and kept until the state
//! changes. With v Vertices, the p points of the other sketches and the n curves of the sketch: that of its own pieces,
//! a pass over the Vertices and the points against the box of the sketch, a resolution per source of a point another
//! sketch puts on something of the sketch, and only where something lies in the box a [`BoxTree`] of it and a query per
//! curve. Per curve that something comes near the cost of [`CutCurve::cut`].

use std::collections::BTreeMap;

use pm_geometry::{Curve, CurveEval};
use pm_naming::{EntityKind, Name, Reference};
use pm_numerics::{Box3, BoxTree, LINEAR_RESOLUTION};
use pm_sketch::{EntityCurve, EntityId, SketchError, SketchObject, SketchPiece};
use pm_topology::VertexId;

use crate::cutting::{CutCurve, Cutter, Stage, cut_from, lies_within};
use crate::reference::{FeaturesReference, Located, Need};
use crate::state::{SketchPlace, State, sketch_index};

/// The curves of a sketch that are cut.
///
/// Invariant: `pieces` are the pieces the sketch cuts them into, cut further by `cutters`, in the order in which they
/// cut. Established by [`State::formed_sketch_pieces`].
#[derive(Clone, Debug)]
pub(crate) struct CutSketch {
    /// The pieces, by entity and along it.
    pieces: Vec<SketchPiece>,
    /// What may cut the curves from outside the sketch, by entity.
    cutters: BTreeMap<EntityId, Vec<Cutter>>,
}

/// The curves of a sketch that are cut, or why its own pieces cannot be formed.
pub(crate) type CutCurves = Result<CutSketch, SketchError>;

/// Something in the box of a sketch that may cut its curves.
enum Outside {
    /// The end of a curve of another sketch.
    End(Cutter),
    /// A Vertex.
    Vertex(VertexId),
}

/// A curve of a sketch that is cut, in the world.
struct InWorld {
    entity: EntityId,
    /// The curve in the coordinates of the sketch.
    curve: EntityCurve,
    /// The same curve in the world, with the same parameters.
    placed: Curve,
    /// The box of the curve over its range in the world, grown by its tolerance.
    region: Box3,
}

impl InWorld {
    /// The period of a curve that ends nowhere: only a closed curve on a curve with a period does; its pieces run on
    /// across the start of its range.
    fn period(&self) -> Option<f64> {
        if self.curve.closed { self.placed.period() } else { None }
    }
}

impl State {
    /// The pieces of the curves of the sketch `sketch` in this state (see the module), by entity and along it; none for
    /// a curve without a cut, which is its own only piece.
    ///
    /// # Preconditions
    /// The index is below the number of sketches.
    ///
    /// # Errors
    /// That of [`crate::SketchEntry::pieces`]: the pieces into which the sketch cuts its curves cannot be formed.
    ///
    /// # Cost
    /// On the first call for a sketch of a state that of forming them (see the module), afterwards two atomic loads.
    pub fn sketch_pieces(&self, sketch: u32) -> Result<&[SketchPiece], SketchError> {
        match self.cuts_of_sketch(sketch) {
            Ok(cut) => Ok(&cut.pieces),
            Err(error) => Err(error.clone()),
        }
    }

    /// The piece `index` of [`State::sketch_pieces`] of `sketch`.
    ///
    /// # Preconditions
    /// The pieces can be formed and `index` is below their number: the index comes from this state (a
    /// [`Located::SketchPiece`] of it).
    pub(crate) fn sketch_piece(&self, sketch: u32, index: u32) -> &SketchPiece {
        self.cuts_of_sketch(sketch)
            .as_ref()
            .ok()
            .and_then(|cut| cut.pieces.get(index as usize))
            .expect("a located piece of a curve is one of the pieces of its sketch in its state")
    }

    /// The piece of a curve of the sketch `sketch` named `name`, if the name has the form of one: links `Piece` with
    /// the evidence `Around` on the name of an entity of the sketch.
    ///
    /// # Cost
    /// A lookup in the sketch per link of the name, and [`State::sketch_pieces`] where one finds an entity.
    pub(crate) fn locate_sketch_piece(&self, sketch: u32, name: &Name) -> Option<Located> {
        let own = &self.sketch_at(sketch).sketch;
        let mut base = name;
        while let Some((whole, _)) = cut_from(base) {
            base = whole;
            if let Ok(SketchObject::Entity(_)) = own.object(base) {
                let index = self.sketch_pieces(sketch).ok()?.iter().position(|p| p.name == *name)?;
                return Some(Located::SketchPiece(sketch, sketch_index(index)));
            }
        }
        None
    }

    /// The pieces of a curve of the sketch `sketch` that lie in the piece named `name` ([`State::pieces_within`]).
    ///
    /// # Cost
    /// A lookup in the sketch per link of the name, [`State::sketch_pieces`] and [`CutCurve::cut`] where one finds an
    /// entity.
    pub(crate) fn sketch_pieces_within(&self, sketch: u32, name: &Name) -> Option<Vec<Located>> {
        let entry = self.sketch_at(sketch);
        let mut base = name;
        let mut by = Vec::new();
        while let Some((whole, feature)) = cut_from(base) {
            base = whole;
            by.push(feature);
            if let Ok(SketchObject::Entity(entity)) = entry.sketch.object(base)
                && let Ok(cut) = self.cuts_of_sketch(sketch)
                && let Some(cutters) = cut.cutters.get(&entity)
            {
                let c = self.in_world(sketch, entity).ok()??;
                let own: Vec<SketchPiece> = entry
                    .pieces()
                    .ok()?
                    .iter()
                    .filter(|p| p.entity == entity)
                    .cloned()
                    .collect();
                let of_name = |_: &CutCurve<'_>| cutters.iter().filter(|c| by.contains(&&c.by)).cloned().collect();
                let (then, _) = self.cut_curve(sketch, &c, &own, of_name);
                if let Some(whole) = then.iter().find(|p| p.name == *name) {
                    return Some(
                        (0..)
                            .zip(&cut.pieces)
                            .filter(|(_, p)| {
                                p.entity == entity && lies_within((p.t0, p.t1), (whole.t0, whole.t1), c.period())
                            })
                            .map(|(index, _)| Located::SketchPiece(sketch, index))
                            .collect(),
                    );
                }
            }
        }
        None
    }

    /// The curves of the sketch `sketch` that are cut (see the module).
    ///
    /// # Errors
    /// As [`State::sketch_pieces`].
    ///
    /// # Cost
    /// See the module.
    pub(crate) fn formed_sketch_pieces(&self, sketch: u32) -> CutCurves {
        let entry = self.sketch_at(sketch);
        let own = entry.pieces()?;
        let uncut = || CutSketch {
            pieces: own.to_vec(),
            cutters: BTreeMap::new(),
        };
        let mut curves: Vec<InWorld> = Vec::new();
        for (entity, _) in entry.sketch.own_entities() {
            curves.extend(self.in_world(sketch, entity)?);
        }
        let put = self.points_put_on_sketch(sketch);
        let (outside, boxes) = self.outside(sketch, curves.iter().fold(Box3::empty(), |b, c| b.union(&c.region)));
        if put.is_empty() && outside.is_empty() {
            return Ok(uncut());
        }
        let mut points_on: BTreeMap<EntityId, Vec<Cutter>> = BTreeMap::new();
        for (entity, cutter) in put {
            points_on.entry(entity).or_default().push(cutter);
        }
        let own_of: BTreeMap<EntityId, &[SketchPiece]> = own
            .chunk_by(|a, b| a.entity == b.entity)
            .map(|of_entity| (of_entity[0].entity, of_entity))
            .collect();
        let tree = BoxTree::new(boxes);
        let mut near = Vec::new();
        let mut cut = CutSketch {
            pieces: Vec::with_capacity(own.len()),
            cutters: BTreeMap::new(),
        };
        for c in &curves {
            let mut points = points_on.remove(&c.entity).unwrap_or_default();
            let mut vertices = Vec::new();
            tree.query_into(&c.region, &mut near);
            for &i in &near {
                match &outside[i] {
                    Outside::End(cutter) => points.push(cutter.clone()),
                    Outside::Vertex(vertex) => vertices.push(*vertex),
                }
            }
            let own = own_of.get(&c.entity).copied().unwrap_or_default();
            let (pieces, cutters) =
                self.cut_curve(sketch, c, own, |curve| self.in_cutting_order(curve, points, &vertices));
            cut.pieces.extend(pieces);
            if !cutters.is_empty() {
                cut.cutters.insert(c.entity, cutters);
            }
        }
        Ok(cut)
    }

    /// The curve of the entity `entity` of the sketch `sketch` in the world; none for an entity that is not cut into
    /// pieces, and for a sketch on Faces, whose curves have no frame.
    ///
    /// # Errors
    /// That of [`pm_sketch::Sketch::entity_curve`].
    ///
    /// # Cost
    /// A curve moved into the world and its box.
    fn in_world(&self, sketch: u32, entity: EntityId) -> Result<Option<InWorld>, SketchError> {
        let entry = self.sketch_at(sketch);
        let SketchPlace::Frame(frame) = entry.place() else {
            return Ok(None);
        };
        if !entry.sketch.is_cut_into_pieces(entity) {
            return Ok(None);
        }
        Ok(entry.sketch.entity_curve(entity)?.map(|curve| {
            let placed = curve.curve.transformed(&frame.to_world());
            let region = placed.bounding_box(curve.t0, curve.t1).expanded(LINEAR_RESOLUTION);
            InWorld {
                entity,
                curve,
                placed,
                region,
            }
        }))
    }

    /// The pieces of the curve `c` of the sketch `sketch`, which the sketch itself cuts into `own` (none where it does
    /// not cut it), cut by those of `cutters` that lie on it, given for the curve in the order in which they cut; with
    /// the cutters.
    ///
    /// # Cost
    /// That of `cutters` and of [`CutCurve::cut`].
    fn cut_curve(
        &self,
        sketch: u32,
        c: &InWorld,
        own: &[SketchPiece],
        cutters: impl FnOnce(&CutCurve<'_>) -> Vec<Cutter>,
    ) -> (Vec<SketchPiece>, Vec<Cutter>) {
        let entry = self.sketch_at(sketch);
        let name = &entry.sketch.entity(c.entity).name;
        let period = c.period();
        let named = |point| match point {
            Some(point) => vec![entry.sketch.point(point).name.clone()],
            None => Vec::new(),
        };
        let stages: Vec<Stage> = if own.is_empty() {
            vec![Stage {
                name: name.clone(),
                t0: c.curve.t0,
                t1: c.curve.t1,
                ends: period.is_none().then(|| [named(c.curve.start), named(c.curve.end)]),
            }]
        } else {
            own.iter()
                .map(|piece| Stage {
                    name: piece.name.clone(),
                    t0: piece.t0,
                    t1: piece.t1,
                    ends: Some(piece.ends.clone()),
                })
                .collect()
        };
        let ends = stages
            .iter()
            .filter(|stage| stage.ends.is_some())
            .flat_map(|stage| [stage.t0, stage.t1])
            .map(|t| (c.placed.eval(t), LINEAR_RESOLUTION))
            .collect();
        let cut = CutCurve {
            curve: &c.placed,
            range: (c.curve.t0, c.curve.t1),
            tol: LINEAR_RESOLUTION,
            ends,
            period,
            frame: self.frame_of(name),
        };
        let cutters = cutters(&cut);
        let pieces = cut
            .cut(stages, &cutters)
            .into_iter()
            .filter(|stage| stage.name != *name)
            .map(|stage| SketchPiece {
                name: stage.name,
                entity: c.entity,
                curve: c.curve.curve.clone(),
                t0: stage.t0,
                t1: stage.t1,
                ends: stage.ends.expect("a piece ends at a cut or where its curve does"),
            })
            .collect();
        (pieces, cutters)
    }

    /// The points other sketches put on curves of the sketch `sketch` ([`pm_sketch::Sketch::points_on_sources`]), each
    /// source resolved as an entity in this state, with the entity: before it is decided whether they lie on them in
    /// space. A point on a source that resolves to several entities once per entity.
    ///
    /// # Cost
    /// O(nodes of the name) per point on a source, a resolution per such point whose source names the sketch.
    fn points_put_on_sketch(&self, sketch: u32) -> Vec<(EntityId, Cutter)> {
        let own = &self.sketch_at(sketch).name;
        let mut put = Vec::new();
        for entry in self.sketches().filter(|other| other.name != *own) {
            for on in entry.sketch.points_on_sources() {
                if !on.source.features().contains(own) {
                    continue;
                }
                let point = entry.sketch.point(on.point);
                let Some(at) = entry.place().point_in_space(point.position) else {
                    continue;
                };
                let source = Reference::restore(EntityKind::SketchEntity, on.source.clone());
                let Ok(resolution) = source.resolve(self, Need::Many) else {
                    continue;
                };
                for hit in resolution.hits {
                    if let Located::SketchEntity(of, entity) = hit
                        && of == sketch
                    {
                        let cutter = Cutter {
                            by: entry.name.clone(),
                            name: point.name.clone(),
                            at,
                            tol: LINEAR_RESOLUTION,
                        };
                        put.push((entity, cutter));
                    }
                }
            }
        }
        put
    }

    /// The ends of the curves of the sketches other than `sketch` that are no construction geometry and no text, in the
    /// order of the sketches, and the Vertices of the world, in the order of their IDs, that lie in `region`, each with
    /// its box, grown by its tolerance.
    ///
    /// # Cost
    /// O(points of the other sketches + Vertices of the world).
    fn outside(&self, sketch: u32, region: Box3) -> (Vec<Outside>, Vec<Box3>) {
        let own = &self.sketch_at(sketch).name;
        let (mut outside, mut boxes) = (Vec::new(), Vec::new());
        let mut take = |what: Outside, bounds: Box3| {
            if region.intersects(&bounds) {
                outside.push(what);
                boxes.push(bounds);
            }
        };
        for entry in self.sketches().filter(|other| other.name != *own) {
            for (id, entity) in entry.sketch.own_entities() {
                if !entry.sketch.is_cut_into_pieces(id) {
                    continue;
                }
                for end in entity.geometry.ends().into_iter().flat_map(|(start, end)| [start, end]) {
                    let point = entry.sketch.point(end);
                    let Some(at) = entry.place().point_in_space(point.position) else {
                        continue;
                    };
                    let cutter = Cutter {
                        by: entry.name.clone(),
                        name: point.name.clone(),
                        at,
                        tol: LINEAR_RESOLUTION,
                    };
                    take(Outside::End(cutter), Box3::from_point(at).expanded(LINEAR_RESOLUTION));
                }
            }
        }
        for (id, _) in self.world().vertices().iter() {
            let v = self.world().vertex(id);
            take(Outside::Vertex(id), Box3::from_point(v.point()).expanded(v.tolerance()));
        }
        (outside, boxes)
    }
}
