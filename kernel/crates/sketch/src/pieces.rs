//! Pieces of curves: the curves of a sketch cut at every point of the sketch that lies on them, so that a field that
//! takes pieces (the boundary of a fill) can take a curve between two such points. In a spatial sketch the curves meet
//! where they come within the linear resolution of each other in space.
//!
//! **Rule.** A curve of an entity that is neither construction geometry nor a text is cut at every point inside its
//! range where another such curve crosses or touches it, where another such curve ends on it, and where a point
//! entity (construction geometry or not) lies on it, all within the linear resolution. Construction curves and texts
//! neither cut nor are cut; the centres of arcs and ellipses are no points on a curve and cut nothing. The cuts are
//! the nodes of the arrangement ([`crate::graph`], steps 2 to 4) of these curves with the points of the point
//! entities as marks, without joining the edges lying on each other: two curves that overlap are cut at both ends of
//! the shared stretch, and the stretch is a piece of each. In a Surface Sketch whose flat goes around, a curve is also
//! cut where a copy of another curve, or of itself, on another turn crosses, touches or ends on it: there they meet on
//! the Faces ([`crate::graph`], step 2).
//!
//! | Curve | Pieces |
//! |---|---|
//! | no cut inside its range | none: the entity is its only piece |
//! | an open curve cut at k places | k + 1, between neighbouring cuts or a cut and an end |
//! | a closed curve cut at k ≥ 1 places | k; at one place one piece from the cut around to it |
//!
//! **Names.** A piece is named after its entity with a link `Piece` in the sketch whose key is `Evidence::Around` of
//! what bounds it at its two ends: at an end of the entity the point of the sketch at that end, at a cut every other
//! curve and every point entity there, a curve that meets it there on another turn included. Pieces of one entity
//! with equal evidence (a line that crosses a circle twice) are ranked by their boxes, as twins are; the pieces of an
//! entity share one split group. A reference to the entity
//! relates to each of its pieces as their whole (`Inside`), one to a piece to the uncut entity as a piece of it
//! (`Contains`).
//!
//! **Cost** for n curves, k cuts and e edges: that of the arrangement ([`Sketch::cut_curves`]), a box per piece and per
//! entity with pieces a split group; the lists are allocated per call. Pieces are formed when asked for, not with every
//! solve: whoever keeps a solved sketch keeps them once formed.

use std::sync::Arc;

use pm_geometry::{Curve, CurveEval};
use pm_naming::{Evidence, Link, LinkKind, Name, NameBody, SplitGroup};
use pm_numerics::{Box3, Vec3};

use crate::curve::NamedCurve;
use crate::entity::EntityGeometry;
use crate::error::SketchError;
use crate::id::EntityId;
use crate::sketch::Sketch;

/// A piece of a curve of a sketch: the curve of an entity over the range between two neighbouring cuts, or a cut and an
/// end of the entity (see the module).
///
/// Invariant: `curve` is the curve of `entity` in the coordinates of the sketch; t0 < t1, the range lies in that of the
/// entity, for a closed entity possibly across the start of its range (t1 beyond the end of the range by less than a
/// period); `name` is the name of the entity with a link `Piece`. Established by [`Sketch::pieces`].
///
/// # Cost
/// A name, a shared curve, an ID and two numbers, about 60 bytes.
#[derive(Clone, Debug)]
pub struct SketchPiece {
    /// `Sketch 1 / Line 1 ‹Sketch 1: Piece, Around(Sketch 1 / Circle 2, Sketch 1 / SketchPoint 1)›`.
    pub name: Name,
    /// The entity the piece is a piece of.
    pub entity: EntityId,
    /// The curve of the entity, in the coordinates of the sketch.
    pub curve: Curve,
    /// The start of the range of the piece on the curve, in the direction of the entity.
    pub t0: f64,
    /// The end of the range of the piece on the curve.
    pub t1: f64,
}

impl SketchPiece {
    /// True if `name` has the form of the name of a piece of a curve of the sketch `sketch` (see the module): its
    /// outermost link is a `Piece` in that sketch with the evidence `Around`. Tells a name that may name a piece from
    /// those of entities, their split pieces (evidence `Stored`) and regions (`Twin`), without forming the pieces.
    ///
    /// # Cost
    /// O(1).
    pub fn may_name(name: &Name, sketch: &Name) -> bool {
        match name.body() {
            NameBody::Linked { link, .. } => {
                link.kind() == LinkKind::Piece
                    && link.feature() == sketch
                    && matches!(link.key().evidence, Evidence::Around(_))
            }
            NameBody::Numbered { .. }
            | NameBody::Created { .. }
            | NameBody::Edge { .. }
            | NameBody::Vertex { .. }
            | NameBody::Merged { .. } => false,
        }
    }

    /// The point of the curve in the middle of the range of the piece by parameter, in the coordinates of the sketch:
    /// a point on the piece away from its ends, where a label of the piece can stand.
    ///
    /// # Cost
    /// One evaluation of the curve.
    pub fn middle(&self) -> Vec3 {
        self.curve.eval((self.t0 + self.t1) / 2.0)
    }

    /// The box of the piece in the coordinates of the sketch.
    ///
    /// # Cost
    /// The box of the curve over the range of the piece.
    pub fn bounding_box(&self) -> Box3 {
        self.curve.bounding_box(self.t0, self.t1)
    }
}

/// A piece before it is named: its entity, the index of its curve among the curves that are cut, its range, and what
/// bounds it at its ends.
struct Unnamed {
    entity: EntityId,
    curve: usize,
    t0: f64,
    t1: f64,
    evidence: Vec<Name>,
}

impl Sketch {
    /// The pieces of the curves of the solved sketch (see the module), by entity and along it, of a planar sketch as of
    /// a spatial one.
    ///
    /// # Errors
    /// [`SketchError::Degenerate`] for an entity without a valid curve at its solved position;
    /// [`SketchError::IntersectionFailed`] if the intersection of two curves fails; [`SketchError::OverlapsItself`] for
    /// a curve that lies on itself; [`SketchError::Crowded`] for chains of close points.
    ///
    /// # Cost
    /// See the module.
    pub fn pieces(&self) -> Result<Vec<SketchPiece>, SketchError> {
        let mut curves = Vec::new();
        let mut entities = Vec::new();
        let mut marks: Vec<(Name, Vec3)> = Vec::new();
        for (id, e) in self.own_entities() {
            if let EntityGeometry::Point(p) = &e.geometry {
                marks.push((e.name.clone(), self.point(p.point).position));
            } else if self.is_cut_into_pieces(id)
                && let Some(curve) = self.entity_curve(id)?
            {
                curves.push(NamedCurve {
                    name: e.name.clone(),
                    curve,
                });
                entities.push(id);
            }
        }
        let positions: Vec<Vec3> = marks.iter().map(|(_, p)| *p).collect();
        let cuts = self.cut_curves(curves, &positions)?;
        let mut marks_at: Vec<Vec<&Name>> = vec![Vec::new(); cuts.nodes.len()];
        for (m, &node) in cuts.marks.iter().enumerate() {
            marks_at[node].push(&marks[m].0);
        }
        // What bounds a piece of curve `c` at the node `node` where it is cut: every other curve there, in the flat or
        // on another turn, and every point entity there.
        let at_cut = |c: usize, node: usize| -> Vec<Name> {
            let mut others: Vec<usize> = cuts.passing[node]
                .iter()
                .chain(&cuts.meeting[node])
                .copied()
                .filter(|&o| o != c)
                .collect();
            others.sort_unstable();
            others.dedup();
            others
                .into_iter()
                .map(|o| cuts.curves[o].name.clone())
                .chain(marks_at[node].iter().map(|&n| n.clone()))
                .collect()
        };
        let mut unnamed: Vec<Unnamed> = Vec::new();
        for (c, range) in cuts.edges_of.iter().enumerate() {
            let edges = &cuts.edges[range.clone()];
            let curve = &cuts.curves[c].curve;
            let cut = edges.len() > 1 || (curve.closed && edges.iter().any(|e| e.from.is_some()));
            if !cut {
                continue;
            }
            let end_point = |point: Option<_>| -> Vec<Name> {
                let point = point.expect("an open curve that is no stroke of a text ends at points of the sketch");
                vec![self.point(point).name.clone()]
            };
            let last = edges.len() - 1;
            for (k, edge) in edges.iter().enumerate() {
                let node = |n: Option<usize>| n.expect("a curve cut somewhere has a node at both ends of every edge");
                let mut evidence = if !curve.closed && k == 0 {
                    end_point(curve.start)
                } else {
                    at_cut(c, node(edge.from))
                };
                evidence.extend(if !curve.closed && k == last {
                    end_point(curve.end)
                } else {
                    at_cut(c, node(edge.to))
                });
                unnamed.push(Unnamed {
                    entity: entities[c],
                    curve: c,
                    t0: edge.t0,
                    t1: edge.t1,
                    evidence,
                });
            }
        }
        Ok(self.named_pieces(unnamed, &cuts.curves))
    }

    /// True if the curve of `entity` is cut into pieces where points of the sketch lie on it (see the module): it is
    /// no construction geometry, no text, no point entity and no plane. Whether it has pieces depends on its cuts
    /// ([`Sketch::pieces`]); without one the entity is its only piece.
    ///
    /// # Preconditions
    /// `entity` exists in this sketch.
    ///
    /// # Cost
    /// O(1).
    pub fn is_cut_into_pieces(&self, entity: EntityId) -> bool {
        let e = self.entity(entity);
        !e.construction
            && !matches!(
                e.geometry,
                EntityGeometry::Point(_) | EntityGeometry::Text(_) | EntityGeometry::FixedPlane(_)
            )
    }

    /// Names the pieces (see the module), one split group per entity; keeps their order.
    fn named_pieces(&self, unnamed: Vec<Unnamed>, curves: &[NamedCurve]) -> Vec<SketchPiece> {
        let mut named = Vec::with_capacity(unnamed.len());
        for of_entity in unnamed.chunk_by(|a, b| a.entity == b.entity) {
            let curve = &curves[of_entity[0].curve];
            let evidence = of_entity.iter().map(|p| Evidence::around(p.evidence.clone())).collect();
            let boxes = of_entity
                .iter()
                .map(|p| curve.curve.curve.bounding_box(p.t0, p.t1))
                .collect();
            let group = Arc::new(SplitGroup::ranked(evidence, boxes));
            for (piece, key) in of_entity.iter().zip(group.keys()) {
                named.push(SketchPiece {
                    name: Name::linked(
                        curve.name.clone(),
                        Link::new(
                            LinkKind::Piece,
                            self.name().clone(),
                            key.clone(),
                            Some(Arc::clone(&group)),
                        ),
                    ),
                    entity: piece.entity,
                    curve: curve.curve.curve.clone(),
                    t0: piece.t0,
                    t1: piece.t1,
                });
            }
        }
        named
    }
}
