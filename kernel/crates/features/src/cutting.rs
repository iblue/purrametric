//! Cutting a curve into named pieces at what lies on it: the part that the pieces of edges and the pieces of the curves
//! of a sketch have in common, once it is known what may cut the curve.
//!
//! **Rule.** Something cuts a curve at the point of the curve nearest to it, where
//!
//! 1. it lies on the curve in space within the sum of the tolerances of the two,
//! 2. it does not lie at an end of the curve or at a place where the curve is cut already ([`CutCurve::ends`]), within
//!    the sum of their tolerances,
//! 3. nothing that cuts before it cuts there.
//!
//! What cuts, cuts in the name of a feature ([`Cutter::by`]): a point of a sketch in that of the sketch, a Vertex in
//! that of the last feature that occurs in its name, the feature after which it first was there under this name (for a
//! Vertex that a union left between two extrusions the union, for a copy the pattern). A Vertex whose name names no
//! feature of this part cuts nothing. The features cut one after the other in their order ([`State::order_of`]), each
//! the pieces the ones before it left, and the places of one feature within the tolerance of each other are one cut.
//!
//! **Names.** A piece is named after the piece it was cut from (at first the whole curve) with a link `Piece` in the
//! feature that cuts whose key is `Evidence::Around` of the names of what bounds it at its two ends. The pieces cut
//! from one piece share one split group and are ranked by their boxes where their evidence is equal. Every feature adds
//! one link behind those of the features before it, so a reference to a piece that a later feature cuts relates to the
//! pieces cut from it as their whole.
//!
//! **A stored name.** The links of the name of a piece name the features that had cut the curve when the piece was
//! named. Where others cut the curve as well by now, before or between them, no piece has that name. What it stands for
//! is found by cutting the curve once more with the features of its links alone: if that gives a piece with the name,
//! the pieces there are now in its range are what is left of it ([`State::pieces_within`]). So what cuts a curve never
//! takes away what a name of one of its pieces means.

use std::cmp::Ordering;
use std::sync::Arc;

use pm_geometric_algorithms::GeometricAlgorithmsCurve;
use pm_geometry::{Curve, CurveEval};
use pm_naming::{EntityKind, Evidence, Link, LinkKind, Name, NameBody, SplitGroup};
use pm_numerics::{Box3, Placement, Range, Transform, Vec3, compare_exact, larger_tolerance};
use pm_topology::VertexId;

use crate::reference::Located;
use crate::state::{State, sketch_index};

/// The name of what the piece named `name` was cut from, and the feature that cut it: `name` without its outermost
/// link, if that is a `Piece` with the evidence `Around` as cutting makes it; none for a name of another form. An
/// object that a feature split carries such links of its own, so the piece a name stands for is one of the objects its
/// name leads to, not always the last.
///
/// # Cost
/// O(1).
pub(crate) fn cut_from(name: &Name) -> Option<(&Name, &Name)> {
    match name.body() {
        NameBody::Linked { base, link }
            if link.kind() == LinkKind::Piece && matches!(link.key().evidence, Evidence::Around(_)) =>
        {
            Some((base, link.feature()))
        }
        NameBody::Linked { .. }
        | NameBody::Numbered { .. }
        | NameBody::Created { .. }
        | NameBody::Edge { .. }
        | NameBody::Vertex { .. }
        | NameBody::Merged { .. } => None,
    }
}

/// Something that may cut a curve, before it is decided whether it lies on it.
///
/// # Cost
/// Two names and four numbers, 48 bytes.
#[derive(Clone, Debug)]
pub(crate) struct Cutter {
    /// The feature in whose name it cuts, e.g. a sketch with a point on the curve.
    pub(crate) by: Name,
    /// Its own name, the evidence of the pieces it bounds.
    pub(crate) name: Name,
    /// Where it lies in the world.
    pub(crate) at: Vec3,
    /// The tolerance within which it lies there.
    pub(crate) tol: f64,
}

/// Whether the piece with the range `piece` lies in the piece with the range `whole` of the same curve, both bounded by
/// cuts of the curve: whether its middle does. On a curve with a `period` either may run across the start of the range
/// of the curve, so there the middle one period on or back counts as well.
///
/// # Cost
/// O(1).
pub(crate) fn lies_within(piece: (f64, f64), whole: (f64, f64), period: Option<f64>) -> bool {
    let middle = Range::new(piece.0, piece.1).middle();
    let whole = Range::new(whole.0, whole.1);
    [Some(middle), period.map(|p| middle + p), period.map(|p| middle - p)]
        .into_iter()
        .flatten()
        .any(|t| whole.holds(t) == Placement::Within)
}

/// A curve that is cut.
///
/// Invariant: `range` is a valid range of `curve`; `period` is present exactly for a curve that closes in itself
/// without a point where it ends, and is the period of `curve`.
pub(crate) struct CutCurve<'c> {
    /// The curve in the world.
    pub(crate) curve: &'c Curve,
    /// Its range.
    pub(crate) range: (f64, f64),
    /// The tolerance within which the curve lies where it is.
    pub(crate) tol: f64,
    /// The points where the curve ends or is cut already, each with its tolerance.
    pub(crate) ends: Vec<(Vec3, f64)>,
    /// The period of a curve that ends nowhere.
    pub(crate) period: Option<f64>,
    /// From the world into the coordinates of the boxes that rank pieces of equal evidence.
    pub(crate) frame: Transform,
}

/// A piece while the features cut it: its name, its range and the names of what bounds it at its start and its end;
/// none for the whole of a curve that ends nowhere, and no names at an end that has none.
pub(crate) struct Stage {
    /// The name of the piece.
    pub(crate) name: Name,
    /// The start of its range.
    pub(crate) t0: f64,
    /// The end of its range, for a curve with a period possibly beyond the range of the curve by less than the period.
    pub(crate) t1: f64,
    /// The names of what bounds it at its start and at its end.
    pub(crate) ends: Option<[Vec<Name>; 2]>,
}

/// A place where a feature cuts a curve: the parameter, the point of the curve there, the largest tolerance of what
/// lies there and its names.
struct Place {
    t: f64,
    at: Vec3,
    tol: f64,
    names: Vec<Name>,
}

impl CutCurve<'_> {
    /// `stages`, the pieces of the curve so far, along it, cut at what of `cutters` lies on the curve (see the module);
    /// `stages` itself where nothing does.
    ///
    /// # Preconditions
    /// `cutters` stand in the order in which their features cut, those of one feature together.
    ///
    /// # Cost
    /// For n cutters a projection onto the curve each and O(n · log n); per cutter a comparison with every place of the
    /// features before its own; per feature that cuts a box per new piece and a split group.
    pub(crate) fn cut(&self, stages: Vec<Stage>, cutters: &[Cutter]) -> Vec<Stage> {
        let mut stages = stages;
        let mut taken: Vec<Place> = Vec::new();
        for of_feature in cutters.chunk_by(|a, b| a.by == b.by) {
            let places: Vec<Place> = of_feature
                .iter()
                .filter_map(|cutter| {
                    let (t, at) = self.foot(cutter.at, cutter.tol)?;
                    Some(Place {
                        t,
                        at,
                        tol: cutter.tol,
                        names: vec![cutter.name.clone()],
                    })
                })
                .filter(|place| !taken.iter().any(|t| self.is_one_place(t, place)))
                .collect();
            let places = self.merged(places);
            if places.is_empty() {
                continue;
            }
            stages = stages
                .into_iter()
                .flat_map(|stage| self.cut_stage(stage, &places, &of_feature[0].by))
                .collect();
            taken.extend(places);
        }
        stages
    }

    /// Where something at `p` with the tolerance `tol` cuts the curve, the parameter and the point there; none where it
    /// does not lie on the curve or where the curve ends or is cut already. On a curve that ends nowhere the parameter
    /// lies in [t0, t1): the end of its range is its start.
    ///
    /// # Cost
    /// O(ends), and a projection onto the curve where none holds `p`.
    fn foot(&self, p: Vec3, tol: f64) -> Option<(f64, Vec3)> {
        let (t0, t1) = self.range;
        let at_end = |p: Vec3| self.ends.iter().any(|&(end, of_end)| p.coincides(end, of_end + tol));
        if at_end(p) {
            return None;
        }
        let (t, _) = self.curve.project(p, t0, t1);
        let at = self.curve.eval(t);
        if !p.coincides(at, self.tol + tol) || at_end(at) {
            return None;
        }
        // The projection holds its parameter in the closed range; on a curve that ends nowhere its end is its start, at
        // the same point.
        let across = self.period.is_some()
            && compare_exact(
                t,
                t1,
                "a parameter held in a range, at its end exactly where it was held there",
            ) == Ordering::Equal;
        Some((if across { t0 } else { t }, at))
    }

    /// Whether two places are one: they lie within the tolerance of the curve and the larger of their own.
    fn is_one_place(&self, a: &Place, b: &Place) -> bool {
        a.at.coincides(b.at, self.tol + larger_tolerance(a.tol, b.tol))
    }

    /// The places of one feature along the curve, those that are one place merged into one.
    ///
    /// # Cost
    /// O(places · log).
    fn merged(&self, mut places: Vec<Place>) -> Vec<Place> {
        let join = |into: &mut Place, other: Place| {
            into.tol = larger_tolerance(into.tol, other.tol);
            into.names.extend(other.names);
        };
        places.sort_by(|a, b| {
            compare_exact(
                a.t,
                b.t,
                "parameters of projections onto one curve, sorted; places within the tolerance are merged after",
            )
        });
        let mut merged: Vec<Place> = Vec::with_capacity(places.len());
        for place in places {
            match merged.last_mut() {
                Some(last) if self.is_one_place(last, &place) => join(last, place),
                _ => merged.push(place),
            }
        }
        // On a curve that ends nowhere the first and the last place may be one across the start of its range.
        if self.period.is_some() && merged.len() > 1 && self.is_one_place(&merged[0], &merged[merged.len() - 1]) {
            let last = merged.pop().expect("more than one place");
            join(&mut merged[0], last);
        }
        merged
    }

    /// The pieces `stage` is cut into at those of `places`, the places of the feature `by`, that lie inside it, along
    /// it; `stage` itself if none does.
    ///
    /// # Cost
    /// O(places), a box per new piece and a split group.
    fn cut_stage(&self, stage: Stage, places: &[Place], by: &Name) -> Vec<Stage> {
        // The places inside the stage with their parameters in its range, along it: beyond the start of the range of a
        // curve that ends nowhere one period on, so that the places before that start come after those behind it.
        let is_inside = |t: f64| {
            compare_exact(
                t,
                stage.t0,
                "a place against the start of a piece, off it by the tolerance",
            ) == Ordering::Greater
                && compare_exact(
                    t,
                    stage.t1,
                    "a place against the end of a piece, off it by the tolerance",
                ) == Ordering::Less
        };
        let mut inside: Vec<(f64, &Place)> = places
            .iter()
            .filter_map(|place| match &stage.ends {
                None => Some((place.t, place)),
                Some(_) => [Some(place.t), self.period.map(|p| place.t + p)]
                    .into_iter()
                    .flatten()
                    .find(|&t| is_inside(t))
                    .map(|t| (t, place)),
            })
            .collect();
        if inside.is_empty() {
            return vec![stage];
        }
        inside.sort_by(|a, b| {
            compare_exact(
                a.0,
                b.0,
                "parameters of places on one curve, apart by more than the tolerance",
            )
        });
        // The ranges of the new pieces along the stage and what bounds them.
        let mut pieces: Vec<(f64, f64, [Vec<Name>; 2])> = Vec::with_capacity(inside.len() + 1);
        match stage.ends {
            Some([start, end]) => {
                let mut from = (stage.t0, start);
                for &(t, place) in &inside {
                    pieces.push((from.0, t, [from.1, place.names.clone()]));
                    from = (t, place.names.clone());
                }
                pieces.push((from.0, stage.t1, [from.1, end]));
            }
            None => {
                let period = self
                    .period
                    .expect("only the whole of a curve with a period has no ends");
                for (k, &(t, place)) in inside.iter().enumerate() {
                    let (next, after) = match inside.get(k + 1) {
                        Some(&(t, p)) => (t, p),
                        None => (inside[0].0 + period, inside[0].1),
                    };
                    pieces.push((t, next, [place.names.clone(), after.names.clone()]));
                }
            }
        }
        let evidence = pieces
            .iter()
            .map(|(_, _, ends)| Evidence::around(ends.concat()))
            .collect();
        let in_frame = self.curve.transformed(&self.frame);
        let boxes: Vec<Box3> = pieces
            .iter()
            .map(|&(t0, t1, _)| in_frame.bounding_box(t0, t1))
            .collect();
        let group = Arc::new(SplitGroup::ranked(evidence, boxes));
        pieces
            .into_iter()
            .zip(group.keys())
            .map(|((t0, t1, ends), key)| Stage {
                name: Name::linked(
                    stage.name.clone(),
                    Link::new(LinkKind::Piece, by.clone(), key.clone(), Some(Arc::clone(&group))),
                ),
                t0,
                t1,
                ends: Some(ends),
            })
            .collect()
    }
}

impl State {
    /// The pieces of the kind `kind` that lie in the piece named `name`, one of an edge or of a curve of a sketch that
    /// other features cut as well by now (see the module), along the curve; none if the features the name names do not
    /// cut such a piece today, or for a name or a kind that is not one of a piece.
    ///
    /// # Cost
    /// That of finding the piece by its name and of [`CutCurve::cut`] for its curve.
    pub(crate) fn pieces_within(&self, name: &Name, kind: EntityKind) -> Option<Vec<Located>> {
        match kind {
            EntityKind::EdgePiece => self.edge_pieces_within(name),
            EntityKind::SketchPiece => {
                (0..self.sketches().count()).find_map(|s| self.sketch_pieces_within(sketch_index(s), name))
            }
            EntityKind::Body
            | EntityKind::Face
            | EntityKind::Edge
            | EntityKind::Vertex
            | EntityKind::Sketch
            | EntityKind::SketchEntity
            | EntityKind::SketchPoint
            | EntityKind::Region
            | EntityKind::Plane
            | EntityKind::Point
            | EntityKind::Curve
            | EntityKind::CurvePoint => None,
        }
    }

    /// `cutters` and those of the Vertices `vertices` that lie on the curve `cut`, in the order in which they cut it:
    /// by the feature in whose name they do, in the order of the features ([`State::order_of`]); features the state
    /// does not know (those of the definition a mirror image was made of) after them, sketches first and in their
    /// order, then by name. What cuts in the name of one feature keeps its order.
    ///
    /// # Cost
    /// Per Vertex that of telling whether it lies on the curve; per Vertex that does O(nodes of its name · features);
    /// per cutter O(features + sketches).
    pub(crate) fn in_cutting_order(
        &self,
        cut: &CutCurve<'_>,
        mut cutters: Vec<Cutter>,
        vertices: &[VertexId],
    ) -> Vec<Cutter> {
        cutters.extend(vertices.iter().filter_map(|&vertex| {
            let v = self.world().vertex(vertex);
            cut.foot(v.point(), v.tolerance())?;
            // A running feature has not named its Vertices yet.
            let name = v.name()?;
            Some(Cutter {
                by: name.features().into_iter().max_by_key(|f| self.order_of(f))?,
                name: name.clone(),
                at: v.point(),
                tol: v.tolerance(),
            })
        }));
        cutters.sort_by_cached_key(|cutter| {
            let feature = self.order_of(&cutter.by).unwrap_or(usize::MAX);
            let sketch = self.sketches().position(|s| s.name == cutter.by).unwrap_or(usize::MAX);
            (feature, sketch, cutter.by.clone())
        });
        cutters
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_piece_lies_in_another_by_its_middle_also_across_the_start_of_a_closed_curve() {
        assert!(lies_within((1.0, 2.0), (0.0, 3.0), None));
        assert!(!lies_within((3.0, 4.0), (0.0, 3.0), None));
        // Round a curve of period 6: the piece runs on beyond the start of the range, the whole starts there; and the
        // other way round.
        assert!(!lies_within((6.0, 7.0), (0.0, 3.0), None));
        assert!(lies_within((6.0, 7.0), (0.0, 3.0), Some(6.0)));
        assert!(lies_within((0.0, 1.0), (5.0, 8.0), Some(6.0)));
        assert!(!lies_within((3.0, 4.0), (5.0, 8.0), Some(6.0)));
    }

    #[test]
    fn a_name_was_cut_from_the_one_without_its_link_only_where_the_link_is_that_of_a_piece_between_cuts() {
        use pm_naming::Token;
        let line = Name::numbered(None, Token::Line, 1);
        let sketch = Name::numbered(None, Token::Sketch, 1);
        let linked = |kind: LinkKind, evidence: Evidence| {
            let group = Arc::new(SplitGroup::ranked(vec![evidence], vec![Box3::from_point(Vec3::ZERO)]));
            let key = group.keys()[0].clone();
            Name::linked(line.clone(), Link::new(kind, sketch.clone(), key, Some(group)))
        };
        let around = || Evidence::around(vec![Name::numbered(None, Token::SketchPoint, 1)]);
        assert_eq!(cut_from(&linked(LinkKind::Piece, around())), Some((&line, &sketch)));
        assert_eq!(cut_from(&linked(LinkKind::Twin, around())), None);
        assert_eq!(cut_from(&line), None);
    }
}
