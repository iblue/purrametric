//! True dependencies of queries (`TDD`): a query of a face or an edge of a tool feature that its original sets name
//! together with others, e.g. the side faces swept from the pieces of one entity a crossing entity divides, lists the
//! imprint edge of the piece it depends on. The piece is the stretch of the entity between the vertices that imprint
//! edge names ([`Builder::imprint_edges`]), each at the start or the end of the piece in the direction of the entity.
//! The faces and edges a feature swept from that piece lie over it: seen along the normal of the sketch, a side face
//! has an edge, and a cap edge is an edge, that runs along the entity with its ends where the piece begins and ends.

use std::cmp::Ordering;
use std::collections::BTreeMap;

use pm_geometric_algorithms::prelude::*;
use pm_geometry::CurveEval;
use pm_naming::Name;
use pm_numerics::{Comparison, MAX_LOCAL_TOL, Vec3, compare_exact, compare_with_tolerance};
use pm_sketch::SketchObject;
use pm_topology::EdgeRef;

use super::{Builder, ImprintEdge, TranslationError, describe, kind_of, unsupported};
use crate::featurescript::Expr;

/// The sense of the imprint edge of a true dependency in the disambiguation built to read it: any, since only its
/// piece is asked for, not a side.
const ANY_SENSE: f64 = 1.0;

/// A piece of an entity of a sketch that a true dependency names: the entity, its curve in the coordinates of the
/// sketch, and the vertices of the piece.
struct Piece {
    /// The curve of the entity in the coordinates of the sketch, with its range.
    curve: pm_geometry::Curve,
    t0: f64,
    t1: f64,
    /// The entity is closed (a circle): its range is one period.
    closed: bool,
    /// The frame of the sketch.
    frame: pm_geometry::Frame,
    /// The imprint edge: the entity and the vertices at the ends of the piece.
    edge: ImprintEdge,
}

impl Builder<'_> {
    /// Of the faces (`faces`) or edges `names` that the original sets of a query name, those its true dependency
    /// (`TDD([…])` in `data`) tells: for every imprint edge it lists, they lie over the piece of the edge (see the
    /// module). Without a true dependency all of them.
    ///
    /// # Errors
    /// [`TranslationError::Unsupported`] for a true dependency on another kind of query than an imprint edge; those of
    /// [`Builder::imprint_edges`].
    ///
    /// # Cost
    /// Per name and imprint edge a visit of the edges of the face, each a projection of its two ends onto the curve of
    /// the entity.
    pub(super) fn told_by_dependency(
        &self,
        names: Vec<Name>,
        data: Option<&Expr>,
        faces: bool,
    ) -> Result<Vec<Name>, TranslationError> {
        let Some(Expr::List(items)) = data.and_then(|d| d.get("disambiguationData")) else {
            return Ok(names);
        };
        let mut pieces = Vec::new();
        for item in items {
            let Expr::Call(f, args) = item else {
                continue;
            };
            if f != "TDD" {
                continue;
            }
            for query in args.iter().flat_map(|a| match a {
                Expr::List(list) => list.iter().collect(),
                one => vec![one],
            }) {
                pieces.push(self.dependency_piece(query)?);
            }
        }
        if pieces.is_empty() {
            return Ok(names);
        }
        let world = self.state().world();
        let over = |edge: EdgeRef<'_>| pieces.iter().all(|piece| piece.lies_under(edge));
        Ok(names
            .into_iter()
            .filter(|name| {
                if faces {
                    world
                        .faces()
                        .iter()
                        .find(|(_, f)| f.name() == name)
                        .is_some_and(|(id, _)| world.face(id).edges().any(over))
                } else {
                    world
                        .edges()
                        .iter()
                        .find(|(_, e)| e.name() == Some(name))
                        .is_some_and(|(id, _)| over(world.edge(id)))
                }
            })
            .collect())
    }

    /// The piece an imprint edge of a true dependency names, `makeQuery(id + "F0.imprint", "IMPRINT", EDGE, …)`.
    ///
    /// # Errors
    /// [`TranslationError::Unsupported`] for another query or an imprint edge the sketch does not resolve to one piece;
    /// those of [`Builder::imprint_edges`].
    fn dependency_piece(&self, query: &Expr) -> Result<Piece, TranslationError> {
        let refused = || unsupported(&format!("a true dependency on {}", describe(query)));
        let Expr::Call(f, args) = query else {
            return Err(refused());
        };
        let Some((sketch, "imprint")) = args.first().and_then(Expr::feature_id) else {
            return Err(refused());
        };
        if f != "makeQuery" || kind_of(args) != Some("IMPRINT") {
            return Err(refused());
        }
        let data = Expr::Map(vec![(
            "disambiguationData".to_string(),
            Expr::List(vec![Expr::Call(
                "TD".to_string(),
                vec![Expr::List(vec![Expr::List(vec![
                    query.clone(),
                    Expr::Number(ANY_SENSE),
                ])])],
            )]),
        )]);
        let edges = self
            .imprint_edges(sketch, Some(&data), query, &BTreeMap::new(), &mut BTreeMap::new())?
            .ok_or_else(refused)?;
        let [edge] = <[ImprintEdge; 1]>::try_from(edges).map_err(|_| refused())?;
        let solved = &self.sketch_entry(sketch)?.sketch;
        let Ok(SketchObject::Entity(id)) = solved.object(&edge.entity) else {
            return Err(refused());
        };
        let curve = solved
            .entity_curve(id)
            .map_err(|e| TranslationError::Query(format!("{e:?}")))?
            .ok_or_else(refused)?;
        Ok(Piece {
            curve: curve.curve,
            t0: curve.t0,
            t1: curve.t1,
            closed: curve.closed,
            frame: *solved.frame(),
            edge,
        })
    }
}

impl Piece {
    /// True if `edge`, seen along the normal of the sketch, runs along the entity with its ends where the piece begins
    /// and ends: both ends and the middle of the edge on the curve of the entity, and every vertex of the piece at the
    /// end of the edge where it starts (the start of the piece) or ends (its end) in the direction of the entity. The
    /// edge starts at that one of its ends from which the arc along the entity to the other passes its middle, which
    /// orders the ends of an edge on a closed entity too.
    ///
    /// # Cost
    /// Three projections onto the curve of the entity.
    fn lies_under(&self, edge: EdgeRef<'_>) -> bool {
        let (Some(a), Some(b)) = (edge.start(), edge.end()) else {
            return false;
        };
        let flat = |p: Vec3| {
            let local = self.frame.local(p);
            Vec3::new(local.x, local.y, 0.0)
        };
        let middle = edge.curve().eval(0.5 * (edge.t0() + edge.t1()));
        let (a, b, m) = (flat(a.point()), flat(b.point()), flat(middle));
        let on = |p: Vec3| {
            let (t, distance) = self.curve.project(p, self.t0, self.t1);
            (compare_with_tolerance(distance, 0.0, MAX_LOCAL_TOL) != Comparison::Greater).then_some(t)
        };
        let (Some(ta), Some(tb), Some(tm)) = (on(a), on(b), on(m)) else {
            return false;
        };
        if a.coincides(b, MAX_LOCAL_TOL) {
            return false;
        }
        let (start, end) = if self.passes(ta, tm, tb) { (a, b) } else { (b, a) };
        self.edge.vertices.iter().all(|vertex| {
            let at = if vertex.at_end { end } else { start };
            vertex.points.iter().any(|p| p.coincides(at, MAX_LOCAL_TOL))
        })
    }

    /// True if the way along the entity from the parameter `from` to `to` passes `through`: on an open entity
    /// `from` < `through` < `to`; on a closed one the way runs in the direction of the curve, around its period.
    fn passes(&self, from: f64, through: f64, to: f64) -> bool {
        if self.closed {
            let period = self.t1 - self.t0;
            let ahead = |t: f64| (t - from).rem_euclid(period);
            compare_exact(ahead(through), ahead(to), "parameters of one curve, ordered along it") == Ordering::Less
        } else {
            compare_exact(from, through, "parameters of one curve, ordered along it") == Ordering::Less
                && compare_exact(through, to, "parameters of one curve, ordered along it") == Ordering::Less
        }
    }
}

#[cfg(test)]
mod tests {
    use std::f64::consts::{PI, TAU};

    use pm_geometry::{Circle, Curve, Frame, Line};

    use super::super::tests::{ALL_REGIONS, assert_volumes, extrude, translate};
    use super::*;

    /// A piece without vertices on `curve` over [t0, t1].
    fn piece(curve: Curve, t0: f64, t1: f64, closed: bool) -> Piece {
        Piece {
            curve,
            t0,
            t1,
            closed,
            frame: Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel"),
            edge: ImprintEdge {
                entity: Name::numbered(None, pm_naming::Token::Line, 1),
                side: pm_naming::RegionSide::Left,
                vertices: Vec::new(),
                missing_vertex: false,
            },
        }
    }

    #[test]
    fn the_way_along_an_entity_passes_its_middle_in_the_direction_of_the_curve() {
        let line = piece(Curve::Line(Line::new(Vec3::ZERO, Vec3::X)), 0.0, 10.0, false);
        assert!(line.passes(2.0, 3.0, 5.0));
        assert!(!line.passes(5.0, 3.0, 2.0), "against the line");
        let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
        let circle = piece(Curve::Circle(Circle::new(frame, 1.0)), 0.0, TAU, true);
        // From 3π/2 around past 0 to π/2 runs through 0, not through π.
        assert!(circle.passes(1.5 * PI, 0.1, 0.5 * PI));
        assert!(!circle.passes(1.5 * PI, PI, 0.5 * PI));
        assert!(circle.passes(0.5 * PI, PI, 1.5 * PI));
    }

    #[test]
    fn a_true_dependency_on_a_piece_tells_the_cap_edge_swept_from_it() {
        // Two rectangles on the line E0 along x from 0 to 20: from 0 to 5 (E4 up at x = 5) and from 12 to 20 (E7 up at
        // x = 12), each extruded by 2. The top edges along E0 are two pieces of it; the true dependency on the piece
        // that ends at E4 tells the left one, whose round of radius 1 takes (1 − π/4) · 5 off its block.
        let line = |id: &str, a: (f64, f64), b: (f64, f64)| {
            format!(
                "skLineSegment(sketch, \"{id}\", {{\"start\": v({:?}, {:?}) * mm, \"end\": v({:?}, {:?}) * mm}});",
                a.0, a.1, b.0, b.1
            )
        };
        let sketch = [
            "var sketch = newSketch(context, id + \"F0\", \
             {\"sketchPlane\" : qUnion([qCreatedBy(makeId(\"Top.planeOp\"), FACE)])});"
                .to_string(),
            line("E0", (0.0, 0.0), (20.0, 0.0)),
            line("E4", (5.0, 0.0), (5.0, 10.0)),
            line("E5", (5.0, 10.0), (0.0, 10.0)),
            line("E6", (0.0, 10.0), (0.0, 0.0)),
            line("E7", (12.0, 0.0), (12.0, 10.0)),
            line("E8", (12.0, 10.0), (20.0, 10.0)),
            line("E9", (20.0, 10.0), (20.0, 0.0)),
            "skSolve(sketch);".to_string(),
        ]
        .join("\n");
        let piece = "makeQuery(id + \"F0.imprint\", \"IMPRINT\", EDGE, {\"disambiguationData\" : [TD([[makeQuery(id + \
                     \"F0.imprint\", \"INTERSECT\", VERTEX, {\"derivedFrom\" : [sQuery(id + \"F0.wireOp\", EDGE, \"E0\"), \
                     sQuery(id + \"F0.wireOp\", EDGE, \"E4\")]}), 1.0]])], \"derivedFrom\" : sQuery(id + \"F0.wireOp\", \
                     EDGE, \"E0\")})";
        let edge = format!(
            "makeQuery(id + \"F1.opExtrude\", \"CAP_EDGE\", EDGE, {{\"disambiguationData\" : [OSD([sQuery(id + \
             \"F0.wireOp\", EDGE, \"E0\")]), TDD([{piece}])], \"isStart\" : false}})"
        );
        let program = format!(
            "{sketch}\n{}\nfillet(context, id + \"F2\", {{\"entities\" : qUnion([{edge}]), \"radius\" : 1 * mm}});",
            extrude("F1", ALL_REGIONS, 2.0)
        );
        let translation = translate(&program).expect("translated");
        assert!(
            translation.result.is_ok(),
            "{:?}",
            translation.result.as_ref().err().map(|f| &f.error)
        );
        assert_volumes(&translation, &[100.0 - 5.0 * (1.0 - PI / 4.0), 160.0]);
    }
}
