//! Thickening a sheet: the solid between two skins of it ([`crate::skin`]), the one in front of its faces by `front`
//! and the one behind them by `behind` (a skin at 0 is the sheet itself), closed by a side face per boundary edge:
//! the surface C(t) + s · n(t) that the normal of the face sweeps along the edge ([`crate::ruled`]).
//!
//! | Of the sheet | What becomes of it |
//! |---|---|
//! | a face | two faces, one per skin; the one behind faces the other way. For a skin at 0 it is the face of the sheet itself |
//! | a boundary edge | a side face between its two images |
//! | a vertex of the boundary | an edge between its two images: the line between them, which has to lie on both side faces beside it |
//! | a vertex of the boundary that only one edge passes, which starts and ends at it and runs on across it: its curves repeat over its range ([`EdgeRef::repeats_over_range`]) | nothing of its own: it marks no place of the edge and lies inside the one side face of that edge, a band between its two images as for a ring |
//! | a vertex of the boundary that only one edge passes, which starts and ends at it and does not run on across it (a corner, or a curve in the parameter plane that jumps at a pole) | not built: the side face would be closed at both ends by the one line between the images of the vertex |
//! | a vertex of the boundary at which an edge between two faces ends that part on the side of a skin | the mitre over that edge ([`Mitre`]), in the plane across it: a face of its own, or part of the side in that plane |
//! | a vertex of the boundary at which an edge between two faces ends that cut into each other on the side of a skin, one of which ends in the plane across it while the other goes on beyond it | the side in that plane ends at what the plane cuts off the skin of the other, and at the normal of the other face at the vertex |
//! | a vertex of the boundary at which the wall over one of two faces that cut into each other ends before the other, beside a side that leans out of the plane across their edge | the side of the face that ends first ends at what it cuts off the skin of the other; from there on the other has its own side, and where the old edge runs on beside it a face over that edge on the surface of its normals ([`OverEdge`]). Where a part of the wall of the first stands free as well, that is a wedge of three faces, which cuts a triangle out of the side of the other ([`Flap`]) |
//! | an edge or a vertex inside | nothing of its own: both skins have it |
//!
//! **The end of an edge between two faces that part.** Every point of the wall lies on a normal of the sheet, or over
//! an edge between two faces that part on that side of it, between their normals out to where the two skins meet. At a
//! vertex of the boundary the wall over such an edge ends in the plane across it, in its mitre: between the vertex, the
//! ends of the two normals and the end of the new edge. A line runs from the vertex to the end of each normal, which
//! the side over a boundary edge or the next mitre shares.
//!
//! **Both skins beside such an edge.** Its faces part in front of the sheet where they cut into each other behind it.
//! The side in the plane across the edge takes what both skins have there, and one line runs along the normal of the
//! other face through the vertex. A mitre that is a face of its own has a corner at the vertex, which that line does
//! not have: beside a second skin it is not built ([`SkinError::VertexSplits`]).
//!
//! **The normal beside a cut.** The side in the plane across the edge stands on the boundary edge of the face that ends
//! there. Where the normal of the other face at the vertex lies as seen from that boundary edge decides:
//!
//! | The line along the normal | The side in the plane |
//! |---|---|
//! | leaves the boundary edge into the side | begins at the vertex and runs along the line |
//! | runs along the boundary edge of the sheet itself (the two faces stand at a right angle) | begins at the end of the line, where the boundary edge is divided: its piece up to there bounds the side over the other boundary edge |
//! | leaves the side on the other side of the face, or ends beyond the boundary edge | the wall over the face that goes on passes the other face there: not covered ([`SkinError::OverlapsAtRim`]) |
//!
//! Plan the skins and sides before assembly. Check the completed boundary for crossings before
//! committing it. A failure leaves the World as it was.

use std::cmp::Ordering;
use std::collections::{BTreeMap, BTreeSet};

use pm_analysis::{AnalysisEdgeRef, AnalysisVertexRef};
use pm_face_algorithms::FaceAlgorithmsBodyRef;
use pm_geometric_algorithms::GeometricAlgorithmsCurve;
use pm_geometry::{Curve, CurveEval, Line, PCurve, PCurveEval, Surface};
use pm_naming::Name;
use pm_numerics::{
    Comparison, LINEAR_RESOLUTION, Vec3, classify, compare_exact, compare_parameters, floored_tolerance,
    larger_tolerance, part_bounds,
};
use pm_oriented_geometry::prelude::*;
use pm_topology::{
    BodyId, BodyKind, Direction, EdgeId, EdgeRef, FaceId, Facing, LaneRef, LaneSpec, LoopSpec, VertexId, World,
};

use crate::align::chained;
use crate::ruled::{NoSideFace, Run, SideClosing, SideFace, SideImage, on_side, out_of, ruled_side};
use crate::skin::{
    self, Closed, FaceImage, Flap, FlapCorner, FlapEdge, FreeEnd, Mitre, OverEdge, Plan, Skin, SkinCell, SkinError,
    SkinFace, Stem,
};
use crate::{EdgePieces, EdgeSplit, OperationsWorld};

mod centres;
mod turns;

/// Why a sheet has no solid of a thickness.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum ThickenError {
    /// A skin of the sheet fails; not with [`SkinError::EdgeLost`] at an edge between two faces, which is
    /// [`ThickenError::FacesPart`].
    Skin(SkinError),
    /// The offsets of the two faces of an edge of the sheet have no edge between them at this thickness
    /// ([`SkinError::EdgeLost`]).
    FacesPart {
        /// The edge between the two faces.
        edge: EdgeId,
        /// Its parameter at the place where the faces turn most against each other: where their offsets part or overlap
        /// most.
        at: f64,
        /// The angle between the normals of the faces there, in rad from 0 to π.
        angle: f64,
    },
    /// An edge between the two images of the vertex does not lie on a side face beside it: an image of a boundary edge
    /// ends there before the normal at its end.
    SidesDoNotClose(VertexId),
    /// The side face at the boundary edge cannot be built: an image of the edge does not lie on the surface that its
    /// normals sweep, or the edge starts and ends at one vertex that marks a place of it: another edge of the
    /// boundary passes the vertex as well, or the edge does not run on across it
    /// ([`EdgeRef::repeats_over_range`]), so that the side would be closed at both ends by the one line between the
    /// images of the vertex.
    SideFails(EdgeId),
}

impl From<NoSideFace> for ThickenError {
    fn from(why: NoSideFace) -> ThickenError {
        match why {
            NoSideFace::DoesNotClose(vertex) => ThickenError::SidesDoNotClose(vertex),
            NoSideFace::Fails(edge) => ThickenError::SideFails(edge),
        }
    }
}

/// What of a thickened sheet gets a name from the caller.
#[derive(Clone, Copy, Debug)]
pub enum ThickenCell<'a> {
    /// The face in front of the face of this name.
    Front(&'a Name),
    /// The face behind the face of this name.
    Behind(&'a Name),
    /// A side face: at the boundary edge `edge` of the sheet, with its name if it has one; where no boundary edge
    /// carries it (a step in a skin, the mitre over an edge between two faces at a vertex of the boundary), at the edge
    /// of this name if there is one.
    Side {
        /// The boundary edge of the sheet the side stands on; none for a step or a mitre.
        edge: Option<EdgeId>,
        /// The name of the edge, if it has one.
        name: Option<&'a Name>,
    },
}

/// A sheet thickened by [`crate::OperationsWorld::thicken`].
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Thickened {
    /// The solid, under the name of the sheet.
    pub body: BodyId,
    /// The new edges between the images of the vertices of the boundary: where side faces that lie on one surface meet,
    /// for [`crate::OperationsWorld::merge_faces_along`]. A piece of an edge of the sheet that bounds a side there is
    /// none of them.
    pub edges: Vec<EdgeId>,
}

/// One skin of the sheet as the sides see it: the image of every edge and vertex of the boundary.
struct Layer<'p> {
    /// The plan of the skin; none for the sheet itself, at the distance 0.
    plan: Option<&'p Plan>,
}

impl<'p> Layer<'p> {
    /// The image of the boundary edge `edge`: its curve, which keeps the parameter of the edge, and the range of the
    /// image on it.
    ///
    /// # Errors
    /// [`SkinError::Collapses`] where the skin draws the edge into a point and keeps no image of it.
    fn edge(&self, edge: EdgeRef<'_>) -> Result<(Curve, (f64, f64)), ThickenError> {
        match self.plan {
            Some(plan) => {
                let (curve, range, reversed) = plan
                    .edge(edge.id())
                    .ok_or(ThickenError::Skin(SkinError::Collapses(edge.id())))?;
                assert!(
                    !reversed,
                    "an edge with one face goes along the normals of the face, and its image keeps its parameter"
                );
                Ok((curve.clone(), range))
            }
            None => Ok((edge.curve().clone(), (edge.t0(), edge.t1()))),
        }
    }

    /// Where the image of `edge` ends at its vertex `vertex`: the index of the point among the images of the vertex.
    /// The sheet itself has one image of each vertex, the vertex.
    ///
    /// # Preconditions
    /// The edge ends at the vertex, and starts and ends at different vertices.
    fn end(&self, vertex: VertexId, edge: EdgeRef<'_>) -> usize {
        let end = usize::from(edge.start().map(|v| v.id()) != Some(vertex));
        self.plan.map_or(0, |plan| plan.end_point(vertex, edge.id(), end).0)
    }

    /// The point `point` of the images of `vertex`.
    fn point(&self, world: &World, vertex: VertexId, point: usize) -> Vec3 {
        match self.plan {
            Some(plan) => plan.point(vertex, point),
            None => world.vertex(vertex).point(),
        }
    }

    /// The tolerance of the point `point` of the images of `vertex`, within which the images of the edges end there.
    fn tolerance(&self, world: &World, vertex: VertexId, point: usize) -> f64 {
        match self.plan {
            Some(plan) => plan.point_tolerance(vertex, point),
            None => world.vertex(vertex).tolerance(),
        }
    }

    /// The mitres of the skin at `vertex` ([`Plan::mitres`]); none for the sheet itself.
    fn mitres(&self, vertex: VertexId) -> &'p [Mitre] {
        self.plan.map_or(&[], |plan| plan.mitres(vertex))
    }

    /// What stands free in the skin at `vertex` ([`Plan::free_end`]); nothing for the sheet itself.
    fn free_end(&self, vertex: VertexId) -> Option<&'p FreeEnd> {
        self.plan.and_then(|plan| plan.free_end(vertex))
    }
}

/// An edge of the wall between two images of a vertex of the boundary of the sheet.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Link {
    /// The line from an image of the vertex behind to one in front, by their indices in front and behind; at a free end
    /// of a skin the curve between the two ([`Layers::stem`]).
    Line(VertexId, [usize; 2]),
    /// A new edge of the skin of a layer (0 in front, 1 behind), by its index among those of the vertex.
    Skin(VertexId, usize, usize),
    /// An edge of the flap at the vertex in the skin of a layer, from the first of its corners to the second.
    Flap(VertexId, usize, FlapEdge),
}

impl Link {
    /// The vertex of the boundary between whose images it runs.
    fn vertex(self) -> VertexId {
        match self {
            Link::Line(vertex, _) | Link::Skin(vertex, ..) | Link::Flap(vertex, ..) => vertex,
        }
    }
}

/// A line along the normal of a vertex of the boundary that runs along a boundary edge of the sheet itself, which is a
/// layer of the wall: the edge is divided at the end of the line, and its piece up to there is the line.
struct AlongRim {
    /// The line ([`Link::Line`]), or the stem of a flap ([`FlapEdge::Stem`]).
    line: Link,
    /// The boundary edge.
    edge: EdgeId,
    /// Whether the edge starts at the vertex; it ends there otherwise.
    starts: bool,
    /// The curve of the edge.
    curve: Curve,
    /// The range of the piece on it, from the vertex to the end of the line or the other way, ascending.
    range: (f64, f64),
}

/// The two skins of the sheet, the one in front and the one behind, and the lines between them that run along an edge
/// of the boundary.
struct Layers<'p> {
    skins: [Layer<'p>; 2],
    along: Vec<AlongRim>,
}

/// Number of equal parts of the line along the normal of a vertex at whose ends [`Layers::along_rim`] compares it with
/// the boundary edge beside it: a boundary edge that leaves the vertex along the line and turns away from it, once or
/// back again, is told from one that runs along it.
const LINE_PLACES: usize = 4;

impl<'p> Layers<'p> {
    /// The skins `plans` of the sheet with the boundary `boundary`, in front and behind; none for the sheet itself.
    ///
    /// # Errors
    /// [`SkinError::VertexSplits`] where the two do not end together at a vertex ([`Layers::end_together`]);
    /// [`SkinError::OverlapsAtRim`] and [`SkinError::Collapses`] of [`Layers::along_rim`].
    ///
    /// # Cost
    /// Per vertex of the boundary beside a cut [`LINE_PLACES`] feet on an image of the boundary edge.
    fn new(world: &World, boundary: &[LaneRef<'_>], plans: [Option<&'p Plan>; 2]) -> Result<Layers<'p>, ThickenError> {
        let mut layers = Layers {
            skins: plans.map(|plan| Layer { plan }),
            along: Vec::new(),
        };
        for lane in boundary {
            let (Some(start), Some(end)) = (lane.start_vertex(), lane.end_vertex()) else {
                continue;
            };
            if start.id() == end.id() {
                continue;
            }
            for (side, vertex) in [end.id(), start.id()].into_iter().enumerate() {
                layers.end_together(vertex)?;
                let found = layers.along_rim(world, vertex, lane.edge(), side)?;
                layers.along.extend(found);
            }
        }
        Ok(layers)
    }

    /// The image of the boundary edge `edge` in the layer `layer` as far as its side goes ([`Layer::edge`]): the edge
    /// of the sheet itself goes without its pieces along a line ([`AlongRim`]).
    ///
    /// # Errors
    /// Those of [`Layer::edge`]; [`SkinError::OverlapsAtRim`] where two such pieces leave nothing between them.
    fn image(&self, layer: usize, edge: EdgeRef<'_>) -> Result<(Curve, (f64, f64)), ThickenError> {
        let (curve, mut range) = self.skins[layer].edge(edge)?;
        if self.skins[layer].plan.is_some() {
            return Ok((curve, range));
        }
        for along in self.along.iter().filter(|along| along.edge == edge.id()) {
            if along.starts {
                range.0 = along.range.1;
            } else {
                range.1 = along.range.0;
            }
            if compare_parameters(range.0, range.1) != Comparison::Less {
                return Err(ThickenError::Skin(SkinError::OverlapsAtRim(along.line.vertex())));
            }
        }
        Ok((curve, range))
    }

    /// Where the line along the normal of the vertex `vertex` that ends the side over the boundary edge `edge` beside a
    /// cut (`side` as in [`Layers::taken`]) runs along that edge of the sheet itself; none where the side ends at no
    /// cut or the line leaves the edge into the side.
    ///
    /// # Errors
    /// [`SkinError::OverlapsAtRim`] with the vertex where the line leaves the side, ends beyond the edge or runs along
    /// the image of the edge in the other skin; those of [`Layer::edge`].
    fn along_rim(
        &self,
        world: &World,
        vertex: VertexId,
        edge: EdgeRef<'_>,
        side: usize,
    ) -> Result<Option<AlongRim>, ThickenError> {
        let is_cut = |layer: &usize| self.taken_mitre(vertex, *layer, side).is_some_and(|mitre| mitre.cut);
        let (layer, line) = if let Some(layer) = [0, 1].into_iter().find(is_cut) {
            let points = [0, 1].map(|layer| self.taken(vertex, layer, side).map_or(0, |(point, _)| point));
            (layer, Link::Line(vertex, points))
        } else if let Some(layer) = self.cut_by_flap(world, vertex, edge) {
            (layer, Link::Flap(vertex, layer, FlapEdge::Stem))
        } else {
            return Ok(None);
        };
        let other = 1 - layer;
        let (rim, range) = self.skins[other].edge(edge)?;
        let (image, _) = self.skins[layer].edge(edge)?;
        let tol = floored_tolerance(larger_tolerance(edge.tolerance(), world.vertex(vertex).tolerance()));
        let Some((way, ends, runs)) = self.line(world, line) else {
            return Err(ThickenError::SidesDoNotClose(vertex));
        };
        // Away from the image in the other layer.
        let ends = if (runs == Direction::Along) == self.leaves_vertex(line) {
            ends
        } else {
            (ends.1, ends.0)
        };
        // Per place on the line its foot on the edge: its parameter, whether the place lies on it, and on which side of
        // the edge, seen towards the image that is cut.
        let places: Vec<(f64, bool, Option<Comparison>)> = part_bounds(ends.0, ends.1, LINE_PLACES)
            .skip(1)
            .map(|at| {
                let place = way.eval(at);
                let (t, _) = rim.project(place, range.0, range.1);
                let foot = rim.eval(t);
                let up = (image.eval(t) - foot).normalized();
                let side = up.map(|up| classify((place - foot).dot(up), tol));
                (t, place.coincides(foot, tol), side)
            })
            .collect();
        let &(at, _, last) = places.last().expect("a line has parts");
        let overlaps = Err(ThickenError::Skin(SkinError::OverlapsAtRim(vertex)));
        if places.iter().all(|&(_, lies_on, _)| lies_on) {
            let inside = compare_parameters(at, range.0) == Comparison::Greater
                && compare_parameters(at, range.1) == Comparison::Less;
            if self.skins[other].plan.is_some() || !inside {
                return overlaps;
            }
            let starts = edge.start().map(|start| start.id()) == Some(vertex);
            return Ok(Some(AlongRim {
                line,
                edge: edge.id(),
                starts,
                curve: rim,
                range: if starts { (range.0, at) } else { (at, range.1) },
            }));
        }
        let leaves = |side: Option<Comparison>| matches!(side, Some(Comparison::Greater | Comparison::Within));
        if last == Some(Comparison::Greater) && places.iter().all(|&(_, _, side)| leaves(side)) {
            return Ok(None);
        }
        overlaps
    }

    /// The layer whose skin has a flap at `vertex` that cuts the side over the boundary edge `edge`: that of the face
    /// that goes on there, not that of the face whose wall the flap belongs to. None where there is none.
    fn cut_by_flap(&self, world: &World, vertex: VertexId, edge: EdgeRef<'_>) -> Option<usize> {
        [0, 1].into_iter().find(|&layer| {
            let flap = self.flap(vertex, layer);
            flap.is_some_and(|flap| world.lane(flap.rim).edge().id() != edge.id())
        })
    }

    /// The flap in the skin of the layer `layer` at `vertex`, if there is one.
    fn flap(&self, vertex: VertexId, layer: usize) -> Option<&'p Flap> {
        self.skins[layer].free_end(vertex)?.flap.as_ref()
    }

    /// Whether `link`, one that ends at the vertex in the sheet itself, runs away from it: a line does where the sheet
    /// lies behind, and a curve of a flap always.
    fn leaves_vertex(&self, link: Link) -> bool {
        matches!(link, Link::Flap(..)) || self.skins[1].plan.is_none()
    }

    /// Checks that the wall in front and the one behind end together at the vertex `vertex` of the boundary: one of
    /// them has no thickness, or no mitre there is a face of its own and no wall ends free, and a side takes a mitre in
    /// both skins or in none.
    ///
    /// # Errors
    /// [`SkinError::VertexSplits`] where they do not.
    fn end_together(&self, vertex: VertexId) -> Result<(), ThickenError> {
        let [front, behind] = &self.skins;
        if front.plan.is_none() || behind.plan.is_none() {
            return Ok(());
        }
        let alone = |layer: &Layer<'_>| {
            let closes = |mitre: &Mitre| mitre.closed == Closed::AtVertex;
            layer.mitres(vertex).iter().any(closes) || layer.free_end(vertex).is_some()
        };
        let taken = [0, 1].map(|layer| [0, 1].map(|side| self.taken(vertex, layer, side).is_some()));
        if alone(front) || alone(behind) || taken[0] != taken[1] {
            return Err(ThickenError::Skin(SkinError::VertexSplits(vertex)));
        }
        Ok(())
    }

    /// The new edges of the layer `layer` around the mitre `mitre` at `vertex`, from the first of its points to the
    /// last, each with its direction on the way.
    fn beside(&self, vertex: VertexId, layer: usize, mitre: &Mitre) -> Vec<(Link, Direction)> {
        let plan = self.skins[layer].plan.expect("a layer with a mitre is a skin");
        let mut at = mitre.points[0];
        mitre
            .edges
            .iter()
            .map(|&corner| {
                let (ends, ..) = plan.corner(vertex, corner);
                let (direction, next) = if ends[0] == at {
                    (Direction::Along, ends[1])
                } else {
                    (Direction::Against, ends[0])
                };
                at = next;
                (Link::Skin(vertex, layer, corner), direction)
            })
            .collect()
    }

    /// The links around the mitre `mitre` of the layer `layer` at `vertex`, each with its direction on the way: from
    /// the vertex along the line to the first point of the mitre, over its points, and back along the line from the
    /// last.
    ///
    /// # Preconditions
    /// The other layer is the sheet itself.
    fn around(&self, vertex: VertexId, layer: usize, mitre: &Mitre) -> Vec<(Link, Direction)> {
        // A line runs from the layer behind to the one in front.
        let (line, away): (fn(usize) -> [usize; 2], Direction) = match layer {
            0 => (|point| [point, 0], Direction::Along),
            _ => (|point| [0, point], Direction::Against),
        };
        let (first, last) = (mitre.points[0], mitre.points[mitre.points.len() - 1]);
        let mut links = vec![(Link::Line(vertex, line(first)), away)];
        links.extend(self.beside(vertex, layer, mitre));
        links.push((Link::Line(vertex, line(last)), away.reversed()));
        links
    }

    /// The mitre of the layer `layer` that the side over the boundary edge at the end `side` of the faces around
    /// `vertex` (0: its lane ends at the vertex, 1: it starts there) takes into its face ([`Closed::BySide`]); none
    /// where it takes none.
    fn taken_mitre(&self, vertex: VertexId, layer: usize, side: usize) -> Option<&'p Mitre> {
        let mitres = self.skins[layer].mitres(vertex);
        let mitre = if side == 0 { mitres.first() } else { mitres.last() };
        mitre.filter(|mitre| mitre.closed == Closed::BySide(side))
    }

    /// The way of a side around the mitre it takes ([`Layers::taken_mitre`], with the same arguments): the point of the
    /// mitre that lies on the normal of the vertex, and the new edges from there to the end of the image of the
    /// boundary edge. None where the side takes none.
    fn taken(&self, vertex: VertexId, layer: usize, side: usize) -> Option<(usize, Vec<(Link, Direction)>)> {
        let mitre = self.taken_mitre(vertex, layer, side)?;
        // The image of the edge ends at the tip: the first point of the mitre at the edge that arrives, the last at the
        // other.
        let mut way = self.beside(vertex, layer, mitre);
        if side == 1 {
            return Some((mitre.points[0], way));
        }
        way.reverse();
        for (_, direction) in &mut way {
            *direction = direction.reversed();
        }
        Some((mitre.points[mitre.points.len() - 1], way))
    }

    /// The links that close the side over the boundary edge `edge` at its vertex `vertex`, from the image of the edge
    /// behind to the one in front, each with its direction on that way: the line between the ends of the two images,
    /// and before and after it the way around the mitre the side takes in a layer ([`Layers::taken`]). A line along the
    /// edge ([`AlongRim`]) is no part of it: the side begins at its end. `arrives` tells whether the lane of the edge
    /// in the sheet ends at the vertex or starts there.
    ///
    /// Where a flap cuts the side ([`Layers::cut_by_flap`]), the way goes around the triangle it cuts out as well, from
    /// the vertex back to it.
    fn closing(&self, world: &World, vertex: VertexId, edge: EdgeRef<'_>, arrives: bool) -> Vec<(Link, Direction)> {
        // The faces of the sheet around the vertex run from the boundary edge whose lane arrives to the other.
        let [(front, up), (back, down)] = [0, 1].map(|layer| {
            self.taken(vertex, layer, usize::from(!arrives))
                .unwrap_or_else(|| (self.skins[layer].end(vertex, edge), Vec::new()))
        });
        let down = down
            .into_iter()
            .rev()
            .map(|(link, direction)| (link, direction.reversed()));
        let mut way = vec![(Link::Line(vertex, [front, back]), Direction::Along)];
        if let Some(layer) = self.cut_by_flap(world, vertex, edge) {
            let around = [
                (FlapEdge::Stem, Direction::Along),
                (FlapEdge::Cut, Direction::Along),
                (FlapEdge::Meeting, Direction::Against),
            ]
            .map(|(edge, direction)| (Link::Flap(vertex, layer, edge), direction));
            if layer == 0 {
                way.splice(0..0, around);
            } else {
                way.extend(around.into_iter().rev().map(|(link, way)| (link, way.reversed())));
            }
        }
        let runs_along = |link: Link| {
            let mut lines = self.along.iter();
            lines.any(|along| along.line == link && along.edge == edge.id())
        };
        way.retain(|&(link, _)| !runs_along(link));
        down.chain(way).chain(up).collect()
    }

    /// The curve that takes the place of the line `link` at a free end of a skin ([`Stem`]), and how it runs: `Along`
    /// from the layer behind to the one in front. None for a line that is one, and for a new edge of a skin.
    fn stem(&self, link: Link) -> Option<(&'p Stem, Direction)> {
        let Link::Line(vertex, points) = link else {
            return None;
        };
        [0, 1].into_iter().find_map(|layer| {
            let stem = &self.skins[layer].free_end(vertex)?.stem;
            // The sheet itself is the other layer: the vertex lies behind the skin in front.
            let direction = if stem.reversed == (layer == 0) {
                Direction::Against
            } else {
                Direction::Along
            };
            (stem.to == points[layer]).then_some((stem, direction))
        })
    }

    /// The curve of the line `link` between two images of a vertex, its range and how it runs, `Along` from the layer
    /// behind to the one in front: that of its stem ([`Layers::stem`]), or straight; that of an edge of a flap, `Along`
    /// as the link runs. None where the images coincide, and for a new edge of a skin.
    fn line(&self, world: &World, link: Link) -> Option<(Curve, (f64, f64), Direction)> {
        if let Some((stem, direction)) = self.stem(link) {
            return Some((stem.curve.clone(), stem.range, direction));
        }
        let (vertex, [front, back]) = match link {
            Link::Line(vertex, points) => (vertex, points),
            Link::Flap(vertex, layer, edge) => {
                let found = &self.flap(vertex, layer)?.edges[edge as usize];
                let direction = if found.reversed {
                    Direction::Against
                } else {
                    Direction::Along
                };
                return Some((found.curve.clone(), found.range, direction));
            }
            Link::Skin(..) => return None,
        };
        let (low, high) = (
            self.skins[1].point(world, vertex, back),
            self.skins[0].point(world, vertex, front),
        );
        let (line, length) = Line::from_to(low, high)?;
        Some((Curve::Line(line), (0.0, length), Direction::Along))
    }

    /// The link `link` with its direction, its curve and the range of that; none where the two images it joins by a
    /// line coincide. A line along an edge of the boundary ([`AlongRim`]) has the curve of that edge and its direction
    /// on it.
    fn run(&self, world: &World, (link, direction): (Link, Direction)) -> Option<Run<Link>> {
        let along = self.along.iter().find(|along| along.line == link);
        let (curve, range, direction) = match (link, along) {
            (_, Some(along)) => {
                let direction = if along.starts == self.leaves_vertex(link) {
                    direction
                } else {
                    direction.reversed()
                };
                (along.curve.clone(), along.range, direction)
            }
            (Link::Line(..) | Link::Flap(..), None) => {
                let (curve, range, runs) = self.line(world, link)?;
                let direction = match runs {
                    Direction::Along => direction,
                    Direction::Against => direction.reversed(),
                };
                (curve, range, direction)
            }
            (Link::Skin(vertex, layer, corner), None) => {
                let plan = self.skins[layer].plan.expect("a layer with a new edge is a skin");
                let (_, curve, range) = plan.corner(vertex, corner);
                (curve.clone(), range, direction)
            }
        };
        let known = |layer: usize, point: usize| self.skins[layer].tolerance(world, link.vertex(), point);
        let [first, second] = match link {
            Link::Line(_, points) => [0, 1].map(|layer| known(layer, points[layer])),
            Link::Skin(vertex, layer, corner) => {
                let plan = self.skins[layer].plan.expect("a layer with a new edge is a skin");
                plan.corner(vertex, corner).0.map(|point| known(layer, point))
            }
            Link::Flap(vertex, layer, edge) => {
                let flap = self.flap(vertex, layer)?;
                edge.corners().map(|corner| {
                    corner.map_or_else(|| world.vertex(vertex).tolerance(), |k| flap.corners[k as usize].1)
                })
            }
        };
        Some(Run {
            link,
            direction,
            curve,
            range,
            tol: larger_tolerance(first, second),
        })
    }
}

/// A face of the wall of its own at a vertex of the boundary: that of a mitre that closes there
/// ([`Closed::AtVertex`]), in the plane across the edge it stands at, or one at a free end of a skin ([`free_ends`]).
struct EndPlan {
    /// The edge of the sheet it stands at, or the face whose image it is a part of.
    of: SkinFace,
    /// The skin it belongs to: 0 in front, 1 behind.
    layer: usize,
    surface: Surface,
    /// How the face, whose normal points out of the wall, lies on it.
    facing: Facing,
    /// Its loop, with the curves on the surface.
    lanes: Vec<(Link, Direction, PCurve)>,
    /// How far they may lie from it.
    deviation: f64,
}

/// The faces of the mitres at the vertex `vertex` of the boundary that close there ([`EndPlan`]).
///
/// # Errors
/// [`ThickenError::SideFails`] with the edge of a mitre whose boundary does not lie in its plane or encloses no area
/// there.
fn mitre_plans(world: &World, vertex: VertexId, layers: &Layers<'_>) -> Result<Vec<EndPlan>, ThickenError> {
    let apex = world.vertex(vertex).point();
    [0, 1]
        .into_iter()
        .flat_map(|layer| {
            layers.skins[layer]
                .mitres(vertex)
                .iter()
                .map(move |mitre| (layer, mitre))
        })
        .filter(|(_, mitre)| mitre.closed == Closed::AtVertex)
        .map(|(layer, mitre)| {
            let fails = ThickenError::SideFails(mitre.edge);
            let points = mitre
                .points
                .iter()
                .map(|&point| layers.skins[layer].point(world, vertex, point));
            let corners: Vec<Vec3> = [apex].into_iter().chain(points).collect();
            let mut links = layers.around(vertex, layer, mitre);
            match mitre.across.turn_of(&corners, LINEAR_RESOLUTION) {
                // Around the normal: the face lies left of its lanes.
                Comparison::Greater => {}
                Comparison::Less => {
                    links.reverse();
                    for (_, direction) in &mut links {
                        *direction = direction.reversed();
                    }
                }
                Comparison::Within => return Err(fails),
            }
            let surface = Surface::Plane(mitre.across);
            let lanes = links
                .into_iter()
                .map(|link| {
                    let run = layers.run(world, link).ok_or(fails)?;
                    let (pcurve, _) = on_side(&surface, &run.curve, run.range, false).ok_or(fails)?;
                    Ok((run.link, run.direction, pcurve))
                })
                .collect::<Result<_, ThickenError>>()?;
            Ok(EndPlan {
                of: SkinFace::Step(mitre.edge),
                layer,
                surface,
                facing: Facing::Outward,
                lanes,
                deviation: 0.0,
            })
        })
        .collect()
}

/// The faces of the wall of their own at the free ends of the skins at the vertex `vertex` of the boundary: the one
/// over the edge ([`OverEdge`]) and those of the flap ([`Flap`]).
///
/// # Errors
/// Those of [`swept_end`].
///
/// # Cost
/// That of [`swept_end`] for up to three faces per skin.
fn free_ends(world: &World, vertex: VertexId, layers: &Layers<'_>) -> Result<Vec<EndPlan>, ThickenError> {
    let mut found = Vec::new();
    for layer in [0, 1] {
        let skin = &layers.skins[layer];
        let Some((plan, free)) = skin.plan.zip(skin.free_end(vertex)) else {
            continue;
        };
        if let Some(OverEdge {
            lane,
            image,
            edge: corner,
        }) = free.over_edge
        {
            // A line runs from the layer behind to the one in front.
            let spoke = |point: usize| match layer {
                0 => (Link::Line(vertex, [point, 0]), Direction::Along),
                _ => (Link::Line(vertex, [0, point]), Direction::Against),
            };
            let (ends, ..) = plan.corner(vertex, corner);
            let away = if ends[0] == image {
                Direction::Along
            } else {
                Direction::Against
            };
            let rim = (Link::Skin(vertex, layer, corner), away);
            let spokes = [spoke(image), spoke(free.stem.to)];
            found.push(swept_end(
                world,
                layers,
                (layer, vertex),
                world.lane(lane),
                rim,
                spokes,
            )?);
        }
        if let Some(flap) = &free.flap {
            let along = |edge: FlapEdge| (Link::Flap(vertex, layer, edge), Direction::Along);
            for (lane, rim, other) in [
                (flap.rim, FlapEdge::Rim, FlapEdge::Meeting),
                (flap.lane, FlapEdge::Edge, FlapEdge::Stem),
            ] {
                let spokes = [along(FlapEdge::Normal), along(other)];
                found.push(swept_end(
                    world,
                    layers,
                    (layer, vertex),
                    world.lane(lane),
                    along(rim),
                    spokes,
                )?);
            }
            // The skin behind is turned around in the wall.
            let mut lanes: Vec<(Link, Direction, PCurve)> = flap
                .skin
                .lanes
                .iter()
                .map(|(edge, direction, pcurve)| {
                    // From the first corner to the second, which the curve may run against.
                    let direction = if flap.edges[*edge as usize].reversed {
                        direction.reversed()
                    } else {
                        *direction
                    };
                    (Link::Flap(vertex, layer, *edge), direction, pcurve.clone())
                })
                .collect();
            let mut facing = flap.skin.facing;
            if layer == 1 {
                facing = facing.reversed();
                lanes.reverse();
                for (_, direction, _) in &mut lanes {
                    *direction = direction.reversed();
                }
            }
            found.push(EndPlan {
                of: SkinFace::Image(flap.skin.face),
                layer,
                surface: flap.skin.surface.clone(),
                facing,
                lanes,
                deviation: 0.0,
            });
        }
    }
    Ok(found)
}

/// A face of three edges at the vertex `vertex` on the surface that the normals of the face of `lane` sweep along its
/// edge up to the skin `layer`: a piece `rim` of the image of that edge from the normal at the vertex on, with its
/// direction that way, and the two curves `spokes` from the vertex to its ends, the normal first, each with its
/// direction away from the vertex. It lies on the ruled side ([`ruled_side`]) between the edge and its image.
///
/// # Errors
/// [`ThickenError::SideFails`] with the edge where that side does not hold the boundary of the face or faces no side.
///
/// # Cost
/// That of [`ruled_side`].
fn swept_end(
    world: &World,
    layers: &Layers<'_>,
    (layer, vertex): (usize, VertexId),
    lane: LaneRef<'_>,
    rim: (Link, Direction),
    spokes: [(Link, Direction); 2],
) -> Result<EndPlan, ThickenError> {
    let edge = lane.edge();
    let fails = ThickenError::SideFails(edge.id());
    let turned = |(link, direction): (Link, Direction)| (link, direction.reversed());
    // In front the wall is bounded against the lane, behind along it.
    let arrives = lane.end_vertex().map(|end| end.id()) == Some(vertex);
    let [normal, other] = spokes;
    let links = if (layer == 0) == arrives {
        [rim, turned(other), normal]
    } else {
        [turned(rim), turned(normal), other]
    };
    let runs = links
        .into_iter()
        .map(|link| layers.run(world, link).ok_or(fails))
        .collect::<Result<Vec<Run<Link>>, ThickenError>>()?;
    let whole = (edge.t0(), edge.t1());
    let images = [
        SideImage::keeping(edge.curve(), whole),
        SideImage::keeping(&runs[0].curve, runs[0].range),
    ];
    let tol = floored_tolerance(edge.tolerance());
    let closing: Vec<SideClosing<'_>> = runs[1..]
        .iter()
        .map(|run| (&run.curve, run.range, larger_tolerance(tol, run.tol)))
        .collect();
    let side = ruled_side(lane, whole, &images, &closing, tol, out_of(lane)).map_err(|_| fails)?;
    let [_, on_image] = side.images;
    let lanes = runs
        .iter()
        .zip([on_image].into_iter().chain(side.closing))
        .map(|(run, pcurve)| (run.link, run.direction, pcurve))
        .collect();
    Ok(EndPlan {
        of: SkinFace::Step(edge.id()),
        layer,
        surface: side.surface,
        facing: side.facing,
        lanes,
        deviation: side.deviation,
    })
}

/// See [`crate::OperationsWorld::thicken`].
pub(crate) fn thicken(
    world: &mut World,
    sheet: BodyId,
    front: f64,
    behind: f64,
    name: impl Fn(ThickenCell<'_>) -> Name,
) -> Result<Thickened, ThickenError> {
    let zero = |d: f64| compare_exact(d, 0.0, "a thickness as given, checked as the precondition") == Ordering::Equal;
    let negative =
        |d: f64| compare_exact(d, 0.0, "a thickness as given, checked as the precondition") == Ordering::Less;
    assert!(
        world.body(sheet).kind() == BodyKind::Sheet,
        "a sheet is thickened, not a solid"
    );
    assert!(
        front.is_finite()
            && behind.is_finite()
            && !negative(front)
            && !negative(behind)
            && !(zero(front) && zero(behind)),
        "a sheet is thickened by finite thicknesses that are not negative and not both zero, got {front} and {behind}"
    );
    match between(world, sheet, front, behind, &name) {
        Err(error @ ThickenError::Skin(SkinError::SurfaceEnds(face))) => {
            centres::through(world, sheet, front, behind, face, &name).unwrap_or(Err(error))
        }
        Err(ThickenError::Skin(error @ SkinError::EdgeLost(edge))) => {
            // The world is unchanged: the edge is still that of the sheet.
            let place = world.edge(edge).sharpest_place(SHARPEST_SEGMENTS);
            Err(
                place.map_or(ThickenError::Skin(error), |(at, angle)| ThickenError::FacesPart {
                    edge,
                    at,
                    angle,
                }),
            )
        }
        result => result.map(|wall| wall.solid),
    }
}

/// Number of equal parts of an edge at whose bounds the angle between its faces is compared for
/// [`ThickenError::FacesPart`]: the place is a mark for the user, so it needs to be right to a small part of the edge
/// only, and a failure may cost these few normals.
const SHARPEST_SEGMENTS: usize = 32;

/// A wall as [`between`] builds it.
struct Wall {
    solid: Thickened,
    /// The edges of the sheet itself that a line runs along ([`AlongRim`]), with the pieces they were divided into.
    divided: Vec<EdgePieces>,
}

/// The pieces of the edge `edge` in the order of its curve, where `divided` holds the edges that were divided: the edge
/// alone where it is none of them.
fn pieces_of(divided: &[EdgePieces], edge: EdgeId) -> Vec<EdgeId> {
    divided
        .iter()
        .find(|divided| divided.edge == edge)
        .map_or_else(|| vec![edge], |divided| divided.pieces.clone())
}

/// Number of equal parts of a line between the images of a vertex at whose bounds [`folded_faces`] compares the faces
/// beside it: two ends and the middle, where the two ruled sides at the vertex differ most and where they are regular.
const FOLD_PARTS: usize = 2;

/// The two faces beside `edge` where they lie on each other along it: at one of its places ([`FOLD_PARTS`]) their
/// normals are opposite within the tolerance of the edge over its length. Two sides of a wall do so at a vertex of the
/// boundary where the rim turns back by a right angle from one face of the sheet and forward by a right angle from the
/// next (the corner of a slot across a bend): both lie in one plane, one facing up and one down, and both cover the
/// triangle at the line between the images of the vertex. No test of pairs of faces apart finds them, since they share
/// that line. None where they open along the whole edge, and for an edge without exactly two lanes.
///
/// # Cost
/// Six normals.
fn folded_faces(edge: EdgeRef<'_>) -> Option<(FaceId, FaceId)> {
    let mut lanes = edge.lanes();
    let (Some(a), Some(b), None) = (lanes.next(), lanes.next(), lanes.next()) else {
        return None;
    };
    let tol = floored_tolerance(edge.tolerance());
    let length = edge.curve().eval(edge.t0()).dist(edge.curve().eval(edge.t1()));
    let folds = part_bounds(edge.t0(), edge.t1(), FOLD_PARTS).any(|t| {
        let [na, nb] = [a, b].map(|lane| lane.face().normal(lane.pcurve().eval(t)));
        na.is_same_direction_within(-nb, length, tol)
    });
    folds.then(|| (a.face().id(), b.face().id()))
}

/// Builds the wall where each boundary Edge has an image of positive length on both skins.
fn between(
    world: &mut World,
    sheet: BodyId,
    front: f64,
    behind: f64,
    name: &impl Fn(ThickenCell<'_>) -> Name,
) -> Result<Wall, ThickenError> {
    let faces: Vec<FaceId> = world.body(sheet).faces().map(|f| f.id()).collect();
    assert!(!faces.is_empty(), "a sheet has a face");
    // The plans of both skins and of every side, before anything changes.
    let plan_of = |distance: f64| -> Result<Option<Plan>, ThickenError> {
        if compare_exact(distance, 0.0, "the signed thickness as given") == Ordering::Equal {
            return Ok(None);
        }
        let plan = skin::planned(world, &faces, &vec![FaceImage::offset(distance); faces.len()])
            .map_err(ThickenError::Skin)?;
        // A skin of no face thickens nothing: where every face vanishes, the first gap is the failure.
        match plan.nothing_left() {
            Some(why) => Err(ThickenError::Skin(why)),
            None => Ok(Some(plan)),
        }
    };
    let plans = [plan_of(front)?, plan_of(-behind)?];
    let boundary: Vec<LaneRef<'_>> = faces
        .iter()
        .flat_map(|&face| world.face(face).lanes())
        .filter(|lane| lane.edge().lanes().count() == 1)
        .collect();
    let layers = Layers::new(world, &boundary, plans.each_ref().map(Option::as_ref))?;
    let mut sides = Vec::with_capacity(boundary.len());
    let mut rim: BTreeSet<VertexId> = BTreeSet::new();
    for &lane in &boundary {
        let edge = lane.edge();
        let images = [layers.image(0, edge)?, layers.image(1, edge)?];
        let images = images
            .each_ref()
            .map(|(curve, range)| SideImage::keeping(curve, *range));
        sides.push(SideFace::plan(lane, images, |vertex, arrives| {
            layers
                .closing(world, vertex, edge, arrives)
                .into_iter()
                .map(|link| layers.run(world, link))
                .collect()
        })?);
        rim.extend(edge.vertices().map(|vertex| vertex.id()));
    }
    let mut ends = Vec::new();
    for &vertex in &rim {
        ends.extend(mitre_plans(world, vertex, &layers)?);
        ends.extend(free_ends(world, vertex, &layers)?);
    }
    // Keep the sheet until the complete boundary, including the sides, passes the crossing test.
    let before = world.clone();
    let body_name = world.body(sheet).name().clone();
    let sources: BTreeMap<FaceId, Name> = faces
        .iter()
        .map(|&face| (face, world.face(face).name().clone()))
        .collect();
    let skins: Vec<Option<Skin>> = plans
        .iter()
        .enumerate()
        .map(|(k, plan)| {
            plan.as_ref().map(|plan| {
                skin::built(world, plan, BodyKind::Sheet, |cell| match cell {
                    SkinCell::Body => body_name.clone(),
                    SkinCell::Face(_, source) if k == 0 => name(ThickenCell::Front(source)),
                    SkinCell::Face(_, source) => name(ThickenCell::Behind(source)),
                    SkinCell::Step(_, source) => name(ThickenCell::Side {
                        edge: None,
                        name: source,
                    }),
                })
            })
        })
        .collect();
    skin::faces_hold(world, skins.iter().flatten()).map_err(ThickenError::Skin)?;
    let layer_body = |k: usize| skins[k].as_ref().map_or(sheet, |skin| skin.body);
    let behind_shells: Vec<_> = world.body(layer_body(1)).shells().map(|shell| shell.id()).collect();
    for shell in behind_shells {
        world.reverse_shell(shell);
    }
    let solid = world.add_body(BodyKind::Solid, body_name);
    let shell = world.add_shell(solid);
    for k in 0..2 {
        let moved: Vec<FaceId> = world.body(layer_body(k)).faces().map(|f| f.id()).collect();
        for face in moved {
            world.move_face(face, shell);
        }
    }
    let vertex_in = |skins: &[Option<Skin>], k: usize, vertex: VertexId, point: usize| {
        skins[k].as_ref().map_or(vertex, |skin| {
            skin.points
                .iter()
                .find(|(old, _)| *old == (vertex, point))
                .expect("every point of a vertex of the sheet has an image in a skin")
                .1
        })
    };
    // The corners of the flaps, which are no points of a skin.
    let mut flaps: Vec<(VertexId, usize, [VertexId; 3])> = Vec::new();
    for &vertex in &rim {
        for layer in [0, 1] {
            if let Some(flap) = layers.flap(vertex, layer) {
                let corners = flap
                    .corners
                    .map(|(point, tol)| world.add_vertex(point, Some(tol), None));
                flaps.push((vertex, layer, corners));
            }
        }
    }
    let flap_corner = |vertex: VertexId, layer: usize, corner: Option<FlapCorner>| {
        corner.map_or(vertex, |corner| {
            let mut known = flaps.iter();
            let found = known.find(|(at, of, _)| (*at, *of) == (vertex, layer));
            found.expect("every flap of the plans has its corners").2[corner as usize]
        })
    };
    // An edge of the sheet itself along which a line runs is divided at the end of the line: its piece up to there is
    // the line, and its side stands on the rest.
    let splits: Vec<(&AlongRim, EdgeSplit)> = layers
        .along
        .iter()
        .map(|along| {
            let end = match along.line {
                Link::Line(vertex, points) => {
                    let layer = usize::from(skins[0].is_none());
                    vertex_in(&skins, layer, vertex, points[layer])
                }
                Link::Flap(vertex, layer, edge) => flap_corner(vertex, layer, edge.corners()[1]),
                Link::Skin(..) => unreachable!("a new edge of a skin runs along no edge of the sheet"),
            };
            let split = EdgeSplit {
                edge: along.edge,
                t: if along.starts { along.range.1 } else { along.range.0 },
                vertex: end,
            };
            (along, split)
        })
        .collect();
    let divided = world.split_edges(&splits.iter().map(|&(_, split)| split).collect::<Vec<_>>());
    let mut along: Vec<(Link, EdgeId)> = Vec::with_capacity(splits.len());
    for &(AlongRim { line, edge, starts, .. }, split) in &splits {
        let pieces = pieces_of(&divided, *edge);
        along.push((*line, if *starts { pieces[0] } else { pieces[pieces.len() - 1] }));
        let deviation = world.vertex(split.vertex).deviation();
        world.vertex_mut(split.vertex).raise_tol(deviation);
    }
    let edge_in = |skins: &[Option<Skin>], k: usize, edge: EdgeId| match &skins[k] {
        Some(skin) => {
            skin.edges
                .iter()
                .find(|(old, _)| *old == edge)
                .expect("every edge of the sheet has an image in a skin")
                .1
        }
        // Of a divided edge the piece along no line.
        None => pieces_of(&divided, edge)
            .into_iter()
            .find(|piece| along.iter().all(|(_, line)| line != piece))
            .expect("a line leaves a piece of its edge"),
    };
    // The edges between the images of the vertices of the boundary: the lines between the two layers, each made once,
    // and the new edges of the skins.
    let mut between: Vec<(Link, EdgeId)> = Vec::new();
    let mut edge_of = |world: &mut World, link: Link, tol: f64| {
        if let Some(&(_, edge)) = along.iter().chain(&between).find(|(known, _)| *known == link) {
            // It lies on the sides over two boundary edges, on each within the tolerance of that one.
            world.edge_mut(edge).raise_tol(tol);
            return edge;
        }
        match link {
            Link::Line(vertex, [front, back]) => {
                let (low, high) = (vertex_in(&skins, 1, vertex, back), vertex_in(&skins, 0, vertex, front));
                let edge = match layers.stem(link) {
                    Some((stem, direction)) => {
                        let (start, end) = match direction {
                            Direction::Along => (low, high),
                            Direction::Against => (high, low),
                        };
                        let (lo, hi) = stem.range;
                        let tol = larger_tolerance(tol, stem.tol);
                        world.add_edge(stem.curve.clone(), lo, hi, Some(start), Some(end), Some(tol), None)
                    }
                    None => {
                        let (line, length) = Line::from_to(world.vertex(low).point(), world.vertex(high).point())
                            .expect("planned between two images apart");
                        world.add_edge(Curve::Line(line), 0.0, length, Some(low), Some(high), Some(tol), None)
                    }
                };
                between.push((link, edge));
                edge
            }
            Link::Flap(vertex, layer, part) => {
                let found = &layers.flap(vertex, layer).expect("planned with a flap").edges[part as usize];
                let [first, second] = part.corners().map(|corner| flap_corner(vertex, layer, corner));
                let (start, end) = if found.reversed {
                    (second, first)
                } else {
                    (first, second)
                };
                let (lo, hi) = found.range;
                let tol = larger_tolerance(tol, found.tol);
                let edge = world.add_edge(found.curve.clone(), lo, hi, Some(start), Some(end), Some(tol), None);
                between.push((link, edge));
                edge
            }
            Link::Skin(vertex, layer, corner) => {
                skins[layer]
                    .as_ref()
                    .and_then(|skin| skin.corners.iter().find(|(key, _)| *key == (vertex, corner)))
                    .expect("a new edge of the vertex in the plan of the skin")
                    .1
            }
        }
    };
    let mut made = Vec::with_capacity(sides.len() + ends.len());
    for side in sides {
        let old = world.edge(side.edge);
        let side_name = name(ThickenCell::Side {
            edge: Some(side.edge),
            name: old.name(),
        });
        let tol = floored_tolerance(larger_tolerance(old.tolerance(), side.deviation));
        let images = [0, 1].map(|k| edge_in(&skins, k, side.edge));
        let edge = side.edge;
        let images = images.each_ref().map(std::slice::from_ref);
        let face = side.build(world, shell, side_name, images, |world, link| edge_of(world, link, tol));
        made.push((face, SkinFace::Step(edge)));
    }
    for end in ends {
        let (end_name, known) = match end.of {
            SkinFace::Step(edge) => {
                let old = world.edge(edge);
                let of = ThickenCell::Side {
                    edge: None,
                    name: old.name(),
                };
                (name(of), old.tolerance())
            }
            SkinFace::Image(face) => {
                let source = &sources[&face];
                let of = if end.layer == 0 {
                    ThickenCell::Front(source)
                } else {
                    ThickenCell::Behind(source)
                };
                (name(of), 0.0)
            }
        };
        let tol = floored_tolerance(larger_tolerance(known, end.deviation));
        let lanes = end
            .lanes
            .into_iter()
            .map(|(link, direction, pcurve)| LaneSpec {
                edge: edge_of(world, link, tol),
                direction,
                pcurve,
            })
            .collect();
        let lanes = chained(world, &end.surface, end.facing, lanes);
        let loops = vec![LoopSpec { lanes }];
        let face = world.add_face(shell, end.surface, end.facing, end_name, None, loops);
        made.push((face, end.of));
    }
    // The lines and the edges of the flaps end at the images of the vertices, which lie on the sides within the
    // tolerances of these only.
    let mut apart = None;
    for &(link, edge) in &between {
        let source = link.vertex();
        let ends: Vec<VertexId> = world.edge(edge).vertices().map(|v| v.id()).collect();
        for vertex in ends {
            let deviation = world.vertex(vertex).deviation();
            let beyond = compare_exact(
                deviation,
                world.tolerance_bound(),
                "a measured deviation against the largest tolerance the world stores, which itself it stores",
            ) == Ordering::Greater;
            if beyond {
                apart = apart.or(Some(source));
            } else {
                world.vertex_mut(vertex).raise_tol(deviation);
            }
        }
    }
    if let Some(vertex) = apart {
        *world = before;
        return Err(ThickenError::SidesDoNotClose(vertex));
    }
    let folded = || {
        along
            .iter()
            .chain(&between)
            .find_map(|&(_, edge)| folded_faces(world.edge(edge)))
    };
    let crossing = world.body(solid).crossing_faces().or_else(folded).map(|(a, b)| {
        let source = |face| {
            made.iter()
                .find(|(id, _)| *id == face)
                .map(|&(_, source)| source)
                .or_else(|| skins.iter().flatten().find_map(|skin| skin.source(face)))
                .unwrap_or(SkinFace::Image(face))
        };
        SkinError::Crosses(source(a), source(b))
    });
    // The bodies the faces came from are empty now, or, where both skins are new, hold the sheet that is used up.
    for skin in skins.iter().flatten() {
        world.remove_body(skin.body);
    }
    world.remove_body(sheet);
    world.regroup_shells(solid);
    if let Some(error) = crossing {
        if faces.len() == 1
            && let Some(body) = turns::unite(world, solid)
        {
            return Ok(Wall {
                solid: Thickened {
                    body,
                    edges: between
                        .into_iter()
                        .map(|(_, edge)| edge)
                        .filter(|&edge| world.edges().try_get(edge).is_some())
                        .collect(),
                },
                divided,
            });
        }
        *world = before;
        return Err(ThickenError::Skin(error));
    }
    Ok(Wall {
        solid: Thickened {
            body: solid,
            edges: between.into_iter().map(|(_, edge)| edge).collect(),
        },
        divided,
    })
}
