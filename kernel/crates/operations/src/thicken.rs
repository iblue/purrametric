//! Thickening a sheet: the solid between two skins of it ([`crate::skin`]), the one in front of its faces by `front`
//! and the one behind them by `behind` (a skin at 0 is the sheet itself), closed by a side face per boundary edge:
//! the ruled surface between the two images of the edge, whose lines join the points of equal share of their ranges
//! ([`crate::ruled`]). Where both images are the edge moved along the normal of its face, it is the surface C(t) +
//! s · n(t) that the normal sweeps along the edge; where an image runs on beyond an end of the edge, its lines lean
//! there, and it ends with the line between the images of the vertex.
//!
//! | Of the sheet | What becomes of it |
//! |---|---|
//! | a face | two faces, one per skin; the one behind faces the other way. For a skin at 0 it is the face of the sheet itself |
//! | a boundary edge | a side face between its two images |
//! | a vertex of the boundary | an edge between its two images: the line between them, which has to lie on both side faces beside it |
//! | a vertex of the boundary that only one edge passes, which starts and ends at it and runs on across it: its curves repeat over its range ([`EdgeRef::repeats_over_range`]) | nothing of its own: it marks no place of the edge and lies inside the one side face of that edge, a band between its two images as for a ring |
//! | a vertex of the boundary that only one edge passes, which starts and ends at it and does not run on across it (a corner, or a curve in the parameter plane that jumps at a pole) | not built: the side face would be closed at both ends by the one line between the images of the vertex |
//! | a vertex of the boundary at which an edge between two faces ends that part on the side of a skin | the mitre over that edge ([`Mitre`]), in the plane across it: a face of its own, or part of the side in that plane |
//! | an edge or a vertex inside | nothing of its own: both skins have it |
//!
//! **The side face** is in general a fit of that ruled surface. Special cases, each taken only where its boundary lies
//! on it and it meets the ruled surface where that is measured:
//!
//! | Boundary edge | Side surface |
//! |---|---|
//! | its rulings lie in one plane: a line on a flat face, a circle or a ruling of a cylinder | the plane |
//! | a circle whose normal turns with it about its axis | the cylinder or the cone about that axis |
//! | the normal is the same along it: any edge of a flat face | the extrusion of the edge along the normal |
//!
//! **The end of an edge between two faces that part.** Every point of the wall lies on a normal of the sheet, or over
//! an edge between two faces that part on that side of it, between their normals out to where the two skins meet. At a
//! vertex of the boundary the wall over such an edge ends in the plane across it, in its mitre: between the vertex, the
//! ends of the two normals and the end of the new edge. A line runs from the vertex to the end of each normal, which
//! the side over a boundary edge or the next mitre shares.
//!
//! Plan the skins and sides before assembly. Check the completed boundary for crossings before
//! committing it. A failure leaves the World as it was.

use std::cmp::Ordering;
use std::collections::BTreeSet;

use pm_face_algorithms::FaceAlgorithmsBodyRef;
use pm_geometry::{Curve, CurveEval, Line, PCurve, PCurveEval, Surface, SurfaceEval};
use pm_naming::Name;
use pm_numerics::{
    Comparison, LINEAR_RESOLUTION, Vec2, Vec3, classify, compare_exact, floored_tolerance, larger_tolerance,
    part_bounds,
};
use pm_oriented_geometry::prelude::*;
use pm_topology::{
    BodyId, BodyKind, Direction, EdgeId, EdgeRef, FaceId, Facing, LaneRef, LaneSpec, LoopSpec, ShellId, VertexId, World,
};

use crate::align::chained;
use crate::ruled::{SideClosing, SideEnd, SideImage, SideMiss, on_side, ruled_side};
use crate::skin::{self, FaceImage, Mitre, Plan, Skin, SkinCell, SkinError, SkinFace};

mod centres;
mod turns;

/// Why a sheet has no solid of a thickness.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ThickenError {
    /// A skin of the sheet fails.
    Skin(SkinError),
    /// The line between the two images of the vertex does not lie on a side face beside it: the sides of the solid do
    /// not close there with a straight edge.
    SidesDoNotClose(VertexId),
    /// The side face at the boundary edge cannot be built: the ruled surface along it has no fit, an image of the edge
    /// does not lie on it, or the edge starts and ends at one vertex that marks a place of it: another edge of the
    /// boundary passes the vertex as well, or the edge does not run on across it
    /// ([`EdgeRef::repeats_over_range`]), so that the side would be closed at both ends by the one line between the
    /// images of the vertex.
    SideFails(EdgeId),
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
    /// The edges between the two images of the vertices of the boundary: where side faces that lie on one surface
    /// meet, for [`crate::OperationsWorld::merge_faces_along`].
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

    /// The mitres of the skin at `vertex` ([`Plan::mitres`]); none for the sheet itself.
    fn mitres(&self, vertex: VertexId) -> &'p [Mitre] {
        self.plan.map_or(&[], |plan| plan.mitres(vertex))
    }
}

/// An edge of the wall between two images of a vertex of the boundary of the sheet.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Link {
    /// The line from an image of the vertex behind to one in front, by their indices in front and behind.
    Line(VertexId, [usize; 2]),
    /// A new edge of the skin of a layer (0 in front, 1 behind), by its index among those of the vertex.
    Skin(VertexId, usize, usize),
}

/// A link as a face of the wall runs it: with its direction in the loop of the face, its curve and the range of that.
struct Run {
    link: Link,
    direction: Direction,
    curve: Curve,
    range: (f64, f64),
}

/// The two skins of the sheet, the one in front and the one behind.
struct Layers<'p>([Layer<'p>; 2]);

impl Layers<'_> {
    /// The layer whose skin has mitres at the vertex `vertex` of the boundary (0 in front, 1 behind), over the vertex
    /// itself in the other layer; none where the two sides at the vertex meet in one line.
    ///
    /// # Errors
    /// [`SkinError::VertexSplits`] where a skin splits the vertex without mitres, or has mitres while the other layer
    /// is a skin too: over the vertex the wall in front and the one behind it end in different planes then.
    fn mitred(&self, vertex: VertexId) -> Result<Option<usize>, ThickenError> {
        let splits = Err(ThickenError::Skin(SkinError::VertexSplits(vertex)));
        let Layers(layers) = self;
        if layers
            .iter()
            .any(|layer| layer.plan.is_some_and(|plan| plan.splits(vertex)))
        {
            return splits;
        }
        let mitred = layers.each_ref().map(|layer| !layer.mitres(vertex).is_empty());
        match mitred.iter().position(|&has| has) {
            Some(layer) if layers[1 - layer].plan.is_some() => splits,
            found => Ok(found),
        }
    }

    /// The links around the mitre `mitre` of the layer `layer` at `vertex`, each with its direction on the way: from
    /// the vertex along the line to the first point of the mitre, over its points, and back along the line from the
    /// last.
    fn around(&self, vertex: VertexId, layer: usize, mitre: &Mitre) -> Vec<(Link, Direction)> {
        let plan = self.0[layer].plan.expect("a layer with a mitre is a skin");
        // A line runs from the layer behind to the one in front.
        let (line, away): (fn(usize) -> [usize; 2], Direction) = match layer {
            0 => (|point| [point, 0], Direction::Along),
            _ => (|point| [0, point], Direction::Against),
        };
        let mut at = mitre.points[0];
        let mut links = vec![(Link::Line(vertex, line(at)), away)];
        for &corner in &mitre.edges {
            let (ends, ..) = plan.corner(vertex, corner);
            let (direction, next) = if ends[0] == at {
                (Direction::Along, ends[1])
            } else {
                (Direction::Against, ends[0])
            };
            links.push((Link::Skin(vertex, layer, corner), direction));
            at = next;
        }
        links.push((Link::Line(vertex, line(at)), away.reversed()));
        links
    }

    /// The links that close the side over the boundary edge `edge` at its vertex `vertex`, from the image of the edge
    /// behind to the one in front, each with its direction on that way: the line between the ends of the two images,
    /// or, where the side takes the mitre beside it ([`Mitre::side`]), the way around the mitre. `arrives` tells whether
    /// the lane of the edge in the sheet ends at the vertex or starts there.
    ///
    /// # Errors
    /// Those of [`Layers::mitred`].
    fn closing(
        &self,
        vertex: VertexId,
        edge: EdgeRef<'_>,
        arrives: bool,
    ) -> Result<Vec<(Link, Direction)>, ThickenError> {
        let line = || {
            let ends = self.0.each_ref().map(|layer| layer.end(vertex, edge));
            vec![(Link::Line(vertex, ends), Direction::Along)]
        };
        let Some(layer) = self.mitred(vertex)? else {
            return Ok(line());
        };
        // The faces of the sheet around the vertex run from the boundary edge whose lane arrives to the other.
        let mitres = self.0[layer].mitres(vertex);
        let (mitre, side) = if arrives {
            (mitres.first(), 0)
        } else {
            (mitres.last(), 1)
        };
        let Some(mitre) = mitre.filter(|mitre| mitre.side == Some(side)) else {
            return Ok(line());
        };
        // The image of the edge ends at the tip, the first point of the mitre at the edge that arrives and the last at
        // the other: the way around the mitre is the one over its other points.
        let mut way = self.around(vertex, layer, mitre);
        if arrives {
            way.remove(0);
        } else {
            way.pop();
        }
        // It runs from the vertex to the image where the lane leaves; the image lies in front of the vertex or behind.
        if arrives == (layer == 0) {
            way.reverse();
            for (_, direction) in &mut way {
                *direction = direction.reversed();
            }
        }
        Ok(way)
    }

    /// The link `link` with its direction, its curve and the range of that; none where the two images it joins by a
    /// line coincide.
    fn run(&self, world: &World, (link, direction): (Link, Direction)) -> Option<Run> {
        let (curve, range) = match link {
            Link::Line(vertex, [front, back]) => {
                let (low, high) = (
                    self.0[1].point(world, vertex, back),
                    self.0[0].point(world, vertex, front),
                );
                let (line, length) = Line::from_to(low, high)?;
                (Curve::Line(line), (0.0, length))
            }
            Link::Skin(vertex, layer, corner) => {
                let plan = self.0[layer].plan.expect("a layer with a new edge is a skin");
                let (_, curve, range) = plan.corner(vertex, corner);
                (curve.clone(), range)
            }
        };
        Some(Run {
            link,
            direction,
            curve,
            range,
        })
    }
}

/// The side face at a boundary edge.
struct SidePlan {
    edge: EdgeId,
    /// The direction of the lane of the edge in the sheet as it was given.
    direction: Direction,
    /// Whether each image runs against the original Edge.
    reversed: [bool; 2],
    surface: Surface,
    facing: Facing,
    /// The curves of the image in front and of the image behind on the surface.
    images: [PCurve; 2],
    /// What closes the side at the vertex the lane of the edge starts at and at the one it ends at: the links from
    /// the image behind to the one in front, with their directions on that way and their curves on the surface; none
    /// for a ring.
    closing: Option<[Vec<(Link, Direction, PCurve)>; 2]>,
    /// How far the boundary of the face may lie from the surface.
    deviation: f64,
}

impl SidePlan {
    /// Close the two images with the links from back to front, in the order
    /// the original Lane meets their Vertices. The back skin is reversed. `edge_of` gives the Edge of a link.
    fn build(
        self,
        world: &mut World,
        shell: ShellId,
        name: Name,
        images: [EdgeId; 2],
        mut edge_of: impl FnMut(&mut World, Link) -> EdgeId,
    ) -> FaceId {
        let (direction, reversed) = (self.direction, self.reversed);
        // In its skin the image runs as the lane does, turned where its curve runs against the old one.
        let in_skin = |k: usize| if reversed[k] { direction.reversed() } else { direction };
        let [in_front, at_back] = self.images;
        let front = LaneSpec {
            edge: images[0],
            direction: in_skin(0).reversed(),
            pcurve: in_front,
        };
        let back = LaneSpec {
            edge: images[1],
            direction: in_skin(1),
            pcurve: at_back,
        };
        let loops = match self.closing {
            // Against the lane in front, down at the vertex the lane starts at, with the lane behind, up at the
            // vertex it ends at.
            Some([from, to]) => {
                let mut lanes = vec![front];
                for (link, direction, pcurve) in from.into_iter().rev() {
                    lanes.push(LaneSpec {
                        edge: edge_of(world, link),
                        direction: direction.reversed(),
                        pcurve,
                    });
                }
                lanes.push(back);
                for (link, direction, pcurve) in to {
                    lanes.push(LaneSpec {
                        edge: edge_of(world, link),
                        direction,
                        pcurve,
                    });
                }
                vec![LoopSpec { lanes }]
            }
            // A ring: the band between its two images, each a loop of its own.
            None => [front, back].map(|lane| LoopSpec { lanes: vec![lane] }).to_vec(),
        };
        let loops = loops
            .into_iter()
            .map(|LoopSpec { lanes }| LoopSpec {
                lanes: chained(world, &self.surface, self.facing, lanes),
            })
            .collect();
        world.add_face(shell, self.surface, self.facing, name, None, loops)
    }
}

/// The side face at the boundary edge of `lane` between the two layers ([`SidePlan`]): the ruled side ([`ruled_side`])
/// between `images` of the edge, the one in front and the one behind, closed at each of its vertices by the runs of
/// `closing` from the image behind to the one in front ([`Layers::closing`]), asked with the vertex and whether the lane
/// ends there.
///
/// # Errors
/// Those of `closing`; [`ThickenError::SidesDoNotClose`] where a link at a vertex lies off the side by more than the
/// tolerance; [`SkinError::SideLeans`] where the side leans out of the normals of the sheet;
/// [`ThickenError::SideFails`] where the side faces no side of the sheet, or the edge starts and ends at one
/// vertex that marks a place of it: another edge of the boundary passes it as well, or the edge does not run on across
/// it ([`EdgeRef::repeats_over_range`]).
fn side_plan(
    lane: LaneRef<'_>,
    images: [SideImage<'_>; 2],
    closing: impl Fn(VertexId, bool) -> Result<Vec<Run>, ThickenError>,
) -> Result<SidePlan, ThickenError> {
    let edge = lane.edge();
    let fails = ThickenError::SideFails(edge.id());
    let ends = match (edge.start(), edge.end()) {
        // A vertex that marks no place of the edge lies inside the one side of the edge, which is a band: no other
        // edge of the boundary passes it, and the edge runs on across it as a ring does, so that the images of the edge
        // and the side between them close on themselves.
        (Some(start), Some(end)) if start.id() == end.id() => {
            let alone = start
                .edges()
                .all(|other| other.id() == edge.id() || other.lanes().count() != 1);
            if !(alone && edge.repeats_over_range()) {
                return Err(fails);
            }
            None
        }
        (Some(start), Some(end)) => Some([start.id(), end.id()]),
        _ => None,
    };
    let tol = floored_tolerance(edge.tolerance());
    // What closes the side at the vertex the lane starts at and at the one it ends at, with the end of the edge there.
    let mut closed: Vec<(VertexId, SideEnd, Vec<Run>)> = Vec::with_capacity(2);
    if let Some([start, end]) = ends {
        let ordered = match lane.direction() {
            Direction::Along => [(start, SideEnd::Start), (end, SideEnd::End)],
            Direction::Against => [(end, SideEnd::End), (start, SideEnd::Start)],
        };
        for (k, (vertex, end)) in ordered.into_iter().enumerate() {
            closed.push((vertex, end, closing(vertex, k == 1)?));
        }
    }
    // The range of the edge the side has to hold: that of the edge and of both images, which share its parameter
    // where they are images of it.
    let range = (edge.t0(), edge.t1());
    // From the image behind to the one in front.
    let on_images = [images[1], images[0]];
    let runs = || {
        closed
            .iter()
            .flat_map(|(vertex, end, runs)| runs.iter().map(move |run| (*vertex, *end, run)))
    };
    let links: Vec<SideClosing<'_>> = runs()
        .map(|(_, end, run)| SideClosing {
            curve: &run.curve,
            range: run.range,
            end,
            from: 0,
        })
        .collect();
    // The face faces away from the sheet: against the direction into the face of the edge, at the middle of the side.
    let facing = |surface: &Surface, uv: Vec2| {
        let middle = (range.0 + range.1) / 2.0;
        let outwards = -lane.inward(middle);
        match compare_exact(
            surface.normal(uv.x, uv.y).dot(outwards),
            0.0,
            "the normal of a side surface against the direction out of the sheet, which it runs along or against",
        ) {
            Ordering::Greater => Some(Facing::Outward),
            Ordering::Less => Some(Facing::Inward),
            Ordering::Equal => None,
        }
    };
    let side = ruled_side(lane, range, &on_images, &links, tol, facing).map_err(|miss| match miss {
        SideMiss::Leans => ThickenError::Skin(SkinError::SideLeans(edge.id())),
        SideMiss::Facing => fails,
        SideMiss::Closing(k) => {
            let (vertex, ..) = runs().nth(k).expect("one of the links given");
            ThickenError::SidesDoNotClose(vertex)
        }
    })?;
    let [at_back, in_front] = <[PCurve; 2]>::try_from(side.images).expect("two images");
    let mut on_surface = side.closing.into_iter();
    let closing: Vec<Vec<(Link, Direction, PCurve)>> = closed
        .iter()
        .map(|(_, _, runs)| {
            runs.iter()
                .map(|run| {
                    let pcurve = on_surface.next().expect("a curve on the side per link given");
                    (run.link, run.direction, pcurve)
                })
                .collect()
        })
        .collect();
    Ok(SidePlan {
        edge: edge.id(),
        direction: lane.direction(),
        reversed: images.map(|image| image.is_reversed()),
        surface: side.surface,
        facing: side.facing,
        images: [in_front, at_back],
        closing: <[_; 2]>::try_from(closing).ok(),
        deviation: side.deviation,
    })
}

/// The face of a mitre that no side takes ([`Mitre::side`]), in the plane across the edge it stands at.
struct MitrePlan {
    /// The edge between two faces of the sheet it stands at.
    edge: EdgeId,
    /// The plane; its normal is that of the face, out of the wall.
    surface: Surface,
    /// Its loop, with the curves in the plane.
    lanes: Vec<(Link, Direction, PCurve)>,
}

/// The faces of the mitres at the vertex `vertex` of the boundary that no side takes ([`MitrePlan`]).
///
/// # Errors
/// Those of [`Layers::mitred`]; [`ThickenError::SideFails`] with the edge of a mitre whose boundary does not lie in its
/// plane or encloses no area there.
fn mitre_plans(world: &World, vertex: VertexId, layers: &Layers<'_>) -> Result<Vec<MitrePlan>, ThickenError> {
    let Some(layer) = layers.mitred(vertex)? else {
        return Ok(Vec::new());
    };
    let apex = world.vertex(vertex).point();
    layers.0[layer]
        .mitres(vertex)
        .iter()
        .filter(|mitre| mitre.side.is_none())
        .map(|mitre| {
            let fails = ThickenError::SideFails(mitre.edge);
            let to = |point: usize| layers.0[layer].point(world, vertex, point) - apex;
            // Twice the signed area of the polygon of the vertex and the points, about the normal of the plane, and the
            // length of the rays from the vertex, along which a point off by the resolution changes it.
            let turns = mitre.points.windows(2).fold(0.0, |sum, pair| {
                sum + to(pair[0]).cross(to(pair[1])).dot(mitre.across.frame().z())
            });
            let rays: f64 = mitre.points.iter().map(|&point| to(point).length()).sum();
            let mut links = layers.around(vertex, layer, mitre);
            match classify(turns, LINEAR_RESOLUTION * rays) {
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
            Ok(MitrePlan {
                edge: mitre.edge,
                surface,
                lanes,
            })
        })
        .collect()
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
            centres::through(world, sheet, front, behind, face, &name).ok_or(error)
        }
        result => result,
    }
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
) -> Result<Thickened, ThickenError> {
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
    let layers = Layers(plans.each_ref().map(|plan| Layer { plan: plan.as_ref() }));
    let mut boundary: Vec<EdgeId> = Vec::new();
    let mut sides = Vec::new();
    let mut rim: BTreeSet<VertexId> = BTreeSet::new();
    for &face in &faces {
        for lane in world.face(face).lanes() {
            let edge = lane.edge();
            if edge.lanes().count() == 1 && !boundary.contains(&edge.id()) {
                boundary.push(edge.id());
                let images = [layers.0[0].edge(edge)?, layers.0[1].edge(edge)?];
                let images = images
                    .each_ref()
                    .map(|(curve, range)| SideImage::keeping(curve, *range));
                sides.push(side_plan(lane, images, |vertex, arrives| {
                    layers
                        .closing(vertex, edge, arrives)?
                        .into_iter()
                        .map(|link| layers.run(world, link).ok_or(ThickenError::SidesDoNotClose(vertex)))
                        .collect()
                })?);
                rim.extend([edge.start(), edge.end()].into_iter().flatten().map(|v| v.id()));
            }
        }
    }
    let mut mitres = Vec::new();
    for &vertex in &rim {
        mitres.extend(mitre_plans(world, vertex, &layers)?);
    }
    // Keep the sheet until the complete boundary, including the sides, passes the crossing test.
    let before = world.clone();
    let body_name = world.body(sheet).name().clone();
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
    let edge_in = |skins: &[Option<Skin>], k: usize, edge: EdgeId| {
        skins[k].as_ref().map_or(edge, |skin| {
            skin.edges
                .iter()
                .find(|(old, _)| *old == edge)
                .expect("every edge of the sheet has an image in a skin")
                .1
        })
    };
    let vertex_in = |skins: &[Option<Skin>], k: usize, vertex: VertexId, point: usize| {
        skins[k].as_ref().map_or(vertex, |skin| {
            skin.points
                .iter()
                .find(|(old, _)| *old == (vertex, point))
                .expect("every point of a vertex of the sheet has an image in a skin")
                .1
        })
    };
    // The edges between the images of the vertices of the boundary: the lines between the two layers, each made once,
    // and the new edges of the skins.
    let mut between: Vec<(Link, EdgeId)> = Vec::new();
    let mut edge_of = |world: &mut World, link: Link, tol: f64| {
        if let Some(&(_, edge)) = between.iter().find(|(known, _)| *known == link) {
            return edge;
        }
        match link {
            Link::Line(vertex, [front, back]) => {
                let (low, high) = (vertex_in(&skins, 1, vertex, back), vertex_in(&skins, 0, vertex, front));
                let (line, length) = Line::from_to(world.vertex(low).point(), world.vertex(high).point())
                    .expect("planned between two images apart");
                let edge = world.add_edge(Curve::Line(line), 0.0, length, Some(low), Some(high), Some(tol), None);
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
    let mut made = Vec::with_capacity(sides.len() + mitres.len());
    for side in sides {
        let old = world.edge(side.edge);
        let side_name = name(ThickenCell::Side {
            edge: Some(side.edge),
            name: old.name(),
        });
        let tol = floored_tolerance(larger_tolerance(old.tolerance(), side.deviation));
        let images = [0, 1].map(|k| edge_in(&skins, k, side.edge));
        let edge = side.edge;
        let face = side.build(world, shell, side_name, images, |world, link| edge_of(world, link, tol));
        made.push((face, SkinFace::Step(edge)));
    }
    debug_assert_eq!(made.len(), boundary.len(), "a side face per boundary edge");
    for mitre in mitres {
        let old = world.edge(mitre.edge);
        let mitre_name = name(ThickenCell::Side {
            edge: None,
            name: old.name(),
        });
        let tol = floored_tolerance(old.tolerance());
        let lanes = mitre
            .lanes
            .into_iter()
            .map(|(link, direction, pcurve)| LaneSpec {
                edge: edge_of(world, link, tol),
                direction,
                pcurve,
            })
            .collect();
        let lanes = chained(world, &mitre.surface, Facing::Outward, lanes);
        let loops = vec![LoopSpec { lanes }];
        let face = world.add_face(shell, mitre.surface, Facing::Outward, mitre_name, None, loops);
        made.push((face, SkinFace::Step(mitre.edge)));
    }
    let folded = || between.iter().find_map(|&(_, edge)| folded_faces(world.edge(edge)));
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
            return Ok(Thickened {
                body,
                edges: between
                    .into_iter()
                    .map(|(_, edge)| edge)
                    .filter(|&edge| world.edges().try_get(edge).is_some())
                    .collect(),
            });
        }
        *world = before;
        return Err(ThickenError::Skin(error));
    }
    Ok(Thickened {
        body: solid,
        edges: between.into_iter().map(|(_, edge)| edge).collect(),
    })
}
