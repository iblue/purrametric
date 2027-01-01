//! The face of a side ([`SideFace`]): the ruled side over a boundary edge of a sheet between an image of the edge in
//! front of the sheet and one behind it ([`ruled_side`]), closed at each end of the edge by what links the two images
//! there. It is the side of a wall, which faces away from the sheet, and turned round the step at which a wall on the
//! other side of the edge ends.

use std::cmp::Ordering;

use pm_geometry::{Curve, Line, PCurve, Surface, SurfaceEval};
use pm_naming::Name;
use pm_numerics::{Vec2, Vec3, compare_exact, floored_tolerance, larger_tolerance};
use pm_oriented_geometry::prelude::*;
use pm_topology::{Direction, EdgeId, FaceId, Facing, LaneRef, LaneSpec, LoopSpec, ShellId, VertexId, World};

use super::{SideClosing, SideImage, SideMiss, ruled_side};
use crate::align::chained;

/// An edge that links two images of a boundary edge at one of its ends, by the name `L` its maker has for it: as the
/// way from the image behind to the one in front runs it, with its curve and the range of that.
pub(crate) struct Run<L> {
    pub(crate) link: L,
    pub(crate) direction: Direction,
    pub(crate) curve: Curve,
    pub(crate) range: (f64, f64),
    /// Within which the images of the edges at its two ends meet it: the larger of the tolerances of its two points.
    pub(crate) tol: f64,
}

impl<L> Run<L> {
    /// The straight way from the point `behind` to the point `in_front`, each with its tolerance. None where they
    /// coincide.
    pub(crate) fn straight(link: L, behind: (Vec3, f64), in_front: (Vec3, f64)) -> Option<Run<L>> {
        let (line, length) = Line::from_to(behind.0, in_front.0)?;
        Some(Run {
            link,
            direction: Direction::Along,
            curve: Curve::Line(line),
            range: (0.0, length),
            tol: larger_tolerance(behind.1, in_front.1),
        })
    }
}

/// Why a boundary edge has no side face.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum NoSideFace {
    /// A link at this vertex lies off the side by more than the larger of the tolerances of the edge and of the images
    /// of the vertex it joins, or there is none: those images coincide.
    DoesNotClose(VertexId),
    /// An image of this edge does not lie on the side, the side faces no side of the sheet, or the edge starts and ends
    /// at one vertex that marks a place of it: another edge of the boundary passes it as well, or the edge does not run
    /// on across it ([`pm_topology::EdgeRef::repeats_over_range`]).
    Fails(EdgeId),
}

/// How a surface that stands on the edge of `lane`, one of the lanes of the edge, faces away from the face of the lane:
/// against the direction into that face, at the middle of the edge. Asked with the surface and the place on it over that
/// middle; none where its normal runs across that direction.
pub(crate) fn out_of(lane: LaneRef<'_>) -> impl Fn(&Surface, Vec2) -> Option<Facing> {
    let edge = lane.edge();
    let outwards = -lane.inward((edge.t0() + edge.t1()) / 2.0);
    move |surface, uv| match compare_exact(
        surface.normal(uv.x, uv.y).dot(outwards),
        0.0,
        "the normal of a side surface against the direction out of the sheet, which it runs along or against",
    ) {
        Ordering::Greater => Some(Facing::Outward),
        Ordering::Less => Some(Facing::Inward),
        Ordering::Equal => None,
    }
}

/// The side face at a boundary edge of a sheet, planned. `L`: the name of a link ([`Run`]).
pub(crate) struct SideFace<L> {
    pub(crate) edge: EdgeId,
    /// The direction in which the lane of the edge runs in the sheet as it was given.
    direction: Direction,
    /// Whether each image runs against the edge.
    reversed: [bool; 2],
    surface: Surface,
    facing: Facing,
    /// The curves of the image in front and of the image behind on the surface.
    images: [PCurve; 2],
    /// What closes the side at the vertex the lane of the edge starts at and at the one it ends at: the links from
    /// the image behind to the one in front, with their directions on that way and their curves on the surface; none
    /// for a ring.
    closing: Option<[Vec<(L, Direction, PCurve)>; 2]>,
    /// How far the boundary of the face may lie from the surface.
    pub(crate) deviation: f64,
}

impl<L: Copy> SideFace<L> {
    /// The side face at the boundary edge of `lane`: the ruled side between `images` of the edge, the one in front and
    /// the one behind, closed at each of its vertices by the runs of `closing` from the image behind to the one in
    /// front, asked with the vertex and whether the lane ends there. It faces away from the sheet.
    ///
    /// # Errors
    /// [`NoSideFace`], also where `closing` has no link at a vertex.
    ///
    /// # Cost
    /// That of [`ruled_side`].
    pub(crate) fn plan(
        lane: LaneRef<'_>,
        images: [SideImage<'_>; 2],
        closing: impl Fn(VertexId, bool) -> Option<Vec<Run<L>>>,
    ) -> Result<SideFace<L>, NoSideFace> {
        let edge = lane.edge();
        let fails = NoSideFace::Fails(edge.id());
        let ends = match (edge.start(), edge.end()) {
            // A vertex that marks no place of the edge lies inside the one side of the edge, which is a band: no other
            // edge of the boundary passes it, and the edge runs on across it as a ring does, so that the images of the
            // edge and the side between them close on themselves.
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
        // What closes the side at the vertex the lane starts at and at the one it ends at.
        let mut closed: Vec<(VertexId, Vec<Run<L>>)> = Vec::with_capacity(2);
        if let Some([start, end]) = ends {
            let ordered = match lane.direction() {
                Direction::Along => [start, end],
                Direction::Against => [end, start],
            };
            for (k, vertex) in ordered.into_iter().enumerate() {
                let links = closing(vertex, k == 1).ok_or(NoSideFace::DoesNotClose(vertex))?;
                closed.push((vertex, links));
            }
        }
        let range = (edge.t0(), edge.t1());
        // From the image behind to the one in front.
        let on_images = [images[1], images[0]];
        let runs = || {
            closed
                .iter()
                .flat_map(|(vertex, runs)| runs.iter().map(move |run| (*vertex, run)))
        };
        // A link runs between images of its vertex, which the images of the edge meet within the tolerances of those:
        // that of another edge at the vertex may be coarser than the one of this edge.
        let links: Vec<SideClosing<'_>> = runs()
            .map(|(_, run)| (&run.curve, run.range, larger_tolerance(tol, run.tol)))
            .collect();
        let side = ruled_side(lane, range, &on_images, &links, tol, out_of(lane)).map_err(|miss| match miss {
            SideMiss::Image | SideMiss::Facing => fails,
            SideMiss::Closing(k) => {
                let (vertex, _) = runs().nth(k).expect("one of the links given");
                NoSideFace::DoesNotClose(vertex)
            }
        })?;
        let [at_back, in_front] = side.images;
        let mut on_surface = side.closing.into_iter();
        let closing: Vec<Vec<(L, Direction, PCurve)>> = closed
            .iter()
            .map(|(_, runs)| {
                runs.iter()
                    .map(|run| {
                        let pcurve = on_surface.next().expect("a curve on the side per link given");
                        (run.link, run.direction, pcurve)
                    })
                    .collect()
            })
            .collect();
        Ok(SideFace {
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

    /// The same face turned round: it faces the sheet, and its loops run the other way.
    pub(crate) fn turned(self) -> SideFace<L> {
        SideFace {
            direction: self.direction.reversed(),
            facing: self.facing.reversed(),
            closing: self.closing.map(|[from, to]| [to, from]),
            ..self
        }
    }

    /// Builds the face with the name `name` in `shell`: closes the two images with the links from back to front, in the
    /// order the lane of the edge meets their vertices. `images` are the edges of the image in front and of the one
    /// behind, of a divided one its pieces in the order of its curve. `edge_of` gives the edge of a link.
    ///
    /// # Preconditions
    /// The edges lie where the images and the links they stand for were planned.
    ///
    /// # Cost
    /// O(lanes).
    pub(crate) fn build(
        self,
        world: &mut World,
        shell: ShellId,
        name: Name,
        images: [&[EdgeId]; 2],
        mut edge_of: impl FnMut(&mut World, L) -> EdgeId,
    ) -> FaceId {
        let (direction, reversed) = (self.direction, self.reversed);
        // In its skin the image runs as the lane does, turned where its curve runs against the old one.
        let in_skin = |k: usize| if reversed[k] { direction.reversed() } else { direction };
        let [in_front, at_back] = self.images;
        let lanes_over = |pieces: &[EdgeId], direction: Direction, pcurve: PCurve| {
            let mut lanes: Vec<LaneSpec> = pieces
                .iter()
                .map(|&edge| LaneSpec {
                    edge,
                    direction,
                    pcurve: pcurve.clone(),
                })
                .collect();
            if direction == Direction::Against {
                lanes.reverse();
            }
            lanes
        };
        let front = lanes_over(images[0], in_skin(0).reversed(), in_front);
        let back = lanes_over(images[1], in_skin(1), at_back);
        let loops = match self.closing {
            // Against the lane in front, down at the vertex the lane starts at, with the lane behind, up at the
            // vertex it ends at.
            Some([from, to]) => {
                let mut lanes = front;
                for (link, direction, pcurve) in from.into_iter().rev() {
                    lanes.push(LaneSpec {
                        edge: edge_of(world, link),
                        direction: direction.reversed(),
                        pcurve,
                    });
                }
                lanes.extend(back);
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
            None => [front, back].map(|lanes| LoopSpec { lanes }).to_vec(),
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

#[cfg(test)]
mod tests {
    use pm_analysis::prelude::*;
    use pm_geometry::CurveEval;
    use pm_naming::Token;
    use pm_numerics::Transform;
    use pm_topology::BodyId;

    use super::*;
    use crate::tests::{circle, name, rectangle, sheet};

    /// How far the images of the edges below lie in front of the ground, in mm.
    const HEIGHT: f64 = 2.0;

    /// The side over the first boundary edge of a sheet on the ground up to its image [`HEIGHT`] above it, as it is
    /// planned or turned round, and the direction out of the sheet at the middle of the edge.
    fn side_of(world: &mut World, body: BodyId, is_turned: bool) -> (FaceId, Vec3) {
        let work = world.clone();
        let edge = work.body(body).edges().next().expect("the sheet has edges");
        let lane = edge.lanes().next().expect("an edge of the boundary");
        let range = (edge.t0(), edge.t1());
        let above = edge.curve().transformed(&Transform::from_translation(Vec3::Z * HEIGHT));
        let images = [
            SideImage::keeping(&above, range),
            SideImage::keeping(edge.curve(), range),
        ];
        let at = |vertex: VertexId| work.vertex(vertex).point();
        let side = SideFace::plan(lane, images, |vertex, _| {
            let [low, high] = [0.0, HEIGHT].map(|z| (at(vertex) + Vec3::Z * z, work.vertex(vertex).tolerance()));
            Some(vec![Run::straight(vertex, low, high)?])
        })
        .expect("a side stands on the edge");
        let side = if is_turned { side.turned() } else { side };

        let shell = work.body(body).shells().next().expect("the sheet has a shell").id();
        let mut raised =
            |vertex: Option<VertexId>| vertex.map(|vertex| world.add_vertex(at(vertex) + Vec3::Z * HEIGHT, None, None));
        let tops = edge.ends().map(&mut raised);
        let upper = world.add_edge(above.clone(), range.0, range.1, tops[0], tops[1], None, None);
        let start = edge.start().map(|start| start.id());
        let new = side.build(
            world,
            shell,
            name(Token::Side, 1),
            [&[upper], &[edge.id()]],
            |world, vertex| {
                let top = if start == Some(vertex) { tops[0] } else { tops[1] };
                let (line, length) = Line::from_to(at(vertex), at(vertex) + Vec3::Z * HEIGHT).expect("two points");
                world.add_edge(Curve::Line(line), 0.0, length, Some(vertex), top, None, None)
            },
        );
        let out = -lane.inward((range.0 + range.1) / 2.0);
        (new, out.normalized().expect("the edge has a direction there"))
    }

    #[test]
    fn a_side_faces_away_from_the_sheet_and_turned_round_towards_it() {
        for profile in [rectangle(4.0, 2.0), circle(Vec3::ZERO, 3.0, Direction::Along)] {
            for is_turned in [false, true] {
                let mut world = World::new();
                let body = sheet(&mut world, std::slice::from_ref(&profile));
                let (side, out) = side_of(&mut world, body, is_turned);
                let face = world.face(side);
                // A ring has the band between its two images as its side, each of which is a loop of it.
                let is_ring = profile.corners.is_empty();
                assert_eq!(face.loops().count(), if is_ring { 2 } else { 1 });
                let base = face
                    .lanes()
                    .find(|lane| lane.edge().lanes().count() == 2)
                    .expect("the edge of the sheet bounds the side as well");
                let middle = (base.edge().t0() + base.edge().t1()) / 2.0;
                let expected = if is_turned { -out } else { out };
                assert!(base.normal(middle).dist(expected) < 1e-12, "{is_turned}");
                assert!(
                    world.check_faces(&[side]).is_empty(),
                    "its loops run around it: {is_turned}"
                );
            }
        }
    }

    #[test]
    fn a_side_fails_at_an_edge_without_an_image_and_at_a_vertex_whose_images_coincide() {
        let mut world = World::new();
        let body = sheet(&mut world, &[rectangle(4.0, 2.0)]);
        let edge = world.body(body).edges().next().expect("the sheet has edges");
        let lane = edge.lanes().next().expect("an edge of the boundary");
        let range = (edge.t0(), edge.t1());
        let start = edge.start().expect("a corner of the rectangle").id();
        let itself = [SideImage::keeping(edge.curve(), range); 2];
        let above = |vertex: VertexId, height: f64| {
            let vertex = world.vertex(vertex);
            (vertex.point() + Vec3::Z * height, vertex.tolerance())
        };
        let miss = SideFace::plan(lane, itself, |vertex, _| {
            Some(vec![Run::straight(vertex, above(vertex, 0.0), above(vertex, 0.0))?])
        });
        assert_eq!(miss.err(), Some(NoSideFace::DoesNotClose(start)));
        // An image that turns away from the normals over the edge.
        let askew = edge
            .curve()
            .transformed(&Transform::from_translation(Vec3::new(0.0, 1.0, HEIGHT)));
        let images = [
            SideImage::keeping(&askew, range),
            SideImage::keeping(edge.curve(), range),
        ];
        let miss = SideFace::plan(lane, images, |vertex, _| {
            Some(vec![Run::straight(vertex, above(vertex, 0.0), above(vertex, HEIGHT))?])
        });
        assert!(miss.is_err());
    }

    #[test]
    fn a_link_beside_the_side_closes_it_within_the_larger_tolerance_of_its_points() {
        /// The tolerance of the upper point of each link, coarser than those of the edge and of its vertices, in mm.
        const COARSE: f64 = 1e-4;
        let mut world = World::new();
        let body = sheet(&mut world, &[rectangle(4.0, 2.0)]);
        let edge = world.body(body).edges().next().expect("the sheet has edges");
        let lane = edge.lanes().next().expect("an edge of the boundary");
        let range = (edge.t0(), edge.t1());
        let above = edge.curve().transformed(&Transform::from_translation(Vec3::Z * HEIGHT));
        let images = [
            SideImage::keeping(&above, range),
            SideImage::keeping(edge.curve(), range),
        ];
        let out = -lane
            .inward(range.0)
            .normalized()
            .expect("the edge has a direction there");
        for (share, closes) in [(0.9, true), (1.1, false)] {
            let side = SideFace::plan(lane, images, |vertex, _| {
                let vertex = world.vertex(vertex);
                let foot = vertex.point() + out * (share * COARSE);
                let (low, high) = ((foot, vertex.tolerance()), (foot + Vec3::Z * HEIGHT, COARSE));
                Some(vec![Run::straight(vertex.id(), low, high)?])
            });
            assert_eq!(side.is_ok(), closes, "{share} of the tolerance beside the side");
        }
    }
}
