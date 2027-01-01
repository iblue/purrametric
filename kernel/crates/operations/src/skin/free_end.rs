//! Where the wall over one face of an edge ends before that over the other: a **free end**.
//!
//! The wall over faces is the union of the points on the normals of each up to the distance. Two faces that cut into
//! each other on that side share a part of it along their edge, up to a vertex of the boundary of the sheet. There the
//! wall over each ends in the side over its own boundary edge, the surface of the normals along that edge. Where a side
//! leans out of the plane across the edge, one wall ends before the other. The face whose wall ends first **stops**,
//! the other **goes on**, and the wall over the one that goes on stands free from there on: it is bounded by the side
//! of the face that stops as far as that reaches, and then by its own.
//!
//! Which face stops is read from the geometry alone ([`leaning_end`]): the image of its boundary edge meets the offset
//! of the other face over that face, while the image of the other boundary edge meets the offset of the first beyond
//! the edge of the first. The point where the image of the boundary edge of the face that stops meets the offset of the
//! other is the end of the new edge, **A**.
//!
//! From A the side over the face that stops cuts the offset of the face that goes on. How the cut ends is told by
//! **X**, the place where the image of the old edge on that offset reaches that side, as seen from the image **I** of
//! the vertex there:
//!
//! | X | What bounds the offset of the face that goes on, from A | What closes the wall |
//! |---|---|---|
//! | together with I: nearer than the shortest edge its tolerance allows | the cut from A to I, whose tolerance takes the distance of X | the line from the vertex to I, between the two sides |
//! | inside the edge | the cut from A to X, then the image of the edge from X to I | a face of its own, the surface of the normals of the face that goes on along the edge, between the vertex, X and I; it meets the side of the face that stops in the curve from the vertex to X |
//! | behind the vertex | the cut from A to P, where the image of the boundary edge of the face that goes on reaches the side; that image ends at P | the curve from the vertex to P, in which the two sides meet |
//!
//! The curve from the vertex to X or P is the **stem**. It lies on the side of the face that stops and on the second
//! surface named by the table.
//!
//! **Both boundary edges lean back.** The image of the edge on the face that stops can reach the side over the other
//! face inside the edge as well, in Y. Then the wall over the face that stops stands free too, close to the vertex: a
//! wedge of it lies beyond the side over the face that goes on, the **flap** ([`Flap`]). With J the image of the vertex
//! on the face that stops and Q the place where the image of its boundary edge reaches that side, between J and A, the
//! flap is bounded by three faces, each a triangle, and by the triangle it cuts out of that side:
//!
//! | Face | Corners |
//! |---|---|
//! | the offset of the face that stops | J, Y, Q |
//! | the side over its boundary edge | the vertex, J, Q |
//! | the surface of its normals along the edge | the vertex, J, Y |
//! | cut out of the side over the face that goes on | the vertex, Y, Q |
//!
//! The flap touches the rest of that wall at the vertex only, so it is no part of the skin of the faces: it closes the
//! wall and leaves a free sheet with a hole ([`Plan::flap`](super::plan::Plan::flap)).
//!
//! The rule holds for either face as the one that stops, and for boundary edges that lean each its own way. What it
//! does not cover is refused at the vertex ([`SkinError::OverlapsAtRim`]):
//!
//! | The end | Why |
//! |---|---|
//! | more than two faces around the vertex | another edge may cross the free part |
//! | neither image of a boundary edge ends over the other face alone, or it is not told within the tolerance | no face stops first |
//! | the wall over the face that stops has a flap and that over the other has no face over the edge, or an edge of the flap is shorter than its tolerance allows, as where both boundary edges lean back alike and Q meets A | the flap meets the rest of the wall in more than the vertex, or is no body |
//! | a point lies beside a side over a curved boundary edge beyond the end of that edge | the side does not run on there |
//! | X or P lies beyond the far end of its edge | the free part reaches past the next vertex |
//! | a surface has no section between two of the points, or two points of a cut are one | the cut has no curve |

use std::cmp::Ordering;
use std::collections::{BTreeMap, BTreeSet};

use pm_geometric_algorithms::{AtDistance, LiftedCurve};
use pm_geometry::{Carrier, Curve, CurveEval, Line, PCurve, Plane, Surface, SurfaceEval};
use pm_numerics::{
    Box2, Comparison, MIN_FEATURE_FACTOR, Vec2, Vec3, classify, compare_exact, compare_parameters,
    compare_with_tolerance, floored_tolerance, larger_tolerance,
};
use pm_oriented_geometry::prelude::*;
use pm_topology::{Direction, EdgeId, FaceId, Facing, LaneId, LaneRef};

use super::SkinError;
use super::edge::image;
use super::gap::{Gaps, Node};
use super::lanes::{Corner, end_of, lane_end, place_of};
use super::mitre::{Closed, Mitre, is_past_end, side_over};
use super::moving::Moving;
use super::plan::{CornerPlan, EdgePlan, FacePlan, Hang, Image, VertexPlan};
use super::step::{OnSurface, Section, section_between, side_region};
use super::vertex::{PlacedEnds, place};
use crate::ruled::{SideImage, side_surface};

/// The free end at a vertex of the boundary, found before any new edge.
///
/// Invariant: `corners` are the open fan around the vertex, in its order; `stops` is 0 or 1. Established by
/// [`leaning_end`].
pub(super) struct LeaningEnd<'w> {
    corners: [Corner<'w>; 2],
    /// The index of the corner whose face stops.
    stops: usize,
    /// The end of the new edge, on the image of the boundary edge of that face.
    end: Vec3,
    /// Its parameter on that image.
    at: f64,
}

/// What stands free at a vertex of the boundary beside the mitre of its [`VertexPlan`], by the table of the module.
pub(crate) struct FreeEnd {
    /// The curve from the vertex along which the side over the face that stops ends.
    pub(crate) stem: Stem,
    /// The face of its own over the edge; none where the two sides meet in the stem.
    pub(crate) over_edge: Option<OverEdge>,
    /// What of the wall over the face that stops stands free as well.
    pub(crate) flap: Option<Flap>,
}

/// The wedge of the wall over the face that stops beyond the side over the other, by the table of the module.
///
/// Invariant: its corners lie apart by more than the shortest edge their tolerance allows, and every edge runs between
/// two of them over an ascending range. Established by [`free_end_plan`].
pub(crate) struct Flap {
    /// J, Y and Q, by [`FlapCorner`], each with its tolerance.
    pub(crate) corners: [(Vec3, f64); 3],
    /// Its edges, by [`FlapEdge`].
    pub(crate) edges: [FlapCurve; 6],
    /// The lanes in the face that stops of its boundary edge and of the edge between the two faces.
    pub(crate) rim: LaneId,
    pub(crate) lane: LaneId,
    /// Its face on the offset of the face that stops.
    pub(crate) skin: FlapSkin,
}

/// A corner of a [`Flap`] besides the vertex.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum FlapCorner {
    /// J, the image of the vertex on the face that stops.
    Image,
    /// Y, where the image of the edge reaches the side over the face that goes on.
    OnEdge,
    /// Q, where the image of the boundary edge reaches it.
    OnRim,
}

/// An edge of a [`Flap`].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum FlapEdge {
    /// From J to Q, on the image of the boundary edge.
    Rim,
    /// From J to Y, on the image of the edge.
    Edge,
    /// From Y to Q, on the offset and the side over the face that goes on.
    Cut,
    /// From the vertex to J.
    Normal,
    /// From the vertex to Y.
    Stem,
    /// From the vertex to Q, in which the two sides meet.
    Meeting,
}

impl FlapEdge {
    /// The corners it runs between; none for the vertex.
    pub(crate) fn corners(self) -> [Option<FlapCorner>; 2] {
        match self {
            FlapEdge::Rim => [Some(FlapCorner::Image), Some(FlapCorner::OnRim)],
            FlapEdge::Edge => [Some(FlapCorner::Image), Some(FlapCorner::OnEdge)],
            FlapEdge::Cut => [Some(FlapCorner::OnEdge), Some(FlapCorner::OnRim)],
            FlapEdge::Normal => [None, Some(FlapCorner::Image)],
            FlapEdge::Stem => [None, Some(FlapCorner::OnEdge)],
            FlapEdge::Meeting => [None, Some(FlapCorner::OnRim)],
        }
    }
}

/// The curve of an edge of a [`Flap`].
pub(crate) struct FlapCurve {
    pub(crate) curve: Curve,
    pub(crate) range: (f64, f64),
    /// Whether it runs from the second corner of the edge to the first ([`FlapEdge::corners`]).
    pub(crate) reversed: bool,
    pub(crate) tol: f64,
}

/// The face of a [`Flap`] on the offset of the face that stops.
pub(crate) struct FlapSkin {
    /// The face that stops.
    pub(crate) face: FaceId,
    pub(crate) surface: Surface,
    /// How the image of the face faces the surface.
    pub(crate) facing: Facing,
    /// Its loop in the skin: the edges in their order, each with its direction from its first corner to its second.
    pub(crate) lanes: [(FlapEdge, Direction, PCurve); 3],
}

/// The curve from a vertex of the boundary to a point of it in the skin ([`FreeEnd::stem`]).
pub(crate) struct Stem {
    /// The point, by its index among those of the vertex.
    pub(crate) to: usize,
    pub(crate) curve: Curve,
    /// The range between the two, ascending.
    pub(crate) range: (f64, f64),
    /// Whether the curve runs from the point to the vertex.
    pub(crate) reversed: bool,
    pub(crate) tol: f64,
}

/// The face over an edge at a free end: on the surface of the normals of the face that goes on, between the stem, the
/// image of the edge and the normal at the vertex.
#[derive(Clone, Copy)]
pub(crate) struct OverEdge {
    /// The lane of the edge in the face that goes on.
    pub(crate) lane: LaneId,
    /// The image of the vertex on that face, by its index among the points of the vertex.
    pub(crate) image: usize,
    /// The new edge from the stem to that image, by its index among those of the vertex: the image of the edge, with
    /// the parameter of the edge.
    pub(crate) edge: usize,
}

/// The free end at the vertex of `node` where the faces of the two `corners` cut into each other, from the points
/// `found` in which the images of their boundary edges meet the offset of the other face, each with its parameter on
/// that image. None where the table of the module names no face that stops first.
///
/// # Preconditions
/// The corners are the open fan around the vertex, in its order.
///
/// # Cost
/// Two feet on images of the boundary edges.
pub(super) fn leaning_end<'w>(
    node: &Node<'_>,
    corners: [&Corner<'w>; 2],
    index: &BTreeMap<FaceId, usize>,
    moving: &[Moving],
    found: [(Vec3, f64); 2],
) -> Option<LeaningEnd<'w>> {
    let rims = rims_of(corners);
    // Each point as seen from the side over the boundary edge of the other face.
    let seen = [0, 1].map(|k| {
        let other = rims[1 - k];
        side_over(node, other, &moving[index[&other.0.face().id()]], found[k].0).map(|(_, side)| side)
    });
    let stops = match seen {
        [Some(Comparison::Greater), Some(Comparison::Less)] => 0,
        [Some(Comparison::Less), Some(Comparison::Greater)] => 1,
        [None, _] | [_, None] | [Some(Comparison::Within), _] | [_, Some(Comparison::Within)] => return None,
        [Some(Comparison::Greater), Some(Comparison::Greater)] | [Some(Comparison::Less), Some(Comparison::Less)] => {
            return None;
        }
    };
    let (end, at) = found[stops];
    let (rim, entering) = rims[stops];
    // The image of the boundary edge holds the point itself, not only where it would run on.
    (is_past_end(rim, entering, at) == Some(false)).then(|| LeaningEnd {
        corners: corners.map(|corner| *corner),
        stops,
        end,
        at,
    })
}

/// The lanes of the boundary edges beside the two corners of an open fan, each with whether it ends at the vertex.
fn rims_of<'w>(corners: [&Corner<'w>; 2]) -> [(LaneRef<'w>, bool); 2] {
    [(corners[0].into, true), (corners[1].out, false)]
}

/// The surface of the normals of a face along one of its edges, as the sections of a free end read it.
struct Side {
    surface: Surface,
    /// The part of it around the vertex, wide enough for the free end.
    region: Box2,
    /// The place of the vertex on it.
    near: Vec2,
    /// Whether the normal of the surface points to the side of the face, not away from it.
    faces_in: bool,
}

impl Side {
    /// The side over the edge of `lane`, which ends at the vertex (`entering`) or starts there, up to its image `image`
    /// on the offset, which keeps the parameter of the edge, known to `tol`, with `room` around its end at the vertex.
    /// None where no surface holds both.
    ///
    /// # Cost
    /// That of [`side_surface`].
    fn over((lane, entering): (LaneRef<'_>, bool), image: &Curve, tol: f64, room: f64) -> Option<Side> {
        let edge = lane.edge();
        let range = (edge.t0(), edge.t1());
        let images = [
            SideImage::keeping(edge.curve(), range),
            SideImage::keeping(image, range),
        ];
        let tol = floored_tolerance(larger_tolerance(edge.tolerance(), tol));
        let side = side_surface(lane, range, &images, &[], tol).ok()?;
        let at = end_of(lane, entering);
        let near = side.feet([at; 2])[0];
        let normal = side.surface.derivatives(near.x, near.y, 1).normal()?;
        let faces_in = compare_exact(
            normal.dot(lane.inward(at)),
            0.0,
            "the side holds the normal of the face and the tangent of the edge, so its normal runs along the direction \
             into the face or against it",
        ) == Ordering::Greater;
        Some(Side {
            region: side_region(&side, [at; 2], room),
            near,
            faces_in,
            surface: side.surface,
        })
    }

    /// On which side of it the point of the curve `on_offset` of the offset `plan` at `t` lies: `Greater` over the
    /// face, `Less` beyond its edge, `Within` on the surface to `tol`. None where the point has no foot on it: beside
    /// the end of a surface that does not run on.
    ///
    /// # Cost
    /// A foot on the surface.
    fn holds(&self, plan: &FacePlan, on_offset: PCurve, t: f64, tol: f64) -> Option<Comparison> {
        let miss = lifted(plan, on_offset).miss(self.itself(), t).ok()?;
        Some(classify(if self.faces_in { miss } else { -miss }, tol))
    }

    /// The surface itself as the place a curve is to reach.
    fn itself(&self) -> AtDistance<'_> {
        AtDistance {
            surface: &self.surface,
            distance: 0.0,
            near: self.near,
        }
    }

    /// Where the curve `on_offset` of the offset `plan` reaches the side, sought from the foot of `from` on it, itself
    /// sought from the parameter `start`: its parameter and the point.
    ///
    /// # Cost
    /// A foot on the curve and one place of it at the side.
    fn reached_by(&self, plan: &FacePlan, on_offset: PCurve, from: Vec3, start: f64) -> Option<(f64, Vec3)> {
        let curve = lifted(plan, on_offset);
        let (near, _) = curve.foot_of(from, start).ok()?;
        let place = curve.reaching(self.itself(), near).ok()?;
        Some((place.t, place.position))
    }

    fn as_surface(&self) -> OnSurface<'_> {
        OnSurface {
            surface: &self.surface,
            region: self.region,
            near: self.near,
        }
    }
}

/// The curve `on_offset` of the offset `plan` as one in space.
fn lifted(plan: &FacePlan, on_offset: PCurve) -> LiftedCurve<'_> {
    LiftedCurve {
        carrier: Carrier {
            surface: &plan.surface,
            pcurve: on_offset,
        },
        lift: 0.0,
    }
}

/// Whether the parameter `t` of the edge of `lane` lies inside it, as seen from the vertex the lane ends at
/// (`entering`) or starts at: `Greater` between its two ends, `Less` beyond the end at the vertex, `Within` at that
/// end. None at the far end and beyond it.
fn inside(lane: LaneRef<'_>, entering: bool, t: f64) -> Option<Comparison> {
    let far = end_of(lane, !entering);
    match is_past_end(lane, entering, t) {
        None => Some(Comparison::Within),
        Some(true) => Some(Comparison::Less),
        Some(false) => {
            let before = match compare_parameters(end_of(lane, entering), far) {
                Comparison::Less => compare_parameters(t, far) == Comparison::Less,
                Comparison::Greater | Comparison::Within => compare_parameters(t, far) == Comparison::Greater,
            };
            before.then_some(Comparison::Greater)
        }
    }
}

/// The new points of the vertex of `node` ([`VertexPlan`]) at the free end `free`, by the table of the module.
///
/// # Preconditions
/// `free` is the end of the vertex ([`leaning_end`]); `faces` (`index` by their IDs) and `edges` are the plans of the
/// same skin.
///
/// # Errors
/// [`SkinError::OverlapsAtRim`] with the vertex where the second table of the module refuses the end;
/// [`SkinError::EdgeLost`] with a new edge that does not run through its end.
///
/// # Cost
/// The sides over the two boundary edges and over the edge ([`side_surface`]), at most three places of a curve on one
/// of them, and two sections ([`section_between`]).
pub(super) fn free_end_plan(
    node: &Node<'_>,
    free: &LeaningEnd<'_>,
    gaps: &Gaps,
    index: &BTreeMap<FaceId, usize>,
    faces: &[(FaceId, FacePlan)],
    edges: &BTreeMap<Image, &EdgePlan>,
    steps: &BTreeSet<EdgeId>,
) -> Result<VertexPlan, SkinError> {
    let refused = SkinError::OverlapsAtRim(node.id());
    let (stops, goes_on) = (free.stops, 1 - free.stops);
    let corners = [&free.corners[0], &free.corners[1]];
    let rims = rims_of(corners);
    // The edge between the two faces, in the loop of each.
    let shared = [(corners[0].out, false), (corners[1].into, true)];
    let plan_of = |k: usize| &faces[index[&corners[k].face]].1;
    let key_of = |k: usize| lane_end(rims[k].0, rims[k].1, steps, gaps);
    let edge = shared[0].0.edge();
    let vertex = edge.curve().eval(end_of(shared[0].0, false));
    let tol = node.tolerance();
    let room = vertex.dist(free.end);

    let side = |k: usize| {
        let plan = edges[&key_of(k).0];
        Side::over(rims[k], &plan.curve, plan.tol, room).ok_or(refused)
    };
    let sides = [side(0)?, side(1)?];
    // The image of the vertex on each face: the end of the image of its boundary edge.
    let image_of_vertex = |k: usize| -> Result<(Vec3, f64), SkinError> {
        let (key, end) = key_of(k);
        let at = edges[&key].own_end(end).ok_or(refused)?;
        Ok((edges[&key].curve.eval(at), at))
    };
    // How near that place and the image of the vertex are one: on the face that goes on where the edge between them
    // would be shorter than its tolerance allows, which the tolerance of the image then takes; on the face that stops,
    // whose image of the vertex is no point of the skin, within the tolerances of the two.
    let mut together = [tol + tol; 2];
    together[goes_on] = MIN_FEATURE_FACTOR * tol;
    // Where the image of the edge on the face `k` reaches the side over the other face, and how that place lies. The
    // image of the vertex tells it where it lies over the other face still: then the place lies behind the vertex,
    // where the curves need not run on to it.
    let reach = |k: usize| -> Result<(Comparison, f64, Vec3), SkinError> {
        let (lane, entering) = shared[k];
        let (side, at) = (&sides[1 - k], end_of(lane, entering));
        let on_offset = plan_of(k).carried(lane.pcurve());
        let (own_image, _) = image_of_vertex(k)?;
        let holds = side.holds(plan_of(k), on_offset.clone(), at, tol).ok_or(refused)?;
        if holds == Comparison::Greater {
            return Ok((Comparison::Less, at, own_image));
        }
        let reached = side
            .reached_by(plan_of(k), on_offset, free.end, at)
            .filter(|&(t, _)| inside(lane, entering, t) == Some(Comparison::Greater));
        let (t, point) = match (reached, holds) {
            (Some(reached), _) => reached,
            // The image of the vertex lies on the side.
            (None, Comparison::Within) => (at, own_image),
            (None, _) => return Err(refused),
        };
        let place = if point.coincides(own_image, together[k]) {
            Comparison::Within
        } else {
            Comparison::Greater
        };
        Ok((place, t, point))
    };
    let (place_of_y, at_y, y) = reach(stops)?;
    let (place_of_x, at_x, x) = reach(goes_on)?;
    let (own_image, own) = image_of_vertex(goes_on)?;

    let mut placed = PlacedEnds::default();
    let key = key_of(stops);
    placed.end(edges[&key.0], key, (free.end, tol), Some(free.at))?;
    let key = corners[0].ends(steps, gaps)[1];
    placed.end(edges[&key.0], key, (free.end, tol), None)?;
    let key = key_of(goes_on);
    let (rim, entering) = rims[goes_on];
    // Where the image of the boundary edge of the face that goes on ends.
    let (rim_end, known, at) = match place_of_x {
        Comparison::Greater => (own_image, tol, own),
        Comparison::Within => (own_image, larger_tolerance(tol, x.dist(own_image)), own),
        Comparison::Less => {
            let on_offset = plan_of(goes_on).carried(rim.pcurve());
            let (t, p) = sides[stops]
                .reached_by(plan_of(goes_on), on_offset, free.end, end_of(rim, entering))
                .ok_or(refused)?;
            if inside(rim, entering, t) != Some(Comparison::Greater) {
                return Err(refused);
            }
            (p, tol, t)
        }
    };
    placed.end(edges[&key.0], key, (rim_end, known), Some(at))?;
    let on = placed.on;
    let mut points = placed.points;
    let [end, rim_end] = [key_of(stops), key_of(goes_on)].map(|key| on[&key].0);
    // Where the cut of the side over the face that stops ends.
    let to = if place_of_x == Comparison::Greater {
        place(&mut points, x, tol)
    } else {
        rim_end
    };
    if to == end || rim_end == end || (place_of_x == Comparison::Greater && to == rim_end) {
        return Err(refused);
    }

    let corner = corners[goes_on];
    let hang = Hang::After(corner.into.id());
    let offset = plan_of(goes_on);
    let on_offset = OnSurface::offset(offset, corner.place());
    let within = larger_tolerance(points[end].1, points[to].1);
    let joined = [points[end].0, points[to].0];
    let cut = section_between(on_offset, &sides[stops].surface, sides[stops].region, joined, within).ok_or(refused)?;
    let mut new = vec![corner_plan([end, to], cut, corner.face, hang)];

    let stem_on = |second: &Side| -> Result<Stem, SkinError> {
        let joined = [vertex, points[to].0];
        let stem = section_between(
            sides[stops].as_surface(),
            &second.surface,
            second.region,
            joined,
            points[to].1,
        )
        .ok_or(refused)?;
        Ok(Stem {
            to,
            curve: stem.curve,
            range: stem.range,
            reversed: stem.reversed,
            tol: stem.tol,
        })
    };
    if place_of_y == Comparison::Greater && place_of_x != Comparison::Greater {
        return Err(refused);
    }
    let around = Around {
        node,
        vertex,
        offset: plan_of(stops),
        rim: (rims[stops], edges[&key_of(stops).0]),
        shared: shared[stops],
        own: &sides[stops],
        other: &sides[goes_on],
        room,
    };
    let free_end = match place_of_x {
        Comparison::Within => None,
        Comparison::Less => Some(FreeEnd {
            stem: stem_on(&sides[goes_on])?,
            over_edge: None,
            flap: None,
        }),
        Comparison::Greater => {
            let (lane, entering) = shared[goes_on];
            let whole = (edge.t0(), edge.t1());
            let pcurve = offset.carried(lane.pcurve());
            let (curve, off) = image(edge.curve(), whole, lane.face().surface(), offset, &pcurve);
            let at_vertex = end_of(lane, entering);
            let (range, ends) = match compare_parameters(at_x, at_vertex) {
                Comparison::Less => ((at_x, at_vertex), [to, rim_end]),
                Comparison::Greater => ((at_vertex, at_x), [rim_end, to]),
                Comparison::Within => return Err(refused),
            };
            let tol = floored_tolerance(larger_tolerance(edge.tolerance(), off));
            let stem = stem_on(&Side::over((lane, entering), &curve, off, room).ok_or(refused)?)?;
            new.push(CornerPlan {
                ends,
                curve,
                range,
                faces: vec![(corner.face, hang, pcurve)],
                steps: Vec::new(),
                tol,
            });
            Some(FreeEnd {
                stem,
                over_edge: Some(OverEdge {
                    lane: lane.id(),
                    image: rim_end,
                    edge: new.len() - 1,
                }),
                flap: match place_of_y {
                    Comparison::Greater => Some(flap(free, &around, (at_y, y), image_of_vertex(stops)?)?),
                    Comparison::Within | Comparison::Less => None,
                },
            })
        }
    };

    let lane = corners[0].out;
    let at = end_of(lane, false);
    let normal = OrientedLaneRef::normal(lane, at);
    let mitre = Mitre {
        edge: edge.id(),
        cut: true,
        across: Plane::across(vertex, -lane.tangent(at), normal).ok_or(refused)?,
        points: if stops == 0 { vec![end, to] } else { vec![to, end] },
        edges: vec![0],
        closed: Closed::BySide(stops),
    };
    Ok(VertexPlan {
        points,
        on,
        corners: new,
        mitres: vec![mitre],
        free_end,
    })
}

/// What [`flap`] reads around a free end.
struct Around<'a, 'w> {
    node: &'a Node<'w>,
    /// The point of the vertex.
    vertex: Vec3,
    /// The offset of the face that stops.
    offset: &'a FacePlan,
    /// The lane of its boundary edge, whether it ends at the vertex, and its image.
    rim: ((LaneRef<'w>, bool), &'a EdgePlan),
    /// The lane of the edge between the two faces in it, and whether it ends at the vertex.
    shared: (LaneRef<'w>, bool),
    /// The side over its boundary edge.
    own: &'a Side,
    /// The side over that of the face that goes on.
    other: &'a Side,
    /// The distance of the end of the new edge from the vertex.
    room: f64,
}

/// The flap at the free end `free` ([`Flap`]) from the parameter and the point of Y on the image of the edge, and from
/// J with its parameter on the image of the boundary edge.
///
/// # Errors
/// [`SkinError::OverlapsAtRim`] with the vertex where Q does not lie between J and A, an edge is shorter than its
/// tolerance allows or has no curve.
///
/// # Cost
/// The side over the edge, a place of a curve on a side, and three sections.
fn flap(
    free: &LeaningEnd<'_>,
    around: &Around<'_, '_>,
    (at_y, y): (f64, Vec3),
    (image_of_vertex, own): (Vec3, f64),
) -> Result<Flap, SkinError> {
    let &Around {
        node,
        vertex,
        offset,
        rim,
        shared,
        own: side,
        other,
        room,
    } = around;
    let refused = SkinError::OverlapsAtRim(node.id());
    let tol = node.tolerance();
    let ((rim, entering), rim_plan) = rim;
    let on_rim = offset.carried(rim.pcurve());
    let (at_q, q) = other
        .reached_by(offset, on_rim.clone(), free.end, end_of(rim, entering))
        .ok_or(refused)?;
    // Q lies between J and A on the image of the boundary edge.
    let order = compare_parameters(own, at_q);
    if order == Comparison::Within || compare_parameters(at_q, free.at) != order {
        return Err(refused);
    }
    let shortest = MIN_FEATURE_FACTOR * tol;
    let apart = |a: Vec3, b: Vec3| compare_with_tolerance(a.dist(b), shortest, tol) == Comparison::Greater;
    let corners = [image_of_vertex, y, q];
    let all_apart = corners.iter().all(|&corner| apart(corner, vertex))
        && apart(image_of_vertex, y)
        && apart(y, q)
        && apart(q, image_of_vertex)
        && apart(q, free.end);
    if !all_apart {
        return Err(refused);
    }
    // A piece of an image from J to the parameter `to`.
    let piece = |curve: Curve, from: f64, to: f64, tol: f64| {
        let reversed = compare_parameters(to, from) == Comparison::Less;
        let range = if reversed { (to, from) } else { (from, to) };
        FlapCurve {
            curve,
            range,
            reversed,
            tol,
        }
    };
    let (lane, lane_entering) = shared;
    let edge = lane.edge();
    let on_edge = offset.carried(lane.pcurve());
    let whole = (edge.t0(), edge.t1());
    let (along_edge, off) = image(edge.curve(), whole, lane.face().surface(), offset, &on_edge);
    let over = Side::over((lane, lane_entering), &along_edge, off, room).ok_or(refused)?;
    let section = |first: OnSurface<'_>, second: &Side, joined: [Vec3; 2]| {
        section_between(first, &second.surface, second.region, joined, tol).ok_or(refused)
    };
    let cut = section(OnSurface::offset(offset, place_of(rim, entering)), other, [y, q])?;
    let on_cut = cut.pcurve.clone();
    let as_curve = |section: Section| FlapCurve {
        curve: section.curve,
        range: section.range,
        reversed: section.reversed,
        tol: section.tol,
    };
    let (normal, length) = Line::from_to(vertex, image_of_vertex).ok_or(refused)?;
    let stem = section(other.as_surface(), &over, [vertex, y])?;
    let meeting = section(side.as_surface(), other, [vertex, q])?;
    let edge_tol = floored_tolerance(larger_tolerance(edge.tolerance(), off));
    // In the skin the loop runs as the lanes of the face do: to J along the lane that arrives, on along the other.
    let lanes = if entering {
        [
            (FlapEdge::Rim, Direction::Against, on_rim),
            (FlapEdge::Edge, Direction::Along, on_edge),
            (FlapEdge::Cut, Direction::Along, on_cut),
        ]
    } else {
        [
            (FlapEdge::Edge, Direction::Against, on_edge),
            (FlapEdge::Rim, Direction::Along, on_rim),
            (FlapEdge::Cut, Direction::Against, on_cut),
        ]
    };
    Ok(Flap {
        corners: corners.map(|corner| (corner, tol)),
        edges: [
            piece(rim_plan.curve.clone(), own, at_q, floored_tolerance(rim_plan.tol)),
            piece(along_edge, end_of(lane, lane_entering), at_y, edge_tol),
            as_curve(cut),
            FlapCurve {
                curve: Curve::Line(normal),
                range: (0.0, length),
                reversed: false,
                tol: floored_tolerance(tol),
            },
            as_curve(stem),
            as_curve(meeting),
        ],
        rim: rim.id(),
        lane: lane.id(),
        skin: FlapSkin {
            face: rim.face().id(),
            surface: offset.surface.clone(),
            facing: offset.facing,
            lanes,
        },
    })
}

/// The new edge `section` between the points `ends`, which it was sought from and to, in the loop of `face` at `hang`.
fn corner_plan([from, to]: [usize; 2], section: Section, face: FaceId, hang: Hang) -> CornerPlan {
    CornerPlan {
        ends: if section.reversed { [to, from] } else { [from, to] },
        curve: section.curve,
        range: section.range,
        faces: vec![(face, hang, section.pcurve)],
        steps: Vec::new(),
        tol: section.tol,
    }
}
