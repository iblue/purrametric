//! The sheet the image of a patch is made of ([`Sheet`]): its faces on their own surfaces, cut off from the faces
//! beside them and run on as far as their images reach.
//!
//! An edge that holds two faces of the patch together stays their common edge, and at a vertex at which the patch ends
//! it runs on along both. The lanes of a loop between two such edges are free ([`Stretch`]): of the boundary of the
//! image there it is known only that it lies beyond every point at which another image is met. So a stretch that needs
//! more of its surface is led around all of these points, by straight sides in the parameter plane:
//!
//! | Lanes of a free stretch | What bounds the face there |
//! |---|---|
//! | the image beside each is met before it | the lanes |
//! | lanes that follow each other, beyond each of which, or straight over it, an image is met | the convex hull of the lanes and of the points met, from the start of the first to the end of the last |
//! | the same, where the hull goes around their start or end and the edge that holds there does not run on out of the face: they turn by more than half a turn from there on | a line around the points in the order of the lanes that turns to the left alone ([`left_turns`]) |
//! | all of them, and they close in one vertex around a hole of the face | nothing: the image covers the hole |
//! | the one beside an edge that holds and runs on out of the face there | the hull as well, from the new end of that edge; not around what lies on the edge as it runs on, or beyond it: the image ends there |
//! | the one beside an edge that holds and runs on into the face: the inner angle between the two is more than a half turn | a slit along that edge back to the vertex, and from there what the rows above say |
//! | those between the two parts of an edge that a hole cuts, both of which have to run on, or whose hole closes | an edge that joins the parts: the images of the faces on both its sides cover the hole up to it |
//!
//! Where the hull goes around a vertex at which it should begin or end beside a lane that stays, or comes to it through
//! the face, along that lane or past it, it takes in that lane too.
//!
//! All edges that hold at one vertex run on by one length: until they have crossed the images met beside the vertex and
//! come out of the hull, on all their faces. Where the faces on both sides of a free lane are tangent at the vertex, as
//! two rounds are that end in a corner of the flat face between them, their images touch in the image of the vertex and
//! go no farther there: the lane asks nothing of the edges that hold.

use pm_analysis::prelude::*;
use pm_geometric_algorithms::prelude::*;
use pm_geometry::{CurveEval, PCurve, PCurveEval, Surface, SurfaceEval, covers_period, periods_between};
use pm_numerics::{
    ANGULAR_RESOLUTION, Box2, Comparison, DisjointSets, LINEAR_RESOLUTION, Vec2, Vec3, classify, compare_exact,
    compare_with_tolerance, convex_hull, equal_exact, exceeds_local_tolerance, floored_tolerance, larger_exact,
    larger_tolerance, left_turns, part_bound, same_parameter, smaller_exact,
};
use pm_oriented_geometry::prelude::*;
use pm_topology::{
    BlendSide, BodyId, BodyKind, Direction, EdgeId, EdgeRef, FaceId, LaneId, LaneRef, LaneSpec, LoopRef, LoopSpec,
    VertexId, World,
};
use std::cmp::Ordering;
use std::collections::{BTreeMap, BTreeSet};
use std::f64::consts::PI;
use std::ops::Range;

use super::super::super::rim::NEAR;
use super::super::super::{EDGE_PLACES, SkinCell};
use super::super::Unarranged;
use super::{Builder, outlined};
use crate::align::chained;
use crate::extend::{ExtendError, RunOn, run_around, run_on};
use crate::sheet::Side;

/// How far out the hull goes around the piece of a lane between two of its places, as a multiple of what the piece
/// leaves the chord by in its middle: 2.5. The lines that touch an arc at its ends meet at 2.08 times that for an
/// eighth of a turn and at 2.42 times for a quarter, the most a piece between two of [`EDGE_PLACES`] turns by on a
/// ring.
const BULGE: f64 = 2.5;

/// By which factor the edges that hold run on farther at a vertex where they have not come out of the hull: one and a
/// half. An edge that is straight comes out at the first length, where [`Builder::farthest`] does not hold that.
const FARTHER: f64 = 1.5;

/// How often they run on farther before the patch is given up: six times, eleven times the first length. An edge that
/// bends back into the hull never comes out.
const ATTEMPTS: usize = 6;

/// How far along its edge the end of the one part of an edge that a hole cuts lies from the other at most, as a
/// multiple of the distance of the two: the way along a half circle, π/2. Farther around, what the edge goes along
/// beyond the hole is no shorter than the way across it.
const AROUND_HOLE: f64 = PI / 2.0;

/// How close to the one before a corner of the hull is left out, as a part of the margin: a tenth, which the margin
/// makes up for. Points that lie on one line up to rounding are no corners of their own.
const CLOSE: f64 = 0.1;

/// A sheet of the faces of a patch on their own surfaces, run on where their images have to reach farther.
pub(super) struct Sheet {
    pub(super) body: BodyId,
    /// The faces of the patch, each with its face in the sheet.
    pub(super) faces: Vec<(FaceId, FaceId)>,
    /// Per edge that holds two faces of the sheet together the edge of the solid.
    pub(super) edges: BTreeMap<EdgeId, EdgeId>,
}

/// The lanes between two that hold, in the order in which the face lies on their left in (u, v): none where one that
/// holds follows the other.
struct Stretch {
    /// The lanes that hold before and after it, by their places in [`Cut::lanes`].
    held: [usize; 2],
    lanes: Vec<usize>,
}

/// What a stretch needs of the surface of its face, in (u, v) as its lanes follow each other.
struct Course {
    /// Per lane of the stretch.
    rims: Vec<Rim>,
    /// Per vertex, from the start of the first lane to the end of the last, the points a margin beyond those at which
    /// the images of three faces meet beside it.
    corners: Vec<Vec<Vec2>>,
    /// Where it begins and where it ends.
    ends: [CourseEnd; 2],
}

impl Course {
    /// The box of all that the stretch needs of the surface.
    fn over(&self) -> Box2 {
        let ends = self.ends.iter().map(|end| &end.at);
        let beside = self.rims.iter().flat_map(|rim| rim.places.iter().chain(&rim.around));
        Box2::from_points(ends.chain(beside).chain(self.corners.iter().flatten()).copied())
    }
}

/// Where a stretch meets an edge that holds.
struct CourseEnd {
    /// The vertex of the sheet, as [`Cut::corner`] names it.
    corner: usize,
    /// The place of the lane that holds in [`Cut::lanes`], and the end of its edge that lies here: 0 its start, 1 its
    /// end.
    held: usize,
    end: usize,
    /// (u, v) of the vertex on the face as the lanes of the stretch follow each other, and the whole periods by which
    /// the curve of the lane that holds is moved there.
    at: Vec2,
    shift: Vec2,
    /// The sine of the inner angle of the face between the edge that holds and the lane beside it: positive where the
    /// edge runs on out of the face, negative where it runs on into it.
    sine: f64,
    /// Whether the edge runs on out of the face (`Greater`), into it (`Less`) or along the lane beside it, as far as
    /// images may meet from there ([`Builder::farthest`]).
    leaves: Comparison,
    /// What is met beyond the free lane at the vertex.
    met: Option<Met>,
}

/// The part by which an edge that holds has run on out of the face at an end of a stretch.
struct Onward<'a> {
    on: &'a RunOn,
    /// The curve of its lane in the parameter plane, the whole periods by which that is moved there, and the direction
    /// in which the face lies on its left.
    pcurve: &'a PCurve,
    shift: Vec2,
    direction: Direction,
    /// The end of the edge that lies here, 0 its start and 1 its end, with the parameters of the vertex it runs on from
    /// and of its new end.
    end: usize,
    from: f64,
    to: f64,
}

/// How the image beside a free lane is met at a place of it.
#[derive(Clone, Copy)]
enum Place {
    /// Not at all: the images part.
    Unmet,
    /// Before the lane, or in the place itself, where the faces are tangent: the face holds what its image needs there.
    Held,
    /// Beyond the lane, or straight over it: (u, v) of the foot of the point, and how far beyond the lane that lies on
    /// the surface of the face.
    Beyond { foot: Vec2, over: f64 },
}

/// A point at which an image is met beyond a free lane, or straight over it.
#[derive(Clone, Copy)]
struct Met {
    /// (u, v) of its foot, and the direction of the lane beside it.
    foot: Vec2,
    along: Vec2,
    /// How far beyond the lane it lies, on the surface of the face.
    over: f64,
}

/// A free lane with what its face has to hold there.
struct Rim {
    /// Whether an image is met beyond it, or straight over it.
    grows: bool,
    /// (u, v) of the places of its edge, in the order of the stretch.
    places: Vec<Vec2>,
    /// The points the image of the face goes around: beyond each place, and between it and the next one, in the order
    /// of the stretch. Beyond a place at which nothing is met, the place.
    around: Vec<Vec2>,
    /// What is met beyond its start and beyond its end, in the order of the stretch.
    met: [Option<Met>; 2],
}

/// The loops of the faces of a patch that some edges hold: what their sheet is cut from.
///
/// Invariant: `corner` names per lane k the vertices of the sheet at the start of its edge (2k) and at its end
/// (2k + 1): what lanes that follow each other share, and the two lanes of an edge that holds, is one vertex. `open`
/// holds those at which a free lane ends. Established by [`Cut::of`].
struct Cut<'a> {
    builder: &'a Builder<'a>,
    lanes: Vec<LaneRef<'a>>,
    place: BTreeMap<LaneId, usize>,
    corner: Vec<usize>,
    open: BTreeSet<usize>,
}

/// What a sheet is cut to: the edges that hold as they run on, those that join the parts of one, and per stretch, by
/// the lane that holds before it, how it is led.
struct Led {
    run: BTreeMap<EdgeId, RunOn>,
    bridges: Vec<Bridge>,
    leads: BTreeMap<usize, Lead>,
}

/// An edge that joins the two parts of one that holds, across a hole that cuts it: what the one part runs on by, up to
/// the other.
struct Bridge {
    /// The edge of the solid that runs on, and the end at which it does: 0 its start, 1 its end.
    edge: EdgeId,
    end: usize,
    on: RunOn,
    /// The parameter on its curve at which the other part begins.
    to: f64,
    /// The corners between which it runs, the one at the end of `edge` first.
    corners: [usize; 2],
    /// The vertex of the solid at the second.
    beyond: VertexId,
    /// The lanes that hold before the two stretches it takes the place of, in the first of which it runs from the first
    /// corner to the second.
    stretches: [usize; 2],
}

/// How a stretch is led.
struct Lead {
    parts: Vec<Part>,
    /// Whether the edges that hold at its two ends have run on out of the face there: then it begins and ends in their
    /// new ends, otherwise at the vertices.
    goes_on: [bool; 2],
}

/// What bounds the face along some lanes of a stretch, named by their places in it.
enum Part {
    /// The lanes themselves.
    Lanes(Range<usize>),
    /// Straight sides between these corners in their place, the first and the last at the ends of the lanes. None
    /// without corners.
    Sides(Range<usize>, Vec<Vec2>),
    /// The edge in the place of all lanes that joins the edges that hold at both ends, by its place in
    /// [`Led::bridges`].
    Bridge(usize),
}

impl Onward<'_> {
    /// (u, v) at the parameter `t` of the edge.
    fn at(&self, t: f64) -> Vec2 {
        self.pcurve.eval(t) + self.shift
    }

    /// (u, v) of its new end.
    fn tip(&self) -> Vec2 {
        self.at(self.to)
    }

    /// The range of this part on the curve of the edge.
    fn range(&self) -> (f64, f64) {
        if self.end == 0 {
            (self.to, self.from)
        } else {
            (self.from, self.to)
        }
    }

    /// The box of this part in (u, v).
    fn over(&self) -> Box2 {
        let (low, high) = self.range();
        self.pcurve.bounding_box(low, high).translated(self.shift)
    }

    /// Whether the image of the face, which lies on `surface`, ends at this part of the edge before it comes to the
    /// point `uv`, which lies on the part or beyond it. Of a point past its new end it tells nothing.
    ///
    /// Where the surface ends before it comes to `uv`, the place of that end nearest to it is asked in its stead: the
    /// part lies on the surface, so that both lie on the same side of it. Where the surface has nothing between the
    /// two, since the part runs along that end, the part holds nothing.
    ///
    /// # Preconditions
    /// `surface` has data over this part.
    fn holds(&self, surface: &Surface, uv: Vec2) -> bool {
        let (low, high) = self.range();
        let reached = surface.domain(self.over().union(&Box2::from_point(uv))).range;
        if reached.is_empty() {
            return false;
        }
        let uv = reached.held(uv);
        let (t, off) = self.on.curve.project(surface.eval(uv.x, uv.y), low, high);
        if compare_with_tolerance(off, 0.0, floored_tolerance(self.on.deviation)) == Comparison::Within {
            return true;
        }
        if same_parameter(t, self.from) || same_parameter(t, self.to) {
            return false;
        }
        let along = match self.direction {
            Direction::Along => self.pcurve.derivative(t),
            Direction::Against => -self.pcurve.derivative(t),
        };
        let reach = surface.parameter_reach([uv], LINEAR_RESOLUTION);
        let side = classify(
            along.cross(uv - self.at(t)),
            along.x.abs() * reach.y + along.y.abs() * reach.x,
        );
        side == Comparison::Less
    }
}

impl Rim {
    /// (u, v) of its start in the order of the stretch.
    fn start(&self) -> Vec2 {
        self.places[0]
    }

    /// (u, v) of its end in the order of the stretch.
    fn end(&self) -> Vec2 {
        self.places[EDGE_PLACES]
    }
}

impl Lead {
    /// By all the lanes of `stretch`, as they are.
    fn by_its_lanes(stretch: &Stretch) -> Lead {
        Lead {
            parts: vec![Part::Lanes(0..stretch.lanes.len())],
            goes_on: [false, false],
        }
    }

    /// By the edge `bridge` of [`Led::bridges`].
    fn by_bridge(bridge: usize) -> Lead {
        Lead {
            parts: vec![Part::Bridge(bridge)],
            goes_on: [false, false],
        }
    }

    /// Whether the face has another boundary there than the lanes of the stretch.
    fn is_new(&self) -> bool {
        self.parts.iter().any(|part| !matches!(part, Part::Lanes(_)))
    }
}

/// Why a stretch is not led with the edges that hold as they have run on.
enum Unled {
    /// They have not run on far enough at these corners.
    Short(Vec<usize>),
    /// The surface has no room for the sides, or an edge does not run on out of the face where it has to.
    Fails,
}

/// Why a face is not led around what some of its lanes need.
enum Unsided {
    /// The convex hull of all that goes around the start or the end of the lanes, at which the sides cannot wind on:
    /// whether each lies on it.
    Around([bool; 2]),
    /// The surface has no room for the sides.
    NoRoom,
}

/// The vertices of a sheet as they are made: the old ones by their corner, and the new ends of the edges that hold.
#[derive(Default)]
struct Vertices {
    old: BTreeMap<usize, VertexId>,
    beyond: BTreeMap<(EdgeId, usize), VertexId>,
}

impl Sheet {
    /// The sheet of the faces `faces`, which edges hold together, a new body of `world`.
    ///
    /// # Errors
    /// [`Unarranged::EndsBefore`] where an edge that holds does not run on as far as an image beside it is met, or the
    /// boundary led around those points crosses itself; [`Unarranged::NoImage`] where the box of a face without an
    /// edge that holds has no outline.
    ///
    /// # Cost
    /// Per edge that holds and runs on a continuation of its curve ([`run_on`]), per free lane the points met beside
    /// it, and a check of every face with a new boundary.
    pub(super) fn of(world: &mut World, builder: &Builder<'_>, faces: &[FaceId]) -> Result<Sheet, Unarranged> {
        let cut = Cut::of(builder, faces);
        let mut stretches: BTreeMap<usize, Stretch> = BTreeMap::new();
        for l in faces.iter().flat_map(|&face| builder.read.face(face).loops()) {
            stretches.extend(cut.stretches(l).into_iter().map(|stretch| (stretch.held[0], stretch)));
        }
        let led = cut.led(&stretches)?;
        let mut vertices = Vertices::default();
        let copies = cut.copies(world, &led.run, &mut vertices);
        let joining: Vec<EdgeId> = led
            .bridges
            .iter()
            .map(|bridge| cut.joining(world, bridge, &mut vertices))
            .collect();
        let body = world.add_body(BodyKind::Sheet, (builder.name)(SkinCell::Body));
        let shell = world.add_shell(body);
        let mut copied = Vec::with_capacity(faces.len());
        for &id in faces {
            let face = builder.read.face(id);
            let surface = builder.moving(id).surface.clone();
            let (kept, free): (Vec<LoopRef<'_>>, Vec<LoopRef<'_>>) = face.loops().partition(|l| cut.stays(*l));
            let mut loops: Vec<LoopSpec> = Vec::with_capacity(kept.len());
            let mut sides: Vec<Option<BlendSide>> = Vec::new();
            let mut is_new = false;
            for l in kept {
                let mut lanes: Vec<(LaneSpec, Option<BlendSide>)> = Vec::new();
                for held in cut.order(l).into_iter().filter(|&k| cut.holds(k)) {
                    is_new |= led.leads[&held].is_new() || led.run.contains_key(&cut.lanes[held].edge().id());
                    lanes.push((cut.held_lane(held, &copies, &led.run), cut.lanes[held].blend_side()));
                    let between = cut.between(world, &surface, &stretches[&held], &led, &joining, &mut vertices);
                    lanes.extend(between.into_iter().map(|lane| (lane, None)));
                }
                if face.is_uv_mirrored() {
                    lanes.reverse();
                    for (lane, _) in &mut lanes {
                        lane.direction = lane.direction.reversed();
                    }
                }
                let (lanes, of): (Vec<LaneSpec>, Vec<Option<BlendSide>>) = lanes.into_iter().unzip();
                sides.extend(of);
                // It begins at another lane than the loop of the face does.
                let lanes = chained(world, &surface, face.facing(), lanes);
                loops.push(LoopSpec { lanes });
            }
            if !free.is_empty() {
                let (_, region, shift) = builder.image_over(id)?;
                let region = surface.domain(region.translated(-shift)).range;
                let outlines = outlined(world, face, &free, &surface, region)?;
                sides.extend(outlines.iter().flat_map(|l| &l.lanes).map(|_| None));
                loops.extend(outlines);
            }
            let over = Box2::from_points(loops.iter().flat_map(|l| &l.lanes).flat_map(|lane| {
                let (from, to) = lane.range(world);
                let bounds = lane.pcurve.bounding_box(
                    smaller_exact(from, to, "the ends of the range of a lane as given"),
                    larger_exact(from, to, "the ends of the range of a lane as given"),
                );
                [bounds.min, bounds.max]
            }));
            // A face holds the data its curves lie on.
            let surface = surface.with_data_over(over).unwrap_or(surface);
            let new = world.add_face(
                shell,
                surface,
                face.facing(),
                face.name().clone(),
                face.blend().cloned(),
                loops,
            );
            world.face_mut(new).set_blend_sides(&sides);
            if is_new && !world.check_faces(&[new]).is_empty() {
                return Err(Unarranged::EndsBefore(id));
            }
            copied.push((id, new));
        }
        let of_edges = copies.into_iter().map(|(edge, copy)| (copy, edge));
        let of_bridges = joining
            .into_iter()
            .zip(&led.bridges)
            .map(|(copy, bridge)| (copy, bridge.edge));
        Ok(Sheet {
            body,
            faces: copied,
            edges: of_edges.chain(of_bridges).collect(),
        })
    }
}

impl<'a> Cut<'a> {
    fn of(builder: &'a Builder<'a>, faces: &[FaceId]) -> Cut<'a> {
        let holds = |lane: &LaneRef<'_>| builder.held.contains(&lane.edge().id());
        let lanes: Vec<LaneRef<'a>> = faces
            .iter()
            .flat_map(|&face| builder.read.face(face).loops())
            .filter(|l| l.lanes().any(|lane| holds(&lane)))
            .flat_map(|l| l.lanes())
            .collect();
        let place: BTreeMap<LaneId, usize> = lanes.iter().enumerate().map(|(k, lane)| (lane.id(), k)).collect();
        let mut corners = DisjointSets::new(2 * lanes.len());
        let end_of = |k: usize, leaves: bool| 2 * k + usize::from((lanes[k].direction() == Direction::Along) == leaves);
        for (k, lane) in lanes.iter().enumerate() {
            corners.union(end_of(k, true), end_of(place[&lane.next().id()], false));
            if holds(lane)
                && let Some(&other) = lane.partner().and_then(|other| place.get(&other.id()))
            {
                corners.union(2 * k, 2 * other);
                corners.union(2 * k + 1, 2 * other + 1);
            }
        }
        let corner: Vec<usize> = (0..2 * lanes.len()).map(|end| corners.find(end)).collect();
        let open = (0..lanes.len())
            .filter(|&k| !holds(&lanes[k]))
            .flat_map(|k| [corner[2 * k], corner[2 * k + 1]])
            .collect();
        Cut {
            builder,
            lanes,
            place,
            corner,
            open,
        }
    }

    /// Whether the edge of the lane `k` holds.
    fn holds(&self, k: usize) -> bool {
        self.builder.held.contains(&self.lanes[k].edge().id())
    }

    /// Whether an edge of the loop `l` holds.
    fn stays(&self, l: LoopRef<'_>) -> bool {
        l.lanes().any(|lane| self.place.contains_key(&lane.id()))
    }

    /// The lanes of the loop `l` in the order in which the face lies on their left in (u, v).
    fn order(&self, l: LoopRef<'_>) -> Vec<usize> {
        let mut order: Vec<usize> = l.lanes().map(|lane| self.place[&lane.id()]).collect();
        if l.face().is_uv_mirrored() {
            order.reverse();
        }
        order
    }

    /// The ends of the edge of the lane `k`, 0 its start and 1 its end, at which the lane begins and ends in the order
    /// of [`Cut::order`].
    fn ends_of(&self, k: usize) -> [usize; 2] {
        let lane = self.lanes[k];
        if (lane.direction() == Direction::Along) != lane.face().is_uv_mirrored() {
            [0, 1]
        } else {
            [1, 0]
        }
    }

    /// (u, v) at the end `end` of the edge of the lane `k`.
    fn uv(&self, k: usize, end: usize) -> Vec2 {
        self.lanes[k].pcurve().eval(end_parameter(self.lanes[k].edge(), end))
    }

    /// The stretches of the loop `l`, one after each of its lanes that hold, without those of a loop that no edge
    /// holds.
    fn stretches(&self, l: LoopRef<'_>) -> Vec<Stretch> {
        if !self.stays(l) {
            return Vec::new();
        }
        let order = self.order(l);
        let n = order.len();
        let held: Vec<usize> = (0..n).filter(|&i| self.holds(order[i])).collect();
        (0..held.len())
            .map(|h| {
                let (i, j) = (held[h], held[(h + 1) % held.len()]);
                let between = (j + n - i - 1) % n;
                Stretch {
                    held: [order[i], order[j]],
                    lanes: (1..=between).map(|step| order[(i + step) % n]).collect(),
                }
            })
            .collect()
    }

    /// How the image beside the edge of the lane `k` is met at its places, in the order of the edge. By the image of a
    /// face across that takes no part it is met only where that has shrunk to a line or a point: where it is turned
    /// inside out the one behind it is asked ([`Reach`](super::super::super::reach::Reach)).
    fn met(&self, k: usize) -> [Place; EDGE_PLACES + 1] {
        let lane = self.lanes[k];
        let reach = &self.builder.moved.reaches[self.builder.taking[&lane.face().id()]];
        let Some(feet) = reach.lanes.get(&lane.id()) else {
            return [Place::Unmet; EDGE_PLACES + 1];
        };
        std::array::from_fn(|place| {
            let Some(foot) = feet[place] else {
                return Place::Unmet;
            };
            let t = place_of_edge(lane.edge(), place);
            let way = lane.face().surface().eval(foot.uv.x, foot.uv.y) - lane.edge().curve().eval(t);
            let before = lane
                .inward(t)
                .normalized()
                .is_some_and(|inward| compare_with_tolerance(way.dot(inward), 0.0, NEAR) == Comparison::Greater);
            if foot.touches || before {
                Place::Held
            } else {
                Place::Beyond {
                    foot: foot.uv,
                    over: way.length(),
                }
            }
        })
    }

    /// How far beyond the edge of the lane `k` an image is met, at the place where that is farthest; none where none is
    /// met beyond it.
    fn farthest(&self, k: usize) -> Option<f64> {
        self.met(k).iter().fold(None, |far, place| match (far, *place) {
            (far, Place::Unmet | Place::Held) => far,
            (None, Place::Beyond { over, .. }) => Some(over),
            (Some(far), Place::Beyond { over, .. }) => Some(larger_exact(
                far,
                over,
                "the farther of two points as measured; a tie changes nothing",
            )),
        })
    }

    /// The free lane `k` with what is met beyond it, its curve moved by the periods `shift`. None at a pole of the
    /// surface, where there is no direction out of the face.
    fn rim(&self, k: usize, shift: Vec2) -> Option<Rim> {
        let lane = self.lanes[k];
        let (edge, surface, margin) = (lane.edge(), lane.face().surface(), self.builder.margin);
        let met = self.met(k);
        let farthest = self.farthest(k);
        // The step `length` out of the face beside a place, from the point `from` on.
        let out = |place: usize, from: Vec2, length: f64| {
            let inward = lane.inward(place_of_edge(edge, place)).normalized()?;
            surface.derivatives(from.x, from.y, 1).parameters_of(inward * -length)
        };
        let mut places: Vec<(Vec2, Vec2)> = Vec::with_capacity(EDGE_PLACES + 1);
        for (place, met) in met.iter().enumerate() {
            let at = lane.pcurve().eval(place_of_edge(edge, place));
            let to = match (farthest, *met) {
                (Some(_), Place::Beyond { foot, .. }) => foot + out(place, foot, margin)?,
                (Some(far), Place::Unmet) => at + out(place, at, far + margin)?,
                (Some(_), Place::Held) | (None, _) => at,
            };
            places.push((at, to));
        }
        let at_end = |end: usize| {
            let place = end * EDGE_PLACES;
            let far = farthest?;
            let along = lane.uv_tangent(end_parameter(edge, end));
            match met[place] {
                Place::Held => None,
                Place::Beyond { foot, over } => Some(Met {
                    foot: foot + shift,
                    along,
                    over,
                }),
                Place::Unmet => Some(Met {
                    foot: places[place].0 + out(place, places[place].0, far)? + shift,
                    along,
                    over: far,
                }),
            }
        };
        let ends = self.ends_of(k);
        let met = ends.map(at_end);
        let mut between: Vec<Vec2> = places
            .windows(2)
            .enumerate()
            .map(|(piece, ends)| {
                let [(a, to_a), (b, to_b)] = [ends[0], ends[1]];
                let middle = lane
                    .pcurve()
                    .eval(part_bound(edge.t0(), edge.t1(), 2 * EDGE_PLACES, 2 * piece + 1));
                let chord = (a + b) * 0.5;
                chord + (middle - chord) * BULGE + ((to_a - a) + (to_b - b)) * 0.5
            })
            .collect();
        if ends == [1, 0] {
            places.reverse();
            between.reverse();
        }
        let mut around: Vec<Vec2> = Vec::with_capacity(2 * places.len());
        for (place, &(_, to)) in places.iter().enumerate() {
            around.push(to + shift);
            around.extend(between.get(place).map(|&point| point + shift));
        }
        Some(Rim {
            grows: farthest.is_some(),
            places: places.iter().map(|&(at, _)| at + shift).collect(),
            around,
            met,
        })
    }

    /// What `stretch` needs of the surface of its face. None where its lanes run over a pole of the surface, where they
    /// do not follow each other in (u, v), or an edge at one of its ends has no direction there.
    fn course(&self, stretch: &Stretch) -> Option<Course> {
        let face = self.lanes[stretch.held[0]].face();
        let surface = face.surface();
        let [_, leaves] = self.ends_of(stretch.held[0]);
        let start = self.uv(stretch.held[0], leaves);
        let mut at = start;
        let mut rims: Vec<Rim> = Vec::with_capacity(stretch.lanes.len());
        let mut vertices: Vec<Option<VertexId>> = Vec::with_capacity(stretch.lanes.len() + 1);
        for &k in &stretch.lanes {
            let [enters, leaves] = self.ends_of(k);
            if vertices.is_empty() {
                vertices.push(self.lanes[k].edge().ends()[enters]);
            }
            let shift = periods_onto(surface, self.uv(k, enters), at)?;
            rims.push(self.rim(k, shift)?);
            at = self.uv(k, leaves) + shift;
            vertices.push(self.lanes[k].edge().ends()[leaves]);
        }
        let [enters, _] = self.ends_of(stretch.held[1]);
        let shift = periods_onto(surface, self.uv(stretch.held[1], enters), at)?;
        // Beside a vertex the images of three faces meet beyond both edges.
        let met = &self.builder.moved.reaches[self.builder.taking[&face.id()]].corners;
        let mut corners: Vec<Vec<Vec2>> = vec![Vec::new(); vertices.len()];
        for ((k, vertex), beside) in vertices.iter().enumerate().zip(&mut corners) {
            let at = if k == 0 { start } else { rims[k - 1].end() };
            for &(_, foot) in met.iter().filter(|(of, _)| *vertex == Some(*of)) {
                let foot = foot + periods_onto(surface, foot, at)?;
                beside.push(foot + (foot - at) * super::MARGIN);
            }
        }
        let beside = [
            stretch.lanes.first().copied().unwrap_or(stretch.held[1]),
            stretch.lanes.last().copied().unwrap_or(stretch.held[0]),
        ];
        let [met_first, met_last] = [
            rims.first().and_then(|rim| rim.met[0]),
            rims.last().and_then(|rim| rim.met[1]),
        ];
        let end = |k: usize, held: usize, end: usize, at: Vec2, shift: Vec2, met: Option<Met>| {
            let [lane, other] = [self.lanes[held], self.lanes[k]];
            let on = lane.edge().tangent(end_parameter(lane.edge(), end)).normalized()?;
            let on = if end == 0 { -on } else { on };
            // The end of the lane beside it that lies at the vertex.
            let [begins, ends] = self.ends_of(k);
            let there = if held == stretch.held[0] && end == leaves {
                begins
            } else {
                ends
            };
            let inward = other.inward(end_parameter(other.edge(), there)).normalized()?;
            Some(CourseEnd {
                corner: self.corner[2 * held + end],
                held,
                end,
                at,
                shift,
                sine: -on.dot(inward),
                leaves: on.side_within(-inward, self.builder.farthest, LINEAR_RESOLUTION),
                met,
            })
        };
        let ends = [
            end(beside[0], stretch.held[0], leaves, start, Vec2::ZERO, met_first)?,
            end(beside[1], stretch.held[1], enters, at, shift, met_last)?,
        ];
        Some(Course { rims, corners, ends })
    }

    /// How the stretches `stretches` are led, and the edges that hold run on.
    ///
    /// # Errors
    /// [`Unarranged::EndsBefore`].
    fn led(&self, stretches: &BTreeMap<usize, Stretch>) -> Result<Led, Unarranged> {
        let face_of = |held: usize| self.lanes[held].face().id();
        let courses: BTreeMap<usize, Option<Course>> = stretches
            .iter()
            .filter(|(_, stretch)| {
                let [_, leaves] = self.ends_of(stretch.held[0]);
                self.open.contains(&self.corner[2 * stretch.held[0] + leaves])
            })
            .map(|(&held, stretch)| (held, self.course(stretch)))
            .collect();
        // Per corner how far the edges that hold there run on.
        let mut lengths: BTreeMap<usize, f64> = BTreeMap::new();
        let farther =
            |a: f64, b: f64| larger_exact(a, b, "the farther of two points as measured; a tie changes nothing");
        for (&held, course) in &courses {
            let Some(course) = course else {
                // Without a course a stretch can only stay as it is.
                if stretches[&held].lanes.iter().any(|&k| self.farthest(k).is_some()) {
                    return Err(Unarranged::EndsBefore(face_of(held)));
                }
                continue;
            };
            for end in &course.ends {
                if let Some(met) = &end.met
                    && end.leaves == Comparison::Greater
                {
                    let length = smaller_exact(
                        (met.over + self.builder.margin) / end.sine,
                        self.builder.farthest,
                        "a length as measured, held to one as given",
                    );
                    let known = lengths.entry(end.corner).or_insert(length);
                    *known = farther(*known, length);
                }
            }
        }
        let bridges = self.bridges(stretches, &courses, &lengths);
        for corner in bridges.iter().flat_map(|bridge| bridge.corners) {
            lengths.remove(&corner);
        }
        let mut run: BTreeMap<EdgeId, ([f64; 2], RunOn)> = BTreeMap::new();
        for _ in 0..=ATTEMPTS {
            self.run_on_by(&lengths, &mut run)?;
            let asked = |corner: usize| lengths.contains_key(&corner);
            let mut leads = BTreeMap::new();
            let mut short = BTreeSet::new();
            for (&held, stretch) in stretches {
                if let Some(bridge) = bridges.iter().position(|bridge| bridge.stretches.contains(&held)) {
                    leads.insert(held, Lead::by_bridge(bridge));
                    continue;
                }
                let lead = match courses.get(&held) {
                    None => Ok(Lead::by_its_lanes(stretch)),
                    Some(Some(course)) => self.lead(stretch, course, &asked, &run),
                    Some(None) => {
                        let [_, leaves] = self.ends_of(stretch.held[0]);
                        let [enters, _] = self.ends_of(stretch.held[1]);
                        let ends = [(stretch.held[0], leaves), (stretch.held[1], enters)];
                        if ends.iter().any(|(held, end)| asked(self.corner[2 * held + end])) {
                            Err(Unled::Fails)
                        } else {
                            Ok(Lead::by_its_lanes(stretch))
                        }
                    }
                };
                match lead {
                    Ok(lead) => {
                        leads.insert(held, lead);
                    }
                    Err(Unled::Short(corners)) => short.extend(corners),
                    Err(Unled::Fails) => return Err(Unarranged::EndsBefore(face_of(held))),
                }
            }
            if short.is_empty() {
                let run = run.into_iter().map(|(edge, (_, run))| (edge, run)).collect();
                return Ok(Led { run, bridges, leads });
            }
            for corner in short {
                lengths
                    .entry(corner)
                    .and_modify(|length| *length *= FARTHER)
                    .or_insert(self.builder.margin);
            }
        }
        let first = stretches.keys().next().copied().unwrap_or_default();
        Err(Unarranged::EndsBefore(face_of(first)))
    }

    /// The edges that join the parts of an edge that holds across a hole of the faces on both its sides, where both
    /// parts have to run on (`lengths` holds their corners), or where a face in the hole takes no part: turned inside
    /// out it ends no image beside it, and the hole closes there. How far the parts run on does not matter: each face
    /// covers the hole up to the edge, which is all its image can need of it. A part at whose corner another edge holds
    /// too is joined to none, and so is one along which a face does not go around a hole or has no surface over it.
    ///
    /// # Cost
    /// Per stretch between two edges that run on a continuation of the one ([`run_on`]) and a projection.
    fn bridges(
        &self,
        stretches: &BTreeMap<usize, Stretch>,
        courses: &BTreeMap<usize, Option<Course>>,
        lengths: &BTreeMap<usize, f64>,
    ) -> Vec<Bridge> {
        let across = |k: usize| self.place.get(&self.lanes[k].partner()?.id()).copied();
        let mut held_at: BTreeMap<usize, BTreeSet<(EdgeId, usize)>> = BTreeMap::new();
        for k in (0..self.lanes.len()).filter(|&k| self.holds(k)) {
            for end in 0..2 {
                let ends = held_at.entry(self.corner[2 * k + end]).or_default();
                ends.insert((self.lanes[k].edge().id(), end));
            }
        }
        let closes = |stretch: &Stretch| {
            stretch.lanes.iter().any(|&k| {
                let across = self.lanes[k].partner().map(|other| other.face().id());
                across.is_some_and(|face| !self.builder.taking.contains_key(&face))
            })
        };
        let runs_on = |stretch: &Stretch, course: &Course| {
            let is_asked = |end: &CourseEnd| closes(stretch) || lengths.contains_key(&end.corner);
            course
                .ends
                .iter()
                .all(|end| is_asked(end) && held_at[&end.corner].len() == 1 && end.leaves == Comparison::Greater)
        };
        let bridge = |(&before, course): (&usize, &Option<Course>)| {
            let [_, after] = stretches[&before].held;
            let (back, course) = (across(after)?, course.as_ref()?);
            // The two faces are asked together, from the side of the first lane.
            let other = stretches
                .get(&back)
                .filter(|other| before < back && Some(other.held[1]) == across(before))?;
            let courses = [course, courses.get(&other.held[0])?.as_ref()?];
            let [from, to] = &course.ends;
            if from.corner == to.corner || !runs_on(&stretches[&before], courses[0]) || !runs_on(other, courses[1]) {
                return None;
            }
            let edge = self.lanes[before].edge();
            let beyond = self.builder.read.vertex(self.lanes[after].edge().ends()[to.end]?);
            let at = end_parameter(edge, from.end);
            let mut by = [0.0, 0.0];
            by[from.end] = AROUND_HOLE * edge.curve().eval(at).dist(beyond.point());
            let on = match run_on(edge, by) {
                // On a closed curve the hole may leave no more of it than that.
                Err(ExtendError::CrossesItself(_)) => run_around(edge, from.end),
                on => on,
            };
            let on = on.ok().filter(|on| !exceeds_local_tolerance(on.deviation))?;
            let (low, high) = if from.end == 0 {
                (on.ends[0], at)
            } else {
                (at, on.ends[1])
            };
            let (met_at, off) = on.curve.project(beyond.point(), low, high);
            let tol = larger_tolerance(beyond.tolerance(), LINEAR_RESOLUTION);
            if compare_with_tolerance(off, 0.0, tol) != Comparison::Within {
                return None;
            }
            // The one face goes around the hole from the first corner to the second, the other from there back.
            let sides = [
                (courses[0], self.lanes[before], courses[0].ends[0].shift, [at, met_at]),
                (
                    courses[1],
                    self.lanes[other.held[1]],
                    courses[1].ends[1].shift,
                    [met_at, at],
                ),
            ];
            for (course, lane, shift, [first, last]) in sides {
                let (surface, pcurve) = (lane.face().surface(), &on.pcurves[side_of(lane)]);
                let home =
                    (0..=EDGE_PLACES).map(|place| pcurve.eval(part_bound(last, first, EDGE_PLACES, place)) + shift);
                let lanes = course.rims.iter().flat_map(|rim| rim.places.iter().copied());
                let around: Vec<Vec2> = lanes.chain(home).collect();
                let turns = periods_onto(surface, pcurve.eval(last) + shift, course.ends[1].at)?;
                let closes = equal_exact(&turns, &Vec2::ZERO, "whole periods, of which none is exactly 0");
                if !closes || turn_of(surface, &around) != Comparison::Less || !covers(surface, &around) {
                    return None;
                }
            }
            Some(Bridge {
                edge: edge.id(),
                end: from.end,
                on,
                to: met_at,
                corners: [from.corner, to.corner],
                beyond: beyond.id(),
                stretches: [before, back],
            })
        };
        courses.iter().filter_map(bridge).collect()
    }

    /// Lets the edges that hold run on by the lengths `lengths` of their corners: `run` holds them with the lengths
    /// they were run on by.
    fn run_on_by(
        &self,
        lengths: &BTreeMap<usize, f64>,
        run: &mut BTreeMap<EdgeId, ([f64; 2], RunOn)>,
    ) -> Result<(), Unarranged> {
        for (k, lane) in self.lanes.iter().enumerate().filter(|&(k, _)| self.holds(k)) {
            let by = [0, 1].map(|end| lengths.get(&self.corner[2 * k + end]).copied().unwrap_or(0.0));
            let edge = lane.edge();
            let same = |known: &[f64; 2]| {
                (0..2).all(|end| compare_exact(known[end], by[end], "lengths as asked before") == Ordering::Equal)
            };
            if by
                .iter()
                .all(|&by| compare_exact(by, 0.0, "a length as set: 0 at an end that stays") == Ordering::Equal)
                || run.get(&edge.id()).is_some_and(|(known, _)| same(known))
            {
                continue;
            }
            let failed = || Unarranged::EndsBefore(lane.face().id());
            // A closed edge would run over itself.
            if edge.start().map(|vertex| vertex.id()) == edge.end().map(|vertex| vertex.id()) {
                return Err(failed());
            }
            let on = run_on(edge, by).map_err(|_| failed())?;
            if exceeds_local_tolerance(on.deviation) {
                return Err(failed());
            }
            run.insert(edge.id(), (by, on));
        }
        Ok(())
    }

    /// How `stretch` is led, whose edges that hold have run on to `run` at the corners `asked` tells: around what is
    /// met beyond its lanes, run of lanes by run, and by its lanes elsewhere.
    fn lead(
        &self,
        stretch: &Stretch,
        course: &Course,
        asked: &dyn Fn(usize) -> bool,
        run: &BTreeMap<EdgeId, ([f64; 2], RunOn)>,
    ) -> Result<Lead, Unled> {
        let leaves = course.ends.each_ref().map(|end| end.leaves);
        let runs_on = course.ends.each_ref().map(|end| asked(end.corner));
        let goes_on = [0, 1].map(|k| runs_on[k] && leaves[k] == Comparison::Greater);
        let onward = [0, 1].map(|k| {
            let end = &course.ends[k];
            let lane = self.lanes[end.held];
            goes_on[k].then(|| {
                let (_, on) = &run[&lane.edge().id()];
                Onward {
                    on,
                    pcurve: &on.pcurves[side_of(lane)],
                    shift: end.shift,
                    direction: self.direction(end.held),
                    end: end.end,
                    from: end_parameter(lane.edge(), end.end),
                    to: on.ends[end.end],
                }
            })
        });
        let ends = [0, 1].map(|k| onward[k].as_ref().map_or(course.ends[k].at, Onward::tip));
        // The surface with its data as far as anything beside the stretch is met.
        let own = self.lanes[stretch.held[0]].face().surface();
        let over = onward
            .iter()
            .flatten()
            .fold(course.over(), |all, part| all.union(&part.over()));
        let larger = own.with_data_over(over);
        let surface = larger.as_ref().unwrap_or(own);
        let n = course.rims.len();
        let mut grows: Vec<bool> = course.rims.iter().map(|rim| rim.grows).collect();
        // Beside an edge that has run on out of the face the face goes on as well.
        if n > 0 {
            grows[0] |= goes_on[0];
            grows[n - 1] |= goes_on[1];
        }
        // Along a lane that stays an edge runs on neither out of the face nor into it.
        for (k, beside) in [grows.first(), grows.last()].into_iter().enumerate() {
            if runs_on[k] && leaves[k] == Comparison::Within && beside != Some(&true) {
                return Err(Unled::Fails);
            }
        }
        // Whether an edge that runs on out of the face has crossed what is met beside it.
        let crosses = |k: usize| {
            leaves[k] != Comparison::Greater
                || course.ends[k].met.as_ref().is_none_or(|met| {
                    compare_exact(
                        met.along.cross(ends[k] - met.foot),
                        0.0,
                        "the side of a line on which an edge has run on, by the margin beyond it or not yet",
                    ) == Ordering::Less
                })
        };
        let parts = loop {
            let mut parts = Vec::new();
            let mut short = Vec::new();
            // A lane that would stay, but whose vertex the hull beside it goes around or comes to through the face.
            let mut taken = None;
            for lanes in runs_of(&grows) {
                if grows.get(lanes.start) == Some(&false) {
                    parts.push(Part::Lanes(lanes));
                    continue;
                }
                if lanes.is_empty() && !goes_on.contains(&true) {
                    continue;
                }
                let at_end = [lanes.start == 0, lanes.end == n];
                let (from, to) = (
                    if at_end[0] {
                        ends[0]
                    } else {
                        course.rims[lanes.start].start()
                    },
                    if at_end[1] {
                        ends[1]
                    } else {
                        course.rims[lanes.end - 1].end()
                    },
                );
                let is_closed = at_end == [true, true]
                    && goes_on == [false, false]
                    && course.ends[0].corner == course.ends[1].corner;
                // An edge that does not run on out of the face comes out of no hull: the sides wind on from its end.
                let winds = [0, 1].map(|k| at_end[k] && leaves[k] != Comparison::Greater);
                let onward = [0, 1].map(|k| onward[k].as_ref().filter(|_| at_end[k]));
                // Whether the sides come to where the lanes begin and to where they end, from beyond the face.
                let comes_to = match sides(surface, course, &lanes, [from, to], onward, winds, is_closed) {
                    Ok(corners) => {
                        let comes_to =
                            [0, 1].map(|k| at_end[k] || !self.comes_through_face(stretch, &lanes, k, &corners));
                        parts.push(Part::Sides(lanes.clone(), corners));
                        comes_to
                    }
                    Err(Unsided::NoRoom) => return Err(Unled::Fails),
                    Err(Unsided::Around(on_hull)) => on_hull,
                };
                for k in 0..2 {
                    if !at_end[k] {
                        if !comes_to[k] {
                            taken = Some(if k == 0 { lanes.start - 1 } else { lanes.end });
                        }
                    } else if !(comes_to[k] || winds[k]) || !crosses(k) {
                        short.push(course.ends[k].corner);
                    }
                }
            }
            match taken {
                Some(lane) => grows[lane] = true,
                None if short.is_empty() => break parts,
                None => return Err(Unled::Short(short)),
            }
        };
        let close = CLOSE * self.builder.margin;
        let parts = parts.into_iter().map(|part| match part {
            Part::Sides(lanes, corners) => Part::Sides(lanes, apart(surface, corners, close)),
            Part::Lanes(_) | Part::Bridge(_) => part,
        });
        Ok(Lead {
            parts: parts.collect(),
            goes_on,
        })
    }

    /// Whether the sides with the corners `corners`, led around the lanes `lanes` of `stretch`, come to the vertex at
    /// which these begin (`end` 0) or end (`end` 1) through the face: along the lane that stays beside them there, or
    /// past it. That lane then lies in what the sides go around: where the two lanes meet at an inner angle of more
    /// than half a turn, what is met beyond the one can lie before the other. A lane without a direction at the vertex
    /// is taken to lie there as well.
    ///
    /// # Preconditions
    /// A lane of the stretch lies beside that end.
    fn comes_through_face(&self, stretch: &Stretch, lanes: &Range<usize>, end: usize, corners: &[Vec2]) -> bool {
        let last = corners.len() - 1;
        let (beside, led, at, next) = if end == 0 {
            (lanes.start - 1, lanes.start, corners[0], corners[1])
        } else {
            (lanes.end, lanes.end - 1, corners[last], corners[last - 1])
        };
        let surface = self.lanes[stretch.held[0]].face().surface();
        let derivatives = surface.derivatives(at.x, at.y, 1);
        let (along_u, along_v) = (derivatives.at(1, 0), derivatives.at(0, 1));
        let in_space = |uv: Vec2| along_u * uv.x + along_v * uv.y;
        // The direction in which a lane leaves the vertex, at which it begins or ends.
        let leaving = |lane: usize, begins: bool| {
            let k = stretch.lanes[lane];
            let [start, stop] = self.ends_of(k);
            let along = |of: usize| self.lanes[k].uv_tangent(end_parameter(self.lanes[k].edge(), of));
            in_space(if begins { along(start) } else { -along(stop) }).normalized()
        };
        let (Some(stays), Some(led), Some(normal)) = (
            leaving(beside, end == 1),
            leaving(led, end == 0),
            along_u.cross(along_v).normalized(),
        ) else {
            return true;
        };
        // The sides turn away from the lane they are led around by less than half a turn, to its side beyond the face.
        // They come through the face where they pass the direction of the lane that stays on that way.
        let turned = |direction: Vec3| {
            if end == 0 {
                direction.cross(normal)
            } else {
                normal.cross(direction)
            }
        };
        let way = in_space(next - at);
        match compare_with_tolerance(way.dot(turned(stays)), 0.0, LINEAR_RESOLUTION) {
            Comparison::Less => false,
            Comparison::Within => compare_with_tolerance(way.dot(stays), 0.0, LINEAR_RESOLUTION) != Comparison::Less,
            Comparison::Greater => match stays.side_within(turned(led), self.builder.farthest, LINEAR_RESOLUTION) {
                Comparison::Less => false,
                Comparison::Greater => true,
                Comparison::Within => stays.side_within(led, 1.0, ANGULAR_RESOLUTION) == Comparison::Greater,
            },
        }
    }

    /// The edges that hold in the sheet, by the edges of the solid.
    fn copies(
        &self,
        world: &mut World,
        run: &BTreeMap<EdgeId, RunOn>,
        vertices: &mut Vertices,
    ) -> BTreeMap<EdgeId, EdgeId> {
        let mut copies = BTreeMap::new();
        for (k, lane) in self.lanes.iter().enumerate().filter(|&(k, _)| self.holds(k)) {
            let edge = lane.edge();
            if copies.contains_key(&edge.id()) {
                continue;
            }
            let on = run.get(&edge.id());
            let [start, end] = [0, 1].map(|end| {
                let old = edge.ends()[end]?;
                Some(match on.filter(|on| runs_on_at(edge, on, end)) {
                    Some(on) => vertices.beyond(world, edge, on, end),
                    None => vertices.old(world, self.corner[2 * k + end], self.builder.read, old),
                })
            });
            let (curve, [t0, t1], tol) = match on {
                Some(on) => (on.curve.clone(), on.ends, floored_tolerance(on.deviation)),
                None => (edge.curve().clone(), [edge.t0(), edge.t1()], edge.tolerance()),
            };
            let copy = world.add_edge(curve, t0, t1, start, end, Some(tol), None);
            // Over it a step stands across the face.
            let is_stepped = self.builder.steps.contains_key(&edge.id());
            world.edge_mut(copy).set_smooth(edge.is_smooth() && !is_stepped);
            copies.insert(edge.id(), copy);
        }
        copies
    }

    /// The edge of `bridge` in the sheet.
    fn joining(&self, world: &mut World, bridge: &Bridge, vertices: &mut Vertices) -> EdgeId {
        let edge = self.builder.read.edge(bridge.edge);
        let from = edge.ends()[bridge.end].expect("an edge runs on at a vertex");
        let [from, to] = [(bridge.corners[0], from), (bridge.corners[1], bridge.beyond)]
            .map(|(corner, of)| Some(vertices.old(world, corner, self.builder.read, of)));
        let at = end_parameter(edge, bridge.end);
        let (t0, t1, start, end) = if bridge.end == 0 {
            (bridge.to, at, to, from)
        } else {
            (at, bridge.to, from, to)
        };
        let tol = Some(floored_tolerance(bridge.on.deviation));
        let joining = world.add_edge(bridge.on.curve.clone(), t0, t1, start, end, tol, None);
        world.edge_mut(joining).set_smooth(edge.is_smooth());
        joining
    }

    /// The lane `k`, whose edge holds, in the sheet, in the order of [`Cut::order`].
    fn held_lane(&self, k: usize, copies: &BTreeMap<EdgeId, EdgeId>, run: &BTreeMap<EdgeId, RunOn>) -> LaneSpec {
        let lane = self.lanes[k];
        let edge = lane.edge().id();
        LaneSpec {
            edge: copies[&edge],
            direction: self.direction(k),
            pcurve: run
                .get(&edge)
                .map_or(lane.pcurve(), |on| &on.pcurves[side_of(lane)])
                .clone(),
        }
    }

    /// The direction of the lane `k` in the order of [`Cut::order`].
    fn direction(&self, k: usize) -> Direction {
        if self.ends_of(k) == [0, 1] {
            Direction::Along
        } else {
            Direction::Against
        }
    }

    /// The new lanes of `stretch` on `surface`, in the order of [`Cut::order`]: the sides it is led by, its own lanes
    /// or the one of `joining`, the edges of [`Led::bridges`], and the slits along the edges that run on into the face.
    fn between(
        &self,
        world: &mut World,
        surface: &Surface,
        stretch: &Stretch,
        led: &Led,
        joining: &[EdgeId],
        vertices: &mut Vertices,
    ) -> Vec<LaneSpec> {
        let lead = &led.leads[&stretch.held[0]];
        let [_, leaves] = self.ends_of(stretch.held[0]);
        let [enters, _] = self.ends_of(stretch.held[1]);
        let mut lanes = Vec::new();
        // The vertices between which the sides run, and the slits before the first and behind the last.
        let mut ends = Vec::with_capacity(2);
        let mut slits = Vec::with_capacity(2);
        for (k, (held, end)) in [(stretch.held[0], leaves), (stretch.held[1], enters)]
            .into_iter()
            .enumerate()
        {
            let edge = self.lanes[held].edge();
            let on = led.run.get(&edge.id()).filter(|on| runs_on_at(edge, on, end));
            let is_out = lead.goes_on[k];
            slits.push(on.filter(|_| !is_out).map(|on| (held, end, on)));
            ends.push(match on.filter(|_| is_out) {
                Some(on) => Some(vertices.beyond(world, edge, on, end)),
                None => {
                    edge.ends()[end].map(|old| vertices.old(world, self.corner[2 * held + end], self.builder.read, old))
                }
            });
        }
        if let Some((held, end, on)) = slits[0] {
            lanes.push(self.slit(world, held, end, on, true, vertices));
        }
        for part in &lead.parts {
            let (range, corners) = match part {
                Part::Lanes(range) => {
                    lanes.extend(
                        stretch.lanes[range.clone()]
                            .iter()
                            .map(|&k| self.copied(world, k, vertices)),
                    );
                    continue;
                }
                &Part::Bridge(k) => {
                    let bridge = &led.bridges[k];
                    let is_back = stretch.held[0] != bridge.stretches[0];
                    let lane = self.lanes[stretch.held[usize::from(is_back)]];
                    lanes.push(LaneSpec {
                        edge: joining[k],
                        direction: if (bridge.end == 0) == is_back {
                            Direction::Along
                        } else {
                            Direction::Against
                        },
                        pcurve: bridge.on.pcurves[side_of(lane)].clone(),
                    });
                    continue;
                }
                Part::Sides(range, corners) => (range, corners),
            };
            // The vertex of the lanes at which a side begins or ends that does so inside of the stretch.
            let mut inside = |k: usize, end: usize| {
                let old = self.lanes[k].edge().ends()[end]?;
                Some(vertices.old(world, self.corner[2 * k + end], self.builder.read, old))
            };
            let first = if range.start == 0 {
                ends[0]
            } else {
                let k = stretch.lanes[range.start];
                inside(k, self.ends_of(k)[0])
            };
            let last = if range.end == stretch.lanes.len() {
                ends[1]
            } else {
                let k = stretch.lanes[range.end - 1];
                inside(k, self.ends_of(k)[1])
            };
            let [mut before, last] = [first, last].map(|end| end.expect("a stretch is led between two vertices"));
            for (k, side) in corners.windows(2).enumerate() {
                let after = if k + 2 == corners.len() {
                    last
                } else {
                    world.add_vertex(surface.eval(side[1].x, side[1].y), None, None)
                };
                lanes.push(Side::between(surface, side[0], side[1]).lane(world, Some([before, after])));
                before = after;
            }
        }
        if let Some((held, end, on)) = slits[1] {
            lanes.push(self.slit(world, held, end, on, false, vertices));
        }
        lanes
    }

    /// The free lane `k` on a copy of its edge, in the order of [`Cut::order`].
    fn copied(&self, world: &mut World, k: usize, vertices: &mut Vertices) -> LaneSpec {
        let lane = self.lanes[k];
        let edge = lane.edge();
        let [start, end] = [0, 1].map(|end| {
            let old = edge.ends()[end]?;
            Some(vertices.old(world, self.corner[2 * k + end], self.builder.read, old))
        });
        let tol = Some(edge.tolerance());
        LaneSpec {
            edge: world.add_edge(edge.curve().clone(), edge.t0(), edge.t1(), start, end, tol, None),
            direction: self.direction(k),
            pcurve: lane.pcurve().clone(),
        }
    }

    /// The lane along what the edge of the lane `held` runs on by at its end `end`, on an edge of its own: from the new
    /// end to the old one where it goes `back`, the other way otherwise.
    fn slit(
        &self,
        world: &mut World,
        held: usize,
        end: usize,
        on: &RunOn,
        back: bool,
        vertices: &mut Vertices,
    ) -> LaneSpec {
        let lane = self.lanes[held];
        let edge = lane.edge();
        let old = edge.ends()[end].expect("an edge runs on at a vertex");
        let near = vertices.old(world, self.corner[2 * held + end], self.builder.read, old);
        let far = vertices.beyond(world, edge, on, end);
        let (near_at, far_at) = (end_parameter(edge, end), on.ends[end]);
        let (t0, t1, start, stop) = if end == 0 {
            (far_at, near_at, far, near)
        } else {
            (near_at, far_at, near, far)
        };
        let tol = Some(floored_tolerance(on.deviation));
        LaneSpec {
            edge: world.add_edge(on.curve.clone(), t0, t1, Some(start), Some(stop), tol, None),
            direction: if (end == 0) == back {
                Direction::Along
            } else {
                Direction::Against
            },
            pcurve: on.pcurves[side_of(lane)].clone(),
        }
    }
}

impl Vertices {
    /// The vertex of the sheet at the corner `corner`, where the vertex `of` of `solid` lies.
    fn old(&mut self, world: &mut World, corner: usize, solid: &World, of: VertexId) -> VertexId {
        let of = solid.vertex(of);
        *self
            .old
            .entry(corner)
            .or_insert_with(|| world.add_vertex(of.point(), Some(of.tolerance()), None))
    }

    /// The vertex at the end `end` of `edge` as it runs on.
    fn beyond(&mut self, world: &mut World, edge: EdgeRef<'_>, on: &RunOn, end: usize) -> VertexId {
        *self.beyond.entry((edge.id(), end)).or_insert_with(|| {
            let tol = Some(floored_tolerance(on.deviation));
            world.add_vertex(on.curve.eval(on.ends[end]), tol, None)
        })
    }
}

/// The parameter of the end `end` of `edge`: 0 its start, 1 its end.
fn end_parameter(edge: EdgeRef<'_>, end: usize) -> f64 {
    [edge.t0(), edge.t1()][end]
}

/// The parameter of the place `place` of `edge`, of [`EDGE_PLACES`] + 1.
fn place_of_edge(edge: EdgeRef<'_>, place: usize) -> f64 {
    part_bound(edge.t0(), edge.t1(), EDGE_PLACES, place)
}

/// Whether `edge` has run on to `on` at its end `end`.
fn runs_on_at(edge: EdgeRef<'_>, on: &RunOn, end: usize) -> bool {
    compare_exact(
        on.ends[end],
        end_parameter(edge, end),
        "the end of an edge that stays is its own",
    ) != Ordering::Equal
}

/// The place of `lane` among the lanes of its edge.
fn side_of(lane: LaneRef<'_>) -> usize {
    lane.edge()
        .lanes()
        .position(|other| other.id() == lane.id())
        .expect("a lane is one of its edge")
}

/// The maximal runs of equal values in `values`, in their order; the empty one alone where there are none.
fn runs_of(values: &[bool]) -> Vec<Range<usize>> {
    let mut runs = Vec::new();
    let mut start = 0;
    for run in values.chunk_by(|a, b| a == b) {
        runs.push(start..start + run.len());
        start += run.len();
    }
    if runs.is_empty() {
        runs.push(0..0);
    }
    runs
}

/// The corners of straight sides from `ends[0]` to `ends[1]` around all that the lanes `lanes` of a stretch need, along
/// its convex hull; between two edges that hold without a lane, around what lies beside both as they run on. Where the
/// hull goes around an end from which the sides may wind on (`winds`), and around no other, they go around what the
/// lanes need in its order instead ([`left_turns`]): what they do not reach is left open in the result. At an end from
/// which an edge has run on out of the face (`onward`) that edge holds the vertex it runs on from, and what is met
/// beside it on the edge or beyond it ([`Onward::holds`]): the sides do not go around these. Of lanes that close in one
/// vertex (`is_closed`) the sides close as well, and none are needed where the lanes run around a hole of the face.
///
/// # Errors
/// [`Unsided`].
fn sides(
    surface: &Surface,
    course: &Course,
    lanes: &Range<usize>,
    ends: [Vec2; 2],
    onward: [Option<&Onward<'_>>; 2],
    winds: [bool; 2],
    is_closed: bool,
) -> Result<Vec<Vec2>, Unsided> {
    let rims = &course.rims[lanes.clone()];
    let vertices = [rims.first().map(Rim::start), rims.last().map(Rim::end)];
    let is_left = |point: Vec2| {
        let is_end = |k: usize| {
            equal_exact(
                &vertices[k],
                &Some(point),
                "the end of a lane is one of the points around it, the same bits",
            )
        };
        (0..2).any(|k| onward[k].is_some() && is_end(k))
    };
    // What is met beyond the lane or at the vertex `k` of `count`: only the first and the last lie beside an end.
    let is_held = |point: Vec2, k: usize, count: usize| {
        let beside = [k == 0, k + 1 == count];
        let holds = |end: usize| onward[end].is_some_and(|edge| edge.holds(surface, point));
        is_left(point) || (0..2).any(|end| beside[end] && holds(end))
    };
    // The ends, and then in the order of the lanes what lies between them.
    let mut points = ends.to_vec();
    if lanes.is_empty() {
        points.push(ends[0] + ends[1] - course.ends[0].at);
    } else {
        for (k, corners) in course.corners[lanes.start..=lanes.end].iter().enumerate() {
            points.extend(corners.iter().filter(|&&point| !is_held(point, k, rims.len() + 1)));
            let Some(rim) = rims.get(k) else { continue };
            for (&place, around) in rim.places.iter().zip(rim.around.chunks(2)) {
                points.extend(Some(place).filter(|&point| !is_left(point)));
                points.extend(around.iter().filter(|&&point| !is_held(point, k, rims.len())));
            }
        }
    }
    if is_closed {
        let around: Vec<Vec2> = rims.iter().flat_map(|rim| rim.places.iter().copied()).collect();
        match turn_of(surface, &around) {
            Comparison::Less if covers(surface, &around) => return Ok(Vec::new()),
            Comparison::Less | Comparison::Within => return Err(Unsided::NoRoom),
            Comparison::Greater => {}
        }
    }
    let hull = convex_hull(&points);
    let place = |of: usize| hull.iter().position(|&corner| corner == of);
    let corners: Vec<Vec2> = match [place(0), place(usize::from(!is_closed))] {
        [Some(first), Some(last)] => {
            let steps = if is_closed {
                hull.len()
            } else {
                (last + hull.len() - first) % hull.len()
            };
            (0..=steps)
                .map(|step| points[hull[(first + step) % hull.len()]])
                .collect()
        }
        [first, last] => {
            let on_hull = [first.is_some(), last.is_some()];
            if !(0..2).all(|k| on_hull[k] || winds[k]) {
                return Err(Unsided::Around(on_hull));
            }
            let in_order = std::iter::once(0).chain(2..points.len()).chain([1]);
            let turns = left_turns(&points, in_order);
            turns.into_iter().map(|corner| points[corner]).collect()
        }
    };
    if has_room(surface, &corners, &points) {
        Ok(corners)
    } else {
        Err(Unsided::NoRoom)
    }
}

/// How the closed line through `corners` turns in the parameter plane of `surface`: `Greater` counterclockwise, as the
/// boundary of a face does that lies on its left, `Less` clockwise, as it does around a hole of the face, and `Within`
/// where it encloses no more than a line does.
///
/// # Preconditions
/// There is a corner.
fn turn_of(surface: &Surface, corners: &[Vec2]) -> Comparison {
    let over = Box2::from_points(corners.iter().copied());
    let (size, apart) = (
        over.max - over.min,
        surface.parameter_reach([corners[0]], LINEAR_RESOLUTION),
    );
    classify(
        Vec2::signed_area(corners.iter().copied()),
        apart.x * size.y + apart.y * size.x,
    )
}

/// Whether `surface` has points over all of a hole with the boundary `around`, none of them a pole on it, and the hole
/// does not reach around it.
fn covers(surface: &Surface, around: &[Vec2]) -> bool {
    has_room(surface, around, around)
}

/// `corners` without those that lie closer than `close` to the one before or to the last, but for the first and the
/// last.
fn apart(surface: &Surface, corners: Vec<Vec2>, close: f64) -> Vec<Vec2> {
    let [first, between @ .., last] = corners.as_slice() else {
        return corners;
    };
    let at = |uv: Vec2| surface.eval(uv.x, uv.y);
    let mut left = vec![*first];
    for &corner in between {
        if ![left[left.len() - 1], *last]
            .iter()
            .any(|&other| at(corner).coincides(at(other), close))
        {
            left.push(corner);
        }
    }
    left.push(*last);
    left
}

/// Whether `surface` has room for the sides between `corners` around the points `around`: it is defined there, with
/// more of its data where it has them, no corner between the first and the last lies on a pole, and they do not reach
/// around it.
fn has_room(surface: &Surface, corners: &[Vec2], around: &[Vec2]) -> bool {
    let over = Box2::from_points(corners.iter().chain(around).copied());
    let larger = surface.with_data_over(over);
    let surface = larger.as_ref().unwrap_or(surface);
    let (period_u, period_v) = surface.periods();
    let comes_around = period_u.is_some_and(|period| covers_period(over.min.x, over.max.x, period))
        || period_v.is_some_and(|period| covers_period(over.min.y, over.max.y, period));
    let sides = Box2::from_points(corners.iter().copied());
    !comes_around
        && surface.domain(sides).is_whole(sides)
        && !corners[1..corners.len() - 1]
            .iter()
            .any(|&corner| surface.is_pole(corner, LINEAR_RESOLUTION))
}

/// The whole periods of `surface` that move `from` to `to`, two places of one point. None at a pole, along which they
/// can lie anywhere.
fn periods_onto(surface: &Surface, from: Vec2, to: Vec2) -> Option<Vec2> {
    if surface.is_pole(from, LINEAR_RESOLUTION) {
        return None;
    }
    let (u, v) = surface.periods();
    let along = |from: f64, to: f64, period: Option<f64>| period.map_or(0.0, |p| p * periods_between(from, to, p));
    Some(Vec2::new(along(from.x, to.x, u), along(from.y, to.y, v)))
}

#[cfg(test)]
mod tests {
    use std::sync::Arc;

    use pm_geometry::{Curve, DomainLimit, ExtrusionSurface, Line, Line2, NurbsCurve};

    use super::*;

    #[test]
    fn a_part_of_an_edge_holds_a_point_beyond_the_end_of_the_surface_if_it_ends_the_face_before_it() {
        // The wall over a straight piece from x = 0 to 10 that ends there, (u, v) = (x / 10, z). An edge along z at
        // x = 8 has run on from its vertex at z = 0 up to z = 5; run along it the face lies on the left, at smaller x.
        let piece = NurbsCurve::bezier(vec![Vec3::ZERO, Vec3::X * 10.0]).expect("regular");
        let piece = Curve::Nurbs(Arc::new(piece.bounded([DomainLimit::EndOfData; 2])));
        let wall = Surface::Extrusion(Arc::new(ExtrusionSurface::new(piece, Vec3::Z)));
        let along_z = |x: f64| {
            let pcurve = PCurve::Line2(Line2::new(Vec2::new(0.1 * x, 0.0), Vec2::Y));
            RunOn {
                curve: Curve::Line(Line::new(Vec3::X * x, Vec3::Z)),
                ends: [-3.0, 5.0],
                pcurves: [pcurve.clone(), pcurve],
                deviation: 0.0,
            }
        };
        let holds = |on: &RunOn, direction: Direction, u: f64, v: f64| {
            let part = Onward {
                on,
                pcurve: &on.pcurves[0],
                shift: Vec2::ZERO,
                direction,
                end: 1,
                from: 0.0,
                to: 5.0,
            };
            part.holds(&wall, Vec2::new(u, v))
        };
        let on = along_z(8.0);
        // On the wall: beyond the edge, and on it.
        assert!(holds(&on, Direction::Along, 0.9, 3.0) && holds(&on, Direction::Along, 0.8, 3.0));
        // Beyond the end of the wall, at u = 1: as at that end.
        assert!(holds(&on, Direction::Along, 1.2, 3.0));
        // Past the new end of the edge, and where the face lies on the other side of it.
        assert!(!holds(&on, Direction::Along, 0.9, 7.0) && !holds(&on, Direction::Along, 1.2, 7.0));
        assert!(!holds(&on, Direction::Against, 0.9, 3.0) && !holds(&on, Direction::Against, 1.2, 3.0));
        // An edge along the end of the wall holds what lies on it, up to the rounding of either; one that lies beyond
        // that end by its rounding holds nothing.
        let at_end = along_z(10.0);
        assert!(holds(&at_end, Direction::Along, 1.0, 3.0) && holds(&at_end, Direction::Along, 1.0 + 5e-11, 3.0));
        assert!(!holds(&along_z(10.0 + 1e-9), Direction::Along, 1.2, 3.0));
    }
}
