//! What every product of a planar profile with a path shares, the sweep and the loft alike: the profile read from its
//! sheet or from its curves (its contours, edges, vertices and plane), the tolerance of the decisions about it, whether
//! its edges join tangentially at a vertex, the surface an edge sweeps with the curves of its rims and side edges in the
//! parameter plane, and the rules by which a cap and a side face are built from copies and side edges.
//!
//! | Object of the result | Built from |
//! |---|---|
//! | cap | the face of the profile at an end, its loops of the copies of its edges ([`add_cap`]) |
//! | side face | the surface an edge sweeps ([`Swept`]), a loop of the copies at both ends and the side edges between them ([`add_side`]) |
//!
//! A profile with a face gives a solid, a profile of curves sheets: the same product without its caps, each connected
//! piece of it a body of its own ([`sheet_bodies`]).
//!
//! The loops over the cells stay with each product: the sweep knows axes, classes of copies and orbits, the loft
//! matched pieces of several sheets.

use std::collections::{BTreeMap, BTreeSet};

use pm_face_algorithms::prelude::*;
use pm_face_algorithms::{Containment3, FaceIndex};
use pm_geometric_algorithms::{Extruded, Lofted, Revolved, SweptAlong};
use pm_geometry::{CurveEval, JointKind, PCurve, Plane, Surface};
use pm_naming::Name;
use pm_numerics::{Box3, Vec2, Vec3, compare_exact, largest_tolerance};
use pm_oriented_geometry::prelude::*;
use pm_topology::{
    BodyId, BodyKind, Direction, EdgeId, FaceId, Facing, LaneId, LaneSpec, LoopSpec, ShellId, VertexId, World,
};

use crate::align::aligned;
use crate::drafted::DraftedSide;
use crate::profile::CurveProfile;

/// An edge of a profile run in a direction: what a lane is in a loop, without its face.
///
/// Invariant: none beyond its fields.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) struct Step {
    /// The edge.
    pub(crate) edge: EdgeId,
    /// `Along`: the contour runs through the edge from its start to its end.
    pub(crate) direction: Direction,
}

impl Step {
    /// The parameters of the curve at the start and the end of the step in its direction of travel.
    ///
    /// # Parameters
    /// - `world`: the world of the edge.
    pub(crate) fn range(self, world: &World) -> (f64, f64) {
        let edge = world.edge(self.edge);
        self.direction.ordered(edge.t0(), edge.t1())
    }

    /// The vertices at the start and the end of the step in its direction of travel; empty for a ring edge.
    ///
    /// # Parameters
    /// - `world`: the world of the edge.
    pub(crate) fn vertices(self, world: &World) -> (Option<VertexId>, Option<VertexId>) {
        world.edge(self.edge).data().vertices_along(self.direction)
    }
}

/// The steps of a contour that meet at a vertex of a profile.
///
/// Invariant: at least one of the two; both at every vertex of a closed contour and inside an open one. Established by
/// [`joins`].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) struct Join {
    /// The step that ends at the vertex; none at the start of an open contour.
    pub(crate) incoming: Option<Step>,
    /// The step that starts at the vertex; none at the end of an open contour.
    pub(crate) outgoing: Option<Step>,
}

impl Join {
    /// The step that ends at the vertex and the step that starts there, where the contour runs through the vertex;
    /// empty at an end of an open contour.
    pub(crate) fn through(self) -> Option<(Step, Step)> {
        self.incoming.zip(self.outgoing)
    }

    /// A step at the vertex: the one that ends there, or at the start of an open contour the one that starts there.
    pub(crate) fn any(self) -> Step {
        self.incoming
            .or(self.outgoing)
            .expect("a join has a step, by its invariant")
    }
}

/// The face of a profile that bounds an area: what the caps of its product copy.
///
/// Invariant: `face` is the only face of its sheet and lies on the plane `plane`; `loops` holds the lanes of every
/// contour of the profile, in the order of [`Profile::contours`] and of their steps. Established by [`face_profile`].
pub(crate) struct ProfileFace {
    /// The face of the sheet.
    pub(crate) face: FaceId,
    /// The facing of the face.
    pub(crate) facing: Facing,
    /// The plane of the face.
    pub(crate) plane: Surface,
    /// The lanes, loop by loop.
    pub(crate) loops: Vec<Vec<LaneId>>,
}

/// The profile of a product: the contours of a face of a sheet, or of curves in a plane.
///
/// Invariant: `contours` holds every loop of the face in the order of the face, or every contour of the curves in their
/// order, each with its steps in the direction of travel; `edges` and `vertices` hold every edge and vertex of the
/// contours once; `joins` has an entry for every vertex. Established by [`face_profile`] and [`curves_profile`].
pub(crate) struct Profile {
    /// The face of a profile that bounds an area, whose product has caps and is a solid; none for a profile of
    /// curves, whose product is a sheet.
    pub(crate) cap: Option<ProfileFace>,
    /// The normal of the profile: of its face (out of the material of the sheet), or of the plane of its curves. The
    /// side of the profile a sweep goes to for `up`; the area of a profile lies left of its contours seen from it.
    pub(crate) normal: Vec3,
    /// A point of the plane.
    pub(crate) origin: Vec3,
    /// The diagonal of the box of the profile: the length over which the angle of an axis to the plane counts.
    pub(crate) size: f64,
    /// The steps, contour by contour.
    pub(crate) contours: Vec<Vec<Step>>,
    /// The edges in the order they first occur.
    pub(crate) edges: Vec<EdgeId>,
    /// The vertices in the order they first occur at the edges.
    pub(crate) vertices: Vec<VertexId>,
    /// Per vertex the steps that meet there, in the contour of their first occurrence.
    pub(crate) joins: BTreeMap<VertexId, Join>,
}

impl Profile {
    /// The face of a profile read from a sheet.
    ///
    /// # Preconditions
    /// The profile has a face: it comes from [`face_profile`], as the sections of a loft into a solid do.
    pub(crate) fn face(&self) -> &ProfileFace {
        self.cap
            .as_ref()
            .expect("a profile read from a sheet has the face of the sheet")
    }

    /// The direction in which the contour of `edge` runs along it: that of its lane in the face of a profile read
    /// from a sheet.
    ///
    /// # Preconditions
    /// `edge` is an edge of the profile.
    ///
    /// # Cost
    /// O(steps).
    pub(crate) fn direction_of(&self, edge: EdgeId) -> Direction {
        let step = self.contours.iter().flatten().find(|step| step.edge == edge);
        step.expect("the edge is an edge of the profile").direction
    }
}

/// The steps that meet at every vertex of `contours`: per vertex the step that ends there and the step that starts
/// there, in the contour of their first occurrence; one of them alone at an end of an open contour.
///
/// # Parameters
/// - `world`: the world of the edges.
/// - `contours`: the steps, contour by contour in the direction of travel.
///
/// # Cost
/// O(steps · log vertices).
fn joins(world: &World, contours: &[Vec<Step>]) -> BTreeMap<VertexId, Join> {
    let mut joins: BTreeMap<VertexId, Join> = BTreeMap::new();
    let empty = Join {
        incoming: None,
        outgoing: None,
    };
    for steps in contours {
        for &step in steps {
            let (start, end) = step.vertices(world);
            if let Some(v) = end {
                let join = joins.entry(v).or_insert(empty);
                join.incoming = join.incoming.or(Some(step));
            }
            if let Some(v) = start {
                let join = joins.entry(v).or_insert(empty);
                join.outgoing = join.outgoing.or(Some(step));
            }
        }
    }
    joins
}

/// The profile of `body` if it is a sheet of one face on a plane.
///
/// # Parameters
/// - `world`: the world of the sheet.
/// - `body`: the sheet.
///
/// # Returns
/// The profile with its face, or empty if `body` is no sheet, has not exactly one face, or its face does not lie on a
/// plane.
///
/// # Cost
/// O(faces of the world) to find the edges and vertices of the face, O(lanes of the face) for the loops.
pub(crate) fn face_profile(world: &World, body: BodyId) -> Option<Profile> {
    let b = world.body(body);
    if b.kind() != BodyKind::Sheet {
        return None;
    }
    let mut faces = b.faces();
    let face = faces.next()?;
    if faces.next().is_some() || !matches!(face.surface(), Surface::Plane(_)) {
        return None;
    }
    let (edges, vertices) = world.edges_and_vertices(&[face.id()]);
    let mut loops = Vec::new();
    let mut contours = Vec::new();
    for lp in face.loops() {
        loops.push(lp.lanes().map(|l| l.id()).collect());
        contours.push(
            lp.lanes()
                .map(|l| Step {
                    edge: l.edge().id(),
                    direction: l.direction(),
                })
                .collect(),
        );
    }
    let Surface::Plane(plane) = face.surface() else {
        unreachable!("the surface of the face was matched as a plane");
    };
    let space = face.space_box();
    Some(Profile {
        cap: Some(ProfileFace {
            face: face.id(),
            facing: face.facing(),
            plane: face.surface().clone(),
            loops,
        }),
        normal: face.normal(Vec2::ZERO),
        origin: plane.frame().origin(),
        size: (space.max - space.min).length(),
        joins: joins(world, &contours),
        contours,
        edges,
        vertices,
    })
}

/// The profile of the sheet `body` of a sweep or a drafted extrusion.
///
/// # Preconditions
/// `body` is a sheet of one face on a plane.
pub(crate) fn sheet_profile(world: &World, body: BodyId) -> Profile {
    let Some(p) = face_profile(world, body) else {
        panic!("the profile {body:?} of a sweep is a sheet of one face on a plane");
    };
    p
}

/// The profile of the curves `curves` on their given plane: its contours as they are, without a face.
///
/// # Parameters
/// - `world`: the world of the curves.
/// - `curves`: the curves of the profile.
///
/// # Preconditions
/// The plane of `curves` is given ([`CurveProfile::given_plane`]).
///
/// # Cost
/// O(steps · log vertices), a box per edge.
pub(crate) fn curves_profile(world: &World, curves: &CurveProfile) -> Profile {
    let contours = curves.contours.iter().map(|c| c.steps.clone()).collect();
    contours_profile(world, curves.given_plane(), contours)
}

/// The profile of the contours `contours` on `plane`, without a face: e.g. the contours of a profile of curves, or
/// those of one whose edges were split since it was created.
///
/// # Parameters
/// - `world`: the world of the edges.
/// - `plane`: the plane of the contours.
/// - `contours`: per contour its steps in the direction of travel.
///
/// # Preconditions
/// The steps of a contour follow each other at shared vertices, on `plane`.
///
/// # Cost
/// O(steps · log vertices), a box per edge.
pub(crate) fn contours_profile(world: &World, plane: &Plane, contours: Vec<Vec<Step>>) -> Profile {
    let mut edges = Vec::new();
    let mut vertices: Vec<VertexId> = Vec::new();
    let mut space = Box3::empty();
    for step in contours.iter().flatten() {
        let edge = world.edge(step.edge);
        edges.push(step.edge);
        for v in edge.vertices() {
            if !vertices.contains(&v.id()) {
                vertices.push(v.id());
            }
        }
        space = space.union(&edge.curve().bounding_box(edge.t0(), edge.t1()));
    }
    let frame = plane.frame();
    Profile {
        cap: None,
        normal: frame.z(),
        origin: frame.origin(),
        size: space.diagonal(),
        joins: joins(world, &contours),
        contours,
        edges,
        vertices,
    }
}

/// The largest tolerance of the profile, at least the linear resolution: the tolerance of the decisions about it.
///
/// # Parameters
/// - `world`: the world of the profile.
/// - `p`: the profile.
///
/// # Cost
/// O(edges + vertices of the profile).
pub(crate) fn tolerance(world: &World, p: &Profile) -> f64 {
    let edges = p.edges.iter().map(|&e| world.edge(e).tolerance());
    let vertices = p.vertices.iter().map(|&v| world.vertex(v).tolerance());
    largest_tolerance(edges.chain(vertices))
}

/// True if the two edges of the profile at the vertex join tangentially, by the rule of joints within the tolerance of
/// the vertex ([`FaceAlgorithmsVertexRef::joint`]).
///
/// # Parameters
/// - `world`: the world of the profile.
/// - `vertex`: the vertex.
/// - `incoming`: the step that ends at the vertex ([`Join::through`]).
/// - `outgoing`: the step that starts there.
///
/// # Cost
/// Two derivatives and the lengths of both edges.
pub(crate) fn is_smooth(world: &World, vertex: VertexId, (incoming, outgoing): (Step, Step)) -> bool {
    let run = |step: Step| (world.edge(step.edge), step.direction);
    world.vertex(vertex).joint(run(incoming), run(outgoing)) == JointKind::Tangent
}

/// The surface an edge sweeps in one segment, or a matched piece of a loft sweeps through its sections, with the curves
/// of its rims and side edges in its parameter plane.
pub(crate) enum Swept {
    /// Along a translation.
    Extruded(Extruded),
    /// In a turn.
    Revolved(Revolved),
    /// Carried along a curve.
    Along(SweptAlong),
    /// Through the sections of a loft: the rims are the pieces of the first and the last section, the side edges its
    /// rails.
    Lofted(Box<Lofted>),
    /// Along a translation with a draft: the rims are the edge and its moved copy, the side edges the corners.
    Drafted(Box<DraftedSide>),
}

impl Swept {
    /// The swept surface.
    pub(crate) fn surface(&self) -> &Surface {
        match self {
            Swept::Extruded(e) => &e.surface,
            Swept::Revolved(r) => &r.surface,
            Swept::Along(a) => &a.surface,
            Swept::Lofted(l) => &l.surface,
            Swept::Drafted(d) => &d.surface,
        }
    }

    /// The curve of the rim at the start of the segment in the parameter plane, in the parameter of the edge.
    ///
    /// # Preconditions
    /// The rim is a curve: a loft that begins in a point has none there.
    pub(crate) fn start(&self) -> &PCurve {
        match self {
            Swept::Extruded(e) => &e.start,
            Swept::Revolved(r) => &r.start,
            Swept::Along(a) => &a.start,
            Swept::Lofted(l) => l.sections[0]
                .as_ref()
                .expect("the rim at the start of a loft asked for is a curve"),
            Swept::Drafted(d) => &d.start,
        }
    }

    /// The curve of the rim at the end of the segment in the parameter plane, in the parameter of the edge.
    ///
    /// # Preconditions
    /// The rim is a curve: a loft that ends in a point has none there.
    pub(crate) fn end(&self) -> &PCurve {
        match self {
            Swept::Extruded(e) => &e.end,
            Swept::Revolved(r) => &r.end,
            Swept::Along(a) => &a.end,
            Swept::Lofted(l) => l
                .sections
                .last()
                .and_then(Option::as_ref)
                .expect("the rim at the end of a loft asked for is a curve"),
            Swept::Drafted(d) => &d.end,
        }
    }

    /// The curve in the parameter plane of the side edge through the point of the edge at its parameter `t`, in the
    /// parameter of the side edge.
    ///
    /// # Preconditions
    /// The surface is swept along a path: a loft has side edges only at the ends of its pieces, its rails
    /// ([`Lofted::rails`]), not through every point of a section, and a drafted side only at its corners.
    pub(crate) fn side(&self, t: f64) -> PCurve {
        match self {
            Swept::Extruded(e) => e.side(t),
            Swept::Revolved(r) => r.side(t),
            Swept::Along(a) => a.side(t),
            Swept::Lofted(_) => panic!("a loft has side edges only at the ends of its pieces, its rails"),
            Swept::Drafted(_) => panic!("a drafted side has side edges only at its corners"),
        }
    }

    /// True if the normal of the surface points against the normal the rule of the side faces assumes: the tangent
    /// of the edge times the direction of the sweep.
    pub(crate) fn normal_reversed(&self) -> bool {
        match self {
            Swept::Extruded(e) => e.normal_reversed,
            Swept::Revolved(r) => r.normal_reversed,
            Swept::Along(a) => a.normal_reversed,
            Swept::Lofted(l) => l.normal_reversed,
            Swept::Drafted(d) => d.normal_reversed,
        }
    }
}

/// A planned lane of a side face with the range [t0, t1] of its edge.
pub(crate) type SidePiece = (LaneSpec, f64, f64);

/// The loops of a side face, by what the edge of the profile is and whether the product has copies at its ends.
pub(crate) enum SideLoops {
    /// An edge with vertices between two copies: one loop of the copy at the start, the side edge at the end of that
    /// copy (`ahead`), the copy at the end and the side edge at the start of the first copy (`back`), in this order. A
    /// side edge is missing where its vertex does not move (on the axis of a turn), and is several edges in a row where
    /// a face beside it ends in between (a loft whose stretch beside it is cut at the joints of its guides).
    Between {
        /// The copy at the start.
        bottom: SidePiece,
        /// The edges of the side edge at the end of the copy at the start, run from the start to the end of the
        /// product, in that order.
        ahead: Vec<SidePiece>,
        /// The copy at the end.
        top: SidePiece,
        /// The edges of the side edge at the start of the copy at the start, run back, in that order.
        back: Vec<SidePiece>,
    },
    /// A ring edge between two copies: each copy a loop of its own.
    Rings {
        /// The copy at the start.
        bottom: SidePiece,
        /// The copy at the end.
        top: SidePiece,
    },
    /// A product without copies (a full turn): every side edge, a ring edge, a loop of its own; none for a ring edge.
    Rails(Vec<SidePiece>),
    /// An edge whose copy at one end is a point, where the product closes (a drafted side that ends at an apex, a loft
    /// into a point), or at both (a loft between two points): one loop of the copy at the other end where there is
    /// one, the side edge at its end (`ahead`) and the side edge at its start run back (`back`), which meet at the
    /// apex; for a ring edge the copy alone, the surface closing in a pole, and no loop where both ends are points,
    /// the surface closing in two.
    Apex {
        /// The copy at the end that is no point, from where the loop runs; empty where both are points.
        bottom: Option<SidePiece>,
        /// The side edge at the end of the copy at the start, run to the apex; none for a ring edge.
        ahead: Vec<SidePiece>,
        /// The side edge at the start of the copy at the start, run back from the apex; none for a ring edge.
        back: Vec<SidePiece>,
    },
}

impl SideLoops {
    /// The lanes, loop by loop.
    fn into_loops(self) -> Vec<Vec<SidePiece>> {
        match self {
            SideLoops::Between {
                bottom,
                ahead,
                top,
                back,
            } => {
                let mut lanes = vec![bottom];
                lanes.extend(ahead);
                lanes.push(top);
                lanes.extend(back);
                vec![lanes]
            }
            SideLoops::Rings { bottom, top } => vec![vec![bottom], vec![top]],
            SideLoops::Rails(rails) => rails.into_iter().map(|r| vec![r]).collect(),
            SideLoops::Apex { bottom, ahead, back } => {
                let lanes: Vec<SidePiece> = bottom.into_iter().chain(ahead).chain(back).collect();
                if lanes.is_empty() { Vec::new() } else { vec![lanes] }
            }
        }
    }
}

/// The directions of the two copies in a side face of an edge whose lane in the profile runs `lane`: the copy at the
/// start runs along the lane if the material goes to the side of the normal of the profile (`up`), against it
/// otherwise; the copy at the end against the copy at the start. Returns (start, end).
///
/// # Parameters
/// - `lane`: the direction of the lane of the edge in the profile.
/// - `up`: the material goes to the side of the normal of the profile.
///
/// # Cost
/// O(1).
pub(crate) fn rim_directions(lane: Direction, up: bool) -> (Direction, Direction) {
    let bottom = if up { lane } else { lane.reversed() };
    (bottom, bottom.reversed())
}

/// The directions of the side edges in a side face: the side edge at the end of the copy at the start runs from the
/// start of the product to its end, the one at its start back, each `Along` unless the side edges run against their
/// parameter (`reversed`). Returns (ahead, back).
///
/// # Parameters
/// - `reversed`: the side edges run against their parameter from the start of the product to its end.
///
/// # Cost
/// O(1).
pub(crate) fn rail_directions(reversed: bool) -> (Direction, Direction) {
    if reversed {
        (Direction::Against, Direction::Along)
    } else {
        (Direction::Along, Direction::Against)
    }
}

/// The facing of a side face: the profile lies left of its lanes, so lane direction × profile normal points away from
/// the profile; the normal of the swept surface is along the tangent of the edge × the direction of the sweep; their
/// product has the sign of the side the material goes to, positive where the lane runs along its edge. So the side
/// face is `Outward` if (lane along its edge) = `up`, switched where the swept surface has its normal reversed.
///
/// # Parameters
/// - `lane`: the direction of the lane of the edge in the profile.
/// - `up`: the material goes to the side of the normal of the profile.
/// - `swept`: the surface the edge sweeps.
///
/// # Cost
/// O(1).
pub(crate) fn side_facing(lane: Direction, up: bool, swept: &Swept) -> Facing {
    let along = lane == Direction::Along;
    let facing = if along == up { Facing::Outward } else { Facing::Inward };
    if swept.normal_reversed() {
        facing.reversed()
    } else {
        facing
    }
}

/// The copy of the face `face` of a profile on `surface` in `shell`, named `name`: loops of the copies of its lanes
/// (`copy`), in the order of the profile. A copy under a rigid motion keeps the curves of the lanes, because the motion
/// keeps the parametrization of a plane, and only replaces the edge. `reversed` switches the facing, reverses every
/// loop and switches every direction, as reversing a shell does.
///
/// # Parameters
/// - `world`: the world of the profile and the result.
/// - `shell`: the shell of the result.
/// - `face`: the face of the profile.
/// - `surface`: the plane of the profile, moved where the cap lies.
/// - `copy`: the lane of the cap for a lane of the profile (its edge, direction and curve in the parameter plane);
///   none for a lane that has no copy at the cap (an edge that vanishes before the end of a drafted extrusion), which
///   its loop leaves out; a loop without lanes is no loop of the cap.
/// - `reversed`: the cap faces the other way than the profile.
/// - `name`: the name of the cap.
///
/// # Preconditions
/// The lanes `copy` gives for the lanes of a loop, each in its direction and on an edge of the result, follow each other
/// in a loop; at least one lane has a copy.
///
/// # Cost
/// O(lanes of the profile), a clone of every curve in the parameter plane.
pub(crate) fn add_cap(
    world: &mut World,
    shell: ShellId,
    face: &ProfileFace,
    surface: Surface,
    copy: impl Fn(LaneSpec) -> Option<LaneSpec>,
    reversed: bool,
    name: Name,
) {
    let loops: Vec<LoopSpec> = face
        .loops
        .iter()
        .filter_map(|lanes| {
            let lanes: Vec<LaneSpec> = lanes
                .iter()
                .filter_map(|&l| {
                    let lane = world.lane(l);
                    copy(LaneSpec {
                        edge: lane.edge().id(),
                        direction: lane.direction(),
                        pcurve: lane.pcurve().clone(),
                    })
                })
                .collect();
            let copy = LoopSpec { lanes };
            let is_closed = copy.lanes.is_empty();
            (!is_closed).then(|| if reversed { copy.reversed() } else { copy })
        })
        .collect();
    assert!(!loops.is_empty(), "a cap has at least one loop");
    let facing = if reversed { face.facing.reversed() } else { face.facing };
    world.add_face(shell, surface, facing, name, None, loops);
}

/// The side face on the surface of `swept` in `shell`, facing `facing`, with `loops`, named `name`.
///
/// The curves of a loop on the surface of a translation or a loft are aligned (without effect on a plane; on a cylinder
/// from an arc it normalizes the start, and the curves of a loft come from several pieces and folds, each with its own
/// representation). Those of a turn or a motion along a curve are built in one chain from u = 0 and stay as they are: a
/// loop through a pole jumps there in u, where every u is the same point, and aligning would move the next curve by a
/// period. A loft has no pole: its sections lie apart, and none is a point.
///
/// # Parameters
/// - `world`: the world of the result.
/// - `shell`: the shell of the result.
/// - `swept`: the surface the edge sweeps, with its curves in the parameter plane.
/// - `facing`: the facing of the side face ([`side_facing`]).
/// - `loops`: the lanes of the loops, with their curves in the parameter plane of the surface.
/// - `name`: the name of the side face.
///
/// # Cost
/// O(lanes), a clone of the surface.
pub(crate) fn add_side(world: &mut World, shell: ShellId, swept: &Swept, facing: Facing, loops: SideLoops, name: Name) {
    let surface = swept.surface().clone();
    let loops = loops
        .into_loops()
        .into_iter()
        .map(|pieces| LoopSpec {
            lanes: match swept {
                Swept::Extruded(_) | Swept::Lofted(_) | Swept::Drafted(_) => {
                    aligned(world, &surface, pieces, None, facing)
                }
                Swept::Revolved(_) | Swept::Along(_) => pieces.into_iter().map(|(spec, _, _)| spec).collect(),
            },
        })
        .collect();
    world.add_face(shell, surface, facing, name, None, loops);
}

/// Gives every fan of faces at a vertex of `body` a vertex of its own ([`World::separate_fans`]): the faces of a sheet
/// that meet in a point and nowhere around it hang together there by no edge, and one vertex between them would pinch
/// the sheet, e.g. two offset faces whose common neighbour is not among them. A closed edge whose two ends lie in two
/// fans (a hole of a face that touches the rim of the face in one point) is split at the middle of its range first, so
/// that each half ends in one of them.
///
/// # Parameters
/// - `world`: the world of the body.
/// - `body`: the body whose vertices are asked.
///
/// # Cost
/// A count of the fans per vertex of the body, O(lanes at it); a vertex and an edge per closed edge that is split.
pub(crate) fn separate_pinches(world: &mut World, body: BodyId) {
    let pinched: Vec<VertexId> = world
        .body(body)
        .vertices()
        .filter(|v| v.fans() > 1)
        .map(|v| v.id())
        .collect();
    for vertex in pinched {
        let joined: Vec<VertexId> = world
            .separate_fans(vertex)
            .into_iter()
            .filter(|&v| world.vertex(v).fans() > 1)
            .collect();
        for vertex in joined {
            let closed: Vec<EdgeId> = world
                .vertex(vertex)
                .edges()
                .filter(|e| e.start().map(|v| v.id()) == e.end().map(|v| v.id()))
                .map(|e| e.id())
                .collect();
            for edge in closed {
                let e = world.edge(edge);
                let t = (e.t0() + e.t1()) / 2.0;
                let (middle, tol) = (e.curve().eval(t), e.tolerance());
                let between = world.add_vertex(middle, Some(tol), None);
                world.split_edge(edge, t, between);
            }
            world.separate_fans(vertex);
        }
    }
}

/// The sheets of `body`, a sheet whose faces may fall into several connected pieces: its shells regrouped by the
/// connectivity of its faces, the first piece stays `body`, every further one becomes a new sheet of the same name. A
/// sheet has one shell, so pieces that share no edge are bodies of their own, e.g. the sheets of two contours of a
/// profile of curves, or the pieces of a sheet a solid cut apart. Pieces that share a vertex get one each, also where
/// they hang together elsewhere ([`separate_pinches`]).
///
/// # Parameters
/// - `world`: the world of the body.
/// - `body`: a sheet with at least one face.
///
/// # Returns
/// `body` first, then the new sheets in the order of their smallest face.
///
/// # Preconditions
/// `body` is a sheet with faces.
///
/// # Cost
/// O(faces of the world + lanes of the body) for regrouping, a body per further piece.
pub(crate) fn sheet_bodies(world: &mut World, body: BodyId) -> Vec<BodyId> {
    separate_pinches(world, body);
    let shells = world.regroup_shells(body);
    let mut bodies = vec![body];
    for &shell in &shells[1..] {
        let name = world.body(body).name().clone();
        let piece = world.add_body(BodyKind::Sheet, name);
        world.move_shell(shell, piece);
        bodies.push(piece);
    }
    bodies
}

/// The sheets that are left of `bodies`, sheets that lost faces: every one regrouped by the connectivity of its faces,
/// each piece after the first a new sheet named after it ([`sheet_bodies`]); a body left without faces is removed.
///
/// # Cost
/// That of [`sheet_bodies`] per body with faces.
pub(crate) fn arrange_sheets(world: &mut World, bodies: &[BodyId]) -> Vec<BodyId> {
    let mut result = Vec::new();
    for &body in bodies {
        if world.body(body).faces().next().is_none() {
            world.remove_body(body);
            continue;
        }
        result.extend(sheet_bodies(world, body));
    }
    result
}

/// Gives every piece of what an operation made of `bodies` a body of its own: the first piece with a face that came
/// from a body keeps that body (the first of `bodies` that a piece has faces of), every further one gets a new body of
/// the kind `kind` named after it. Bodies left without shells are removed.
///
/// # Parameters
/// - `world`: the world of the bodies.
/// - `bodies`: the bodies the faces came from.
/// - `kind`: the kind of the new bodies.
/// - `pieces`: per piece its outer shell and its other ones, all of them shells of `bodies`.
/// - `origin`: the place in `bodies` of the body a face came from.
///
/// # Returns
/// The bodies of the pieces, in the order of `pieces`.
///
/// # Preconditions
/// Every shell has a face; the shells of `pieces` are all shells of `bodies`, gathered in the first of them
/// ([`World::gather_shells`]).
///
/// # Cost
/// O(faces of the pieces · log) for their origins, a body per further piece.
pub(crate) fn give_bodies(
    world: &mut World,
    bodies: &[BodyId],
    kind: BodyKind,
    pieces: Vec<(ShellId, Vec<ShellId>)>,
    origin: impl Fn(FaceId) -> usize,
) -> Vec<BodyId> {
    let mut taken: BTreeSet<usize> = BTreeSet::new();
    let mut result = Vec::with_capacity(pieces.len());
    for (shell, holes) in pieces {
        let from = world.shell(shell).faces().map(|f| origin(f.id())).min();
        let from = from.expect("a shell has faces");
        let body = if taken.insert(from) {
            bodies[from]
        } else {
            let name = world.body(bodies[from]).name().clone();
            world.add_body(kind, name)
        };
        // A sheet that holds all pieces until each has its body has no room for one more, also not for its own.
        if world.shell(shell).body().id() != body {
            world.move_shell(shell, body);
        }
        for hole in holes {
            world.move_shell(hole, body);
        }
        world.set_outer_shell(shell);
        result.push(body);
    }
    for &body in bodies {
        if world.body(body).shells().next().is_none() {
            world.remove_body(body);
        }
    }
    result
}

/// The outer shell of `outer` that the faces `faces`, a shell of another part of the space, lie in, e.g. a cavity in
/// its solid: the smallest one that holds a point of them; none where none holds one, or where every point of them
/// asked lies on one of them.
///
/// A point on an outer shell decides nothing, since the two may only touch there (a ball in a cylinder of its diameter,
/// along its equator): the next inner point of the faces is asked.
///
/// # Parameters
/// - `world`: the world of the shells.
/// - `faces`: the faces asked for.
/// - `outer`: the outer shells, each with an index over its faces.
///
/// # Returns
/// The place in `outer`.
///
/// # Preconditions
/// The shells of `outer` are closed and point outwards; `faces` hang together and cross none of them.
///
/// # Cost
/// A classification against every outer shell per point asked, one point where the first decides, and the box of every
/// shell that holds it.
pub(crate) fn container_of(world: &World, faces: &[FaceId], outer: &[(ShellId, &FaceIndex)]) -> Option<usize> {
    let points = faces.iter().map(|&face| world.face(face));
    let classes = points
        .flat_map(|face| face.inner_points().map(move |uv| face.point(uv)))
        .find_map(|x| {
            let classes: Vec<Containment3> = outer
                .iter()
                .map(|&(around, index)| world.shell(around).classify(x, Some(index)))
                .collect();
            let on_a_shell = classes.iter().any(|class| matches!(class, Containment3::OnFace(..)));
            (!on_a_shell).then_some(classes)
        })?;
    // Of two outer shells that hold it, the inner one has the smaller box.
    let size = |k: usize| world.shell(outer[k].0).space_box().diagonal();
    (0..outer.len())
        .filter(|&k| classes[k] == Containment3::Inside)
        .min_by(|&a, &b| {
            compare_exact(
                size(a),
                size(b),
                "sizes of the shells around another one, the smallest of which holds it; a tie keeps the first",
            )
            .then(a.cmp(&b))
        })
}
