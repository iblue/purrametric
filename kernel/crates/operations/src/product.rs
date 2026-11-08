//! What every product of a planar profile with a path shares, the sweep and the loft alike: the profile read from its
//! sheet (its loops, edges, vertices and plane), the tolerance of the decisions about it, whether its edges join
//! tangentially at a vertex, the surface an edge sweeps with the curves of its rims and side edges in the parameter
//! plane, and the rules by which a cap and a side face are built from copies and side edges.
//!
//! | Object of the result | Built from |
//! |---|---|
//! | cap | the face of the profile at an end, its loops of the copies of its edges ([`add_cap`]) |
//! | side face | the surface an edge sweeps ([`Swept`]), a loop of the copies at both ends and the side edges between them ([`add_side`]) |
//!
//! The loops over the cells stay with each product: the sweep knows axes, classes of copies and orbits, the loft
//! matched pieces of several sheets. Rejected: one product that runs both in one loop, which would carry orbits and
//! axes the loft never has; a copy of the rules of a side face per product, two implementations of the same rules.

use std::collections::BTreeMap;

use pm_geometric_algorithms::{Extruded, Lofted, Revolved, SweptAlong};
use pm_geometry::{PCurve, Surface};
use pm_naming::Name;
use pm_numerics::{Comparison, Vec2, Vec3, classify, largest_tolerance, smaller_exact};
use pm_oriented_geometry::prelude::*;
use pm_topology::{
    BodyId, BodyKind, Direction, EdgeId, FaceId, Facing, LaneId, LaneSpec, LoopSpec, ShellId, VertexId, World,
};

use crate::align::aligned;

/// The profile of a product, gathered over the loops of its face.
///
/// Invariant: `face` is the only face of its sheet and lies on the plane `plane`; `loops` holds every loop of the face
/// in the order of the face, each with its lanes in the order of the loop; `edges` and `vertices` hold every edge and
/// vertex of the face once; `joins` has an entry for every vertex at which a lane ends. Established by [`profile`].
pub(crate) struct Profile {
    /// The face of the sheet.
    pub(crate) face: FaceId,
    /// The facing of the face.
    pub(crate) facing: Facing,
    /// The plane of the face.
    pub(crate) plane: Surface,
    /// The normal of the face (out of the material of the sheet), where the material of a sweep goes for `up`.
    pub(crate) normal: Vec3,
    /// A point of the plane.
    pub(crate) origin: Vec3,
    /// The diagonal of the box of the face: the length over which the angle of an axis to the plane counts.
    pub(crate) size: f64,
    /// The lanes, loop by loop.
    pub(crate) loops: Vec<Vec<LaneId>>,
    /// The edges in the order they first occur.
    pub(crate) edges: Vec<EdgeId>,
    /// The vertices in the order they first occur at the edges.
    pub(crate) vertices: Vec<VertexId>,
    /// Per vertex the lane that ends there and the lane that starts there, in the loop of their first occurrence.
    pub(crate) joins: BTreeMap<VertexId, (LaneId, LaneId)>,
}

/// The profile of `body` if it is a sheet of one face on a plane.
///
/// # Parameters
/// - `world`: the world of the sheet.
/// - `body`: the sheet.
///
/// # Returns
/// The profile, or empty if `body` is no sheet, has not exactly one face, or its face does not lie on a plane.
///
/// # Cost
/// O(faces of the world) to find the edges and vertices of the face, O(lanes of the face) for the loops.
pub(crate) fn profile(world: &World, body: BodyId) -> Option<Profile> {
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
    let mut joins = BTreeMap::new();
    for lp in face.loops() {
        let lanes: Vec<LaneId> = lp.lanes().map(|l| l.id()).collect();
        for lane in lp.lanes() {
            if let Some(v) = lane.end_vertex() {
                joins.entry(v.id()).or_insert((lane.id(), lane.next().id()));
            }
        }
        loops.push(lanes);
    }
    let Surface::Plane(plane) = face.surface() else {
        unreachable!("the surface of the face was matched as a plane");
    };
    let space = face.space_box();
    Some(Profile {
        face: face.id(),
        facing: face.facing(),
        plane: face.surface().clone(),
        normal: face.normal(Vec2::ZERO),
        origin: plane.frame().origin(),
        size: (space.max - space.min).length(),
        loops,
        edges,
        vertices,
        joins,
    })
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

/// True if the two edges of the profile at the vertex join tangentially: the angle between the tangents of the lane
/// that ends there and the lane that starts there, times the length of the shorter edge, at most the tolerance of the
/// vertex.
///
/// # Parameters
/// - `world`: the world of the profile.
/// - `vertex`: the vertex.
/// - `incoming`, `outgoing`: the lane that ends at the vertex and the lane that starts there ([`Profile::joins`]).
///
/// # Cost
/// O(1) for lines and arcs; the lengths of both edges otherwise.
pub(crate) fn is_smooth(world: &World, vertex: VertexId, (incoming, outgoing): (LaneId, LaneId)) -> bool {
    let (a, b) = (world.lane(incoming), world.lane(outgoing));
    let ta = a.tangent(a.range().1);
    let tb = b.tangent(b.range().0);
    let angle = ta.angle(tb);
    let shorter = smaller_exact(
        a.edge().length(),
        b.edge().length(),
        "lengths of two edges, the shorter of which is the lever; a tie changes nothing",
    );
    match classify(angle * shorter, world.vertex(vertex).tolerance()) {
        // An angle is not negative; within the tolerance the edges join tangentially.
        Comparison::Less | Comparison::Within => true,
        Comparison::Greater => false,
    }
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
}

impl Swept {
    /// The swept surface.
    pub(crate) fn surface(&self) -> &Surface {
        match self {
            Swept::Extruded(e) => &e.surface,
            Swept::Revolved(r) => &r.surface,
            Swept::Along(a) => &a.surface,
            Swept::Lofted(l) => &l.surface,
        }
    }

    /// The curve of the rim at the start of the segment in the parameter plane, in the parameter of the edge.
    pub(crate) fn start(&self) -> &PCurve {
        match self {
            Swept::Extruded(e) => &e.start,
            Swept::Revolved(r) => &r.start,
            Swept::Along(a) => &a.start,
            Swept::Lofted(l) => &l.sections[0],
        }
    }

    /// The curve of the rim at the end of the segment in the parameter plane, in the parameter of the edge.
    pub(crate) fn end(&self) -> &PCurve {
        match self {
            Swept::Extruded(e) => &e.end,
            Swept::Revolved(r) => &r.end,
            Swept::Along(a) => &a.end,
            Swept::Lofted(l) => l.sections.last().expect("a loft has at least two sections"),
        }
    }

    /// The curve in the parameter plane of the side edge through the point of the edge at its parameter `t`, in the
    /// parameter of the side edge.
    ///
    /// # Preconditions
    /// The surface is swept along a path: a loft has side edges only at the ends of its pieces, its rails
    /// ([`Lofted::rails`]), not through every point of a section.
    pub(crate) fn side(&self, t: f64) -> PCurve {
        match self {
            Swept::Extruded(e) => e.side(t),
            Swept::Revolved(r) => r.side(t),
            Swept::Along(a) => a.side(t),
            Swept::Lofted(_) => panic!("a loft has side edges only at the ends of its pieces, its rails"),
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

/// The copy of the face of the profile `p` on `surface` in `shell`, named `name`: loops of the copies of the edges
/// (`copy_of`) with the curves of the lanes of the profile, valid because a rigid motion of a plane keeps its
/// parametrization. `reversed` switches the facing, reverses every loop and switches every direction, as reversing a
/// shell does.
///
/// # Parameters
/// - `world`: the world of the profile and the result.
/// - `shell`: the shell of the result.
/// - `p`: the profile.
/// - `surface`: the plane of the profile, moved where the cap lies.
/// - `copy_of`: the copy at the cap of an edge of the profile.
/// - `reversed`: the cap faces the other way than the profile.
/// - `name`: the name of the cap.
///
/// # Preconditions
/// `copy_of` gives an edge for every edge of the profile.
///
/// # Cost
/// O(lanes of the profile), a clone of every curve in the parameter plane.
pub(crate) fn add_cap(
    world: &mut World,
    shell: ShellId,
    p: &Profile,
    surface: Surface,
    copy_of: impl Fn(EdgeId) -> EdgeId,
    reversed: bool,
    name: Name,
) {
    let loops = p
        .loops
        .iter()
        .map(|lanes| {
            let copy = LoopSpec {
                lanes: lanes
                    .iter()
                    .map(|&l| {
                        let lane = world.lane(l);
                        LaneSpec {
                            edge: copy_of(lane.edge().id()),
                            direction: lane.direction(),
                            pcurve: lane.pcurve().clone(),
                        }
                    })
                    .collect(),
            };
            if reversed { copy.reversed() } else { copy }
        })
        .collect();
    let facing = if reversed { p.facing.reversed() } else { p.facing };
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
                Swept::Extruded(_) | Swept::Lofted(_) => aligned(world, &surface, pieces, None, facing),
                Swept::Revolved(_) | Swept::Along(_) => pieces.into_iter().map(|(spec, _, _)| spec).collect(),
            },
        })
        .collect();
    world.add_face(shell, surface, facing, name, None, loops);
}
