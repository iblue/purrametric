//! The regions of space sheets enclose together ([`crate::OperationsWorld::enclosed_regions`]), each as a solid.
//!
//! **The rule.** Every face has two sides. Around an edge the faces that meet there divide the space into wedges, and a
//! wedge joins the side of the face it begins at with the side of the face it ends at: both look into the same region.
//! At the rim of a sheet a single face ends, and its two sides look into one region around it. The sides that hang
//! together so are the boundary of one region of the space. A face both of whose sides are in it does not bound the
//! region, it only stands in it: a piece that hangs over, or a fin. What is left of a boundary is closed.
//!
//! | Step | What |
//! |---|---|
//! | 1 Cutting | the sheets divided by each other, as a mutual trim divides them; a solid takes part with a copy of its faces |
//! | 2 Linking | the sides of the faces joined across every edge by the wedges there ([`linked`]) |
//! | 3 Walls | per set of sides the faces with one side in it ([`Walls`]) |
//! | 4 Closing | copies of those faces joined along the cuts, as knitting joins them; every shell turned so that the region lies behind it ([`closed`]) |
//! | 5 Placing | a shell that points outward is the outer one of its region; one that does not and belongs to no outer one is a cavity of the innermost region around it, or faces the space around everything |
//!
//! | The sheets | Regions |
//! |---|---|
//! | close, whether they hang over or not | one per cell they divide the space into |
//! | leave a gap, however small above the tolerances | none there: both sides of every face look into the space around |
//! | a sheet stands in a region without dividing it | the region without it |
//! | a closed sheet lies inside a region and meets nothing of it | two: the region with a cavity, and what lies inside |
//! | a solid takes part | those outside it; what lies in its material is none |
//! | three faces or more meet along an edge and two of them touch there | [`KnitError::Tangent`]: which lies beside which is within the tolerances |
//! | a region touches itself along an edge or at a corner of a shell | [`KnitError::Pinched`]: its solid would have no thickness there |
//! | two sheets lie on each other over an area | [`KnitError::Tangent`] at the rim of the area |

use std::collections::{BTreeMap, BTreeSet};
use std::f64::consts::TAU;

use pm_face_algorithms::FaceIndex;
use pm_face_algorithms::prelude::*;
use pm_geometric_algorithms::prelude::*;
use pm_geometry::CurveEval;
use pm_numerics::{
    ANGULAR_RESOLUTION, Comparison, DisjointSets, classify, compare_exact, larger_tolerance, largest_tolerance,
};
use pm_oriented_geometry::prelude::*;
use pm_topology::{BodyCopy, BodyId, BodyKind, EdgeId, FaceId, Facing, LaneRef, ShellId, VertexId, World};

use crate::arrangement::ArrangementError;
use crate::arrangement::join::{remove_slits, seal_tolerances};
use crate::arrangement::stamp::Stamped;
use crate::knit::{KnitError, turn_and_join};
use crate::mutual_trim::{FaceSide, cut_apart};
use crate::product::{container_of, separate_pinches};

/// The shares of the range of an edge at which the turn of the faces around it is read, in this order: the middle,
/// which lies farthest from what happens at the ends, and where two faces touch there, a quarter from either end.
const TURN_PLACES: [f64; 3] = [0.5, 0.25, 0.75];

/// A region that sheets enclose, as a solid ([`crate::OperationsWorld::enclosed_regions`]).
///
/// Invariant: `body` is a solid whose outer shell is its first; `faces` has an entry per face of it; `walls`,
/// `shared`, `neighbours` and `edges` are ascending, each once. Established by [`enclosed_regions`].
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct EnclosedRegion {
    /// The solid, a new body.
    pub body: BodyId,
    /// Per face of the solid the face of a sheet or of a solid, as it was before, that it is a copy of or the copy of a
    /// piece of, and the side of that face the region lies on.
    pub faces: BTreeMap<FaceId, (FaceId, FaceSide)>,
    /// The faces that bound the region, as they were before, each with the side the region lies on there; one with the
    /// region on both sides, in two pieces, is in it twice.
    pub walls: Vec<(FaceId, FaceSide)>,
    /// The faces of the solid whose piece bounds another region on its other side, each with a number of that piece,
    /// the same for both regions.
    pub shared: Vec<(FaceId, usize)>,
    /// The regions on the other side of those pieces, by their places in the result, each with the face between them,
    /// as it was before.
    pub neighbours: Vec<(usize, FaceId)>,
    /// The edges of the solid at which pieces were joined or cut, ascending: across them faces may lie side by side on
    /// one surface, for [`crate::OperationsWorld::merge_faces_along`].
    pub edges: Vec<EdgeId>,
}

/// The faces that bound one set of sides (step 3 of the module), each with the side the region lies on, and the cluster
/// they belong to: the faces that hang together through edges, whatever side.
struct Walls {
    sides: BTreeMap<FaceId, FaceSide>,
    cluster: usize,
}

/// A set of walls closed (step 4 of the module): the shells, all in `body` and turned so that the region lies behind
/// them.
struct Closed {
    body: BodyId,
    outer: Option<ShellId>,
    others: Vec<ShellId>,
    /// Per face of `body` the wall it is a copy of, a face after the cutting.
    walls: BTreeMap<FaceId, (FaceId, FaceSide)>,
    edges: Vec<EdgeId>,
    cluster: usize,
}

/// See [`crate::OperationsWorld::enclosed_regions`].
pub(crate) fn enclosed_regions(
    world: &mut World,
    sheets: &[BodyId],
    solids: &[BodyId],
) -> Result<Vec<EnclosedRegion>, KnitError> {
    let distinct = |bodies: &[BodyId], kind: BodyKind| {
        let mut places = bodies.iter().enumerate();
        places.all(|(k, body)| world.body(*body).kind() == kind && !bodies[..k].contains(body))
    };
    assert!(!sheets.is_empty(), "sheets enclose regions");
    assert!(
        distinct(sheets, BodyKind::Sheet) && distinct(solids, BodyKind::Solid),
        "the sheets are sheets and the solids solids, each named once"
    );
    // The faces of a solid take part as walls of their own, which the cutting divides; the solid stays as it is.
    let copies: Vec<BodyCopy> = solids.iter().map(|&solid| world.copy_body_mapped(solid)).collect();
    let bodies: Vec<BodyId> = sheets
        .iter()
        .copied()
        .chain(copies.iter().map(|copy| copy.body))
        .collect();
    let of_solid: BTreeMap<FaceId, FaceId> = copies
        .iter()
        .flat_map(|copy| copy.faces.iter().map(|&(face, twin)| (twin, face)))
        .collect();
    let (_, stamped) = cut_apart(world, &bodies, &[])?;
    let sets = linked(world, &stamped, |face| of_solid.contains_key(&stamped.root[&face]))?;
    // The face before the cutting: of a solid, where its copy took part.
    let before = |face: FaceId| {
        let root = stamped.root[&face];
        of_solid.get(&root).copied().unwrap_or(root)
    };
    let mut regions = Vec::new();
    let mut loose = Vec::new();
    let mut failed = Vec::new();
    for walls in sets {
        match closed(world, &bodies, &stamped, &walls) {
            Ok(closed) if closed.outer.is_some() => regions.push(closed),
            Ok(closed) => loose.push(closed),
            Err(error) => failed.push((walls, error)),
        }
    }
    bounded_failure(world, &regions, &loose, failed)?;
    place_loose(world, &mut regions, loose);
    let regions = described(world, regions, before);
    for body in bodies {
        world.remove_body(body);
    }
    Ok(regions)
}

/// The first error of `failed`, sets of walls that could not be closed, that is one of a region: of every cluster one
/// set faces the space around it, which bounds no solid and may touch itself, e.g. around two boxes that share an edge.
/// That is the one that failed where every other set of the cluster has an outer shell, unless the cluster lies inside
/// another region, whose cavity it would be.
///
/// # Cost
/// None without a failure; else an index per region, and a point classified against each.
fn bounded_failure(
    world: &World,
    regions: &[Closed],
    loose: &[Closed],
    failed: Vec<(Walls, KnitError)>,
) -> Result<(), KnitError> {
    let clusters: Vec<usize> = failed.iter().map(|(walls, _)| walls.cluster).collect();
    for (walls, error) in failed {
        let of_cluster = clusters.iter().filter(|&&cluster| cluster == walls.cluster).count();
        if of_cluster > 1 || loose.iter().any(|set| set.cluster == walls.cluster) {
            return Err(error);
        }
        let outer = regions.iter().filter(|region| region.cluster != walls.cluster);
        let outer: Vec<(ShellId, FaceIndex)> = outer
            .filter_map(|region| region.outer)
            .map(|shell| (shell, FaceIndex::of_shell(world.shell(shell))))
            .collect();
        let outer: Vec<(ShellId, &FaceIndex)> = outer.iter().map(|(shell, index)| (*shell, index)).collect();
        let faces: Vec<FaceId> = walls.sides.keys().copied().collect();
        if container_of(world, &faces, &outer).is_some() {
            return Err(error);
        }
    }
    Ok(())
}

/// Step 5 of the module: the shells of `loose`, sets of walls without an outer shell, moved into the region of
/// `regions` that each lies in; what lies in none faces the space around everything and goes.
///
/// # Cost
/// An index per region where there is a loose shell, and a point of every such shell classified against the regions.
fn place_loose(world: &mut World, regions: &mut [Closed], loose: Vec<Closed>) {
    let indices: Vec<FaceIndex> = if loose.is_empty() {
        Vec::new()
    } else {
        let outer = regions.iter().filter_map(|region| region.outer);
        outer.map(|shell| FaceIndex::of_shell(world.shell(shell))).collect()
    };
    for set in loose {
        // A shell of the same cluster lies along the boundary of its regions, not inside one.
        let around: Vec<(usize, ShellId)> = regions
            .iter()
            .enumerate()
            .filter(|(_, region)| region.cluster != set.cluster)
            .filter_map(|(k, region)| Some((k, region.outer?)))
            .collect();
        let shells: Vec<(ShellId, &FaceIndex)> = around.iter().map(|&(k, outer)| (outer, &indices[k])).collect();
        for &shell in &set.others {
            let faces: Vec<FaceId> = world.shell(shell).faces().map(|face| face.id()).collect();
            if let Some(at) = container_of(world, &faces, &shells) {
                let region = &mut regions[around[at].0];
                region.walls.extend(faces.iter().map(|face| (*face, set.walls[face])));
                region.edges.extend(set.edges.iter().copied());
                world.move_shell(shell, region.body);
            }
        }
        world.remove_body(set.body);
    }
}

/// The regions as the caller gets them, `before` giving the face a face after the cutting stands for.
///
/// # Cost
/// O(faces of the regions · log).
fn described(world: &World, regions: Vec<Closed>, before: impl Fn(FaceId) -> FaceId) -> Vec<EnclosedRegion> {
    let mut region_at: BTreeMap<(FaceId, FaceSide), usize> = BTreeMap::new();
    for (k, region) in regions.iter().enumerate() {
        region_at.extend(region.walls.values().map(|&wall| (wall, k)));
    }
    let distinct: BTreeSet<FaceId> = region_at.keys().map(|&(wall, _)| wall).collect();
    let numbers: BTreeMap<FaceId, usize> = distinct.into_iter().enumerate().map(|(k, wall)| (wall, k)).collect();
    let across = |&(wall, side): &(FaceId, FaceSide)| {
        let other = match side {
            FaceSide::Front => FaceSide::Behind,
            FaceSide::Behind => FaceSide::Front,
        };
        region_at.get(&(wall, other)).copied()
    };
    regions
        .iter()
        .map(|region| {
            let mut walls: Vec<_> = region
                .walls
                .values()
                .map(|&(wall, side)| (before(wall), side))
                .collect();
            walls.sort_unstable();
            walls.dedup();
            let mut neighbours: Vec<_> = region
                .walls
                .values()
                .filter_map(|wall| Some((across(wall)?, before(wall.0))))
                .collect();
            neighbours.sort_unstable();
            neighbours.dedup();
            let mut edges = region.edges.clone();
            edges.retain(|&edge| {
                let mut faces = world
                    .edges()
                    .try_get(edge)
                    .into_iter()
                    .flat_map(|_| world.edge(edge).faces());
                faces.next().is_some_and(|face| face.shell().body().id() == region.body)
            });
            edges.sort_unstable();
            edges.dedup();
            let shared = region.walls.iter().filter(|(_, wall)| across(wall).is_some());
            EnclosedRegion {
                body: region.body,
                faces: region
                    .walls
                    .iter()
                    .map(|(&face, &(wall, side))| (face, (before(wall), side)))
                    .collect(),
                walls,
                shared: shared.map(|(&face, &(wall, _))| (face, numbers[&wall])).collect(),
                neighbours,
                edges,
            }
        })
        .collect()
}

/// Steps 2 and 3 of the module over the faces of `stamped`: per set of sides that look into one region its walls, in
/// the order of the smallest face. Left out are the sets without walls and those with the back of a face `material`
/// tells: one of a solid, in whose material they lie.
///
/// # Errors
/// [`KnitError::Tangent`] ([`wedges`]).
///
/// # Cost
/// O(lanes · log lanes), and the turn of the faces per edge with more than two of them.
fn linked(world: &World, stamped: &Stamped, material: impl Fn(FaceId) -> bool) -> Result<Vec<Walls>, KnitError> {
    let faces: Vec<FaceId> = stamped.root.keys().copied().collect();
    let place = |lane: LaneRef<'_>| {
        let found = faces.binary_search(&lane.face().id());
        found.expect("every lane at an edge of the faces that were cut is one of them")
    };
    // The side `side` of the face at place `k`.
    let half = |k: usize, side: FaceSide| 2 * k + usize::from(side == FaceSide::Behind);
    let mut sides = DisjointSets::new(2 * faces.len());
    let mut clusters = DisjointSets::new(faces.len());
    for lanes in stamped.curves(world, &faces) {
        for [(a, of_a), (b, of_b)] in wedges(&lanes)? {
            let (a, b) = (place(a), place(b));
            sides.union(half(a, of_a), half(b, of_b));
            clusters.union(a, b);
        }
    }
    let mut sets: BTreeMap<usize, Option<Walls>> = BTreeMap::new();
    for (k, &face) in faces.iter().enumerate() {
        let [front, behind] = [FaceSide::Front, FaceSide::Behind].map(|side| sides.find(half(k, side)));
        if front == behind {
            continue;
        }
        for (set, side) in [(front, FaceSide::Front), (behind, FaceSide::Behind)] {
            let walls = sets.entry(set).or_insert_with(|| {
                Some(Walls {
                    sides: BTreeMap::new(),
                    cluster: clusters.find(k),
                })
            });
            if side == FaceSide::Behind && material(face) {
                *walls = None;
            } else if let Some(walls) = walls {
                walls.sides.insert(face, side);
            }
        }
    }
    Ok(sets.into_values().flatten().collect())
}

/// The wedges between the faces around a curve, whose lanes are `lanes`, each with whether it runs along the curve: per
/// wedge the lanes at its two ends, each with the side of its face that looks into it.
///
/// One lane has a single wedge around the rim. Two bound the same two wedges however their faces stand to each other,
/// and the directions of the lanes tell which sides: no angle is asked, so faces may be tangent there. More are sorted
/// by their turn around the curve.
///
/// # Errors
/// [`KnitError::Tangent`] where the turn of more than two is within the tolerances at every one of [`TURN_PLACES`].
///
/// # Cost
/// None for up to two lanes; else per place a projection, a tangent and a normal per lane.
#[allow(clippy::type_complexity, reason = "the two ends of a wedge, each a lane and a side")]
fn wedges<'w>(lanes: &[(LaneRef<'w>, bool)]) -> Result<Vec<[(LaneRef<'w>, FaceSide); 2]>, KnitError> {
    let turned = if lanes.len() > 2 {
        let turn = TURN_PLACES.iter().find_map(|&share| turn_at(lanes, share));
        turn.ok_or_else(|| KnitError::Tangent(distinct(lanes.iter().map(|(lane, _)| lane.face().id()))))?
    } else {
        (0..lanes.len()).collect()
    };
    // The turn goes into the material of the first lane: behind the face of a lane that runs as the first does, in
    // front of the face of one that runs against it.
    let first = lanes[0].1;
    let ahead = |along: bool| {
        if along == first {
            FaceSide::Behind
        } else {
            FaceSide::Front
        }
    };
    let back = |along: bool| {
        if along == first {
            FaceSide::Front
        } else {
            FaceSide::Behind
        }
    };
    Ok((0..turned.len())
        .map(|k| {
            let (a, b) = (lanes[turned[k]], lanes[turned[(k + 1) % turned.len()]]);
            [(a.0, ahead(a.1)), (b.0, back(b.1))]
        })
        .collect())
}

/// The places in `lanes` in the order in which the turn around the curve, into the material of the first, meets their
/// faces, read at the share `share` of the edge of the first; none where two of them lie within the tolerances there,
/// by the rule for directions over the edge.
fn turn_at(lanes: &[(LaneRef<'_>, bool)], share: f64) -> Option<Vec<usize>> {
    let (first, _) = lanes[0];
    let edge = first.edge();
    let t = edge.t0() + (edge.t1() - edge.t0()) * share;
    let at = edge.curve().eval(t);
    let angles: Vec<f64> = lanes
        .iter()
        .map(|(lane, _)| {
            let own = lane.edge();
            let (s, _) = own.curve().project(at, own.t0(), own.t1());
            first.material_angle(t, lane.inward(s))
        })
        .collect();
    let mut turned: Vec<usize> = (0..lanes.len()).collect();
    turned.sort_by(|&a, &b| {
        compare_exact(
            angles[a],
            angles[b],
            "angles of one turn, sorted; those that lie within the tolerances of each other are refused after",
        )
        .then(a.cmp(&b))
    });
    let size = edge.space_box().diagonal();
    let of_edges = largest_tolerance(lanes.iter().map(|(lane, _)| lane.edge().tolerance()));
    let tolerance = larger_tolerance(2.0 * of_edges, ANGULAR_RESOLUTION * size);
    let apart = |k: usize| {
        let gap = match turned.get(k + 1) {
            Some(&next) => angles[next] - angles[turned[k]],
            None => angles[turned[0]] + TAU - angles[turned[k]],
        };
        match classify(gap * size, tolerance) {
            Comparison::Greater => true,
            Comparison::Less | Comparison::Within => false,
        }
    };
    (0..turned.len()).all(apart).then_some(turned)
}

/// Step 4 of the module: copies of the faces of `walls`, pieces of `bodies` cut as `stamped` tells, joined into closed
/// shells of one new body, each turned so that the region lies behind it. Nothing is left of the copies where that
/// fails.
///
/// # Errors
/// [`KnitError::Pinched`] where the region touches itself; [`KnitError::Unresolved`] for a shell that encloses
/// nothing thicker than the tolerances, or whose faces are not closed around a torus.
///
/// # Cost
/// A copy of every body with a wall, and the join.
fn closed(world: &mut World, bodies: &[BodyId], stamped: &Stamped, walls: &Walls) -> Result<Closed, KnitError> {
    let copies = Copies::of(world, bodies, walls);
    let result = joined(world, &copies, stamped, walls).map_err(|error| match error {
        // The copies go; the walls they were made of stay.
        KnitError::NonManifold(edges) => {
            let alive = edges.into_iter().filter(|&edge| world.edges().try_get(edge).is_some());
            let faces = alive.flat_map(|edge| world.edge(edge).faces());
            KnitError::Pinched(distinct(faces.map(|face| copies.walls[&face.id()].0)))
        }
        other => other,
    });
    if result.is_err() {
        for &body in &copies.bodies {
            world.remove_body(body);
        }
    }
    result
}

/// The faces `faces`, ascending, each once.
fn distinct(faces: impl Iterator<Item = FaceId>) -> Vec<FaceId> {
    faces.collect::<BTreeSet<_>>().into_iter().collect()
}

/// The copies of the walls of one region.
struct Copies {
    /// A copy of every body with a wall, of which only the walls are left.
    bodies: Vec<BodyId>,
    /// Per copied face the wall it is a copy of, and how that one faces.
    walls: BTreeMap<FaceId, (FaceId, Facing)>,
    /// Per edge of the bodies its copy, also of an edge no wall has.
    edges: BTreeMap<EdgeId, EdgeId>,
    /// Per vertex of the bodies its copy, likewise.
    vertices: BTreeMap<VertexId, VertexId>,
}

impl Copies {
    /// The copies of the faces of `walls`, faces of `bodies`.
    ///
    /// # Cost
    /// A copy of every body with a wall, and the removal of its other faces.
    fn of(world: &mut World, bodies: &[BodyId], walls: &Walls) -> Copies {
        let mut copies = Copies {
            bodies: Vec::new(),
            walls: BTreeMap::new(),
            edges: BTreeMap::new(),
            vertices: BTreeMap::new(),
        };
        for &body in bodies {
            if !world
                .body(body)
                .faces()
                .any(|face| walls.sides.contains_key(&face.id()))
            {
                continue;
            }
            let copy = world.copy_body_mapped(body);
            for &(edge, twin) in &copy.edges {
                let ends = |edge: EdgeId| {
                    world
                        .edge(edge)
                        .vertices()
                        .map(|vertex| vertex.id())
                        .collect::<Vec<_>>()
                };
                copies.vertices.extend(ends(edge).into_iter().zip(ends(twin)));
            }
            copies.edges.extend(copy.edges);
            for (face, twin) in copy.faces {
                if walls.sides.contains_key(&face) {
                    copies.walls.insert(twin, (face, world.face(face).facing()));
                } else {
                    world.remove_face(twin);
                }
            }
            world.regroup_shells(copy.body);
            copies.bodies.push(copy.body);
        }
        copies
    }
}

/// [`closed`] over the copies `copies`, which are left as they are where it fails.
fn joined(world: &mut World, copies: &Copies, stamped: &Stamped, walls: &Walls) -> Result<Closed, KnitError> {
    let root = copies.walls.iter().map(|(&twin, (face, _))| (twin, stamped.root[face]));
    let copied = stamped.copied(&copies.edges, &copies.vertices, root.collect());
    turn_and_join(world, &copies.bodies, &copied)?;
    let shells = world.gather_shells(&copies.bodies);
    let body = copies.bodies[0];
    separate_pinches(world, body);
    remove_slits(world, &copied);
    let mut touched = copied.touched(world);
    touched.sort_unstable();
    touched.dedup();
    seal_tolerances(world, &touched).map_err(ArrangementError::from)?;
    let mut outer = None;
    let mut others = Vec::new();
    for shell in shells {
        let face = world.shell(shell).faces().next().expect("a shell has faces");
        let (wall, facing) = copies.walls[&face.id()];
        let unresolved = KnitError::Unresolved(wall);
        if !world.shell(shell).faces().all(|face| face.windings_cancel()) {
            return Err(unresolved);
        }
        let outward = world.shell(shell).try_points_outward(None).ok_or(unresolved)?;
        // Joining may have turned the shell: the region lies on the other side of a turned face.
        let behind = (walls.sides[&wall] == FaceSide::Behind) == (face.facing() == facing);
        if !behind {
            world.reverse_shell(shell);
        }
        if outward == behind {
            outer = Some(shell);
        } else {
            others.push(shell);
        }
    }
    world.body_mut(body).set_kind(BodyKind::Solid);
    for &other in &copies.bodies[1..] {
        world.remove_body(other);
    }
    if let Some(outer) = outer {
        world.set_outer_shell(outer);
    }
    Ok(Closed {
        body,
        outer,
        others,
        walls: copies
            .walls
            .iter()
            .map(|(&twin, &(wall, _))| (twin, (wall, walls.sides[&wall])))
            .collect(),
        edges: touched,
        cluster: walls.cluster,
    })
}
