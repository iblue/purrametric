//! The regions of a Surface Sketch: the pieces into which the images of its curves cut its Faces, as the regions of a
//! planar sketch are the pieces into which its curves cut the plane. They are found on the Faces, not in the flat, so
//! that one rule covers holes, rings and bands: a band between two rings around a cylinder is a region, whereas in the
//! flat it is an endless strip.
//!
//! 1. **Pieces.** The edges of the arrangement of the sketch's curves ([`Sketch::arrangement`]: cut at every meeting,
//!    also with copies on other turns and with the boundary; pieces lying on each other one edge; no edge removed as a
//!    bridge, since a ring around a band runs from a point to its copy, a bridge in the flat) are cut into their pieces
//!    on the Faces ([`SurfacePlacement::pieces`]). A closed curve without nodes has no start: where it is cut, its
//!    pieces lie between its cuts, one of them across the start of its parameter. The entities of the boundary are
//!    curves of the sketch like any other: they lie on the lanes that join nothing. A fixed curve converted from a
//!    Curve on the Faces (an Edge, the image of a curve of another Surface Sketch, and the boundary, which the Edges
//!    of the Faces are) is that Curve, on the lane of the Edge it lies on, ending on the lanes its ends cross: it
//!    covers the Edge it was converted from, and a new Edge of it is the Curve of the curve in the parameter plane it
//!    was converted from, as the image it was converted from is.
//! 2. **Vertices.** Every end of a piece is a point on the Faces: where it crosses an Edge, the point of the Edge at
//!    the parameter the pieces decided once ([`pm_geometric_algorithms::FlatCrossing`]); elsewhere its image. The ends
//!    are grouped by their position on the Faces ([`PointGroups`]), linked where the arrangement made them one point
//!    (the ends of edges at one node, the two ends of a closed curve without nodes), so that a node and its copies on
//!    other turns become one vertex. Two pieces of an edge that meet across a join end at the same point of its Edge;
//!    two that meet at the cut of turns about a point do not, since the image jumps there. A group keeps the Vertex of
//!    the Faces among its members, or is a new one where an Edge ends there; every Edge is split where a piece crosses
//!    it. The one piece of a closed curve without nodes that crosses no Edge has no start where its Curve and its curve
//!    in the parameter plane repeat over its range: it is a ring Edge, and its ends are no Vertex. Where they do not
//!    (the piece starts on a pole, across which the parameters jump), its two ends are one group, and its Edge runs
//!    from that Vertex around to it.
//! 3. **Edges.** Every piece that lies on no lane is a new Edge on its Face, its Curve the analytic one of its curve in
//!    the parameter plane wherever one exists ([`PCurve::lane_on`]); pieces of several edges lying on each other on the
//!    Faces (a curve and the copy of another on another turn) are one Edge. A piece that lies on the image of a lane
//!    is no new Edge: it covers that lane along the pieces of its Edge it lies on, and on a join the other side too,
//!    since both sides are one place of the Faces. An Edge of the boundary between two Faces of the sketch is two
//!    lanes at two places of the flat, each covered by the curve of the boundary there. The new Edges are imprinted
//!    into a copy of the World, Face by Face (`imprint_face`), their curves in the parameter plane moved by periods so
//!    that those sharing a Vertex meet there. The PCurve of a new Edge before and after the imprint relates the
//!    parameter layout of each resulting Face to that of its patch ([`shift_to_patch`]).
//! 4. **Regions.** The Faces after the imprint, joined across every piece of a join that no curve covers: each
//!    connected set of them is a region, which can span several Faces.
//! 5. **Bounds.** The Edges inside the sheet are the new Edges and the pieces of the joins; every other Edge of the
//!    Faces bounds the sheet, also a sharp Edge between two of its Faces, which the flat tears open. A lane of a region
//!    bounds it unless its Edge lies inside the sheet with the same region on its other side, by the entities lying on
//!    the Edge: the curves of a new Edge, or those covering the lane on an Edge of the Faces (the entities of the
//!    boundary cover the boundary, so an Edge of the boundary counts through the derivation of the boundary). The side
//!    is Left where the lane runs the way the entity runs: the flat keeps up the side the Faces face, so left of a lane
//!    on the Faces is left in the flat. An Edge inside the sheet with the same region on both sides bounds nothing: a
//!    curve with an end inside the Faces, or a curve on a join that does not separate what lies beside it.
//! 6. **Names** as in the plane ([`Sketch::region_names`]), those with equal bounds ranked by their boxes in space.
//!
//! **Split Line** ([`SurfaceRegions::split`]) keeps of the new Edges of step 3 those with two different regions on their
//! sides: it finds the regions on a copy of the World, then imprints only the pieces of those Edges into the World it is
//! given, so that only their ends split the Edges of the Faces and no slit is left where a curve bounds nothing.

use std::cmp::Ordering;
use std::collections::{BTreeMap, BTreeSet};

use pm_geometric_algorithms::prelude::*;
use pm_geometric_algorithms::{FlatPiece, LoopPiece};
use pm_geometry::{Curve, CurveEval, PCurve, PCurveEval, SurfaceEval};
use pm_naming::{Bound, Name, RegionSide};
use pm_numerics::{
    Box3, Comparison, DisjointSets, LINEAR_RESOLUTION, Vec2, classify, compare_exact, equal_exact, same_parameter,
};
use pm_operations::prelude::*;
use pm_operations::{EdgeSplit, GroupError, GroupMember, ImprintEdge, PointGroups};
use pm_oriented_geometry::{OrientedFaceRef, faces_space_box};
use pm_sketch::{Arrangement, ArrangementEdge, Sketch, SketchError};
use pm_topology::{BodyId, Direction, EdgeId, FaceId, FaceRef, Facing, VertexId, World};

use crate::error::FeatureError;
use crate::reference::Located;
use crate::state::State;
use crate::surface_placement::SurfacePlacement;

/// The owner of the Vertices of the Faces among the points grouped into the vertices of the imprint: two of them in one
/// group are a detail of the Faces below the minimum size.
const FACES: usize = 0;

/// A region of a Surface Sketch: a connected piece of its Faces that the images of its curves bound (module doc).
///
/// Invariant: `faces` is not empty, each a Face of the imprint of its [`SurfaceRegions`] with the patch of the
/// placement it lies on, ascending; `bounds` are sorted by entity, then side, without duplicates. Established by
/// [`SurfaceRegions::new`].
#[derive(Clone, Debug, PartialEq)]
pub struct SurfaceRegion {
    /// `Region(Sketch 1) ‹Sketch 1: Twin, Bounded(…)›`, as a region of a planar sketch is named.
    pub name: Name,
    /// The bounding entities with the side the region lies on.
    pub bounds: Vec<Bound>,
    /// The Faces of the imprint the region consists of, each with the index of its patch among the Faces of the
    /// placement.
    pub faces: Vec<(FaceId, usize)>,
}

/// The regions of a Surface Sketch with the copy of the World its curves are imprinted into (module doc).
///
/// Invariant: the regions are sorted by name and share no Face; together they hold every Face of the imprint that lies
/// on a Face of the placement. Established by [`SurfaceRegions::new`].
///
/// # Cost
/// Two copies of the World, O(1) and sharing everything the imprint leaves; the Faces, Edges and Vertices the imprint
/// adds; per region its name, its bounds and its Faces. One map entry with a pair of parameters per Face whose
/// layout moved by whole periods.
#[derive(Clone, Debug)]
pub struct SurfaceRegions {
    world: World,
    regions: Vec<SurfaceRegion>,
    /// The World the regions were found on, before the imprint.
    input: World,
    /// The Faces of the placement in `input`, in the order of its patches.
    faces: Vec<FaceId>,
    /// Nonzero translations from the parameter layout of a Face of the imprint back to that of its patch.
    mesh_shifts: BTreeMap<FaceId, Vec2>,
    /// Per Edge of the imprint that bounds a region, the entities lying on it, sorted, each once.
    entities: BTreeMap<EdgeId, Vec<Name>>,
}

/// An entity lying on an Edge of the imprint: its curve among those of the arrangement, and whether it runs the way the
/// Curve of the Edge runs.
#[derive(Clone, Copy, Debug)]
struct Carrier {
    curve: usize,
    along: bool,
}

/// A new Edge of the imprint: its patch, its curve in the parameter plane of the patch over the parameter of its Curve,
/// and the entities lying on it.
#[derive(Debug)]
struct NewEdge {
    edge: EdgeId,
    patch: usize,
    pcurve: PCurve,
    carriers: Vec<Carrier>,
}

impl SurfaceRegions {
    /// The regions of the solved Surface Sketch `sketch` on the Faces of `placement`, laid flat on `state` (module
    /// doc).
    ///
    /// # Preconditions
    /// `placement` was laid on `state`, so its Faces live there; `sketch` lies in the flat of `placement`.
    ///
    /// # Errors
    /// [`FeatureError::Sketch`] with the error of the arrangement ([`Sketch::arrangement`]), and with
    /// [`SketchError::Crowded`] naming the entities whose ends on the Faces lie so close that they are neither one
    /// point nor apart; [`crate::ParameterError::FlatteningFails`] where the pieces cannot be formed, and naming the
    /// Face of a lane that bounds a region along an Edge no entity lies on (a boundary entity that did not come out
    /// lying on its lane).
    ///
    /// # Cost
    /// The arrangement; per edge of it its pieces
    /// ([`Flattening::pieces`](pm_geometric_algorithms::Flattening::pieces)); O(e log e) to group the e ends of the
    /// pieces; per piece its analytic Curve, and per piece that lies on a lane a projection per piece of that lane's
    /// Edge; per Face `imprint_face`; a parameter layout per imprinted periodic Face and a lookup per Lane in the
    /// map of new Edges for the regions and their bounds.
    pub fn new(state: &State, placement: &SurfacePlacement, sketch: &Sketch) -> Result<SurfaceRegions, FeatureError> {
        let (arrangement, pieces) = pieces_on_faces(placement, sketch)?;
        let mut world = state.world().clone();
        let imprint = Imprint::new(&mut world, state, placement, &arrangement, &pieces)?;
        let sheet = Sheet::new(&world, placement, &imprint);
        let Sheet {
            all,
            index,
            region_of,
            components,
        } = &sheet;
        let Imprint { new_edges, covered, .. } = &imprint;
        // Step 5: the bounds.
        let mut inside: BTreeSet<EdgeId> = new_edges.iter().map(|n| n.edge).collect();
        inside.extend(imprint.join_pieces.iter().flatten());
        let on_new: BTreeMap<EdgeId, &NewEdge> = new_edges.iter().map(|n| (n.edge, n)).collect();
        let mut mesh_shifts = BTreeMap::new();
        let mut found: Vec<(Vec<Bound>, Box3)> = Vec::with_capacity(components.len());
        let mut entities: BTreeMap<EdgeId, Vec<Name>> = BTreeMap::new();
        for (r, members) in components.iter().enumerate() {
            let mut bounds = Vec::new();
            for &i in members {
                let (face, patch) = all[i];
                let winds = placement.flattening().patches()[patch].winds;
                if let Some(shift) = shift_to_patch(world.face(face), winds, &on_new) {
                    mesh_shifts.insert(face, shift);
                }
                for lane in world.face(face).lanes() {
                    let other = lane
                        .partner()
                        .and_then(|p| index.get(&p.face().id()))
                        .map(|&j| region_of[j]);
                    if other == Some(r) && inside.contains(&lane.edge().id()) {
                        continue;
                    }
                    let edge = lane.edge().id();
                    let carriers = on_new
                        .get(&edge)
                        .map(|n| &n.carriers[..])
                        .or_else(|| covered.get(&(edge, patch)).map(|c| &c[..]))
                        .filter(|carriers| !carriers.is_empty())
                        .ok_or_else(|| placement.flattening_fails(patch))?;
                    let with = lane.direction() == Direction::Along;
                    let on = entities.entry(edge).or_default();
                    on.extend(carriers.iter().map(|c| arrangement.curves[c.curve].name.clone()));
                    on.sort();
                    on.dedup();
                    bounds.extend(carriers.iter().map(|c| Bound {
                        entity: arrangement.curves[c.curve].name.clone(),
                        side: if c.along == with {
                            RegionSide::Left
                        } else {
                            RegionSide::Right
                        },
                    }));
                }
            }
            bounds.sort();
            bounds.dedup();
            let bounding_box = faces_space_box(members.iter().map(|&i| world.face(all[i].0)));
            found.push((bounds, bounding_box));
        }
        // Step 6: the names.
        let names = sketch.region_names(found.clone());
        let mut regions: Vec<SurfaceRegion> = names
            .into_iter()
            .zip(found)
            .zip(components)
            .map(|((name, (bounds, _)), members)| SurfaceRegion {
                name,
                bounds,
                faces: members.iter().map(|&i| all[i]).collect(),
            })
            .collect();
        regions.sort_by(|a, b| a.name.cmp(&b.name));
        Ok(SurfaceRegions {
            world,
            regions,
            input: state.world().clone(),
            faces: imprint.faces,
            mesh_shifts,
            entities,
        })
    }

    /// The curves of the solved Surface Sketch `sketch` that split the Faces of `placement`, laid flat on `state`,
    /// imprinted into `world`: of the new Edges of the regions (module doc), those with two different regions on
    /// their sides, and only their ends split the Edges of the Faces. A curve with an end inside the Faces, and one
    /// on a join that does not separate what lies beside it, splits nothing.
    ///
    /// # Returns
    /// The new Edges of `world`, each with the entities lying on it, sorted and each once; none where no curve splits a
    /// Face.
    ///
    /// # Preconditions
    /// As [`SurfaceRegions::new`]; `world` is the World of `state`, or a copy of it.
    ///
    /// # Errors
    /// Those of [`SurfaceRegions::new`].
    ///
    /// # Cost
    /// That of [`SurfaceRegions::new`] without the bounds and the names, and a second imprint of the pieces kept.
    pub fn split(
        world: &mut World,
        state: &State,
        placement: &SurfacePlacement,
        sketch: &Sketch,
    ) -> Result<Vec<(EdgeId, Vec<Name>)>, FeatureError> {
        let (arrangement, pieces) = pieces_on_faces(placement, sketch)?;
        let mut trial = state.world().clone();
        let imprint = Imprint::new(&mut trial, state, placement, &arrangement, &pieces)?;
        let sheet = Sheet::new(&trial, placement, &imprint);
        let splits: Vec<bool> = imprint
            .new_edges
            .iter()
            .map(|n| sheet.separates(&trial, n.edge))
            .collect();
        let kept: Vec<(usize, FlatPiece)> = pieces
            .into_iter()
            .zip(&imprint.edge_of_piece)
            .filter(|(_, edge)| edge.is_some_and(|e| splits[e]))
            .map(|(piece, _)| piece)
            .collect();
        if kept.is_empty() {
            return Ok(Vec::new());
        }
        let split = Imprint::new(world, state, placement, &arrangement, &kept)?;
        Ok(split
            .new_edges
            .iter()
            .map(|n| {
                let mut entities: Vec<Name> = n
                    .carriers
                    .iter()
                    .map(|c| arrangement.curves[c.curve].name.clone())
                    .collect();
                entities.sort();
                entities.dedup();
                (n.edge, entities)
            })
            .collect())
    }

    /// The copy of the World the curves are imprinted into, which holds the Faces of the regions.
    pub fn world(&self) -> &World {
        &self.world
    }

    /// The regions, sorted by name.
    pub fn regions(&self) -> &[SurfaceRegion] {
        &self.regions
    }

    /// The World the regions were found on, before the imprint.
    pub fn input(&self) -> &World {
        &self.input
    }

    /// The Faces of the placement in [`SurfaceRegions::input`], in the order of its patches.
    pub fn faces(&self) -> &[FaceId] {
        &self.faces
    }

    /// The translation of the mesh parameters of `face` into the layout of its patch, if nonzero.
    pub(crate) fn mesh_shift(&self, face: FaceId) -> Option<Vec2> {
        self.mesh_shifts.get(&face).copied()
    }

    /// The entities lying on the Edge `edge` of the imprint that bounds a region, sorted, each once; none for any other
    /// Edge.
    pub fn entities_on(&self, edge: EdgeId) -> &[Name] {
        self.entities.get(&edge).map_or(&[], |names| &names[..])
    }

    /// A copy of the imprint in which the regions `chosen` (indices into [`SurfaceRegions::regions`]) are sheets of
    /// their own: every other Face of the Bodies of their Faces is deleted, and what remains of a Body is a sheet per
    /// connected piece ([`OperationsWorld::delete_faces`]), each a region or regions beside each other. Every Face of a
    /// region is named `face_name(region)`, after which a feature that builds on the regions names what it builds
    /// from them; the Edges keep their IDs ([`SurfaceRegions::entities_on`]). The regions as pieces of the Faces, e.g.
    /// for the Extrude of a Surface Sketch.
    ///
    /// # Returns
    /// The copy and the sheets in it.
    ///
    /// # Preconditions
    /// Every index of `chosen` names a region.
    ///
    /// # Cost
    /// A copy of the World (O(1)), the deletion of the other Faces of the Bodies, and a name per Face of the regions.
    pub fn sheets(&self, chosen: &[usize], face_name: impl Fn(&SurfaceRegion) -> Name) -> (World, Vec<BodyId>) {
        let mut world = self.world.clone();
        let kept: BTreeSet<FaceId> = chosen
            .iter()
            .flat_map(|&r| self.regions[r].faces.iter().map(|&(face, _)| face))
            .collect();
        let bodies: BTreeSet<BodyId> = kept.iter().map(|&face| world.face(face).body().id()).collect();
        let others: Vec<FaceId> = bodies
            .iter()
            .flat_map(|&body| world.body(body).faces().map(|face| face.id()))
            .filter(|face| !kept.contains(face))
            .collect();
        for &r in chosen {
            let region = &self.regions[r];
            for &(face, _) in &region.faces {
                world.face_mut(face).set_name(face_name(region));
            }
        }
        let sheets = match others.is_empty() {
            true => bodies.into_iter().collect(),
            false => world.delete_faces(&others),
        };
        (world, sheets)
    }
}

/// The nonzero translation by whole periods from the mesh of `face` to its patch, if any.
/// Each Edge in `on_new` has a PCurve in the patch. Its Lane after the imprint, moved by the shift of its Loop in
/// the Face layout, gives the same Edge in the mesh. Their difference at the same parameter fixes the translation
/// of the entire connected Face.
/// Without a new Edge the Face keeps its layout. Along the axis `winds` the patch repeats and the flattening
/// already carries every copy onto the main turn.
fn shift_to_patch(face: FaceRef<'_>, winds: Option<usize>, on_new: &BTreeMap<EdgeId, &NewEdge>) -> Option<Vec2> {
    let surface = face.surface();
    if !surface.is_periodic() {
        return None;
    }
    let (index, lane, new) = face.loops().enumerate().find_map(|(i, lp)| {
        lp.lanes()
            .find_map(|lane| Some((i, lane, on_new.get(&lane.edge().id())?)))
    })?;
    let t = (lane.edge().t0() + lane.edge().t1()) / 2.0;
    let mesh = lane.pcurve().eval(t) + face.uv_layout().shifts[index];
    let shift = surface.unrolled(Vec2::ZERO, new.pcurve.eval(t) - mesh);
    let shift = winds.map_or(shift, |axis| shift.with_component(axis, 0.0));
    (!equal_exact(
        &shift,
        &Vec2::ZERO,
        "whole periods, zero exactly where the layout stayed in place",
    ))
    .then_some(shift)
}

/// The edges of the arrangement of the solved Surface Sketch `sketch` cut into their pieces on the Faces of
/// `placement` (step 1 of the module doc, [`SurfacePlacement::pieces`]: a fixed curve converted from a Curve on the
/// Faces is that Curve), each with the index of its edge in the arrangement, in the order of the edges and along each.
/// A closed curve without nodes that is cut is taken over one period from the end of its first piece, so that its
/// pieces lie between its cuts.
///
/// # Errors
/// [`FeatureError::Sketch`] with the error of the arrangement; that of [`SurfacePlacement::pieces`].
///
/// # Cost
/// The arrangement; per curve of it a lookup of its entity; per edge its pieces.
fn pieces_on_faces(
    placement: &SurfacePlacement,
    sketch: &Sketch,
) -> Result<(Arrangement, Vec<(usize, FlatPiece)>), FeatureError> {
    let arrangement = sketch.arrangement().map_err(FeatureError::Sketch)?;
    let kept: Vec<_> = arrangement
        .curves
        .iter()
        .map(|named| sketch.curve_on_faces(&named.name))
        .collect();
    let mut pieces: Vec<(usize, FlatPiece)> = Vec::new();
    for (e, edge) in arrangement.edges.iter().enumerate() {
        let curve = &arrangement.curves[edge.curve].curve.curve;
        let on_faces = kept[edge.curve];
        let mut found = placement.pieces(curve, on_faces, edge.t0, edge.t1)?;
        let closed = edge.from.is_none() && edge.to.is_none();
        if closed && found.len() > 1 {
            // The range is one period of the curve; taken again from the end of its first piece, the curve is cut
            // there and nowhere else it was not cut before.
            let start = found[0].flat.range.1;
            found = placement.pieces(curve, on_faces, start, start + (edge.t1 - edge.t0))?;
        }
        pieces.extend(found.into_iter().map(|p| (e, p.flat)));
    }
    Ok((arrangement, pieces))
}

/// Pieces of curves on the Faces of a placement imprinted into a World (steps 2 and 3 of the module doc).
///
/// Invariant: `faces` are the Faces of the placement in the World before the imprint, in the order of its patches;
/// `patch_faces` holds per patch the Faces of the imprint on it; `edge_of_piece` holds per piece the index among
/// `new_edges` of the Edge it lies on, none for a piece lying on a lane; `join_pieces` holds per join of the
/// flattening the pieces of its Edge after the split. Established by [`Imprint::new`].
struct Imprint {
    faces: Vec<FaceId>,
    new_edges: Vec<NewEdge>,
    edge_of_piece: Vec<Option<usize>>,
    /// The entities covering an Edge of the Faces, by the piece of the Edge and the patch of the lane they cover.
    covered: BTreeMap<(EdgeId, usize), Vec<Carrier>>,
    join_pieces: Vec<Vec<EdgeId>>,
    patch_faces: Vec<Vec<FaceId>>,
}

impl Imprint {
    /// Imprints `pieces`, pieces of the edges of `arrangement` on the Faces of `placement` laid flat on `state`, into
    /// `world`: their ends become Vertices and split the Edges they lie on, those lying on no lane become new Edges of
    /// their Faces, and those lying on a lane cover it. The one piece of a closed curve without nodes that crosses no
    /// Edge is a ring Edge, without a Vertex, where its Curve and its curve in the parameter plane repeat over its
    /// range as a ring Edge must ([`pm_topology::EdgeRef::repeats_over_range`]); otherwise it runs from the Vertex of
    /// its two ends around to it.
    ///
    /// # Preconditions
    /// `placement` was laid on `state`; `world` is the World of `state` or an unchanged copy of it; every piece lies on
    /// the Faces of `placement` and belongs to the edge of `arrangement` it names, the pieces of each edge in their
    /// order along it.
    ///
    /// # Errors
    /// [`FeatureError::Sketch`] with [`SketchError::Crowded`] naming the entities whose ends on the Faces lie so close
    /// that they are neither one point nor apart.
    ///
    /// # Cost
    /// O(e log e) to group the e ends of the pieces; per piece its analytic Curve, and per piece that lies on a lane a
    /// projection per piece of that lane's Edge; per Face with new Edges `imprint_face`.
    fn new(
        world: &mut World,
        state: &State,
        placement: &SurfacePlacement,
        arrangement: &Arrangement,
        pieces: &[(usize, FlatPiece)],
    ) -> Result<Imprint, FeatureError> {
        let faces = face_ids(state, placement);
        let lane_edge = |(f, l, i): (usize, usize, usize)| {
            let face = state.world().face(faces[f]);
            face.loop_at(l)
                .lanes()
                .nth(i)
                .expect("a lane of the flattening is a lane of its Face")
                .edge()
                .id()
        };
        // Step 2: the ends of the pieces, two per piece, as points on the Faces, and their vertices.
        let mut members = Vec::with_capacity(2 * pieces.len());
        let mut crossings: Vec<Option<(EdgeId, f64)>> = Vec::with_capacity(2 * pieces.len());
        for (_, piece) in pieces {
            for end in 0..2 {
                let (member, crossing) = match piece.ends[end] {
                    Some(crossing) => {
                        let edge = world.edge(lane_edge(crossing.lane));
                        let vertex = edge.vertex_at(crossing.t);
                        let member = GroupMember {
                            position: edge.curve().eval(crossing.t),
                            tol: vertex.map_or(edge.tolerance(), |v| world.vertex(v).tolerance()),
                            vertex,
                            owner: vertex.map(|_| FACES),
                        };
                        (member, Some((edge.id(), crossing.t)))
                    }
                    None => {
                        let s = if end == 0 { piece.range.0 } else { piece.range.1 };
                        let uv = piece.pcurve.eval(piece.scale * s + piece.shift);
                        let member = GroupMember {
                            position: placement.flattening().patches()[piece.patch].surface.eval(uv.x, uv.y),
                            tol: LINEAR_RESOLUTION,
                            vertex: None,
                            owner: None,
                        };
                        (member, None)
                    }
                };
                members.push(member);
                crossings.push(crossing);
            }
        }
        let groups = PointGroups::new(&members, &links(arrangement, pieces))
            .map_err(|error| crowded(error, &members, arrangement, pieces))?;
        // A piece that is the whole of a closed curve without nodes, crossing no Edge, needs no Vertex: no other piece
        // ends on it and it splits no Edge. It is a ring where its curves repeat over its range (below).
        let mut per_edge: BTreeMap<usize, usize> = BTreeMap::new();
        for (e, _) in pieces {
            *per_edge.entry(*e).or_default() += 1;
        }
        let whole: Vec<bool> = pieces
            .iter()
            .map(|(e, piece)| {
                let edge = &arrangement.edges[*e];
                edge.from.is_none() && edge.to.is_none() && per_edge[e] == 1 && piece.ends.iter().all(Option::is_none)
            })
            .collect();
        // The Vertex of every group an Edge ends at, made where it is first needed.
        let mut vertices: Vec<Option<VertexId>> = groups.groups.iter().map(|g| g.vertex).collect();
        let mut vertex_of = |world: &mut World, member: usize| -> VertexId {
            let g = groups.group_of[member];
            let group = &groups.groups[g];
            *vertices[g].get_or_insert_with(|| world.add_vertex(group.position, Some(group.tol), None))
        };
        let mut splits: Vec<EdgeSplit> = Vec::new();
        for (m, crossing) in crossings.iter().enumerate() {
            if let Some((edge, t)) = *crossing {
                let vertex = vertex_of(world, m);
                splits.push(EdgeSplit { edge, t, vertex });
            }
        }
        let pieces_of: BTreeMap<EdgeId, Vec<EdgeId>> = world
            .split_edges(&splits)
            .into_iter()
            .map(|split| (split.edge, split.pieces))
            .collect();
        let edge_pieces = |edge: EdgeId| pieces_of.get(&edge).cloned().unwrap_or_else(|| vec![edge]);
        // Step 3: the new Edges, and the entities covering the Edges of the Faces.
        let mut new_edges: Vec<NewEdge> = Vec::new();
        let mut edge_of_piece: Vec<Option<usize>> = Vec::with_capacity(pieces.len());
        let mut covered: BTreeMap<(EdgeId, usize), Vec<Carrier>> = BTreeMap::new();
        for (i, (e, piece)) in pieces.iter().enumerate() {
            let surface = &placement.flattening().patches()[piece.patch].surface;
            let (curve, pcurve, scale, shift) = piece.pcurve.lane_on(surface);
            let at = |s: f64| scale * (piece.scale * s + piece.shift) + shift;
            let (a, b) = (at(piece.range.0), at(piece.range.1));
            // Whether the Curve runs along the edge of the arrangement: the parameter of the Curve is an affine map of
            // that of the curve of the flat, with a factor that is not zero.
            let forward = match compare_exact(a, b, "the ends of an affine map with a factor not zero of a range") {
                Ordering::Less => true,
                Ordering::Greater | Ordering::Equal => false,
            };
            let (t0, t1) = if forward { (a, b) } else { (b, a) };
            let carried = |along: bool| carriers(&arrangement.edges[*e], along);
            if let Some(lane) = piece.lies_on {
                let (f, l, k) = lane;
                let sides = match placement.flattening().patches()[f].loops[l][k].join {
                    Some(j) => placement.flattening().joins()[j]
                        .sides
                        .map(|(patch, _, _)| patch)
                        .to_vec(),
                    None => vec![f],
                };
                for p in edge_pieces(lane_edge(lane)) {
                    let edge = world.edge(p);
                    let middle = (edge.t0() + edge.t1()) / 2.0;
                    let tol = edge.tolerance() + LINEAR_RESOLUTION;
                    if let Some(same) = lies_along(edge.curve(), middle, &curve, (t0, t1), tol) {
                        for &side in &sides {
                            covered.entry((p, side)).or_default().extend(carried(same == forward));
                        }
                    }
                }
                edge_of_piece.push(None);
                continue;
            }
            // A ring has no start: its curves run on across the start of its range without a seam, so that it can be
            // cut anywhere. A whole closed curve whose curves do not (fitted from a pole to it, through which they
            // jump) ends at the one Vertex of its two ends.
            let ring = whole[i] && curve.repeats_over(t1 - t0) && pcurve.repeats_over(t1 - t0);
            if ring {
                let edge = world.add_edge(curve, t0, t1, None, None, None, None);
                edge_of_piece.push(Some(new_edges.len()));
                new_edges.push(NewEdge {
                    edge,
                    patch: piece.patch,
                    pcurve,
                    carriers: carried(forward),
                });
                continue;
            }
            let (start, end) = (vertex_of(world, 2 * i), vertex_of(world, 2 * i + 1));
            let middle = (t0 + t1) / 2.0;
            let lying = new_edges.iter_mut().enumerate().find_map(|(k, n)| {
                let edge = world.edge(n.edge);
                let ends = [edge.start().map(|v| v.id()), edge.end().map(|v| v.id())];
                let shares =
                    n.patch == piece.patch && (ends == [Some(start), Some(end)] || ends == [Some(end), Some(start)]);
                if !shares {
                    return None;
                }
                let tol = edge.tolerance() + LINEAR_RESOLUTION;
                lies_along(&curve, middle, edge.curve(), (edge.t0(), edge.t1()), tol).map(|same| (k, n, same))
            });
            if let Some((k, n, same)) = lying {
                n.carriers.extend(carried(same == forward));
                edge_of_piece.push(Some(k));
                continue;
            }
            let (from, to) = if forward { (start, end) } else { (end, start) };
            let edge = world.add_edge(curve, t0, t1, Some(from), Some(to), None, None);
            edge_of_piece.push(Some(new_edges.len()));
            new_edges.push(NewEdge {
                edge,
                patch: piece.patch,
                pcurve,
                carriers: carried(forward),
            });
        }
        let mut patch_faces: Vec<Vec<FaceId>> = Vec::with_capacity(faces.len());
        for (f, &face) in faces.iter().enumerate() {
            let on_face: Vec<(EdgeId, PCurve)> = new_edges
                .iter()
                .filter(|n| n.patch == f)
                .map(|n| (n.edge, n.pcurve.clone()))
                .collect();
            if on_face.is_empty() {
                patch_faces.push(vec![face]);
                continue;
            }
            let edges = aligned(world, face, on_face);
            patch_faces.push(world.imprint_face(face, &edges));
        }
        let join_pieces = placement
            .flattening()
            .joins()
            .iter()
            .map(|join| edge_pieces(lane_edge(join.sides[0])))
            .collect();
        Ok(Imprint {
            faces,
            new_edges,
            edge_of_piece,
            covered,
            join_pieces,
            patch_faces,
        })
    }
}

/// The regions of an imprint as sets of its Faces (step 4 of the module doc): the Faces joined across every piece of
/// a join that no curve covers.
///
/// Invariant: `all` holds every Face of the imprint on a Face of the placement with its patch, `index` the place of each
/// among them; `components` partitions the indices of `all`, and `region_of` gives for each its component. Established
/// by [`Sheet::new`].
struct Sheet {
    all: Vec<(FaceId, usize)>,
    index: BTreeMap<FaceId, usize>,
    region_of: Vec<usize>,
    components: Vec<Vec<usize>>,
}

impl Sheet {
    /// The regions of `imprint`, made in `world` on the Faces of `placement`.
    ///
    /// # Cost
    /// O(Faces of the imprint), and per piece of a join its lanes.
    fn new(world: &World, placement: &SurfacePlacement, imprint: &Imprint) -> Sheet {
        let all: Vec<(FaceId, usize)> = imprint
            .patch_faces
            .iter()
            .enumerate()
            .flat_map(|(f, pieces)| pieces.iter().map(move |&face| (face, f)))
            .collect();
        let index: BTreeMap<FaceId, usize> = all.iter().enumerate().map(|(i, &(face, _))| (face, i)).collect();
        let mut sets = DisjointSets::new(all.len());
        for (join, pieces) in placement.flattening().joins().iter().zip(&imprint.join_pieces) {
            for &p in pieces {
                if imprint.covered.contains_key(&(p, join.sides[0].0)) {
                    continue;
                }
                let sides: Vec<usize> = world
                    .edge(p)
                    .lanes()
                    .filter_map(|lane| index.get(&lane.face().id()).copied())
                    .collect();
                if let [a, b] = sides[..] {
                    sets.union(a, b);
                }
            }
        }
        let components = sets.groups();
        let mut region_of = vec![0; all.len()];
        for (r, members) in components.iter().enumerate() {
            for &i in members {
                region_of[i] = r;
            }
        }
        Sheet {
            all,
            index,
            region_of,
            components,
        }
    }

    /// Whether the Edge `edge` of `world` lies between two different regions: it has two lanes on Faces of the sheet,
    /// and their regions differ.
    ///
    /// # Cost
    /// O(lanes of the Edge · log Faces).
    fn separates(&self, world: &World, edge: EdgeId) -> bool {
        let sides: Vec<usize> = world
            .edge(edge)
            .lanes()
            .filter_map(|lane| self.index.get(&lane.face().id()))
            .map(|&i| self.region_of[i])
            .collect();
        matches!(sides[..], [a, b] if a != b)
    }
}

/// The Faces of `placement` in `state`, in the order of its patches.
///
/// # Preconditions
/// `placement` was laid on `state`.
fn face_ids(state: &State, placement: &SurfacePlacement) -> Vec<FaceId> {
    placement
        .faces()
        .iter()
        .map(|placed| match state.locate(&placed.name) {
            Some(Located::Face(face)) => face,
            found => panic!(
                "the Face {} of a placement lives in the state it was laid on, found {found:?}",
                placed.name.to_text()
            ),
        })
        .collect()
}

/// The links between the ends of `pieces` (member 2i the start of piece i, 2i + 1 its end) that the arrangement made
/// one point: the ends of the edges of `arrangement` at one node, and the two ends of a closed curve without nodes.
///
/// # Cost
/// O(pieces + nodes).
fn links(arrangement: &Arrangement, pieces: &[(usize, FlatPiece)]) -> Vec<(usize, usize)> {
    let mut links = Vec::new();
    let mut at_node: Vec<Option<usize>> = vec![None; arrangement.nodes.len()];
    let mut node = |node: Option<usize>, member: usize, links: &mut Vec<(usize, usize)>| {
        if let Some(n) = node {
            match at_node[n] {
                Some(first) => links.push((first, member)),
                None => at_node[n] = Some(member),
            }
        }
    };
    let mut first_of_edge: Option<(usize, usize)> = None;
    for (i, (e, piece)) in pieces.iter().enumerate() {
        let edge = &arrangement.edges[*e];
        if same_parameter(piece.range.0, edge.t0) {
            node(edge.from, 2 * i, &mut links);
        }
        if same_parameter(piece.range.1, edge.t1) {
            node(edge.to, 2 * i + 1, &mut links);
        }
        if first_of_edge.is_none_or(|(first, _)| first != *e) {
            first_of_edge = Some((*e, i));
        }
        let last = pieces.get(i + 1).is_none_or(|(next, _)| next != e);
        let closes = edge.from.is_none() && edge.to.is_none();
        if last && closes {
            // A closed curve without nodes begins where it ends.
            let (_, first) = first_of_edge.expect("the first piece of the edge was seen");
            if same_parameter(pieces[first].1.range.0, edge.t0) && same_parameter(piece.range.1, edge.t1) {
                links.push((2 * first, 2 * i + 1));
            }
        }
    }
    links
}

/// The entities on the edge `edge` of the arrangement, each with whether it runs the way a Curve runs that runs along
/// the edge where `along`, against it otherwise.
fn carriers(edge: &ArrangementEdge, along: bool) -> Vec<Carrier> {
    std::iter::once((edge.curve, true))
        .chain(edge.others.iter().map(|other| (other.curve, other.same)))
        .map(|(curve, same)| Carrier {
            curve,
            along: same == along,
        })
        .collect()
}

/// How the Curve `a` at `t` lies against the Curve `b` over `range`: Some(true) where its point lies on `b` within
/// `tol` (the sum of the tolerances of the two) and it runs the way `b` runs there, Some(false) where it runs against
/// it; none where the point lies off `b`, where they cross there (perpendicular within `tol` over the size of `b`), or
/// where a tangent vanishes, so that nothing tells the way.
///
/// # Cost
/// A projection onto `b`, two derivatives and a box of `b`.
fn lies_along(a: &Curve, t: f64, b: &Curve, range: (f64, f64), tol: f64) -> Option<bool> {
    let point = a.eval(t);
    let (s, distance) = b.project(point, range.0, range.1);
    match classify(distance, tol) {
        Comparison::Greater => return None,
        Comparison::Less | Comparison::Within => {}
    }
    let (ta, tb) = (a.derivative(t).normalized()?, b.derivative(s).normalized()?);
    let size = b.bounding_box(range.0, range.1).diagonal();
    match ta.side_within(tb, size, tol) {
        Comparison::Greater => Some(true),
        Comparison::Less => Some(false),
        Comparison::Within => None,
    }
}

/// The new Edges `edges` of `face` in `world` with their curves in the parameter plane of its Surface, moved by
/// multiples of the periods so that the curves of two Edges that share a Vertex meet there: from the first, every next
/// Edge one that shares a Vertex with those moved already where there is one, moved to begin or end where they put
/// that Vertex ([`GeometricAlgorithmsSurface::align_loop`]).
///
/// # Cost
/// O(edges²) to choose the order, one alignment per Edge; nothing on a Surface without periods.
fn aligned(world: &World, face: FaceId, edges: Vec<(EdgeId, PCurve)>) -> Vec<ImprintEdge> {
    let f = world.face(face);
    let surface = f.surface();
    if !surface.is_periodic() {
        return edges
            .into_iter()
            .map(|(edge, pcurve)| ImprintEdge { edge, pcurve })
            .collect();
    }
    let left = f.facing() == Facing::Outward;
    let ends = |edge: EdgeId| {
        let e = world.edge(edge);
        [e.start().map(|v| v.id()), e.end().map(|v| v.id())]
    };
    let mut at: BTreeMap<VertexId, Vec2> = BTreeMap::new();
    let mut moved: Vec<Option<PCurve>> = vec![None; edges.len()];
    for _ in 0..edges.len() {
        let left_over = || (0..edges.len()).filter(|&i| moved[i].is_none());
        let next = left_over()
            .find(|&i| ends(edges[i].0).iter().flatten().any(|v| at.contains_key(v)))
            .or_else(|| left_over().next())
            .expect("an Edge is left in every round");
        let (edge, pcurve) = &edges[next];
        let e = world.edge(*edge);
        let [start, end] = ends(*edge);
        let anchor = match (start.and_then(|v| at.get(&v)), end.and_then(|v| at.get(&v))) {
            (Some(&uv), _) => Some((uv, false)),
            (None, Some(&uv)) => Some((uv, true)),
            (None, None) => None,
        };
        let pcurve = match anchor {
            None => pcurve.clone(),
            Some((uv, reversed)) => {
                let piece = LoopPiece {
                    pcurve: pcurve.clone(),
                    t0: e.t0(),
                    t1: e.t1(),
                    reversed,
                };
                let mut curves = surface.align_loop(&[piece], Some(uv), left, LINEAR_RESOLUTION);
                curves.remove(0)
            }
        };
        if let Some(v) = start {
            at.entry(v).or_insert_with(|| pcurve.eval(e.t0()));
        }
        if let Some(v) = end {
            at.entry(v).or_insert_with(|| pcurve.eval(e.t1()));
        }
        moved[next] = Some(pcurve);
    }
    edges
        .into_iter()
        .zip(moved)
        .map(|((edge, _), pcurve)| ImprintEdge {
            edge,
            pcurve: pcurve.expect("every Edge was moved"),
        })
        .collect()
}

/// The error of points of the imprint that cannot be grouped: [`SketchError::Crowded`] naming the entities of the
/// pieces with an end among them (within the tolerance of the group, or at one of the two Vertices of the Faces it
/// would join), sorted.
fn crowded(
    error: GroupError,
    members: &[GroupMember],
    arrangement: &Arrangement,
    pieces: &[(usize, FlatPiece)],
) -> FeatureError {
    let among = |m: &GroupMember| match error {
        GroupError::ToleranceExceeded(at, tol) => m.position.coincides(at, tol),
        GroupError::BelowMinimumSize(a, b) => m.vertex == Some(a) || m.vertex == Some(b),
    };
    let mut names: Vec<Name> = members
        .iter()
        .enumerate()
        .filter(|(_, m)| among(m))
        .map(|(i, _)| {
            arrangement.curves[arrangement.edges[pieces[i / 2].0].curve]
                .name
                .clone()
        })
        .collect();
    names.sort();
    names.dedup();
    FeatureError::Sketch(SketchError::Crowded(names))
}
