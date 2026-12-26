//! The regions of a Surface Sketch: the pieces into which the images of its curves cut its Faces, as the regions of a
//! planar sketch are the pieces into which its curves cut the plane. They are found on the Faces, not in the flat, so
//! that one rule covers holes, rings and bands: a band between two rings around a cylinder is a region, whereas in the
//! flat it is an endless strip.
//!
//! 1. **Pieces.** The edges of the arrangement of the sketch's curves ([`Sketch::arrangement`]: cut at every meeting,
//!    also with copies on other turns and with the boundary; pieces lying on each other one edge; no edge removed as a
//!    bridge, since a ring around a band runs from a point to its copy, a bridge in the flat) are cut into their pieces
//!    on the Faces ([`SurfacePlacement::pieces`]). A closed curve without nodes has no start: where it is cut, its
//!    pieces lie between its cuts, one of them across the start of its parameter, and the two that meet at the cut it
//!    is taken from end on what it crosses there. The entities of the boundary are curves of the sketch like any other:
//!    they lie on the lanes that join nothing. A fixed curve converted from a Curve on the Faces (an Edge, the image of
//!    a curve of another Surface Sketch, and the boundary, which the Edges of the Faces are) is that Curve, on the lane
//!    of the Edge it lies on, ending on the lanes its ends cross: it covers the Edge it was converted from, and a new
//!    Edge of it is the Curve of the curve in the parameter plane it was converted from, as the image it was converted
//!    from is.
//! 2. **Vertices.** Every end of a piece is a point on the Faces: where it crosses an Edge, the point of the Edge at
//!    the parameter the pieces decided once ([`pm_geometric_algorithms::FlatCrossing`]); elsewhere its image. The ends
//!    are grouped by their position on the Faces ([`PointGroups`]), linked where the arrangement made them one point
//!    (the ends of edges at one node, the two ends of a closed curve without nodes), so that a node and its copies on
//!    other turns become one vertex. Two pieces of an edge that meet across a join end at the same point of its Edge.
//!    Pieces that meet at the cut of turns about a point, of one edge or at a node on it, are linked only where they
//!    come from the same side of it, since the image jumps there. A group keeps the Vertex of the Faces among its
//!    members, or is a new one where an Edge ends there; every Edge is split where a piece crosses it. The one piece of
//!    a closed curve without nodes that crosses no Edge has no start where its Curve and its curve in the parameter
//!    plane repeat over its range: it is a ring Edge, and its ends are no Vertex. Where they do not (the piece starts
//!    on a pole, across which the parameters jump), its two ends are one group, and its Edge runs from that Vertex
//!    around to it.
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
//! **Faces as they are.** A feature after the sketch (Split Line, the Extrude of a Surface Sketch) takes the pieces of
//! the Faces as they are when it regenerates under the regions of the sketch ([`PiecesUnderRegions`]): the images stay
//! those the sketch drew with its own flat, as long as a Face keeps its Surface, and an Edge made since the sketch
//! bounds a piece without bounding the region of its name, so that the name stays valid. A region lies within the
//! Faces of the sketch: the part of a Face as it is that lies beyond every Face of the sketch on its Surface lies under
//! no region, as a Face new since the sketch does, so the boundary of the Faces of the sketch on that Surface bounds
//! pieces there as an Edge made since does.
//!
//! 1. **Pieces** of the curves of the sketch on its own Faces, as in step 1, and of the boundary of its Faces on their
//!    Surfaces: per side of a join between two Faces on different Surfaces, its lane, cut where the pieces of the
//!    curves on that side end on the join, places one point within the linear resolution being one. A join has no
//!    image, since it bounds nothing in the sketch; where a Face as it is extends beyond it, it bounds the part beyond,
//!    which lies under no region. The ends of pieces at one place on a side of a join are one point. The two sides are
//!    cut each at its own places: the pieces on either side cross the join at parameters of its Edge that agree only
//!    within the accuracy of their fits.
//! 2. **Cut by the Faces as they are.** The Curve of each piece is cut by every Face as it is on the Surface of its
//!    patch, in space ([`FaceAlgorithmsFaceRef::crossings`]): a stretch inside the Face, decided by its middle, is a
//!    piece on it that ends on the lanes it crosses; a stretch along a lane lies on that lane. Each keeps the curve in
//!    the parameter plane of the piece it was cut from. A Face on another Surface (rebuilt, replaced or moved since)
//!    gets no piece. On a Face unchanged since the sketch ([`World::changed_faces`]) the pieces are those of step 1,
//!    the same the cut finds there, without cutting them again, and the boundary gets none: it is an Edge there. Of
//!    the boundary only the stretches inside a Face are kept, where the Face extends beyond the join; along a lane it
//!    is an Edge of the Face. Over a range where the Curve and its curve in the parameter plane repeat, a place on the
//!    boundary of a Face at one end of the range is the place at the other. The start of the range of a closed curve
//!    without nodes is moreover no place of it: where its one piece spans the range, the piece after the last place
//!    where it meets the boundary runs on across the ends of the range to the first, so that it is cut only where it
//!    meets the boundary. One that crosses no Edge and whose piece lies whole along a lane covers it as a whole and
//!    ends on no lane, as the one piece of a closed curve that crosses no Edge has no Vertex (step 2).
//! 3. **Imprint** of these pieces into a copy of the Faces as they are, as in steps 2 and 3; a new Edge of the boundary
//!    is named after the Edge of its join.
//! 4. **Under which region.** Every Face after the imprint lies under the region of the sketch whose Faces on its
//!    Surface hold its inner points ([`FaceAlgorithmsFaceRef::inner_points`]): on a Face whose pieces were cut, every
//!    one of them that lies inside one of those Faces or outside all of them decides, and so does one on the boundary
//!    between two Faces of one region (a join of two Faces of the sketch on one Surface, across which a Face grew),
//!    which lies in that region; all decide alike, since the pieces of the curves and of the boundary separate the
//!    regions and the part beyond. On a Face unchanged since the sketch its pieces are those that bound the Faces of
//!    the regions, and the first that decides is enough. A Face whose points lie outside all of them (beyond the Faces
//!    of the sketch) lies under no region.
//!
//! **Split Line** ([`PiecesUnderRegions::split`]) keeps of the new Edges of step 3 those between two Faces under two
//! different regions, or under a region and under none: it finds them on a copy of the World, then imprints only the
//! pieces of those Edges into the World it is given, so that only their ends split the Edges of the Faces and no slit
//! is left where a curve bounds nothing. An Edge made since the sketch splits nothing, nor does an image between two
//! Faces under no region; the boundary of the Faces of the sketch splits a Face that extends beyond it. A sketch in a
//! plane splits the Faces that lie in its plane, with the same steps ([`in_plane`]).

use std::borrow::Cow;
use std::cmp::Ordering;
use std::collections::btree_map::Entry;
use std::collections::{BTreeMap, BTreeSet};

use pm_errors::{Bug, BugKind};
use pm_face_algorithms::prelude::*;
use pm_face_algorithms::{Containment, LaneSpan};
use pm_geometric_algorithms::prelude::*;
use pm_geometric_algorithms::{CUT_TOLERANCE, FlatCrossing, FlatJoin, FlatPatch, FlatPiece, LoopPiece, Turns};
use pm_geometry::{Curve, CurveEval, PCurve, PCurveEval, Surface, SurfaceEval};
use pm_naming::{Bound, Name, RegionSide};
use pm_numerics::{
    Box3, Comparison, DisjointSets, LINEAR_RESOLUTION, Vec2, classify, compare_exact, compare_parameters, equal_exact,
    same_parameter,
};
use pm_operations::prelude::*;
use pm_operations::{EdgeSplit, GroupError, GroupMember, ImprintEdge, PointGroups};
use pm_oriented_geometry::{OrientedFaceRef, faces_space_box};
use pm_sketch::{Arrangement, ArrangementEdge, Sketch, SketchError};
use pm_topology::{BodyId, Direction, EdgeId, FaceId, FaceRef, Facing, LanePos, VertexId, World};
use pm_trace::Module;

use crate::error::{FeatureError, ParameterError};
use crate::reference::Located;
use crate::state::State;
use crate::surface_placement::{FacesPiece, SurfacePlacement, patches_of};

mod in_plane;
pub(crate) use in_plane::split_in_plane;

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
}

/// The pieces of the Faces of a Surface Sketch as they are for a feature after it, under the regions of the sketch
/// (module doc, Faces as they are).
///
/// Invariant: `regions` holds per region of the sketch, in the order of its [`SurfaceRegions`], its name and the Faces
/// of `world` that lie under it, ascending, none under two regions and possibly none at all; `entities` holds per Edge
/// of `world` that an image of the sketch lies on (a new Edge, or an Edge of the Faces it covers) the entities lying on
/// it, sorted, each once; a new Edge along a join of the Faces of the sketch, which no entity lies on, has no entry.
/// Established by [`PiecesUnderRegions::new`].
///
/// # Cost
/// A copy of the World, O(1) and sharing everything the imprint leaves; the Faces, Edges and Vertices the imprint adds;
/// per region its name and its Faces; per Edge with an image its entities.
#[derive(Clone, Debug)]
pub struct PiecesUnderRegions {
    world: World,
    regions: Vec<(Name, Vec<FaceId>)>,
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

/// A place on a side of a join of the Faces of a Surface Sketch: the lane of the join on the patch of that side,
/// (patch, loop, lane), and the parameter of the Edge of the join there.
type JoinPlace = ((usize, usize, usize), f64);

/// A piece to imprint (steps 2 and 3 of the module doc): a piece of a curve of the flat on one patch, what it is a
/// piece of, and per end the place on a join of the Faces of the sketch where it ends, if it ends at one.
#[derive(Clone, Debug)]
struct Piece {
    of: PieceOf,
    flat: FlatPiece,
    /// Per end, from where the piece comes to it against the cut of turns about a point.
    at_cut: [AtCut; 2],
    /// Per end, the place on the side of a join on its patch where the end lies, where a piece of the sketch on that
    /// patch ends there (module doc, Faces as they are, step 1): ends at one such place are one point. None elsewhere,
    /// and on the sketch's own Faces.
    at_join: [Option<JoinPlace>; 2],
}

/// What a piece to imprint is a piece of.
#[derive(Clone, Debug)]
enum PieceOf {
    /// The edge of the arrangement with this index.
    Edge(usize),
    /// The boundary of the Faces of the sketch on the Surface of its patch, along a join with a Face on another
    /// Surface (module doc, Faces as they are, step 1): no entity lies on it. With the name of the Edge of the join in
    /// the World of the sketch, after which it is named: a finished state names every Edge, since an Edge is unnamed
    /// only inside the feature that creates it ([`pm_topology::Edge::name`]).
    Boundary(Name),
}

/// From where a piece comes to one of its ends, against the cut of turns about a point ([`Turns::cut`]), where the flat
/// ends on both sides: ends at one point of the flat on the cut are one point of the Faces where they come to it from
/// the same side, and two places where they come from both.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
enum AtCut {
    /// The end does not lie on the cut.
    Away,
    /// It lies on the cut, and the piece left of the ray from the centre.
    Left,
    /// It lies on the cut, and the piece right of the ray from the centre.
    Right,
    /// The piece runs along the cut there, so that the flat does not tell its side.
    Along,
}

impl AtCut {
    /// For the start and the end of the piece of `curve` over `range` in the flat with the turns `turns`. A piece runs
    /// along the cut where its direction at the end leaves it by no more than [`CUT_TOLERANCE`] over the way to the
    /// middle of the piece.
    ///
    /// # Cost
    /// O(1): three points of the curve, and a derivative per end on the cut.
    fn of_ends(curve: &Curve, range: (f64, f64), turns: &Turns) -> [AtCut; 2] {
        let middle = curve.eval((range.0 + range.1) / 2.0).xy();
        [(range.0, 1.0), (range.1, -1.0)].map(|(t, inward)| {
            let end = curve.eval(t).xy();
            let Some((_, ray)) = turns.cut().filter(|_| turns.is_on_cut(end, CUT_TOLERANCE)) else {
                return AtCut::Away;
            };
            let Some(into) = (curve.derivative(t).xy() * inward).normalized() else {
                return AtCut::Along;
            };
            match into.side_within(ray.perpendicular(), (middle - end).length(), CUT_TOLERANCE) {
                Comparison::Greater => AtCut::Left,
                Comparison::Less => AtCut::Right,
                Comparison::Within => AtCut::Along,
            }
        })
    }
}

impl Piece {
    /// The piece `flat` of the edge `e` of the arrangement, which lies on `curve` of the flat with the turns `turns`,
    /// ending at the places `at_join` of joins.
    fn of_edge(e: usize, flat: FlatPiece, curve: &Curve, turns: &Turns, at_join: [Option<JoinPlace>; 2]) -> Piece {
        Piece {
            of: PieceOf::Edge(e),
            at_cut: AtCut::of_ends(curve, flat.range, turns),
            flat,
            at_join,
        }
    }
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
        let (arrangement, pieces) = pieces_on_faces(placement, sketch, None)?;
        let patches = Patches::of_placement(state, placement);
        let mut world = state.world().clone();
        let imprint = Imprint::new(&mut world, state.world(), &patches, &arrangement, &pieces)?;
        let sheet = Sheet::new(&world, &patches.joins, &imprint);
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
            faces: patches.faces,
            mesh_shifts,
        })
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
}

impl PiecesUnderRegions {
    /// The pieces of the Faces `faces` of `input`, the Faces of a Surface Sketch as they are for a feature after it,
    /// under the regions `regions` of the solved sketch `sketch` on its Faces `placement` (module doc, Faces as they
    /// are). Where nothing changed the Faces since the sketch, the pieces under each region are its own Faces.
    ///
    /// # Parameters
    /// - `input`: the World of the feature before it.
    /// - `faces`: the Faces of the sketch in `input`, each once, also those of its references split since.
    /// - `placement`, `sketch`, `regions`: the sketch as it was regenerated: its Faces laid flat, the solved sketch in
    ///   that flat and its regions on those Faces.
    ///
    /// # Errors
    /// Those of [`SurfaceRegions::new`] where the pieces of the sketch cannot be formed or imprinted;
    /// [`ParameterError::FlatteningFails`] naming a Face of `faces` by whose boundary a piece cannot be cut.
    ///
    /// # Preconditions
    /// `regions` are those of `sketch` on `placement` ([`SurfaceRegions::new`]); every Face of `faces` lives in
    /// `input`, each once.
    ///
    /// # Cost
    /// The pieces of the sketch on its Faces; the Faces changed since the sketch ([`World::changed_faces`]); per piece
    /// on a Face changed since, and per stretch of a side of a join between two Surfaces on such a Face, its analytic
    /// Curve and per Face of `faces` on its Surface the crossings with its boundary; the imprint of the pieces (as for
    /// [`SurfaceRegions::new`]); per Face of the imprint the classification of its inner points against the Faces of
    /// the regions on its Surface.
    pub fn new(
        input: &World,
        faces: &[FaceId],
        placement: &SurfacePlacement,
        sketch: &Sketch,
        regions: &SurfaceRegions,
    ) -> Result<PiecesUnderRegions, FeatureError> {
        let unchanged = unchanged_patches(input, faces, regions);
        PiecesUnderRegions::found(input, faces, placement, sketch, regions, &unchanged)
    }

    /// [`PiecesUnderRegions::new`], with the pieces on the patches of `placement` whose Faces are known unchanged since
    /// the sketch taken as the sketch cut them: per patch the index among `faces` of its Face where it is unchanged
    /// ([`unchanged_patches`]), and none where it changed or is not known unchanged, so that its pieces are cut by the
    /// Faces as they are. On an unchanged Face that gives the same pieces as the cut, which is the general case: none
    /// known unchanged.
    ///
    /// # Preconditions
    /// As [`PiecesUnderRegions::new`]; `unchanged` has an entry per patch of `placement`, and each index it holds names
    /// the Face of that patch, unchanged in `input` since the sketch.
    ///
    /// # Errors
    /// Those of [`PiecesUnderRegions::new`].
    ///
    /// # Cost
    /// That of [`PiecesUnderRegions::new`], without the crossings of the pieces on the patches known unchanged.
    pub(crate) fn found(
        input: &World,
        faces: &[FaceId],
        placement: &SurfacePlacement,
        sketch: &Sketch,
        regions: &SurfaceRegions,
        unchanged: &[Option<usize>],
    ) -> Result<PiecesUnderRegions, FeatureError> {
        let mut world = input.clone();
        let under = Under::new(&mut world, input, faces, placement, sketch, regions, unchanged)?;
        let mut pieces: Vec<Vec<FaceId>> = vec![Vec::new(); regions.regions().len()];
        for (&face, &r) in &under.region_of {
            pieces[r].push(face);
        }
        let mut entities: BTreeMap<EdgeId, Vec<Name>> = BTreeMap::new();
        let names = |carriers: &[Carrier]| -> Vec<Name> {
            carriers
                .iter()
                .map(|c| under.arrangement.curves[c.curve].name.clone())
                .collect()
        };
        for n in under.imprint.new_edges.iter().filter(|n| !n.carriers.is_empty()) {
            entities.entry(n.edge).or_default().extend(names(&n.carriers));
        }
        for (&(edge, _), carriers) in &under.imprint.covered {
            entities.entry(edge).or_default().extend(names(carriers));
        }
        for on in entities.values_mut() {
            on.sort();
            on.dedup();
        }
        Ok(PiecesUnderRegions {
            world,
            regions: regions
                .regions()
                .iter()
                .zip(pieces)
                .map(|(region, pieces)| (region.name.clone(), pieces))
                .collect(),
            entities,
        })
    }

    /// The curves of the solved Surface Sketch `sketch` that split the Faces `faces` of `input` as they are, imprinted
    /// into `world`: of the new Edges of the pieces under the regions `regions` (module doc, Faces as they are), those
    /// between two Faces under two different regions or under a region and under none (the boundary of the Faces of
    /// the sketch where a Face extends beyond them), and only their ends split the Edges of the Faces. A curve with an
    /// end inside the Faces and a curve on a join that does not separate what lies beside it split nothing.
    ///
    /// # Returns
    /// The new Edges of `world`, each with the names it is named after, sorted and each once: the entities lying on it,
    /// or for the boundary of the Faces of the sketch along a join, which no entity lies on, the name of the Edge of
    /// that join; none where no curve splits a Face.
    ///
    /// # Preconditions
    /// As [`PiecesUnderRegions::new`]; `world` is `input`, or a copy of it.
    ///
    /// # Errors
    /// Those of [`PiecesUnderRegions::new`].
    ///
    /// # Cost
    /// That of [`PiecesUnderRegions::new`], and a second imprint of the pieces kept.
    pub fn split(
        world: &mut World,
        input: &World,
        faces: &[FaceId],
        placement: &SurfacePlacement,
        sketch: &Sketch,
        regions: &SurfaceRegions,
    ) -> Result<Vec<(EdgeId, Vec<Name>)>, FeatureError> {
        let mut trial = input.clone();
        let unchanged = unchanged_patches(input, faces, regions);
        let under = Under::new(&mut trial, input, faces, placement, sketch, regions, &unchanged)?;
        let splits: Vec<bool> = under
            .imprint
            .new_edges
            .iter()
            .map(|n| {
                let sides: Vec<Option<usize>> = trial
                    .edge(n.edge)
                    .lanes()
                    .map(|lane| under.region_of.get(&lane.face().id()).copied())
                    .collect();
                matches!(sides[..], [a, b] if a != b)
            })
            .collect();
        let Under {
            arrangement,
            pieces,
            imprint,
            patches,
            ..
        } = under;
        imprint.repeated(world, input, &patches, &arrangement, pieces, &splits)
    }

    /// The copy of the World the pieces are imprinted into, which holds the Faces under the regions.
    pub fn world(&self) -> &World {
        &self.world
    }

    /// Per region of the sketch, in the order of its [`SurfaceRegions::regions`], its name and the Faces of
    /// [`PiecesUnderRegions::world`] under it, ascending; none for a region with no piece on the Faces as they are.
    pub fn regions(&self) -> &[(Name, Vec<FaceId>)] {
        &self.regions
    }

    /// The entities lying on the Edge `edge` of [`PiecesUnderRegions::world`], sorted, each once; none for an Edge no
    /// image lies on, e.g. one made since the sketch.
    pub fn entities_on(&self, edge: EdgeId) -> &[Name] {
        self.entities.get(&edge).map_or(&[], |names| &names[..])
    }

    /// A copy of the imprint in which the pieces under the regions `chosen` (indices into
    /// [`PiecesUnderRegions::regions`]) are sheets of their own: every other Face of their Bodies is deleted, and what
    /// remains of a Body is a sheet per connected piece ([`OperationsWorld::delete_faces`]), each the pieces of a
    /// region or of regions beside each other. Every Face under a region is named `face_name(name)` after the name of
    /// its region, after which a feature that builds on the regions names what it builds from them; the Edges keep
    /// their IDs ([`PiecesUnderRegions::entities_on`]). For the Extrude of a Surface Sketch.
    ///
    /// # Returns
    /// The copy and the sheets in it; no sheet where no region of `chosen` has a piece.
    ///
    /// # Preconditions
    /// Every index of `chosen` names a region.
    ///
    /// # Cost
    /// A copy of the World (O(1)), the deletion of the other Faces of the Bodies, and a name per Face under the
    /// regions.
    pub fn sheets(&self, chosen: &[usize], face_name: impl Fn(&Name) -> Name) -> (World, Vec<BodyId>) {
        let mut world = self.world.clone();
        let kept: BTreeSet<FaceId> = chosen.iter().flat_map(|&r| self.regions[r].1.iter().copied()).collect();
        let bodies: BTreeSet<BodyId> = kept.iter().map(|&face| world.face(face).body().id()).collect();
        let others: Vec<FaceId> = bodies
            .iter()
            .flat_map(|&body| world.body(body).faces().map(|face| face.id()))
            .filter(|face| !kept.contains(face))
            .collect();
        for &r in chosen {
            let (name, faces) = &self.regions[r];
            for &face in faces {
                world.face_mut(face).set_name(face_name(name));
            }
        }
        let sheets = match others.is_empty() {
            true => bodies.into_iter().collect(),
            false => world.delete_faces(&others),
        };
        (world, sheets)
    }
}

/// The pieces of a Surface Sketch on the Faces as they are, imprinted, with the region each Face of the imprint lies
/// under (steps 1 to 4 of the module doc, Faces as they are).
///
/// Invariant: `pieces` are pieces of the edges of `arrangement` and of the boundary of the Faces of the sketch on the
/// Faces of `patches`, imprinted as `imprint`; `region_of` holds every Face of the imprint that lies under a region,
/// with the index of that region. Established by [`Under::new`].
struct Under {
    arrangement: Arrangement,
    pieces: Vec<Piece>,
    imprint: Imprint,
    patches: Patches<'static>,
    region_of: BTreeMap<FaceId, usize>,
}

impl Under {
    /// The pieces of the sketch `sketch` on `placement`, and of the boundary of its Faces along their joins, cut by the
    /// Faces `faces` of `input` but on the patches `unchanged` ([`PiecesUnderRegions::found`]), imprinted into
    /// `world`, and the regions of `regions` the Faces of the imprint lie under ([`PiecesUnderRegions::new`]).
    ///
    /// # Preconditions
    /// As [`PiecesUnderRegions::found`]; `world` is `input`, or a copy of it.
    ///
    /// # Errors
    /// Those of [`PiecesUnderRegions::new`].
    fn new(
        world: &mut World,
        input: &World,
        faces: &[FaceId],
        placement: &SurfacePlacement,
        sketch: &Sketch,
        regions: &SurfaceRegions,
        unchanged: &[Option<usize>],
    ) -> Result<Under, FeatureError> {
        let patches = Patches::as_they_are(input, faces);
        let as_they_are = AsTheyAre {
            input,
            patches: &patches,
            unchanged,
            regions,
        };
        let (arrangement, pieces) = pieces_on_faces(placement, sketch, Some(&as_they_are))?;
        let imprint = Imprint::new(world, input, &patches, &arrangement, &pieces)?;
        let mut region_of = BTreeMap::new();
        for (f, on_patch) in imprint.patch_faces.iter().enumerate() {
            let cut = !unchanged.contains(&Some(f));
            for &face in on_patch {
                if let Some(r) = region_under(world.face(face), &patches.patches[f].surface, cut, placement, regions) {
                    region_of.insert(face, r);
                }
            }
        }
        Ok(Under {
            arrangement,
            pieces,
            imprint,
            patches,
            region_of,
        })
    }
}

/// Per patch of the placement of `regions`, the index among `faces` (the Faces of the sketch in `input`) of its Face
/// where that Face is unchanged in `input` since the regions were found ([`World::changed_faces`] against
/// [`SurfaceRegions::input`]: its Surface, boundary and the names of its boundary as they were); none where it changed,
/// is gone, or `input` is of another family of IDs, which knows no object of the sketch's World.
///
/// # Cost
/// That of [`World::changed_faces`], and O(patches · Faces) to find the Faces.
fn unchanged_patches(input: &World, faces: &[FaceId], regions: &SurfaceRegions) -> Vec<Option<usize>> {
    let changed = input
        .faces()
        .same_family(regions.input().faces())
        .then(|| input.changed_faces(regions.input()));
    regions
        .faces()
        .iter()
        .map(|face| match &changed {
            Some(changed) if !changed.contains(face) => faces.iter().position(|f| f == face),
            _ => None,
        })
        .collect()
}

/// The region of `regions`, the regions of a Surface Sketch on its Faces `placement`, that the Face `face` on the
/// Surface `surface` lies under (step 4 of the module doc, Faces as they are): that of the Face of the regions on that
/// Surface inside which the inner points of `face` ([`FaceAlgorithmsFaceRef::inner_points`]) lie; none where they lie
/// outside all of them, where no Face of the regions lies on `surface`, or where no inner point decides. An inner
/// point on the boundary between two Faces of one region, as on a join of two Faces of the sketch on one Surface,
/// lies in that region and decides it; one on the boundary of a single Face, or between Faces of different regions,
/// decides nothing. Where `cut`, the pieces on the Face of `face` were cut by the Faces as they are, and every inner
/// point that decides is tried; elsewhere they are the sketch's own, imprinted as the sketch imprinted them, so that
/// `face` is a Face of a region, and the first is enough.
///
/// # Preconditions
/// The pieces imprinted into the World of `face`, of the curves and of the boundary of the Faces of the sketch,
/// separate the regions from each other and from the part beyond them: every inner point that decides decides the
/// same. A violation found raises a bug ([`BugKind::Inconsistent`]) naming `face`.
///
/// # Cost
/// A comparison of Surfaces per Face of the regions; per inner point tried, a classification per Face of the regions
/// on `surface`.
fn region_under(
    face: FaceRef<'_>,
    surface: &Surface,
    cut: bool,
    placement: &SurfacePlacement,
    regions: &SurfaceRegions,
) -> Option<usize> {
    let patches = placement.flattening().patches();
    let candidates: Vec<(FaceRef<'_>, usize)> = regions
        .regions()
        .iter()
        .enumerate()
        .flat_map(|(r, region)| region.faces.iter().map(move |&(f, patch)| (f, patch, r)))
        .filter(|&(_, patch, _)| patches[patch].surface == *surface)
        .map(|(f, _, r)| (regions.world().face(f), r))
        .collect();
    if candidates.is_empty() {
        return None;
    }
    // The region of the first inner point that decides, as Some(region or none).
    let mut found: Option<Option<usize>> = None;
    for uv in face.inner_points() {
        let mut inside = None;
        // The regions of the Faces whose boundary holds the point.
        let mut beside: Vec<usize> = Vec::new();
        for &(candidate, r) in &candidates {
            match candidate.classify(uv) {
                Containment::Inside => {
                    inside = Some(r);
                    break;
                }
                Containment::Boundary(..) => beside.push(r),
                Containment::Outside => {}
            }
        }
        let under = match (inside, &beside[..]) {
            (Some(r), _) => Some(r),
            (None, []) => None,
            // Between two Faces of one region: in that region.
            (None, [first, rest @ ..]) if !rest.is_empty() && rest.iter().all(|r| r == first) => Some(*first),
            (None, _) => continue,
        };
        match found {
            None => found = Some(under),
            Some(first) if first == under => {}
            Some(first) => {
                let name = |r: Option<usize>| r.map_or("none".to_string(), |r| regions.regions()[r].name.to_text());
                Bug::raise(
                    BugKind::Inconsistent,
                    Module::Features,
                    vec![face.name().clone()],
                    format!(
                        "the inner points of a Face of the pieces under the regions of a Surface Sketch lie under the \
                         region {} and under {}",
                        name(first),
                        name(under)
                    ),
                )
            }
        }
        if !cut {
            break;
        }
    }
    found.flatten()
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
/// pieces lie between its cuts. An edge several curves lie on is a piece of each of them: where it is found to run
/// through a Face or past the Faces by the curve that gives it, but along lanes all the way by another, as an arc that
/// starts at a corner of the Faces tangent to their boundary is within the resolution, it is given by that one. With
/// `as_they_are`, the Faces of a feature after the sketch in the World before it, the pieces are cut by those Faces
/// ([`cut_by_faces`], step 2 of the module doc, Faces as they are), but those on a Face unchanged since the sketch,
/// which stay as the sketch cut them, on the same loops and lanes; a piece whose curves repeat over its range is cut
/// with its ends as one place, and the one piece of a closed curve without nodes that crosses no Edge and lies whole
/// along a lane ends on no lane. Each end of such a piece at an end of the piece it was cut from keeps the place on a
/// join it lay at; after them come the pieces of the boundary of the Faces of the sketch along joins between two
/// Surfaces ([`boundary_pieces`]).
///
/// # Errors
/// [`FeatureError::Sketch`] with the error of the arrangement; that of [`SurfacePlacement::pieces`]; that of
/// [`cut_by_faces`].
///
/// # Cost
/// The arrangement; per curve of it a lookup of its entity; per edge its pieces, by further curves on it where one
/// lies on no lane; and with `as_they_are` the cuts of
/// each and the pieces of the boundary.
fn pieces_on_faces(
    placement: &SurfacePlacement,
    sketch: &Sketch,
    as_they_are: Option<&AsTheyAre<'_>>,
) -> Result<(Arrangement, Vec<Piece>), FeatureError> {
    let mut arrangement = sketch.arrangement().map_err(FeatureError::Sketch)?;
    let kept: Vec<_> = arrangement
        .curves
        .iter()
        .map(|named| sketch.curve_on_faces(&named.name))
        .collect();
    let flat_patches = placement.flattening().patches();
    let turns = placement.flattening().turns();
    // The place on the side of a join where an end of a piece crosses it: the lane of the piece's patch.
    let on_join = |crossing: Option<FlatCrossing>| {
        crossing.and_then(|c| {
            let (p, l, k) = c.lane;
            flat_patches[p].loops[l][k].join.map(|_| (c.lane, c.t))
        })
    };
    let mut crossed: Vec<JoinPlace> = Vec::new();
    let mut pieces: Vec<Piece> = Vec::new();
    let Arrangement { curves, edges, .. } = &mut arrangement;
    let pieces_of =
        |edge: &ArrangementEdge| placement.pieces(&curves[edge.curve].curve.curve, kept[edge.curve], edge.t0, edge.t1);
    // A curve that passes the Faces by, within the resolution of their boundary, has no piece on them.
    let along_lanes =
        |found: &[FacesPiece]| !found.is_empty() && found.iter().all(|piece| piece.flat.lies_on.is_some());
    for (e, edge) in edges.iter_mut().enumerate() {
        let mut found = pieces_of(edge)?;
        for k in 0..edge.others.len() {
            if along_lanes(&found) {
                break;
            }
            let on_other = edge.on_other(k);
            let by_other = pieces_of(&on_other)?;
            if along_lanes(&by_other) {
                (*edge, found) = (on_other, by_other);
            }
        }
        let curve = &curves[edge.curve].curve.curve;
        let on_faces = kept[edge.curve];
        let period = edge.t1 - edge.t0;
        let closed = edge.from.is_none() && edge.to.is_none();
        if closed && found.len() > 1 {
            // The range is one period of the curve; taken again from the end of its first piece, the curve is cut
            // there and nowhere else it was not cut before, and its first and last piece both end on what it crosses
            // there, as two pieces meeting at a crossing do (`Flattening::pieces`).
            let start = found[0].flat.range.1;
            found = placement.pieces(curve, on_faces, start, start + period)?;
        }
        let flat: Vec<FlatPiece> = found.into_iter().map(|p| p.flat).collect();
        let Some(&AsTheyAre {
            input,
            patches,
            unchanged,
            ..
        }) = as_they_are
        else {
            let whole = |flat| Piece::of_edge(e, flat, curve, &turns, [None, None]);
            pieces.extend(flat.into_iter().map(whole));
            continue;
        };
        let mut cut: Vec<Piece> = Vec::new();
        for piece in &flat {
            let at = piece.ends.map(on_join);
            crossed.extend(at.iter().flatten());
            let found = match unchanged[piece.patch] {
                // The Face is the one the sketch cut the piece on: its loops and lanes are those of the patch.
                Some(f) => vec![FlatPiece {
                    patch: f,
                    ends: piece.ends.map(|end| {
                        end.map(|crossing| FlatCrossing {
                            lane: (f, crossing.lane.1, crossing.lane.2),
                            ..crossing
                        })
                    }),
                    lies_on: piece.lies_on.map(|(_, l, k)| (f, l, k)),
                    ..piece.clone()
                }],
                None => cut_by_faces(input, patches, placement, piece, closed)?,
            };
            cut.extend(found.into_iter().map(|flat| {
                let kept_at = |k: usize, s: f64, of: f64| {
                    at[k].filter(|_| {
                        equal_exact(
                            &s,
                            &of,
                            "an end of a cut piece, given as the end of the piece it was cut from where it is that end",
                        )
                    })
                };
                let at_join = [
                    kept_at(0, flat.range.0, piece.range.0),
                    kept_at(1, flat.range.1, piece.range.1),
                ];
                Piece::of_edge(e, flat, curve, &turns, at_join)
            }));
        }
        if let ([whole], true) = (&flat[..], closed) {
            let spans = |p: &Piece| {
                equal_exact(
                    &p.flat.range,
                    &whole.range,
                    "the ends of a range, given as the cut piece's where it reaches them",
                )
            };
            // The whole closed curve on one Face: a piece along a lane covers it as a whole and ends on none of it
            // where the curve crosses no Edge, as the one piece of the flat does.
            if cut.iter().all(spans) && whole.ends.iter().all(Option::is_none) {
                for piece in cut.iter_mut().filter(|p| p.flat.lies_on.is_some()) {
                    piece.flat.ends = [None, None];
                }
            }
        }
        pieces.extend(cut);
    }
    if let Some(as_they_are) = as_they_are {
        pieces.extend(boundary_pieces(placement, as_they_are, crossed)?);
    }
    Ok((arrangement, pieces))
}

/// The pieces of the boundary of the Faces of a Surface Sketch on their Surfaces along the joins between two Faces on
/// different Surfaces, on the Faces as they are `as_they_are` (step 1 of the module doc, Faces as they are): per side
/// of such a join on a patch of `placement` whose Face is not known unchanged since the sketch, its lane cut at the
/// places among `crossed` on that lane, where pieces of the sketch on that patch end on the join, places that are one
/// point within the linear resolution being one; each stretch cut by the Faces as they are ([`cut_by_faces`]), of
/// which those inside a Face are kept: there the Face extends beyond the join. Where the cut finds a stretch along a
/// lane, the join is an Edge of the Face there, as it is everywhere on a Face unchanged since the sketch. Each end at
/// an end of its stretch keeps its place, the two ends of the lane of a closed Edge one place.
///
/// The sides of a join are cut each at the places of the pieces on its own patch: the pieces on the two sides of a
/// join cross it at parameters of its Edge that agree within the accuracy of the curves in the parameter planes, which
/// are fits on a Surface laid flat by a fit, and not exactly.
///
/// # Errors
/// That of [`cut_by_faces`].
///
/// # Cost
/// O(c log c) to sort the c places; per side of a join between two Surfaces on a Face not known unchanged, the analytic
/// Curve of its lane, a point of it per place, and per stretch that of [`cut_by_faces`].
fn boundary_pieces(
    placement: &SurfacePlacement,
    as_they_are: &AsTheyAre<'_>,
    mut crossed: Vec<JoinPlace>,
) -> Result<Vec<Piece>, FeatureError> {
    let AsTheyAre {
        input,
        patches,
        unchanged,
        regions,
    } = *as_they_are;
    let flattening = placement.flattening();
    let flat_patches = flattening.patches();
    crossed.sort_by(|&a, &b| compare_places(a, b));
    let mut found = Vec::new();
    for join in flattening.joins() {
        let [(p, _, _), (q, _, _)] = join.sides;
        if flat_patches[p].surface == flat_patches[q].surface {
            continue;
        }
        for side in join.sides {
            let (p, l, k) = side;
            if unchanged[p].is_some() {
                continue;
            }
            let lane = &flat_patches[p].loops[l][k];
            let (t0, t1) = lane.range;
            let name = regions
                .input()
                .face(regions.faces()[p])
                .loop_at(l)
                .lanes()
                .nth(k)
                .expect("a lane of the flattening is a lane of its Face")
                .edge()
                .name()
                .expect("a finished state names every Edge: it is unnamed only inside the feature that creates it")
                .clone();
            let whole = FlatPiece {
                range: (t0, t1),
                patch: p,
                turn: 0,
                pcurve: lane.pcurve.clone(),
                scale: 1.0,
                shift: 0.0,
                exact: true,
                ends: [None, None],
                lies_on: Some(side),
            };
            let image = PieceCurve::new(&whole, &flat_patches[p].surface);
            let closes = image.repeats(&whole);
            let place = |t: f64| {
                let end = equal_exact(&t, &t1, "the end of the range of a lane, given as that end");
                (side, if closes && end { t0 } else { t })
            };
            let point = |t: f64| image.curve.eval(image.at(t));
            let apart = |a: f64, b: f64| {
                let distance = (point(a) - point(b)).length();
                classify(distance, LINEAR_RESOLUTION) == Comparison::Greater
            };
            let mut cuts = vec![t0];
            for &(_, t) in crossed.iter().filter(|(on, _)| *on == side) {
                let last = *cuts.last().expect("the start of the lane");
                let after = compare_exact(t, last, "a place on the Edge of a join against the last cut before it");
                if after == Ordering::Greater && apart(last, t) && apart(t, t1) {
                    cuts.push(t);
                }
            }
            cuts.push(t1);
            for stretch in cuts.windows(2) {
                let (a, b) = (stretch[0], stretch[1]);
                let stretch = FlatPiece {
                    range: (a, b),
                    ..whole.clone()
                };
                for flat in cut_by_faces(input, patches, placement, &stretch, false)? {
                    if flat.lies_on.is_some() {
                        continue;
                    }
                    let at_join = [
                        equal_exact(
                            &flat.range.0,
                            &a,
                            "the start of a cut piece, given as that of its stretch",
                        )
                        .then(|| place(a)),
                        equal_exact(
                            &flat.range.1,
                            &b,
                            "the end of a cut piece, given as that of its stretch",
                        )
                        .then(|| place(b)),
                    ];
                    found.push(Piece {
                        of: PieceOf::Boundary(name.clone()),
                        flat,
                        // A piece of a side of a join, not of the flat: no node of the arrangement lies at its ends.
                        at_cut: [AtCut::Away; 2],
                        at_join,
                    });
                }
            }
        }
    }
    Ok(found)
}

/// The Faces of a Surface Sketch as they are for a feature after it (module doc, Faces as they are): the World before
/// the feature, the Faces with their patches, per patch of the placement of the sketch the index among them of its
/// Face where that Face is unchanged since the sketch ([`unchanged_patches`]), and the regions of the sketch, with the
/// World of its own Faces.
struct AsTheyAre<'a> {
    input: &'a World,
    patches: &'a Patches<'a>,
    unchanged: &'a [Option<usize>],
    regions: &'a SurfaceRegions,
}

/// Faces that pieces of curves are imprinted into, with their patches and the joins between them: the Faces of the
/// placement of a Surface Sketch, or the Faces as they are for a feature after it.
///
/// Invariant: one patch per Face, in the same order, its loops and lanes in the order of those of its Face; the joins
/// join lanes of these patches. Established by [`Patches::of_placement`] and [`Patches::as_they_are`].
struct Patches<'a> {
    faces: Vec<FaceId>,
    patches: Cow<'a, [FlatPatch]>,
    joins: Cow<'a, [FlatJoin]>,
}

impl<'a> Patches<'a> {
    /// The Faces of `placement` in `state`, in the order of its patches, with the patches and joins of its
    /// flattening.
    ///
    /// # Preconditions
    /// `placement` was laid on `state`.
    fn of_placement(state: &State, placement: &'a SurfacePlacement) -> Patches<'a> {
        Patches {
            faces: face_ids(state, placement),
            patches: Cow::Borrowed(placement.flattening().patches()),
            joins: Cow::Borrowed(placement.flattening().joins()),
        }
    }

    /// The Faces `faces` of `world` with their patches and joins ([`patches_of`]).
    ///
    /// # Preconditions
    /// As for [`patches_of`].
    fn as_they_are(world: &World, faces: &[FaceId]) -> Patches<'static> {
        let (patches, joins) = patches_of(world, faces);
        Patches {
            faces: faces.to_vec(),
            patches: Cow::Owned(patches),
            joins: Cow::Owned(joins),
        }
    }
}

/// The Curve of a piece of a curve of the flat on the Surface of its patch, the analytic one wherever it is one, with
/// its curve in the parameter plane over the parameter of the Curve ([`PCurve::lane_on`]), and the map of the parameter
/// s of the curve of the flat onto that of the Curve: t = rate · s + offset.
///
/// Invariant: `rate` is not zero. Established by [`PieceCurve::new`].
struct PieceCurve {
    curve: Curve,
    pcurve: PCurve,
    rate: f64,
    offset: f64,
}

impl PieceCurve {
    /// The Curve of `piece` on `surface`, the Surface of its patch.
    ///
    /// # Cost
    /// That of [`PCurve::lane_on`].
    fn new(piece: &FlatPiece, surface: &Surface) -> PieceCurve {
        let (curve, pcurve, scale, shift) = piece.pcurve.lane_on(surface);
        PieceCurve {
            curve,
            pcurve,
            rate: scale * piece.scale,
            offset: scale * piece.shift + shift,
        }
    }

    /// The parameter of the Curve at the parameter `s` of the curve of the flat.
    fn at(&self, s: f64) -> f64 {
        self.rate * s + self.offset
    }

    /// The range of the Curve over the range of `piece`, ascending, and whether the Curve runs along the curve of the
    /// flat there.
    fn range(&self, piece: &FlatPiece) -> ((f64, f64), bool) {
        let (a, b) = (self.at(piece.range.0), self.at(piece.range.1));
        match compare_exact(a, b, "the ends of an affine map with a factor not zero of a range") {
            Ordering::Less => ((a, b), true),
            Ordering::Greater | Ordering::Equal => ((b, a), false),
        }
    }

    /// Whether the Curve and its curve in the parameter plane repeat over the range of `piece`, so that they run on
    /// across either end of it without a seam.
    fn repeats(&self, piece: &FlatPiece) -> bool {
        let ((t0, t1), _) = self.range(piece);
        self.curve.repeats_over(t1 - t0) && self.pcurve.repeats_over(t1 - t0)
    }
}

/// A place where a Curve is cut by a Face: its parameter; the end of the range cut it is, 0 for the start and 1 for the
/// end, if any; and the lane of the Face it lies on with the parameter of the lane's Edge there, if any.
#[derive(Clone, Copy, Debug)]
struct CutPlace {
    t: f64,
    end: Option<usize>,
    on: Option<(LanePos, f64)>,
}

/// What the two ends of the range of a piece cut by a Face are ([`cut_places`]).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum RangeEnds {
    /// Two places of the curve.
    Apart,
    /// One place of the curve, a node of it: its Curve and its curve in the parameter plane repeat over the range.
    OnePlace,
    /// One point and no place of the curve, the start of a closed curve without nodes whose curves repeat over the
    /// range: the curve runs on across it.
    NoPlace,
}

/// The pieces of `piece`, a piece of a curve of a Surface Sketch on the Faces of `placement`, on the Faces `patches`
/// of `input` as they are (step 2 of the module doc, Faces as they are): its Curve on the Surface of its patch cut by
/// every Face of `patches` on that Surface ([`cut_places`]), each piece keeping the curve in the parameter plane of
/// `piece`, ending on the lanes it crosses and lying on the lane it runs along; in the order along the curve of the
/// flat. A piece along an Edge that two of the Faces share is found on both. Where the curves of `piece` repeat over
/// its range, the ends of its range are one place ([`cut_places`]); where also `closed` (the curve has no nodes) they
/// are no place of it, and a piece across them runs on beyond the end of the range.
///
/// # Errors
/// [`ParameterError::FlatteningFails`] naming a Face by whose boundary the Curve cannot be cut.
///
/// # Cost
/// The analytic Curve of the piece; per Face a comparison of the Surfaces, and per Face on the Surface of the piece
/// that of [`cut_places`].
fn cut_by_faces(
    input: &World,
    patches: &Patches<'_>,
    placement: &SurfacePlacement,
    piece: &FlatPiece,
    closed: bool,
) -> Result<Vec<FlatPiece>, FeatureError> {
    let surface = &placement.flattening().patches()[piece.patch].surface;
    let image = PieceCurve::new(piece, surface);
    let mut found = Vec::new();
    for (f, patch) in patches.patches.iter().enumerate() {
        if patch.surface == *surface {
            found.extend(cut_by_face(input.face(patches.faces[f]), f, piece, &image, closed)?);
        }
    }
    sort_along(&mut found);
    Ok(found)
}

/// The pieces of `piece`, whose Curve is `image`, on the Face `face` with the index `f` among the patches, on whose
/// Surface it lies ([`cut_places`]): each keeps the curve in the parameter plane of `piece`, ends on the lanes it
/// crosses and lies on the lane it runs along. For `closed` and for a piece whose curves repeat over its range see
/// [`cut_by_faces`].
///
/// # Errors
/// [`ParameterError::FlatteningFails`] naming the Face where the Curve cannot be cut by its boundary.
///
/// # Cost
/// That of [`cut_places`].
fn cut_by_face(
    face: FaceRef<'_>,
    f: usize,
    piece: &FlatPiece,
    image: &PieceCurve,
    closed: bool,
) -> Result<Vec<FlatPiece>, FeatureError> {
    let (range, forward) = image.range(piece);
    let ends = match (image.repeats(piece), closed) {
        (false, _) => RangeEnds::Apart,
        (true, false) => RangeEnds::OnePlace,
        (true, true) => RangeEnds::NoPlace,
    };
    // The parameter of the curve of the flat at a place; the ends of the range are those of the piece, exactly.
    let s_at = |place: &CutPlace| match place.end {
        Some(k) if (k == 0) == forward => piece.range.0,
        Some(_) => piece.range.1,
        None => (place.t - image.offset) / image.rate,
    };
    let on_patch = |lane: LanePos| (f, lane.r#loop, lane.index);
    let crossing = |place: &CutPlace| {
        place.on.map(|(lane, t)| FlatCrossing {
            lane: on_patch(lane),
            t,
        })
    };
    let places = cut_places(face, image, range, ends)?;
    Ok(places
        .into_iter()
        .map(|(from, to, along)| {
            let (a, b) = if forward { (from, to) } else { (to, from) };
            FlatPiece {
                range: (s_at(&a), s_at(&b)),
                patch: f,
                ends: [crossing(&a), crossing(&b)],
                lies_on: along.map(on_patch),
                ..piece.clone()
            }
        })
        .collect())
}

/// Sorts pieces of one curve of the flat along it, those of several Faces among each other.
fn sort_along(pieces: &mut [FlatPiece]) {
    pieces.sort_by(|a, b| {
        compare_exact(
            a.range.0,
            b.range.0,
            "starts of pieces of one curve, sorted exactly: a tolerance would not be transitive",
        )
    });
}

/// The stretches of the Curve of `image` over `range` that lie on `face`, whose Surface it lies on, ascending: those
/// inside it between the places where it meets the boundary ([`FaceAlgorithmsFaceRef::crossings`], with the linear
/// resolution as the tolerance of the Curve), decided by their middles, each ending where it meets the lane there; and
/// those along a lane, with that lane. A stretch that ends at a place where the Curve meets the boundary is none where
/// it is no longer than that tolerance: there the Curve only passes the boundary. So the first place on the boundary is
/// the start of the range where no stretch lies before it, and the last one its end where none lies after it.
///
/// Where the Curve and its curve in the parameter plane repeat over the range, its ends are one point, and a place on
/// the boundary at one end is the place at the other ([`RangeEnds::OnePlace`]). Where they are moreover no place of the
/// curve ([`RangeEnds::NoPlace`], a closed curve without nodes), it is not cut there: the stretch after the last place
/// on the boundary runs on across the end of the range to the first one, which it reaches a period later. Without a
/// place on the boundary the stretch is the whole range, as otherwise.
///
/// # Errors
/// [`ParameterError::FlatteningFails`] naming `face` where the crossings or the length of a stretch fail.
///
/// # Cost
/// That of [`FaceAlgorithmsFaceRef::crossings`]; a length of the Curve (in closed form on a line or a circle) per
/// stretch that ends at a place on the boundary and per hit on the first and the last place, from the end of the range;
/// a classification per stretch between the places.
fn cut_places(
    face: FaceRef<'_>,
    image: &PieceCurve,
    (t0, t1): (f64, f64),
    ends: RangeEnds,
) -> Result<Vec<(CutPlace, CutPlace, Option<LanePos>)>, FeatureError> {
    let tol = LINEAR_RESOLUTION;
    let (curve, pcurve) = (&image.curve, &image.pcurve);
    let fails = || {
        FeatureError::Parameter(ParameterError::FlatteningFails {
            face: face.name().clone(),
        })
    };
    let crossings = face.crossings(curve, pcurve, t0, t1, tol).map_err(|_| fails())?;
    // Whether the Curve over [a, b] is longer than the tolerance.
    let longer = |a: f64, b: f64| -> Result<bool, FeatureError> {
        if compare_parameters(a, b) != Comparison::Less {
            return Ok(false);
        }
        let length = curve.length(a, b).map_err(|_| fails())?;
        Ok(match classify(length, tol) {
            Comparison::Greater => true,
            Comparison::Within | Comparison::Less => false,
        })
    };
    // The place on the lane of `span` at `t` of the place `k` on the boundary: an end of the range where it lies
    // within the tolerance of it on the first or the last place.
    let place = |k: usize, span: &LaneSpan, t: f64, lane_t: f64| -> Result<CutPlace, FeatureError> {
        let end = if k == 0 && !longer(t0, t)? {
            Some(0)
        } else if k + 1 == crossings.len() && !longer(t, t1)? {
            Some(1)
        } else {
            None
        };
        Ok(CutPlace {
            t,
            end,
            on: Some((span.lane, lane_t)),
        })
    };
    // Per place on the boundary where the Curve meets it first, the hit that starts first, and where it leaves it
    // last, the hit that ends last, also where the place reaches on along the boundary; and the stretches along the
    // lanes of its hits.
    let mut stretches = Vec::new();
    let mut places: Vec<(CutPlace, CutPlace)> = Vec::with_capacity(crossings.len());
    for (k, crossing) in crossings.iter().enumerate() {
        let first = crossing
            .lanes
            .first()
            .expect("a place where a Curve meets the boundary meets a lane");
        let last = crossing.lanes.iter().fold(first, |last, span| {
            match compare_exact(
                span.t1,
                last.t1,
                "ends of hits on one curve, the later of which leaves the boundary",
            ) {
                Ordering::Greater => span,
                Ordering::Less | Ordering::Equal => last,
            }
        });
        for span in &crossing.lanes {
            if longer(span.t0, span.t1)? {
                let (a, b) = (
                    place(k, span, span.t0, span.lane_t0)?,
                    place(k, span, span.t1, span.lane_t1)?,
                );
                stretches.push((a, b, Some(span.lane)));
            }
        }
        places.push((
            place(k, first, first.t0, first.lane_t0)?,
            place(k, last, last.t1, last.lane_t1)?,
        ));
    }
    // The gaps between the places, each from where the Curve leaves the boundary to where it meets it next.
    let start = CutPlace {
        t: t0,
        end: Some(0),
        on: None,
    };
    let end = CutPlace {
        t: t1,
        end: Some(1),
        on: None,
    };
    let mut gaps: Vec<(CutPlace, CutPlace)> = places.windows(2).map(|w| (w[0].1, w[1].0)).collect();
    let period = t1 - t0;
    match (places.first(), places.last()) {
        (Some(&(enter, _)), Some(&(_, leave))) if ends == RangeEnds::NoPlace => {
            // The first place again, a period later: at the end of the range where it lies at its start.
            let again = CutPlace {
                t: enter.t + period,
                end: (enter.end == Some(0)).then_some(1),
                ..enter
            };
            gaps.push((leave, again));
        }
        (Some(&(enter, _)), Some(&(_, leave))) => {
            // With the ends one place, the place at one end is that at the other.
            let one = ends == RangeEnds::OnePlace;
            let first = match leave.end {
                Some(1) if one => CutPlace {
                    t: leave.t - period,
                    end: Some(0),
                    ..leave
                },
                _ => start,
            };
            let last = match enter.end {
                Some(0) if one => CutPlace {
                    t: enter.t + period,
                    end: Some(1),
                    ..enter
                },
                _ => end,
            };
            gaps.insert(0, (first, enter));
            gaps.push((leave, last));
        }
        _ => gaps.push((start, end)),
    }
    for (from, to) in gaps {
        // The whole range, where the Curve meets the boundary nowhere, is a stretch of any length.
        let stretch = match (from.on, to.on) {
            (None, None) => compare_parameters(from.t, to.t) == Comparison::Less,
            _ => longer(from.t, to.t)?,
        };
        if stretch && inside(face, pcurve, &from, &to) {
            stretches.push((from, to, None));
        }
    }
    stretches.sort_by(|a, b| {
        compare_exact(
            a.0.t,
            b.0.t,
            "starts of stretches of one curve, sorted exactly: a tolerance would not be transitive",
        )
    });
    Ok(stretches)
}

/// Whether the stretch of the curve `pcurve` in the parameter plane of `face` from `from` to `to`, which meets its
/// boundary nowhere between them, lies inside it: decided by its middle ([`FaceAlgorithmsFaceRef::classify`]).
fn inside(face: FaceRef<'_>, pcurve: &PCurve, from: &CutPlace, to: &CutPlace) -> bool {
    matches!(face.classify(pcurve.eval((from.t + to.t) / 2.0)), Containment::Inside)
}

/// Pieces of curves on Faces imprinted into a World (steps 2 and 3 of the module doc).
///
/// Invariant: `patch_faces` holds per patch of the Faces imprinted into the Faces of the imprint on it;
/// `edge_of_piece` holds per piece the index among `new_edges` of the Edge it lies on, none for a piece lying on a
/// lane; `join_pieces` holds per join of the patches the pieces of its Edge after the split. Established by
/// [`Imprint::new`].
struct Imprint {
    new_edges: Vec<NewEdge>,
    edge_of_piece: Vec<Option<usize>>,
    /// The entities covering an Edge of the Faces, by the piece of the Edge and the patch of the lane they cover.
    covered: BTreeMap<(EdgeId, usize), Vec<Carrier>>,
    join_pieces: Vec<Vec<EdgeId>>,
    patch_faces: Vec<Vec<FaceId>>,
}

impl Imprint {
    /// Imprints `pieces`, pieces of the edges of `arrangement` and of the boundary of the Faces of the sketch on the
    /// Faces `patches` of `input`, into `world`: their ends become Vertices and split the Edges they lie on, those
    /// lying on no lane become new Edges of their Faces, and those lying on a lane cover it. The one piece of a closed
    /// curve without nodes that crosses no Edge is a ring Edge, without a Vertex, where its Curve and its curve in the
    /// parameter plane repeat over its range as a ring Edge must ([`pm_topology::EdgeRef::repeats_over_range`]);
    /// otherwise it runs from the Vertex of its two ends around to it. A new Edge of the boundary, which no entity
    /// lies on, is named after the Edge of its join.
    ///
    /// # Preconditions
    /// The Faces of `patches` live in `input`; `world` is `input` or an unchanged copy of it; every piece lies on the
    /// Faces of `patches` and belongs to the edge of `arrangement` it names, the pieces of each edge in their order
    /// along it and before those of the boundary.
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
        input: &World,
        patches: &Patches<'_>,
        arrangement: &Arrangement,
        pieces: &[Piece],
    ) -> Result<Imprint, FeatureError> {
        let faces = &patches.faces;
        let lane_edge = |(f, l, i): (usize, usize, usize)| {
            let face = input.face(faces[f]);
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
        for Piece { flat: piece, .. } in pieces {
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
                            position: patches.patches[piece.patch].surface.eval(uv.x, uv.y),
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
        for piece in pieces {
            if let PieceOf::Edge(e) = piece.of {
                *per_edge.entry(e).or_default() += 1;
            }
        }
        let whole: Vec<bool> = pieces
            .iter()
            .map(|piece| match piece.of {
                PieceOf::Edge(e) => {
                    let edge = &arrangement.edges[e];
                    let ends = piece.flat.ends.iter().all(Option::is_none);
                    edge.from.is_none() && edge.to.is_none() && per_edge[&e] == 1 && ends
                }
                PieceOf::Boundary(_) => false,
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
        for (i, Piece { of, flat: piece, .. }) in pieces.iter().enumerate() {
            let image = PieceCurve::new(piece, &patches.patches[piece.patch].surface);
            // Whether the Curve runs along the edge of the arrangement.
            let ((t0, t1), forward) = image.range(piece);
            let repeats = image.repeats(piece);
            let PieceCurve { curve, pcurve, .. } = image;
            let carried = |along: bool| match of {
                PieceOf::Edge(e) => carriers(&arrangement.edges[*e], along),
                PieceOf::Boundary(_) => Vec::new(),
            };
            let name = match of {
                PieceOf::Edge(_) => None,
                PieceOf::Boundary(name) => Some(name.clone()),
            };
            if let Some(lane) = piece.lies_on {
                let (f, l, k) = lane;
                let sides = match patches.patches[f].loops[l][k].join {
                    Some(j) => patches.joins[j].sides.map(|(patch, _, _)| patch).to_vec(),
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
            let ring = whole[i] && repeats;
            if ring {
                let edge = world.add_edge(curve, t0, t1, None, None, None, name);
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
            let edge = world.add_edge(curve, t0, t1, Some(from), Some(to), None, name);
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
        let join_pieces = patches
            .joins
            .iter()
            .map(|join| edge_pieces(lane_edge(join.sides[0])))
            .collect();
        Ok(Imprint {
            new_edges,
            edge_of_piece,
            covered,
            join_pieces,
            patch_faces,
        })
    }

    /// Imprints of the pieces `pieces`, imprinted as `self` into a copy of `world`, those once more into `world` whose
    /// new Edge `kept` holds, one flag per new Edge of `self`: only their ends split the Edges of the Faces, and a
    /// curve that separates nothing leaves no slit.
    ///
    /// # Returns
    /// The new Edges of `world`, each with the names it is named after, sorted and each once: the entities lying on it,
    /// or for the boundary of the Faces of a Surface Sketch along a join, which no entity lies on, the name of the Edge
    /// of that join; none where no Edge is kept, and `world` as it was.
    ///
    /// # Preconditions
    /// `self` is the imprint of `pieces` with these `input`, `patches` and `arrangement` ([`Imprint::new`]); `world` is
    /// `input`, or an unchanged copy of it.
    ///
    /// # Errors
    /// Those of [`Imprint::new`].
    ///
    /// # Cost
    /// That of [`Imprint::new`] for the pieces kept.
    fn repeated(
        &self,
        world: &mut World,
        input: &World,
        patches: &Patches<'_>,
        arrangement: &Arrangement,
        pieces: Vec<Piece>,
        kept: &[bool],
    ) -> Result<Vec<(EdgeId, Vec<Name>)>, FeatureError> {
        let pieces: Vec<Piece> = pieces
            .into_iter()
            .zip(&self.edge_of_piece)
            .filter(|(_, edge)| edge.is_some_and(|e| kept[e]))
            .map(|(piece, _)| piece)
            .collect();
        if pieces.is_empty() {
            return Ok(Vec::new());
        }
        let imprint = Imprint::new(world, input, patches, arrangement, &pieces)?;
        Ok(imprint
            .new_edges
            .iter()
            .map(|n| {
                let mut names: Vec<Name> = n
                    .carriers
                    .iter()
                    .map(|c| arrangement.curves[c.curve].name.clone())
                    .collect();
                if names.is_empty() {
                    // The boundary of the Faces of the sketch, which the imprint named after the Edge of its join.
                    let name = world
                        .edge(n.edge)
                        .name()
                        .expect("a new Edge of the boundary is named after its join");
                    names.push(name.clone());
                }
                names.sort();
                names.dedup();
                (n.edge, names)
            })
            .collect())
    }
}

/// The regions of an imprint as sets of its Faces (step 4 of the module doc): the Faces joined across every piece of
/// a join that no curve covers.
///
/// Invariant: `all` holds every Face of the imprint on a Face of the placement with its patch, `index` the place of
/// each among them; `components` partitions the indices of `all`, and `region_of` gives for each its component.
/// Established by [`Sheet::new`].
struct Sheet {
    all: Vec<(FaceId, usize)>,
    index: BTreeMap<FaceId, usize>,
    region_of: Vec<usize>,
    components: Vec<Vec<usize>>,
}

impl Sheet {
    /// The regions of `imprint`, made in `world` on Faces joined by `joins`.
    ///
    /// # Cost
    /// O(Faces of the imprint), and per piece of a join its lanes.
    fn new(world: &World, joins: &[FlatJoin], imprint: &Imprint) -> Sheet {
        let all: Vec<(FaceId, usize)> = imprint
            .patch_faces
            .iter()
            .enumerate()
            .flat_map(|(f, pieces)| pieces.iter().map(move |&face| (face, f)))
            .collect();
        let index: BTreeMap<FaceId, usize> = all.iter().enumerate().map(|(i, &(face, _))| (face, i)).collect();
        let mut sets = DisjointSets::new(all.len());
        for (join, pieces) in joins.iter().zip(&imprint.join_pieces) {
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

/// The links between the ends of `pieces` (member 2i the start of piece i, 2i + 1 its end) known to be one point: the
/// ends of the edges of `arrangement` at one node, the two ends of a closed curve without nodes, and the ends at one
/// place on the side of a join. At a point on the cut of turns about a point, which is two places on the Faces, those
/// that come to it from the same side ([`AtCut`]); one that runs along the cut is known to be at neither.
///
/// # Cost
/// O(p log p) for the ends of the p pieces, looked up by their node and sorted by their place on a join.
fn links(arrangement: &Arrangement, pieces: &[Piece]) -> Vec<(usize, usize)> {
    let mut links = Vec::new();
    // The first end at every node from every side of the cut.
    let mut at_node: BTreeMap<(usize, AtCut), usize> = BTreeMap::new();
    let mut node = |node: Option<usize>, at_cut: AtCut, member: usize, links: &mut Vec<(usize, usize)>| {
        if let Some(n) = node.filter(|_| at_cut != AtCut::Along) {
            match at_node.entry((n, at_cut)) {
                Entry::Occupied(first) => links.push((*first.get(), member)),
                Entry::Vacant(place) => {
                    place.insert(member);
                }
            }
        }
    };
    let mut first_of_edge: Option<(usize, usize)> = None;
    for (i, piece) in pieces.iter().enumerate() {
        let PieceOf::Edge(e) = piece.of else {
            continue;
        };
        let edge = &arrangement.edges[e];
        if same_parameter(piece.flat.range.0, edge.t0) {
            node(edge.from, piece.at_cut[0], 2 * i, &mut links);
        }
        if same_parameter(piece.flat.range.1, edge.t1) {
            node(edge.to, piece.at_cut[1], 2 * i + 1, &mut links);
        }
        if first_of_edge.is_none_or(|(first, _)| first != e) {
            first_of_edge = Some((e, i));
        }
        let last = pieces
            .get(i + 1)
            .is_none_or(|next| !matches!(next.of, PieceOf::Edge(n) if n == e));
        let closes = edge.from.is_none() && edge.to.is_none();
        if last && closes {
            // A closed curve without nodes begins where it ends.
            let (_, first) = first_of_edge.expect("the first piece of the edge was seen");
            let one_place = piece.at_cut[1] != AtCut::Along && pieces[first].at_cut[0] == piece.at_cut[1];
            if one_place
                && same_parameter(pieces[first].flat.range.0, edge.t0)
                && same_parameter(piece.flat.range.1, edge.t1)
            {
                links.push((2 * first, 2 * i + 1));
            }
        }
    }
    let mut at_joins: Vec<(JoinPlace, usize)> = pieces
        .iter()
        .enumerate()
        .flat_map(|(i, piece)| (0..2).filter_map(move |k| piece.at_join[k].map(|place| (place, 2 * i + k))))
        .collect();
    at_joins.sort_by(|a, b| compare_places(a.0, b.0));
    for pair in at_joins.windows(2) {
        let ((p, a), (q, b)) = (pair[0], pair[1]);
        if compare_places(p, q) == Ordering::Equal {
            links.push((a, b));
        }
    }
    links
}

/// The order of places on the sides of the joins of a placement: by lane, then by parameter, exactly, as a tolerance
/// would not be transitive and the pieces on a side decided the parameter of each place once.
fn compare_places(a: JoinPlace, b: JoinPlace) -> Ordering {
    a.0.cmp(&b.0).then_with(|| {
        compare_exact(
            a.1,
            b.1,
            "places on the side of a join, sorted exactly: one place is one number, decided once by the pieces",
        )
    })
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
fn crowded(error: GroupError, members: &[GroupMember], arrangement: &Arrangement, pieces: &[Piece]) -> FeatureError {
    let among = |m: &GroupMember| match error {
        GroupError::ToleranceExceeded(at, tol) => m.position.coincides(at, tol),
        GroupError::BelowMinimumSize(a, b) => m.vertex == Some(a) || m.vertex == Some(b),
    };
    let mut names: Vec<Name> = members
        .iter()
        .enumerate()
        .filter(|(_, m)| among(m))
        .filter_map(|(i, _)| match pieces[i / 2].of {
            PieceOf::Edge(e) => Some(arrangement.curves[arrangement.edges[e].curve].name.clone()),
            PieceOf::Boundary(_) => None,
        })
        .collect();
    names.sort();
    names.dedup();
    FeatureError::Sketch(SketchError::Crowded(names))
}
