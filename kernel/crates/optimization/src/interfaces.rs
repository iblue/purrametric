//! Analytic regions of the limit surface. A planar patch is certified by its whole control
//! hull in the plane. Its boundary Curves keep their parameter and Edge identity.

use crate::surface::Boundary;
use pm_naming::{Name, Token};
use pm_operations::{BoolOp, SubdCell};
use pm_subd::Complex;
use std::collections::{BTreeMap, BTreeSet};

use pm_geometric_algorithms::prelude::*;
use pm_geometry::{Plane, Surface};
use pm_numerics::{ANGULAR_RESOLUTION, Comparison, FIT_ACCURACY, classify};
use pm_operations::prelude::*;
use pm_oriented_geometry::prelude::*;
use pm_topology::{BodyId, FaceId, FaceRef, Facing, LaneSpec, LoopSpec, World};

use crate::{Failure, Solution, masks::Masks};

/// The plane holding the whole patch together with its unique source.
/// A bed or coincident source Faces give only the analytic geometry.
#[derive(Clone, Copy)]
struct Support {
    plane: Plane,
    source: Option<FaceId>,
}

/// Returns the source plane containing the full control net and its material side.
fn flat(face: FaceRef<'_>, planes: &[Support]) -> Option<(Support, Facing)> {
    let Surface::Nurbs(net) = face.surface() else {
        return None;
    };
    let mut matching = planes.iter().filter(|support| {
        net.points()
            .iter()
            .all(|&p| match classify(support.plane.frame().local(p).z, FIT_ACCURACY) {
                Comparison::Within => true,
                Comparison::Less | Comparison::Greater => false,
            })
    });
    let mut support = *matching.next()?;
    if matching.any(|other| other.source.is_some()) {
        support.source = None;
    }
    let normal = face.normal(net.knot_range().center());
    let facing = match normal.side_within(support.plane.frame().z(), 1.0, ANGULAR_RESOLUTION) {
        Comparison::Greater => Facing::Outward,
        Comparison::Less => Facing::Inward,
        Comparison::Within => return None,
    };
    Some((support, facing))
}

impl Solution {
    /// Copies the exact measured solid to the destination and gives it its permanent names.
    /// The source and every material tool stay intact. The naming pass of the feature
    /// distinguishes siblings, then names Edges and Vertices through their incident Faces.
    ///
    /// # Parameters
    /// - `world` receives the additional Body.
    /// - `body` is the permanent Body name.
    /// - `patch` gives a Face its name from the source Face or subdivision cell it came from.
    ///
    /// # Returns
    /// The ID of the new solid.
    ///
    /// # Preconditions
    /// The caller can distinguish the new names from those of the source.
    ///
    /// # Cost
    /// O(n log n) for n boundary cells. Geometry shared with the measured Body.
    ///
    /// # Examples
    /// ```
    /// # use pm_topology::{BodyId,World};
    /// # use pm_optimization::Solution;
    /// # use pm_naming::{Name,Token};
    /// fn add(world:&mut World, design:&Solution, name:Name) -> BodyId {
    ///     design.build(world,name.clone(),|source|
    ///         Name::created(name.clone(),Token::Patch,vec![source.clone()]))
    /// }
    /// ```
    pub fn build(&self, world: &mut World, body: Name, mut patch: impl FnMut(&Name) -> Name) -> BodyId {
        let copy = world.copy_body_from(&self.prepared, self.body);
        world.body_mut(copy.body).set_name(body);
        for (source, id) in copy.faces {
            world.face_mut(id).set_name(patch(self.prepared.face(source).name()));
        }
        // A Boolean may have brought named Edges and Vertices over from a mask.
        let vertices: Vec<_> = world
            .body(copy.body)
            .vertices()
            .filter(|v| v.name().is_some())
            .map(|v| v.id())
            .collect();
        for v in vertices {
            world.vertex_mut(v).clear_name();
        }
        for (_, e) in copy.edges {
            if world.edge(e).name().is_some() {
                world.edge_mut(e).clear_name();
            }
        }
        copy.body
    }
}

/// Two independent cages may reuse every vertex and polygon number.
/// Each gets its own namespace for the named Faces of the result.
#[derive(Clone, Copy)]
enum NetRole {
    Profile,
    Thickness,
}

impl Boundary {
    /// Makes the closed Shells of the design, reinstating plane Faces and protected analytic bands.
    pub(crate) fn build(
        &self,
        world: &mut World,
        source: BodyId,
        complex: &Complex,
        bed: Option<Plane>,
    ) -> Result<BodyId, Failure> {
        let (bodies, protected) = self.components(world, complex, NetRole::Profile);
        // All cage polygons face out of the occupied cells. The subdivision conversion orients
        // each closed component as a separate solid. Recover the material side of the cavity walls.
        let exterior = complex
            .components()
            .iter()
            .position(|c| !complex.faces()[c.faces.start].reversed)
            .expect("one positive component in a checked boundary");
        let body = bodies[exterior];
        for cavity in bodies.into_iter().filter(|&id| id != body) {
            let shell = world.body(cavity).outer_shell().expect("one shell per component").id();
            world.reverse_shell(shell);
            world.move_shell(shell, body);
            world.remove_body(cavity);
        }
        let mut bands = BTreeMap::<FaceId, BTreeSet<FaceId>>::new();
        for face in world.body(body).faces() {
            if let Some(&source) = protected.get(face.name())
                && matches!(world.face(source).surface(), Surface::Cylinder(_))
            {
                bands.entry(source).or_default().insert(face.id());
            }
        }
        let planes: Vec<_> = world
            .body(source)
            .faces()
            .filter_map(|f| match f.surface() {
                Surface::Plane(p) => Some(Support {
                    plane: *p,
                    source: Some(f.id()),
                }),
                _ => None,
            })
            .chain(bed.map(|plane| Support { plane, source: None }))
            .collect();
        let patches: Vec<_> = world
            .body(body)
            .faces()
            .filter_map(|f| flat(f, &planes).map(|(p, side)| (f.id(), p, side)))
            .collect();
        let mut names = BTreeMap::new();
        for (f, Support { plane, source }, facing) in patches {
            let face = world.face(f);
            let curves = face
                .lanes()
                .map(|lane| {
                    let e = lane.edge();
                    let (curve, _) = e.curve().in_plane(&plane, e.t0(), e.t1())?;
                    Some((lane.id(), curve))
                })
                .collect::<Option<Vec<_>>>();
            // The incident patch can own the Edge geometry. Certify the trims as well
            // as this patch's control points before replacing its parametrization.
            let Some(curves) = curves else {
                continue;
            };
            let name = protected
                .get(face.name())
                .copied()
                .or(source)
                .map_or(face.name(), |id| world.face(id).name());
            names.insert(f, name.clone());
            world.face_mut(f).set_surface(Surface::Plane(plane));
            world.face_mut(f).set_facing(facing);
            for (lane, curve) in curves {
                world.lane_mut(lane).set_pcurve(curve);
            }
        }
        let edges: Vec<_> = world
            .body(body)
            .edges()
            .filter(|e| e.faces().all(|f| names.contains_key(&f.id())))
            .map(|e| e.id())
            .collect();
        world.merge_faces_along(&edges);
        for (id, name) in names {
            if world.faces().try_get(id).is_some() {
                world.face_mut(id).set_name(name);
            }
        }
        for (source, band) in bands {
            if let Some(replacement) = Band::plan(world, source, &band) {
                replacement.install(world, &band);
            }
        }
        Ok(body)
    }

    /// Unite the outward thickness components before cutting out the
    /// inward components. The same winding convention applies to edits.
    ///
    /// # Preconditions
    /// The World is scratch storage for the generated solid.
    ///
    /// # Errors
    /// Rejects open or invalid components, missing material, a failed
    /// Boolean or a disconnected result. Discard the World on failure.
    pub(crate) fn build_tool(&self, world: &mut World) -> Result<BodyId, Failure> {
        let layout = self.cage.compact_layout().map_err(|_| Failure::Surface)?;
        let complex = layout.surface(&self.cage.positions()).map_err(|_| Failure::Surface)?;
        if complex.components().iter().any(|c| !c.closed) {
            return Err(Failure::Surface);
        }
        let (bodies, _) = self.components(world, &complex, NetRole::Thickness);
        let mut solid = Vec::new();
        let mut voids = Vec::new();
        for (c, body) in complex.components().iter().zip(bodies) {
            if complex.faces()[c.faces.start].reversed {
                voids.push(body);
            } else {
                solid.push(body);
            }
        }
        let (&first, others) = solid.split_first().ok_or(Failure::Surface)?;
        let filled = Masks::apply(world, first, others, BoolOp::Unite, Failure::Surface)?;
        Masks::apply(world, filled, &voids, BoolOp::Subtract, Failure::Surface)
    }

    /// The patch identity follows its native cage face and corner numbers.
    /// Those persist across editing and serialization of the cage.
    fn components(&self, world: &mut World, complex: &Complex, role: NetRole) -> (Vec<BodyId>, BTreeMap<Name, FaceId>) {
        let namespace = Name::numbered(
            None,
            Token::Body,
            match role {
                NetRole::Profile => 1,
                NetRole::Thickness => 2,
            },
        );
        let mut protected = BTreeMap::new();
        let bodies = world.subd_bodies(complex, |cell| match cell {
            SubdCell::Body(i) => Name::numbered(None, Token::Body, i as u32 + 1),
            SubdCell::Face(i) => {
                let key = complex.faces()[i].key;
                let polygon = Name::numbered(Some(namespace.clone()), Token::CageFace, key.face);
                let n = Name::numbered(Some(polygon), Token::CageVertex, key.corner);
                if let Some(&id) = self.sources.get(&key.face) {
                    protected.insert(n.clone(), id);
                }
                n
            }
        });
        (bodies, protected)
    }
}

/// A complete wall whose two bounding Loops are circles of the source on adjacent plane Faces.
/// The plan is made before retiring any patches or Loops.
struct Band {
    source: FaceId,
    rims: Vec<Rim>,
}

/// A replacement of one entire Loop on a plane Face by its analytic circle.
struct Rim {
    cap: pm_topology::LoopId,
    lane: LaneSpec,
    circle: pm_geometry::PCurve,
}

impl Band {
    /// Each rim on the new Body must belong to this wall alone and match exactly one
    /// source ring. Partial sectors and walls with further openings keep their subdivision patches.
    fn plan(world: &World, source: FaceId, band: &BTreeSet<FaceId>) -> Option<Self> {
        let wall = world.face(source);
        let original: Vec<_> = wall.lanes().collect();
        if original.len() != 2
            || original
                .iter()
                .any(|l| l.edge().ends() != [None, None] || !matches!(l.edge().curve(), pm_geometry::Curve::Circle(_)))
        {
            return None;
        }
        let mut loops = BTreeSet::new();
        for &face in band {
            for e in world.face(face).edges() {
                for lane in e.lanes() {
                    if !band.contains(&lane.face().id()) {
                        loops.insert(lane.r#loop().id());
                    }
                }
            }
        }
        if loops.len() != 2 {
            return None;
        }
        let mut rims = Vec::new();
        for cap in loops {
            let boundary = world.r#loop(cap);
            let Surface::Plane(plane) = boundary.face().surface() else {
                return None;
            };
            if !boundary
                .lanes()
                .all(|l| l.edge().faces().any(|f| band.contains(&f.id())))
            {
                return None;
            }
            let mut matching = original.iter().filter_map(|l| {
                let e = l.edge();
                let (circle, _) = e.curve().in_plane(plane, e.t0(), e.t1())?;
                Some(Rim {
                    cap,
                    lane: l.spec(),
                    circle,
                })
            });
            let rim = matching.next()?;
            if matching.next().is_some() {
                return None;
            }
            rims.push(rim);
        }
        if rims[0].lane.edge == rims[1].lane.edge
            || world.r#loop(rims[0].cap).face().id() == world.r#loop(rims[1].cap).face().id()
        {
            return None;
        }
        Some(Self { source, rims })
    }

    /// The two cap Faces keep their names and all other Loops. Removing the old wall
    /// drops exactly the Edges with no remaining uses.
    fn install(self, world: &mut World, band: &BTreeSet<FaceId>) {
        let first = world.face(*band.first().expect("a band has patches"));
        let shell = first.shell().id();
        let name = world.face(self.source).name().clone();
        let mut loops = Vec::new();
        for rim in self.rims {
            let source = world.edge(rim.lane.edge);
            let edge = world.add_edge(source.curve().clone(), source.t0(), source.t1(), None, None, None, None);
            let cap = world.r#loop(rim.cap).face();
            let id = cap.id();
            let plane = cap.surface().clone();
            let side = cap.facing();
            let cap_name = cap.name().clone();
            let new = cap
                .loops()
                .map(|l| {
                    let lanes = if l.id() == rim.cap {
                        vec![LaneSpec {
                            edge,
                            direction: rim.lane.direction.reversed(),
                            pcurve: rim.circle.clone(),
                        }]
                    } else {
                        l.lanes().map(|l| l.spec()).collect()
                    };
                    LoopSpec { lanes }
                })
                .collect();
            world.strip_face(id);
            world.add_face(shell, plane, side, cap_name, None, new);
            loops.push(LoopSpec {
                lanes: vec![LaneSpec { edge, ..rim.lane }],
            });
        }
        for &id in band {
            world.remove_face(id);
        }
        let wall = world.face(self.source);
        world.add_face(shell, wall.surface().clone(), wall.facing(), name, None, loops);
    }
}
