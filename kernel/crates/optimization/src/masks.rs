//! Material restrictions on the finished solid. The tools live only in the working World.
//! A Face mask follows its trimmed sheet. Where two selected Faces meet at a concave Edge,
//! the offset includes the material within reach of their common rim.

use std::collections::{BTreeMap, BTreeSet};

use crate::domain::Domain;
use crate::grid::Grid;
use pm_analysis::prelude::*;
use pm_face_algorithms::FaceAlgorithmsEdgeRef;
use pm_geometry::{Circle, Curve, Frame, Plane, Sphere, Surface};
use pm_naming::Name;
use pm_numerics::{
    Box3, Comparison, LINEAR_RESOLUTION, Transform, Vec2, Vec3, compare_with_tolerance, larger_exact, smaller_exact,
};
use pm_operations::prelude::*;
use pm_operations::{BoolOp, ProfileLoop, ProfileSegment, SweepPath};
use pm_subd::Cage;
use pm_topology::{BodyId, BodyKind, Direction, EdgeId, FaceId, Facing, World};

use crate::{Failure, Region, Study};

/// Depth of the plate behind a loaded Face, in mm at unit reference scale.
/// It is 2.5 percent of the longest side of the stock, about a third of the
/// default feature size, so a control net can follow both of its sides.
const PLATE_DEPTH: f64 = 5.0;
/// The plate takes at most an eighth of the shortest side. Plates on both
/// sides of a thin stock leave three quarters of it to the design.
const PLATE_SHARE: f64 = 1.0 / 8.0;

impl Study {
    /// Plates of a free volume that spread each load over its entire Face,
    /// one region per loaded Face without a depth of its own in the kept
    /// regions. A net cannot hold a skin of a single cell. A Face without a
    /// regular offset gets no plate, and its contacts constrain the net alone.
    ///
    /// # Cost
    /// One offset and one intersection with the source per loaded Face.
    pub(crate) fn plates(&self, world: &World, grid: &Grid) -> Vec<Region> {
        if !grid.free_volume() {
            return Vec::new();
        }
        let given = |id: &FaceId| {
            self.retain
                .iter()
                .any(|r| matches!(r, Region::Faces(faces, _) if faces.contains(id)))
        };
        let depth = smaller_exact(
            PLATE_DEPTH * grid.reference_scale(),
            PLATE_SHARE * grid.shortest_side(),
            "depth of a load plate in a thin stock",
        );
        let loaded: BTreeSet<_> = self.loads.iter().flat_map(|(faces, _)| faces).copied().collect();
        loaded
            .into_iter()
            .filter(|id| !given(id))
            .map(|id| Region::Faces(vec![id], depth))
            .filter(|plate| {
                let region = std::slice::from_ref(plate);
                Masks::tools(&mut world.clone(), grid, self.source, region, self.exclude.is_empty()).is_ok()
            })
            .collect()
    }
}

/// A set of solid material tools, already restricted to the design space.
/// Both lists refer to the private World. Copies of it are cheap until a cut is made.
#[derive(Debug)]
pub(crate) struct Masks {
    pub(crate) world: World,
    keep: Vec<BodyId>,
    cut: Vec<BodyId>,
}

impl Masks {
    /// Converts the union on each side to solid tools. Identical masks, including
    /// repeated offsets on one Face, are represented once. The plates behind the
    /// loads yield to an excluded region, which is cut last.
    pub(crate) fn new(world: &World, study: &Study, grid: &Grid) -> Result<Self, Failure> {
        let mut world = world.clone();
        let mut keep = Self::tools(&mut world, grid, study.source, &study.retain, study.exclude.is_empty())?;
        let cut = Self::tools(&mut world, grid, study.source, &study.exclude, false)?;
        let expanded = !keep.is_empty() && (grid.extrude || grid.motions().len() > 1);
        for &a in &keep {
            // The original has already been intersected with the source. Its
            // images and columns must fit too, including regions between samples.
            if expanded {
                let remainder = world
                    .clone()
                    .boolean(a, &[study.source], BoolOp::Subtract)
                    .map_err(|_| Failure::Region)?;
                if !remainder.bodies.is_empty() {
                    return Err(Failure::Conflict);
                }
            }
            let bounds = world.body(a).bounding_box(&Transform::IDENTITY);
            for &b in &cut {
                if bounds.intersects(&world.body(b).bounding_box(&Transform::IDENTITY)) {
                    let overlap = world.clone().shared_region(a, b).map_err(|_| Failure::Region)?;
                    if !overlap.faces.is_empty() {
                        return Err(Failure::Conflict);
                    }
                }
            }
        }
        let plates = study.plates(&world, grid);
        keep.extend(Self::tools(
            &mut world,
            grid,
            study.source,
            &plates,
            study.exclude.is_empty(),
        )?);
        Ok(Self { world, keep, cut })
    }

    fn tools(
        world: &mut World,
        grid: &Grid,
        source: BodyId,
        regions: &[Region],
        sleeves: bool,
    ) -> Result<Vec<BodyId>, Failure> {
        let mut bodies = BTreeSet::new();
        let mut offsets = BTreeMap::<FaceId, f64>::new();
        for r in regions {
            match r {
                Region::Body(id) => {
                    bodies.insert(*id);
                }
                Region::Faces(faces, depth) => {
                    for &id in faces {
                        let entry = offsets.entry(id).or_insert(*depth);
                        *entry = larger_exact(*entry, *depth, "union of two specified offsets of one Face");
                    }
                }
            }
        }
        let mut tools: Vec<_> = bodies.into_iter().map(|b| world.copy_body(b)).collect();
        for (&face, &depth) in &offsets {
            tools.push(Self::offset(world, face, depth, &offsets, sleeves)?);
        }
        if tools.is_empty() {
            return Ok(tools);
        }
        let mut clipped = Vec::new();
        let motions = grid.motions();
        for tool in tools {
            let copy = world.copy_body(source);
            let result = world
                .boolean(tool, &[copy], BoolOp::Intersect)
                .map_err(|_| Failure::Region)?;
            if result.bodies.is_empty() {
                return Err(Failure::Resolution);
            }
            // The cut can split a retained plane where the rounded rim meets the
            // original Face. Join those coplanar pieces before building columns.
            world.merge_faces_along(&result.edges);
            for piece in result.bodies {
                let base = if grid.extrude {
                    Self::column(world, grid, piece)?
                } else {
                    piece
                };
                Self::images(world, base, &motions, &mut clipped)?;
            }
        }
        Ok(clipped)
    }

    /// Append the tool and its distinct group actions. Grid motions start at the identity.
    fn images(world: &mut World, base: BodyId, motions: &[Transform], tools: &mut Vec<BodyId>) -> Result<(), Failure> {
        tools.push(base);
        for motion in &motions[1..] {
            let id = world.copy_body(base);
            world.transform_body(id, motion).map_err(|_| Failure::Region)?;
            tools.push(id);
        }
        Ok(())
    }

    /// Span a perforated inward cylindrical Face between its two complete
    /// circular rims. The source intersection cuts every crossing bore back
    /// through the sleeve. The original annular ends bound its axial extent.
    fn sleeve(world: &mut World, face: FaceId, depth: f64) -> Option<BodyId> {
        let wall = world.face(face);
        let Surface::Cylinder(c) = wall.surface() else {
            return None;
        };
        if wall.facing() != Facing::Inward || wall.loops().count() <= 2 {
            return None;
        }
        let ends: Vec<_> = wall
            .loops()
            .filter(|l| l.winding() != (0, 0))
            .map(|l| {
                let e = l.lanes().next()?.edge();
                let Curve::Circle(rim) = e.curve() else {
                    return None;
                };
                (e.is_ring()
                    && rim
                        .frame()
                        .z()
                        .is_parallel_within(c.frame().z(), c.radius(), LINEAR_RESOLUTION))
                .then_some(rim.frame().origin())
            })
            .collect::<Option<_>>()?;
        let &[a, b] = ends.as_slice() else {
            return None;
        };
        let axis = c.frame().z();
        let frame = Frame::new(a, axis, c.frame().x())?;
        let name = wall.name().clone();
        let loops = [(c.radius() + depth, Direction::Along), (c.radius(), Direction::Against)]
            .map(|(r, direction)| Self::circle(frame, r, direction, &name));
        let sheet = world
            .planar_sheet(Plane::new(frame), &loops, name.clone(), name.clone())
            .ok()?;
        let result = world
            .extrude(sheet, axis * (b - a).dot(axis), name.clone(), |_, _| Some(name.clone()))
            .ok();
        world.remove_body(sheet);
        result
    }

    fn circle(frame: Frame, radius: f64, direction: Direction, name: &Name) -> ProfileLoop {
        ProfileLoop {
            corners: Vec::new(),
            segments: vec![ProfileSegment {
                curve: Curve::Circle(Circle::new(frame, radius)),
                t0: 0.0,
                t1: std::f64::consts::TAU,
                direction,
                name: name.clone(),
            }],
        }
    }

    /// A single inward slab, including the round joins with its selected neighbours.
    /// The inward normals diverge at a concave Edge. Two slabs alone would touch
    /// only along that Edge wherever the fitted solid recedes. Every join belongs
    /// to the first Face in ID order and is built before clipping to the source.
    fn offset(
        world: &mut World,
        face: FaceId,
        depth: f64,
        offsets: &BTreeMap<FaceId, f64>,
        sleeves: bool,
    ) -> Result<BodyId, Failure> {
        if !world.face(face).has_simple_boundary() {
            return Err(Failure::Region);
        }
        let name = world.face(face).name().clone();
        let mut tool = if let Some(sleeve) = sleeves.then(|| Self::sleeve(world, face, depth)).flatten() {
            sleeve
        } else {
            let sheet = world.copy_face_sheet(face, name.clone());
            world
                .thicken(sheet, 0.0, depth, |_| name.clone())
                .map_err(|_| Failure::Region)?
                .body
        };
        let mut joins = Vec::new();
        let mut ends = BTreeMap::new();
        for edge in world.face(face).edges() {
            let Some(other) = edge.faces().map(|f| f.id()).find(|&id| id > face) else {
                continue;
            };
            if let Some(&next) = offsets.get(&other)
                && edge.middle_convexity().is_concave()
            {
                let radius = larger_exact(depth, next, "union of the specified offsets along their common rim");
                joins.push((edge.id(), radius));
                if !edge.is_closed() {
                    for vertex in edge.vertices() {
                        let reach = ends.entry(vertex.id()).or_insert(radius);
                        *reach = larger_exact(*reach, radius, "union of incident rim offsets at the Vertex");
                    }
                }
            }
        }
        for (edge, radius) in joins {
            let rim = Self::rim(world, edge, radius, &name)?;
            tool = Self::apply(world, tool, &[rim], BoolOp::Unite, Failure::Region)?;
        }
        // At a Vertex the closest point can be the end of every incident
        // Edge. Normal disks only cover points projecting onto an Edge.
        for (vertex, radius) in ends {
            let corner = Self::corner(world, world.vertex(vertex).point(), radius, &name);
            tool = Self::apply(world, tool, &[corner], BoolOp::Unite, Failure::Region)?;
        }
        Ok(tool)
    }

    /// The whole ball of points within the offset of one end of a shared rim.
    fn corner(world: &mut World, centre: Vec3, radius: f64, name: &Name) -> BodyId {
        let frame = Frame::new(centre, Vec3::Z, Vec3::X).expect("perpendicular coordinate axes");
        let body = world.add_body(BodyKind::Solid, name.clone());
        let shell = world.add_shell(body);
        let sphere = Surface::Sphere(Sphere::new(frame, radius));
        world.add_face(shell, sphere, Facing::Outward, name.clone(), None, Vec::new());
        body
    }

    /// The normal disks of radius `radius` along one Edge. Their sweep gives a
    /// cylinder along a straight Edge and a torus along a circular one. A sweep
    /// folding back on itself cannot supply a regular solid material tool.
    fn rim(world: &mut World, edge: EdgeId, radius: f64, name: &Name) -> Result<BodyId, Failure> {
        let chain = world
            .edge_chains(&[edge])
            .expect("one Edge cannot branch")
            .pop()
            .expect("one Edge gives one chain")
            .chain;
        let path = SweepPath::new(chain, vec![None], 0.0).map_err(|_| Failure::Region)?;
        let piece = &path.chain.pieces()[0];
        let axis = piece
            .tangent_at(piece.start_parameter())
            .normalized()
            .ok_or(Failure::Region)?;
        let frame = Frame::new(piece.start(), axis, axis.any_perpendicular()).expect("orthogonal axes");
        let circle = Self::circle(frame, radius, Direction::Along, name);
        let profile = world
            .planar_sheet(Plane::new(frame), &[circle], name.clone(), name.clone())
            .map_err(|_| Failure::Region)?;
        let body = world
            .sweep(profile, &path, name.clone(), |_, _| Some(name.clone()))
            .map_err(|_| Failure::Region)?;
        world.remove_body(profile);
        Ok(body)
    }

    /// Apply one operation to a connected material volume and merge coincident
    /// Faces across the new seams. The result must remain a single solid.
    ///
    /// # Preconditions
    /// The target and tools are distinct solids in the working World.
    ///
    /// # Errors
    /// Returns the supplied failure if the Boolean fails, or Disconnected
    /// if it produces zero or multiple Bodies. Discard the World on failure.
    pub(crate) fn apply(
        world: &mut World,
        target: BodyId,
        tools: &[BodyId],
        op: BoolOp,
        failure: Failure,
    ) -> Result<BodyId, Failure> {
        if tools.is_empty() {
            return Ok(target);
        }
        let result = world.boolean(target, tools, op).map_err(|_| failure)?;
        let [body] = result.bodies.as_slice() else {
            return Err(Failure::Disconnected);
        };
        world.merge_faces_along(&result.edges);
        Ok(*body)
    }

    /// A prismatic mask, even a short one, constrains a complete section of an extrusion.
    /// A section has two plane caps and walls parallel to the extrusion direction.
    fn column(world: &mut World, grid: &Grid, part: BodyId) -> Result<BodyId, Failure> {
        let z = grid.frame.z();
        let [lo, hi] = grid.axial_limits();
        let size = hi - lo;
        let axial = |axis| z.is_parallel_within(axis, size, LINEAR_RESOLUTION);
        let mut caps = Vec::new();
        for face in world.body(part).faces() {
            match face.surface() {
                Surface::Plane(p) if axial(p.frame().z()) => {
                    caps.push((face.id(), grid.frame.local(p.frame().origin()).z));
                }
                Surface::Plane(p) if z.is_perpendicular_within(p.frame().z(), size, LINEAR_RESOLUTION) => {}
                Surface::Cylinder(c) if axial(c.frame().z()) => {}
                Surface::Extrusion(e) if axial(e.direction()) => {}
                // A transverse bore or pocket is an interface of the finished
                // solid. Its own exact shape is reapplied to the blank.
                _ => return Ok(part),
            }
        }
        let [(first, a), (_, b)] = caps.as_slice() else {
            return Ok(part);
        };
        let at = |x, y| match compare_with_tolerance(x, y, LINEAR_RESOLUTION) {
            Comparison::Within => true,
            Comparison::Less | Comparison::Greater => false,
        };
        if (at(*a, lo) && at(*b, hi)) || (at(*b, lo) && at(*a, hi)) {
            return Ok(part);
        }
        if !world.face(*first).has_simple_boundary() {
            return Err(Failure::Region);
        }
        let name = world.face(*first).name().clone();
        let profile = world.copy_face_sheet(*first, name.clone());
        world
            .transform_body(profile, &Transform::from_translation(z * (lo - *a)))
            .map_err(|_| Failure::Region)?;
        let column = world
            .extrude(profile, z * size, name.clone(), |_, _| Some(name.clone()))
            .map_err(|_| Failure::Region)?;
        world.remove_body(profile);
        world.remove_body(part);
        Ok(column)
    }

    /// With every point of the profile cage inside the Cartesian stock box,
    /// its subdivision and any intersection with a second cage stay inside too.
    /// Subtracting the part of that box outside the source then clips exactly
    /// without intersecting the skin with planes that it can only touch.
    /// Return None with the World unchanged when containment is uncertain or the
    /// complementary cut has no regular solid representation.
    ///
    /// # Cost
    /// One control hull scan per motion, then a planar box cut and a Boolean
    /// with the resulting voids for each image of the source.
    fn clip_by_voids(
        world: &mut World,
        skin: BodyId,
        domain: &Domain,
        cage: &Cage,
        motions: &[Transform],
    ) -> Option<BodyId> {
        let grid = &domain.grid;
        if grid.polar() || grid.block || grid.frame.is_mirrored() {
            return None;
        }
        let stock = Box3::new(grid.local_position(0), grid.local_position(grid.node_count() - 1));
        let bounds = stock.expanded(LINEAR_RESOLUTION);
        // The inverse of each element is also in the group. Containment in
        // every image of the box is necessary before taking out all the cuts.
        if !cage.vertices().all(|(_, v)| {
            motions
                .iter()
                .all(|m| bounds.contains(grid.frame.local(m.apply_point(v.position()))))
        }) {
            return None;
        }
        let mut trial = world.clone();
        let name = world.body(domain.source).name().clone();
        let size = stock.max - stock.min;
        let f = &grid.frame;
        let frame = Frame::new(f.global(stock.min), f.z(), f.x())?;
        let corners = vec![
            Vec2::ZERO,
            Vec2::new(size.x, 0.),
            Vec2::new(size.x, size.y),
            Vec2::new(0., size.y),
        ];
        let sheet = trial
            .surface_sheet(
                Surface::Plane(Plane::new(frame)),
                &[corners],
                Facing::Outward,
                name.clone(),
                name.clone(),
            )
            .ok()?;
        let blank = trial
            .extrude(sheet, f.z() * size.z, name.clone(), |_, _| Some(name.clone()))
            .ok()?;
        trial.remove_body(sheet);
        let copy = trial.copy_body(domain.source);
        let cut = trial.boolean(blank, &[copy], BoolOp::Subtract).ok()?;
        trial.merge_faces_along(&cut.edges);
        let mut tools = Vec::new();
        for part in cut.bodies {
            Self::images(&mut trial, part, motions, &mut tools).ok()?;
        }
        let result = if tools.is_empty() {
            skin
        } else {
            Self::apply(&mut trial, skin, &tools, BoolOp::Subtract, Failure::Region).ok()?
        };
        *world = trial;
        Some(result)
    }

    /// The assembled Body contains every part of every required tool inside the source.
    /// The cuts then put the original tool geometry on the open and enclosed boundaries.
    /// The optional profile must generate the skin directly or before the thickness
    /// cut. An edited profile can force clipping even for a fitted block.
    pub(crate) fn finish(
        &self,
        world: &mut World,
        mut skin: BodyId,
        domain: &Domain,
        clip: bool,
        profile: Option<&Cage>,
    ) -> Result<BodyId, Failure> {
        // A symmetric design must lie in the intersection of all images of
        // the source. Fitted boxes and complete walls already have this property.
        let mut clips = Vec::new();
        if clip || domain.grid.needs_clip(world.body(skin)) {
            let motions = domain.grid.motions();
            if let Some(result) = profile.and_then(|cage| Self::clip_by_voids(world, skin, domain, cage, &motions)) {
                skin = result;
            } else {
                let base = world.copy_body(domain.source);
                Self::images(world, base, &motions, &mut clips)?;
            }
        }
        for (op, tools) in [
            (BoolOp::Intersect, &clips),
            (BoolOp::Unite, &self.keep),
            (BoolOp::Subtract, &self.cut),
        ] {
            if tools.is_empty() {
                continue;
            }
            skin = Self::apply(world, skin, tools, op, Failure::Region)?;
        }
        Ok(skin)
    }
}
