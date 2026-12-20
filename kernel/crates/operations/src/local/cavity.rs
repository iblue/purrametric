//! Rebuilding a rounded pocket at an opening. The contact pairs of its floor bands and the corners between
//! them give an ordered cycle of wall planes. Their sharp intersections with the new floor and with each
//! other carry the recorded sections. Roll the ball on these Edges beyond the opening, then trim the resulting
//! sheet and the rim against each other. A corner that reaches the opening can lose part or all of a contact.

use std::collections::{BTreeMap, BTreeSet};
use std::sync::Arc;

use pm_analysis::prelude::*;
use pm_face_algorithms::prelude::*;
use pm_geometry::{BlendSection, Frame, Plane, Surface};
use pm_naming::Name;
use pm_numerics::{Comparison, LINEAR_RESOLUTION, classify, compare_with_tolerance, largest_exact};
use pm_oriented_geometry::prelude::*;
use pm_topology::{BlendKind, BodyId, BodyKind, Direction, EdgeId, FaceId, Facing, LoopSpec, VertexId, World};

use crate::boolean;
use crate::planar::PolygonEdges;
use crate::{BlendCell, BlendChainSpec, BlendOptions, FaceImage, OperationsWorld, SkinCell};

/// A floor Edge from its first corner to the next, together with the upright Edge at that first corner.
/// All three bands of a corner have the same circular section, as verified by the spherical joint.
struct Side {
    wall: FaceId,
    band: FaceId,
    corner: FaceId,
    upright: FaceId,
}

/// A single cycle of walls with a rounded bottom. The wall contacts at each corner determine the next wall.
/// The open end of the walls meets only the rim. Established by [`Pocket::read`].
struct Pocket {
    floor: FaceId,
    sides: Vec<Side>,
    section: Arc<BlendSection>,
    radius: f64,
    faces: BTreeSet<FaceId>,
}

impl Pocket {
    fn read(world: &World, floor: FaceId) -> Option<Pocket> {
        let bottom = world.face(floor);
        if bottom.loops().count() != 1 || !matches!(bottom.surface(), Surface::Plane(_)) {
            return None;
        }
        let bands: Vec<_> = bottom
            .lanes()
            .map(|l| Some(l.partner()?.face().id()))
            .collect::<Option<_>>()?;
        let n = bands.len();
        // A bounded planar polygon has at least three distinct supporting lines.
        if n < 3 {
            return None;
        }
        let first = world.face(bands[0]);
        let BlendKind::Section(section, _) = first.blend()? else {
            return None;
        };
        let radius = section.constant_size()?;
        let contacts = |id| {
            let f = world.face(id);
            if f.facing() != Facing::Inward
                || !matches!(f.surface(), Surface::Cylinder(_))
                || !matches!(f.blend()?, BlendKind::Section(s, _) if s == section)
                || compare_with_tolerance(f.surface().tube_radius()?, radius, LINEAR_RESOLUTION) != Comparison::Within
            {
                return None;
            }
            let mut ids = f
                .lanes()
                .filter(|l| l.blend_side().is_some())
                .map(|l| l.partner().map(|p| p.face().id()));
            let pair = [ids.next()??, ids.next()??];
            ids.next().is_none().then_some(pair)
        };
        let mut sides = Vec::new();
        let mut faces = BTreeSet::from([floor]);
        for (i, &band) in bands.iter().enumerate() {
            let pair = contacts(band)?;
            let wall = *pair.iter().find(|&&id| id != floor)?;
            if !pair.contains(&floor)
                || !matches!(world.face(wall).surface(), Surface::Plane(_))
                || world.face(wall).loops().count() != 1
                || world.face(band).lanes().count() != 4
            {
                return None;
            }
            let previous = bands[(i + n - 1) % n];
            let mut joints = world
                .face(band)
                .lanes()
                .filter_map(|l| l.partner().map(|p| p.face()))
                .filter(|f| {
                    matches!(f.blend(), Some(BlendKind::Corner))
                        && f.edges().any(|e| e.faces().any(|g| g.id() == previous))
                });
            let joint = joints.next()?;
            if joints.next().is_some()
                || joint.lanes().count() != 3
                || joint.facing() != Facing::Inward
                || !matches!(joint.surface(), Surface::Sphere(_))
                || compare_with_tolerance(joint.surface().tube_radius()?, radius, LINEAR_RESOLUTION)
                    != Comparison::Within
            {
                return None;
            }
            let corner = joint.id();
            let upright = joint
                .lanes()
                .filter_map(|l| Some(l.partner()?.face().id()))
                .find(|&f| f != band && f != previous)?;
            if ![wall, band, corner, upright].into_iter().all(|id| faces.insert(id)) {
                return None;
            }
            sides.push(Side {
                wall,
                band,
                corner,
                upright,
            });
        }
        for (i, side) in sides.iter().enumerate() {
            let pair = contacts(side.upright)?;
            if !pair.contains(&side.wall)
                || !pair.contains(&sides[(i + n - 1) % n].wall)
                || world.face(side.upright).loops().count() != 1
            {
                return None;
            }
        }
        Some(Pocket {
            floor,
            sides,
            section: section.clone(),
            radius,
            faces,
        })
    }

    /// The sharp recess as a positive solid, with a temporary cap past the rim. Its wall Loops follow the
    /// order around the original floor, so the floor of this solid is reversed. Only the cap is discarded.
    fn tool(&self, world: &mut World, image: &FaceImage, names: &BTreeMap<FaceId, Name>) -> Option<BodyId> {
        let bottom = world.face(self.floor);
        let (Surface::Plane(plane), facing) = image.surface_of(bottom)? else {
            return None;
        };
        let frame = plane.frame();
        let normal = frame.z() * facing.normal_sign();
        if !normal.is_same_direction_within(
            bottom.normal(bottom.inner_point()),
            bottom.space_box().diagonal(),
            LINEAR_RESOLUTION,
        ) {
            return None;
        }
        let height = largest_exact(
            self.faces
                .iter()
                .flat_map(|&f| world.face(f).space_box().corners())
                .map(|p| (p - frame.origin()).dot(normal)),
            0.0,
            "an enclosing bound over the boxes of the walls",
        ) + self.radius;
        let lid = Plane::new(Frame::new(frame.origin() + normal * height, normal, frame.x())?);
        let solid = world.add_body(BodyKind::Solid, bottom.body().name().clone());
        let shell = world.add_shell(solid);
        let walls: Vec<_> = self
            .sides
            .iter()
            .map(|s| match world.face(s.wall).surface() {
                Surface::Plane(p) => Some(*p),
                _ => None,
            })
            .collect::<Option<_>>()?;
        let n = walls.len();
        let mut corners = BTreeMap::new();
        let mut ends = Vec::new();
        for (i, wall) in walls.iter().enumerate() {
            let previous = &walls[(i + n - 1) % n];
            let (low, _) = plane.meeting_point(previous, wall)?;
            let (high, _) = lid.meeting_point(previous, wall)?;
            let vertex = world.add_vertex(low, None, None);
            corners.insert(vertex, self.sides[i].corner);
            ends.push([vertex, world.add_vertex(high, None, None)]);
        }
        let mut edges = PolygonEdges::default();
        let mut bands = BTreeMap::new();
        let mut add = |world: &mut World, p: &Plane, side: Facing, name: &Name, vertices: &[VertexId]| {
            let mut lanes = Vec::new();
            for (i, &a) in vertices.iter().enumerate() {
                let b = vertices[(i + 1) % vertices.len()];
                lanes.push(edges.lane(world, p, a, b, Direction::Along)?);
            }
            Some(world.add_face(
                shell,
                Surface::Plane(*p),
                side,
                name.clone(),
                None,
                vec![LoopSpec { lanes }],
            ))
        };
        let low: Vec<_> = ends.iter().rev().map(|pair| pair[0]).collect();
        let high: Vec<_> = ends.iter().map(|pair| pair[1]).collect();
        add(world, &plane, facing.reversed(), &names[&self.floor], &low)?;
        let cap = add(world, &lid, Facing::Outward, &names[&self.floor], &high)?;
        for (i, side) in self.sides.iter().enumerate() {
            let [a, b] = ends[i];
            let [c, d] = ends[(i + 1) % n];
            let outward = world.face(side.wall).facing().reversed();
            add(world, &walls[i], outward, &names[&side.wall], &[a, c, d, b])?;
        }
        for (i, side) in self.sides.iter().enumerate() {
            let [a, b] = ends[i];
            let c = ends[(i + 1) % n][0];
            bands.insert(edges.edge(c, a)?, side.band);
            bands.insert(edges.edge(a, b)?, side.upright);
        }
        if !world
            .check_faces(&world.body(solid).faces().map(|f| f.id()).collect::<Vec<_>>())
            .is_empty()
            || world.body(solid).crossing_faces().is_some()
        {
            return None;
        }
        let specs: Vec<_> = bands
            .keys()
            .map(|&edge| BlendChainSpec {
                edges: vec![edge],
                section: self.section.clone(),
                skip_unblendable: false,
                courses: Default::default(),
            })
            .collect();
        world
            .blend(solid, &specs, BlendOptions::default(), |_, cell| {
                let id = match cell {
                    BlendCell::Blend(e) => bands.get(&e)?,
                    BlendCell::Corner(v) => corners.get(&v)?,
                    BlendCell::End(..) => return None,
                };
                Some(names[id].clone())
            })
            .ok()?;
        world.faces().try_get(cap)?;
        let [sheet] = world.delete_faces(&[cap])[..] else {
            return None;
        };
        let [shell] = world.body(sheet).shells().map(|s| s.id()).collect::<Vec<_>>()[..] else {
            return None;
        };
        world.reverse_shell(shell);
        Some(sheet)
    }
}

/// Trim the pocket and the rest of the Body together. Only the checked result is copied back.
pub(super) fn edited(
    world: &mut World,
    floor: FaceId,
    image: &FaceImage,
    name: &impl Fn(SkinCell<'_>) -> Name,
) -> Option<BodyId> {
    if image.is_on_steps() {
        return None;
    }
    let pocket = Pocket::read(world, floor)?;
    let names: BTreeMap<_, _> = world
        .face(floor)
        .body()
        .faces()
        .map(|f| (f.id(), name(SkinCell::Face(f.id(), f.name()))))
        .collect();
    let mut work = world.clone();
    let sheet = pocket.tool(&mut work, image, &names)?;
    let [other] = work.delete_faces(&pocket.faces.into_iter().collect::<Vec<_>>())[..] else {
        return None;
    };
    let outside: Vec<_> = work.body(other).faces().map(|f| f.id()).collect();
    for &f in &outside {
        work.face_mut(f).set_name(names[&f].clone());
    }
    let original = world.face(floor).body().faces_by_name();
    work.rename_blend_edges(&outside, |old| {
        let (&first, rest) = original.named(old).split_first()?;
        let new = &names[&first];
        rest.iter().all(|id| names[id] == *new).then(|| new.clone())
    });
    let rim: Vec<EdgeId> = work
        .body(other)
        .edges()
        .filter(|e| e.lanes().count() == 1)
        .map(|e| e.id())
        .collect();
    // The overlap is discarded by the cut. A whole radius could reduce a circular rim to a Point.
    // Bisect the available radius until the rim grows without folding over itself.
    let mut overlap = pocket.radius;
    loop {
        overlap /= 2.0;
        if classify(overlap, LINEAR_RESOLUTION) != Comparison::Greater {
            return None;
        }
        if work.extend_edges(&rim, overlap).is_ok() {
            break;
        }
    }
    let result = boolean::enclose(&mut work, other, sheet)?;
    if work.body(result).crossing_faces().is_some() {
        return None;
    }
    work.body_mut(result).set_name(name(SkinCell::Body));
    Some(world.copy_body_from(&work, result).body)
}
