//! The raw offset of a solid ([`Raw`]): the images of its faces, each so large that together they hold all of the
//! boundary of what the offset leaves, whatever crosses whatever.
//!
//! Faces stay together where their images go on into each other over their common edge ([`held_edges`]): where they are
//! tangent along it and move alike, where a step stands between them, where neither moves. Such a patch is one sheet
//! ([`Patch`]). Over every other edge the images part or cross, and each is taken as far as the ones beside it reach:
//!
//! | The loop of a face | Its place in the raw offset |
//! |---|---|
//! | every edge holds the face to its patch | the image of the loop |
//! | no edge does, and the face lies inside the loop | the outline of a box, which holds the face and all points at which the images beside it are met ([`Reach`]) |
//! | no edge does, and it winds around the surface | the ring at the end of that box, or nothing where the surface closes there at a pole |
//! | no edge does, and it bounds a hole | nothing: the image covers it |
//! | some edges do | the image of the loop, run on where the images meet beyond the face or straight over its edge ([`Sheet`]) |
//!
//! At an edge at which the images cross before they come over it, each ends on the normals of its face there: the rest
//! is what the crossing cuts away. A face of whose image nothing is left ([`Reach::leaves_nothing`]) takes no part.

use pm_face_algorithms::prelude::*;
use pm_geometry::{ParameterAxis, Surface, SurfaceEval};
use pm_naming::Name;
use pm_numerics::{Box2, DisjointSets, Vec2};
use pm_oriented_geometry::prelude::*;
use pm_topology::{BodyId, BodyKind, EdgeId, FaceId, FaceRef, LoopRef, LoopSpec, World};
use std::collections::{BTreeMap, BTreeSet};

use super::super::kind::{EdgeKind, kind_along};
use super::super::lanes::lanes_in;
use super::super::moving::{Moving, largest_distance};
use super::super::needed::{Needed, face_plan};
use super::super::reach::FARTHEST;
use super::super::{FaceImage, SkinCell, SkinFace, built, planned};
use super::{Moved, Unarranged};
use crate::sheet::Outline;
use sheet::Sheet;
use step::{stand, stepped_edges};

mod sheet;
mod step;

/// How much farther an image goes than the points at which it meets those beside it, as a part of the largest
/// thickness: a quarter. The images are met at places along the edges, between which they may meet a little farther
/// out, and two images cross only where both go on.
const MARGIN: f64 = 0.25;

/// A part of the raw offset: the images of faces that hang together, a sheet of its own.
#[derive(Debug)]
pub(super) struct Patch {
    pub(super) body: BodyId,
    pub(super) faces: Vec<FaceId>,
    /// Whether its faces meet along their common edges alone.
    pub(super) embedded: bool,
}

/// The raw offset of a solid.
///
/// Invariant: `origin` holds every face of the patches. Established by [`Raw::of`].
#[derive(Debug)]
pub(super) struct Raw {
    pub(super) patches: Vec<Patch>,
    /// What each face is the image of, by the solid.
    pub(super) origin: BTreeMap<FaceId, SkinFace>,
}

impl Raw {
    /// The raw offset of the solid of `moved`, new bodies of `world`, their faces with the names `name` gives them.
    ///
    /// # Errors
    /// [`Unarranged::NoImage`] and [`Unarranged::EndsBefore`]; the world then holds bodies half built.
    ///
    /// # Cost
    /// Per face without an edge that holds it an offset of its surface; per patch of more faces a sheet of them
    /// ([`Sheet::of`]) and a skin.
    pub(super) fn of(world: &mut World, moved: &Moved, name: &dyn Fn(SkinCell<'_>) -> Name) -> Result<Raw, Unarranged> {
        let mut read = world.clone();
        // Beyond its box a face runs on along the surface its image is taken of.
        for (&face, moving) in moved.faces.iter().zip(&moved.moving) {
            read.face_mut(face).set_surface(moving.surface.clone());
        }
        let read = read;
        let taking: BTreeMap<FaceId, usize> = moved
            .index
            .iter()
            .filter(|&(&face, &k)| !moved.reaches[k].leaves_nothing(read.face(face), &moved.moving[k]))
            .map(|(&face, &k)| (face, k))
            .collect();
        let mut held = held_edges(&read, &taking, &moved.moving);
        let mut sets = DisjointSets::new(moved.faces.len());
        for &edge in &held {
            let faces: Vec<usize> = read.edge(edge).faces().map(|face| taking[&face.id()]).collect();
            for &other in &faces[1..] {
                sets.union(faces[0], other);
            }
        }
        let steps = stepped_edges(&read, moved, &taking);
        held.extend(steps.keys());
        let room = largest_distance(&moved.moving);
        let mut raw = Raw {
            patches: Vec::new(),
            origin: BTreeMap::new(),
        };
        let builder = Builder {
            read: &read,
            moved,
            held: &held,
            steps: &steps,
            taking: &taking,
            margin: MARGIN * room,
            farthest: FARTHEST * room,
            name,
        };
        for patch in sets.groups_of(&moved.faces) {
            if !taking.contains_key(&patch[0]) {
                continue;
            }
            let (patch, origin) = match patch.as_slice() {
                &[face] if !read.face(face).lanes().any(|lane| held.contains(&lane.edge().id())) => {
                    builder.alone(world, face)?
                }
                _ => builder.together(world, &patch)?,
            };
            raw.patches.push(patch);
            raw.origin.extend(origin);
        }
        Ok(raw)
    }
}

/// The edges between two faces of `taking` (or twice in one) over which the image of one goes on into that of the
/// other: all but those at which the images part or cross.
///
/// # Cost
/// [`kind_along`] per edge.
fn held_edges(world: &World, taking: &BTreeMap<FaceId, usize>, moving: &[Moving]) -> BTreeSet<EdgeId> {
    let mut held = BTreeSet::new();
    let mut seen = BTreeSet::new();
    for &face in taking.keys() {
        for edge in world.face(face).edges() {
            if seen.insert(edge.id())
                && lanes_in(edge, taking).len() == edge.lanes().count()
                && kind_along(edge, taking, moving) != Some(EdgeKind::Sharp)
            {
                held.insert(edge.id());
            }
        }
    }
    held
}

/// What the patches are built from.
struct Builder<'a> {
    /// The solid, its faces on the surfaces their images are taken of.
    read: &'a World,
    moved: &'a Moved,
    /// The edges the image of a face keeps: those that hold it to another ([`held_edges`]), and those over which a step
    /// stands on a face that stays, beside one that takes no part.
    held: &'a BTreeSet<EdgeId>,
    /// See [`stepped_edges`].
    steps: &'a BTreeMap<EdgeId, f64>,
    /// The faces that take part, by their places in the lists of `moved`.
    taking: &'a BTreeMap<FaceId, usize>,
    /// How much farther an image goes than the points held of it, in mm.
    margin: f64,
    /// How far images meet at most from the place they are the images of, in mm ([`FARTHEST`]): no farther an edge runs
    /// on at first, and so long is the lever of the angle at which it does.
    farthest: f64,
    name: &'a dyn Fn(SkinCell<'_>) -> Name,
}

impl Builder<'_> {
    fn moving(&self, face: FaceId) -> &Moving {
        &self.moved.moving[self.taking[&face]]
    }

    /// The image of the surface of `face` over the face and all the points at which its image meets those beside it,
    /// with the margin as far as the image has it (that of a cone goes up to its own apex, short of what lies over the
    /// old one), and the box of its parameters it is asked over. With them what its parameters are moved by against
    /// those of the base surface.
    fn image_over(&self, face: FaceId) -> Result<(Surface, Box2, Vec2), Unarranged> {
        let k = self.taking[&face];
        let moving = &self.moved.moving[k];
        let mut needed = Needed::of(moving);
        for foot in self.moved.reaches[k].feet() {
            needed.hold(foot);
        }
        needed.room = self.margin;
        let plan = match moving.up_to_apex(&needed) {
            Some(cone) => cone,
            None => face_plan(face, moving, &needed).map_err(|_| Unarranged::NoImage(face))?,
        };
        let region = plan.surface.domain(plan.region).range;
        Ok((plan.surface, region, plan.shift))
    }

    /// The name of the image of `face`.
    fn name_of(&self, face: FaceId) -> Name {
        (self.name)(SkinCell::Face(face, self.read.face(face).name()))
    }

    /// The patch of `face` alone, which no edge holds: its image over the box of all it has to reach.
    fn alone(&self, world: &mut World, face: FaceId) -> Result<(Patch, Vec<(FaceId, SkinFace)>), Unarranged> {
        let (surface, region, _) = self.image_over(face)?;
        let of = self.read.face(face);
        let loops: Vec<LoopRef<'_>> = of.loops().collect();
        let loops = outlined(world, of, &loops, &surface, region)?;
        let body = world.add_body(BodyKind::Sheet, (self.name)(SkinCell::Body));
        let shell = world.add_shell(body);
        let new = world.add_face(shell, surface, of.facing(), self.name_of(face), None, loops);
        let patch = Patch {
            body,
            faces: vec![new],
            embedded: true,
        };
        Ok((patch, vec![(new, SkinFace::Image(face))]))
    }

    /// The patch of the faces `faces`, which edges hold together.
    fn together(&self, world: &mut World, faces: &[FaceId]) -> Result<(Patch, Vec<(FaceId, SkinFace)>), Unarranged> {
        let sheet = Sheet::of(world, self, faces)?;
        let (body, origin) = self.imaged(world, sheet)?;
        // Two faces of the patch between which an edge does not hold cross beside it.
        let crosses = faces.iter().flat_map(|&face| self.read.face(face).lanes()).any(|lane| {
            !self.held.contains(&lane.edge().id())
                && lane.partner().is_some_and(|other| faces.contains(&other.face().id()))
        });
        let patch = Patch {
            body,
            faces: origin.iter().map(|&(new, _)| new).collect(),
            embedded: origin.len() == 1 || !crosses && world.body(body).crossing_faces().is_none(),
        };
        Ok((patch, origin))
    }

    /// The image of `sheet`, whose body goes: a new body with what each of its faces is. A sheet that stays where it is
    /// keeps its own.
    fn imaged(&self, world: &mut World, sheet: Sheet) -> Result<(BodyId, Vec<(FaceId, SkinFace)>), Unarranged> {
        let no_image = || Unarranged::NoImage(sheet.faces[0].0);
        if sheet.faces.iter().all(|&(face, _)| self.moving(face).identity) {
            for &(face, new) in &sheet.faces {
                world.face_mut(new).set_name(self.name_of(face));
            }
            let shell = world.face(sheet.faces[0].1).shell().id();
            let steps = stand(self, world, &sheet, shell)?;
            let origin = sheet.faces.iter().map(|&(face, new)| (new, SkinFace::Image(face)));
            return Ok((sheet.body, origin.chain(steps).collect()));
        }
        let (of, images): (Vec<FaceId>, Vec<FaceImage>) = sheet
            .faces
            .iter()
            .map(|&(face, new)| (new, self.moving(face).image.clone()))
            .unzip();
        // The steps over a face that stays stand on the face itself, not on its image in a sheet that moves.
        if sheet.edges.values().any(|edge| self.steps.contains_key(edge)) {
            return Err(no_image());
        }
        let origin: BTreeMap<FaceId, FaceId> = sheet.faces.iter().map(|&(face, new)| (new, face)).collect();
        let plan = planned(world, &of, &images).map_err(|_| no_image())?;
        if plan.nothing_left().is_some() {
            return Err(no_image());
        }
        let skin = built(world, &plan, BodyKind::Sheet, |cell| match cell {
            SkinCell::Body => (self.name)(SkinCell::Body),
            SkinCell::Face(face, _) => self.name_of(origin[&face]),
            SkinCell::Step(edge, _) => {
                let edge = sheet.edges[&edge];
                (self.name)(SkinCell::Step(edge, self.read.edge(edge).name()))
            }
        });
        if skin.unsound(world).is_some() {
            return Err(no_image());
        }
        world.remove_body(sheet.body);
        let images = skin
            .faces
            .iter()
            .map(|&(face, new)| (new, SkinFace::Image(origin[&face])));
        let steps = skin
            .steps
            .iter()
            .map(|&(edge, new)| (new, SkinFace::Step(sheet.edges[&edge])));
        Ok((skin.body, images.chain(steps).collect()))
    }
}

/// The loops that take the place of `free`, loops of `face` no edge of which holds it to another face, where its image
/// covers the box `region` of the parameter plane of `surface`.
///
/// # Errors
/// [`Unarranged::NoImage`] where the box has no outline, or none that a loop which winds has a ring of.
fn outlined(
    world: &mut World,
    face: FaceRef<'_>,
    free: &[LoopRef<'_>],
    surface: &Surface,
    region: Box2,
) -> Result<Vec<LoopSpec>, Unarranged> {
    let no_image = || Unarranged::NoImage(face.id());
    let outer = face.outer_loop().and_then(|k| face.loops().nth(k)).map(|l| l.id());
    let mut around = false;
    // The axis along which a loop winds, and whether it bounds the face from above across it: run with the face on its
    // left it goes along u below the face, and along v beyond it.
    let mut rims: Vec<(ParameterAxis, bool)> = Vec::new();
    for l in free {
        match l.uv_winding() {
            (0, 0) => around |= outer == Some(l.id()),
            (turns, 0) => rims.push((ParameterAxis::U, turns < 0)),
            (0, turns) => rims.push((ParameterAxis::V, turns > 0)),
            _ => return Err(no_image()),
        }
    }
    if !around && rims.is_empty() {
        return Ok(Vec::new());
    }
    match Outline::of(world, surface, region, face.facing()).map_err(|_| no_image())? {
        Outline::Around(outline) if around => Ok(vec![outline]),
        Outline::Rings(axis, rings) if around || rims.iter().all(|&(along, _)| along == axis) => {
            let mut asked = Vec::new();
            for (ring, above) in rings.into_iter().zip([false, true]) {
                let Some(ring) = ring else {
                    continue;
                };
                if around || rims.contains(&(axis, above)) {
                    asked.push(ring);
                } else {
                    world.remove_edge(ring.lanes[0].edge);
                }
            }
            Ok(asked)
        }
        // Between two loops that wind the image has come around to itself.
        Outline::Closed if around || rims.len() == 2 => Ok(Vec::new()),
        Outline::Around(_) | Outline::Rings(..) | Outline::Closed => Err(no_image()),
    }
}
