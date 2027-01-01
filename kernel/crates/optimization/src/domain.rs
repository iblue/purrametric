//! Classification of the design space and transfer of the boundary conditions from the source.
//! A side samples its nearest trimmed Face. Its weight is its area projected on that Face, normalized
//! over all samples of the Face to the measured CAD area. Fixed and loaded layers are non-design cells.

use std::collections::{BTreeMap, BTreeSet};

use pm_analysis::prelude::*;
use pm_analysis::{Element, Shape as Geometry};
use pm_face_algorithms::prelude::*;
use pm_face_algorithms::{Containment3, FaceIndex, FacePlace, NearestFaces};
use pm_numerics::{Comparison, LINEAR_RESOLUTION, Mat3, SINGULAR_PIVOT, Vec3, classify};
use pm_oriented_geometry::prelude::*;
use pm_topology::{BodyKind, BodyRef, FaceId, World};

use crate::grid::{Grid, SIDES};
use crate::{Action, Failure, Region, Study, positive};

/// One cubic metre holds 1000³ cubic millimetres.
const MM3_PER_M3: f64 = 1_000_000_000.0;

/// One quadrature sample on a Face. The corner weights add to one even at a collapsed polar side.
#[derive(Clone, Debug)]
struct Patch {
    cell: usize,
    side: usize,
    nodes: [usize; 4],
    normal: Vec3,
    area: f64,
    at: FacePlace,
}

impl Patch {
    /// The sampled point on the Face of the patch.
    fn point(&self, face: pm_topology::FaceRef<'_>) -> Vec3 {
        match self.at {
            FacePlace::Inside(uv) => face.point(uv),
            FacePlace::Boundary(lane, t) => face.lane_at(lane).edge().point(t),
        }
    }

    /// Only a side lying on its actual support may lock subdivision vertices.
    /// A stair approximation to a tilted or curved Face stays free for trimming.
    fn aligned(&self, domain: &Domain, face: pm_topology::FaceRef<'_>) -> bool {
        match face.surface() {
            pm_geometry::Surface::Plane(p) => {
                self.nodes.iter().all(
                    |&id| match classify(p.frame().local(domain.nodes[id]).z, LINEAR_RESOLUTION) {
                        Comparison::Within => true,
                        Comparison::Greater | Comparison::Less => false,
                    },
                )
            }
            pm_geometry::Surface::Cylinder(_) => domain.grid.cylinder && self.side / 2 == 0,
            _ => false,
        }
    }
}

/// All samples grouped by source Face in stable order.
type Boundary = BTreeMap<FaceId, Vec<Patch>>;

/// One solid with its spatial index. Only constructed for nonempty solids.
struct Solid<'w> {
    body: BodyRef<'w>,
    index: FaceIndex,
}

impl<'w> Solid<'w> {
    fn new(body: BodyRef<'w>) -> Result<Self, Failure> {
        if body.kind() != BodyKind::Solid || body.faces().next().is_none() {
            return Err(Failure::Solid);
        }
        Ok(Self {
            body,
            index: FaceIndex::new(body),
        })
    }

    fn contains(&self, p: Vec3) -> bool {
        match self.body.classify(p, Some(&self.index)) {
            Containment3::Inside | Containment3::OnFace(..) => true,
            Containment3::Outside => false,
        }
    }

    /// Sides between source material and air. Projected areas remove the excess area of a staircase.
    fn boundary(&self, grid: &Grid, inside: &[bool], nodes: &[Vec3]) -> Boundary {
        let world = self.body.world();
        let nearest = NearestFaces::new(world, self.index.clone());
        let mut result = Boundary::new();
        for (i, &solid) in inside.iter().enumerate() {
            if !solid {
                continue;
            }
            let corners = grid.nodes(i);
            for (s, other) in grid.neighbors(i).into_iter().enumerate() {
                if other.is_some_and(|j| inside[j]) || (s == 0 && corners[0] == corners[2]) {
                    continue;
                }
                let ids = SIDES[s].map(|j| corners[j]);
                let [a, b, c, d] = ids.map(|id| nodes[id]);
                let center = (a + b + c + d) * (1.0 / ids.len() as f64);
                let vector = (c - a).cross(d - b) * 0.5;
                let (place, id) = nearest.nearest(center, 0.0);
                let face = world.face(id);
                let normal = match place.at {
                    FacePlace::Inside(uv) => face.normal(uv),
                    FacePlace::Boundary(lane, t) => face.lane_at(lane).normal(t),
                };
                let area = normal.dot(vector);
                let floor = LINEAR_RESOLUTION * LINEAR_RESOLUTION;
                match classify(area, floor) {
                    Comparison::Less | Comparison::Within => continue,
                    Comparison::Greater => {}
                }
                result.entry(id).or_default().push(Patch {
                    cell: i,
                    side: s,
                    nodes: ids,
                    normal,
                    area,
                    at: place.at,
                });
            }
        }
        result
    }
}

/// One side used to transfer a load or restraint, and its projection onto
/// the selected source Face. A sloping or curved Face can cross another cell.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Contact {
    pub(crate) cell: usize,
    pub(crate) side: usize,
    pub(crate) point: Vec3,
    /// The design chooses where it attaches to this support on the outer wall of a
    /// free volume. It needs one such contact, not all of them.
    pub(crate) optional: bool,
    /// One of the evenly spaced prescribed contacts, rims and corners
    /// included, whose backing holds the net of a surface fit in place.
    pub(crate) guard: bool,
    /// Area and unit outward normal of a fixture patch, absent for a load alone.
    pub(crate) fixture: Option<(f64, Vec3)>,
}

/// Fixed geometry and loads for one solve. All cell and node vectors use the numbering of `grid`.
#[derive(Clone, Debug)]
pub(crate) struct Domain {
    pub(crate) source: pm_topology::BodyId,
    pub(crate) grid: Grid,
    pub(crate) centers: Vec<Vec3>,
    pub(crate) nodes: Vec<Vec3>,
    pub(crate) inside: Vec<bool>,
    pub(crate) excluded: Vec<bool>,
    /// Conservative search mask, including offsets and any symmetry images.
    pub(crate) required: Vec<bool>,
    /// Original boundary samples carrying a prescribed force or displacement.
    pub(crate) contacts: Vec<Contact>,
    pub(crate) fixed: Vec<bool>,
    pub(crate) forces: Vec<Vec3>,
    /// Original Faces at the sampled sides, including the corresponding images.
    pub(crate) interfaces: BTreeMap<(usize, usize), FaceId>,
    /// Identical surface constraints over a full orbit. Each label names a protected patch.
    pub(crate) protected: BTreeMap<(usize, usize), FaceId>,
    pub(crate) mass: f64,
    pub(crate) kg_per_volume: f64,
}

impl Study {
    /// Membership is checked independently of what the selection filter of a client allows.
    pub(crate) fn check_faces(&self, world: &World, faces: &[FaceId]) -> Result<(), Failure> {
        if faces.is_empty() || faces.iter().any(|&f| world.face(f).body().id() != self.source) {
            return Err(Failure::ForeignFace);
        }
        Ok(())
    }

    /// The Faces that must receive at least one boundary sample. An index is
    /// resolved against the source before its support is used to refine the grid.
    fn monitored(&self, world: &World) -> Result<BTreeSet<FaceId>, Failure> {
        if self.fixed.is_empty() {
            return Err(Failure::Fixture);
        }
        let mut selections = BTreeSet::new();
        let mask_faces = self.retain.iter().chain(&self.exclude).filter_map(|r| match r {
            Region::Faces(faces, _) => Some(faces),
            Region::Body(_) => None,
        });
        for faces in std::iter::once(&self.fixed)
            .chain(self.loads.iter().map(|(f, _)| f))
            .chain(mask_faces)
        {
            self.check_faces(world, faces)?;
            selections.extend(faces.iter().copied());
        }
        Ok(selections)
    }

    /// The union of all selected regions. A Face offset smaller than half a cell still includes its
    /// sampled boundary layer. An unresolved region is reported, since an empty mask cannot constrain a design.
    fn mask(
        &self,
        world: &World,
        domain: &Domain,
        boundary: &Boundary,
        regions: &[Region],
        keeping: bool,
    ) -> Result<Vec<bool>, Failure> {
        let mut mask = vec![false; domain.grid.count()];
        for region in regions {
            let mut selected = false;
            match region {
                Region::Body(id) => {
                    if *id == self.source {
                        return Err(Failure::Solid);
                    }
                    let body = Solid::new(world.body(*id))?;
                    for (i, &p) in domain.centers.iter().enumerate() {
                        if domain.inside[i] && body.contains(p) {
                            mask[i] = true;
                            selected = true;
                        }
                    }
                }
                Region::Faces(faces, offset) => {
                    if !positive(*offset) {
                        return Err(Failure::Quantity);
                    }
                    for face in faces {
                        for patch in boundary.get(face).ok_or(Failure::Resolution)? {
                            mask[patch.cell] = true;
                            selected = true;
                        }
                    }
                    if domain.grid.cylinder && keeping {
                        for &id in faces {
                            if let pm_geometry::Surface::Cylinder(c) = world.face(id).surface() {
                                for (i, present) in mask.iter_mut().enumerate() {
                                    *present |= domain.grid.in_band(i, c.radius(), *offset);
                                }
                            }
                        }
                    }
                    let index = FaceIndex::of_faces(world, faces.clone());
                    let nearest = NearestFaces::new(world, index);
                    for (i, &p) in domain.centers.iter().enumerate() {
                        if domain.inside[i] && !mask[i] {
                            mask[i] = nearest.come_near(p, *offset + LINEAR_RESOLUTION);
                        }
                    }
                }
            }
            if !selected {
                return Err(Failure::Resolution);
            }
        }
        Ok(mask)
    }
}

impl Domain {
    /// Analysis of a given solid needs no second sampling for design changes.
    pub(crate) fn new(world: &World, study: &Study) -> Result<Self, Failure> {
        let grid = Grid::for_study(world.body(study.source), study)?;
        let grid = grid.verification(study).unwrap_or(grid);
        Self::analysis(world, study, grid)
    }

    pub(crate) fn for_support(
        world: &World,
        study: &Study,
        support: crate::printing::Support,
    ) -> Result<(Self, Option<Self>), Failure> {
        let mut grid = Grid::for_study(world.body(study.source), study)?;
        support.apply(&mut grid);
        let search = if grid.polar() && grid.count() > crate::grid::SURFACE_CELLS {
            let mut search = Grid::new(world.body(study.source), crate::Resolution::Automatic(3), &study.shapes)?;
            support.apply(&mut search);
            Some(search)
        } else {
            grid.search()
        };
        let addresses = grid.finest(study);
        let (grid, search) = if addresses.is_some() {
            (grid, addresses)
        } else if let Some(fine) = grid.verification(study) {
            (fine, Some(search.unwrap_or(grid)))
        } else {
            (grid, search)
        };
        let full = Self::analysis(world, study, grid)?;
        if let Some(coarse) = search
            && let Ok(domain) = Self::sample(world, study, coarse)
        {
            Ok((full, Some(domain)))
        } else {
            Ok((full, None))
        }
    }

    fn analysis(world: &World, study: &Study, mut grid: Grid) -> Result<Self, Failure> {
        if grid.needs_grading() {
            let boxes = study
                .monitored(world)?
                .into_iter()
                .map(|id| pm_oriented_geometry::faces_box_in([world.face(id)], &grid.frame))
                .collect::<Vec<_>>();
            grid.grade(&boxes)?;
        }
        Self::sample(world, study, grid)
    }

    fn sample(world: &World, study: &Study, mut grid: Grid) -> Result<Self, Failure> {
        let source = Solid::new(world.body(study.source))?;
        let mass = source
            .body
            .measure()
            .map_err(|_| Failure::Solid)?
            .mass
            .ok_or(Failure::Solid)?;
        let kg_per_volume = study.material.density / MM3_PER_M3;
        let mass = mass.volume * kg_per_volume;
        if !positive(mass) {
            return Err(Failure::Material);
        }
        let monitored = study.monitored(world)?;
        let (nodes, centers, inside, mut boundary) = loop {
            let nodes: Vec<_> = (0..grid.node_count()).map(|i| grid.position(i)).collect();
            let centers: Vec<_> = (0..grid.count())
                .map(|i| {
                    let corners = grid.nodes(i);
                    corners.iter().fold(Vec3::ZERO, |sum, &node| sum + nodes[node]) * (1.0 / corners.len() as f64)
                })
                .collect();
            let inside: Vec<_> = if grid.block {
                vec![true; centers.len()]
            } else {
                centers.iter().map(|&p| source.contains(p)).collect()
            };
            if !inside.iter().any(|&m| m) {
                return Err(Failure::Resolution);
            }
            let boundary = source.boundary(&grid, &inside, &nodes);
            let missing: Vec<_> = monitored
                .iter()
                .filter(|id| !boundary.contains_key(id))
                .map(|&id| pm_oriented_geometry::faces_box_in([world.face(id)], &grid.frame))
                .collect();
            if missing.is_empty() {
                break (nodes, centers, inside, boundary);
            }
            // The prescribed volume sets the regular spacing. Missing
            // interfaces require the same local refinement at any spacing.
            grid.refine(&missing, study.resolution)?;
        };
        let mut data = Self {
            source: study.source,
            fixed: vec![false; nodes.len()],
            forces: vec![Vec3::ZERO; nodes.len()],
            interfaces: BTreeMap::new(),
            protected: BTreeMap::new(),
            required: Vec::new(),
            contacts: Vec::new(),
            grid,
            nodes,
            centers,
            inside,
            excluded: Vec::new(),
            mass,
            kg_per_volume,
        };
        data.required = study.mask(world, &data, &boundary, &study.retain, true)?;
        let exclude = study.mask(world, &data, &boundary, &study.exclude, false)?;
        let contacts: BTreeSet<_> = study
            .fixed
            .iter()
            .chain(study.loads.iter().flat_map(|(faces, _)| faces))
            .copied()
            .collect();
        let plates = study.plates(world, &data.grid);
        for (i, plate) in study
            .mask(world, &data, &boundary, &plates, true)?
            .into_iter()
            .enumerate()
        {
            data.required[i] |= plate && !exclude[i];
        }
        let loaded: BTreeSet<_> = study.loads.iter().flat_map(|(faces, _)| faces).copied().collect();
        let mut prescribed = BTreeSet::new();
        let mut kept = contacts.clone();
        for region in &study.retain {
            if let Region::Faces(faces, _) = region {
                kept.extend(faces.iter().copied());
                prescribed.extend(faces.iter().copied());
            }
        }
        for face in &study.fixed {
            for patch in boundary.get(face).ok_or(Failure::Resolution)? {
                for node in patch.nodes {
                    data.fixed[node] = true;
                }
            }
        }
        for id in kept {
            let contact = contacts.contains(&id);
            let patches = boundary.get_mut(&id).ok_or(Failure::Resolution)?;
            // A flat outer wall is stock that the design may leave. A recess or a bore is a
            // machined seat and stays whole.
            let outer = patches.iter().all(|p| {
                let a = p.side / 2;
                let wall = data.grid.at(a, if p.side % 2 == 1 { data.grid.n[a] } else { 0 });
                let distance = data.grid.frame.local(p.point(world.face(id)))[a] - wall;
                matches!(classify(distance, LINEAR_RESOLUTION), Comparison::Within)
            });
            let optional = outer && data.grid.free_volume() && !loaded.contains(&id) && !prescribed.contains(&id);
            let sampled: f64 = patches.iter().map(|p| p.area).sum();
            let scale = world.face(id).area().map_err(|_| Failure::Resolution)? / sampled;
            if !positive(scale) {
                return Err(Failure::Resolution);
            }
            for patch in patches {
                patch.area *= scale;
                data.required[patch.cell] |= !optional;
                let face = world.face(id);
                if contact {
                    let point = patch.point(face);
                    data.contacts.push(Contact {
                        cell: patch.cell,
                        side: patch.side,
                        point,
                        optional,
                        guard: false,
                        fixture: study.fixed.contains(&id).then_some((patch.area, patch.normal)),
                    });
                }
                if patch.aligned(&data, face) {
                    data.interfaces.insert((patch.cell, patch.side), id);
                }
            }
        }
        // A support or a load without any material behind it cannot act.
        let severed = |id: &FaceId| {
            boundary
                .get(id)
                .is_some_and(|patches| patches.iter().all(|p| exclude[p.cell]))
        };
        if contacts.iter().any(severed) {
            return Err(Failure::Conflict);
        }
        data.orient_interfaces(&boundary);
        data.space_guards();
        for (i, &absent) in exclude.iter().enumerate() {
            if absent && data.required[i] {
                return Err(Failure::Conflict);
            }
            data.inside[i] &= !absent;
        }
        data.excluded = exclude;
        for (faces, action) in &study.loads {
            data.apply(world, &boundary, faces, *action)?;
        }
        let mut magnitude = 0.0;
        for (force, &fixed) in data.forces.iter_mut().zip(&data.fixed) {
            if fixed {
                *force = Vec3::ZERO;
            }
            magnitude += force.dot(*force);
        }
        if !positive(magnitude) {
            return Err(Failure::Load);
        }
        Ok(data)
    }

    /// The sides of every cell of a free volume at which the stock ends without a support or
    /// a load, as bits in the order of [`crate::grid::SIDES`]. Empty for all other shapes,
    /// whose sections end at the stock.
    pub(crate) fn open_sides(&self) -> Vec<u8> {
        if !self.grid.free_volume() {
            return Vec::new();
        }
        let mut open: Vec<u8> = (0..self.grid.count())
            .map(|i| {
                let near = self.grid.neighbors(i);
                (0..near.len())
                    .filter(|&side| self.inside[i] && near[side].is_none_or(|j| !self.inside[j]))
                    .map(|side| 1 << side)
                    .sum()
            })
            .collect();
        for contact in &self.contacts {
            open[contact.cell] &= !(1 << contact.side);
        }
        open
    }

    /// Selects the prescribed contacts at multiples of one spacing along
    /// both directions of their side, those on the rim of a contact patch at
    /// multiples of it along the rim, and all corners of a patch.
    fn space_guards(&mut self) {
        // The nearest-sample queries of a fit are linear in the guards. A
        // reduced net has fewer controls in one contact patch than this.
        const GUARDS: usize = 256;
        let sides: BTreeSet<_> = self
            .contacts
            .iter()
            .filter(|c| !c.optional)
            .map(|c| (c.cell, c.side))
            .collect();
        let spacing = (1..)
            .find(|s| sides.len() <= GUARDS * s * s)
            .expect("the squared spacing grows without bound");
        for contact in self.contacts.iter_mut().filter(|c| !c.optional) {
            let at = self.grid.coordinates(contact.cell);
            let near = self.grid.neighbors(contact.cell);
            contact.guard = (0..3).filter(|&a| a != contact.side / 2).all(|a| {
                let rim = [2 * a, 2 * a + 1]
                    .iter()
                    .any(|&s| near[s].is_none_or(|j| !sides.contains(&(j, contact.side))));
                at[a].is_multiple_of(spacing) || rim
            });
        }
    }

    /// Expands the crease and vertex constraints around a protected Face through the same
    /// generators as its cells. Loads and supports stay only on the originally selected Faces.
    /// A side reached from several selections has one label throughout the orbit.
    fn orient_interfaces(&mut self, boundary: &Boundary) {
        use std::collections::btree_map::Entry;
        let mut queue = Vec::new();
        let mut selected: Vec<_> = self.interfaces.iter().map(|(&at, &id)| (id, at)).collect();
        selected.sort_unstable();
        for (face, side) in selected {
            self.grid.side_orbit(side, &mut queue, |at| {
                if let Entry::Vacant(slot) = self.protected.entry(at) {
                    slot.insert(face);
                    true
                } else {
                    false
                }
            });
        }
        for (&id, patches) in boundary {
            for patch in patches {
                let side = (patch.cell, patch.side);
                if self.protected.contains_key(&side) {
                    self.interfaces.insert(side, id);
                }
            }
        }
    }

    /// Distributes one resultant. Pressure uses the actual outward normals. The pure moment distribution
    /// solves the weighted inertia tensor about the loaded centroid, giving zero net force for any axis.
    fn apply(&mut self, world: &World, boundary: &Boundary, faces: &[FaceId], action: Action) -> Result<(), Failure> {
        let unique: BTreeSet<_> = faces.iter().copied().collect();
        let patches = unique.iter().flat_map(|f| &boundary[f]);
        let total: f64 = patches.clone().map(|p| p.area).sum();
        let mut weights = BTreeMap::new();
        for patch in patches {
            let share = patch.area / patch.nodes.len() as f64;
            for node in patch.nodes {
                *weights.entry(node).or_insert(0.0) += share / total;
                if let Action::Pressure(pressure) = action {
                    self.forces[node] = self.forces[node] - patch.normal * (share * pressure);
                }
            }
        }
        let force = match action {
            Action::Pressure(p) => return if positive(p.abs()) { Ok(()) } else { Err(Failure::Load) },
            Action::Normal(value) => {
                let Geometry::Plane { normal, .. } = world.shape(Element::Face(faces[0])) else {
                    return Err(Failure::FlatFace);
                };
                if unique.len() != 1 {
                    return Err(Failure::FlatFace);
                }
                normal * value
            }
            Action::Force(f) => f,
            Action::Torque(moment) => {
                if !positive(moment.length()) {
                    return Err(Failure::Load);
                }
                let centre = weights
                    .iter()
                    .fold(Vec3::ZERO, |p, (&node, &w)| p + self.nodes[node] * w);
                let mut inertia = Mat3::ZERO;
                for (&node, &w) in &weights {
                    let r = self.nodes[node] - centre;
                    inertia = inertia + (Mat3::IDENTITY * r.dot(r) - Mat3::outer_product(r, r)) * w;
                }
                let ([small, _, large], _) = inertia.symmetric_eigen();
                let pivot = SINGULAR_PIVOT * large;
                match classify(small, pivot) {
                    Comparison::Less | Comparison::Within => return Err(Failure::Load),
                    Comparison::Greater => {}
                }
                let spin = inertia.inverse().ok_or(Failure::Load)? * moment;
                for (node, w) in weights {
                    self.forces[node] = self.forces[node] + spin.cross(self.nodes[node] - centre) * w;
                }
                return Ok(());
            }
        };
        if !positive(force.length()) {
            return Err(Failure::Load);
        }
        for (node, w) in weights {
            self.forces[node] = self.forces[node] + force * w;
        }
        Ok(())
    }
}
