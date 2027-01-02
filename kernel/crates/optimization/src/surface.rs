//! The boundary of an admissible design as a shared subdivision control net.
//! Free volume cages are smooth across every edge and extend beyond stock contacts.
//! Constrained profiles can carry sharp rims at interfaces and extrusion ends.

use std::collections::BTreeMap;
use std::sync::Arc;

use pm_numerics::{LINEAR_RESOLUTION, Vec3};
use pm_subd::{
    Cage, CageBuilder, CageFaceId, CageVertexId, Complex, FACE_SIDES_MAX, Sharpness, SubdError, VALENCE_MAX,
};
use pm_topology::{BodyId, FaceId, World};

use crate::Failure;
use crate::design::Design;
use crate::domain::Domain;
use crate::grid::{Grid, SIDES};

mod chart;
mod contour;
pub(crate) mod distance;
pub(crate) mod net_fit;
pub(crate) use contour::ContactFit;
mod fairing;
mod fit;
mod preview;
mod section;

/// Reserve half the width of a single cell between opposite fitted
/// crossings, a quarter from either centre towards its exposed side.
const CROSSING_MARGIN: f64 = 0.25;

/// Surface continuity across a side. Different protected patches meet at a crease.
#[derive(Clone, Copy, PartialEq, Eq)]
enum Patch {
    Free,
    Cap,
    Interface(FaceId),
    Wall(usize),
}

/// One edge of the oriented exterior net. Exactly two faces must use it in opposite directions.
struct Seam {
    first: Patch,
    second: Option<Patch>,
}

/// Move the cap control point two fifths of the way to the mean centre of its incident
/// cap polygons. At a straight rim the resulting strip spans one fifth of a cell.
/// Two opposite strips in a one-cell web leave three fifths for the middle patch.
const INSET: f64 = 0.4;

/// Cap topology for an extrusion. One complete row of quads follows each boundary loop.
/// The two faces of a section curve then meet two cap faces at every vertex, so even
/// at a turn of the grid the crease is the regular cubic spline of the section.
struct Collar {
    /// New indices have the same ordering as their entries in the point arrays.
    inner: BTreeMap<usize, usize>,
    /// Boundary edges, oriented by the cap.
    border: Vec<[usize; 2]>,
}

impl Collar {
    /// Separates the outside loop from the cell fan on the cap. The original points
    /// and the faired points use the same affine weights during step reduction.
    fn attach(
        faces: &mut Vec<(Vec<usize>, Patch)>,
        edges: &BTreeMap<[usize; 2], Seam>,
        original: &mut Vec<Vec3>,
        positions: &mut Vec<Vec3>,
    ) -> Result<(), Failure> {
        let mut collar = Self {
            inner: BTreeMap::new(),
            border: Vec::new(),
        };
        for (corners, patch) in faces.iter() {
            if *patch != Patch::Cap {
                continue;
            }
            for (&a, &b) in corners.iter().zip(corners.iter().cycle().skip(1)) {
                let edge = &edges[&[a.min(b), a.max(b)]];
                if edge.first != edge.second.ok_or(Failure::Surface)? {
                    collar.border.push([a, b]);
                    let next = positions.len() + collar.inner.len();
                    if collar.inner.insert(a, next).is_some() {
                        return Err(Failure::Surface);
                    }
                }
            }
        }
        let offset = positions.len();
        let size = offset + collar.inner.len();
        positions.resize(size, Vec3::ZERO);
        original.resize(size, Vec3::ZERO);
        let mut count = vec![0usize; collar.inner.len()];
        for (corners, patch) in faces.iter_mut() {
            if *patch != Patch::Cap {
                continue;
            }
            let centre =
                |nodes: &[Vec3]| corners.iter().fold(Vec3::ZERO, |p, &i| p + nodes[i]) * (1.0 / corners.len() as f64);
            let start = centre(original);
            let end = centre(positions);
            for corner in corners {
                if let Some(&j) = collar.inner.get(corner) {
                    count[j - offset] += 1;
                    original[j] = original[j] + start;
                    positions[j] = positions[j] + end;
                    *corner = j;
                }
            }
        }
        for (&i, &j) in &collar.inner {
            let weight = INSET / count[j - offset] as f64;
            for points in [&mut *original, &mut *positions] {
                points[j] = points[i] * (1.0 - INSET) + points[j] * weight;
            }
        }
        for [a, b] in collar.border {
            faces.push((vec![a, b, collar.inner[&b], collar.inner[&a]], Patch::Cap));
        }
        Ok(())
    }
}

/// A finished solid with the measured mass, before integration of the
/// stiffness over the occupied parts of the analysis grid. Established
/// from the final trimmed Body by [`Solid::measure`].
#[derive(Clone, Debug)]
pub(crate) struct Solid {
    pub(crate) prepared: World,
    pub(crate) body: BodyId,
    pub(crate) mass: f64,
    pub(crate) cage: Arc<Cage>,
    pub(crate) thickness: Option<Arc<Cage>>,
}

impl Solid {
    /// Inspect the geometry after all masks and any edit have been applied.
    ///
    /// # Preconditions
    /// The closed Body in the given World was built from these cages for the domain.
    ///
    /// # Errors
    /// Returns the failed support check or an unresolved measurement.
    pub(crate) fn measure(
        domain: &Domain,
        prepared: World,
        body: BodyId,
        cage: Arc<Cage>,
        thickness: Option<Arc<Cage>>,
    ) -> Result<Self, Failure> {
        use pm_analysis::prelude::*;
        if let Some(print) = domain.grid.support {
            print.check(prepared.body(body))?;
        }
        let measure = prepared.body(body).measure().map_err(|_| Failure::Surface)?;
        let mass = measure.mass.ok_or(Failure::Surface)?.volume * domain.kg_per_volume;
        Ok(Self {
            prepared,
            body,
            mass,
            cage,
            thickness,
        })
    }

    /// Whether the Body bounds one region of space: no two parts of its
    /// boundary meet where they are not joined, and none are so close that
    /// this is undecided.
    ///
    /// # Cost
    /// One index of the Faces and an intersection per pair of Faces whose
    /// boxes meet.
    pub(crate) fn separate(&self) -> bool {
        use pm_face_algorithms::FaceAlgorithmsBodyRef;
        let body = self.prepared.body(self.body);
        let faces: Vec<_> = body.faces().map(|f| f.id()).collect();
        body.self_contacts_of(&faces).is_empty()
    }
}

/// The limit net and the source interfaces covered by each of its protected faces.
#[derive(Clone, Debug)]
pub(crate) struct Boundary {
    pub(crate) cage: Cage,
    pub(crate) sources: BTreeMap<u32, FaceId>,
    original: Vec<(CageVertexId, Vec3)>,
    /// Generated volume nets can retreat locally. Every mirror image
    /// has a link to the same representative in dense vertex order.
    local: Option<Vec<(usize, usize)>>,
    /// Free controls and their projection bounds, empty on all other boundaries.
    before_projection: Vec<(CageVertexId, fairing::Projection)>,
}

/// A displacement down to one eighth of the proposed smoothing step, followed by
/// the control hull itself. The limit surface stays smooth even at zero displacement.
const BISECTIONS: usize = 3;
/// The patch and its one-ring take the entire correction, then two
/// more rings carry the transition in quarter steps to the untouched net.
const TAPER: [f64; 4] = [1.0, 1.0, 0.75, 0.25];

impl Boundary {
    /// Convert a closed profile, including any analytic contacts and the print bed.
    fn build_profile(&mut self, domain: &Domain, world: &mut World) -> Result<BodyId, Failure> {
        let limit = self.limit()?;
        self.build(world, domain.source, &limit, domain.grid.support.map(|s| s.bed))
    }

    /// A native cage from the editor has no displacement to reduce. Its
    /// control positions and connectivity are part of the feature definition.
    pub(crate) fn edited(cage: &Cage) -> Self {
        Self {
            cage: cage.clone(),
            sources: BTreeMap::new(),
            original: Vec::new(),
            local: None,
            before_projection: Vec::new(),
        }
    }

    /// Distance from a folded or collapsed patch through the cage Edges.
    /// Reflection copies are seeded before the simultaneous outward passes.
    /// A cubic patch occupies one ring beyond its corners. The next two
    /// rings taper the correction to zero by quarters of the requested step.
    fn retreat_depth(&self, faces: &[CageFaceId], images: &[(usize, usize)]) -> Vec<usize> {
        let topology = self.cage.topology();
        let at = |id| {
            topology
                .vertex_index(id)
                .expect("a cage vertex has a topology index")
                .at()
        };
        let mut depth = vec![TAPER.len(); self.cage.vertex_count()];
        for &face in faces {
            for &id in self.cage.face(face).corners() {
                depth[at(id)] = 0;
            }
        }
        for &(i, first) in images {
            depth[first] = depth[first].min(depth[i]);
        }
        for &(i, first) in images {
            depth[i] = depth[first];
        }
        for layer in 0..TAPER.len() - 1 {
            for (_, edge) in self.cage.edges() {
                let [a, b] = edge.vertices().map(at);
                if depth[a] == layer {
                    depth[b] = depth[b].min(layer + 1);
                }
                if depth[b] == layer {
                    depth[a] = depth[a].min(layer + 1);
                }
            }
        }
        depth
    }

    /// A single outward sheet bounds the solid, with any number of closed
    /// inward sheets around its cavities.
    fn encloses(complex: &Complex) -> bool {
        let sheets = complex.components();
        sheets.iter().all(|c| c.closed)
            && sheets
                .iter()
                .filter(|c| !complex.faces()[c.faces.start].reversed)
                .count()
                == 1
    }

    /// Finds a step that leaves every limit patch regular and oriented.
    /// A Cartesian volume retracts only the patch and its support. A
    /// constrained section takes the same step across every linked row.
    pub(crate) fn limit(&mut self) -> Result<Complex, Failure> {
        let layout = self.cage.compact_layout().map_err(|_| Failure::Surface)?;
        let mut attempts = Vec::new();
        loop {
            match layout.surface(&self.cage.positions()) {
                Ok(complex) if Self::encloses(&complex) => return Ok(complex),
                Err(SubdError::Fold { faces } | SubdError::Degenerate { faces }) => {
                    // A conversion can report just the first fold. Independent
                    // patches have separate budgets, even on a single sheet.
                    attempts.resize(self.cage.vertex_count(), 0);
                    let depth = self.local.as_ref().map(|links| self.retreat_depth(&faces, links));
                    let topology = self.cage.topology();
                    let mut builder = CageBuilder::new(&self.cage);
                    let mut moved = false;
                    for &(id, target) in &self.original {
                        let at = topology.vertex_index(id).expect("original cage vertex").at();
                        let d = depth.as_ref().map_or(0, |values| values[at]);
                        if d == TAPER.len() || attempts[at] > BISECTIONS {
                            continue;
                        }
                        let p = self.cage.vertex(id).position();
                        let step = if attempts[at] == BISECTIONS {
                            TAPER[d]
                        } else {
                            TAPER[d] * 0.5
                        };
                        attempts[at] += 1;
                        moved |= !p.coincides(target, LINEAR_RESOLUTION);
                        builder.set_position(id, p * (1.0 - step) + target * step);
                    }
                    if !moved {
                        return Err(Failure::Surface);
                    }
                    self.cage = builder.finish().cage;
                }
                Ok(_) | Err(_) => return Err(Failure::Surface),
            }
        }
    }
}

impl Grid {
    /// Each occupied cell side next to air or outside the lattice, in cell and side order.
    fn exposed<'a>(&'a self, material: &'a [bool]) -> impl Iterator<Item = (usize, usize, Option<usize>)> + 'a {
        material
            .iter()
            .enumerate()
            .filter(|&(_, &on)| on)
            .flat_map(move |(i, _)| {
                self.neighbors(i)
                    .into_iter()
                    .enumerate()
                    .filter_map(move |(s, other)| other.is_none_or(|j| !material[j]).then_some((i, s, other)))
            })
    }

    /// Corners on the exposed side of one cell. Wedges on the axis are grouped into
    /// larger coplanar polygons so that no pole needs one edge per angular interval.
    /// The group boundaries recur at identical angular offsets in every sector.
    fn polygon(&self, i: usize, side: usize) -> Result<Vec<usize>, Failure> {
        let mut nodes = self.nodes(i);
        // An extruded wall spans the two end loops. The intermediate layers
        // are FE samples of the same section and add no shape information.
        if self.extrude && side / 2 != 2 {
            let [x, y, z] = self.coordinates(i);
            if z != 0 {
                return Ok(Vec::new());
            }
            let end = self.nodes(self.index([x, y, self.n[2] - 1]));
            nodes[4..].copy_from_slice(&end[4..]);
        }
        if nodes[0] != nodes[2] || side / 2 != 2 {
            return Ok(SIDES[side].map(|j| nodes[j]).to_vec());
        }
        let [_, y, z] = self.coordinates(i);
        let sectors = self.sectors;
        let per = self.n[1] / sectors;
        // A group of m intervals has m+1 rim vertices and one pole.
        let least = per.div_ceil(FACE_SIDES_MAX - 2).max(3usize.div_ceil(sectors));
        let most = (VALENCE_MAX / sectors).min(per);
        if least > most {
            return Err(Failure::Resolution);
        }
        // Minimize the larger of the polar valence and the polygon size. A tie
        // uses the smaller valence. An odd count can be symmetric about mid-sector.
        let divisions = (least..=most)
            .filter(|k| per.is_multiple_of(2) || !k.is_multiple_of(2))
            .min_by_key(|&k| ((k * sectors).max(per.div_ceil(k) + 2), k))
            .ok_or(Failure::Resolution)?;
        let cut = |j: usize| (j * per + divisions / 2) / divisions;
        let Some(k) = (0..divisions).find(|&j| cut(j) == y % per) else {
            return Ok(Vec::new());
        };
        let span = cut(k + 1) - cut(k);
        let layer = if side.is_multiple_of(2) { 0 } else { 4 };
        let mut corners = Vec::with_capacity(span + 2);
        corners.push(nodes[layer]);
        for offset in 0..=span {
            let j = self.index([0, (y + offset) % self.n[1], z]);
            corners.push(self.nodes(j)[layer + 1]);
        }
        if side.is_multiple_of(2) {
            corners[1..].reverse();
        }
        Ok(corners)
    }
}

/// A surface assembled from oriented polygons. Opposite sides of each interior edge
/// always share an index. The sources identify CAD Faces used by the control polygons.
#[derive(Default)]
struct Net {
    /// A Cartesian contour has one node on the control grid per cage vertex.
    contour: bool,
    faces: Vec<(Vec<usize>, Patch)>,
    edges: BTreeMap<[usize; 2], Seam>,
    source_faces: BTreeMap<usize, FaceId>,
}

impl Net {
    fn add(&mut self, corners: Vec<usize>, patch: Patch, source: Option<FaceId>) -> Result<(), Failure> {
        for (&a, &b) in corners.iter().zip(corners.iter().cycle().skip(1)) {
            let key = [a.min(b), a.max(b)];
            if let Some(edge) = self.edges.get_mut(&key) {
                if edge.second.replace(patch).is_some() {
                    return Err(Failure::Surface);
                }
            } else {
                self.edges.insert(
                    key,
                    Seam {
                        first: patch,
                        second: None,
                    },
                );
            }
        }
        if let Some(face) = source {
            self.source_faces.insert(self.faces.len(), face);
        }
        self.faces.push((corners, patch));
        Ok(())
    }

    fn finish(
        self,
        grid: &Grid,
        mut original: Vec<Vec3>,
        fitted: impl Into<fairing::Fitted>,
        locked: &[bool],
        collar: bool,
    ) -> Result<Boundary, Failure> {
        let fairing::Fitted { mut positions, before } = fitted.into();
        let Self {
            mut faces,
            edges,
            source_faces,
            ..
        } = self;
        let mut creases = Vec::new();
        for (&edge, seam) in &edges {
            if seam.first != seam.second.ok_or(Failure::Surface)? {
                creases.push(edge);
            }
        }
        if collar {
            Collar::attach(&mut faces, &edges, &mut original, &mut positions)?;
        }
        let mut builder = CageBuilder::new(&Cage::new());
        let mut ids = vec![None; positions.len()];
        let mut sources = BTreeMap::new();
        for (index, (corners, _)) in faces.into_iter().enumerate() {
            let vertices: Vec<_> = corners
                .iter()
                .map(|&i| *ids[i].get_or_insert_with(|| builder.add_vertex(positions[i])))
                .collect();
            let f = builder.add_face(&vertices);
            if let Some(&source) = source_faces.get(&index) {
                sources.insert(builder.cage().face(f).number(), source);
            }
        }
        let id = |i: usize| -> Result<CageVertexId, Failure> { ids[i].ok_or(Failure::Surface) };
        let mut rims = vec![Vec::new(); locked.len()];
        for [a, b] in creases {
            let edge = builder.edge_between(id(a)?, id(b)?).ok_or(Failure::Surface)?;
            builder.set_sharpness(edge, Sharpness::Crease);
            rims[a].push(b);
            rims[b].push(a);
        }
        for (i, adjacent) in rims.iter().enumerate() {
            if let &[a, b] = adjacent.as_slice()
                && locked[i]
                && !grid.polar()
            {
                let v = original[a] - original[i];
                let w = original[b] - original[i];
                if v.normalized()
                    .zip(w.normalized())
                    .is_some_and(|(x, y)| x.is_perpendicular_within(y, v.length(), LINEAR_RESOLUTION))
                {
                    builder.set_corner(id(i)?, true);
                }
            }
        }
        let cage = builder.finish().cage;
        cage.check().map_err(|_| Failure::Surface)?;
        if cage.topology().half_edge_count() != 2 * cage.edge_count() {
            return Err(Failure::Surface);
        }
        let local = self.contour.then(|| {
            let mut links = Vec::new();
            if grid.mirror.contains(&true) {
                let topology = cage.topology();
                let mut first = BTreeMap::new();
                for (i, &id) in ids.iter().enumerate() {
                    let Some(v) = id else { continue };
                    let mut p = grid.node_coordinates(i);
                    for (axis, k) in p.iter_mut().enumerate() {
                        if grid.mirror[axis] {
                            *k = (*k).min(grid.n[axis] - *k);
                        }
                    }
                    let at = topology
                        .vertex_index(v)
                        .expect("the generated node is in the cage")
                        .at();
                    let origin = *first.entry(p).or_insert(at);
                    if origin != at {
                        links.push((at, origin));
                    }
                }
            }
            links
        });
        let before_projection = before
            .into_iter()
            .map(|(i, p)| Ok((id(i)?, p)))
            .collect::<Result<_, Failure>>()?;
        let original = ids
            .into_iter()
            .zip(original)
            .filter_map(|(id, p)| id.map(|id| (id, p)))
            .collect();
        Ok(Boundary {
            cage,
            sources,
            original,
            local,
            before_projection,
        })
    }
}

impl Domain {
    fn patch(&self, i: usize, s: usize, outside: bool) -> Patch {
        let grid = &self.grid;
        // A retained complete cylinder ends at the original end planes. The
        // neighbouring ring makes their circular joint an analytic trim.
        let rim = grid.cylinder && s / 2 == 2 && outside && self.required[i];
        if grid.flat_end(i, s) || rim {
            Patch::Cap
        } else if let Some(&face) = self.protected.get(&(i, s)) {
            Patch::Interface(face)
        } else {
            Patch::Free
        }
    }

    /// The smooth control net of the current design for its preview.
    pub(crate) fn cage(&self, design: &Design) -> Result<Boundary, Failure> {
        if let Some(boundary) = self.section(design, 1).or_else(|| self.chart(design)) {
            return Ok(boundary);
        }
        self.boundary(design)
    }

    /// The accepted net and its surface. If a sheet folds, use a net with a control ring
    /// on every turn, so thin or steep sections can retain separate degrees of freedom.
    pub(crate) fn skin(&self, design: &Design) -> Result<(Boundary, Complex), Failure> {
        // With no design cuts the control net spans the fitted block.
        // Through slots and partial-depth pockets come from the cutting
        // tools with their actual offsets, also between sampling planes.
        if self.grid.block
            && design.field().is_empty()
            && design.material.iter().zip(&self.excluded).all(|(&m, &cut)| m || cut)
        {
            let mut stock = design.clone();
            stock.material.fill(true);
            let mut boundary = self.boundary(&stock)?;
            let complex = boundary.limit()?;
            return Ok((boundary, complex));
        }
        for factor in [1, 2, 4] {
            if let Some(mut boundary) = self.section(design, factor) {
                let result = boundary.limit();
                if let Ok(complex) = result {
                    return Ok((boundary, complex));
                }
            }
        }
        if let Some(mut boundary) = self.chart(design)
            && let Ok(complex) = boundary.limit()
        {
            return Ok((boundary, complex));
        }
        let mut boundary = self.boundary(design)?;
        let complex = boundary.limit()?;
        Ok((boundary, complex))
    }

    /// One corner per exposed node, with the rims of protected patches tagged as creases.
    fn boundary(&self, design: &Design) -> Result<Boundary, Failure> {
        let grid = &self.grid;
        let mut net = Net::default();
        // When the whole design box remains, its six supporting planes
        // meet in the original twelve creases.
        let full = grid.block && design.material.iter().all(|&b| b);
        let mut locked = vec![false; self.nodes.len()];
        for (i, s, other) in grid.exposed(&design.material) {
            if grid.pole && s == 0 && grid.coordinates(i)[0] == 0 {
                continue;
            }
            let corners = grid.polygon(i, s)?;
            if corners.is_empty() {
                continue;
            }
            if self.protected.contains_key(&(i, s)) {
                for &n in &corners {
                    locked[n] = true;
                }
            }
            net.add(
                corners,
                if full {
                    Patch::Wall(s)
                } else {
                    self.patch(i, s, other.is_none())
                },
                self.interfaces.get(&(i, s)).copied(),
            )?;
        }
        if full {
            locked.fill(true);
            return net.finish(grid, self.nodes.clone(), self.nodes.clone(), &locked, false);
        }
        if grid.extrude {
            let layer = (grid.n[0] + 1) * (grid.n[1] + 1);
            for i in 0..layer {
                if locked.iter().skip(i).step_by(layer).any(|&b| b) {
                    for lock in locked.iter_mut().skip(i).step_by(layer) {
                        *lock = true;
                    }
                }
            }
        }
        let positions = net.fair(grid, &self.nodes, &design.material, &locked, fairing::Fit::Lattice)?;
        net.finish(grid, self.nodes.clone(), positions, &locked, grid.extrude)
    }
}
